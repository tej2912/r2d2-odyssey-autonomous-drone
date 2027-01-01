"""Failures found by simulated and Gazebo flights. Virtual clock, raycast maze, no hardware."""
import asyncio
import json
import math
import unittest
from collections import deque
from pathlib import Path
from types import SimpleNamespace as Obj
from unittest.mock import Mock, patch
import numpy as np
from .flight import Pilot, GUIDED, LAND, wrap
from .inputs import classify, grid_error, person_sized
from .link import Link, M

STEP = dict(N=(0,1), E=(1,0), S=(0,-1), W=(-1,0))
CELLS = {(7,0),(7,1),(7,2),(8,2),(8,1),(8,0)}
CAMERA = .17


def edge(a, b):
    return frozenset((a,b))


class Maze:
    """Ideal motion with real geometry: wall thickness, camera offset and lidar range."""
    def __init__(self, cells=CELLS, walls=(edge((7,0),(8,0)),), hall=5., endurance=900, people=(),
                 low=(), detect=None, silent_after=None, drift=None):
        self.cells, self.people, self.low, self.detect = cells, people, low, detect
        self.silent_after = silent_after
        cfg = json.loads(Path(__file__).with_name("config.json").read_text(encoding="utf-8-sig"))
        cfg.update(guard_radius_m=.355, margin_m=.05, wall_thickness_m=.05, tf_pad_m=.145, endurance_s=endurance,
                   camera_flu_m=[CAMERA,0,0])
        self.t, self.x, self.y, self.z, self.yaw, self.want = 100., 0., 0., 0., 0., 0.
        self.vn = self.ve = 0.
        self.setpoints = []
        self.drift, self.modes = drift, []   # drift: time -> odometry error north, east, yaw
        self.state = Obj(mode=0, armed=False, landed_state=1)
        boxes = []
        for (x,y) in cells:
            for dx,dy in STEP.values():
                n = (x+dx,y+dy)
                if n == (7,-1) or (n in cells and edge((x,y),n) not in walls):
                    continue
                w,h = (.525,.025) if dy else (.025,.525)
                boxes.append((x+dx/2-w,y+dy/2-h,x+dx/2+w,y+dy/2+h))
        boxes += [(-.5,-.525,6.5,-.475),(7.5,-.525,14.5,-.475)]      # arena front, open at the door
        boxes += [(7-hall,-1-hall-.1,7+hall,-1-hall),(7-hall-.1,-1-hall,7-hall,3),(7+hall,-1-hall,7+hall+.1,3)]
        self.boxes = np.array(boxes)
        self.io, self.fc = Mock(), Mock()
        self.pilot = Pilot(cfg,self.io,self.fc)
        self.log = []
        self.pilot.event = lambda name, **data: self.log.append((name,data))
        self.io.read.side_effect = lambda key, age: (self.t, getattr(self,"read_"+key)())
        self.fc.get.return_value = self.state
        self.fc.check.side_effect = self.estimate
        self.fc.status.side_effect = self.status
        self.fc.last_status.side_effect = lambda: (self.state.armed, GUIDED)
        self.fc.cmd.side_effect = self.command
        self.fc.velocity.side_effect = self.velocity
        self.scan_at = None

    @property
    def grid(self):
        return 7+self.y, -1+self.x

    def cast(self, bearings):
        x,y = self.grid
        with np.errstate(all="ignore"):
            i,j = 1/np.sin(bearings)[:,None], 1/np.cos(bearings)[:,None]
            a,b = (self.boxes[:,0]-x)*i, (self.boxes[:,2]-x)*i
            c,d = (self.boxes[:,1]-y)*j, (self.boxes[:,3]-y)*j
            lo = np.maximum(np.fmin(a,b),np.fmin(c,d))
            hi = np.minimum(np.fmax(a,b),np.fmax(c,d))
        return np.where((hi >= lo) & (lo > 0), lo, np.inf).min(1)

    def read_laser(self):
        if self.scan_at != int(self.t*10):
            self.scan_at = int(self.t*10)
            angles = np.deg2rad(np.arange(-180,180,2.))+1e-4
            d = self.cast(self.yaw-angles)
            d[d > 10] = np.nan
            self.scan = angles, d
        return self.scan

    def read_vision(self):
        x,y = self.grid
        cx,cy = x+CAMERA*math.sin(self.yaw), y+CAMERA*math.cos(self.yaw)
        ahead = min(float(self.cast(np.array([self.yaw+1e-4]))[0])-CAMERA, 6.)
        points = []
        for px,py in self.people:
            r, off = math.dist((cx,cy),(px,py)), wrap(math.atan2(px-cx,py-cy)-self.yaw)
            if abs(off) < .55 and .3 < r < 6 and self.cast(np.array([self.yaw+off+1e-4]))[0] > r:
                points.append((1000*r*math.sin(off),0.,1000*r*math.cos(off)))
                if abs(off) < .2:
                    ahead = min(ahead, r-.15)
        for a,b in self.low:
            for p,q in ((a,b),(b,a)):
                if math.dist((x,y),p) < .5 and abs(wrap(math.atan2(q[0]-p[0],q[1]-p[1])-self.yaw)) < .3:
                    ahead = .3
        if self.detect and self.z:
            points += self.detect(self)
        return points, max(.01,ahead)

    def error(self):
        return self.drift(self.t-100) if self.drift and self.z else (0.,0.,0.)

    def estimate(self):
        n,e,turn = self.error()
        return (Obj(x=self.x+n,y=self.y+e,z=self.z,vx=self.vn,vy=self.ve,vz=0.),
                Obj(yaw=wrap(self.yaw+turn)), 95)

    def read_pose(self):
        n,e,turn = self.error()
        return self.x+n,self.y+e,self.z,0,0,wrap(self.yaw+turn)

    def read_floor(self):
        return .145-self.z

    def read_uart(self):
        return True

    def status(self):
        if self.silent_after and self.t > self.silent_after:
            raise TimeoutError("missing Pixhawk HEARTBEAT")
        return self.state.armed, self.state.mode

    def command(self, cmd, *args):
        if cmd == M.MAV_CMD_DO_SET_MODE:
            self.state.mode = args[1]
            self.modes.append(args[1])
            if args[1] == LAND:
                self.state.landed_state, self.state.armed = 1, False
        elif cmd == M.MAV_CMD_COMPONENT_ARM_DISARM:
            self.state.armed = True
        elif cmd == M.MAV_CMD_NAV_TAKEOFF:
            self.state.landed_state, self.z = 2, -args[-1]

    def velocity(self, north, east, yaw):
        turn = self.error()[2]     # commands are in the drifting estimate's frame
        c,s = math.cos(turn), math.sin(turn)
        self.setpoints.append((self.t,yaw))
        self.vn, self.ve, self.want = north*c+east*s, east*c-north*s, wrap(yaw-turn)

    async def sleep(self, dt):
        self.t += dt
        self.x += self.vn*dt
        self.y += self.ve*dt
        self.yaw = wrap(self.yaw+max(-dt,min(dt,wrap(self.want-self.yaw))))

    def fly(self):
        with patch("jetson.flight.now",lambda: self.t), patch("jetson.runtime.asyncio.sleep",self.sleep), \
                patch("builtins.print"):
            try:
                asyncio.run(self.pilot.fly())
            except Exception as exc:
                return exc

    def events(self, name):
        return [data for n,data in self.log if n == name]


class Regressions(unittest.TestCase):
    def complete(self, maze, cells=None):
        error = maze.fly()
        self.assertIsNone(error)
        self.assertEqual(maze.pilot.phase,"COMPLETE")
        self.assertLess(math.hypot(maze.x,maze.y),.1)
        self.assertEqual(len(maze.pilot.grid),cells or len(maze.cells))

    def test_corners_with_offset_camera(self):
        self.complete(Maze())

    def test_odometry_drift_is_corrected(self):
        # The jump and drift seen with visual odometry in Gazebo, continued far past the margin.
        for sign in (1,-1):
            maze = Maze(drift=lambda t: (-.06-.002*t*sign, .04+.002*t*sign, sign*math.radians(.5+.03*t)))
            self.complete(maze)
            self.assertGreater(max(map(abs,maze.pilot.shift)),.12)

    def test_turns_are_slow_enough_for_visual_odometry(self):
        maze = Maze()
        self.complete(maze)
        steps = [(b[0]-a[0], abs(wrap(b[1]-a[1]))) for a,b in zip(maze.setpoints,maze.setpoints[1:])]
        self.assertLess(max(turn/dt for dt,turn in steps if .01 < dt < .3),.36)
        self.assertGreater(sum(turn for _,turn in steps),math.pi)

    def test_landing_ignores_bad_odometry(self):
        # Odometry goes stale in flight and comes back 13 cm and 6 degrees off, as seen in Gazebo.
        maze = Maze(drift=lambda t: (0.,.13,-.1) if t > 25 else (0.,0.,0.))
        read, sent = maze.io.read.side_effect, []
        def stale(key, age):
            if key == "pose" and 25 < maze.t-100 < 25.4:
                raise TimeoutError("stale or missing pose")
            return read(key,age)
        maze.io.read.side_effect = stale
        def command(cmd, *args):                 # stay up for a while after LAND, drifting
            if args[-1:] == (LAND,):
                maze.state.mode, maze.land_at = LAND, maze.t
                maze.vn, maze.ve, maze.want = .01, -.02, maze.yaw
            else:
                Maze.command(maze,cmd,*args)
        maze.fc.cmd.side_effect = command
        def external(stamp, pose):
            if maze.state.mode == LAND:
                sent.append((maze.t, pose[0]-maze.x, pose[1]-maze.y, wrap(pose[5]-maze.yaw)))
                if maze.t-maze.land_at > 4:
                    maze.state.landed_state, maze.state.armed = 1, False
        maze.fc.external.side_effect = external
        self.assertIn("stale or missing pose",str(maze.fly()))
        settled = [s[1:] for s in sent if s[0]-maze.land_at > 1]
        self.assertGreater(len(settled),20)
        for n,e,turn in settled:
            self.assertLess(max(abs(n),abs(e)),.03)
            self.assertLess(abs(turn),.03)

    def test_grid_error(self):
        maze = Maze()
        maze.x, maze.y = 1.03, .02
        maze.yaw = math.radians(1)
        ex,ey,turn = grid_error(maze.read_laser(),7.07,-.02,0.,.05)
        self.assertAlmostEqual(ex,.05,delta=.015)
        self.assertAlmostEqual(ey,-.05,delta=.015)
        self.assertAlmostEqual(math.degrees(turn),-1,delta=.3)

    def test_open_hall(self):
        self.complete(Maze(hall=15.))

    def test_crew_outside_door(self):
        maze = Maze(people=[(7,-4)])
        self.complete(maze)
        self.assertEqual(maze.pilot.tags,set())

    def test_survivor_is_tagged(self):
        maze = Maze(people=[(8,0)])
        self.complete(maze,5)
        self.assertEqual(maze.pilot.tags,{(8,0)})

    def test_single_false_frame_is_not_tagged(self):
        shown = []
        def flash(m):
            if tuple(map(round,m.grid)) == (7,2) and abs(wrap(m.yaw-math.pi)) < .05 and len(shown) < 2:
                shown.append(m.t)
                return [(0.,0.,1000.)]
            return []
        maze = Maze(detect=flash)
        self.complete(maze)
        self.assertTrue(shown)
        self.assertEqual(maze.pilot.tags,set())

    def test_flown_cell_never_cuts_off_home(self):
        def ghost(m):      # persistent false person in the only way home
            if tuple(map(round,m.grid)) == (7,2) and abs(wrap(m.yaw-math.pi)) < .05 and m.t < 160:
                return [(0.,0.,1800.)]
            return []
        self.complete(Maze(detect=ghost))

    def test_detection_without_depth(self):
        self.complete(Maze(detect=lambda m: [None]))

    def test_camera_only_obstacle_uses_clear_route(self):
        maze = Maze(low=[((8,1),(7,1))])
        self.complete(maze)
        self.assertEqual(maze.events("fault"),[])

    def test_obstacle_mid_leg_backs_out(self):
        def step_in(m):    # someone steps into (8,1) once the leg has started
            x,y = m.grid
            return [(0.,0.,(y-.75)*1000)] if abs(x-8) < .2 and 1.2 < y < 1.75 else []
        maze = Maze(detect=step_in)
        self.complete(maze)      # reaches (8,1) by the other side of the loop
        self.assertTrue(maze.events("retreat"))

    def test_heartbeat_loss_still_lands(self):
        maze = Maze(silent_after=125.)
        self.assertIsInstance(maze.fly(),TimeoutError)
        self.assertIn(LAND,maze.modes)

    def test_pilot_takeover_is_respected_without_heartbeat(self):
        maze = Maze()
        maze.pilot.claimed = True
        maze.fc.status.side_effect = TimeoutError("missing Pixhawk HEARTBEAT")
        maze.fc.last_status.side_effect = lambda: (True,2)
        with self.assertRaises(RuntimeError):
            asyncio.run(maze.pilot.land())
        maze.fc.cmd.assert_not_called()

    def explore(self, endurance, least):
        cells = {(x,y) for x in range(5,10) for y in range(0,9,2)} | {(9,1),(5,3),(9,5),(5,7)}
        maze = Maze(cells=cells,walls=(),endurance=endurance)
        self.assertIsNone(maze.fly())
        self.assertGreaterEqual(len(maze.pilot.grid),least)
        self.assertLess(maze.t-maze.pilot.started,endurance-45)

    def test_time_reserve_600(self):
        self.explore(600,12)

    def test_time_reserve_900(self):
        self.explore(900,20)

    def test_time_reserve_1800(self):
        self.explore(1800,29)

    def test_person_size(self):
        self.assertFalse(person_sized(300,640,466))     # wall texture 0.64 m away
        self.assertTrue(person_sized(270,3000,466))     # 1.7 m person at 3 m

    def test_doorway_sector_only_excuses_missing_beams(self):
        angles = np.deg2rad(np.arange(-180,180))
        d = np.full(360,3.)
        d[150:211] = np.nan
        self.assertEqual(classify((angles,d),0,.4),"unknown")
        self.assertEqual(classify((angles,d),0,.4,1.,(0,math.radians(50))),"open")
        d[180] = .8
        self.assertEqual(classify((angles,d),0,.4,1.,(0,math.radians(50))),"wall")

    def test_arming_refusal_is_reported(self):
        with patch("jetson.link.mavutil.mavlink_connection"):
            link = Link(dict(system_id=1,ethernet="",companion_id=191))
        from .link import now
        link.texts = deque([(now(),"PreArm: Accels inconsistent")])
        link.get = Mock(return_value=Obj(onboard_control_sensors_present=M.MAV_SYS_STATUS_PREARM_CHECK,
                                         onboard_control_sensors_health=0))
        with self.assertRaisesRegex(RuntimeError,"Accels inconsistent"):
            link.prearm()


if __name__ == "__main__":
    unittest.main()
