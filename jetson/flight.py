"""Run from project root with python3 -m jetson.flight. Default mode never arms."""
import argparse
import asyncio
from collections import Counter, deque
from .runtime import Monitor, Periodic, Recorder
import json
import math
import signal
import time
from pathlib import Path
import numpy as np
from airmouse_demo import mission, neighbour
from sensors import oak_cell
from .inputs import Inputs, classify, grid_error, now
from .link import Link, M

GUIDED = 4
LAND = 9
TURN_RATE = .35      # rad/s, visual odometry loses its matches in faster turns
HEAD = dict(N=0, E=math.pi/2, S=math.pi, W=-math.pi/2)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Pilot:
    def __init__(self, cfg, devices, fc):
        self.cfg, self.io, self.fc = cfg, devices, fc
        self.entry = tuple(cfg["entry"])
        self.pad = neighbour(self.entry, "S")
        self.clear = cfg["guard_radius_m"] + cfg["margin_m"]
        self.recall = False
        self.tags = set()
        self.started = None
        self.claimed = False
        self.last = None
        self.grid = {}
        self.monitor = None
        self.streaming = False
        self.period = Periodic(25, lambda: now())
        self.phase = "PREFLIGHT"
        self.entered = False       # the doorway has been flown through
        self.blocked = set()       # edges refused by the camera or a failed approach
        self.refusals = Counter()
        self.flown = set()         # edges already flown, so known to be passable
        self.leg_s = 0.
        self.shift = [0., 0.]      # grid position correction from the lidar, east and north
        self.turn = 0.             # grid heading correction
        self.aligned = None
        self.lost = False          # odometry failed in flight, so land on the lidar alone
        self.facing = None         # time and Pixhawk yaw of the last setpoint
        self.station = None        # cell centre to hold while hovering
        self.tight = deque(maxlen=3)
        self.image_stamp = None
        self.near_people = deque(maxlen=5)   # nearest person in each recent frame

    def event(self, name, **data):
        if self.monitor:
            self.monitor.log.emit(name, **data)

    @property
    def phase(self):
        return self._phase

    @phase.setter
    def phase(self, value):
        if getattr(self, "_phase", None) != value:
            self.event("phase", phase=value)
        self._phase = value

    def service(self):
        if self.monitor:
            if self.monitor.failure:
                raise RuntimeError(str(self.monitor.failure))
            if self.monitor.last_poll is None or now()-self.monitor.last_poll > .12:
                raise TimeoutError("MAVLink polling stalled")
        else:
            self.fc.tick()

    def navigation(self):
        stamp, self.pose = self.io.read("pose", .22)
        self.streaming = True
        if not self.monitor:
            self.fc.external(stamp, self.pose)
        elif now()-self.fc.last_pose > .22:
            raise TimeoutError("waiting for fresh external navigation")

    def velocity(self, north, east, yaw):
        """Send a setpoint, turning toward yaw no faster than TURN_RATE."""
        t, actual = now(), wrap(self.yaw+self.frame)
        if self.facing is None or t-self.facing[0] > .3 or abs(wrap(self.facing[1]-actual)) > .35:
            self.facing = t, actual
        step = TURN_RATE*max(0., t-self.facing[0])
        yaw = wrap(self.facing[1]+max(-step,min(step,wrap(yaw-self.facing[1]))))
        self.facing = t, yaw
        self.fc.velocity(north,east,yaw)
        if self.monitor:
            self.monitor.counts["setpoint"] += 1
        self.event("setpoint", north=north, east=east, yaw=yaw)

    def command(self, command, *values):
        self.event("command_request", command=command, parameters=values)
        self.fc.cmd(command, *values)

    def publish(self):
        self.io.state = dict(phase=self.phase, cells=[[x,y,e] for (x,y),e in self.grid.items()],
                             tags=sorted(self.tags), battery=getattr(self,"battery",None),
                             seconds=int(now()-self.started) if self.started else 0,
                             position=[self.x,self.y] if hasattr(self,"x") else None)

    def pump(self):
        self.service()
        self.navigation()

    def align(self, east, north):
        """Pull the grid pose toward the lidar walls once per scan.
        Odometry drifts by centimetres a metre, more than a 1 m passage can spare.
        """
        if self.scan_stamp == self.aligned:
            return
        self.aligned = self.scan_stamp
        age = now()-self.scan_stamp
        ex,ey,turn = grid_error(self.laser, self.x-east*age, self.y-north*age, self.yaw,
                                self.cfg.get("wall_thickness_m",0.))
        if turn is not None:
            self.turn += .2*turn
        for i, error in enumerate((ex,ey)):
            if error is not None:
                self.shift[i] -= .25*error
        self.event("align", shift=[round(v,3) for v in self.shift], turn=round(self.turn,4))

    @property
    def frame(self):
        """Pixhawk yaw of the grid's north."""
        return self.heading+self.turn

    def forward(self, ahead):
        """Camera depth measured from the aircraft centre. Unusable depth stays zero."""
        return ahead + self.cfg["camera_flu_m"][0] if ahead > 0 else 0.

    def lidar(self, bearing, length=1., line=None):
        """Classify a grid bearing, allowing for the open hall seen through the doorway.
        line is a cell centre on the path. Checking around it keeps drift from closing a passage.
        """
        known = None
        if self.entered:
            # Angles from south to the two door posts. Beyond 90 degrees once outside.
            west,east = (math.atan2(self.entry[0]+side-self.x, self.y+.5) for side in (-.5,.5))
            known = math.pi-(west+east)/2-self.yaw, (east-west)/2 + math.radians(5)
        left = 0. if line is None else ((self.x-line[0])*math.cos(bearing)
                                        - (self.y-line[1])*math.sin(bearing))
        return classify(self.laser, bearing-self.yaw, self.clear, length, known, left)

    def hover(self, bearing):
        """Face a grid bearing and drift back to the cell centre instead of commanding zero."""
        north = east = 0.
        if self.station is not None:
            dx,dy = self.station[0]-self.x,self.station[1]-self.y
            gain = min(.6,.08/max(.01,math.hypot(dx,dy)))
            c,s = math.cos(self.frame),math.sin(self.frame)
            north,east = gain*(dy*c-dx*s),gain*(dx*c+dy*s)
        self.velocity(north,east,wrap(self.frame+bearing))

    def obstruction(self, bearing, length, person, line):
        """Reason the way ahead is not clear, or None. Distances from the aircraft centre."""
        state = self.lidar(bearing, length, line)
        if state != "open":
            return "lidar " + state
        if self.ahead < length+self.clear:
            return f"camera depth {self.ahead:.2f} m"
        # Depth and lidar stop at once for anything close. This wider berth needs three of five
        # frames. A detection without depth cannot be placed, and depth above still covers the path.
        if sum(d < person+self.clear+.2 for d in self.near_people) >= 3:
            return "person"

    def ready(self, armed=False):
        self.service()
        actual, mode = self.fc.status()
        if actual != armed or (armed and mode != GUIDED):
            raise RuntimeError("unexpected arming state or mode")
        self.navigation()
        if self.fc.get("EXTENDED_SYS_STATE", 2).landed_state != 1:
            raise RuntimeError("not on ground")
        if not armed:
            self.fc.prearm()
        p, a, b = self.fc.check()
        if b < self.cfg["launch_battery_pct"]:
            raise RuntimeError("low launch battery")
        if abs(wrap(a.yaw-self.pose[5])) > .12 or math.hypot(p.vx,p.vy,p.vz) > .1:
            raise RuntimeError("heading mismatch or moving pad")
        self.io.read("uart", .25)
        _, (points, ahead) = self.io.read("vision", .6)
        if points or not math.isfinite(ahead) or self.forward(ahead) <= self.clear:
            raise RuntimeError("person or insufficient launch depth")
        _, laser = self.io.read("laser", .35)
        if classify(laser,0,self.clear) != "open" or np.nanmin(laser[1]) <= self.clear:
            raise RuntimeError("launch clearance not confirmed")
        return p, a

    async def preflight(self, seconds=60):
        deadline = now()+seconds
        good = None
        last_reason = ""
        while now() < deadline:
            try:
                p, a = self.ready()
                if good is None:
                    good = now()
                if now()-good > 4:
                    self.origin = (p.x,p.y,p.z)
                    self.start_pose = self.pose[:3]
                    self.heading = a.yaw
                    return
            except (RuntimeError, TimeoutError) as exc:
                if str(exc) != last_reason:
                    self.event("preflight_wait", reason=str(exc))
                    last_reason = str(exc)
                good = None
            await self.period.wait()
        raise TimeoutError("preflight failed " + last_reason)

    def tick(self, climbing=False):
        if self.last and now()-self.last > .35:
            raise RuntimeError("control loop stalled")
        self.last = now()
        if self.monitor:
            self.monitor.counts["control"] += 1
        self.pump()
        if self.fc.status() != (True, GUIDED):
            raise RuntimeError("GUIDED control released")
        p, a, self.battery = self.fc.check()
        if now()-self.started > min(1790,self.cfg["endurance_s"]):
            raise RuntimeError("deadline")
        dn,de,dz = p.x-self.origin[0],p.y-self.origin[1],p.z-self.origin[2]
        c,s = math.cos(self.heading),math.sin(self.heading)
        self.x = self.pad[0] + de*c - dn*s
        self.y = self.pad[1] + dn*c + de*s
        self.x += self.shift[0]
        self.y += self.shift[1]
        self.yaw = wrap(a.yaw-self.heading-self.turn)
        self.speed = math.hypot(p.vx,p.vy,p.vz)
        if (math.dist((dn,de), (self.pose[0]-self.start_pose[0],self.pose[1]-self.start_pose[1])) > .22
                or abs(wrap(self.pose[5]-a.yaw)) > .18):
            raise RuntimeError("external navigation disagrees with Pixhawk")
        radius = self.cfg["guard_radius_m"]
        if not (radius-.5 <= self.x <= 14.5-radius and self.pad[1]-.25 <= self.y <= 14.5-radius):
            raise RuntimeError("grid boundary")
        if self.y < -.5 and abs(self.x-self.pad[0]) > .2:
            raise RuntimeError("outside entry lane")
        self.scan_stamp, self.laser = self.io.read("laser", .35)
        self.align(p.vy*c-p.vx*s, p.vx*c+p.vy*s)
        d = self.laser[1]
        if not np.isfinite(d).any():
            raise RuntimeError("no lidar returns")
        nearest = float(np.nanmin(d))
        if not self.tight or self.tight[-1][0] != self.scan_stamp:
            self.tight.append((self.scan_stamp, nearest <= self.clear))
        # Inside half the margin land at once. Inside the full margin allow two noisy scans.
        if (nearest <= self.cfg["guard_radius_m"]+self.cfg["margin_m"]/2
                or len(self.tight) == 3 and all(t for _, t in self.tight)):
            raise RuntimeError(f"horizontal clearance {nearest:.2f} m")
        self.io.read("uart", .25)
        stamp, (self.points,ahead) = self.io.read("vision", .60)
        self.ahead = self.forward(ahead)
        if stamp != self.image_stamp:
            self.image_stamp = stamp
            self.near_people.append(min((self.forward(pt[2]/1000) for pt in self.points if pt), default=math.inf))
        self.height = -dz
        if self.height > self.cfg["height_m"]+.23:
            raise RuntimeError("altitude limit")
        if not climbing or self.height > .4:
            floor = self.io.read("floor", .2)[1]
            if abs(floor-self.cfg["tf_pad_m"]-self.height) > .22:
                raise RuntimeError("floor change or altitude disagreement")
        if not climbing and abs(self.height-self.cfg["height_m"]) > .18:
            raise RuntimeError("height drift")

    async def wait_for(self, test, seconds):
        end = now()+seconds
        while now() < end:
            self.pump()
            if test():
                return
            await self.period.wait()
        raise TimeoutError(f"Pixhawk did not confirm transition. {self.fc.why()}")

    async def launch(self):
        self.phase = "TAKEOFF"
        self.period.deadline = None
        self.command(M.MAV_CMD_DO_SET_MODE, 1, GUIDED)
        await self.wait_for(lambda: self.fc.status() == (False, GUIDED), 6)
        end = now()+6
        while True:
            try:
                self.ready()
                break
            except (RuntimeError, TimeoutError):
                if now() > end:
                    raise
            await self.period.wait()
        if self.fc.status() != (False, GUIDED) or self.recall:
            raise RuntimeError("launch cancelled")
        self.claimed = True
        self.command(M.MAV_CMD_COMPONENT_ARM_DISARM, 1)
        await self.wait_for(lambda: self.fc.status() == (True, GUIDED), 6)
        p, a = self.ready(armed=True)
        if (self.recall or math.dist(self.origin, (p.x,p.y,p.z)) > .08
                or abs(wrap(self.heading-a.yaw)) > .08):
            raise RuntimeError("launch cancelled or pad estimate shifted")
        self.started = now()
        self.command(M.MAV_CMD_NAV_TAKEOFF, 0,0,0,0,0,0,self.cfg["height_m"])
        while now()-self.started < 15:
            self.tick(True)
            if abs(self.height-self.cfg["height_m"]) < .08 and self.speed < .12:
                return
            await self.period.wait()
        raise TimeoutError("takeoff")

    async def look(self, direction):
        end = now()+15
        stable = None
        while now() < end:
            self.tick()
            self.hover(direction)
            if abs(wrap(self.yaw-direction)) < .06 and self.speed < .09:
                if stable is None:
                    stable = now()
                if min(self.scan_stamp,self.image_stamp) > stable+.12:
                    return
            else:
                stable = None
            await self.period.wait()
        raise TimeoutError("failed to settle")

    def locate(self):
        """Grid cells of the people in the current frame."""
        cfg = self.cfg
        forward,left = cfg["camera_flu_m"][:2]
        s,c = math.sin(self.yaw),math.cos(self.yaw)
        xy = self.x+.5+forward*s-left*c, self.y+.5+forward*c+left*s
        cells = set()
        for point in self.points:
            if point is None:
                self.event("detection_ignored", reason="no valid depth")
                continue
            try:
                cells.add(oak_cell(*point, xy, math.degrees(self.yaw), cfg["camera_pitch_deg"]))
            except ValueError as exc:     # for example crew seen through the doorway
                self.event("detection_ignored", reason=str(exc))
        return cells

    async def observe(self, direction, frames=5, needed=3):
        """Hover and tag a cell only when several separate frames agree."""
        votes, seen, last = Counter(), 0, None
        end = now()+2.5
        while True:
            self.tick()
            if self.image_stamp != last:
                last = self.image_stamp
                seen += 1
                votes.update(self.locate())
            self.hover(direction)
            if seen >= frames or now() > end:
                break
            await self.period.wait()
        for cell, count in votes.items():
            if count >= needed and cell not in self.tags:
                self.tags.add(cell)
                self.event("survivor", cell=cell, votes=count, frames=seen)

    async def scan(self, cell):
        self.station = cell
        end = now()+3
        while True:
            self.tick()
            edges = {}
            for h, angle in HEAD.items():
                dest = neighbour(cell,h)
                if dest == self.pad:
                    edges[h] = "exit"      # flown on the way in, checked again before leaving
                elif not all(0 <= k < 15 for k in dest):
                    edges[h] = "wall"
                else:
                    edges[h] = self.lidar(angle, self.along(dest,angle), cell)
            missing = "unknown" in edges.values()
            # One noisy scan must not close the way we came in.
            closed = any(s == "wall" and frozenset((cell,neighbour(cell,h))) in self.flown
                         for h, s in edges.items())
            if not missing and not closed:
                break
            if now() > end:
                if missing:
                    raise RuntimeError("incomplete lidar coverage")
                break
            self.hover(self.yaw)
            await self.period.wait()
        for h in sorted(HEAD, key=lambda h: abs(wrap(HEAD[h]-self.yaw))):
            if edges[h] != "open":
                continue
            if self.phase == "RETURN":
                continue
            await self.look(HEAD[h])
            await self.observe(HEAD[h])
            edge = frozenset((cell, neighbour(cell,h)))
            # Measure to the next cell centre, so hover drift does not close a real passage.
            length = self.along(neighbour(cell,h),HEAD[h])
            if self.ahead < length+self.clear or self.lidar(HEAD[h],length,cell) != "open":
                if edge not in self.flown:     # move() still checks a flown edge before leaving
                    self.blocked.add(edge)
            elif self.refusals[edge] < 2:
                self.blocked.discard(edge)
            if math.dist((self.x,self.y),cell) > .12:
                raise RuntimeError("drift while observing")
        for h in HEAD:
            dest = neighbour(cell,h)
            # Remember what the camera refused, and never let a late detection cut off a flown cell.
            if edges[h] == "open" and (frozenset((cell,dest)) in self.blocked or
                                       (dest in self.tags and dest not in self.grid)):
                edges[h] = "wall"
        self.grid[cell] = edges.copy()
        return edges, self.tags.copy()

    def along(self, dst, angle):
        return (dst[0]-self.x)*math.sin(angle) + (dst[1]-self.y)*math.cos(angle)

    async def hold(self, angle, check, seconds=8):
        """Hover until check() clears. Returns the reason if it never does."""
        end = now()+seconds
        reason = check()
        if reason:
            self.event("hold", reason=reason)
        while reason and now() < end:
            self.hover(angle)
            await self.period.wait()
            self.tick()
            reason = check()
        return reason

    def refuse(self, src, dst, reason):
        edge = frozenset((src,dst))
        self.blocked.add(edge)
        self.refusals[edge] += 1
        self.event("leg_refused", src=src, dst=dst, reason=reason)
        return src

    def steer(self, target, angle):
        """One velocity setpoint toward a cell centre while facing angle. Returns the distance."""
        dx,dy = target[0]-self.x,target[1]-self.y
        dist = math.hypot(dx,dy)
        gain = min(.85,self.cfg["speed_mps"]/max(.01,dist))
        c,s = math.cos(self.frame),math.sin(self.frame)
        self.velocity(gain*(dy*c-dx*s),gain*(dx*c+dy*s),wrap(self.frame+angle))
        return dist

    async def retreat(self, src, angle):
        """Back out the way just flown, watching the lidar behind. The camera still faces ahead."""
        self.event("retreat", to=src)
        end = now()+14
        while now() < end:
            self.tick()
            dist = math.dist(src,(self.x,self.y))
            if dist < .07 and self.speed < .1:
                self.station = src
                self.hover(angle)
                return
            if self.lidar(angle+math.pi, min(.22,dist), src) == "wall":
                raise RuntimeError("retreat blocked")
            self.steer(src,angle)
            await self.period.wait()
        raise TimeoutError("retreat timed out")

    async def move(self, src, dst):
        """Fly one cell. Returns dst, or src when the leg was refused or abandoned."""
        if math.dist(src,dst) != 1:
            raise RuntimeError("invalid leg")
        began = now()
        self.station = src
        angle = math.atan2(dst[0]-src[0],dst[1]-src[1])
        await self.look(angle)
        await self.observe(angle)
        if dst in self.tags and dst not in self.grid:
            return src
        def full():
            length = self.along(dst,angle)
            return self.obstruction(angle, length, length, src)
        reason = await self.hold(angle, full)
        if reason:
            return self.refuse(src,dst,reason)
        end = now()+14
        self.station = None        # a hold part way along stays where it is
        while now() < end:
            self.tick()
            dx,dy = dst[0]-self.x,dst[1]-self.y
            dist = math.hypot(dx,dy)
            if dist < .07 and self.speed < .1:
                self.station = dst
                self.hover(angle)
                self.leg_s = max(self.leg_s, now()-began)
                self.flown.add(frozenset((src,dst)))
                return dst
            if (abs(wrap(self.yaw-angle)) > .15 or abs(dx*math.cos(angle)-dy*math.sin(angle)) > .12
                    or dist > 1.15 or self.speed > .55):
                raise RuntimeError("off path")
            def near():
                left = max(0., self.along(dst,angle))
                return self.obstruction(angle, min(.22,left), left, dst)
            if near():
                paused = now()
                reason = await self.hold(angle, near)
                if reason:
                    await self.retreat(src,angle)
                    return self.refuse(src,dst,reason)
                end += now()-paused
                continue
            self.steer(dst,angle)
            await self.period.wait()
        raise TimeoutError("leg timed out")

    def reserve(self, distance):
        if self.recall or self.battery <= self.cfg["return_battery_pct"]:
            return "recall or battery"
        # Slowest leg so far plus 30 percent. Legs left are one further cell, back, home and exit.
        leg = min(60, max(15, 1.3*self.leg_s))
        if now()-self.started + 30 + leg*(distance+3) + 45 >= min(1790,self.cfg["endurance_s"]):
            return "time reserve"

    def hold_by_lidar(self):
        """Send the Pixhawk a position measured against the lidar walls.
        Odometry that recovers after a loss can be centimetres and degrees off, and LAND would
        steer the aircraft into a wall to follow it. A direction with no wall in view stays as it was.
        """
        stamp, laser = self.io.read("laser", .35)
        if stamp == self.aligned:
            return
        self.aligned = stamp
        ex,ey,turn = grid_error(laser, self.x, self.y, self.yaw, self.cfg.get("wall_thickness_m",0.))
        self.x -= .6*(ex or 0)
        self.y -= .6*(ey or 0)
        self.yaw = wrap(self.yaw-.6*(turn or 0))
        east,north = self.x-self.shift[0]-self.pad[0], self.y-self.shift[1]-self.pad[1]
        c,s = math.cos(self.heading),math.sin(self.heading)
        self.event("lidar_hold", x=round(self.x,3), y=round(self.y,3), yaw=round(self.yaw,3), seen=[ex,ey,turn])
        self.fc.external(stamp, (self.start_pose[0]+north*c-east*s, self.start_pose[1]+east*c+north*s,
                                 self.pose[2], 0., 0., wrap(self.yaw+self.frame)))

    async def land(self):
        if not self.claimed:
            return
        self.phase = "LAND REQUESTED"
        self.period.deadline = None
        self.publish()
        def state():
            """A lost heartbeat must not stop LAND. Fall back to the last mode the Pixhawk reported."""
            try:
                self.fc.tick()
            except Exception as exc:
                self.event("land_link_fault", reason=repr(exc))
            try:
                return (*self.fc.status(), True)
            except TimeoutError:
                return (*(self.fc.last_status() or (True, GUIDED)), False)
        armed, mode, _ = state()
        if mode == GUIDED:
            self.command(M.MAV_CMD_DO_SET_MODE, 1, LAND)
        elif mode != LAND and armed:
            raise RuntimeError("pilot or failsafe owns flight mode")
        end = now()+45
        retry = now()+1
        while now() < end:
            try:
                if not self.lost:
                    sample = self.io.read("pose", .22)
                    if not self.monitor:
                        self.fc.external(*sample)
            except (TimeoutError, RuntimeError):
                self.lost = hasattr(self,"x")
            if self.lost:
                self.streaming = False     # stop the monitor forwarding odometry
                try:
                    self.hold_by_lidar()
                except (TimeoutError, RuntimeError):
                    pass
            armed, mode, fresh = state()
            if fresh and not armed and self.fc.get("EXTENDED_SYS_STATE",2).landed_state == 1:
                self.claimed = False
                self.phase = "DISARMED"
                self.publish()
                return
            if mode == GUIDED and now() >= retry:
                self.command(M.MAV_CMD_DO_SET_MODE, 1, LAND)
                retry = now()+1
            elif mode not in (GUIDED, LAND):
                raise RuntimeError("flight mode changed during landing")
            await self.period.wait()
        raise TimeoutError("landing not confirmed")

    async def fly(self):
        await self.preflight()
        try:
            await self.launch()
            self.phase = "ENTER"
            if await self.move(self.pad,self.entry) != self.entry:
                raise RuntimeError("entry refused")
            self.entered = True
            cell = self.entry
            # Resume the planner only after a confirmed move and a fresh scan.
            planner = mission(self.entry, lambda _: observation, 450,
                              lambda src, dst: cell, self.reserve, replan=True)
            while True:
                observation = await self.scan(cell)
                update = next(planner)
                self.phase = update["phase"]
                self.event("decision", **update)
                if self.phase == "ABORT":
                    raise RuntimeError(update["return_reason"])
                if update["target"] is None:
                    break
                # A refused leg returns the same cell. The next scan reports it blocked and replans.
                cell = await self.move(cell,update["target"])
            self.phase = "EXIT"
            for attempt in range(3):
                if await self.move(self.entry,self.pad) == self.pad:
                    break
            else:
                raise RuntimeError("doorway blocked")
        except BaseException as exc:
            self.event("fault", phase=self.phase, reason=repr(exc))
            self.lost = hasattr(self,"x") and any(w in str(exc) for w in ("pose","odometry","external navigation"))
            raise
        finally:
            await self.land()
        self.phase = "COMPLETE"
        self.publish()
        print("Landed and disarmed",flush=True)


def validate(cfg):
    missing = [k for k in ("guard_radius_m","margin_m","tf_pad_m","endurance_s")
               if cfg.get(k) is None]
    if missing:
        raise ValueError("Missing aircraft measurements in jetson/config.json: " + ", ".join(missing))
    for k,lo,hi in [("guard_radius_m",.1,.40),("margin_m",.05,.25),("tf_pad_m",.01,.5),
                    ("endurance_s",300,1800),("height_m",.7,1.4),("speed_mps",.05,.25),
                    ("return_battery_pct",25,65),("launch_battery_pct",70,100)]:
        if type(cfg.get(k)) not in (float,int) or not lo <= cfg[k] <= hi:
            raise ValueError(f"measure and set {k} within {lo} to {hi}")
    if cfg["guard_radius_m"]+cfg["margin_m"] >= .5:
        raise ValueError("aircraft and clearance do not fit one metre")
    if type(cfg.get("wall_thickness_m",0.)) not in (float,int) or not 0 <= cfg.get("wall_thickness_m",0.) <= .2:
        raise ValueError("set wall_thickness_m within 0 to 0.2")
    if (len(cfg["entry"]) != 2 or any(type(n) is not int for n in cfg["entry"])
            or cfg["entry"][1] != 0 or cfg["entry"][0] not in range(15)):
        raise ValueError("expected southern entry")
    if (len(cfg["camera_flu_m"]) != 3 or not all(math.isfinite(v) for v in
            [*cfg["camera_flu_m"], cfg["camera_pitch_deg"], cfg["laser_yaw_rad"]])):
        raise ValueError("invalid sensor transform")
    if (cfg["system_id"] == cfg["companion_id"] or
            any(type(cfg[k]) is not int or not 1 <= cfg[k] <= 255 for k in ("system_id","companion_id"))):
        raise ValueError("distinct MAVLink IDs from 1 to 255 required")
    if cfg["tf_port"] == cfg["laser_port"]:
        raise ValueError("serial port collision")


def main():
    from .station import serve
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode",choices=["inspect","check","fly"],default="inspect",nargs="?")
    args = parser.parse_args()
    cfg = json.loads(Path(__file__).with_name("config.json").read_text(encoding="utf-8-sig"))
    if args.mode != "inspect":
        try:
            validate(cfg)
        except (ValueError, TypeError, KeyError) as exc:
            parser.error(str(exc))
    io = Inputs(cfg)
    io.state = dict(phase=args.mode.upper())
    serve(io, cfg["gcs_bind"])
    link = Link(cfg)
    log = Recorder()
    print("Flight log", log.path, flush=True)
    try:
        asyncio.run(run(args.mode, cfg, io, link, log))
    finally:
        log.close()
        io.close()
        if log.error or log.dropped:
            print("Logging warning", log.error, "dropped", log.dropped)


async def run(mode, cfg, io, link, log):
    pilot = Pilot(cfg, io, link) if mode != "inspect" else None
    monitor = Monitor(io,link,log,pilot)
    if pilot:
        pilot.monitor = monitor
    log.emit("start", mode=mode, config=cfg)
    loop = asyncio.get_running_loop()
    owner = asyncio.current_task()
    def abort():
        if not pilot or pilot.phase != "LAND REQUESTED":
            owner.cancel()
    def recall():
        if pilot:
            pilot.recall = True
            log.emit("recall")
    if hasattr(signal, "SIGUSR1"):
        loop.add_signal_handler(signal.SIGUSR1, recall)
        loop.add_signal_handler(signal.SIGINT, abort)
        loop.add_signal_handler(signal.SIGTERM, abort)
    tasks = [asyncio.create_task(monitor.poll()), asyncio.create_task(monitor.telemetry())]
    try:
        if mode == "inspect":
            while True:
                if io.error or monitor.failure:
                    raise RuntimeError(io.error or str(monitor.failure))
                await asyncio.sleep(1)
                print("Hz", monitor.rates, "FC", sorted(link.messages), link.params, flush=True)
        elif mode == "check":
            await pilot.preflight()
            pilot.phase = "CHECK"
            print("Preflight passed. Streaming external navigation only. Ctrl+C to stop.", flush=True)
            said = None
            while True:
                # Keep streaming while the aircraft is carried by hand. Report, do not quit.
                try:
                    pilot.ready()
                    reason = "launch ready"
                except (RuntimeError, TimeoutError) as exc:
                    reason = "not launch ready, " + str(exc)
                if reason != said:
                    print(reason, flush=True)
                    log.emit("check", state=reason)
                    said = reason
                await pilot.period.wait()
        else:
            await pilot.fly()
    except BaseException as exc:
        log.emit("stopped", reason=repr(exc))
        raise
    finally:
        for task in tasks:
            task.cancel()
        await asyncio.gather(*tasks, return_exceptions=True)
        log.emit("end", phase=pilot.phase if pilot else mode)


if __name__ == "__main__":
    main()
