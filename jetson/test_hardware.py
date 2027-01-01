import json
import asyncio
import math
import unittest
from pathlib import Path
from types import SimpleNamespace as Obj
from unittest.mock import Mock, patch
import numpy as np
from .inputs import classify, frames, frd_pose, Inputs, now
from .flight import validate, Pilot, GUIDED, LAND
from .link import Link, REQUIRED, M


class HardwareTests(unittest.TestCase):
    def setUp(self):
        self.cfg = json.loads(Path(__file__).with_name("config.json").read_text(encoding="utf-8-sig"))
        self.cfg.update(guard_radius_m=.30, margin_m=.09, tf_pad_m=.07, endurance_s=900)
        self.fc = Mock()
        self.io = Mock()
        self.pilot = Pilot(self.cfg,self.io,self.fc)

    def test_config(self):
        validate(self.cfg)
        for value in (None, .5, float("nan")):
            with self.assertRaises(ValueError):
                validate(dict(self.cfg,guard_radius_m=value))

    def test_flu_frd(self):
        p = Obj(position=Obj(x=2,y=1,z=1), orientation=Obj(x=0,y=0,z=.5,w=math.sqrt(.75)))
        result = frd_pose(p)
        self.assertEqual(result[:3],(2,-1,-1))
        self.assertAlmostEqual(result[-1],-math.pi/3)

    def test_laser(self):
        a = np.deg2rad(np.arange(-180,180))
        d = np.full(360,3.)
        d[90] = .5
        self.assertEqual(classify((a,d),math.pi/2,.39),"wall")
        self.assertEqual(classify((a,d),0,.39),"open")
        d[155:190] = np.nan
        self.assertEqual(classify((a,d),0,.39),"unknown")

    def test_uart_resync(self):
        data = bytes([89,89,123,0,200,0,0,0])
        frame = data+bytes([sum(data)%256])
        b = bytearray(b"garbage"+data+b"X"+frame+frame[:3])
        self.assertEqual(list(frames(b)),[frame])
        self.assertEqual(b,frame[:3])

    def test_stale(self):
        io = Inputs.__new__(Inputs)
        io.samples = {"floor":(now()-1,1.0)}
        io.error = None
        with self.assertRaises(TimeoutError):
            io.read("floor",.2)

    def test_wrong_mode_no_override(self):
        self.pilot.claimed = True
        self.fc.status.return_value = (True, 2)
        with self.assertRaises(RuntimeError):
            asyncio.run(self.pilot.land())
        self.fc.cmd.assert_not_called()

    def test_abort_lands(self):
        self.pilot.claimed = True
        self.fc.status.side_effect = [(True,GUIDED),(False,LAND)]
        self.io.read.return_value = (now(),(0,)*6)
        self.fc.get.return_value.landed_state = 1
        asyncio.run(self.pilot.land())
        self.fc.cmd.assert_called_once_with(M.MAV_CMD_DO_SET_MODE,1,LAND)

    def test_no_arm_on_failure(self):
        self.pilot.ready = Mock(side_effect=RuntimeError("missing sensor"))
        with self.assertRaises(TimeoutError):
            asyncio.run(self.pilot.preflight(.01))
        self.fc.cmd.assert_not_called()

    def test_frame_encoding(self):
        with patch("jetson.link.mavutil.mavlink_connection"):
            link = Link(self.cfg)
            link.external(1.,(0,)*6)
            link.external(1.,(0,)*6)
            link.mav.vision_position_estimate_send.assert_called_once_with(1000000,*([0]*6))
            with self.assertRaises(RuntimeError):
                link.external(1.01,(1,0,0,0,0,0))
            link.velocity(.1,-.2,1.)
            self.assertEqual(link.mav.set_position_target_local_ned_send.call_args.args[4:11],
                             (2503,0,0,0,.1,-.2,0))

    def test_ekf(self):
        with patch("jetson.link.mavutil.mavlink_connection"):
            link = Link(self.cfg)
            link.params = {k:v[0] for k,v in REQUIRED.items()}
            link.params["ARMING_SKIPCHK"] = 0
            msg = Obj(flags=47, x=0,y=0,z=0,vx=0,vy=0,vz=0,roll=0,pitch=0,yaw=0,battery_remaining=88)
            link.get = Mock(return_value=msg)
            self.assertEqual(link.check()[2],88)
            msg.flags = 175
            with self.assertRaises(RuntimeError):
                link.check()

    def test_uninitialized_filter(self):
        with patch("jetson.link.mavutil.mavlink_connection"):
            link = Link(self.cfg)
            link.params = {k:v[0] for k,v in REQUIRED.items()}
            link.params["ARMING_CHECK"] = 1
            for flag in (M.EKF_UNINITIALIZED, M.EKF_GPS_GLITCHING):
                link.get = Mock(return_value=Obj(flags=47|flag))
                with self.assertRaisesRegex(RuntimeError,"EKF not ready"):
                    link.check()

    def test_launch_depth(self):
        self.fc.status.return_value = (True, GUIDED)
        self.fc.get.return_value.landed_state = 1
        self.fc.check.return_value = Obj(vx=0,vy=0,vz=0), Obj(yaw=0), 95
        for vision in (([],0.), ([None],2.), ([],float("nan"))):
            self.io.read.side_effect = lambda k, age: (now(), {"vision":vision,
                "pose":(0,)*6, "uart":True}[k])
            with self.assertRaisesRegex(RuntimeError,"launch depth"):
                self.pilot.ready(armed=True)
            self.fc.cmd.assert_not_called()

    def test_full_control_loop(self):
        # Virtual clock and a two-cell corridor. No network, serial devices or real time.
        clock = Obj(t=100.)
        p = Obj(x=0.,y=0.,z=0.,vx=0.,vy=0.,vz=0.)
        a = Obj(yaw=0.)
        state = Obj(mode=0, armed=False, landed_state=1)
        async def sleep(dt):
            clock.t += dt
            p.x += p.vx*dt
            p.y += p.vy*dt
        def command(cmd, *args):
            if cmd == M.MAV_CMD_DO_SET_MODE:
                state.mode = args[1]
                if state.mode == LAND:
                    state.landed_state, state.armed = 1, False
            elif cmd == M.MAV_CMD_COMPONENT_ARM_DISARM:
                state.armed = True
            elif cmd == M.MAV_CMD_NAV_TAKEOFF:
                state.landed_state, p.z = 2, -args[-1]
        def velocity(n,e,yaw):
            p.vx,p.vy,a.yaw = n,e,yaw
        def read(key, age):
            if key == "laser":
                angles = np.deg2rad(np.arange(-180,180))
                directions = a.yaw-angles
                # Rectangular 1 x 3 m space, pad and two indoor cells.
                north,east = np.cos(directions),np.sin(directions)
                dx = np.where(north>0,2.5-p.x,p.x+.5)/np.maximum(abs(north),1e-9)
                dy = np.where(east>0,.5-p.y,p.y+.5)/np.maximum(abs(east),1e-9)
                return clock.t,(angles,np.minimum(dx,dy))
            return clock.t, {"pose":(p.x,p.y,p.z,0,0,a.yaw),"floor":.07-p.z,
                             "vision":([],2.),"uart":True}[key]
        self.io.read.side_effect = read
        self.fc.tick.return_value = None
        self.fc.get.return_value = state
        self.fc.check.return_value = p,a,95
        self.fc.status.side_effect = lambda: (state.armed,state.mode)
        self.fc.cmd.side_effect = command
        self.fc.velocity.side_effect = velocity
        with patch("jetson.flight.now",lambda:clock.t),patch("jetson.runtime.asyncio.sleep",sleep):
            asyncio.run(self.pilot.fly())
        self.assertEqual(self.pilot.phase,"COMPLETE")
        self.assertEqual(len(self.pilot.grid),2)
        self.assertLess(abs(p.x),.07)
        self.assertEqual(state.mode,LAND)
        self.assertFalse(state.armed)
        self.assertEqual(self.pilot.grid[self.pilot.entry]["S"],"exit")

