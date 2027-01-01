"""Pixhawk Ethernet link. No parameter writes, no forced arming."""
import os
os.environ["MAVLINK20"] = "1"
import math
from collections import Counter, deque
from time import monotonic as now
from pymavlink import mavutil

M = mavutil.mavlink


class Link:
    def __init__(self, cfg):
        self.system = cfg["system_id"]
        self.conn = mavutil.mavlink_connection(cfg["ethernet"], source_system=cfg["companion_id"],
                                               source_component=191)
        self.mav = self.conn.mav
        self.messages = {}
        self.counts = Counter()
        self.params = {}
        self.last_pose = self.last_hb = self.last_request = -math.inf
        self.requested = False
        self.texts = deque(maxlen=50)
        self.on_text = None

    def cmd(self, number, *params):
        self.mav.command_long_send(self.system, 1, number, 0, *params, *([0]*(7-len(params))))

    def tick(self):
        for _ in range(100):
            msg = self.conn.recv_match(blocking=False)
            if msg is None:
                break
            if msg.get_srcSystem() != self.system or msg.get_srcComponent() != 1:
                continue
            kind = msg.get_type()
            self.counts[kind] += 1
            if kind == "HEARTBEAT" and (msg.autopilot != M.MAV_AUTOPILOT_ARDUPILOTMEGA or
                                         msg.type != M.MAV_TYPE_QUADROTOR):
                raise RuntimeError("not an ArduCopter quad")
            if kind == "PARAM_VALUE":
                self.params[msg.param_id] = msg.param_value
            if kind == "STATUSTEXT":
                self.texts.append((now(), msg.text))
                if self.on_text:
                    self.on_text(msg.text)
            self.messages[kind] = now(), msg
        if "HEARTBEAT" not in self.messages:
            return
        if now()-self.last_hb >= 1:
            self.mav.heartbeat_send(M.MAV_TYPE_ONBOARD_CONTROLLER, M.MAV_AUTOPILOT_INVALID, 0,0,4)
            self.last_hb = now()
        if not self.requested:
            for mid, hz in [(32,20),(30,20),(193,5),(1,2),(245,2)]:
                self.cmd(M.MAV_CMD_SET_MESSAGE_INTERVAL, mid, int(1e6/hz))
            self.requested = True
        if now()-self.last_request > 1:
            for key in list(REQUIRED) + ([] if self.has_checks() else ["ARMING_SKIPCHK","ARMING_CHECK"]):
                if key not in self.params:
                    self.mav.param_request_read_send(self.system, 1, key.encode(), -1)
            self.last_request = now()

    def external(self, stamp, pose):
        if stamp > self.last_pose:
            if hasattr(self, "previous"):
                dt = stamp-self.last_pose
                if math.dist(pose[:3], self.previous[:3]) > .08 + 1.5*dt:
                    raise RuntimeError("odometry discontinuity")
            self.mav.vision_position_estimate_send(int(stamp*1e6), *pose)
            self.last_pose, self.previous = stamp, pose

    def get(self, kind, age):
        stamp, msg = self.messages.get(kind, (-math.inf,None))
        if now()-stamp > age:
            raise TimeoutError("missing Pixhawk " + kind)
        return msg

    def status(self):
        h = self.get("HEARTBEAT", 2.5)
        return bool(h.base_mode & 128), h.custom_mode

    def last_status(self):
        """Last heartbeat however old. Only for deciding whether LAND may still be sent."""
        h = self.messages.get("HEARTBEAT", (0, None))[1]
        return (bool(h.base_mode & 128), h.custom_mode) if h else None

    def why(self, seconds=35):
        """Recent arming complaints, so a refusal is reported with its reason."""
        said = [t for stamp, t in self.texts if now()-stamp < seconds and t.startswith(("Arm:", "PreArm:"))]
        return "; ".join(dict.fromkeys(said[-4:]))

    def prearm(self):
        s = self.get("SYS_STATUS", 2)
        bit = M.MAV_SYS_STATUS_PREARM_CHECK
        if s.onboard_control_sensors_present & bit and not s.onboard_control_sensors_health & bit:
            raise RuntimeError("Pixhawk prearm checks failing. " + (self.why() or "Reason not received yet"))

    def has_checks(self):
        return "ARMING_SKIPCHK" in self.params or "ARMING_CHECK" in self.params

    def check(self):
        checks_ok = (self.params["ARMING_SKIPCHK"] == 0 if "ARMING_SKIPCHK" in self.params
                     else self.params.get("ARMING_CHECK") == 1)
        if not checks_ok:
            raise RuntimeError("full arming checks not confirmed")
        for key, expected in REQUIRED.items():
            if self.params.get(key) not in expected:
                raise RuntimeError(f"{key} expected {expected}, received {self.params.get(key)}")
        flags = self.get("EKF_STATUS_REPORT", 1).flags
        if (flags & (M.EKF_CONST_POS_MODE | M.EKF_UNINITIALIZED | M.EKF_GPS_GLITCHING)
                or flags & 7 != 7 or not flags & 24 or not flags & 96):
            hint = ("" if "GPS_GLOBAL_ORIGIN" in self.messages else
                    ". If this persists, set the EKF origin in Mission Planner")
            raise RuntimeError(f"EKF not ready, flags {flags}{hint}")
        p = self.get("LOCAL_POSITION_NED", .3)
        a = self.get("ATTITUDE", .3)
        if not all(map(math.isfinite, (p.x,p.y,p.z,p.vx,p.vy,p.vz,a.roll,a.pitch,a.yaw))):
            raise RuntimeError("invalid EKF data")
        if max(abs(a.roll),abs(a.pitch)) > .35:
            raise RuntimeError("excessive tilt")
        b = self.get("SYS_STATUS", 2).battery_remaining
        if not 15 < b <= 100:
            raise RuntimeError("critical or unavailable battery")
        return p, a, b

    def velocity(self, north, east, yaw):
        # Use NED velocity and absolute yaw. Ignore position, acceleration and yaw rate.
        self.mav.set_position_target_local_ned_send(0,self.system,1,M.MAV_FRAME_LOCAL_NED,
                                                     2503,0,0,0,north,east,0,0,0,0,yaw,0)


REQUIRED = {"VISO_TYPE": (3,), "EK3_SRC1_POSXY": (6,), "EK3_SRC1_VELXY": (0,),
            "EK3_SRC1_POSZ": (1,6), "EK3_SRC1_VELZ": (0,), "EK3_SRC1_YAW": (6,),
            "AHRS_EKF_TYPE": (3,)}
