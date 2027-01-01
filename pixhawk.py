"""Receive-only Pixhawk monitor. Command support exclusively for local SITL."""
import argparse
import math
import time
from pymavlink import mavutil
from airmouse import PAD, LIMIT
from airmouse_demo import simulated_scan

M = mavutil.mavlink


def target_ned(origin, cell):
    return (origin[0] + cell[1] - PAD[1], origin[1] + cell[0] - PAD[0],
            origin[2] - 1.2)


def send_target(mav, system, xyz):
    mav.set_position_target_local_ned_send(
        0, system, 1, M.MAV_FRAME_LOCAL_NED, 3576, *xyz, 0, 0, 0, 0, 0, 0, 0, 0)


class SITL:
    scan = staticmethod(simulated_scan)
    cell = PAD
    landed = True
    abort = recall = False
    start = None

    def __init__(self):
        self.conn = mavutil.mavlink_connection("tcp:127.0.0.1:5762", retries=1,
                                              source_system=246)
        self.mav = self.conn.mav
        hb = self.conn.wait_heartbeat(timeout=8)
        if (not hb or hb.autopilot != M.MAV_AUTOPILOT_ARDUPILOTMEGA or
                hb.type != M.MAV_TYPE_QUADROTOR or hb.get_srcComponent() != 1 or
                hb.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED):
            raise RuntimeError("expected disarmed ArduCopter quad SITL")
        self.system = hb.get_srcSystem()
        self.mav.param_request_read_send(self.system, 1, b"SIM_SPEEDUP", -1)
        self.wait("PARAM_VALUE", lambda p: p.param_id == "SIM_SPEEDUP" and p.param_value == 1)
        for msg, period in [(32, 100000), (1, 500000)]:
            self.command(M.MAV_CMD_SET_MESSAGE_INTERVAL, msg, period)
        self.wait("SYS_STATUS", lambda p: p.battery_remaining > 0)
        self.wait("LOCAL_POSITION_NED")
        self.origin = self.xyz
        self.wait("HEARTBEAT")
        self.guided = self.conn.mode_mapping()["GUIDED"]

    @property
    def seconds(self):
        return time.monotonic() - self.start if self.start else 0

    @property
    def link(self):
        return time.monotonic() - self.last_hb < 3

    def command(self, cmd, *args):
        self.mav.command_long_send(self.system, 1, cmd, 0, *args, *([0] * (7-len(args))))

    def wait(self, kind, ok=lambda m: True, timeout=8, flying=False):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            msg = self.conn.recv_match(blocking=True, timeout=0.25)
            if flying and (not self.link or self.seconds >= LIMIT or
                           time.monotonic() - self.last_battery > 3 or self.battery <= 10):
                raise RuntimeError("SITL telemetry, time or battery limit")
            if not msg or msg.get_srcSystem() != self.system or msg.get_srcComponent() != 1:
                continue
            name = msg.get_type()
            if name == "HEARTBEAT":
                self.last_hb = time.monotonic()
                self.mode = msg.custom_mode
                self.armed = bool(msg.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED)
                if flying and (not self.armed or self.mode != self.guided):
                    raise RuntimeError("simulator left armed GUIDED")
            elif name == "SYS_STATUS":
                self.battery = msg.battery_remaining
                self.last_battery = time.monotonic()
            elif name == "LOCAL_POSITION_NED":
                self.xyz = (msg.x, msg.y, msg.z)
                if not all(map(math.isfinite, self.xyz)):
                    raise RuntimeError("invalid local pose")
                if flying:
                    n, e, d = (v-o for v, o in zip(self.xyz, self.origin))
                    if not (-0.45 <= n <= 15.45 and -2.45 <= e <= 12.45 and
                            -2.0 <= d <= 0.3 and (n >= 0.5 or abs(e) <= 0.45)):
                        raise RuntimeError("SITL boundary exceeded")
            if name == kind and ok(msg):
                return msg
        raise TimeoutError("waiting for " + kind)

    def arrive(self, target):
        def settled(p):
            return math.dist(self.xyz, target) < 0.15 and math.hypot(p.vx, p.vy, p.vz) < 0.2
        self.wait("LOCAL_POSITION_NED", settled, 15, flying=True)

    def takeoff(self):
        self.command(M.MAV_CMD_DO_SET_MODE, M.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, self.guided)
        self.wait("HEARTBEAT", lambda h: self.mode == self.guided and not self.armed)
        self.start = time.monotonic()
        self.landed = False
        self.command(M.MAV_CMD_COMPONENT_ARM_DISARM, 1)
        self.wait("HEARTBEAT", lambda h: self.armed and self.mode == self.guided)
        self.command(M.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 1.2)
        self.arrive(target_ned(self.origin, PAD))

    def goto(self, target):
        xyz = target_ned(self.origin, target)
        send_target(self.mav, self.system, xyz)
        self.arrive(xyz)
        self.cell = target
        return target

    def land(self):
        if self.mode == self.guided:
            self.command(M.MAV_CMD_NAV_LAND)
        self.wait("HEARTBEAT", lambda h: not self.armed, 30)
        self.landed = True


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Read Pixhawk telemetry without flight commands")
    parser.add_argument("endpoint", help="COM port, /dev/ttyACM0 or udpin:127.0.0.1:14551")
    parser.add_argument("--baud", type=int, default=115200)
    args = parser.parse_args()
    conn = mavutil.mavlink_connection(args.endpoint, baud=args.baud)
    while True:
        packet = conn.recv_match(type=["HEARTBEAT", "LOCAL_POSITION_NED", "SYS_STATUS",
                                       "EKF_STATUS_REPORT", "DISTANCE_SENSOR"],
                                 blocking=True, timeout=5)
        print(packet or "No telemetry in 5 seconds", flush=True)
