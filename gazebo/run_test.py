"""Fly the unmodified jetson.flight program against ArduCopter SITL and Gazebo, then score it.

Run inside Ubuntu:  source /opt/ros/humble/setup.bash; python3 run_test.py normal
Simulation only: it talks to 127.0.0.1 and never opens a real Pixhawk or serial device.
"""
import argparse
import csv
import glob
import json
import math
import os
import shutil
import signal
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path

os.environ["MAVLINK20"] = "1"
from pymavlink import mavutil

HERE = Path(__file__).resolve().parent
SIM = Path("/opt/airmouse-sim")
GUARD, MARGIN = .355, .05      # Iris rotor discs reach 0.355 m from the centre
SCENARIOS = {
    "normal": {},
    "vo": dict(odom="rtabmap"),
    "lost": dict(odom="rtabmap", kill_odometry=True),     # tracker dies in flight and never returns
    "jump": dict(bad_odometry=True),                      # tracker stops, then returns in the wrong place
    "hall": dict(world=["--hall", "15"]),
    "low": dict(world=["--low"]),
    "heartbeat": dict(drop_heartbeat=True),
    "survivor": dict(world=["--person", "8,0"]),
    "crew": dict(world=["--person", "7,-2.4"]),
}


class Proxy(threading.Thread):
    """UDP relay between SITL and the companion. Can drop only the autopilot's heartbeats."""
    def __init__(self):
        super().__init__(daemon=True)
        self.fc = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.fc.bind(("127.0.0.1", 14650))
        self.app = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.app.bind(("127.0.0.1", 14652))
        self.peer = None
        self.drop = False
        self.commands = []

    def run(self):
        threading.Thread(target=self.up, daemon=True).start()
        parser = mavutil.mavlink.MAVLink(None)
        parser.robust_parsing = True
        while True:
            data, self.peer = self.fc.recvfrom(4096)
            if self.drop:
                data = b"".join(bytes(m.get_msgbuf()) for m in parser.parse_buffer(data) or []
                                if m.get_type() != "HEARTBEAT")
            if data:
                self.app.sendto(data, ("127.0.0.1", 14551))

    def up(self):
        parser = mavutil.mavlink.MAVLink(None)
        parser.robust_parsing = True
        while True:
            try:
                data, _ = self.app.recvfrom(4096)
            except ConnectionError:
                continue        # companion not listening yet
            for m in parser.parse_buffer(data) or []:
                if m.get_type() == "COMMAND_LONG" and m.command in (176, 400, 22):
                    self.commands.append((time.time(), m.command, m.param1, m.param2))
            if self.peer:
                self.fc.sendto(data, self.peer)


class Ground(threading.Thread):
    """Minimal ground station on SITL's own port: sets the EKF origin and records messages."""
    def __init__(self):
        super().__init__(daemon=True)
        self.text, self.modes, self.origin, self.armed, self.error = [], [], False, None, None
        self.stop = False

    def run(self):
        try:
            c = mavutil.mavlink_connection("tcp:127.0.0.1:5760", source_system=255, retries=30)
            last = 0
            self.conn = c
            while not self.stop:
                m = c.recv_match(blocking=True, timeout=.2)
                if time.time() - last > 1:
                    last = time.time()
                    c.mav.heartbeat_send(6, 8, 0, 0, 4)
                    if not self.origin:
                        c.mav.set_gps_global_origin_send(1, -353632620, 1491652370, 584000)
                        c.mav.command_long_send(1, 1, 512, 0, 49, 0, 0, 0, 0, 0, 0)
                if m is None or m.get_srcSystem() != 1:
                    continue
                kind = m.get_type()
                if kind == "STATUSTEXT":
                    self.text.append((time.time(), m.text))
                elif kind == "GPS_GLOBAL_ORIGIN":
                    self.origin = True
                elif kind == "HEARTBEAT" and m.get_srcComponent() == 1:
                    s = (bool(m.base_mode & 128), m.custom_mode)
                    if not self.modes or self.modes[-1][1:] != s:
                        self.modes.append((time.time(), *s))
                    self.armed = s[0]
        except Exception as e:
            self.error = repr(e)


def clearance(x, y, walls):
    """Distance from the aircraft centre to the nearest wall box."""
    return min((math.hypot(max(a - x, 0, x - c), max(b - y, 0, y - d)) for a, b, c, d in walls), default=99)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("scenario", choices=SCENARIOS)
    p.add_argument("--maze", default="loop")
    p.add_argument("--code", default=str(HERE.parent), help="project folder to test")
    p.add_argument("--limit", type=float, default=420, help="wall seconds before giving up")
    p.add_argument("--fix-camera-offset", action="store_true",
                   help="in the test copy only, measure forward depth from the aircraft centre")
    p.add_argument("--fault-after", type=float, default=30, help="seconds after arming for lost and jump")
    p.add_argument("--sensors-only", action="store_true", help="start sensors, report rates, do not fly")
    a = p.parse_args()
    sc = SCENARIOS[a.scenario]
    odom = sc.get("odom", "truth")
    out = Path("/opt/airmouse-sim/runs") / f"{a.scenario}-{time.strftime('%H%M%S')}"
    out.mkdir(parents=True)

    # Copy the project so the test configuration never touches the original.
    code = out / "code"
    code.mkdir()
    for f in ("airmouse_demo.py", "sensors.py"):
        shutil.copy(Path(a.code) / f, code)
    shutil.copytree(Path(a.code) / "jetson", code / "jetson", ignore=shutil.ignore_patterns("__pycache__"))
    cfg_path = code / "jetson/config.json"
    cfg = json.loads(cfg_path.read_text(encoding="utf-8-sig"))
    cfg.update(ethernet="udpin:127.0.0.1:14551", tf_port=str(out / "tfluna"), laser_port="unused",
               camera_flu_m=[.17, 0, 0], guard_radius_m=GUARD, margin_m=MARGIN, wall_thickness_m=.05, tf_pad_m=.145,
               endurance_s=900, launch_battery_pct=70)
    cfg_path.write_text(json.dumps(cfg, indent=2))

    if a.fix_camera_offset:      # only meaningful for the code as it was before the fixes
        fp = code / "jetson/flight.py"
        old = '(self.points,self.ahead) = self.io.read("vision", .60)\n'
        text = fp.read_text(encoding="utf-8")
        assert text.count(old) == 1, "flight.py changed, update --fix-camera-offset"
        fp.write_text(text.replace(old, old + '        self.ahead += self.cfg["camera_flu_m"][0]\n'), encoding="utf-8")

    subprocess.run([sys.executable, HERE / "make_world.py", out / "world", "--maze", a.maze, *sc.get("world", [])], check=True)
    env = dict(os.environ, GZ_SIM_SYSTEM_PLUGIN_PATH=str(SIM / "ardupilot_gazebo/build"),
               GZ_SIM_RESOURCE_PATH=str(SIM / "ardupilot_gazebo/models"), GZ_PARTITION="airmouse",
               ROS_DOMAIN_ID="42", PYTHONUNBUFFERED="1",
               # WSL: render on the NVIDIA card. Without this the simulator runs at about 9% speed.
               DISPLAY=os.environ.get("DISPLAY", ":0"), GALLIUM_DRIVER="d3d12",
               MESA_D3D12_DEFAULT_ADAPTER_NAME="NVIDIA",
               LD_LIBRARY_PATH=os.environ.get("LD_LIBRARY_PATH", "") + ":/usr/lib/wsl/lib")
    # Camera frames are ~0.9 MB. Default socket buffers lose them and starve the vision input.
    for key in ("net.core.rmem_max", "net.core.rmem_default", "net.core.wmem_max", "net.core.wmem_default"):
        subprocess.run(["sysctl", "-qw", f"{key}=16777216"], check=False)
    if (code / "jetson/fastdds.xml").exists():
        env["FASTRTPS_DEFAULT_PROFILES_FILE"] = str(code / "jetson/fastdds.xml")
    procs = {}

    def start(name, cmd, cwd=out):
        log = open(out / f"{name}.log", "w")
        procs[name] = subprocess.Popen([str(c) for c in cmd], cwd=cwd, env=env, stdout=log,
                                       stderr=subprocess.STDOUT, start_new_session=True)

    signal.signal(signal.SIGTERM, lambda *_: sys.exit(1))
    result = dict(scenario=a.scenario, camera_offset_fixed=a.fix_camera_offset, odometry=odom, folder=str(out))
    try:
        start("gz", ["gz", "sim", "-s", "-r", "-v2", out / "world/airmouse.sdf"])
        G, R = "gz.msgs.", "sensor_msgs/msg/"
        start("bridge", ["ros2", "run", "ros_gz_bridge", "parameter_bridge",
                         f"/sim/scan@{R}LaserScan[{G}LaserScan", f"/sim/floor@{R}LaserScan[{G}LaserScan",
                         f"/sim/oak/image@{R}Image[{G}Image", f"/sim/oak/depth_image@{R}Image[{G}Image",
                         f"/sim/oak/camera_info@{R}CameraInfo[{G}CameraInfo",
                         f"/sim/truth@nav_msgs/msg/Odometry[{G}Odometry"])
        start("adapter", [sys.executable, HERE / "sensor_adapter.py", "--out", out, "--port", out / "tfluna", "--odom", odom])
        if odom == "rtabmap":
            # base_link -> optical frame: 10 degrees nose down, then the optical axis convention
            start("tf1", ["ros2", "run", "tf2_ros", "static_transform_publisher", "--x", ".17", "--pitch", str(math.radians(10)),
                          "--frame-id", "base_link", "--child-frame-id", "oak_frame"])
            start("tf2", ["ros2", "run", "tf2_ros", "static_transform_publisher", "--roll", str(-math.pi / 2), "--yaw", str(-math.pi / 2),
                          "--frame-id", "oak_frame", "--child-frame-id", "oak_rgb_camera_optical_frame"])
            start("vo", ["ros2", "run", "rtabmap_odom", "rgbd_odometry", "--ros-args", "-p", "frame_id:=base_link",
                         "-p", "odom_frame_id:=odom", "-p", "approx_sync:=true", "-p", "qos:=1",
                         "-p", "Odom/ResetCountdown:='0'",
                         "-p", "Odom/KeyFrameThr:='0.6'", "-p", "Odom/VisKeyFrameThr:='300'", "-p", "OdomF2M/MaxSize:='2000'", "-p", "Vis/GridRows:='3'", "-p", "Vis/GridCols:='4'", "-r", "rgb/image:=/oak/rgb/image_raw",
                         "-r", "depth/image:=/oak/stereo/image_raw", "-r", "rgb/camera_info:=/oak/rgb/camera_info"])
        proxy = Proxy()
        proxy.start()
        (out / "sitl").mkdir()
        start("sitl", [SIM / "sitl/arducopter", "--model", "JSON", "--speedup", "1", "--wipe",
                       "--defaults", f"{HERE}/copter.parm,{HERE}/airmouse.parm", "--serial0", "tcp:0",
                       "--serial1", "udpclient:127.0.0.1:14650", "--home", "-35.363262,149.165237,584,0"], out / "sitl")
        time.sleep(3)
        gcs = Ground()
        gcs.start()
        t0 = time.time()
        while time.time() - t0 < 40 and not (gcs.origin and (out / "truth.csv").exists()
                                             and len((out / "truth.csv").read_text().splitlines()) > 100):
            time.sleep(.5)
        result["origin_set"] = gcs.origin
        if procs["gz"].poll() is not None:
            print("GAZEBO_CRASHED")      # WSL graphics driver fault, says nothing about the flight code
            sys.exit(3)
        if a.sensors_only:
            jobs = {t: subprocess.Popen(["timeout", "-s", "INT", "9", "ros2", "topic", "hz", t], env=env,
                                        stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
                    for t in ("/scan", "/oak/rgb/image_raw", "/oak/stereo/image_raw", "/oak/rgb/camera_info", "/odom")}
            for t, j in jobs.items():
                lines = [l for l in j.communicate()[0].splitlines() if "average" in l]
                result[t] = lines[-1] if lines else "no messages"
            result["autopilot_text"] = [t for _, t in gcs.text][-12:]
            result["gcs_error"] = gcs.error
        else:
            # ArduPilot wants about 10 s of steady accelerometer data before it will arm
            time.sleep(max(0, 25 - (time.time() - t0)))
            start("flight", [sys.executable, "-m", "jetson.flight", "fly"], code)
            t0, up = time.time(), None
            while time.time() - t0 < a.limit:
                time.sleep(.5)
                if up is None and gcs.modes and gcs.armed:
                    up = time.time()
                if sc.get("drop_heartbeat") and up and not proxy.drop and time.time() - up > 25:
                    proxy.drop = True
                    result["heartbeat_dropped_s_after_arming"] = round(time.time() - up, 1)
                if up and time.time() - up > a.fault_after and "odometry_fault_s_after_arming" not in result:
                    if sc.get("kill_odometry"):
                        os.killpg(procs["vo"].pid, signal.SIGKILL)
                    elif sc.get("bad_odometry"):
                        (out / "odometry_fault").touch()
                    if sc.get("kill_odometry") or sc.get("bad_odometry"):
                        result["odometry_fault_s_after_arming"] = round(time.time() - up, 1)
                if procs["gz"].poll() is not None:
                    print("GAZEBO_CRASHED")
                    sys.exit(3)
                if procs["flight"].poll() is not None:
                    break
            result["flight_exit"] = procs["flight"].poll()
            result["ended_s"] = round(time.time() - t0)
            time.sleep(6)       # see what the aircraft does once the program has gone
        if procs["gz"].poll() is not None:
            print("GAZEBO_CRASHED")
            sys.exit(3)
        result["dead"] = [k for k, v in procs.items() if v.poll() not in (None, 0) and k != "flight"]
    finally:
        if "gcs" in locals():
            gcs.stop = True
            time.sleep(.5)
        for q in reversed(list(procs.values())):
            try:
                os.killpg(q.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
        time.sleep(2)
        for q in procs.values():
            try:
                os.killpg(q.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass

    rows = [[float(v) for v in r] for r in list(csv.reader(open(out / "truth.csv")))[1:] if len(r) == 6]
    if len(rows) > 50:
        mid = rows[len(rows) // 4]
        dw, ds = rows[-1][0] - mid[0], rows[-1][1] - mid[1]
        layout = json.loads((out / "world/layout.json").read_text())
        air = [r for r in rows if r[4] - rows[0][4] > .4]
        result.update(real_time_factor=round(ds / dw, 3), final_xyz=[round(v, 2) for v in rows[-1][2:5]],
                      max_height=round(max(r[4] for r in rows) - rows[0][4], 2),
                      still_airborne=rows[-1][4] - rows[0][4] > .3,
                      min_wall_gap_beyond_rotors=round(min(clearance(r[2], r[3], layout["walls"]) for r in air) - GUARD, 3) if air else None,
                      cells_in_maze=len(layout["cells"]))
    logs = glob.glob(str(code / "logs/airmouse-*.jsonl"))
    if logs:
        ev = [json.loads(l) for l in open(logs[0])]
        dec = [e for e in ev if e["event"] == "decision"]
        tel = [e for e in ev if e["event"] == "telemetry"]
        result.update(phases=[e["phase"] for e in ev if e["event"] == "phase"],
                      faults=[(e["phase"], e["reason"]) for e in ev if e["event"] == "fault"],
                      waits=[e["reason"] for e in ev if e["event"] == "preflight_wait"][-4:],
                      cells_scanned=dec[-1]["scanned_cells"] if dec else 0,
                      notes=[(e["event"], e.get("reason") or e.get("cell")) for e in ev
                             if e["event"] in ("hold", "leg_refused", "retreat", "survivor")][:12],
                      ignored_detections=sum(e["event"] == "detection_ignored" for e in ev),
                      survivors=dec[-1]["survivor_cells"] if dec else [],
                      return_reason=dec[-1]["return_reason"] if dec else None,
                      hz=tel[-1]["hz"] if tel else None, skipped=tel[-1]["skipped"] if tel else None)
    if not a.sensors_only:
        result.update(land_command_sent=any(c[1] == 176 and c[3] == 9 for c in proxy.commands),
                      modes=[(round(t - t0, 1), "ARMED" if s else "disarmed", m) for t, s, m in gcs.modes],
                      autopilot_text=[t for _, t in gcs.text][-12:], gcs_error=gcs.error)
    (out / "result.json").write_text(json.dumps(result, indent=2))
    print(json.dumps(result, indent=1))


if __name__ == "__main__":
    main()
