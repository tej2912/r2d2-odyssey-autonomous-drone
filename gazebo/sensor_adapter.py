"""Make Gazebo sensors look like the Jetson's hardware.

  /sim/scan          -> /scan                    (X4 Pro)
  /sim/oak/*         -> /oak/rgb/*, /oak/stereo/image_raw as aligned 16UC1 millimetres (OAK-D Lite)
  /sim/floor         -> nine-byte Benewake frames at 100 Hz on a pseudo serial port (TF-Luna)
  /sim/truth         -> truth.csv, and /odom when --odom truth

Messages are re-stamped with wall time because the flight program compares stamps with the
system clock. That is only valid while Gazebo runs near real time, so the rate is recorded.
"""
import argparse
import csv
import math
import os
import threading
import time
import tty

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data as qos
from sensor_msgs.msg import CameraInfo, Image, LaserScan


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--out", required=True)
    p.add_argument("--port", required=True, help="path to create for the simulated TF-Luna port")
    p.add_argument("--odom", choices=["truth", "rtabmap"], default="truth")
    p.add_argument("--noise", type=float, default=.004, help="truth odometry noise, m")
    a = p.parse_args()
    rclpy.init()
    node = rclpy.create_node("sim_sensor_adapter")
    rng = np.random.default_rng(1)
    state = dict(floor=None, start=None)
    out = open(os.path.join(a.out, "truth.csv"), "w", newline="", buffering=1)
    rows = csv.writer(out)
    rows.writerow("wall sim x y z yaw".split())

    pub = {t: node.create_publisher(k, t, 10) for t, k in {
        "/scan": LaserScan, "/oak/rgb/image_raw": Image, "/oak/stereo/image_raw": Image,
        "/oak/rgb/camera_info": CameraInfo}.items()}
    odom_pub = node.create_publisher(Odometry, "/odom", qos) if a.odom == "truth" else None

    def stamped(msg, frame):
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.header.frame_id = frame
        return msg

    def scan(m):
        pub["/scan"].publish(stamped(m, "laser_frame"))

    # Pair RGB and depth by simulation time, then give both one wall stamp.
    pending = {}

    def pair(kind, m):
        key = (m.header.stamp.sec, m.header.stamp.nanosec)
        got = pending.setdefault(key, {})
        got[kind] = m
        if len(got) == 3:
            now = node.get_clock().now().to_msg()
            for msg in got.values():
                msg.header.stamp, msg.header.frame_id = now, "oak_rgb_camera_optical_frame"
            pub["/oak/rgb/camera_info"].publish(got["info"])
            pub["/oak/rgb/image_raw"].publish(got["rgb"])
            pub["/oak/stereo/image_raw"].publish(got["depth"])
            pending.clear()
        elif len(pending) > 6:
            pending.pop(next(iter(pending)))

    def depth(m):
        d = np.frombuffer(m.data, np.float32).reshape(m.height, m.width)
        good = np.isfinite(d) & (d > .2) & (d < 12)
        mm = np.where(good, d * 1000, 0).astype(np.uint16)
        q = Image(header=m.header, height=m.height, width=m.width, encoding="16UC1", step=2 * m.width)
        q.data = mm.tobytes()
        pair("depth", q)

    def floor(m):
        v = [r for r in m.ranges if math.isfinite(r)]
        state["floor"] = (time.monotonic(), float(np.median(v))) if v else None

    def truth(m):
        q, t = m.pose.pose.orientation, m.pose.pose.position
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        sim = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        rows.writerow([f"{time.time():.3f}", f"{sim:.3f}", *(f"{v:.4f}" for v in (t.x, t.y, t.z, yaw))])
        if not odom_pub:
            return
        if state["start"] is None:
            state["start"] = (t.x, t.y, t.z, yaw)
        x0, y0, z0, h = state["start"]
        c, s = math.cos(h), math.sin(h)
        o = Odometry()
        stamped(o, "odom")
        o.child_frame_id = "base_link"
        n = rng.normal(0, a.noise, 3)
        o.pose.pose.position.x = c * (t.x - x0) + s * (t.y - y0) + n[0]
        o.pose.pose.position.y = -s * (t.x - x0) + c * (t.y - y0) + n[1]
        o.pose.pose.position.z = t.z - z0 + n[2]
        # rotate the attitude into the start frame: q_out = q_yaw(-h) * q
        ch, sh = math.cos(-h / 2), math.sin(-h / 2)
        r = o.pose.pose.orientation
        r.w, r.x = ch * q.w - sh * q.z, ch * q.x - sh * q.y
        r.y, r.z = ch * q.y + sh * q.x, ch * q.z + sh * q.w
        for i in (0, 7, 14, 21, 28, 35):
            o.pose.covariance[i] = 1e-4
        if os.path.exists(os.path.join(a.out, "odometry_fault")):
            # As seen in one flight: silent for 0.4 s, then back 13 cm east and 6 degrees left of the truth
            state.setdefault("fault", sim)
            if sim - state["fault"] < .4:
                return
            o.pose.pose.position.y -= .13
            ch, sh = math.cos(math.radians(3)), math.sin(math.radians(3))
            r.w, r.x, r.y, r.z = ch * r.w - sh * r.z, ch * r.x - sh * r.y, ch * r.y + sh * r.x, ch * r.z + sh * r.w
        odom_pub.publish(o)

    # Gazebo -> adapter is only plumbing, so it must not drop frames. The Jetson-facing topics stay best effort.
    subs = [node.create_subscription(LaserScan, "/sim/scan", scan, 10),
            node.create_subscription(LaserScan, "/sim/floor", floor, 10),
            node.create_subscription(Image, "/sim/oak/image", lambda m: pair("rgb", m), 10),
            node.create_subscription(Image, "/sim/oak/depth_image", depth, 10),
            node.create_subscription(CameraInfo, "/sim/oak/camera_info", lambda m: pair("info", m), 10),
            node.create_subscription(Odometry, "/sim/truth", truth, 10)]

    master, slave = os.openpty()
    tty.setraw(slave)
    if os.path.lexists(a.port):
        os.unlink(a.port)
    os.symlink(os.ttyname(slave), a.port)
    os.set_blocking(master, False)

    def uart():
        while True:
            time.sleep(.01)
            f = state["floor"]
            ok = f and time.monotonic() - f[0] < .1
            cm = round(f[1] * 100) if ok else 0
            strength = 2000 if ok else 0
            b = bytes([0x59, 0x59, cm & 255, cm >> 8, strength & 255, strength >> 8, 0, 8])
            try:
                os.write(master, b + bytes([sum(b) % 256]))
            except BlockingIOError:
                pass    # nobody is reading the port yet
    threading.Thread(target=uart, daemon=True).start()
    print("adapter ready", flush=True)
    rclpy.spin(node)


if __name__ == "__main__":
    main()
