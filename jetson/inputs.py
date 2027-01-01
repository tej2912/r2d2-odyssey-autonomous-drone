"""Hardware input adapters. Coordinates in metres, radians and monotonic seconds."""
import math
from collections import Counter
import os
from pathlib import Path
import threading
import time
import numpy as np
from sensors import benewake_metres

now = time.monotonic


def frd_pose(pose):
    p, q = pose.position, pose.orientation
    x, y, z, w = q.x, q.y, q.z, q.w
    if not .99 < math.hypot(x, y, z, w) < 1.01:
        raise ValueError("lost RGB-D tracking")
    roll = math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y))
    pitch = math.asin(max(-1., min(1., 2*(w*y-z*x))))
    yaw = math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))
    return p.x, -p.y, -p.z, roll, -pitch, -yaw


def frames(buffer):
    while len(buffer) >= 9:
        if buffer[:2] == b"YY" and sum(buffer[:8]) % 256 == buffer[8]:
            yield bytes(buffer[:9])
            del buffer[:9]
        else:
            del buffer[0]


def classify(scan, heading, clearance, length=1.0, known=None, left=0.):
    """Polar scan in body axes, positive counterclockwise. Heading clockwise.
    known is an optional (heading, half width) sector already flown through, such as
    the doorway to an open hall, where beams without a return are not a fault.
    left is how far the line to be flown lies to the left of the scanner.
    """
    angles, distances = scan
    a = np.arctan2(np.sin(angles+heading), np.cos(angles+heading))
    valid = np.isfinite(distances) & (distances > 0)
    covered = valid
    if known is not None:
        b = np.arctan2(np.sin(angles+known[0]), np.cos(angles+known[0]))
        covered = valid | (abs(b) <= known[1])
    cover = np.sort(a[covered & (abs(a) <= math.pi/2)])
    gaps = np.diff(np.r_[-math.pi/2, cover, math.pi/2])
    if max(gaps) > math.radians(6):
        return "unknown"
    front = distances * np.cos(a)
    side = distances * np.sin(a) - left
    obstruction = valid & (abs(side) <= clearance) & (front > 0) & (front <= length+clearance)
    return "wall" if obstruction.any() else "open"


def grid_error(scan, x, y, yaw, thickness=0.):
    """Compare straight lidar walls with the one metre grid they must lie on.
    Returns position error east, position error north and heading error of the given
    pose. An entry is None when too few walls constrain it. Curved, slanted and
    off-grid returns such as people or the hall outside are left out.
    """
    angles, d = scan
    k = max(2, 2*round(math.radians(4)/max(1e-3, abs(float(angles[1]-angles[0])))))
    if len(d) <= k:
        return None, None, None
    ok = np.isfinite(d) & (d < 3)
    b = yaw-angles
    gx, gy = x+np.where(ok, d, 0)*np.sin(b), y+np.where(ok, d, 0)*np.cos(b)
    ax, ay, cx, cy, mx, my = gx[:-k], gy[:-k], gx[k:], gy[k:], gx[k//2:-(k//2)], gy[k//2:-(k//2)]
    dx, dy = cx-ax, cy-ay
    span = np.hypot(dx, dy)
    use = ok[:-k] & ok[k:] & ok[k//2:-(k//2)] & (span > .04) & (span < 1)
    bend = abs((mx-ax)*dy-(my-ay)*dx)/np.maximum(span, 1e-6)
    turn = (np.arctan2(dx, dy)+math.pi/4) % (math.pi/2) - math.pi/4
    inside = (mx > -.7) & (mx < 14.7) & (my > -.7) & (my < 14.7)
    use &= (bend < .02) & (abs(turn) < .25) & inside
    def offset(along, own, wall):
        line = np.round(along-.5)+.5
        r = along - (line-np.sign(line-own)*thickness/2)
        r = r[use & wall & (abs(r) < .2)]
        return float(np.median(r)) if len(r) >= 6 else None
    vertical = abs(dy) > abs(dx)
    long = turn[use & (span > .08)]
    return (offset(mx, x, vertical), offset(my, y, ~vertical),
            float(np.median(long)) if len(long) >= 12 else None)


def person_sized(pixels, z_mm, focal, limits=(.8, 2.6)):
    """Real height of a detection box. Rejects wall texture seen from close up."""
    return limits[0] <= pixels*z_mm/focal/1000 <= limits[1]


class Inputs:
    def __init__(self, cfg):
        # Must be set before rclpy starts. Without it camera frames are dropped, see fastdds.xml.
        os.environ.setdefault("FASTRTPS_DEFAULT_PROFILES_FILE", str(Path(__file__).with_name("fastdds.xml").resolve()))
        import rclpy
        import serial
        import message_filters
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import LaserScan, Image, CameraInfo
        from rclpy.qos import qos_profile_sensor_data as qos
        from cv_bridge import CvBridge
        from rclpy.signals import SignalHandlerOptions
        self.cfg = cfg
        self.closing = False
        self.samples = {}
        self.counts = Counter()
        self.error = None
        self.bridge = CvBridge()
        self.uart = serial.Serial(cfg["tf_port"], 115200, timeout=.05)
        # The flight program owns Ctrl+C. ROS must keep delivering sensors during the landing.
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        node = self.node = rclpy.create_node("airmouse_inputs")
        node.create_subscription(Odometry, "/odom", self.odom, qos)
        node.create_subscription(LaserScan, "/scan", self.laser, qos)
        node.create_subscription(CameraInfo, "/oak/rgb/camera_info", self.info, qos)
        self.subs = [message_filters.Subscriber(node, Image, name, qos_profile=qos)
                     for name in ("/oak/rgb/image_raw", "/oak/stereo/image_raw")]
        self.sync = message_filters.ApproximateTimeSynchronizer(self.subs, 4, .04)
        self.sync.registerCallback(self.images)
        self.threads = [threading.Thread(target=self.worker, args=(fn,), daemon=True)
                        for fn in (self.range_loop, self.vision, lambda: rclpy.spin(node))]
        for thread in self.threads:
            thread.start()

    def close(self):
        """Stop the workers before Python exits, otherwise the ROS thread aborts the process."""
        import rclpy
        self.closing = True
        if rclpy.ok():
            rclpy.shutdown()
        for thread in self.threads:
            thread.join(2)
        self.uart.close()

    def worker(self, fn):
        try:
            fn()
        except Exception as e:
            if not self.closing:
                self.error = repr(e)

    def stamp(self, msg):
        t = msg.header.stamp
        age = time.time() - (t.sec + t.nanosec * 1e-9)
        if age < -.05:
            raise ValueError("sensor clock mismatch")
        return now() - age

    def odom(self, msg):
        if msg.child_frame_id != "base_link":
            raise ValueError("RGBD odometry must use base_link")
        cov = msg.pose.covariance
        if not all(0 <= cov[i] <= .04 for i in (0, 7, 14, 35)):
            self.samples.pop("pose", None)
            return
        pose = frd_pose(msg.pose.pose)
        if not all(map(math.isfinite, pose)):
            raise ValueError("invalid odometry")
        self.samples["pose"] = self.stamp(msg), pose
        self.counts["pose"] += 1

    def laser(self, msg):
        d = np.array(msg.ranges, dtype=float)
        d[(d < msg.range_min) | (d > msg.range_max)] = np.nan
        a = msg.angle_min + np.arange(len(d))*msg.angle_increment + self.cfg["laser_yaw_rad"]
        self.samples["laser"] = self.stamp(msg), (a, d)
        self.counts["laser"] += 1

    def info(self, msg):
        self.intrinsics = (msg.width, msg.height, *[msg.k[i] for i in (0,4,2,5)])

    def images(self, rgb, depth):
        if hasattr(self, "intrinsics"):
            self.samples["images"] = min(self.stamp(rgb), self.stamp(depth)), (rgb, depth, self.intrinsics)
            self.counts["images"] += 1

    def range_loop(self):
        buf = bytearray()
        while not self.closing:
            buf.extend(self.uart.read(max(1, self.uart.in_waiting)))
            for frame in frames(buf):
                self.samples["uart"] = now(), True
                self.counts["uart"] += 1
                try:
                    self.samples["floor"] = now(), benewake_metres(frame)
                    self.counts["floor"] += 1
                except ValueError:
                    continue

    def vision(self):
        import cv2
        hog = cv2.HOGDescriptor()
        hog.setSVMDetector(cv2.HOGDescriptor_getDefaultPeopleDetector())
        last = None
        while not self.closing:
            time.sleep(.01)
            stamp, data = self.samples.get("images", (None, None))
            if stamp == last:
                continue
            last = stamp
            rgb, depth, (w,h,fx,fy,cx,cy) = data
            img = self.bridge.imgmsg_to_cv2(rgb, "bgr8")
            if depth.encoding != "16UC1" or img.shape[:2] != (h,w):
                raise ValueError("expected aligned uint16 millimetres and matching RGB intrinsics")
            mm = self.bridge.imgmsg_to_cv2(depth, "passthrough")
            if abs(mm.shape[1]/mm.shape[0] - w/h) > .01:
                raise ValueError("depth must be registered to RGB")
            small = cv2.resize(img, (640, round(640*h/w)))
            boxes, _ = hog.detectMultiScale(small, winStride=(8,8), padding=(8,8), scale=1.08)
            points = []
            for x,y,bw,bh in boxes:
                u,v = (x+bw/2)*w/640, (y+bh*.45)*w/640
                i,j = int(v*mm.shape[0]/h), int(u*mm.shape[1]/w)
                roi = mm[max(0,i-5):i+6, max(0,j-5):j+6]
                valid = roi[(roi > 300) & (roi < 6000)]
                if len(valid) >= 30:
                    z = float(np.median(valid))
                    if person_sized(bh*w/640, z, fy, self.cfg.get("person_height_m", (.8, 2.6))):
                        points.append(((u-cx)*z/fx, (v-cy)*z/fy, z))
                else:
                    points.append(None)
            centre = mm[mm.shape[0]//3:2*mm.shape[0]//3, mm.shape[1]//3:2*mm.shape[1]//3]
            valid = centre[centre > 0]
            ahead = float(np.percentile(valid, 3))/1000 if len(valid) > centre.size*.25 else 0.
            self.samples["vision"] = stamp, (points, ahead)
            self.counts["vision"] += 1
            self.samples["jpeg"] = stamp, cv2.imencode(".jpg", small)[1].tobytes()

    def read(self, key, age):
        if self.error:
            raise RuntimeError(self.error)
        stamp, value = self.samples.get(key, (-math.inf, None))
        if now() - stamp > age:
            raise TimeoutError("stale or missing " + key)
        return stamp, value
