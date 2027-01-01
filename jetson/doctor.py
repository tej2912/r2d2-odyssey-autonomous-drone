"""No hardware writes. Run with the system Python on the Jetson."""
import glob
import importlib.util
import os
import platform
import shutil
import subprocess
from pathlib import Path

print(platform.platform(), platform.python_version(), os.environ.get("ROS_DISTRO"))
for name in ("/etc/nv_tegra_release", "/etc/os-release", "/proc/device-tree/model"):
    if Path(name).exists():
        print(Path(name).read_text(errors="replace").strip())
for cmd in (["dpkg-query","-W","nvidia-jetpack","nvidia-l4t-core"],["ip","-brief","address"],
            ["lsusb"],["ros2","topic","list"]):
    try:
        if not shutil.which(cmd[0]):
            print(cmd[0], "unavailable on this host")
            continue
        subprocess.run(cmd,timeout=8)
    except (OSError,subprocess.TimeoutExpired) as e:
        print(e)
for name in ("rclpy","cv_bridge","message_filters","cv2","numpy","serial","pymavlink"):
    print(name,"ok" if importlib.util.find_spec(name) else "missing")
for port in glob.glob("/dev/serial/by-id/*"):
    print(port,os.path.realpath(port), "accessible" if os.access(port,os.R_OK|os.W_OK) else "check permissions")
