"""ROS 2 Humble. Run from the AirMouse project root."""
import json
import math
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    cfg = json.loads(Path("jetson/config.json").read_text(encoding="utf-8-sig"))
    oak = Path(get_package_share_directory("depthai_ros_driver"))
    x,y,z = cfg["camera_flu_m"]
    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(oak/"launch/camera.launch.py")),
        launch_arguments={"name":"oak", "parent_frame":"base_link",
                          "camera_model":"OAK-D-LITE", "cam_pos_x":str(x),
                          "cam_pos_y":str(y), "cam_pos_z":str(z),
                          "cam_pitch":str(math.radians(cfg["camera_pitch_deg"])),
                          "params_file":str(oak/"config/rgbd.yaml")}.items())
    odom = Node(package="rtabmap_odom", executable="rgbd_odometry", output="screen",
                parameters=[{"frame_id":"base_link", "odom_frame_id":"odom",
                             "approx_sync":True, "qos":2, "Odom/ResetCountdown":"0",
                             # Refresh reference images early and spread features over the view.
                             "Odom/KeyFrameThr":"0.6", "Odom/VisKeyFrameThr":"300", "OdomF2M/MaxSize":"2000",
                             "Vis/GridRows":"3", "Vis/GridCols":"4"}],
                remappings=[("rgb/image","/oak/rgb/image_raw"),
                            ("depth/image","/oak/stereo/image_raw"),
                            ("rgb/camera_info","/oak/rgb/camera_info")])
    laser = Node(package="ydlidar_ros2_driver", executable="ydlidar_ros2_driver_node",
                 name="ydlidar_ros2_driver_node", output="screen",
                 parameters=[{"port":cfg["laser_port"], "baudrate":128000,
                     "frame_id":"laser_frame", "lidar_type":1, "device_type":0,
                     "sample_rate":5, "abnormal_check_count":4, "fixed_resolution":True,
                     "reversion":True, "inverted":True, "auto_reconnect":True,
                     "isSingleChannel":True, "intensity":False, "support_motor_dtr":False,
                     "angle_max":180.0, "angle_min":-180.0, "range_max":12.0,
                     "range_min":0.1, "frequency":10.0, "invalid_range_is_inf":False}])
    dds = SetEnvironmentVariable("FASTRTPS_DEFAULT_PROFILES_FILE", str(Path("jetson/fastdds.xml").resolve()))
    return LaunchDescription([dds, camera, odom, laser])
