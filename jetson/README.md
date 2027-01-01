# Jetson flight software · R2D2 AirMouse

Experimental aircraft code. The fly command can spin real motors. No live Jetson, ROS graph, Ethernet link or airframe has been tested here. Do not launch in a maze or near people based on unit tests. Use a qualified test pilot, an independent emergency control link and a protected test area. Verify the flight controller's own failsafes before powered tests.

## Identify the system

Unpack the ZIP. Run from the directory containing jetson/, airmouse_demo.py and sensors.py. Keep the propellers removed during bench work.

```bash
python3 -m jetson.doctor
```

The target is JetPack 6 with Ubuntu 22.04, ROS 2 Humble and the Humble DepthAI ROS v2 driver. The diagnostic prints the L4T release even if the JetPack package is missing. If the OS or ROS release differs, reconcile package and topic names first. Do not change the OS or flight firmware just to run this project.

With ROS 2 Humble and its apt sources installed, prepare dependencies before going offline.

```bash
sudo apt install ros-humble-depthai-ros ros-humble-rtabmap-ros ros-humble-cv-bridge ros-humble-message-filters python3-opencv python3-numpy python3-serial python3-pip
python3 -m pip install --user pymavlink==2.4.50
source /opt/ros/humble/setup.bash
```

Install the [YDLidar SDK](https://github.com/YDLIDAR/YDLidar-SDK) and build the [Humble ROS driver](https://github.com/YDLIDAR/ydlidar_ros2_driver/tree/humble) in a ROS workspace following the vendor instructions. Source its install/setup.bash in each terminal. Confirm access to USB serial ports and DepthAI udev permissions. The workspace's Windows .deps directory is not used on Linux.

## Hardware and coordinates

* Pixhawk 6X Mini Ethernet must transmit MAVLink 2 UDP to the Jetson private address, port 14551 by default. Use a dedicated bidirectional endpoint and keep Mission Planner on its own link. Match system_id to the vehicle. Give the companion a unique ID. No automatic network or flight-controller parameter writes. The application requests telemetry intervals.
* Connect X4 Pro via its adapter and TF-Luna in standard 115200 baud centimetre UART mode via its own adapter. Set unique persistent device paths in jetson/config.json. Verify the [X4 Pro driver parameters](https://github.com/YDLIDAR/ydlidar_ros2_driver/blob/master/params/X4-Pro.yaml). Mount the scanner level and centred. Verify forward is angle zero and left is positive. laser_yaw_rad rotates scanner angles counterclockwise into the aircraft frame.
* OAK-D Lite uses USB 3. Set camera_flu_m to the measured camera mount translation from the body origin in forward, left, up metres. Positive camera_pitch_deg means down. Verify the TF tree and RGB/depth registration. The launch file adapts [Luxonis RGB-D odometry](https://github.com/luxonis/depthai-ros/blob/humble/depthai_ros_driver/launch/rtabmap.launch.py) to use base_link. Use fresh odometry initialized stationary and level, with the nose pointing along the inward grid axis. Do not reset odometry during operation.
* The mission uses a 15 by 15 grid. Set entry to the first indoor cell [column,0]. The pad centre must be exactly one metre south of that cell centre. Verify the actual doorway and grid partition before use. If the geometry differs, adapt the transform first.
* Fill in guard_radius_m as the largest horizontal extent from the rotation centre including guards. Set margin_m from tested sensor error, drift, latency and stopping distance. Combined clearance must be less than 0.5 m. Set tf_pad_m to the measured sensor height above the floor on its landing gear and endurance_s to conservative measured usable seconds including a landing reserve. Review height, speed and battery thresholds for the actual airframe. Null values prevent check and fly. These software bounds are design assumptions, not certified limits.

## Bench sequence

In both terminals source ROS and the YDLIDAR workspace, then use the project root.

```bash
# Terminal 1
ros2 launch ./jetson/hardware.launch.py
# Terminal 2
python3 -m jetson.flight inspect
```

Inspect never commands motors or injects pose. Expect /scan, /odom with child base_link, /oak/rgb/image_raw, /oak/rgb/camera_info and registered /oak/stereo/image_raw in millimetres. Inspect prints sample ages and received Pixhawk messages. Verify the laser directions with a known obstacle, depth scale, camera alignment, yaw sign, tracking through turns, floor range and battery. TF-Luna may be blind on the pad. The software checks UART frames at rest and requires valid distances above 0.4 m. Verify valid readings by lifting the unpowered aircraft by hand with propellers removed. The rangefinder monitors altitude disagreement, it does not drive the Pixhawk altitude estimator.

### GPS-free estimate

Read [ArduPilot External Navigation](https://ardupilot.org/dev/docs/mavlink-nongps-position-estimation.html). Back up parameters. This implementation sends VISION_POSITION_ESTIMATE from RGB-D odometry in a forward/right/down world aligned at startup. It sends no external velocity. Configure the EKF origin for GPS-free operation and verify it persists. Set the active source set to 1 and verify no GPS fusion, automatic switching or other estimator publisher. Source parameter values alone cannot prove the active EKF lane. The code expects AHRS_EKF_TYPE 3, VISO_TYPE 3, EK3_SRC1_POSXY 6, VELXY 0, POSZ 1 or 6, VELZ 0, YAW 6. The estimate already refers to the body origin. Avoid compensating the camera offset twice. Keep all arming checks enabled. These are compatibility checks, not a complete parameter file.

Stop inspect before starting check. Keep props off.

```bash
python3 -m jetson.flight check
```

This sends real navigation data to the EKF but never arms. It keeps running while you carry the aircraft by hand and prints what currently prevents a launch. Preflight also waits for the Pixhawk's own prearm checks and prints its reason if they fail. With no GPS the Pixhawk needs an EKF origin before it can estimate position. Set it from Mission Planner or with ArduPilot's ahrs-set-origin.lua script. This program does not set it. Verify position, attitude, yaw, origin and drift in Mission Planner and logs. A stationary estimate alone is insufficient. Test movement on all axes, tracking loss, restart behaviour, battery, pilot takeover, GCS loss and companion termination. Repeat using hardware-in-the-loop before flight. The code expects the Pixhawk to provide LOCAL_POSITION_NED, ATTITUDE, SYS_STATUS with battery percentage, EXTENDED_SYS_STATE, EKF_STATUS_REPORT and HEARTBEAT. It refuses missing or stale data.

## Powered operation

Only after commissioning, the separate command `python3 -m jetson.flight fly` starts preflight and then **automatically arms and takes off** if checks pass. The mission uses [ArduCopter GUIDED velocity and yaw commands](https://ardupilot.org/dev/docs/copter-commands-in-guided-mode.html). It imports only the generic grid planner from airmouse_demo.py. No simulated readings, hard-coded maze or simulated movement are used.

Ctrl+C or SIGTERM attempts LAND at the current location while in GUIDED. If Pixhawk heartbeats stop, LAND is still sent once a second unless the last known mode shows a pilot had taken over. SIGUSR1 requests a return on the next planning cycle. Changing out of GUIDED hands control to the pilot or controller. This is not a motor kill switch. A dead process or broken link cannot send LAND. Configure independent [vehicle-side GCS failsafes](https://ardupilot.org/copter/docs/gcs-failsafe.html), battery, position loss, fence, loss of guided setpoints and emergency control. Confirm landing surfaces are clear. The companion heartbeat is not proof that a ground operator is connected.

For a local read-only view open http://127.0.0.1:8080 on the Jetson, or set gcs_bind to its private interface and use that address on the designated GCS. The HTTP feed has no authentication. Keep it on an isolated trusted link. It runs alongside Mission Planner. It is not a Mission Planner plugin. Grid dots mark the estimated aircraft and detections. Each session writes a timestamped JSON Lines file under logs/.

## Behaviour in the maze

* Forward depth is measured from the aircraft centre, so camera_flu_m must be measured correctly. A wrong forward offset opens or closes passages.
* While hovering the aircraft corrects back to the cell centre. Passages are checked around the grid line, not around the drifted position.
* Grid position and heading are corrected from the lidar on every scan, using the fact that walls lie on 1 m grid lines. Visual odometry alone drifted about 7 cm before the doorway in Gazebo. Measure wall_thickness_m. If it is wrong the correction can be off by up to half the error when only one side of a wall line is visible.
* Turns are limited to 20 degrees a second because visual odometry needs overlapping views. Slow the take-off climb as well by setting WP_SPD_UP to 0.3 m/s (ArduCopter 4.7 name). In Gazebo visual odometry lost its matches in the default 50 to 75 degree a second turns and 1 m/s climb.
* Cells must repeat every 1.00 m, wall centre to wall centre. In simulation a 1.05 m pitch (1 m clear corridors plus 5 cm walls) still finished but landed 36 cm from the pad. Confirm the pitch with the organisers.
* A blocked leg is held for up to 8 seconds. Before departure it is then refused, part way along the aircraft backs out, and either way another route is planned. If no route home remains it lands in place.
* A survivor cell is tagged only when at least 3 of 5 frames agree. Detections outside the grid or without depth are ignored and logged. person_height_m in config.json (default [0.8, 2.6]) sets the accepted real height of a detection box.
* Lidar inside half of margin_m of the guards lands at once. Inside the full margin it lands after three consecutive scans.
* The time reserve uses the slowest leg flown so far plus 30 percent, at least 15 s a leg.
* fastdds.xml enlarges the ROS shared memory buffer. Without it camera frames can be dropped when odometry and the flight program both read them. The launch file and flight program load it. Set FASTRTPS_DEFAULT_PROFILES_FILE yourself for any other camera node.

## Known limits

OpenCV HOG is a baseline upright pedestrian detector. It can miss prone people, dummies and partially visible people and can produce false tags. Verify with representative data and replace or retrain the detector before relying on it. A single horizontal scan and forward depth crop do not cover the ceiling, low obstacles or all blind spots. The planner treats blocked edges as walls, and unobserved directions can terminate the mission. RGB-D odometry can drift or fail in low texture and poor lighting. No loop closure or automatic relocalisation is provided. The displayed map is local, not validated against the competition grid. Emergency landing in place is not guaranteed safe. No flight safety, mission completion or competition compliance claim is made.

## Async scheduling and live logs

All modes use a monotonic asyncio scheduler. One event loop owns the MAVLink connection. ROS callbacks, vision, UART, HTTP and the log writer run in separate threads. Deadlines are absolute. Expired slots are skipped. No old velocity command is replayed to catch up. These are soft real-time targets on Linux.

| Work | Target | Interpretation |
|---|---:|---|
| MAVLink polling | 50 Hz | Receives up to 100 messages per poll |
| External navigation | Fresh samples up to 50 Hz | Each new pose sent once in check and fly, never inspect |
| Control and setpoints | 25 Hz | Active motion and yaw holds only. Transitions can add ticks |
| Local position and attitude | 20 Hz each | Requested from Pixhawk, verify actual received rates |
| EKF status | 5 Hz | Requested from Pixhawk |
| Battery and extended status | 2 Hz each | Requested from Pixhawk |
| X4 Pro | 10 Hz | Driver request. Check laser age and actual rate |
| JSONL telemetry | 10 Hz | Additional asynchronous command, phase, fault and decision records |
| Dashboard publication | 5 Hz | Browser polls status and video independently. Network and inference affect actual refresh |

A poll is not a new sensor reading. The dashboard shows one-second measured rates, sensor ages, skipped control slots and log issues. The external navigation stream must meet [ArduPilot's 4 Hz minimum](https://ardupilot.org/dev/docs/mavlink-nongps-position-estimation.html). The controller rejects pose age over 220 ms, laser over 350 ms and vision over 600 ms. The normal controller checks polling age against 120 ms and control gaps against 350 ms. Software checks run only while the process is executing. They cannot protect against a frozen host. Bench-test loss of updates and independently configured FC failsafes.

Run the offline timing check on the Jetson from the project root. It only needs NumPy and never opens a flight connection.

```bash
python3 -m jetson.benchmark
```

This eight-second workload simulates input arrival, performs four laser classifications and enqueues ten load records per control cycle. The summary includes effective rates, interval jitter and skipped slots. It excludes real camera inference, ROS and network latency. Bench logs go to logs/bench/. Use inspect with real sensors to compare actual rates before check.

To follow the latest running session in another terminal from the project root:

```bash
tail -F "$(ls -t logs/airmouse-*.jsonl | head -1)"
```

Each record includes Unix and monotonic timestamps in nanoseconds. Telemetry includes the local NED position and velocity in metres and metres per second, pose, range, battery percentage, mode, EKF flags, stream ages, measured Hz and cumulative lateness statistics. A command_request records intent. Check subsequent measured state for confirmation. No raw video is saved. The bounded queue accepts 2048 records, drops new records on saturation and reports losses. The writer flushes about every 200 ms and on phases and faults. Disk errors appear on the dashboard. Buffered records may be lost on sudden power loss. Check disk space before each session and archive old logs.
