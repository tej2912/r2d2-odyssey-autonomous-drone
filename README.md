# R2D2 Odyssey autonomous drone

Flight code for the NIDAR AirMouse indoor search challenge: explore a grid maze without GPS, tag survivors, return and land.

- `airmouse.py`, `airmouse_demo.py`: grid mission and simulator
- `jetson/`: onboard flight software for a Jetson and Pixhawk ([details](jetson/README.md))
- `gazebo/`: simulation tests with ArduCopter and Gazebo

Python 3.9+ development build for Pixhawk 6X Mini, ArduCopter and Mission Planner.
The intended companion is a Jetson Orin Nano Super. Only the simulator has a command path.
Do not connect the simulation ports to a vehicle. No parameter changes are required for offline tests.

## Run from PowerShell

```powershell
python airmouse.py
python airmouse.py --steps 8
python -m unittest -v
```

On a different machine install dependencies with `python -m pip install -r requirements.txt` in a virtual environment. The offline grid mission itself uses only the standard library.

The display uses @ for the aircraft, S for synthetic markers and dots for scanned cells. The x axis points east and y north. Each cell is one metre. In this test fixture (2, -1) is the outside pad and (2, 0) the doorway. All headings refer to grid north. The simulation treats S as a wall-mounted marker with a traversable floor below it. Never assume a person's cell is traversable in a real arena.

Each run appends a TAKEOFF through COMPLETE or ABORT sequence to mission.jsonl. COMPLETE means returned and landed. Check return_reason for partial coverage. A full demo visits 16 cells and tags (1, 3) and (5, 2). The 120 s simulated duration uses fixed time increments and is not a flight estimate.

## Mission Planner and ArduCopter software-in-the-loop

1. Use an isolated local ArduCopter quad SITL instance at normal speed with Mission Planner connected to the primary simulation port. Leave the secondary TCP port 5762 free. See [SITL serial mapping](https://ardupilot.org/dev/docs/sitl-serial-mapping.html).
2. Wait for a disarmed, armable simulated quad with a valid local position and battery telemetry. From the same shell with pymavlink available run `python airmouse.py --sitl`. This starts the simulated mission immediately. It checks the simulator parameter SIM_SPEEDUP, requests telemetry, selects GUIDED, arms, takes off to 1.2 m, tracks local targets and requests LAND. No force-arm or pre-arm bypass is used.
3. Watch the simulated vehicle in Mission Planner and the grid in the terminal. Ctrl+C requests a simulation abort and attempts LAND if still in GUIDED. A disconnected link cannot deliver a landing command. The interface waits for disarm and reports a failure on timeout. See [ArduCopter Guided commands](https://ardupilot.org/dev/docs/copter-commands-in-guided-mode.html).

The simulator uses synthetic scans even in SITL. The default simulator may use simulated GPS internally. This does not demonstrate GPS-denied navigation. The map is a terminal development view. Mission Planner does not yet display the indoor grid or OAK video. No full SITL flight has been verified.

## Receive-only bench check

With the aircraft disarmed and propellers removed, use a dedicated telemetry stream. Example for an existing local UDP forwarder sending to port 14551, or an unused serial port (replace COM7 with the actual port):

```powershell
python pixhawk.py udpin:127.0.0.1:14551
python pixhawk.py COM7 --baud 115200
```

Do not open the same serial port as Mission Planner. This monitor only prints received messages. It does not request streams, arm, change modes or set parameters. A heartbeat alone cannot verify position quality.

## What remains for rulebook 8.20–8.31 and the AirMouse brief

- Obtain calibrated, timestamped GPS-free pose and attitude with a known grid origin. Verify estimator health and drift on the Pixhawk. See [ArduPilot external navigation](https://ardupilot.org/dev/docs/mavlink-nongps-position-estimation.html).
- sensors.py contains standalone geometry and decoding helpers. It assumes a level aircraft, a forward OAK-D Lite at 10 degrees down, and a centred, north-aligned scan. It does not acquire sensor data. Confirm the scanner and downward rangefinder models and output formats. Validate sensor offsets, minimum range, blind spots, floor and ceiling clearance, propeller envelope and stopping distance. A single horizontal scan cannot check the full flight volume.
- Integrate onboard human and dummy detection, depth confidence and tracking, obstacle exclusion, and the official grid alignment. The demo deduplicates by cell only. Add live video and grid overlays to the same designated GCS via the local link. No phone or cloud is required by this code.
- The software thresholds (25% recall, 10% critical, 15 seconds per leg) are simulation assumptions. Measure endurance under load. Validate independent flight-controller failsafes for link loss, low battery, geofence, emergency stop, recall and loss of position. See [GCS failsafe](https://ardupilot.org/copter/docs/gcs-failsafe.html). Test in simulation and on the bench before any flight. The software does not certify airframe or competition compliance.
