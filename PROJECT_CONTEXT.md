# Autonomous-Taxi — complete technical context and handoff

**Handoff date:** 15 December 2026, end of session. Next planned field session: 16 December 2026, two hours, Sorbonne Université.  
**Repository:** `matgaldino/Autonomous-Taxi`. **Working branch:** `feature/mvp-integration`. `main` is the stable branch, not the current development branch.

This file preserves the accumulated engineering context for Codex and future sessions. Read it before planning changes. The live source code and local `git diff` are the source of truth for implementation details; experimental observations are not proof of absolute localization accuracy. Entries marked pending or proposed are not completed work. This document deliberately excludes passwords, private network addresses and machine-specific authentication information because the repository is public.

## 1. Working agreement

- Communicate with Matheus in concise Brazilian Portuguese; use English for code, comments, commits and the public README. Explain trade-offs briefly and give exact commands, paths and expected results.
- Objective: finish a functioning engineering MVP in limited time. Preserve existing working components. Avoid wholesale refactors, unnecessary tuning, repeated diagnostic loops and new dependencies without a concrete reason.
- Start by reading the current files, `git status --short`, branch and recent log. The Raspberry Pi and Nitro laptop have separate checkouts. Never overwrite local/uncommitted work. Prefer `git pull --ff-only` on a clean checkout.
- Matheus explicitly requested that the chat assistant never change repository files on his behalf. For Codex, default to inspection, a proposed plan/diff and human approval before edits. If Matheus explicitly authorizes implementation, limit changes to the agreed scope and show the diff. Do not autonomously commit, push, merge, delete branches, install system packages, flash firmware or enable motor motion. Matheus executes or approves those actions.
- Make small functional changes, build relevant packages, validate, then let Matheus commit/push and sync the other machine. No ZIP files or full replacement projects for routine changes.
- Do not claim a hardware test passed unless a human confirms it. Never infer physical position from RViz alone. Preserve the distinction between estimated tracking, physical localization, and safety.
- Safety: this is a physical RC vehicle, not just a simulator. No unsupervised or public/pedestrian-shared autonomous driving. Use authorized, isolated test space, a spotter with working manual override, accessible ESC power-off, wheels raised/ESC off for software checks. Neutral ESC command may coast; it is not guaranteed braking. No automatic rearming after a fault. Do not replay actuation topics into a live vehicle graph.

## 2. Objective and present milestone

Build a small autonomous taxi using a Tamiya TT-02, ROS 2 and a mobile application (Vazy, developed with Fernando). App users select origin and destination stops. The vehicle travels to pickup, waits briefly, then travels to destination and reports its status and position over MQTT. The final environment is Sorbonne Université, not the garden/home test site. There is no requirement for a closed one-way circuit. A graph may contain multiple paths and arbitrary start/destination stops; routes must remain physically feasible for an Ackermann-like RC car.

Current milestone: manual driving, integrated sensor telemetry, EKF, A* routing, Pure Pursuit, remote RViz and simulated MQTT rides work at prototype level. Physical straight and curved autonomous tests have succeeded. A long ~80 m test exposed inconsistent physical localization and a near-curb collision in a repeat run. **Do not describe the vehicle as ready for unrestricted autonomous operation.** Next priorities are recording/replaying data, reliable local safety, and LiDAR mapping/localization; final real map and physical app integration remain pending.

## 3. Hardware, wiring and operating constraints

| Component | Model / details |
|---|---|
| Chassis | Tamiya TT-02, steering servo, Ackermann-like steering |
| High-level computer | Raspberry Pi 4 Model B, Ubuntu Server 26.04 ARM64 |
| Low-level controller | STM32 Nucleo L432KC, STM32CubeIDE / HAL |
| ESC | Tamiya TBLE-04S |
| Encoders | Two E38S6G5-600B-G24N, 600 PPR ×4 = 2400 counts/rev, passive measuring wheels near rear axle |
| IMU | Grove 10DOF v2.1: MPU9250 accelerometer/gyro, AK8963 magnetometer, BMP280 barometer |
| LiDAR | SLAMTEC RPLIDAR A2M8, serial 115200 baud |
| GPS | Navilock NL-302U, NMEA serial 4800 baud |
| Gamepad | 8BitDo Ultimate 2C Wireless, USB receiver on Pi |
| Development | Nitro laptop, ROS 2 / RViz / Git, remote connectivity via Tailscale |
| Power | ESC and servo share the 7.2 V 3000 mAh NiMH vehicle battery via ESC BEC; Pi independent power bank; common ground with STM32 |

ESC off for stationary software tests. Servo and motor share vehicle power, so do not assume one can simply disconnect the traction battery and keep the steering powered. Encoder supply is from BEC (6 V measured in prior setup); with ESC off wheel telemetry may exist but no actual encoder movement is guaranteed. Physically restrain/support the vehicle during actuator validation. Charge batteries before a field session; bring power banks, USB cables, gamepad receiver and spares.

### STM32 pins and protocol

| Function | Nucleo pin | MCU pin / peripheral |
|---|---|---|
| Left encoder A/B | A1/A0 | PA1/PA0, TIM2 32-bit |
| Right encoder A/B | D11/A4 | PB5/PB7, LPTIM1 16-bit |
| IMU SDA/SCL | D0/D1 | PA10/PA9, remapped I2C1 |
| Steering PWM | D9 | PA8, TIM1_CH1 |
| ESC PWM | D10 | PA11, TIM1_CH4 |
| Pi serial | ST-LINK USB VCP | USART2 |

Encoder pull-ups 4.7 kΩ to 3.3 V; positive counts forward; signed modular count differences accumulated into signed 64-bit totals. PWM frequency 50 Hz. Steering calibrated endpoints 1100–1700 µs, center 1400 µs; firmware reverses sign as needed for ROS conventions. ESC neutral 1500 µs, endpoints 1100/1900 µs; direction changes require neutral transition, implemented in firmware. Earlier measured forward start ~1600 µs, not a velocity calibration. Use caution: throttle is normalized actuation, NOT m/s.

Pi sends `C,<steering>,<throttle>\n` at 20 Hz, both signed normalized integer values -1000..1000. Firmware sends unified telemetry ~10 Hz:

```text
T,<timestamp_ms>,<left_ticks>,<right_ticks>,<imu_valid>,<ax>,<ay>,<az>,<gx>,<gy>,<gz>,<mag_valid>,<mx>,<my>,<mz>
```

Timestamp is unsigned 32-bit milliseconds; encoders signed cumulative 64-bit. Sensor values are already firmware-calibrated counts, converted to SI units in bridge. Firmware watchdog neutralizes controls after 500 ms without valid commands; UART receive recovery requires neutral before accepting motion. Never remove these safeguards. Check actual firmware before modifying.

Firmware path: `firmware/stm32_vehicle_controller/Core/Src/main.c`. Fixed gyro biases in counts: X -93.59, Y 193.61, Z -44.02; corrected samples subtract these. Accelerometer six-position calibration and magnetometer factory/per-axis calibration implemented. Telemetry period 100 ms. Firmware biases were calibrated previously; do not subtract the same bias twice in Python. Magnetometer not fused; motor/ESC magnetic interference not validated. Barometer not integrated.

## 4. Repository, environments and commands

Root on both machines: `~/Projects/Autonomous-Taxi`. ROS workspace: `~/Projects/Autonomous-Taxi/ros2_ws`. Always run colcon in **ros2_ws**, not repository root. Accidental root build/install/log dirs previously created and locally excluded. Build dirs and `third_party` should not be committed.

```text
Autonomous-Taxi/
  AGENTS.md                     # agent instructions
  PROJECT_CONTEXT.md            # this detailed handoff
  README.md
  dependencies.repos
  experiments/gps/              # GPS test datasets, plots, notes
  firmware/stm32_vehicle_controller/
  mechanical/                   # encoder mounts and mechanical files
  patches/sllidar_ros2-lyrical.patch
  scripts/setup_dependencies.sh
  scripts/record_navigation.sh  # created locally Dec 15; commit/validate
  ros2_ws/src/
    taxi_bringup/               # launch files and RViz configuration
    taxi_description/           # adapted F1TENTH Xacro/URDF model
    taxi_examples/
    taxi_interfaces/            # WheelTicks
    taxi_localization/          # EKF yaml and launch
    taxi_odometry/              # wheel_odometry.py (NOT taxi_localization)
    taxi_serial_bridge/         # serial_bridge.py
    taxi_teleop/                # gamepad mapping and manual control
    taxi_navigation/            # planner, follower, mux, ride_manager, filtered_path
    taxi_mqtt_bridge/           # mqtt_bridge.py
    third_party/                # generated, ignored; sllidar_ros2
```

ROS 2 Lyrical (Python 3.14 on observed Pi). Build `--symlink-install`. ROS Lyrical driver compatibility patch is already in repo. `scripts/setup_dependencies.sh` imports pinned third-party driver with vcstool, checks exact commit, applies patch idempotently and invokes rosdep. Don't rerun dependency install needlessly on working checkouts. `rosdep init` only once per machine, `rosdep update` as required. `paho-mqtt` must be installed for MQTT, tested on Nitro; Pi availability still needs verification. SLAM Toolbox is not yet integrated or validated on either host. Check `apt-cache policy ros-lyrical-slam-toolbox`, `ros2 pkg prefix slam_toolbox`, and actual launch/service names for installed version; don't assume availability.

```bash
cd ~/Projects/Autonomous-Taxi
# on clean tree only:
git switch feature/mvp-integration
git pull --ff-only
cd ros2_ws
source /opt/ros/lyrical/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Partial builds use `colcon build --symlink-install --packages-select taxi_odometry taxi_navigation taxi_bringup` or exact changed packages. Source install again after build. On Nitro also build if launch/config changed. Pi and Nitro use Tailscale and two-way ROS 2 static discovery, configured in `.bashrc` already: `ROS_DOMAIN_ID=0`, `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`, `ROS_STATIC_PEERS=<other machine's Tailscale address>`, source `/opt/ros/lyrical/setup.bash`. Don't change these without evidence. Earlier missing reverse peer caused absent TF; fixed. Actual addresses available on machines via `tailscale ip -4` / `tailscale status`; not included in public repo. Broker runs on Fernando's notebook, TCP 1883, via Tailscale.

Prior branches `feature/navigation-mvp`, `feature/gps`, `feature/mqtt` were merged into `feature/mvp-integration` (range logs empty), then slated for deletion. Check actual refs, don't assume deletion. `main` previously contained independent `3134fd7 Add validated encoder spring mount`; check if still not merged before any future merge; not necessary for immediate software work.

### Launch and diagnostics

Pi (ESC off; no other running vehicle nodes):

```bash
cd ~/Projects/Autonomous-Taxi/ros2_ws
source install/setup.bash
ros2 launch taxi_bringup vehicle.launch.py
```

For **manual mapping** use `ros2 launch taxi_bringup vehicle.launch.py enable_static_path:=false`. This suppresses the static planner, not every possible control source; do not launch ride manager/MQTT or enable autonomy during mapping. Confirm mux remains manual. Nitro:

```bash
cd ~/Projects/Autonomous-Taxi/ros2_ws
source install/setup.bash
ros2 launch taxi_bringup visualization.launch.py
```

Visualization launch includes description launch and robot_state_publisher plus RViz. Do not substitute plain `rviz2 -d` unless robot_description is already running. Check sensor/TF on stationary vehicle as needed:

```bash
ros2 node list
ros2 lifecycle get /ekf_filter_node
ros2 topic hz /wheel_ticks
ros2 topic hz /odometry/filtered
ros2 topic hz /scan
ros2 topic hz /joy
ros2 run tf2_ros tf2_echo odom base_link
ros2 run tf2_ros tf2_echo base_link laser
```

Expected wheel telemetry ~10 Hz; EKF ~20 Hz (measured 20.009); LiDAR previously ~10 Hz. Joy must be fresh. Avoid unnecessary simultaneous `topic hz` subscribers when testing CPU. EKF became a lifecycle node in Lyrical: `taxi_localization/launch/localization.launch.py` uses `LifecycleNode(..., autostart=True)`, verified active [3]. This was a real fix; do not revert to ordinary Node.

## 5. Current control stack and safety

Flow: `joy_node -> gamepad_teleop -> /manual/cmd_vel`; planner -> `/navigation/plan` -> path_follower -> `/navigation/cmd_vel`; `control_mux` selects one -> `/cmd_vel` -> bridge -> STM32 -> servo/ESC. `Twist.linear.x` throttle and `Twist.angular.z` steering are normalized commands, not physical speed/yaw rate. Positive steering left, negative right (ROS +x forward, +y left, +yaw CCW).

`taxi_navigation/taxi_navigation/control_mux.py` starts in manual mode, 20 Hz timer, 0.3 s command freshness, 0.5 s joy freshness using monotonic clock. Service `/navigation/set_autonomy` (`std_srvs/srv/SetBool`) requires fresh gamepad, LB released and fresh autonomous commands. LB (`buttons[4]`) overrides autonomy, clears prior manual freshness and emits zero, then manual driving requires LB held and fresh manual input. If joystick or auto commands time out, disables autonomy and emits zero. Manual: left stick steering, RT forward, LT reverse, LB deadman. `Gamepad unavailable` happened once; diagnose `/joy`, receiver and controller, don't remove guard. Fresh autonomous zero messages alone do not prove a valid path/localization.

Service for manual disable (only if needed):

```bash
ros2 service call /navigation/set_autonomy std_srvs/srv/SetBool '{data: false}'
```

Enabling (`data: true`) is only for human-authorized isolated tests after safety checks. Codex must not issue it itself. LB and ESC power-off are independent human controls. Safety gaps: no LiDAR collision monitor yet, no validated braking distance, no obstacle avoidance, no general localization-health gate. A fresh EKF message can be prediction-only even when sensor data stopped. Current path follower freshness check is not sufficient sensor health monitoring.

### Serial bridge

`ros2_ws/src/taxi_serial_bridge/taxi_serial_bridge/serial_bridge.py` opens `/dev/ttyACM0`, 115200 baud, nonblocking reads, 50 ms write timeout (was 20 ms). Receives Twist normalized then maps to integers ×1000; command timeout 0.3 s; 20 Hz send timer, 100 Hz receive polling. Publishes `WheelTicks`, `Imu`, `MagneticField` from telemetry. All messages for packet share ROS reception stamp; wheel dt uses MCU time. `/imu/data_raw` SI acceleration and angular velocity; orientation unavailable (`orientation_covariance[0]=-1`), `/imu/data_ekf` copy with stationary constraint, `/imu/mag` in tesla. Stationary gyro clamp if identical ticks for >=5 comparisons and abs(gyro_z)<0.02 rad/s. This clamp does NOT remove bias while moving. For analysis compare raw and EKF IMU streams.

Observed `SerialTimeoutException: Write timeout` killed bridge (line 99 old version). Now write exception catches SerialException/OSError, sets latched `serial_fault`, zero internal commands, stops sending/reading, relies on STM32 watchdog. No auto-reconnect. Destroy attempts neutral only if not faulted. Still investigate physical cause (USB/VCP, power, firmware reception/timing); read-side exceptions not covered by current fault handling. No claim that root cause or hardware fault response has been validated. Improve fail-safe handling incrementally when necessary.

## 6. Localization: current model, calibration, limitations

### Wheel odometry

Actual file `ros2_ws/src/taxi_odometry/taxi_odometry/wheel_odometry.py`.

| Parameter | Current |
|---|---|
| `wheel_radius` | 0.0308 m (old README 0.0305 m obsolete) |
| `counts_per_rev` | 2400 |
| `left_offset` | 0.0970 m |
| `right_offset` | 0.0934 m |
| `track_width` | 0.1904 m |
| `publish_tf` | false in vehicle launch, EKF owns dynamic TF |

`meters_per_tick=2πr/2400`; `dl,dr` computed from cumulative counts; `ds=(right_offset*dl+left_offset*dr)/track_width`; `dtheta=(dr-dl)/track_width`; midpoint integrate x,y and wrap yaw. MCU uint32 time delta handles wrap, ignores zero and >1000 ms interval. Wheel covariance pose diagonal 1e6; twist vx variance 0.0025, vy variance 0.0001 (implicit zero lateral velocity, nonholonomic constraint), yaw-rate variance 0.0025. These are provisional. Duplicate initialization of path publisher/path object was noticed; cleanup optional, not critical.

**Bug found Dec 15:** stationary covariance block (`dl==0 and dr==0`, vx/yaw-rate variances 1e-5) was after `self.publisher.publish(odom)`; Matheus moved block immediately before publish and removed old block locally. Verify commit/diff and build before field test. It affects stopped state, not moving drift. Need to distinguish physically stationary from encoder loss; identical ticks alone are not proof of stationarity. Encoder traction/contact, mount, unequal effective rolling radii and calibration under load remain possible errors. No need to retune randomly without recordings.

### EKF

`ros2_ws/src/taxi_localization/config/ekf.yaml`: robot_localization planar EKF, `frequency: 20.0`, `predict_to_current_time: true`, `transform_time_offset: 0.05`, `sensor_timeout: 0.2`, `two_d_mode: true`, `publish_tf: true`, diagnostics true. Frames map/odom/base_link, world_frame odom. Wheel input `/odom/wheel` fuses vx, vy (zero), yaw rate. IMU input `/imu/data_ekf` fuses yaw rate only; queues 10. IMU angular velocity variance 0.0004 per axis vs wheel yaw-rate variance 0.0025: more nominal confidence in gyro, but actual fusion depends on filter and timing. Pose/orientation measurements not fused. No absolute heading/position reference: integration drifts over distance/time; `map` frame name in YAML does not mean map-based localization exists.

Gyro firmware fixed offsets, previously calibrated. Stationary raw Z bias measured Dec 15 from ~60 s echo: mean -9.18836e-06 rad/s (~-0.032°/minute if constant). Good at rest in that measurement; not a moving/thermal/vibration validation. Earlier AWK extraction accepted only simple decimal values, so scientific-notation samples could be omitted; use complete float parsing when rechecking. Do not implement new bias calibration or arbitrarily alter covariances until bag data justifies it.

30 Hz EKF sometimes exceeded 33 ms (35.8, 36.7, 40.5 ms logged). Changed to 20 Hz, gives 50 ms period, verified mean 20.009 Hz. Does not guarantee no future deadline misses under added CPU load. Keep other settings initially. Monitor Pi resources, timestamps, `/diagnostics`, sensor rates.

### LiDAR and GPS

`vehicle.launch.py` launches `sllidar_a2m8_launch.py` with `/scan` frame `laser`, baud 115200, persistent `/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_1f7b6139abdc10429fc108fe248d1f1d-if00-port0` in current code. Use `ls -l /dev/serial/by-id/` to verify hardware, not `/dev/ttyUSB0` (GPS can reorder). LiDAR TF `base_link -> laser` translation (0.2918, 0, 0.0727) m, roll/pitch 0, yaw **2.42 rad**; old -2.50 was wrong. Calibrated by stationary wall to vehicle right, viewed in base_link, corrected and user confirmed. Do not revert. Check actual TF ownership and IMU static frame in URDF; visual `laser_model` not physical scan frame. Low mounting height ~7.27 cm relative to base_link: verify actual height/scan intersection with curb and obstacles; a 2D beam can miss low/high/transparent or nonreflective objects. Outdoor sunlight and sparse geometry may degrade scans.

GPS driver integrated in launch, namespace `gps`, persistent `/dev/serial/by-id/usb-Prolific_Technology_Inc._USB-Serial_Controller-if00-port0`, baud 4800, frame gps_link, static zero transform. GPS NOT fused or used in route following. One NMEA invalid UTF-8 message observed; unrelated to gamepad gate. Could make GPS launch optional later if useful for reducing noise/processing. Don't spend scarce time on it.

GPS experiments in `experiments/gps/`: first walk 115 samples ~114 s at 1 Hz, endpoint displacement x~26.12 m y~10.89 m, norm 28.30 m; GPS path length ~91.51 m, altitude span ~18.8 m, covariance 100–400 m² (driver reported), no accurate ground truth. Second Google Earth measured straight 26.05 m heading 198.84°; GPS displacement ~33.16 m heading ~225°, length error 7.11 m (27.3%), endpoint vector error ~15 m; drift while stationary. These are approximate experiment results, not formal spec. Decision: GPS global reference/experiment only, not local navigation. NEO-6M alternative considered, not pursued; RTK possible future but no new hardware for MVP. Professor asked whether fluctuations vary together or independently: only one receiver tested, so cannot infer common-mode correlation across receivers; clarify whether he meant axes or multiple devices. Magnetometer and GPS are NOT silver bullets for heading in this setup.

## 7. Navigation and visualization

`taxi_navigation` paths relative to its Python package:
- `route_planner.py`: reads YAML `nodes: {id: [x,y]}` and `edges: [[a,b], ...]`, undirected graph, Euclidean A*, returns node sequence, invalid/no route raises ValueError.
- `path_publisher.py`: static route `start=inicio`, `goal=fim`, smooths with quadratic Bézier corner_cut=2.4 m, spacing=0.1 m; publishes `/navigation/plan` Path in `odom` at 1 Hz. Read smoothing implementation before editing. `road_network_test.yaml` used by vehicle launch. Real paths must be feasible and not cross boundaries when rounded. Undirected A* alone doesn't ensure feasible U-turns or reverse directions.
- `path_follower.py`: Pure Pursuit 10 Hz; path + Odometry, both currently hardcoded frame `odom`; subscribes `/navigation/test_odom`, remapped in real bringup to `/odometry/filtered`. Finds closest segment projection, then point lookahead along arc length. Computes local target, curvature `2*local_y/distance_sq`, steering angle `atan(wheelbase*curvature)`, normalized by max_steering_angle. Zero if missing/stale (>0.5 s) pose, empty path, goal latched. Stop if within goal tolerance OR beyond terminal segment's plane; also latch stop if target behind car. Latch resets only when waypoint list changes. Risks: passed-goal plane can falsely trigger on some graph routes; target-behind uses same latch as successful arrival; repeated identical route may not reset; stale pose can still receive prediction-only EKF. Need explicit status/state checks before physical missions.

| Controller parameter | Value in real bringup |
|---|---|
| wheelbase | 0.257 m |
| lookahead | 1.0 m (default source 0.5, overridden by launch) |
| max_steering_angle | 0.45 rad (model parameter, not measured physical max) |
| throttle | 0.30 normalized maximum |
| curve throttle | max(0.15, throttle*(1-abs(steering))) |
| near goal | within 1.5 m, cap throttle 0.15 |
| steering clamp | ±0.7 (old ±0.4) |
| goal_tolerance | 0.35 m (source default 0.15 overridden by launch) |

Current minimum throttle formula means setting a lower max below 0.15 won't actually cap it; fix if using low-speed modes. A fixed normalized throttle is not closed-loop velocity control. Initial 0.15 too slow, increased to 0.30 in straight sections, lowered in curves, greater steering clamp. 0.5 m lookahead produced zigzag; 1.0 reduced it substantially. Keep controller gains while diagnosing localization. Do not increase speed without measuring stopping distance.

### RViz

`ros2_ws/src/taxi_bringup/rviz/vehicle.rviz` (edit/save source config, not install copy). Current fixed frame `odom`, TopDownOrtho, RobotModel `/robot_description`; scan red (FlatColor, Flat Squares size 0.015). Paths: line style Billboards, width 0.02, alpha 1, buffer 1, pose style None.

| Color | Topic | Meaning |
|---|---|---|
| Blue | `/navigation/plan` | Planned/smoothed path |
| Green | `/odometry/filtered_path` | EKF estimated history |
| Orange | `/odom/path` | Raw wheel odometry history |
| 3D model | TF `odom -> base_link` | Current EKF pose |

Previously green was raw wheel odom; changed Dec 14. `filtered_path.py` subscribes `/odometry/filtered` sensor-data QoS, frame odom, stores deque up to 2000, minimum separation 0.02 m, publishes 2 Hz. Wheel path stores 2000 poses at min 0.01 m, 2 Hz. Both visual histories reset when their nodes restart (not when RViz closes). Do not move vehicle manually before taking final screenshot; contaminates paths. Blue vs green measures internal estimated tracking only, orange vs green compares estimators. None is physical ground truth. EKF is current best available estimator, not independently validated. A camera with scale/AprilTag or measured landmarks can provide an approximate external check; not a required new sensor for MVP.

## 8. Experimental history and current evidence

- Bench: encoder quadrature counts, overflow handling, forward/reverse, serial telemetry, IMU calibration, gamepad and manual override validated previously. LiDAR standalone then integrated with corrected yaw. ROS discovery and EKF lifecycle recovered.
- Straight 1 m test: endpoint steering issue; added goal latch/tolerance and steering cap. 5 m test: RViz showed tracking close to plan; physical distance not independently measured.
- L-shaped 15 m straight then 5 m right (nodes (0,0),(15,0),(15,-5)): first attempt curve opened too wide with clamp ±0.4. Increased max throttle 0.30, clamp ±0.7, reduced throttle in curves/near endpoint; saw zigzag. Lookahead override 1.0 m reduced oscillations. Two subsequent tests user confirmed automatic stopping aligned with blue direction; moved vehicle after arrival, so screenshots showed tilted model. Green at that time was wheel odometry, not EKF. No precise ground truth.
- 15 Dec long garden/home test used estimated Google Earth segment lengths 46.62, 24, 10 m; turns approximately 38.7° right then 48.2° right from image; accumulated headings 0°, -38.7°, -86.9°. Test YAML proposed:

```yaml
nodes:
  inicio: [0.0, 0.0]
  curva_1: [46.62, 0.0]
  curva_2: [65.35, -15.01]
  fim: [65.89, -24.99]
edges:
  - [inicio, curva_1]
  - [curva_1, curva_2]
  - [curva_2, fim]
```

Total unsmoothed 80.62 m; smoothed slightly shorter. Not surveyed and not the Sorbonne map. GitHub inspected Dec 15 still showed 15+5 route; local Pi had 80 m edits per user. Check status and preserve long route as clearly labeled experimental YAML if useful. First long run: green EKF near blue, orange drift several meters (~5 m estimated from screenshot), completed visually; physical endpoint accuracy not confirmed. Repeat: orange drift opposite direction, vehicle nearly hit curb, user stopped manually. This proves internal tracking is insufficient to validate physical localization and safety. 2° initial/yaw error causes ~1.63 m lateral displacement over 46.62 m. Possible contributors: encoder contact/slip/calibration, gyro in-motion bias, initial alignment, map geometry and timing. No definitive root cause from screenshots.
- Dec 15: reviewed EKF, firmware, wheel and serial source; bias mean small at rest, stationary covariance ordering fixed locally, script created locally. No new autonomous run after fix reported. Don't assume latest edits already pushed; check Git. Do not repeat 80 m autonomous run until safety and location validated; manual long data collection in controlled space is fine.

## 9. ROS Bag: immediate next data task

Matheus created `scripts/record_navigation.sh` on Dec 15. Expected script creates `~/taxi_bags/navigation_YYYYMMDD_HHMMSS` outside repository, runs `ros2 bag record -o ... --topics ...` for:

```text
/wheel_ticks /odom/wheel /imu/data_raw /imu/data_ekf /imu/mag
/odometry/filtered /navigation/plan /navigation/cmd_vel /cmd_vel
/scan /tf /tf_static /diagnostics
```

Check local file and executable bit (`chmod +x`), `bash -n scripts/record_navigation.sh`, `ros2 bag record --help` for installed Lyrical syntax. Bag recording not yet validated. For mapping, record from BEFORE driving; ensure robot_state_publisher static transforms are online and capture `/tf_static` with appropriate transient-local QoS, `/scan` best-effort as needed. Add `/joy`, `/manual/cmd_vel`, `/map`, localization/safety status only if relevant, avoid recording credentials. Record stationary segments at start/end. On stop use Ctrl+C to finalize; `ros2 bag info <bag-directory>` verify message counts, duration, scan/TF and odom; absence of plan normal when static planner disabled. Note test metadata: location, initial pose, route, time, battery/surface, manual/autonomous, interventions, any errors. Disk space and CPU before recording. Copy bag to Nitro via trusted SCP/Tailscale; don't commit raw bags or private logs. Retain selected summaries/plots in experiments.

Offline replay: separate ROS domain (e.g. 73) in ALL replay terminals, no live control nodes or hardware bridge. Replay only sensor/TF data needed for chosen experiment, not `/cmd_vel` or other motion topics. For SLAM use bag `/scan`, `/tf`, `/tf_static` with playback clock and `use_sim_time`; existing odom TF already in bag, avoid second EKF TF publisher. Check QoS and static transform delivery. For re-running EKF, replay raw wheel/IMU inputs and static TF, not original dynamic odom TF; avoid duplicate publishers. Don't mix real and simulated time. Explicitly verify replay launch and domain before `ros2 bag play`. Use `ros2 bag info` and installed CLI help for syntax.

Quantitative analysis: align by message timestamps, unwrap encoder vs EKF yaw, integrate gyro using actual dt, compare moving yaw rates and velocities, cumulative left/right counts and differential errors, check dropped packets, raw vs stationary-clamped gyro, plot x/y/yaw/commands/time, flag stops and manual override. Use external landmarks or measured short distances if available, don't label one estimate as truth. Record repeated identical manually driven passes if feasible.

## 10. SLAM and real map — design, NOT yet implemented

Decision: preserve existing EKF (`odom -> base_link`, continuous local estimate) and A*/Pure Pursuit as much as possible. Use SLAM Toolbox for 2D mapping and subsequent localization (`map -> odom`) rather than immediately migrating to full Nav2. Verify ROS Lyrical package/launch availability and CPU capacity. Proposed initial parameters: mapping mode, `map_frame: map`, `odom_frame: odom`, `base_frame: base_link`, `scan_topic: /scan`, `resolution: 0.05`, loop closure enabled. These are starting points only; inspect installed default config and actual scan range/quality, avoid guessing parameter names/units. Limit scan range to empirically reliable outdoor returns and tune scan frequency/CPU if needed. No confirmed SLAM installation, launch, map or localization yet.

Final mapping location is Sorbonne. Map only selected authorized paths plus nearby stable landmarks, not whole campus. First manual mapping pass during tomorrow's session is useful even if implementation not ready: bag allows offline processing later. Walk/drive slowly with sufficient scan overlap, start near distinctive stable geometry and known orientation; collect around corners, pillars, tree trunks, walls, posts, fixed planters. If safe/feasible, revisit earlier sections and return near start for loop closure; needn't make the eventual mission a closed circuit. Don't rely on uninterrupted curbs. In open/symmetric areas scan matching can be weak or wrong; if features aren't observable (low height, sunlight, vegetation), reduce scope, choose a richer route, use manual supervision/controlled landmarks if authorized. No map guarantees global accuracy.

Pedestrians: map during quiet periods; stop/yield and wait rather than intentionally recording crowds. Repeat affected sections when clear, inspect map/pose graph for ghost obstacles, distorted/duplicated walls, incorrect loop closures and unknown areas. A few moving people don't necessarily ruin scan matching, but cannot assume dynamic filtering removes them all. Keep map fixed for navigation; treat people as dynamic obstacles using live perception. Do not conduct autonomous tests amid pedestrians, even with a collision monitor. If campus cannot provide isolated authorized space, collect data manually and perform autonomous validation separately.

Save BOTH occupancy grid (`.yaml` + image, for RViz/planning) and serialized pose graph (for SLAM Toolbox localization). The image alone doesn't preserve localization graph. Check installed service names/types (`ros2 service list -t`, `ros2 interface show ...`) rather than copying stale commands. Keep files tied to date/site/parameters and map origin/resolution; avoid editing a map image and assuming graph has changed accordingly. Inspect map in RViz Fixed Frame `map`; display `/map`, `/scan`, TF and robot model. Restart localization on same map, initial pose estimate from known landmark/pose. Verify transforms and stationary/revisited location consistency. Do not fuse SLAM pose into EKF and also use `map -> odom` without careful architecture (avoid double-counting / TF conflicts).

### Required integration when adopting map frame

Changing RViz fixed frame or adding SLAM alone does NOT correct path following. Current planner, follower, ride manager and MQTT still work in `odom`.

- Define surveyed/verified graph coordinates and stops in **map** frame, independent of GPS. Keep odom-local test mode working, preferably explicit parameter. Use TF2 to obtain `map -> base_link` or transform map path into odom at each control cycle. Use consistent timestamps and freshness/health checks; missing/invalid/stale transform or localization lost must disable autonomy. Avoid two publishers for same TF. Treat large localization corrections as potential fault until checked. Don't make map path jump silently under controller.
- Adjust `path_publisher`, `path_follower`, `ride_manager`, telemetry bridge and path visualization consistently. Use correct frame ID on all Path and PoseStamped messages; filtered odom trajectory in map needs careful per-pose transformation if showing history (do not simply relabel). Preserve wheel/filtered odom plots for debugging.
- Add real stop map graph with feasible edges/corners, check vehicle turning radius, graph directionality and pickup/destination transitions. No fictional demo files for physical use. Keep existing application coordinate convention; agree mapping from map x,y to app display with Fernando (optional georeference separately, not required for local control).

### Collision protection — priority before autonomous operation

Independent final command gate in/near `control_mux`, not only path planner. Monitor `/scan` with correct TF to base_link and data freshness; evaluate footprint/swept corridor including front sides when turning and rear if reversing. Use measured stopping distance at allowed speed, sensor/processing/actuation delay, footprint and margin; don't assume arbitrary single range threshold is enough. On missing/invalid/stale scan or unsafe clearance, command neutral and latch autonomy disabled, require deliberate human rearm after clearance. Keep joystick override and MCU watchdog. Validate with wheels raised and then low-speed controlled stationary obstacle, loss-of-scan and joystick-loss tests; confirm physical stop distance and absence of automatic restart. Consider collision monitor only supplementary, especially for curb detection with low 2D beam. No human as test obstacle. No automatic obstacle avoidance implemented; later costmap/local planning (e.g. Nav2 components) may be evaluated with proper nonholonomic constraints. Not needed to prove first controlled MVP if safe stop is reliable. Never bypass interlocks to make a demonstration work.

## 11. Vazy app/MQTT integration

Fernando owns mobile app/backend on separate laptop, Tailscale/Mosquitto broker TCP 1883. Credentials provided through environment variables, never commit `.env` or passwords. Verify configuration on both machines. MQTT integration exercised in simulation (two simulated rides and one-command launch); not physically validated. App formerly assumed closed one-way circuit; agreed real mission model arbitrary origin/destination; coordinate/stops update required.

Topic base `vazy/v1/vehicles/vazy-1/`:

| Suffix | Direction / QoS | Payload/semantics |
|---|---|---|
| mission | backend → car, 1, not retained | `{"v":1,"rideId":"...","originStopId":"...","destinationStopId":"...","at":<ms>}` |
| events | car → backend, 1, not retained | accepted/refused/status, rideId; statuses to_pickup, at_pickup, to_destination, completed |
| position | car → backend, 0, ~2 Hz | v,x,y,heading,speed,at (meters, radians, m/s; current code uses filtered odom, not actual map) |
| presence | car → backend, 1, retained | online/offline last will |

Refusal reasons agreed `manual_mode`, `busy`, `unknown_stop`, `not_localized`; inspect current implementation for all reasons. One active ride, idempotency by rideId, backend timeout ~30 s. Persistent MQTT session (`clean_session=False`), client ID/user vazy-1, keepalive 5 s; replay current status on reconnect or periodic repeat. Agreement: accepted mission could continue if MQTT temporarily lost ONLY if local safety and localization remain valid, no new missions offline. In real deployment prefer safe policy explicitly agreed/tested. Queued stale mission, restart persistence and fault/override semantics need review; never automatically resume physical motion after fault/restart.

`taxi_mqtt_bridge/taxi_mqtt_bridge/mqtt_bridge.py`: Paho MQTT callback v2, host from `MQTT_HOST` (current source has a machine-specific default), `MQTT_PASSWORD` env, username vazy-1; async connect, last will, subscribe mission, basic validation, convert to ROS `/vazy/mission` String; `/vazy/events` String → MQTT; `/odometry/filtered` latest → position at 2 Hz, quaternion yaw and speed hypot. Credentials not included here. `ride_manager.py` owns `/navigation/plan`, reads map/stops YAML, A* two legs current→pickup→destination; simulation can publish fake `/odometry/filtered`, actual mode uses service client when motion enabled. Publishes status and repeats every 5 s, has saved ride state logic (review exact persistence before live use). Current frames hardcoded odom. Review stop/abort handling, goal plane, target-behind, manual override and stale localization, no automatic rearming, route validity and consistency with follower before live mission. Do not run static path publisher alongside ride_manager or demo odom with actual EKF.

Fictitious `road_network.yaml` nodes: embarque_a (0,0), cruzamento_1 (8,0), cruzamento_2 (8,8), embarque_b (16,0), destino_c (16,8), destino_d (0,8), edges a-c1,c1-c2,c1-b,c2-c,c2-d,b-c,d-a (verify YAML). `demo_stops.yaml`: temporary IDs nw-corner, central-crossing, quai-saint-bernard, rue-cuvier, cell-dynamics, espace-langues, atrium-cafe, west-path, faculte. These are NOT surveyed final stops; real definitions with Fernando later. setup.py installs `config/*.yaml` and console scripts.

`taxi_bringup/launch/vazy.launch.py`: defaults demo_mode=true, enable_vehicle_motion=false, fictitious map and stops. Demo+motion forbidden, physical motion requires existing custom map/stops files and rejects names `road_network.yaml`, `road_network_test.yaml`, `demo_stops.yaml`. Includes vehicle launch with `enable_static_path=false` only when demo false. Launches mqtt_bridge and ride_manager. Safe simulation on Nitro in separate domain with broker test coordination:

```bash
ros2 launch taxi_bringup vazy.launch.py demo_mode:=true
```

Physical launch arguments `demo_mode:=false map_file:=<absolute real graph yaml> stops_file:=<absolute real stop yaml> enable_vehicle_motion:=true` are documented in source; **do not execute until all physical safety/location conditions verified and Matheus authorizes**. `enable_vehicle_motion=false` doesn't prevent manual teleop. Test MQTT auth/network without moving car; don't use demo and physical with same MQTT client ID at same time. Actual app integration follows verified real map and safety.

## 12. Tomorrow: 2-hour Sorbonne session (16 Dec)

Priority is to acquire valuable field data once, not spend the entire session installing packages or chasing perfect tuning. Final site differs from home, so map directly in Sorbonne. Tonight (Dec 15): commit stationary covariance fix, recording script, test route if changed, README and AGENTS; sync both machines, validate executable/script/build with ESC off, check bag and SLAM package availability, set up Codex local repo access and charger/spares. If installing SLAM Toolbox, do so with user approval and verify it starts in a stationary test; not yet confirmed. Avoid major untested changes tonight. Confirm map site permission and quiet/isolatable area. Prepare disk space and timestamps; do not commit bags or local secrets.

| Elapsed | Goal | Fallback / acceptance |
|---|---|---|
| 0–15 min | Setup: authorized site, Pi/Nitro, joystick, ESC off initially, TF, scans, EKF and bag | Verify actual scan sees stable features and bag creates valid messages. If joystick or serial fault, no driving. |
| 15–50 min | Manual recording and mapping of selected Sorbonne paths, revisit distinctive sections/return if possible | If SLAM isn't ready, record raw bag anyway; no need to redo field visit for offline tuning. Yield to people. |
| 50–75 min | Stop car, finalize/inspect bag, inspect live map or replay on Nitro isolated domain, save occupancy grid and pose graph if valid | Inspect for ghost landmarks, distorted geometry, missing TF; if map not good, record one targeted extra pass. |
| 75–100 min | Try fixed-map localization while manually driving/stationary, verify map→odom→base_link and repeatability | No autonomous enabling just because RViz looks good. If CPU/mapping failure, preserve data for offline work. |
| 100–120 min | Save data, field notes, coordinate real stop definitions with Fernando; validate safety interlock only if already implemented and isolated | Commit code changes after tests; no pressure to complete app-controlled ride. |

If collision monitor not implemented/validated, use manual driving only for data collection. A realistic successful session: complete reusable Sorbonne bag plus usable map if feasible, documented observations and a clear next implementation step. Optional only if all gates validated: short isolated autonomous map-frame path; not long unattended runs. No forced attempt to demonstrate full MQTT physical ride tomorrow.

## 13. Pending tasks and recommended sequence

1. Confirm local commits synced; fix stationary covariance order already edited; record script syntax and actual bag recording test. Measure rates/TF with ESC off. Verify physical sensor mounting and initial yaw alignment.
2. Collect Sorbonne raw bag manually; SLAM first map if available. Analyze current wheel/gyro data offline; compare drift sources without retuning blindly.
3. Implement independent fail-safe LiDAR/sensor freshness interlock and test actual stopping distance, no auto rearm. This is necessary before any autonomous test.
4. Configure and validate fixed-map localization. Integrate `map` pose consistently into existing controller, planner, ride manager and app telemetry. Keep odom mode for controlled tests. Validate repeatability against available physical references, inspect route feasibility.
5. Build final graph and stops using mapped coordinates; coordinate arbitrary origin/destination contract with Fernando. Controlled short route, multi-turn route, then longer route only if safe. Evaluate physical MQTT mission in controlled area, one ride then consecutive rides, manual interruption and disconnect/reconnect semantics.
6. Optional later: obstacle avoidance/local replanning, closed-loop speed calibration, improved encoder contact mechanics, RTK/absolute heading, more rigorous ground truth. Do not prioritize these over evidence and core demo safety.

## 14. Useful sources and handoff notes

- Current implementation was read directly from branch `feature/mvp-integration`: README, vehicle/vazy launch, wheel_odometry, serial_bridge, EKF YAML, path_follower, control_mux, filtered_path, portions of ride_manager and STM32 main. Local uncommitted changes are not visible through GitHub. Verify local scripts/map/covariance and any subsequent code changes.
- ROS Index SLAM Toolbox: https://index.ros.org/p/slam_toolbox/ — verify installed Lyrical release/config.
- ROS 2 documentation: https://docs.ros.org/ — use matching Lyrical version and local CLI help.
- Codex docs: https://developers.openai.com/codex — repo-level AGENTS.md guidance and local approval settings.
- Existing README provides historical wiring and calibration details; new README intentionally distinguishes implemented from planned.

End-of-session state: record script created, covariance move made locally, physical tests paused. No direct GitHub edits made by the chat assistant. Tomorrow start by reading this file and actual local diff, then focus on manual acquisition in Sorbonne and safe, incremental progress.
