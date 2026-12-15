# Autonomous Taxi — Vazy

An autonomous RC vehicle prototype built with ROS 2, a Raspberry Pi and an STM32 controller. The project explores embedded control, sensor fusion, route planning and mobile-app integration for an on-demand autonomous taxi.

The vehicle uses a Tamiya TT-02 platform and is designed to operate on a small, predefined network of paths. A mobile application requests rides through MQTT, while the vehicle plans routes and executes them locally.

> **Development status — December 2026:** manual control, wheel/IMU odometry, integrated LiDAR, A* routing, Pure Pursuit and simulated app missions are implemented. Physical straight and curved navigation has been demonstrated. Longer trials exposed localization drift and a near-collision, so reliable map-based localization, collision protection and physical app-controlled rides remain work in progress. This prototype is not ready for unrestricted autonomous operation.

## System architecture

```mermaid
flowchart TD
    Joy[8BitDo gamepad] --> Teleop[taxi_teleop]
    Teleop -->|/manual/cmd_vel| Mux[Control mux]
    App[Vazy mobile app / backend] <-->|MQTT| MQTT[taxi_mqtt_bridge]
    MQTT <-->|Mission and events| Ride[Ride manager]
    Graph[Road network and stops] --> Ride
    Graph --> Static[Static route publisher - test mode]
    Ride --> Plan[A* and smoothed path]
    Static --> Plan
    Plan -->|/navigation/plan| Follower[Pure Pursuit]
    Follower -->|/navigation/cmd_vel| Mux
    Mux -->|/cmd_vel| Bridge[Serial bridge]
    Bridge <-->|UART commands and telemetry| MCU[STM32 Nucleo]
    MCU --> Servo[Steering servo]
    MCU --> ESC[ESC / motor]
    Encoders[Wheel encoders] --> MCU
    IMU[MPU9250 / AK8963] --> MCU
    Bridge -->|/wheel_ticks| Wheel[Wheel odometry]
    Bridge -->|/imu/data_ekf| EKF[Planar EKF]
    Wheel -->|/odom/wheel| EKF
    EKF -->|/odometry/filtered| Follower
    EKF --> Ride
    EKF --> MQTT
    EKF -->|odom to base_link| RViz[RViz2]
    Wheel --> RViz
    Plan --> RViz
    EKF --> History[Filtered path history]
    History --> RViz
    LiDAR[RPLIDAR A2M8] -->|/scan| RViz
    GPS[GPS receiver] --> Fix[Experimental GNSS measurements]
    LiDAR -. planned .-> SLAM[SLAM Toolbox mapping / localization]
    EKF -. planned .-> SLAM
    SLAM -. map to odom .-> RViz
    LiDAR -. planned .-> Safety[Collision interlock]
    Safety -. planned .-> Mux
```

The static route publisher and ride manager are alternative route sources; they are not run together. Dashed connections indicate proposed functionality, not completed features. The EKF currently provides local odometry; the GPS is not fused.

## Hardware

| Component | Model |
|---|---|
| Vehicle platform | Tamiya TT-02 |
| Main computer | Raspberry Pi 4 Model B |
| Microcontroller | STM32 Nucleo L432KC |
| ESC | Tamiya TBLE-04S |
| Wheel encoders | 2 × E38S6G5-600B-G24N |
| IMU | Grove 10DOF v2.1 (MPU9250, AK8963, BMP280) |
| LiDAR | SLAMTEC RPLIDAR A2M8 |
| GPS | Navilock NL-302U |
| Gamepad | 8BitDo Ultimate 2C Wireless |
| Vehicle battery | 7.2 V NiMH, 3000 mAh |

The Raspberry Pi runs high-level ROS 2 nodes. The STM32 handles real-time PWM, quadrature encoder counting and IMU acquisition. A separate computer runs RViz and development tools. The Pi uses independent power; the vehicle ESC/BEC supplies the servo and encoder electronics.

## Software stack

- Ubuntu Server 26.04 ARM64 on Raspberry Pi; ROS 2 Lyrical.
- Python/rclpy, robot_localization, TF2, Xacro and RViz2.
- STM32CubeIDE / STM32 HAL; serial telemetry via ST-LINK VCP.
- SLAMTEC `sllidar_ros2` with repository compatibility patch.
- NMEA NavSat driver, Paho MQTT, Mosquitto backend broker.
- colcon, rosdep, vcstool, Git and Tailscale.

## Repository structure

```text
Autonomous-Taxi/
├── AGENTS.md
├── PROJECT_CONTEXT.md
├── README.md
├── dependencies.repos
├── experiments/
│   └── gps/                         # GPS measurements and analysis
├── firmware/
│   └── stm32_vehicle_controller/
├── mechanical/                      # mechanical design and encoder mounts
├── patches/
│   └── sllidar_ros2-lyrical.patch
├── scripts/
│   ├── setup_dependencies.sh
│   └── record_navigation.sh         # experimental ROS Bag recorder
└── ros2_ws/
    └── src/
        ├── taxi_bringup/
        ├── taxi_description/
        ├── taxi_examples/
        ├── taxi_interfaces/
        ├── taxi_localization/
        ├── taxi_mqtt_bridge/
        ├── taxi_navigation/
        ├── taxi_odometry/
        ├── taxi_serial_bridge/
        ├── taxi_teleop/
        └── third_party/             # generated, not tracked
```

| ROS 2 package | Responsibility |
|---|---|
| `taxi_bringup` | Vehicle, visualization and Vazy launch configurations |
| `taxi_description` | Adapted F1TENTH Xacro model and robot transforms |
| `taxi_examples` | Development examples and tests |
| `taxi_interfaces` | Custom interfaces, including timestamped `WheelTicks` |
| `taxi_localization` | Planar EKF configuration and lifecycle bringup |
| `taxi_mqtt_bridge` | MQTT mission, event, presence and position transport |
| `taxi_navigation` | A*, path smoothing, Pure Pursuit, control mux, ride manager and EKF trajectory history |
| `taxi_odometry` | Encoder kinematics and raw odometry trajectory |
| `taxi_serial_bridge` | Command transport, watchdog and sensor decoding |
| `taxi_teleop` | Gamepad input and manual vehicle commands |

The detailed engineering history, current limitations and next development steps are in [PROJECT_CONTEXT.md](PROJECT_CONTEXT.md). Repository-level coding-agent instructions are in [AGENTS.md](AGENTS.md).

## Setup and build

Use ROS 2 Lyrical and a supported Ubuntu environment. For ongoing development, use `feature/mvp-integration`; the stable branch may not include these features yet.

```bash
git clone --branch feature/mvp-integration https://github.com/matgaldino/Autonomous-Taxi.git
cd Autonomous-Taxi
source /opt/ros/lyrical/setup.bash
```

On a new machine, initialize rosdep once (`sudo rosdep init` if not already initialized, then `rosdep update`) and install the required ROS development tools. External packages are pinned in `dependencies.repos`; the setup script imports the LiDAR driver, applies its Lyrical compatibility patch and resolves ROS dependencies:

```bash
./scripts/setup_dependencies.sh
cd ros2_ws
colcon build --symlink-install
source install/setup.bash
```

MQTT requires a compatible Paho MQTT Python package (callback API v2). RViz, Xacro and robot_state_publisher are required on the visualization computer. Verify device paths, permissions and installed dependencies for your hardware. Do not run `colcon build` from the repository root.

### Vehicle bringup (Raspberry Pi)

Connect the STM32, LiDAR and gamepad receiver. Keep the ESC off for initial checks and stop any duplicate standalone nodes.

```bash
cd ~/Projects/Autonomous-Taxi/ros2_ws
source /opt/ros/lyrical/setup.bash
source install/setup.bash
ros2 launch taxi_bringup vehicle.launch.py
```

The launch starts teleoperation, serial bridge, wheel odometry, EKF, LiDAR, GPS, control mux, static test route publisher, path follower and filtered trajectory publisher. It starts in manual mode. For manual mapping/data collection without the static route:

```bash
ros2 launch taxi_bringup vehicle.launch.py enable_static_path:=false
```

### Remote visualization (development computer)

Configure both machines with the same ROS domain and working discovery (the project uses Tailscale and reciprocal static peers).

```bash
export ROS_DOMAIN_ID=0
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
export ROS_STATIC_PEERS='<other-machine-reachable-IP>'
```

Set the peer appropriately on **each** machine; the existing project checkouts already use persistent settings. Then:

```bash
cd ~/Projects/Autonomous-Taxi/ros2_ws
source /opt/ros/lyrical/setup.bash
source install/setup.bash
ros2 launch taxi_bringup visualization.launch.py
```

This launches the robot description and RViz with the saved configuration. Basic checks with the vehicle stationary:

```bash
ros2 lifecycle get /ekf_filter_node
ros2 topic hz /wheel_ticks
ros2 topic hz /odometry/filtered
ros2 topic hz /scan
ros2 topic hz /joy
ros2 run tf2_ros tf2_echo odom base_link
```

Expected telemetry is approximately 10 Hz; filtered odometry is configured for 20 Hz. A fresh gamepad stream is required for autonomous-mode admission.

## Embedded control and telemetry

The STM32 communicates with the Pi through USB VCP (`/dev/ttyACM0`, 115200 baud). Commands are sent at 20 Hz; sensor telemetry is emitted at approximately 10 Hz.

```text
C,<steering>,<throttle>
T,<timestamp_ms>,<left_ticks>,<right_ticks>,<imu_valid>,<ax>,<ay>,<az>,<gx>,<gy>,<gz>,<mag_valid>,<mx>,<my>,<mz>
```

Commands use signed normalized integers from -1000 to 1000. The corresponding ROS `Twist` fields (`linear.x` and `angular.z`) are normalized actuation values, **not calibrated m/s or rad/s setpoints**. Sensor packets contain a uint32 timestamp, cumulative int64 encoder counts, validity flags and calibrated sensor counts. The serial bridge converts these to SI units. The MCU handles counter wraparound and neutral transitions between driving directions.

### Wiring and calibration

| Function | Nucleo pin | Peripheral / STM32 pin |
|---|---|---|
| Left encoder A/B | A1/A0 | TIM2, PA1/PA0 |
| Right encoder A/B | D11/A4 | LPTIM1, PB5/PB7 |
| IMU SDA/SCL | D0/D1 | I2C1, PA10/PA9 |
| Steering servo | D9 | TIM1_CH1, PA8 |
| ESC | D10 | TIM1_CH4, PA11 |
| Serial link | ST-LINK USB | USART2 |

PWM outputs operate at 50 Hz. Steering endpoints: 1100–1700 µs, center 1400 µs. ESC endpoints: 1100–1900 µs, neutral 1500 µs. Encoders use 600 PPR ×4 quadrature decoding (2400 counts/rev) and 4.7 kΩ pull-ups to 3.3 V. I2C1 uses remapped pins to avoid conflicts with LPTIM1.

### Manual control and safety

| Gamepad input | Function |
|---|---|
| Left stick horizontal | Steering |
| RT | Forward throttle |
| LT | Reverse throttle |
| LB | Manual deadman and autonomous override |

The control mux selects manual or autonomous commands. It starts in manual mode; enabling autonomy requires recent joystick data, LB released and recent autonomous commands. Pressing LB disables autonomy. The mux monitors command (300 ms) and joystick (500 ms) freshness; the serial bridge has a 300 ms command watchdog and the firmware a 500 ms serial watchdog. A bridge write exception latches a fault and stops transmissions, relying on the MCU watchdog. Read-side recovery and physical failure response still need further validation.

**Important:** neutral is not guaranteed active braking. Collision detection and independent localization-health gating are not implemented yet. Do not perform autonomous runs in shared pedestrian areas. Use a supervised isolated test area, verified manual override and accessible ESC power-off. A near-curb incident during long-distance testing motivated the next safety milestone.

## Localization

### Wheel odometry

Two passive encoder wheels estimate longitudinal displacement and heading using asymmetric offsets from the vehicle centerline.

| Parameter | Value |
|---|---:|
| Encoder wheel radius | 0.0308 m |
| Counts per revolution | 2400 |
| Left lateral offset | 0.0970 m |
| Right lateral offset | 0.0934 m |
| Track width | 0.1904 m |

```text
meters_per_tick = 2*pi*radius / counts_per_rev
track_width = left_offset + right_offset
dl = delta_left_ticks  * meters_per_tick
dr = delta_right_ticks * meters_per_tick
ds = (right_offset*dl + left_offset*dr) / track_width
dtheta = (dr - dl) / track_width
```

Pose is integrated using midpoint heading; velocity uses MCU timestamp differences. The model assumes planar motion and adequate encoder contact. Effective rolling radius, slip and alignment errors can accumulate significantly over long distances.

### IMU and EKF

The MPU9250 gyroscope has fixed firmware bias calibration; the accelerometer uses six-position bias/scale calibration, and the AK8963 magnetometer uses sensitivity and per-axis corrections. The raw IMU does not provide orientation. A stationary gyro constraint produces a separate `/imu/data_ekf` stream. Magnetometer interference and barometer integration remain unvalidated.

The `robot_localization` EKF fuses wheel longitudinal velocity, the zero lateral-velocity constraint, wheel yaw rate and IMU yaw rate. It operates in planar mode at 20 Hz and publishes `/odometry/filtered` and `odom -> base_link`. Wheel odometry TF broadcasting is disabled during real bringup. Covariances remain provisional; stationary covariance handling was corrected locally in the December 15 session (verify commit). The filter does not fuse absolute position or heading measurements, so long-term drift remains possible.

### LiDAR and GPS

The RPLIDAR A2M8 is integrated into the vehicle launch, with a persistent USB device path and calibrated `base_link -> laser` transform. The current translation is (0.2918, 0, 0.0727) m and yaw is 2.42 rad. `/scan` is visualized in RViz; it is not yet used for localization or collision avoidance.

The Navilock NL-302U publishes NMEA-derived GPS data. Two experimental walks showed significant position scatter and an approximately 15 m endpoint discrepancy in the second test. This is an experimental estimate, not a formal sensor accuracy specification. GPS is excluded from local navigation; see [experiments/gps](experiments/gps).

Current TF chain:

```text
odom                     # local, drifting reference
└── base_link             # dynamic: EKF
    ├── laser             # physical LiDAR transform
    ├── imu_link          # IMU frame / robot description
    ├── gps_link          # GPS frame
    └── vehicle model transforms
```

Planned: SLAM Toolbox will provide `map -> odom` if validated, retaining the existing local EKF. Mapping and fixed-map localization have not yet been implemented. The route and pose consumers will need a consistent map-frame integration.

## Navigation

The navigation package reads a YAML road graph, finds a route using A*, and smooths corners with quadratic Bézier segments before publishing a `nav_msgs/Path`.

Example experimental route (local odom coordinates, meters):

```yaml
nodes:
  inicio: [0.0, 0.0]
  curva: [15.0, 0.0]
  fim: [15.0, -5.0]
edges:
  - [inicio, curva]
  - [curva, fim]
```

This is a test graph, not the final campus map. Positive X is forward initially, positive Y left. The road graph is undirected; geometric and turning-radius feasibility must be checked separately.

Pure Pursuit computes a lookahead target and uses the estimated EKF pose for normalized steering. Current real-launch parameters:

| Parameter | Value |
|---|---:|
| Control rate | 10 Hz |
| Lookahead | 1.0 m |
| Wheelbase | 0.257 m |
| Steering model maximum | 0.45 rad (not physically calibrated) |
| Normalized steering limit | ±0.7 |
| Maximum throttle | 0.30 |
| Curve / approach minimum throttle | 0.15 |
| Goal tolerance | 0.35 m |
| Corner cut / path spacing | 2.4 m / 0.1 m |

The follower reduces throttle in curves and near the destination, stops on missing/stale pose or invalid target, and latches goal stopping. This is not a closed-loop speed controller. The controller currently operates in the odom frame, and the goal and progress logic still requires further validation for arbitrary graph routes.

### RViz visualization

The adapted F1TENTH model provides an approximate visual representation of the TT-02. Its upstream license remains in `taxi_description/LICENSE-F1TENTH`. Upstream: [F1TENTH Gym ROS](https://github.com/f1tenth/f1tenth_gym_ros).

| Color | Topic | Interpretation |
|---|---|---|
| Blue | `/navigation/plan` | Planned route |
| Green | `/odometry/filtered_path` | EKF estimated history |
| Orange | `/odom/path` | Encoder-only estimated history |
| Red | `/scan` | Live LiDAR returns |
| Robot model | `/tf` | Current EKF pose |

RViz uses fixed frame `odom` and the configuration at `ros2_ws/src/taxi_bringup/rviz/vehicle.rviz`. Both trajectory publishers retain up to 2000 poses and publish at 2 Hz; histories reset on node restart. Blue–green agreement measures estimated tracking, not actual physical accuracy. Orange–green divergence compares localization estimates.

## MQTT and Vazy app

The Vazy backend submits a ride with origin and destination stop IDs. `taxi_mqtt_bridge` forwards missions into ROS 2; `ride_manager` plans two legs (pickup and destination), reports ride stages and optionally operates a simulated vehicle. The MQTT contract uses the prefix `vazy/v1/vehicles/vazy-1/`:

| Topic suffix | Direction | Purpose |
|---|---|---|
| `mission` | Backend → vehicle | Ride ID, origin, destination, timestamp |
| `events` | Vehicle → backend | Acceptance/refusal and ride status |
| `position` | Vehicle → backend | Estimated x, y, heading, speed and timestamp |
| `presence` | Vehicle → backend | Online/offline state |

Ride stages: `to_pickup`, `at_pickup`, `to_destination`, `completed`. Missions/events use QoS 1; position is QoS 0 at approximately 2 Hz, presence is retained with a last will. Current position coordinates are local filtered odometry, not verified campus map coordinates.

Set `MQTT_HOST` and `MQTT_PASSWORD` through the local environment using authorized broker credentials. Never commit secrets. On the development computer, in an isolated ROS domain and coordinated with the test backend:

```bash
ros2 launch taxi_bringup vazy.launch.py demo_mode:=true
```

Physical motion is disabled by default; demo and real-motion modes cannot be combined. The launch requires custom real map and stop files when physical motion is explicitly enabled and rejects the named demo/test files. This is a configuration guard, not a complete safety system. The physical MQTT workflow has not yet been validated. Avoid simultaneous demo and physical clients with the same MQTT ID.

## Main ROS 2 interfaces

| Interface | Message / service type | Purpose |
|---|---|---|
| `/joy` | `sensor_msgs/msg/Joy` | Gamepad |
| `/manual/cmd_vel` | `geometry_msgs/msg/Twist` | Manual actuation |
| `/navigation/cmd_vel` | `geometry_msgs/msg/Twist` | Autonomous actuation |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Selected actuator command |
| `/navigation/set_autonomy` | `std_srvs/srv/SetBool` | Mode request |
| `/wheel_ticks` | `taxi_interfaces/msg/WheelTicks` | MCU timestamp and encoder totals |
| `/imu/data_raw` | `sensor_msgs/msg/Imu` | Calibrated IMU measurements |
| `/imu/data_ekf` | `sensor_msgs/msg/Imu` | IMU with stationary yaw-rate constraint |
| `/imu/mag` | `sensor_msgs/msg/MagneticField` | Magnetic field |
| `/odom/wheel` | `nav_msgs/msg/Odometry` | Encoder odometry |
| `/odometry/filtered` | `nav_msgs/msg/Odometry` | EKF estimate |
| `/odom/path` | `nav_msgs/msg/Path` | Encoder path history |
| `/odometry/filtered_path` | `nav_msgs/msg/Path` | EKF path history |
| `/navigation/plan` | `nav_msgs/msg/Path` | Smoothed planned route |
| `/scan` | `sensor_msgs/msg/LaserScan` | LiDAR scans |
| `/vazy/mission` | `std_msgs/msg/String` | JSON ride request |
| `/vazy/events` | `std_msgs/msg/String` | JSON ride events |
| `/tf`, `/tf_static` | `tf2_msgs/msg/TFMessage` | Coordinate transforms |

## Experiments and data recording

Physical tests progressed from short straight paths to a 15 m + 5 m right-angle route and a longer route of roughly 80 m with two turns. Increased lookahead reduced steering oscillations; automatic stopping aligned with the route was observed on repeated short tests. In the long tests, the wheel and EKF estimates diverged by several meters in different directions. One repeat required manual intervention near a curb. Physical ground truth was not independently measured.

A reusable ROS Bag recording script was added for subsequent tests. It records encoder counts, IMU, odometry, plans, commands, scans, TF and diagnostics to a timestamped directory under `~/taxi_bags`. Recording validation is still pending as of the handoff.

```bash
cd ~/Projects/Autonomous-Taxi
./scripts/record_navigation.sh
```

Start recording before manual motion, stop using Ctrl+C, and inspect with `ros2 bag info <bag-directory>`. Keep raw bags outside Git. Replay only required sensor/TF topics in an isolated ROS domain with no active hardware controller. Never replay actuator commands into a live vehicle.

## Roadmap

- [x] STM32 motor/steering control and serial watchdogs
- [x] Manual gamepad control and autonomous command mux
- [x] Wheel encoders and calibrated IMU acquisition
- [x] Wheel odometry and planar EKF fusion
- [x] Integrated LiDAR with calibrated transform
- [x] Experimental GPS integration and accuracy evaluation
- [x] A* route planning, smoothing and Pure Pursuit
- [x] Remote RViz with planned, filtered and encoder trajectories
- [x] Physical short straight and curved navigation trials
- [x] MQTT contract and simulated app-controlled rides
- [x] Long-distance experiment identifying localization limitations
- [ ] Validate ROS Bag recordings and quantify moving-sensor errors
- [ ] Implement and validate independent collision/sensor-loss interlock
- [ ] Collect a LiDAR map at Sorbonne and validate fixed-map localization
- [ ] Integrate map-frame route planning and vehicle position
- [ ] Build real stop network and verify feasible routes
- [ ] Validate physical app-controlled rides in an isolated test environment
- [ ] Optional dynamic obstacle avoidance and closed-loop speed control

The next milestone is a reusable field dataset and reliable map-based localization, with safety validation before further autonomous trials.
