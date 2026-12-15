# Autonomous-Taxi — Codex instructions

## Read before working

- Read **`PROJECT_CONTEXT.md` in full** for the technical handoff, hardware, ROS graph, known failures, MQTT contract, field-test history and next steps. It records the state on 15 December 2026; check current code and local diffs for newer changes.
- Read `README.md` for the public architecture and setup. The actual implementation is the source of truth.
- Work on `feature/mvp-integration`. `main` is stable. Start with `git status --short`, `git branch --show-current` and `git log -5 --oneline`.

## Collaboration

- Communicate in concise Brazilian Portuguese; code, comments, commits and README in English.
- Default to reading, explaining and proposing a small diff. Matheus explicitly controls changes: obtain approval before modifying files. If he authorizes implementation, limit the scope and show the diff. Never autonomously commit, push, merge, delete branches, install system packages, flash firmware or run a command that enables vehicle motion.
- Prefer incremental changes and selected-package builds in `ros2_ws/`. Keep working features, avoid full rewrites, unnecessary dependency changes and repeated diagnostics. After validation, Matheus commits/pushes on one machine and pulls on the other.
- Don't overwrite uncommitted changes, expose credentials, commit raw bags/build artifacts or invent test results. Distinguish source evidence, hypothesis and human-confirmed observations.

## Physical safety — mandatory

- This is a physical RC vehicle. Do not autonomously drive or enable `/navigation/set_autonomy` yourself. Motor/steering tests require human authorization, an isolated authorized area, reliable gamepad override and accessible ESC shutoff. Keep ESC off or wheels restrained during software tests.
- Preserve the control mux's LB/manual override, command and joystick watchdogs and STM32 serial watchdog. Neutral ESC is not guaranteed braking. No automatic rearm after a fault. Never remove interlocks for a demo.
- A near-curb collision occurred on an 80 m run. Independent LiDAR/sensor freshness interlock and stopping-distance validation are pending. Manual field data collection only until safety and location are validated. No autonomous trials among pedestrians.
- Replay ROS Bags only in an isolated ROS domain with no hardware bridge or live vehicle control nodes. Never replay actuation topics into a live vehicle graph.

## Technical constraints

- ROS 2 Lyrical; build inside `ros2_ws`, `colcon build --symlink-install --packages-select <changed packages>`. Source `install/setup.bash` again. Both Pi and Nitro already use two-way Tailscale ROS static discovery; don't change it without evidence.
- Current EKF owns `odom -> base_link`; wheel odom TF disabled in real launch. Keep 20 Hz and current Pure Pursuit parameters unless data justifies a change. GPS excluded from EKF, magnetometer not fused. No arbitrary covariance changes.
- Throttle/steering Twist fields are normalized commands, not m/s and rad/s. RViz blue planned, green filtered odom, orange raw wheel odom. None is physical ground truth.
- SLAM Toolbox mapping/localization and collision monitor are **not implemented yet**. Preserve local EKF and add `map -> odom` if mapping is validated. Planner/follower/ride manager/telemetry must use consistent map frames; changing RViz alone does not correct navigation.
- Don't use fictitious/demo maps for physical missions. Static planner and ride manager must never both publish the route; simulated odometry must not coexist with real EKF.

## Next session — 16 Dec 2026, 2 hours at Sorbonne

1. Verify builds, gamepad, TF, sensor topics and bag recording with ESC off. Check local changes and dependencies.
2. Collect a reusable bag while manually driving the selected Sorbonne paths. If SLAM is ready, map concurrently; otherwise process offline. Revisit landmarks if safe; avoid crowds and save field notes.
3. Inspect and save occupancy grid **and serialized pose graph** if mapping works. Try fixed-map localization under manual control only.
4. Prioritize a verified collision interlock before any autonomous test, and integrate map-frame localization next. Do not promise a full physical MQTT demonstration in two hours.

Detailed timetable, design and open issues: `PROJECT_CONTEXT.md`, sections 9–13.
