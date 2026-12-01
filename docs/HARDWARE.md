# Hardware handoff and verification requirements

Hardware mode is disabled by default and cannot be enabled by setting a ROS parameter alone. `hardware.launch.py` and `PhysicalMotorDriver` both refuse physical output. No physical motor port, GPIO or serial device was opened. Completing these templates does not constitute motor approval.

Populate `src/mecanum_bot_navigation/config/hardware.template.yaml` with measurements and actual model information:

- LiDAR model, supported ROS 2 driver/version, electrical interface, USB serial identity if applicable, scan rate, angle ordering, timestamps, usable min/max range, blind sectors and range/no-return conventions.
- Sensor x/y/z and roll/pitch/yaw relative to base_link. This 2D implementation supports a level plane; roll/pitch must be zero within calibration tolerance. Ensure the scan clears the chassis and wheels.
- Overall collision envelope including wheels, cables, payload and protrusions; wheel radius under load; wheelbase and track between wheel centres; X versus O roller arrangement; motor ordering and direction polarities; wheel-rated maximum RPM.
- Motor-driver model, bus/voltage/current requirements, control mode, braking versus coasting semantics, connection/ACK behavior, enable pins and hardwired E-stop. No Raspberry Pi pin layout is assumed for the Intel board.
- Encoder availability, measured counts per wheel revolution, quadrature convention, gear ratio, sample period, timestamp origin, units and feedback loss behavior. Wheel velocities must be measurements, never copies of setpoints.
- Braking deceleration, controller latency, communication timeout, PID gains and speed/acceleration limits validated on the actual floor, at actual load and battery condition.
- Optional IMU model, axes, TF, update rate, synchronization, biases and covariance. Fusion is optional and must not create a second odom TF publisher.

Motor integration implements `MotorDriver.set_speeds`, `stop`, `healthy`, and `close` behind the existing HAL. The four requested wheel rates are rad/s in FL/FR/RL/RR order with configured polarity; the adapter owns device addressing and conversion to the eventual driver protocol. A real backend must verify acknowledgments/feedback freshness, reject nonfinite or malformed responses, brake on a missing heartbeat, and require a new valid command after reconnect. Closed-loop PID requires genuinely measured wheel velocities. Prefer MCU-owned speed loops if a USB serial microcontroller is selected; Linux still performs navigation and command gating.

The optional JSON-line packet builder in `motor_hal.serial_command` is an interface template, not a driver for an invented motor model:

```json
{"seq": 17, "enable": false, "rad_s": [0.0, 0.0, 0.0, 0.0]}
```

A future MCU firmware must validate wheel count, range, finite values, sequence and command age; require explicit enable; return the acknowledged sequence plus stamped measured wheel speeds; and independently disable the driver on host silence. Firmware, USB reconnect behavior, electrical wiring and physical brake/E-stop tests require the actual hardware. No GPIO assumptions are embedded in the software.

Before authorized motor testing, verify polarity and ordering with wheels lifted and mechanically safe, then measure forward/backward/strafe/diagonal/yaw odometry against independent distances and angles. Validate watchdog and hardwired E-stop with host/serial loss. Measure stopping envelopes and slip at conservative speed before changing software margins. Verify `map -> odom -> base_link -> laser_frame` has exactly one publisher per edge.

A 2D LiDAR cannot see every obstacle. Its inner blind zone, beam gaps, scan height, glass/absorbent surfaces, furniture overhangs, low objects, stairs and floor edges need environment restrictions or independent detection/protection. Hardware mode remains disabled until safe navigation can be established for the actual environment. No camera/depth dependency is required or included by this project.

Live RF2O/SLAM behavior, repeated missions, collision contact reporting, map quality, actual trajectory, UP Squared CPU/RAM/thermal performance and return accuracy remain physical/live validation tasks. All supplied numeric robot dimensions are simulation fixtures; every physical value in the hardware template is intentionally null.
