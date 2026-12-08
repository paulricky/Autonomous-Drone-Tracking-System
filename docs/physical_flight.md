# Cleanflight physical-flight application

The primary backend targets the original SP Racing F3 Acro architecture with Cleanflight MSP; confirm the actual installed board and firmware through inventory before configuring it. The Pi owns stereo localization, mapping, planning, trajectory tracking and the position/velocity/altitude outer loop. Cleanflight retains attitude estimation, ANGLE stabilization, rate PID, mixing and ESC outputs. The recovered `archive/duckiedrone_pidrone_pkg` and [original PIDrone](https://github.com/h2r/pidrone_pkg) use this same Pi/F3 division. Their legacy yaw-stick arming and battery shutdown routines are not used. Optional PX4 code remains isolated in `px4_flight.launch.py`. Use the [operator guide](OPERATOR_GUIDE.md) for the integrated application workflow.

**No physical calibration, propeller-free verification, commissioning, or flight is established by software tests.** Output defaults to disabled. Startup never arms. Missing measured data must keep output inhibited; a simulated profile is rejected for physical output.

## Firmware contract

The implemented packet layouts are pinned to [Cleanflight v1.13.0](https://github.com/cleanflight/cleanflight/tree/v1.13.0), source commit `a77bc76ab655b5b6d5b24e2f23fda56847117e7d`, protocol 0 / API 1.19, variant CLFL, board SRF3. Inventory the actual installed firmware before configuring it; do not flash or change receiver settings automatically. The installed Cleanflight 2.4.1 / API 1.39 / SRF3 layout is also supported and checked against [its tagged MSP source](https://github.com/cleanflight/cleanflight/blob/CLFL_v2.4.1/src/main/interface/msp.c). Its length-prefixed board identity, extended status and battery/motor queries 32/131 replace the retired MISC query. Unknown layouts remain rejected.

The adapter compares exact live UID, firmware, RX_MAP, FEATURE, AUX mode ranges, RX_CONFIG, PID-controller selection, RC_TUNING, RC_DEADBAND, MISC and failsafe snapshots. RX_MSP, the version-appropriate failsafe/battery configuration, distinct AUX ARM and ANGLE ranges and eight mapped channels are required. The older profile retains FAILSAFE/VBAT feature-bit checks; the 2.4 profile checks its ADC battery source instead of obsolete feature bits. Mixed receiver sources and 3D throttle are rejected. ARM/ANGLE/FAILSAFE status bits use the runtime BOXIDS mapping. `MSP_SET_RAW_RC` contains eight bounded channels. Its ACK proves packet acceptance only. Arming/disarming require subsequent STATUS feedback. There is no assumption of barometer, magnetometer, GPS, OFFBOARD, position control, or native takeoff/landing on the Acro.

The independent recovery evidence must establish the **actual** serial-loss and process-loss response, low-voltage response, operator recovery mechanism and safe response throughout the commissioned envelope. Cleanflight's fixed-throttle timed failsafe is not a position controller, altitude controller, guaranteed landing, or guaranteed independent pilot takeover. If the installed RX_MSP configuration cannot provide the required independent recovery with the fixed hardware, physical authorization remains blocked. An ordinary authenticated Wi-Fi session is not independent recovery evidence.

## Measured configuration

Use `deployment_data/config/physical_flight.yaml`, distinct from read-only bench `hardware.yaml`. Preserve original persistent USB names, including colons, everywhere. The Docker wrapper resolves nodes only when constructing `--device`; it preserves the original identities with narrow bind mounts. All paths must resolve to accessible character devices with distinct `stat().st_rdev` identities. The stereo YAML must match left/right names and image dimensions, retain existing RMS <= 1 pixel / >= 8 usable pair requirements, and pass configured baseline-consistency bounds. Reuse the existing accepted calibrated translation and recorded physical baseline information; an engineering tolerance is allowed with explicit provenance. The approximately 0.0565 m lens-centre separation is historical evidence, not a replacement for calibrated extrinsics. The saved 640×480 MJPG / 100 FPS calibration is preserved unless independent evidence invalidates it.

The native commissioning JSON schema is enforced in `cleanflight_profile.cpp` and `CleanflightConfig::validate`. `capture_cleanflight_profile.py` creates a **read-only inventory draft**, never a readiness record. Populate its fields with actual measurements:

- `evidence`: technician, firmware_source, rc_input_and_channel_map_test, angle_mode_test, aux_arm_test, ground_detector_test, serial_loss_failsafe_test, process_loss_failsafe_test, independent_recovery_test, thrust_and_voltage_test, imu_axis_scale_bias_test, timing_test, takeoff_landing_clearance_test. Values identify recorded procedures/results, not declarations invented by a script.
- `control`: max_tilt (rad), max_yaw_rate (rad/s), yaw_gain, yaw_damping; roll_us_per_rad, pitch_us_per_rad, yaw_us_per_rad_s and measured ±1 signs; state_max_age, feedback_max_age, command_max_age (seconds, <= .25); max_position_variance (m²), max_attitude_variance (rad²); takeoff_height, vertical_speed, landing_speed, ground_height, ground_tolerance, ground_speed, ground_angular_speed, ground_dwell (>= .5 s), operation_timeout; max_acceleration, max_jerk; valid measured battery_min/battery_max interval; logical-to-wire channel_map permutation, eight neutral channels, arm_aux, angle_aux, arm_on/off, angle_on, idle_throttle; monotonic throttle_us/specific_thrust (m/s²) table covering hover over the **entire** accepted battery interval; hold_gains {kp,kd,ki,integral_limit,max_error}. RC microseconds must be integral and bounded. Do not substitute nominal simulation gains or thrust values.
- `imu`: acceleration_scale, gyro_scale, acceleration_bias, gyro_bias (three axes, SI conversion from actual raw units); body_from_controller proper rotation; acceleration_variance, angular_variance, attitude_variance, timestamp_uncertainty_s, sample_latency_s. MSP attitude supplies relative heading, not compass north.
- `navigation`: verified_launch_minimum/maximum in map meters, verified_launch_lifetime_s (<=30 s); max_velocity, max_acceleration, max_yaw_rate, vehicle_clearance_m, braking_acceleration_mps2, actuation_latency_s, localization_margin_m, max_jerk. These must match YAML. Survey the entire takeoff, landing and yaw swept volume; startup does not infer unobserved side/rear/overhead/underside clearance.

Reuse recorded camera-to-body translation and nominal additional rotation; the conventional optical-to-FLU transform is already implemented. Record host receipt timing separately from unknown exposure timing. Configure initial body/map attitude and origin, visual covariance, IMU bias process noise, gyro bias walk, timing uncertainty and stationary initialization bounds. Measured/calibrated values, engineering uncertainty bounds and configurable acceptance thresholds have different provenance: bounded estimates are allowed where technically sufficient, and do not become measured evidence merely by entering YAML. Reference-motion and timing diagnostics validate those assumptions before physical flight. Legacy range covariance/reference are optional; zero disables that correction in stereo/IMU fusion. The estimator uses bounded delayed IMU history, gravity alignment, stationary accelerometer bias estimation, covariance propagation, gated visual/range updates and explicit loss; stale VO or IMU is not silently replaced by truth or dead reckoning. Restart/reinitialize on the ground after localization loss; reconnection cannot clear flight latches.

The Sharp IR sensor is intentionally disconnected and excluded from this installation. Select `cleanflight_adapter/ground_source: stereo`; the physical launch then starts no IR/range acquisition process. No ADC, IR calibration, IR timeout or 10–80 cm sensor branch gates this profile. Optional existing ADC support remains available for other legacy profiles.

`GroundObservation` reports a calibrated stereo plane in FLU `base_link`, body-origin vertical clearance, support, engineering uncertainty and source validity/freshness. It is separate from optical-axis/obstacle depth and map-frame displacement. The 0.145 m overall aircraft height is not camera-to-ground distance. Current IMU gravity and verified mounting are required for production ground confirmation; nominal body-up remains available in isolated diagnostics. Invalid/stale/unseen ground cannot confirm ground contact or permit grounded disarm. The controller also requires fresh localized stationary state and dwell. Continuous visibility at all attitudes/altitudes is not assumed.

[X1200](https://wiki.geekworm.com/X1200_Hardware) power monitoring reads its existing I2C fuel gauge separately from the control loop; register scale, supply threshold and thermal bounds require verification on the installed revision. Its UPS-cell voltage is distinct from the aircraft LiPo voltage reported by the commissioned Cleanflight VBAT input. No unavailable aircraft power telemetry is invented.

## Operator and deployment commands

Use the exact ordered camera/bench commands in [PI_DEPLOYMENT.md](PI_DEPLOYMENT.md). After measured configuration and commissioning, the single Pi application is:

```bash
export LEFT_CAMERA_DEVICE='/dev/v4l/by-path/YOUR_LEFT_ID'
export RIGHT_CAMERA_DEVICE='/dev/v4l/by-path/YOUR_RIGHT_ID'
export FLIGHT_CONTROLLER_DEVICE='/dev/serial/by-path/YOUR_CONTROLLER_ID'
bash scripts/pi_deploy.sh build
bash scripts/pi_deploy.sh flight
```

This maps only the selected cameras, serial node and existing I2C bus; no privileged container or whole `/dev` mount. It starts `scripts/run_drone.py` in Docker. Native equivalent in a sourced Jazzy workspace: `python3 scripts/run_drone.py --config /var/lib/robotics/config/physical_flight.yaml`. `hardware_output_enabled` remains false until explicit operator commissioning changes it. The software does not grant itself physical-flight authorization.

Generate and privately transfer one random >=32-byte operator secret; both copies must be mode 0600. Synchronize Mac/Pi wall clocks (400 ms packet freshness). Restrict UDP 7447 to the operator network; HMAC authenticates but does not encrypt packets. ROS discovery defaults to localhost. Mac Python 3.11:

```bash
python3 -m pip install -e '.[hand]'
python3 scripts/calibrate_pointing_reference.py --frame-id YOUR_MAP_REFERENCE --reference-error-deg YOUR_MEASURED_ERROR
python3 scripts/run_hand_control.py --host YOUR_PI_IP --key-file ~/.config/drone/operator.key
```

Align with surveyed map +X/+Y/+Z and collect the prompted independent samples; calibration includes angular uncertainty and expiration. Recalibrate after moving the webcam/operator reference or resetting the map. Pointing supplies a map objective, never RC or attitude. Excessive uncertainty, expiration, frame mismatch, bent/invalid fingers and stale observations inhibit intent. Heading changes are handled by the onboard planner; normal navigation rotates at rest before translating forward. Stabilization corrections may oppose disturbances.

S enables the authenticated session; A separately requests arm; T requests one takeoff. Space holds and inhibits pointing until S. L lands and latches navigation off; E has priority and latches emergency recovery. D requires fresh range/state ground dwell and disarmed feedback is separately confirmed. Q keeps the application alive until fresh ground/disarming confirmation. Closing a terminal is not a recovery mechanism. Navigation, sensor, state, map and control faults retain inhibition and delegate to the validated recovery policy; lost critical feedback stops MSP output for the commissioned FC failsafe. LAND, hover, neutral RC and motor disarm are distinct operations.

## Automated simulated-hardware validation

In a provisioned, sourced Jazzy workspace:

```bash
MAKEFLAGS=-j2 colcon build --base-paths src --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
python3 scripts/validate_cleanflight_integration.py --output /tmp/cleanflight-validation-new
colcon test --base-paths src
colcon test-result --verbose
```

The integration tool creates an explicitly simulated profile and a Linux PTY, renders stereo from a fictitious attitude/thrust plant, and sends authenticated operator packets through the production gateway. Truth is confined to rendering and evaluation. These tests do not emulate the exact FC electrical/firmware timing and do not establish physical readiness. Record actual automated, ARM64, propeller-free, commissioning and supervised-flight results separately.
