# Cleanflight physical-flight application

The primary backend targets the original SP Racing F3 Acro architecture with Cleanflight MSP; confirm the actual installed board and firmware through inventory before configuring it. In autonomous mode the Pi owns stereo localization, mapping, planning, trajectory tracking and the position/velocity/altitude outer loop. Cleanflight retains attitude estimation, ANGLE stabilization, rate PID, mixing and ESC outputs. The recovered `archive/duckiedrone_pidrone_pkg` and [original PIDrone](https://github.com/h2r/pidrone_pkg) use this same Pi/F3 division. Their legacy yaw-stick arming and battery shutdown routines are not used. Optional PX4 code remains isolated in `px4_flight.launch.py`. Use the [operator guide](OPERATOR_GUIDE.md) for the integrated application workflow.

**No physical calibration, propeller-free verification, commissioning, or flight is established by software tests.** Output defaults to disabled. Startup never arms. Missing measured data must keep output inhibited; a simulated profile is rejected for physical output.

## Manual stabilized flight

Select `manual_stabilized` on both computers. This uses the same native authenticated gateway,
serial transport, firmware inventory checks and `MSP_SET_RAW_RC` writer. The Pi supplies bounded
pilot receiver channels; Cleanflight ANGLE supplies attitude stabilization, PID and motor mixing.
There is no Pi attitude controller. The manual launch has no camera, IR, localization, mapping,
planner, tracker or autonomous mission nodes, and creates no autonomous command subscription.
Neutral roll/pitch means attitude leveling; altitude and position remain under the pilot's control.

On the Pi, update your existing checkout and build its existing Docker image:

```bash
git pull --ff-only
bash scripts/pi_deploy.sh build
mkdir -p deployment_data/config
bash scripts/pi_deploy.sh manual  # first connection is read-only; initializes saved manual YAML
```

The first manual invocation creates `deployment_data/config/manual_stabilized.yaml` from existing
saved serial, baud, operator key, Cleanflight profile and power settings, with output disabled.
Existing manual YAML is preserved. Inspect that file and correct any unconfigured serial/profile path. Reuse known X1200 scale/threshold configuration if available;
otherwise manual diagnostics still report CPU temperature and mark UPS voltage unavailable.
No camera paths are needed. The wrapper reads the serial identity from this file, maps only it
(and the existing I2C bus if present), and refuses conflicts with other deployed hardware applications.

An existing accepted Cleanflight profile or captured manual inventory can be reused unchanged.
In particular, preserve `deployment_data/config/cleanflight_manual_inventory.json`, the existing
serial path, receiver/AUX mapping, baud and operator key. No recapture or calibration is needed
for this startup/shutdown patch. Only for an installation with no inventory, stop all serial
consumers, remove propellers, and capture the installed firmware:

```bash
python3 scripts/capture_cleanflight_profile.py --device '/dev/serial/by-path/YOUR_CONTROLLER_ID' --baud 115200 --mode manual_stabilized --output deployment_data/config/cleanflight_manual_inventory.json
```

This never writes receiver commands or changes firmware. It derives RX_MAP, midpoint and AUX
values from the actual snapshot. Point `commissioning_file` in YAML to
`/var/lib/robotics/config/cleanflight_manual_inventory.json`. Manual read-only startup validates
its identity, receiver settings and packet structure even when evidence is incomplete. Telemetry
lists the missing entries; normal physical output stays inhibited. Normal flight requires only
the existing receiver fields plus genuine entries in the same JSON's `evidence` object:
`technician`, `firmware_source`, `rc_input_and_channel_map_test`, `angle_mode_test`, `aux_arm_test`,
`serial_loss_failsafe_test`, `process_loss_failsafe_test`, `independent_recovery_test`.
Reuse recorded results; fill missing entries only after the corresponding physical bench procedure.
Reuse the existing FC calibration and propulsion configuration. Verify board orientation, receiver
response and controller-confirmed ARM/ANGLE, then verify motor order/direction and stabilization
response with propellers still removed before any airborne test. No thrust table, mass/inertia, IMU conversion/covariance,
ground sensing or autonomous commissioning is required. These are not applicable to manual mode.
The inventory draft intentionally contains no invented evidence or authorization.

Firmware must match one of the already supported SRF3/CLFL layouts above. For mismatches, use the
installed firmware's configurator to verify RX_MSP is the sole receiver, eight-channel RX_MAP,
distinct AUX ARM and ANGLE activation ranges, accelerometer/ANGLE setup, and the previously
established native failsafe and physical recovery configuration. Manual mode accepts native
DROP as well as timed landing; autonomous mode still requires timed landing. DROP stops motors
and cannot land the aircraft. For DROP, the existing serial/process-loss and independent-recovery
records must describe the actual installed behavior, containment and independent electrical
emergency stop. Their availability alone does not establish their tested effectiveness.
Unsupported recovery settings remain readable but cannot authorize receiver output, including in
verification mode. No firmware change is required for the installed DROP policy. Recapture inventory after
intentional changes. Never flash automatically. Live UID/configuration packets must match the
saved record; ARM/ANGLE are confirmed by STATUS flags, not by command ACKs.

Use the existing `cleanflight_adapter/ros__parameters` in
`deployment_data/config/manual_stabilized.yaml` for this sequence; do not replace the file:

1. **Read-only inspection:** leave `hardware_output_enabled: false` and
   `propeller_free_verification: false` (the latter defaults to false). Start the existing Pi/Mac
   applications. Firmware, controller status and missing-evidence diagnostics remain available.
   Ctrl+C cleanly closes this provably read-only session, including failed initialization.
2. **Receiver verification, propellers removed:** stop the read-only session, set
   `hardware_output_enabled: true` and `propeller_free_verification: true`, then restart.
   S authorizes the session; at zero requested throttle, A requests ARM/ANGLE. Verify receiver
   channel directions/readback, FC attitude and ARM/ANGLE status, and D after confirmed touchdown.
   This explicit verification setting limits receiver throttle to the FC's recorded motor-idle
   value (within receiver idle..1200 us); it does not enable normal flight. R/F can check the
   bounded throttle channel and motor response with propellers removed. Essential identity, authentication,
   freshness, emergency, connection-loss and confirmed-disarm gates still apply.
3. **Complete actual records:** reuse previously established serial/process-loss and independent
   recovery results, or verify them propeller-free if genuinely missing. Save only actual
   observations and technician/source information under the eight existing evidence keys above.
   There are no new evidence fields, autonomous tests, measurements or calibration requirements.
4. **Normal manual operation:** after those checks, disarm and stop the application. Set
   `propeller_free_verification: false`, keep `hardware_output_enabled: true`, and restart.
   Missing evidence still inhibits normal output. With propellers removed, verify propulsion
   response and established recovery before installing propellers for supervised flight.
   S, A and deliberate R/F throttle then provide takeoff, flight and landing; directional keyboard
   and explicitly enabled hand inputs retain the existing mappings. D requires zero throttle and
   explicit touchdown confirmation. Startup never arms or restores a previous session.

For normal physical output, edit only these parameters in the existing persistent
`deployment_data/config/manual_stabilized.yaml` (or `$ROBOTICS_DATA_DIR/config/manual_stabilized.yaml`):

```yaml
cleanflight_adapter:
  ros__parameters:
    operating_mode: manual_stabilized
    hardware_output_enabled: true
    propeller_free_verification: false
    simulation_mode: false
    commissioning_file: /var/lib/robotics/config/cleanflight_manual_inventory.json
```

Retain the actual existing `commissioning_file` if verified records are stored under another name;
retain all serial, baud, receiver and authentication settings. This is a partial YAML example, not
a replacement file. The existing inventory must contain the installed AETR mapping, neutral
1500, throttle 1000, AUX1 ARM/AUX2 ANGLE with activation 1900 inside 1700–2100. Reuse captured
values and applicable physical results; do not substitute simulator evidence. No source edits
or verification-mode throttle cap are needed between normal launches.

```bash
# Pi, from the updated checkout; existing persistent data is retained:
bash scripts/pi_deploy.sh build
bash scripts/pi_deploy.sh manual
# Mac, using the existing environment and operator key:
python3 scripts/run_hand_control.py --host YOUR_PI_IP --mode manual_stabilized
```

Output permissions are frozen at launch; editing YAML does not enable a running read-only session.
Failed initialization is reported as a failure and cleaned up before output. Once output was possible
or observed, shutdown still requires current controller-confirmed disarming or retains recovery;
missing feedback and elapsed time never substitute for a safe-state confirmation.

Native Jazzy equivalent: `python3 scripts/run_drone.py --mode manual_stabilized --config /var/lib/robotics/config/manual_stabilized.yaml`.
Startup does not arm and does not send pilot receiver frames until an authorized session supplies
fresh input. The Mac connects read-only telemetry automatically in manual mode when the key is
available; **Connect flight** reconnects after a deliberate disconnect. Press **S** separately to authorize. Missing authorization is resolved by this session workflow; read-only output inhibition
is resolved only by the explicit YAML setting above. Genuine failures are reported with corrective
guidance. The autonomous advisory readiness page does not gate this mode.
After S and the first fresh pilot sample, the receiver stream starts at neutral roll/pitch/yaw,
minimum throttle, ARM inactive and ANGLE active. A separately requests ARM at zero throttle;
STATUS establishes whether Cleanflight actually armed. The dashboard reports adapter rejection
guidance and the installed Cleanflight 2.4.1 arming-disable mask and named reasons (for example
CALIBRATING, THROTTLE, ANGLE or ARM_SWITCH). Native arming inhibition is never overridden.

On the Intel Mac, using the existing Python 3.11 environment and shared mode-0600 key:

```bash
git pull --ff-only
# Only if this environment has not already been provisioned:
python3 -m pip install -e '.[hand]'
python3 scripts/run_hand_control.py --host YOUR_PI_IP --mode manual_stabilized --key-file ~/.config/drone/operator.key
```

The existing Tk application is required for reliable key-release/focus handling. Webcam and
MediaPipe are optional for keyboard flight. No pointing-reference calibration is needed.

| Key/control | Manual behavior |
|---|---|
| Connect flight / Disconnect flight | Connect telemetry without authorization / release a current disarmed session |
| S | Authorize the operator session; motors unchanged |
| A | Request ARM at zero pilot throttle, with current verified FC and ANGLE feedback |
| Up / Down | Forward / backward pitch while held |
| Left / Right | Left / right roll while held |
| Z / X | Counterclockwise / clockwise yaw while held |
| R / F | Increase / decrease throttle while held; release retains the selected throttle |
| Space | Neutralize roll/pitch/yaw, disable hand directions; throttle unchanged |
| H | Explicitly enable/disable valid webcam hand directions |
| D | At zero throttle, explicitly confirm physical touchdown and request disarm |
| E | Latch recovery and stop receiver writes; native FC failsafe/physical recovery applies |
| Q | Safe exit after fresh controller-confirmed disarmed status; airborne requests are rejected |

Take off by deliberately raising throttle after ARM confirmation. Land by manually controlling
attitude and reducing throttle; confirm touchdown before D. T, L and autonomous Hold are disabled.
Stick sensitivity and throttle rate are bounded, configurable through CLI or the window and saved
with **Save sensitivity**; throttle/session/arming state is never saved. Keyboard direction keys
supersede hand input. Hand tracking uses the existing straight-index estimate with smoothing and
a dead zone: screen-right/left commands roll, up/down commands forward/back pitch; yaw/throttle
remain on the keyboard. Tracking loss disables hand authority and neutralizes its directions;
H is required to enable it again. Focus loss clears held controls and hand authority, retaining
only deliberately selected throttle. A frozen UI cannot refresh pilot authority through network
heartbeats alone.

The dashboard separates requested pilot values, adapter operation acceptance, transmitted wire
channels, receiver readback, MSP transport ACK age, and FC-confirmed ARM/ANGLE. It reports actual
firmware, attitude and available battery telemetry. Unavailable values remain unavailable.

Propeller-free verification, before supervised manual flight:

1. Confirm the actual firmware/UID, RX mapping, ANGLE and ARM ranges; exercise each direction
   and throttle with motors unable to propel the aircraft. Confirm the displayed FC ARM/ANGLE bits
   and actual axis/motor response. No software test establishes this hardware response.
2. Confirm zero-throttle arming, deliberate throttle changes and explicit touchdown/disarm.
   Remove the webcam and both stereo cameras; keyboard operation must remain available.
3. Exercise Wi-Fi loss, frozen pilot input, serial loss and process loss separately. Verify RC
   transmission stops and the actual configured native failsafe/physical recovery operates as
   previously established. E must supersede ordinary commands. Software never substitutes an
   arbitrary airborne disarm or autonomous landing command.
4. Reconnect and verify no automatic rearming or throttle replay. Recovery remains latched;
   after physical recovery and confirmed FC disarm, restart Pi/Mac applications and authorize anew.
   Verify stable Pi power/temperature and aircraft battery before supervised testing.

These procedures require the actual aircraft and operator-controlled precautions. No physical
inventory, commissioning, recovery, Raspberry Pi timing or flight result is implied by automated tests.

## Firmware contract

The implemented packet layouts are pinned to [Cleanflight v1.13.0](https://github.com/cleanflight/cleanflight/tree/v1.13.0), source commit `a77bc76ab655b5b6d5b24e2f23fda56847117e7d`, protocol 0 / API 1.19, variant CLFL, board SRF3. Inventory the actual installed firmware before configuring it; do not flash or change receiver settings automatically. The installed Cleanflight 2.4.1 / API 1.39 / SRF3 layout is also supported and checked against [its tagged MSP source](https://github.com/cleanflight/cleanflight/blob/CLFL_v2.4.1/src/main/interface/msp.c). Its length-prefixed board identity, extended status and battery/motor queries 32/131 replace the retired MISC query. Unknown layouts remain rejected.

The adapter compares exact live UID, firmware, RX_MAP, FEATURE, AUX mode ranges, RX_CONFIG, PID-controller selection, RC_TUNING, RC_DEADBAND, MISC and failsafe snapshots. RX_MSP, the version-appropriate failsafe/battery configuration, distinct AUX ARM and ANGLE ranges and eight mapped channels are required. Autonomous mode retains the older FAILSAFE/VBAT feature checks or the 2.4 ADC battery-source check; manual mode compares battery configuration without requiring a battery sensor. Mixed receiver sources and 3D throttle are rejected. ARM/ANGLE/FAILSAFE status bits use the runtime BOXIDS mapping. `MSP_SET_RAW_RC` contains eight bounded channels. Its ACK proves packet acceptance only. Arming/disarming require subsequent STATUS feedback. There is no assumption of barometer, magnetometer, GPS, OFFBOARD, position control, or native takeoff/landing on the Acro.

The independent recovery evidence must establish the **actual** serial-loss and process-loss response, low-voltage response, operator recovery mechanism and safe response throughout the commissioned envelope. For manual mode, native DROP together with genuinely verified containment and an independent electrical emergency stop is supported using the same existing evidence records. An ordinary authenticated Wi-Fi session is not independent recovery evidence. For autonomous mode, Cleanflight's required fixed-throttle timed failsafe is not a position controller, altitude controller, guaranteed landing, or guaranteed independent pilot takeover. If the installed RX_MSP configuration cannot provide the required recovery for the selected mode with the fixed hardware, physical authorization remains blocked.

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
