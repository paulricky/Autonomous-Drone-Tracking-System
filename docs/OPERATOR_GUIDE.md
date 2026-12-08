# Operator guide

For camera-free physical keyboard/hand piloting, select **manual_stabilized** on Mac and Pi and
follow [manual stabilized startup, bindings and bench verification](physical_flight.md#manual-stabilized-flight).
Use `bash scripts/pi_deploy.sh manual` and
`python3 scripts/run_hand_control.py --host YOUR_PI_IP --mode manual_stabilized`.
Manual throttle controls takeoff/landing; neutral directions level attitude. Autonomous readiness,
pointing calibration, stereo, localization and ground sensing do not apply to that mode.


The primary applications are `scripts/run_drone.py` on the Pi and
`scripts/run_hand_control.py` on the Intel Mac. The Mac window combines connection,
calibration, diagnostics, commissioning records, readiness, a flight dashboard and
session export. Its maintenance transport uses authenticated SSH; flight requests
use the existing HMAC-authenticated UDP gateway. Neither connection authorizes
propulsion. Startup never arms or takes off.

The primary controller implementation targets the original Cleanflight MSP
architecture. Verify the installed board, firmware and receiver configuration;
the implementation's supported profile is not proof of aircraft compatibility.
PX4/MAVROS remains optional. Read [physical commissioning](physical_flight.md)
before any hardware-facing procedure. Calibration and diagnostics require output
inhibited; supervised physical commissioning remains a separate process.

## Prepare and deploy the Pi

Use Ubuntu 24.04 ARM64, ROS 2 Jazzy and the existing Pi 5, OV9281 cameras,
controller and sensors. Follow [Pi deployment](PI_DEPLOYMENT.md#prepare-the-pi)
for Docker and host device prerequisites. From the repository root on the Pi:

```bash
bash scripts/pi_deploy.sh build
bash scripts/pi_deploy.sh status
bash scripts/pi_deploy.sh start
bash scripts/pi_deploy.sh logs
```

`start` runs inert diagnostics without camera/controller device mappings.
`build` records source/image evidence and preserves `deployment_data/`. A native
Pi build and native Pi runtime measurements remain distinct from AMD64 or
emulated checks. Do not treat a successful build as commissioning evidence.

Before camera acquisition, verify persistent identities and modes on the Pi:

```bash
v4l2-ctl --list-devices
ls -l /dev/v4l/by-id /dev/v4l/by-path
ls -l /dev/serial/by-id /dev/serial/by-path
v4l2-ctl -d 'ACTUAL_LEFT_PERSISTENT_PATH' --list-formats-ext
v4l2-ctl -d 'ACTUAL_RIGHT_PERSISTENT_PATH' --list-formats-ext
```

Select capture nodes rather than metadata interfaces. Cover one lens at a time
in preview to establish left/right ordering. Camera identities displayed by the
Mac application are historical defaults, not a fresh inventory. Preserve USB
port assignment when identical cameras lack unique serial numbers. Paths
containing colons are supported; retain the original persistent names in
configuration, datasets and calibration. Do not replace them with `/dev/videoN`.

## Prepare the Mac and connection

Use Python 3.11 with an Intel-compatible interpreter. In the repository:

```bash
python3 -m venv .venv
source .venv/bin/activate
python3 -m pip install -e '.[hand]'
python3 -c 'import tkinter, cv2, mediapipe'
```

Tk must be supplied by the Python installation. Allow webcam access for the
Python application in macOS privacy settings when starting hand tracking.
Calibration and Pi diagnostics do not require the Mac webcam or a valid pointing
reference.

Set up SSH public-key access to the Pi, verify its host-key fingerprint through
a trusted channel, and complete the initial SSH connection interactively:

```bash
ssh YOUR_PI_USER@YOUR_PI_HOST
```

The UI uses `BatchMode=yes`; it cannot prompt for passwords, host-key acceptance
or a key passphrase. Load a protected SSH key into your SSH agent if needed.
The Pi account must be able to run Docker without an interactive privilege
prompt. SSH grants maintenance access only; it does not create a flight session.

Provision one random operator secret, at least 32 bytes, in the Mac key file
and the Pi's `deployment_data/config/operator.key`, both with mode `0600`.
Generate it once; preserve an existing provisioned key. For example, on the Mac:

```bash
umask 077
python3 - <<'PY'
from pathlib import Path
import secrets
path = Path.home() / '.config/drone/operator.key'
path.parent.mkdir(parents=True, exist_ok=True)
with path.open('x') as stream:
    stream.write(secrets.token_hex(32) + '\n')
PY
scp ~/.config/drone/operator.key YOUR_PI_USER@YOUR_PI_HOST:ACTUAL_CHECKOUT/deployment_data/config/operator.key
ssh YOUR_PI_USER@YOUR_PI_HOST 'chmod 600 ACTUAL_CHECKOUT/deployment_data/config/operator.key'
```

The exclusive create fails if a key already exists. Transfer that existing key
instead when reconnecting to an established deployment. Maintenance-only
sessions work without a flight credential. In **Connection**, use **Load flight
credential** after provisioning it; loading grants no session or propulsion
authority. Keep both clocks synchronized: authenticated
flight packets have a 400 ms freshness bound. Restrict UDP 7447 to the operator
network; authentication does not encrypt flight packets.

Launch the primary window:

```bash
python3 scripts/run_hand_control.py --host YOUR_PI_IP \
  --ssh-host YOUR_PI_USER@YOUR_PI_HOST \
  --key-file ~/.config/drone/operator.key
```

`--camera` selects the laptop webcam index; `--calibration` selects the persistent
pointing-reference file. The default is
`calibration_data/hand/pointing_reference.json`. `--legacy-window` retains the
developer flight-only OpenCV window; use the default unified window for routine
workflows.

In **Connection**, enter the SSH destination and actual Pi source checkout.
Select the measured configuration target: `hardware.yaml` for camera/bench
preparation, or `physical_flight.yaml` for the separately commissioned native
application. Reconnect maintenance after changing this selection.
The default maintenance container is `robotics-preview`. Start acquisition-only
preview using the button, then **Connect / reconnect maintenance**. For an
existing perception/flight application, select its existing container instead;
connecting maintenance opens no camera device and starts no controller process.
Reconnect after replacing/stopping its container. The connection report contains
configuration revision, session identifier and available datasets; use Pi
`status` for source/image/container provenance. SSH maintenance freshness and
flight UDP freshness are separate observations.
Keep Mac and Pi system clocks synchronized. Diagnostic snapshots more than one
second old (including transport delay) are hidden; a newly received queued
snapshot does not make an old measurement current.

## Interactive stereo calibration

In **Stereo calibration**, enter both verified camera identities, inner-corner
columns/rows, actual printed square width in metres, supported width/height/FPS
and four-character pixel format. The form also exposes accepted-pair count,
host-receipt pairing tolerance, minimum sharpness/board coverage, maximum clipped
pixel fraction and minimum pose distance.

Inner corners are intersections inside the checkerboard, not printed square
counts. Measure several actual printed squares with a ruler, divide their
combined width by the number of squares, and convert millimetres to metres by
dividing by 1000. Printing scale can change the real square size. Keep the board
flat; do not substitute a nominal file dimension for its measured print.

Acquisition-only preview requires camera identities, resolution, frame rate and
pixel format; checkerboard dimensions and square width are needed only when
creating a capture dataset. The primary sequence is:

1. In **Connection**, start acquisition-only preview and connect maintenance.
   It launches only the native UVC acquisition node, without calibration,
   navigation or controller transport. A running preview/bench/physical owner
   prevents another acquisition launch. Close other camera viewers.
2. Return to **Stereo calibration** and choose **Create dataset**, using a
   descriptive persistent dataset name. Select **Live stereo**. Both cameras
   must show current images before any capture. Creation starts paused;
   choose **Resume capture** when ready. Settings collapse to leave room for
   both previews; **Show / hide settings** reopens the form.
3. Hold the entire board visible in both views. Corner overlays and the quality
   panel report board detection, sharpness, clipped exposure, coverage,
   host-receipt skew and rejection reasons. Resolve each reason rather than
   repeatedly capturing an unchanged pose. The progress bar shows accepted
   pairs, dataset state and automatic-capture status. The last manual capture
   result remains separate from the next-pair assessment. Hold still while pairing.
4. Choose **Capture pair**, or **Auto capture** for criteria-based capture
   at most once every two seconds. Move across image regions, change distance
   and tilt between accepted pairs. Repetitive poses are rejected. Receipt
   timing does not establish hardware exposure synchronization.
5. Select an accepted pair and **Inspect selected pair**. Inspection shows
   recorded images until **Live stereo** returns to current acquisition.
   **Delete / replace selected** removes that pair and invalidates any previous
   solve; resume and capture a replacement. Review dataset progress and quality.
6. **Pause** disables capture; **Cancel / preserve** cancels acquisition while
   retaining committed pairs. **Resume dataset** reloads its recorded settings
   after a disconnect/restart; then select **Resume capture**. A new incompatible
   acquisition setup requires a new dataset name. Missing referenced images
   cause an explicit recovery error; restore them before resuming.
7. Once the configured accepted count is reached, choose **Run calibration**.
   The existing native solver executes with a 300-second bound, while preview
   remains independent. Inspect solve state, matrices, per-camera/stereo RMS,
   estimated baseline, rectification vertical residual/accepted and rejected
   pair IDs, and difference from the historical 0.0565 m reference.
   Poor fits, incompatible ordering/geometry and invalid matrices are rejected.
   RMS describes fit error; it does not measure physical depth accuracy.
8. Choose **Persist camera settings** to copy capture identities, dimensions,
   FPS, format and pairing tolerance into the selected measured configuration.
   Use **Hardware & commissioning** for the remaining measured parameters.
   Its camera identities and resolution must match the dataset.
   Persist the configuration in acquisition-only preview, then choose
   **Persist selected calibration**. This records the selected calibration paths
   and revision; it does not start production perception.

Datasets and immutable calibration results live under
`deployment_data/calibration/DATASET/`. `dataset.json` is the interactive
manifest; PNG pairs and the selected `stereo_REVISION.yaml` survive ordinary
updates. Existing headless CSV/PNG capture and native calibration commands remain
documented in [Pi deployment](PI_DEPLOYMENT.md#identify-and-calibrate-cameras).
For a compatible CLI dataset, enter its name and actual capture/board settings,
then **Import CLI dataset**. The importer validates the existing CSV, identities,
pair files, timing and board quality while preserving original files and
reporting rejected entries. Missing legacy FPS/pixel-format evidence remains
explicitly unverified; typed settings do not silently certify acquisition.

Stop acquisition-only preview, then choose **Start calibrated diagnostics** in
Connection. This uses saved `hardware.yaml` and the existing native
acquisition/perception launch, with calibration/configuration read-only;
it starts no controller or navigation process. Reconnect maintenance to
`robotics-preview` and inspect perception diagnostics for the loaded
calibration revision, identities, resolution and compatibility. Persistence is
distinct from observed production loading. A calibration/configuration edit
requires no image rebuild; startup parameters require application restart.
For a shell equivalent with the same verified camera environment variables:

```bash
bash scripts/pi_deploy.sh preview-stop
bash scripts/pi_deploy.sh perception
```

Prepare `physical_flight.yaml` separately by selecting that target in Connection,
reconnecting to acquisition-only preview, persisting measured camera settings
and selected calibration, and completing its additional native parameters.
Working bench perception does not constitute physical commissioning.

## Production diagnostics and depth validation

In **Diagnostics**, select **Raw**, **Rectified**, **Disparity**, **Depth** or
**Spatial**. The service subscribes to the selected image/cloud products and
reuses production outputs; it never acquires another camera. **None** removes
these subscriptions. Switching tabs also deselects expensive views. Raw preview
works during acquisition-only calibration; rectification/depth/VO/map/trajectory
outputs require the corresponding calibrated production components to be
running. Their absence is reported as unavailable, not as zero-valued telemetry.

The diagnostics panel presents actual subscribed pose/odometry/state, path,
perception diagnostics and onboard-health observations with ages/validity.
**Spatial** presents a bounded occupied-point sample and its frame; it is not a
full interactive 3-D scene or a separate mapping pipeline. Invalid/stale images
disappear. Check acquisition/processing rates, frame age, pair skew, disparity
coverage, localization health and loading status where their producer reports
them. Missing power/throttle/temperature measurements remain unverified.

For independent depth validation:

1. Keep actuator output inhibited and use calibrated perception, not the
   acquisition-only preview. Place a stationary, textured target in the shared
   camera field of view.
2. Independently measure its optical-axis distance from the stereo reference
   origin in metres. Near the image centre, keep the target perpendicular to
   the optical axis. Off-axis depth is camera-axis Z, not slant range.
3. Select **Depth**, enter the measured distance and click the target in the
   first image. The returned record compares the median valid depth in a
   small pixel patch with the reference, reporting error, relative error,
   patch/image valid coverage, pixel, frame and source timestamp.
4. Repeat at independently measured distances and image regions. Check the
   error against measured operating limits; the UI does not invent a physical
   acceptance tolerance. A blank/invalid patch requires texture, visibility,
   pairing and calibration correction before retrying.

Each depth sample persists in `deployment_data/operations/depth_validation.json`
and the evidence store. The latest sample replaces the standalone sample file;
it is not an automatically accumulated metrology dataset. Measurement entry
does not independently certify accuracy or readiness.

## Measured configuration and commissioning

Legacy configuration is accepted as schema version 0. The operator's validated
save preserves a `.yaml.previous` backup and records version 1 under
`deployment.ros__parameters.configuration_schema_version`, without renaming
parameters or fabricating measurements. Unsupported future versions fail before
device initialization; restore compatible software/configuration through the
documented rollback workflow.

**Hardware & commissioning** lists each supported evidence condition with its
measurement instructions. Enter a valid JSON value, units/acceptance criteria
where relevant, an evidence kind, and the measurement method or record reference.
Choose **Record measurement**. Distinguish automatically acquired, manually
measured, independently verified hardware, recorded physical, simulated,
unverified-assumption and outstanding-physical evidence. Records never enable
actuators or replace the native Cleanflight commissioning profile.

Use **Load measured production configuration** to populate the parameter table.
Select an existing subsystem/parameter, enter its measured JSON value with the
existing type, and choose **Validate type and persist selected value**. Strings
need JSON quotes, vectors use arrays, and booleans use `true`/`false`. Displayed
guidance describes the relevant measurement. Execution-mode, output and
automatic-start gates cannot be changed through this parameter control.
The advanced YAML editor and **Validate acquisition and persist configuration
(preview only)** remain available. The save interlock requires fresh explicit
acquisition-only evidence. It
validates camera acquisition, preserves the previous YAML, and rejects enabling
the protected output fields. It does not certify all IMU/controller/navigation
parameters. Production launch/native validation and supervised acceptance remain
required. Restart preview for acquisition changes and restart production
separately after full validation.

Required measurements include camera ordering/extrinsics/timing, IMU axes and SI
scales/bias/covariance, localization reference motion/drift, exact controller
inventory, battery scaling, power/USB/thermal/network behavior, pointing
repeatability, vehicle limits/clearances and independently demonstrated recovery.
Use [the measured configuration contract](physical_flight.md#measured-configuration)
for exact native profile fields and [propeller-free procedures](PROPELLER_FREE_BRINGUP.md)
for supervised hardware work. The camera-to-body transform uses metres and
radians, with body +X forward/+Y left/+Z up; optical +X right/+Y down/+Z forward.

The Sharp GP2Y0A21YK0F is analog. Inventory an already installed supported ADC
or IIO path before configuring it. The Pi has no direct analog input, and the
X1200 battery gauge is not an IR ADC. If no existing acquisition path is present,
retain `source: unavailable` and the associated grounding/operation blocker.
Do not enter invented range measurements or extrapolate outside the calibrated
distance branch. UPS voltage and aircraft LiPo VBAT are distinct measurements.

## Readiness and flight dashboard

In **Readiness**, choose `development`, `simulation`, `diagnostics`,
`calibration`, `bench`, `commissioning` or `physical`, then **Evaluate current
evidence**. Results include condition, mode, evidence age, responsible subsystem,
reason, classification and corrective action.

| Result | Interpretation |
| --- | --- |
| PASS | This evaluated condition has applicable current evidence. |
| FAIL | A measured/current condition fails, or its live evidence is stale. |
| UNVERIFIED | Evidence is missing, manually recorded but unaccepted, incompatible, simulated for physical use, or otherwise insufficient. |
| BLOCKED | An explicit prerequisite prevents this mode, including an implemented but intentionally inhibited physical backend. |
| NOT_APPLICABLE | This check does not apply to the selected software-only mode. |

This view is advisory evidence readiness and always reports `flight_ready: false`.
Native controller preflight and authorization are authoritative. Missing
inhibition telemetry does not prove output enabled or disabled; inspect the
specific result. Configuration changes can invalidate earlier evidence.

The **Flight dashboard** simultaneously shows the existing webcam/landmarks,
selected forward images and a spatial view of valid map-frame pose, occupied
space and trajectories. Select Raw, Rectified, Depth, Disparity or None above
the forward view. Depth requires calibrated production perception. The spatial
view remains subscribed while the dashboard is open; detailed inspection stays
in Diagnostics. Switching views reuses subscriptions and does not start another
camera, hand tracker or perception pipeline.

Measurement tiles show current mode, authorization, observed arming/inhibition,
battery voltage (or explicitly labeled UPS voltage), map Z, speed, map yaw,
authenticated UDP round-trip time, telemetry age and elapsed operator-session
time. Map Z is not height above ground, map yaw is not a compass bearing, and
operation elapsed is not verified flight time. Native MSP battery voltage is
withdrawn when controller identity/connection or the analog measurement expires.
Health/recovery, navigation, tracking confidence/loss, acknowledgement and a
bounded list of timestamped state changes remain alongside the visualizations.
Pointing-reference controls and structured details can be expanded as needed.
The warning banner and existing command buttons remain accessible on every tab.
Arming/inhibition/localization data require fresh reports; unknown values remain
unavailable/unverified. Simulated evidence is labeled; an observed emergency
latch and last observed fault remain visible across connection loss.

Start **webcam / hand tracking** independently. For a new pointing reference,
capture independently established map **+X**, **+Y** and **+Z** directions while
holding the hand steady, enter the commissioned map reference ID and measured
alignment uncertainty, then **Save measured pointing reference**. It expires
after 30 minutes; repeat after moving the webcam/operator or resetting the map.
Missing/expired references inhibit intent without blocking maintenance. The
headless `scripts/calibrate_pointing_reference.py` remains available. This
reference maps intent to the existing onboard planner; it does not produce RC.

| Key/button | Existing request and restriction |
| --- | --- |
| S Session | Establish/enable the authenticated operator session. |
| A Arm | Separate request; native preflight and controller feedback apply. |
| T Takeoff | One request; requires native readiness and authorization. |
| Space Hold | Inhibit pointing and request hold; S is needed to resume intent. |
| L Land | Request landing and latch navigation off. |
| E Emergency latch | Priority latched recovery request; ordinary reconnection cannot clear it. |
| D Grounded disarm | Requires confirmed fresh grounded state/dwell and controller feedback. |
| Q Safe quit | Wait for native safe-to-quit confirmation after flight-session activity. |

Keys are ignored while typing in form fields; use the always-visible buttons
there. An acknowledgement proves request handling, not physical execution.
Observed controller status, planned motion, operator intent and physical
verification remain separate. Forward stereo does not establish clearance
behind/beside/above/below the aircraft, turning volume or braking space.
Navigation/localization/sensor loss must retain the native restrictions and
commissioned recovery policy. Wi-Fi reconnection is not independent recovery.

## Sessions, shutdown and subsequent operation

**Sessions → Refresh onboard session history** lists recorded maintenance
sessions. **Export current onboard session** opens a Mac save dialog for a ZIP
with session events, evidence and an explanatory README. It is a supplemental
record, not a full archive of raw images, all ROS logs, calibration datasets or
secret-containing configuration. Keep commissioning evidence and full datasets
through the persistent storage/backup process separately.

Records persist in `deployment_data/operations/`; session/event counts are
bounded by the store. Docker stdout/stderr rotates independently. Build logs,
calibration images and release snapshots require disk-usage monitoring and
reviewed archival. Exported measurements do not authorize flight.

For maintenance-only use, Q/window close disconnects locally without creating a
flight session. Stop preview with its Connection button or:

```bash
bash scripts/pi_deploy.sh preview-stop
bash scripts/pi_deploy.sh stop
```

Closing maintenance does not stop a running onboard application. After any
flight-session activity, use the existing land/grounded-disarm/safe-quit workflow
and wait for current ground/disarmed feedback before stopping the Pi application
or power. Do not kill its terminal/container as a substitute for safe shutdown.
If communications fail, use the separately verified recovery procedure.

The unified physical application is started only after measured configuration
and separately supervised prerequisites, using
`bash scripts/pi_deploy.sh flight`; the native equivalent is
`python3 scripts/run_drone.py --config /var/lib/robotics/config/physical_flight.yaml`
in a sourced Jazzy workspace. Follow [physical operation](physical_flight.md)
for exact identities, controller profile, interlocks and authorization. No
installation, preview, persistence or update command turns those gates on.

For subsequent operation, inspect revisions and storage, restore the same
verified device ordering, load current compatible calibration/configuration,
reconnect maintenance, refresh readiness and pointing reference, and inspect
fresh production telemetry. Stale records are not current observations.

## Updates and recovery

With hardware applications safely stopped, use:

```bash
bash scripts/pi_deploy.sh update
bash scripts/pi_deploy.sh status
bash scripts/pi_deploy.sh logs
# After reviewing the new diagnostics deployment:
bash scripts/pi_deploy.sh accept-update
```

Source/build changes require image construction/replacement. Compatible
configuration and calibration changes require restarting their consumer, not
rebuilding the image. The update preserves calibration/configuration/operations
and logs, snapshots measured configuration, and retains the previous diagnostics
container. It refuses to stop/restart hardware applications.

Use `bash scripts/pi_deploy.sh rollback` to restore that retained diagnostics
container and measured configuration. It does not restore or start a physical
flight application. The image tag may still name the newer build; inspect exact
IDs with `status`. [Deployment recovery](PI_DEPLOYMENT.md#development-and-updates)
documents interrupted-update recovery, immutable-image selection and retained
snapshots. Do not discard `deployment_data/` during an ordinary update.

Common failures are actionable: SSH errors require key/host trust/Docker access;
ownership conflicts require stopping the current owner; absent raw images
require the intended acquisition container and camera identities; absent depth
requires calibrated perception; incompatible calibration requires matching
ordering/resolution; stale telemetry requires source/connectivity investigation.
Keep output inhibited while diagnosing. Native Pi performance, actual firmware
compatibility, physical acceptance of stereo ground/localization and
supervised controller commissioning remain evidence-dependent.

## Saved-calibration commissioning progression

The Connection tab now offers **Start saved acquisition**, **Start calibrated
diagnostics**, and **Start integrated read-only diagnostics**. These use the
installed `hardware.yaml`; they do not replace it with a template or select a
new frame rate. Stop the existing preview through **Stop acquisition-only
preview** before changing its mode, then connect maintenance to
`robotics-preview`. Closing/reconnecting maintenance releases only that client's
exclusive lease. An ownership error identifies another session; close its
owning dashboard rather than killing it automatically.

For the installed OV9281 pair, retain 640×480 MJPG at 100 FPS, the saved
checkerboard calibration, and 5 ms host receipt pairing. Receipt pairing does
not establish exposure synchronization. No new checkerboard capture or mounting
measurement is required merely to open calibrated diagnostics.

1. In Diagnostics, select Raw, Rectified, Disparity or Depth. A negative/invalid
   localization result does not prevent inspection of these calibrated products.
   Spatial inspection uses the recorded optical-to-FLU transform once. Ground
   diagnostics report **body-origin vertical clearance**, plane support,
   uncertainty, validity and freshness; they are neither forward obstacle depth
   nor overall aircraft height. Missing ground is reported explicitly.
2. With actuator authority absent, select a positive body axis (x forward,
   y left, z up), press **Begin reference**, move the aircraft gently while
   retaining textured stereo overlap, and press **Finish reference**. Rotations
   use right-handed roll/pitch/yaw. Results contain the observed displacement
   and rotation and persist under `operations/mount_reference.json`. A rejected
   or lost/stale estimate cannot verify mounting. Restart diagnostics after a
   latched VO loss; restarting never accepts evidence or arms the controller.
3. Compare those results with the physical motion. Record `camera_mount`
   evidence in Hardware & commissioning with the actual procedure/results and
   an independently verified classification only after that comparison passes.
   Starting diagnostics never sets `mounting_verified`. To persist that flag,
   stop diagnostics, start saved acquisition, reconnect, load configuration,
   and edit the existing `stereo_perception/mounting_verified` parameter.
   Recorded translation/rotation remain the installation values; do not enter
   the conventional optical-to-FLU rotation as an additional rotation vector.
4. While in acquisition-only preview, **Prepare stereo flight configuration
   from saved hardware** migrates `physical_flight.yaml`: it copies saved camera
   acquisition/calibration/mounting, selects stereo ground, and deactivates legacy
   range corrections. Production-only controller, estimator and navigation
   settings remain available for review. Baseline consistency bounds can be
   derived from the existing calibrated translation; this is not independent
   metrology. Conflicting existing calibration references require review.
   Configuration writes archive prior content by hash and keep `.yaml.previous`.
   Unrelated evidence retains its original classification and observation time;
   relevant geometry changes require review. Repeating this preparation is
   idempotent. It never enables actuator output or completes physical evidence.
5. Start integrated read-only diagnostics to inspect current controller identity,
   telemetry and attitude alongside stereo. The installed firmware observed
   during release work is Cleanflight 2.4.1 / MSP API 1.39 / SRF3. Its read-only
   diagnostic attitude uses the recorded aligned installation and an explicit
   engineering uncertainty; it is isolated from production IMU fusion. Raw
   sensor counts, poll spans and unavailable measurements remain visible.
6. Readiness modes distinguish diagnostics, integrated diagnostics,
   commissioning, controlled testing and autonomous evaluation. Diagnostic
   topic isolation is distinct from the aircraft's physical armed/inhibited
   state, which requires authoritative controller observations. IR evidence is
   optional and does not gate this stereo installation. Access to a read-only
   procedure does not require its later physical acceptance evidence.

Equivalent Pi commands, using the existing source checkout and deployment data:

```bash
bash scripts/pi_deploy.sh preview-stop
bash scripts/pi_deploy.sh preview-saved
# After reviewing/saving configuration, stop before selecting another camera owner:
bash scripts/pi_deploy.sh preview-stop
bash scripts/pi_deploy.sh perception
# Or, with the saved msp_telemetry transport/protocol/serial path configured read-only:
bash scripts/pi_deploy.sh preview-stop
bash scripts/pi_deploy.sh integrated-preview
```

Production supports the verified packet layouts of Cleanflight 1.13/API 1.19
and the installed 2.4.1/API 1.39; other firmware remains rejected. The latter
uses battery/motor configuration queries 32/131 instead of retired query 114,
plus its extended status packet. Read-only inventory retains rejected-query
results rather than discarding the other identity/configuration replies:

```bash
python3 scripts/capture_cleanflight_profile.py \
  --device /dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0 \
  --baud 115200 --output deployment_data/operations/controller_inventory_NEW.json
```

Run inventory with other serial owners stopped; choose a new output filename.
The draft is not an accepted control profile. The observed installed settings
include a DROP failsafe and lack commissioned AUX arming/mode configuration;
production correctly rejects those settings. Independently supervised firmware
configuration, propeller-free motor order/direction/stabilization/recovery tests,
and acceptance of the actual ground detector are still physical commissioning.
Use the controller's native firmware commissioning facilities and the existing
[physical-flight procedure](physical_flight.md); no complete Pi autonomy profile
is needed to inspect/configure/test the controller independently. Do not label
an MSP acknowledgement as a verified motor action, stabilization response or
recovery result.

Only after applicable physical evidence and the authoritative controller
profile are accepted should the operator separately enable the supported flight
backend and request **S**, **A**, and **T**. **Space**, **L**, **E**, **D**, and
**Q** retain hold, landing, emergency latch, grounded disarm, and safe-quit
semantics. No diagnostic, migration, startup, build or automated test supplies
that authorization. The strict production launch still requires verified
mounting and real stereo/IMU fusion; isolated diagnostic state, clouds, ground
observations and TF cannot authorize it.
