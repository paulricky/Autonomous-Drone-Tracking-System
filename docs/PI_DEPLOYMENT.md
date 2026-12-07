# Raspberry Pi 5 deployment and bench preparation

For the immediate ordered operator procedure, use
[propeller-free bring-up](PROPELLER_FREE_BRINGUP.md), including local LAND,
grounded-disarming/shutdown interlocks and explicit preflight results.
The integrated Cleanflight primary application and its measured configuration
contract are in [physical_flight.md](physical_flight.md). Keep bench diagnostics
separate from actuator-authorized commissioning.

The release image uses the ROS 2 Jazzy Ubuntu 24.04 base for `amd64` and `arm64`.
Build on the Raspberry Pi 5 for the ARM64 deployment milestone. A build on
another architecture, including emulated ARM64, does not validate Pi USB,
timing, power, or flight-controller behavior. The `.devcontainer` remains the
development environment; `Dockerfile` and `scripts/pi_deploy.sh` are the
deployment path. Neither starts autonomous flight.

## Prepare the Pi

1. Install 64-bit Ubuntu 24.04 on the Pi 5. Verify `uname -m` reports
   `aarch64` and `/etc/os-release` reports Ubuntu 24.04. Set a stable clock,
   cooling, and a power supply sized for the Pi and USB devices.
2. Install Docker Engine using Docker's current Ubuntu instructions. Confirm
   `docker info` works and reports `aarch64` on the Pi. Install `v4l-utils`
   and `usbutils` on the host for device inspection. For a native install,
   grant the operating user the host `video` and `dialout` groups and log in
   again. The container commands map only explicitly selected devices and
   run as root inside the container.
3. Clone this repository. Run `scripts/pi_deploy.sh build` on the Pi. The
   release image installs architecture-neutral Ubuntu/ROS dependencies and
   compiles the C++17 packages natively. The script records the image ID,
   architecture, and source revision in `deployment_data/build-info.txt`.
   Use `docker run --rm
   robotics-jazzy:local bash -lc 'source /opt/ros/jazzy/setup.bash; source
   /opt/robotics/install/setup.bash; colcon list --base-paths
   /opt/robotics/workspace/src'` to inspect package discovery.

The build script checks that the host and Docker daemon architectures match,
selects the native platform explicitly, and limits compilation to two jobs
with sequential package builds. CI also builds the complete release image on
an ARM64 runner; its execution must be checked before treating ARM64 compilation
as verified. The AMD64 development path is retained.

## Development and updates

Use `.devcontainer` for AMD64 development; `compose.yaml` runs the inert
release diagnostics image. The release
Dockerfile uses distribution Python packages, including OpenCV, NumPy, SciPy,
PyYAML, and Matplotlib, avoiding wheel availability assumptions on ARM64.
Run `scripts/pi_deploy.sh update` only after reviewing changes. It rebuilds
and replaces only the diagnostics container; calibration, config, operations
records and logs remain
in `deployment_data/`. The previous diagnostics container is retained as
`robotics-stack-rollback`, with a private measured-configuration snapshot under
`deployment_data/releases/`. Check `bash scripts/pi_deploy.sh status` and
`bash scripts/pi_deploy.sh logs`, then use `bash scripts/pi_deploy.sh accept-update`
to remove the retained container before another update. A failed replacement
automatically restores the previous diagnostics container and its previous
running/stopped state. A failed build leaves it untouched.

Use `bash scripts/pi_deploy.sh rollback` to restore the retained diagnostics
container and its measured configuration. Calibration datasets and logs are
preserved. The replaced configuration remains in the snapshot's
`config-before-restore/`, and the displaced container remains stopped for
inspection. The image tag can still point at the newer build; `status` explicitly
reports this mismatch, so select the restored immutable image ID with
`ROBOTICS_IMAGE=sha256:...` when starting it subsequently. Update, rollback and
acceptance refuse to proceed while a known physical/bench/preview application
is running. None stops, restores or restarts the physical application.

The image contains the onboard entry point rather than mounting the current
checkout over tested image code. Builds record the Git revision and a content
fingerprint covering production source, scripts, Dockerfile and `.dockerignore`,
including uncommitted/new files. `status` compares this fingerprint and the
selected image against the actual diagnostics container. It reports source/image
mismatches as failures, rather than inferring the running revision from a mutable
tag. Build logs remain under `deployment_data/logs/`; `build-info.txt` records
the selected build. Inspect actual controller/perception revisions through their
application status; diagnostics-container provenance does not prove physical
application execution or flight readiness.

If an update is interrupted after the old container was renamed, run `rollback`.
If it was interrupted before renaming, the original container remains under
`robotics-stack`; select its immutable image ID (shown by `docker container
inspect --format '{{.Image}}' robotics-stack`) with `ROBOTICS_IMAGE` and run
`start`. This starts diagnostics only. The snapshot reference in
`deployment_data/rollback-snapshot` identifies the preserved measured settings.
Never use an update recovery command to restart the physical application.

Container stdout/stderr uses Docker's local log driver with three 10 MiB rotated
files per container. Files explicitly written under `deployment_data/logs/`,
calibration datasets and retained release snapshots have separate lifecycles;
monitor their disk usage and archive reviewed evidence as needed. Docker log
rotation is not a claim that every persistent diagnostic dataset is bounded.

Ordinary calibration and compatible configuration edits require no image rebuild.
Restart the dependent camera/physical application explicitly after changing its
startup settings. Source changes require an image build and container replacement.
Restoring an older image does not establish compatibility with newer calibration
or commissioning evidence; the existing runtime validation remains authoritative.

In a provisioned development environment with pytest and PyYAML, the deployment
regressions run without aircraft hardware:

```bash
python3 -m pytest -q tests/test_pi_deployment.py tests/test_device_identity.py
# Also exercise real Docker mounts using only null/zero/random character devices:
ROBOTICS_DEVICE_MAPPING_IMAGE="${ROBOTICS_IMAGE:-robotics-jazzy:local}" python3 -m pytest -q tests/test_pi_deployment.py::DockerDeviceMappingTest
```

The optional Docker check requires an already built local image and a Linux
Docker daemon (Docker Desktop also works). It does not validate real camera or
serial hardware. In a provisioned ROS 2 Jazzy workspace, build the affected
packages and run the directly related native and launch checks:

```bash
source /opt/ros/jazzy/setup.bash
MAKEFLAGS=-j2 colcon build --base-paths src --packages-up-to robotics_bringup --executor sequential --symlink-install
source install/setup.bash
python3 -m pytest -q src/robotics_bringup/test src/flight_mission/test/test_msp_inventory_ros.py
colcon test --base-paths src --packages-select stereo_perception robotics_core --ctest-args -R 'test_(camera_devices|stereo_pipeline|stereo_synchronizer|msp|msp_serial|command_gate)$'
colcon test-result --verbose
```

## Identify and calibrate cameras

For the integrated Mac calibration workflow, start only the acquisition preview
with persistent camera identities and confirmed settings:

```bash
LEFT_CAMERA_DEVICE=/dev/v4l/by-path/ACTUAL_LEFT_PATH \
RIGHT_CAMERA_DEVICE=/dev/v4l/by-path/ACTUAL_RIGHT_PATH \
  bash scripts/pi_deploy.sh preview 640 480 20 MJPG
```

This detached `robotics-preview` container launches only the native camera
acquisition node in explicit calibration-preview mode. It requires no existing
calibration and starts no controller, estimator, planner, tracker or actuator
process. It publishes the shared raw camera topics for the operator service.
The preview mounts persistent configuration and calibration writable so the
guided workflow can save measured settings and datasets; production hardware
launches retain read-only mounts. Known running preview, bench and physical
containers are checked before any hardware acquisition to reject competing
owners. Stop it using `bash scripts/pi_deploy.sh preview-stop` before production
camera/flight startup. Container checks supplement the native camera ownership
guards; they do not certify that arbitrary third-party camera viewers are closed.

After calibration and measured mounting configuration are persisted in
`hardware.yaml`, stop preview and run `bash scripts/pi_deploy.sh perception` with
the same `LEFT_CAMERA_DEVICE` and `RIGHT_CAMERA_DEVICE` environment variables.
This starts detached calibrated acquisition/perception in `robotics-preview`
using the existing validated `uvc_stereo.launch.py`, with calibration/configuration
read-only and no controller/navigation processes. Reconnect operator maintenance
to inspect loaded calibration and metric depth. Stop it with `preview-stop`.
The unified Mac application exposes this as **Start calibrated diagnostics**.
All deployment containers mount `deployment_data/operations/` at
`/var/lib/robotics/operations` so commissioning records and sessions survive
preview replacement, perception startup, updates and rollback.

The following headless commands remain available for scripted/developer use.

1. Run `v4l2-ctl --list-devices`, `ls -l /dev/v4l/by-id`, and
   `ls -l /dev/v4l/by-path`. Record a distinct persistent path for each
   OV9281. If the devices have no unique serial numbers, use stable USB port
   paths and preserve port assignment. Inspect supported formats with
   `v4l2-ctl -d DEVICE --list-formats-ext`. Verify resolution, frame rate,
   exposure, and USB bandwidth on the actual Pi.
2. Start diagnostics with `scripts/pi_deploy.sh start`. The first run copies
   `src/robotics_bringup/config/hardware.yaml` to
   `deployment_data/config/hardware.yaml`. Edit that persistent copy with the
   selected paths and measured settings. Set a calibrated software pairing
   tolerance. Host monotonic receipt timestamps are paired; USB cameras have
   no established hardware synchronization here.
3. Set `LEFT_CAMERA_DEVICE` and `RIGHT_CAMERA_DEVICE` to the selected persistent
   paths. Capture stationary checkerboard pairs at varied positions and tilts:
   `scripts/pi_deploy.sh capture 640 480 20 5 20 board_run`
   (add a four-character format argument only after confirming it with
   `v4l2-ctl --list-formats-ext`).
   This installed C++ executable prompts before each pair and saves a CSV
   manifest with both device paths and host monotonic timestamps. It rejects
   pairs beyond the tolerance. It maps the two selected devices into the
   container and writes `deployment_data/calibration/board_run/`. Use at least eight usable
   pairs with measured checkerboard square size.
4. Run `scripts/pi_deploy.sh calibrate board_run 7 5 0.04`, replacing the board
   dimensions and measured square size. This estimates
   individual intrinsics, distortion, stereo rotation/translation, and
   rectification matrices, and rejects poor reprojection quality. The identity
   strings come from `LEFT_CAMERA_DEVICE` and `RIGHT_CAMERA_DEVICE` and must
   exactly match the device paths used for acquisition. Inspect
   `deployment_data/calibration/board_run/stereo.yaml` before
   pointing both camera and perception parameters at it. No baseline is
   assumed before calibration.
5. Set both calibration paths in `deployment_data/config/hardware.yaml` to
   `/var/lib/robotics/calibration/board_run/stereo.yaml`. Measure the transform
   from the body frame to the left optical frame. Fill the translation in body
   coordinates in meters and the Rodrigues rotation offset from the REP 103
   optical convention in radians.
   The external perception node refuses missing mounting parameters. The
   configured initial position is a local VO origin, not a surveyed global
   pose. With paths, calibration, and mounting set, run
   `LEFT_CAMERA_DEVICE=... RIGHT_CAMERA_DEVICE=... scripts/pi_deploy.sh camera`.

Persistent paths containing colons (common in `/dev/v4l/by-path` and
`/dev/serial/by-path`) are supported. Keep the **original persistent names** in
the environment, hardware configuration, capture manifest, and calibration YAML;
do not substitute `/dev/video0`, `/dev/video2`, or a resolved serial node there.
The deployment script resolves each selected path on the Linux host and supplies
`--device /dev/videoN:/dev/videoN:rwm` (or the resolved serial node) to Docker.
It also supplies `--mount type=bind,src=/dev/videoN,dst=ORIGINAL_PERSISTENT_PATH`,
which accepts colons in the destination. This exposes only the selected nodes
and preserves the exact persistent names inside the container without
`--privileged` or mounting the entire host `/dev`.

Host and container validation require accessible read/write character devices.
Stereo identity comparison uses successful `stat()` results and `st_rdev`
(major/minor), not filesystem equivalence or resolved path string comparison.
Different aliases or different device nodes with the same major/minor are
rejected. Major 81, minors 19 and 21 identify distinct V4L2 nodes at the time of
the reported observation; they are not permanent assignments or proof that both
nodes are capture interfaces. Calibration loading still requires the original
left/right identity strings and matching image dimensions; each RMS must remain
at most 1 pixel and calibration requires at least eight detected pairs.
Offline `calibrate` does not map or require connected devices.

From the repository root on the Pi, with propellers removed and propulsion
unpowered, use this sequence. Enter actual persistent paths and measured settings
at the prompts; these commands do not assume camera modes or board dimensions:

```bash
bash scripts/pi_deploy.sh build
bash scripts/pi_deploy.sh start
bash scripts/pi_deploy.sh stop
v4l2-ctl --list-devices
ls -l /dev/v4l/by-id /dev/v4l/by-path
read -rp 'Persistent left capture path: ' LEFT_CAMERA_DEVICE
read -rp 'Persistent right capture path: ' RIGHT_CAMERA_DEVICE
export LEFT_CAMERA_DEVICE RIGHT_CAMERA_DEVICE
stat -L -c '%n type=%F major:minor(hex)=%t:%T mode=%A' -- "$LEFT_CAMERA_DEVICE" "$RIGHT_CAMERA_DEVICE"
v4l2-ctl -d "$LEFT_CAMERA_DEVICE" --all --list-formats-ext
v4l2-ctl -d "$RIGHT_CAMERA_DEVICE" --all --list-formats-ext
read -rp 'Width height FPS maximum_receipt_skew_ms pair_count: ' WIDTH HEIGHT FPS DELTA_MS COUNT
read -rp 'Supported FOURCC (blank for driver default): ' FOURCC
read -rp 'New capture name (letters/digits/underscore/hyphen): ' CAPTURE_NAME
bash scripts/pi_deploy.sh capture "$WIDTH" "$HEIGHT" "$FPS" "$DELTA_MS" "$COUNT" "$CAPTURE_NAME" "$FOURCC"
read -rp 'Inner columns inner rows measured_square_size_m: ' COLS ROWS SQUARE_M
bash scripts/pi_deploy.sh calibrate "$CAPTURE_NAME" "$COLS" "$ROWS" "$SQUARE_M"
printf 'Calibration path inside container: /var/lib/robotics/calibration/%s/stereo.yaml\n' "$CAPTURE_NAME"
```

Inspect the captured images, `manifest.csv`, and `stereo.yaml` under
`deployment_data/calibration/$CAPTURE_NAME/`. Edit
`deployment_data/config/hardware.yaml` with those same persistent device names,
measured capture settings, both calibration paths printed above, and the verified
mounting transform. Keep all actuator output settings disabled. Then run:

```bash
bash scripts/pi_deploy.sh camera
# Ctrl-C ends the camera-only launch before the following read-only integration.
ls -l /dev/serial/by-id /dev/serial/by-path
read -rp 'Persistent controller serial path: ' FLIGHT_CONTROLLER_DEVICE
export FLIGHT_CONTROLLER_DEVICE
stat -L -c '%n type=%F major:minor(hex)=%t:%T mode=%A' -- "$FLIGHT_CONTROLLER_DEVICE"
# First configure measured controller identity/baud/protocol in hardware.yaml
# as described below and in PROPELLER_FREE_BRINGUP.md; keep output disabled.
bash scripts/pi_deploy.sh integration
```

During camera/integration launches, another Pi terminal can inspect the preserved
names without opening the devices:

```bash
docker exec robotics-bench stat -L -c '%n type=%F major:minor(hex)=%t:%T mode=%A' -- "$LEFT_CAMERA_DEVICE" "$RIGHT_CAMERA_DEVICE"
```

For the reported devices, hexadecimal `51:13` and `51:15` correspond to decimal
81:19 and 81:21. Restart the foreground container after USB re-enumeration;
explicit Docker mappings and bind mounts retain the old device nodes. Do not
weaken persistent identity validation or calibration gates to work around this.
Software regression tests and compilation do not verify Pi USB access, actual
Docker device mounts, camera timing/calibration, serial reconnect, or physical
flight. Run and record those hardware checks separately using the propeller-free
procedure and [physical flight requirements](physical_flight.md).

The UVC node acquires each camera on its own thread, maps host monotonic
receipt time into the ROS clock domain, publishes raw mono images and raw
`CameraInfo` on matching topics, and reports
read failures, estimated receipt gaps, and reconnects. The perception node
rejects stale images and pairs with timestamp difference above
`max_pair_delta_s`. It publishes calibrated camera info and rectified data.
OpenCV does not expose a reliable camera device sequence or exposure timestamp
here; the reported sequence is the acquisition count, and gap counts are
estimates. Hardware synchronization remains unverified.

## Read-only flight-controller discovery

For the Cleanflight primary backend, first stop the onboard and bench serial
owners, remove propellers and secure propulsion power. Capture the complete
supported firmware configuration without changing settings or sending RC:

```bash
read -rp 'Persistent controller identity: ' FLIGHT_CONTROLLER_DEVICE
read -rp 'Verified configured serial baud (57600 or 115200): ' FC_BAUD
python3 scripts/capture_cleanflight_profile.py --device "$FLIGHT_CONTROLLER_DEVICE" \
  --baud "$FC_BAUD" --output deployment_data/config/cleanflight_inventory_draft.json
```

This draft does not authorize output. Complete measured commissioning fields as
specified in [physical_flight.md](physical_flight.md), save them to the configured
`cleanflight_commissioning.json`, and retain the original inventory as evidence.
Unsupported firmware commands fail explicitly; do not substitute guessed bytes.
The existing read-only telemetry workflow below remains available independently.

Inspect the actual controller board, firmware, and USB serial identity before
editing `serial_device` and setting `protocol: msp_v1_read_only_candidate` and
`transport_enabled: true`. The archived controller code shows MSP v1 `IDENT`,
`STATUS`, `ANALOG`, and `RAW_IMU` queries, but the live controller version is
unknown. Run `FLIGHT_CONTROLLER_DEVICE=... scripts/pi_deploy.sh telemetry` with
propellers removed. This node first probes API_VERSION, variant/version/board
identity for supported API layouts, falling back to legacy IDENT. It sends only read-only requests, checks MSP
framing and checksums, and publishes raw fields and diagnostics. Its ROS stamp
is host poll completion, not a controller sensor timestamp; poll start/span and
uninterpreted extended replies are also published. Raw IMU counts
are deliberately not converted to SI units or fused until the actual sensor
scale, axes, covariance, timing, and gravity convention are measured. It never
sends `MSP_SET_RAW_RC` or changes a mode. MSP v1 has no transaction ID; the
transport matches each response to its requested command and uses bounded
timeouts.
Record the board, firmware family, and firmware version in the configuration
before integrated bring-up. These are operator inventory fields; the telemetry
probe still treats physical control behavior as unverified.

## Startup, shutdown, and diagnostics

`scripts/pi_deploy.sh start` runs diagnostics only. `scripts/pi_deploy.sh
stop` stops it. `scripts/pi_deploy.sh logs` displays its logs. Run
`scripts/pi_deploy.sh diagnose` to save OS, USB, device, supported V4L2 modes,
serial permissions, Docker, and ROS graph
information under `deployment_data/diagnostics/`. In a running container,
inspect `ros2 node list`, `ros2 topic list -t`, `ros2 topic echo
/diagnostics`, `ros2 topic hz /camera/left/image_raw`, and `ros2 topic hz
/camera/right/image_raw`. `hardware_diagnostics.launch.py` starts the
read-only telemetry and gate diagnostics nodes without cameras. With all
camera and read-only transport settings supplied, `scripts/pi_deploy.sh sensors`
starts stereo localization, raw telemetry, and the closed gate without a
planner/controller. Inspect `/perception/diagnostics`, `/visual_odometry`,
`/perception/state_estimate`, and `/flight_controller/raw_telemetry`; raw IMU
counts remain unfused. With all
measured settings supplied, `scripts/pi_deploy.sh integration` starts the
cameras, stereo estimator, read-only telemetry, and existing autonomy node
without its simulator. No mission goal is submitted. The physical command
gate observes commands and reports a closed state; it cannot transmit
actuator commands. Stop foreground hardware launches with Ctrl-C.

If a camera is missing, check persistent path resolution, container mapping,
USB power, and `v4l2-ctl` negotiated modes. If calibration is refused, inspect
camera identities, image dimensions, checkerboard detection, and stored
matrices. If MSP `IDENT` is absent, check the exact board firmware, UART/USB
port, baud, wiring, and host permissions before changing protocol settings.
Do not infer compatibility from the archived Python bridge.
After USB re-enumeration changes a device minor number, stop and restart the
foreground container launch to recreate its explicit device mappings. Native
acquisition retries the persistent path; Docker mappings may retain the old
device number. Verify both recovery paths on the bench.

## Physical verification remaining

Native Pi image execution, two-camera modes and timing, physical calibration,
mounting transform, firmware identification, raw sensor scale/covariance,
serial reconnect behavior, receiver and failsafe configuration, channel
mapping, arming authority, and safe physical response to lost localization
all require bench measurements. Physical command encoding and actuator
transmission remain intentionally absent. Complete propeller-free and
supervised staged validation separately before any flight authorization.

The retained Phase 4 dynamic failure trace in `results/perception/dynamic/`
shows valid VO with roughly 0.01 m position error through the last recorded
frame; the autonomy tracker then rejected a 0.519 s stale state during
replanning. It does not establish the earlier reported VO jump's cause.
The estimator now rejects malformed PnP transforms and nonfinite or unsupported
inlier/error results before pose composition. Without a calibrated VO noise
model, odometry covariance is explicitly unknown; a chi-square innovation
gate would present unsupported confidence. Localization loss still stops
navigation and requires explicit estimator reset.
