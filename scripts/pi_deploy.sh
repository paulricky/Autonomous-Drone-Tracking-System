#!/usr/bin/env bash
set -euo pipefail
script_dir="$(cd "$(dirname "$0")" && pwd)"
cd "$script_dir/.."
image="${ROBOTICS_IMAGE:-robotics-jazzy:local}"
container="${ROBOTICS_CONTAINER:-robotics-stack}"
data="${ROBOTICS_DATA_DIR:-$PWD/deployment_data}"
bench_container="${ROBOTICS_BENCH_CONTAINER:-robotics-bench}"
preview_container="${ROBOTICS_PREVIEW_CONTAINER:-robotics-preview}"
rollback_container="$container-rollback"
fail() { echo "deployment: $*" >&2; exit 2; }
require_linux() { [[ "$(uname -s)" == Linux ]] || fail "physical device commands require the Linux Pi host"; }
require_identity() {
  local device="$1" directory="$2" name="${1##*/}"
  [[ "${device%/*}" == "$directory/by-id" || "${device%/*}" == "$directory/by-path" ]] &&
    [[ -n "$name" && "$name" != . && "$name" != .. && "$device" != *UNCONFIGURED* &&
       "$device" != *','* && "$device" != *$'\n'* && "$device" != *$'\r'* ]] ||
    fail "invalid persistent device identity under $directory/by-id or by-path: $device"
}
map_device() {
  local device="$1" resolved identity
  require_identity "$device" "$2"
  resolved="$(readlink -e -- "$device")" || fail "device unavailable: $device"
  [[ "$resolved" == /dev/* && "$resolved" != *':'* && "$resolved" != *','* &&
     "$resolved" != *$'\n'* && "$resolved" != *$'\r'* ]] || fail "invalid resolved device: $resolved"
  [[ -c "$resolved" && -r "$resolved" && -w "$resolved" ]] ||
    fail "device must be an accessible read/write character device: $device"
  identity="$(stat -L -c '%t:%T' -- "$resolved")" || fail "cannot stat device: $device"
  local previous
  for previous in "${device_identities[@]-}"; do
    [[ "$identity" != "$previous" ]] || fail "duplicate device identity (major:minor $identity): $device"
  done
  device_identities+=("$identity")
  # Docker --device uses ':' as a separator, including in its destination.
  # Bind the same node at its persistent name using --mount's CSV syntax.
  devices+=(--device "$resolved:$resolved:rwm"
    --mount "type=bind,src=$resolved,dst=$device")
}
prepare_data() {
  mkdir -p "$data/calibration" "$data/logs" "$data/config" "$data/operations"
  data="$(cd "$data" && pwd)"
  if [[ ! -e "$data/config/hardware.yaml" ]]; then
    cp src/robotics_bringup/config/hardware.yaml "$data/config/hardware.yaml"
  fi
  if [[ ! -e "$data/config/physical_flight.yaml" ]]; then
    cp src/robotics_bringup/config/physical_flight.yaml "$data/config/physical_flight.yaml"
  fi
}
source_fingerprint() {
  # Include new production files and deletions, not only committed content.
  git ls-files --cached --others --exclude-standard -z -- Dockerfile .dockerignore src scripts |
    while IFS= read -r -d '' path; do
      printf '%s\0' "$path"
      if [[ -f "$path" ]]; then git hash-object -- "$path"; else printf 'deleted\n'; fi
    done | git hash-object --stdin
}
deployment_status() {
  prepare_data
  echo "source_revision=$(git rev-parse HEAD)"
  echo "source_fingerprint=$(source_fingerprint)"
  docker image inspect --format 'image_id={{.Id}} architecture={{.Architecture}} source_revision={{index .Config.Labels "org.opencontainers.image.revision"}} source_fingerprint={{index .Config.Labels "robotics.source.fingerprint"}}' "$image"
  if docker container inspect "$container" >/dev/null 2>&1; then
    docker container inspect --format 'container={{.Name}} running={{.State.Running}} image_id={{.Image}} source_revision={{index .Config.Labels "org.opencontainers.image.revision"}}' "$container"
    [[ "$(docker container inspect --format '{{.Image}}' "$container")" == "$(docker image inspect --format '{{.Id}}' "$image")" ]] ||
      fail "running/stopped diagnostics container differs from selected image; update or rollback is required"
  else
    echo 'container=unavailable'
  fi
  local built_fingerprint
  built_fingerprint="$(docker image inspect --format '{{index .Config.Labels "robotics.source.fingerprint"}}' "$image")"
  [[ "$built_fingerprint" == "$(source_fingerprint)" ]] ||
    fail "selected image does not match current production source; rebuild before replacing a deployment"
  echo "persistent_data=$data"
  echo 'actuator_output=not_authorized_by_deployment'
}
record_build() {
  prepare_data
  {
    echo "image=$image"
    uname -sm
    date -u +%FT%TZ
    docker image inspect --format 'image_id={{.Id}} architecture={{.Architecture}}' "$image"
    git rev-parse HEAD
    git status --short
  } > "$data/build-info.txt"
}
build_image() {
  local platform daemon_arch
  daemon_arch="$(docker info --format '{{.Architecture}}')"
  case "$(uname -m):$daemon_arch" in
    aarch64:aarch64|aarch64:arm64) platform=linux/arm64 ;;
    x86_64:x86_64|x86_64:amd64) platform=linux/amd64 ;;
    *) echo "native build requires matching host and Docker daemon architectures" >&2; return 2 ;;
  esac
  prepare_data
  docker build --platform "$platform" --pull --build-arg "SOURCE_REVISION=$(git rev-parse HEAD)" \
    --build-arg "SOURCE_FINGERPRINT=$(source_fingerprint)" -t "$image" -f Dockerfile . 2>&1 | tee "$data/logs/build_$(date -u +%Y%m%dT%H%M%SZ).log"
  record_build
}
require_inert_lifecycle() {
  local name
  for name in "$container-flight" "$bench_container" "$preview_container"; do
    if [[ "$(docker container inspect --format '{{.State.Running}}' "$name" 2>/dev/null || true)" == true ]]; then
      fail "stop the operator-controlled hardware application $name before update or restoration; deployment never stops or restarts it"
    fi
  done
}
require_hardware_available() {
  local name
  for name in "$container-flight" "$bench_container" "$preview_container"; do
    if [[ "$(docker container inspect --format '{{.State.Running}}' "$name" 2>/dev/null || true)" == true ]]; then
      fail "hardware ownership conflict: $name is running; stop it through its operator workflow before acquisition"
    fi
  done
}
start_diagnostics() {
  prepare_data
  if docker container inspect "$container" >/dev/null 2>&1; then
    [[ "$(docker container inspect --format '{{.Image}}' "$container")" == "$(docker image inspect --format '{{.Id}}' "$image")" ]] ||
      fail "existing diagnostics container uses an older image; use update to replace it while preserving deployment_data"
    docker start "$container" || return $?
    [[ "$(docker container inspect --format '{{.State.Running}}' "$container")" == true ]] || {
      echo 'deployment: diagnostics exited during startup; inspect deployment logs' >&2; return 2;
    }
    return
  fi
  # Diagnostics only. Hardware transport and autonomous output stay disabled.
  docker run -d --init --stop-timeout 10 --name "$container" --network host --restart no --env "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42}" \
    --log-driver local --log-opt max-size=10m --log-opt max-file=3 \
    --mount "type=bind,src=$data/calibration,dst=/var/lib/robotics/calibration" \
    --mount "type=bind,src=$data/logs,dst=/var/log/robotics" \
    --mount "type=bind,src=$data/operations,dst=/var/lib/robotics/operations" \
    --mount "type=bind,src=$data/config,dst=/var/lib/robotics/config,readonly" \
    "$image" || return $?
  [[ "$(docker container inspect --format '{{.State.Running}}' "$container")" == true ]] || {
    echo 'deployment: diagnostics exited during startup; inspect deployment logs' >&2; return 2;
  }
}
update_diagnostics() {
  require_inert_lifecycle
  prepare_data
  if docker container inspect "$rollback_container" >/dev/null 2>&1; then
    fail "previous deployment is retained; use rollback to restore it or accept-update to discard the retained diagnostics container before another update"
  fi
  if ! docker container inspect "$container" >/dev/null 2>&1; then build_image; start_diagnostics; return; fi
  local snapshot="$data/releases/$(date -u +%Y%m%dT%H%M%SZ)-$$"
  mkdir -p "$snapshot"
  chmod 700 "$snapshot"
  cp -R "$data/config" "$snapshot/config"
  docker container inspect --format '{{.Image}}' "$container" > "$snapshot/image-id"
  docker container inspect --format '{{.State.Running}}' "$container" > "$snapshot/was-running"
  [[ ! -f "$data/build-info.txt" ]] || cp "$data/build-info.txt" "$snapshot/build-info.txt"
  # Building does not alter the running deployment. Capture its evidence first.
  build_image
  printf '%s\n' "$snapshot" > "$data/rollback-snapshot.tmp"
  mv "$data/rollback-snapshot.tmp" "$data/rollback-snapshot"
  docker stop "$container"
  docker rename "$container" "$rollback_container"
  if ! start_diagnostics; then
    echo 'deployment: replacement failed; restoring previous diagnostics container' >&2
    if docker container inspect "$container" >/dev/null 2>&1; then docker rm -f "$container"; fi
    docker rename "$rollback_container" "$container"
    if [[ "$(cat "$snapshot/was-running")" == true ]]; then docker start "$container"; fi
    return 2
  fi
  echo "Previous diagnostics and measured configuration retained. Inspect status/logs, then accept-update or rollback. Snapshot: $snapshot"
}
rollback_diagnostics() {
  require_inert_lifecycle
  prepare_data
  docker container inspect "$rollback_container" >/dev/null 2>&1 || fail "no retained diagnostics container; no hardware application will be restored"
  [[ -f "$data/rollback-snapshot" ]] || fail "rollback snapshot reference missing"
  local snapshot
  snapshot="$(cat "$data/rollback-snapshot")"
  [[ "$snapshot" == "$data/releases/"* && -d "$snapshot/config" ]] || fail "rollback configuration snapshot unavailable"
  # Keep the replaced configuration and failed container for diagnosis.
  local displaced="$container-replaced-$(date -u +%Y%m%dT%H%M%SZ)-$$"
  if docker container inspect "$container" >/dev/null 2>&1; then
    docker stop "$container"
    docker rename "$container" "$displaced"
  fi
  mv "$data/config" "$snapshot/config-before-restore"
  if ! cp -R "$snapshot/config" "$data/config"; then
    if [[ -e "$data/config" ]]; then mv "$data/config" "$snapshot/config-failed-restore"; fi
    mv "$snapshot/config-before-restore" "$data/config"
    fail "configuration restore failed; diagnostics remain stopped; recover the retained containers using docker inspect"
  fi
  docker rename "$rollback_container" "$container"
  [[ ! -f "$snapshot/build-info.txt" ]] || cp "$snapshot/build-info.txt" "$data/build-info.txt"
  if [[ "$(cat "$snapshot/was-running")" == true ]]; then docker start "$container"; fi
  echo "Restored retained diagnostics and configuration; calibration/logs preserved. Selected image tag may differ: use status to inspect exact image IDs. Displaced container: $displaced"
}
run_hardware() {
  require_linux
  local launch="$1"
  shift
  prepare_data
  local devices=() device_identities=()
  if [[ "$launch" == "uvc_stereo.launch.py" || "$launch" == "hardware_integration.launch.py" || "$launch" == "sensor_diagnostics.launch.py" ]]; then
    : "${LEFT_CAMERA_DEVICE:?set LEFT_CAMERA_DEVICE to a persistent /dev/v4l/by-id or by-path entry}"
    : "${RIGHT_CAMERA_DEVICE:?set RIGHT_CAMERA_DEVICE to a persistent /dev/v4l/by-id or by-path entry}"
    map_device "$LEFT_CAMERA_DEVICE" /dev/v4l
    map_device "$RIGHT_CAMERA_DEVICE" /dev/v4l
  fi
  if [[ "$launch" == "read_only_telemetry.launch.py" || "$launch" == "hardware_integration.launch.py" || "$launch" == "sensor_diagnostics.launch.py" ]]; then
    : "${FLIGHT_CONTROLLER_DEVICE:?set FLIGHT_CONTROLLER_DEVICE to a persistent /dev/serial/by-id entry}"
    map_device "$FLIGHT_CONTROLLER_DEVICE" /dev/serial
  fi
  require_hardware_available
  docker run --rm -it --init --stop-timeout 10 --name "$bench_container" --network host --restart no --env "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42}" \
    --log-driver local --log-opt max-size=10m --log-opt max-file=3 \
    "${devices[@]}" \
    --mount "type=bind,src=$data/calibration,dst=/var/lib/robotics/calibration,readonly" \
    --mount "type=bind,src=$data/logs,dst=/var/log/robotics" \
    --mount "type=bind,src=$data/operations,dst=/var/lib/robotics/operations" \
    --mount "type=bind,src=$data/config,dst=/var/lib/robotics/config,readonly" \
    "$image" bash -lc 'source /opt/ros/jazzy/setup.bash && source /opt/robotics/install/setup.bash && exec ros2 launch robotics_bringup "$@"' \
    bench_launch "$launch" config:=/var/lib/robotics/config/hardware.yaml "$@"
}
run_preview() {
  require_linux
  : "${LEFT_CAMERA_DEVICE:?set LEFT_CAMERA_DEVICE to a persistent video path}"
  : "${RIGHT_CAMERA_DEVICE:?set RIGHT_CAMERA_DEVICE to a persistent video path}"
  local width="${1:?width required}" height="${2:?height required}" fps="${3:?fps required}" format="${4:-}"
  [[ "$width" =~ ^[0-9]+$ && "$height" =~ ^[0-9]+$ && "$fps" =~ ^[0-9]+([.][0-9]+)?$ ]] || fail "preview width/height must be integers and FPS a positive number"
  [[ ${#width} -le 4 && ${#height} -le 4 ]] || fail "preview dimensions out of range"
  (( 10#$width >= 16 && 10#$width <= 4096 && 10#$height >= 16 && 10#$height <= 4096 )) || fail "preview dimensions must be between 16 and 4096"
  awk -v fps="$fps" 'BEGIN { exit !(fps > 0 && fps <= 240) }' || fail "preview FPS must be greater than zero and at most 240"
  [[ -z "$format" || ${#format} == 4 ]] || fail "pixel format must be blank or a four-character code"
  local devices=() device_identities=()
  map_device "$LEFT_CAMERA_DEVICE" /dev/v4l
  map_device "$RIGHT_CAMERA_DEVICE" /dev/v4l
  prepare_data
  require_hardware_available
  if docker container inspect "$preview_container" >/dev/null 2>&1; then
    docker rm "$preview_container"
  fi
  # Acquisition only: no controller transport or flight components exist here.
  docker run -d --init --stop-timeout 10 --name "$preview_container" --network host --restart no \
    --log-driver local --log-opt max-size=10m --log-opt max-file=3 \
    --env "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42}" "${devices[@]}" \
    --mount "type=bind,src=$data/calibration,dst=/var/lib/robotics/calibration" \
    --mount "type=bind,src=$data/config,dst=/var/lib/robotics/config" \
    --mount "type=bind,src=$data/logs,dst=/var/log/robotics" \
    --mount "type=bind,src=$data/operations,dst=/var/lib/robotics/operations" \
    "$image" bash -lc 'source /opt/ros/jazzy/setup.bash && source /opt/robotics/install/setup.bash && exec ros2 launch robotics_bringup camera_preview.launch.py "$@"' \
    preview config:=/var/lib/robotics/config/hardware.yaml "left_device:=$LEFT_CAMERA_DEVICE" "right_device:=$RIGHT_CAMERA_DEVICE" \
    "width:=$width" "height:=$height" "fps:=$fps" "pixel_format:=$format"
}
saved_acquisition() {
  # Installed data is authoritative. Never copy template acquisition defaults
  # over a calibrated installation merely to start diagnostics.
  python3 - "$data/config/hardware.yaml" <<'PY'
import sys, yaml
with open(sys.argv[1]) as stream:
    data = yaml.safe_load(stream)
camera = data['uvc_stereo']['ros__parameters']
values = [camera[key] for key in ('left_device', 'right_device', 'width', 'height', 'fps', 'pixel_format')]
values.append(data.get('msp_telemetry', {}).get('ros__parameters', {}).get('serial_device', ''))
for value in values:
    value = str(value)
    if any(c in value for c in '\r\n\0'):
        raise ValueError('invalid saved acquisition value')
    print(value)
PY
}
run_saved_preview() {
  require_linux
  local values
  values="$(saved_acquisition)" || fail "saved acquisition unavailable; inspect hardware.yaml"
  local saved=()
  mapfile -t saved <<< "$values"
  LEFT_CAMERA_DEVICE="${saved[0]}" RIGHT_CAMERA_DEVICE="${saved[1]}" run_preview "${saved[2]}" "${saved[3]}" "${saved[4]}" "${saved[5]}"
}
run_perception() {
  require_linux
  local values saved=() launch=uvc_stereo.launch.py
  if [[ -z "${LEFT_CAMERA_DEVICE:-}" || -z "${RIGHT_CAMERA_DEVICE:-}" || "${1:-}" == integrated ]]; then
    values="$(saved_acquisition)" || fail "saved hardware configuration unavailable"
    mapfile -t saved <<< "$values"
    LEFT_CAMERA_DEVICE="${saved[0]}" RIGHT_CAMERA_DEVICE="${saved[1]}"
  fi
  : "${LEFT_CAMERA_DEVICE:?set LEFT_CAMERA_DEVICE to the calibrated persistent video path}"
  : "${RIGHT_CAMERA_DEVICE:?set RIGHT_CAMERA_DEVICE to the calibrated persistent video path}"
  local devices=() device_identities=()
  map_device "$LEFT_CAMERA_DEVICE" /dev/v4l
  map_device "$RIGHT_CAMERA_DEVICE" /dev/v4l
  if [[ "${1:-}" == integrated ]]; then
    FLIGHT_CONTROLLER_DEVICE="${saved[6]}"
    map_device "$FLIGHT_CONTROLLER_DEVICE" /dev/serial
    launch=hardware_integration.launch.py
  fi
  prepare_data
  require_hardware_available
  if docker container inspect "$preview_container" >/dev/null 2>&1; then docker rm "$preview_container"; fi
  docker run -d --init --stop-timeout 10 --name "$preview_container" --network host --restart no \
    --log-driver local --log-opt max-size=10m --log-opt max-file=3 \
    --env "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42}" "${devices[@]}" \
    --mount "type=bind,src=$data/calibration,dst=/var/lib/robotics/calibration,readonly" \
    --mount "type=bind,src=$data/config,dst=/var/lib/robotics/config,readonly" \
    --mount "type=bind,src=$data/logs,dst=/var/log/robotics" \
    --mount "type=bind,src=$data/operations,dst=/var/lib/robotics/operations" \
    "$image" bash -lc "source /opt/ros/jazzy/setup.bash && source /opt/robotics/install/setup.bash && exec ros2 launch robotics_bringup $launch config:=/var/lib/robotics/config/hardware.yaml"
}
run_capture() {
  require_linux
  : "${LEFT_CAMERA_DEVICE:?set LEFT_CAMERA_DEVICE to a persistent video path}"
  : "${RIGHT_CAMERA_DEVICE:?set RIGHT_CAMERA_DEVICE to a persistent video path}"
  local devices=() device_identities=()
  map_device "$LEFT_CAMERA_DEVICE" /dev/v4l
  map_device "$RIGHT_CAMERA_DEVICE" /dev/v4l
  local width="${1:?width required}" height="${2:?height required}" fps="${3:?fps required}"
  local tolerance="${4:?maximum pair delta in milliseconds required}" count="${5:?pair count required}"
  local name="${6:-capture_$(date -u +%Y%m%dT%H%M%SZ)}" format="${7:-}"
  [[ "$name" =~ ^[a-zA-Z0-9_-]+$ ]] || fail "capture name must contain only letters, digits, underscores or hyphens"
  prepare_data
  require_hardware_available
  docker run --rm -it --init --stop-timeout 10 --name "$bench_container" --network host --restart no \
    --log-driver local --log-opt max-size=10m --log-opt max-file=3 \
    "${devices[@]}" \
    --mount "type=bind,src=$data/calibration,dst=/var/lib/robotics/calibration" \
    --mount "type=bind,src=$data/operations,dst=/var/lib/robotics/operations" \
    "$image" bash -lc 'source /opt/ros/jazzy/setup.bash && source /opt/robotics/install/setup.bash && exec ros2 run stereo_perception capture_stereo "$@"' \
    capture_stereo "$LEFT_CAMERA_DEVICE" "$RIGHT_CAMERA_DEVICE" "$width" "$height" "$fps" "$tolerance" "$count" "/var/lib/robotics/calibration/$name" ${format:+"$format"}
}
run_calibration() {
  local name="${1:?capture name required}" columns="${2:?inner columns required}"
  local rows="${3:?inner rows required}" square="${4:?square size in meters required}"
  [[ "$name" =~ ^[a-zA-Z0-9_-]+$ ]] || fail "invalid capture name"
  : "${LEFT_CAMERA_DEVICE:?set LEFT_CAMERA_DEVICE to the captured left identity}"
  : "${RIGHT_CAMERA_DEVICE:?set RIGHT_CAMERA_DEVICE to the captured right identity}"
  # Offline calibration preserves recorded names and requires no live devices.
  require_identity "$LEFT_CAMERA_DEVICE" /dev/v4l
  require_identity "$RIGHT_CAMERA_DEVICE" /dev/v4l
  [[ "$LEFT_CAMERA_DEVICE" != "$RIGHT_CAMERA_DEVICE" ]] || fail "duplicate camera identity"
  prepare_data
  [[ -f "$data/calibration/$name/manifest.csv" ]] || fail "capture manifest unavailable: $name"
  awk -F, -v left="$LEFT_CAMERA_DEVICE" -v right="$RIGHT_CAMERA_DEVICE" \
    'NR > 1 && ($2 != left || $3 != right) { exit 1 }' "$data/calibration/$name/manifest.csv" || {
      echo "camera identities disagree with capture manifest" >&2; return 2;
    }
  docker run --rm --network host \
    --mount "type=bind,src=$data/calibration,dst=/var/lib/robotics/calibration" \
    --mount "type=bind,src=$data/operations,dst=/var/lib/robotics/operations" \
    "$image" bash -lc 'source /opt/ros/jazzy/setup.bash && source /opt/robotics/install/setup.bash && exec ros2 run stereo_perception calibrate_stereo "$@"' \
    calibrate_stereo "/var/lib/robotics/calibration/$name/left_*.png" "/var/lib/robotics/calibration/$name/right_*.png" \
    "$columns" "$rows" "$square" "/var/lib/robotics/calibration/$name/stereo.yaml" \
    "$LEFT_CAMERA_DEVICE" "$RIGHT_CAMERA_DEVICE"
}
run_manual() {
  require_linux
  prepare_data
  if [[ ! -e "$data/config/manual_stabilized.yaml" ]]; then
    python3 - "$data/config" <<'PYTHON'
from pathlib import Path
import sys, yaml
root = Path(sys.argv[1])
manual = yaml.safe_load(Path('src/robotics_bringup/config/manual_stabilized.yaml').read_text())
physical = yaml.safe_load((root/'physical_flight.yaml').read_text())
for node, keys in {
    'cleanflight_adapter': ('serial_device', 'baud_rate', 'commissioning_file'),
    'operator_receiver': ('key_file', 'bind_address', 'port'),
    'onboard_health': ('x1200_i2c_device', 'minimum_ups_voltage_v', 'ups_voltage_v_per_count', 'maximum_cpu_temperature_c'),
}.items():
    saved = physical.get(node, {}).get('ros__parameters', {})
    manual[node]['ros__parameters'].update({key: saved[key] for key in keys if key in saved})
adapter = manual['cleanflight_adapter']['ros__parameters']
if 'UNCONFIGURED' in adapter['serial_device']:
    telemetry = yaml.safe_load((root/'hardware.yaml').read_text()).get('msp_telemetry', {}).get('ros__parameters', {})
    serial = telemetry.get('serial_device', '')
    if serial and 'UNCONFIGURED' not in serial:
        adapter['serial_device'] = serial
        adapter['baud_rate'] = telemetry.get('baud_rate', adapter['baud_rate'])
# Output authorization, session state and autonomous requirements are never copied.
with (root/'manual_stabilized.yaml').open('x') as stream:
    yaml.safe_dump(manual, stream, sort_keys=False)
PYTHON
  fi
  local serial
  serial="$(python3 - "$data/config/manual_stabilized.yaml" <<'PYTHON'
import sys, yaml
print(yaml.safe_load(open(sys.argv[1]))['cleanflight_adapter']['ros__parameters']['serial_device'])
PYTHON
)" || fail "read serial identity from manual_stabilized.yaml"
  local devices=() device_identities=()
  map_device "$serial" /dev/serial
  local bus="${ROBOTICS_I2C_DEVICE:-/dev/i2c-1}"
  if [[ "$bus" =~ ^/dev/i2c-[0-9]+$ && -c "$bus" && -r "$bus" && -w "$bus" ]]; then
    devices+=(--device "$bus:$bus:rw")
  fi
  require_hardware_available
  docker run --rm -it --init --stop-timeout 15 --name "$container-flight" --network host --restart no \
    --log-driver local --log-opt max-size=10m --log-opt max-file=3 \
    --env "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42}" "${devices[@]}" \
    --mount "type=bind,src=$data/config,dst=/var/lib/robotics/config,readonly" \
    --mount "type=bind,src=$data/logs,dst=/var/log/robotics" \
    --mount "type=bind,src=$data/operations,dst=/var/lib/robotics/operations" \
    "$image" bash -lc 'source /opt/ros/jazzy/setup.bash && source /opt/robotics/install/setup.bash && exec python3 /opt/robotics/run_drone.py --mode manual_stabilized'
}
run_flight() {
  require_linux
  prepare_data
  : "${LEFT_CAMERA_DEVICE:?set the commissioned persistent left camera identity}"
  : "${RIGHT_CAMERA_DEVICE:?set the commissioned persistent right camera identity}"
  : "${FLIGHT_CONTROLLER_DEVICE:?set the commissioned persistent serial identity}"
  local devices=() device_identities=()
  map_device "$LEFT_CAMERA_DEVICE" /dev/v4l
  map_device "$RIGHT_CAMERA_DEVICE" /dev/v4l
  map_device "$FLIGHT_CONTROLLER_DEVICE" /dev/serial
  # Only the existing I2C bus for the X1200 and, if already installed, IR ADC.
  local bus="${ROBOTICS_I2C_DEVICE:-/dev/i2c-1}"
  [[ "$bus" =~ ^/dev/i2c-[0-9]+$ && -c "$bus" && -r "$bus" && -w "$bus" ]] ||
    fail "accessible existing I2C character device required: $bus"
  devices+=(--device "$bus:$bus:rw")
  require_hardware_available
  docker run --rm -it --init --stop-timeout 15 --name "$container-flight" --network host --restart no \
    --log-driver local --log-opt max-size=10m --log-opt max-file=3 \
    --env "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42}" "${devices[@]}" \
    --mount "type=bind,src=$data/calibration,dst=/var/lib/robotics/calibration,readonly" \
    --mount "type=bind,src=$data/config,dst=/var/lib/robotics/config,readonly" \
    --mount "type=bind,src=$data/logs,dst=/var/log/robotics" \
    --mount "type=bind,src=$data/operations,dst=/var/lib/robotics/operations" \
    "$image" bash -lc 'source /opt/ros/jazzy/setup.bash && source /opt/robotics/install/setup.bash && exec python3 /opt/robotics/run_drone.py --config /var/lib/robotics/config/physical_flight.yaml'
}
case "${1:-}" in
  manual)
    run_manual
    ;;
  flight)
    run_flight
    ;;
  build)
    build_image
    ;;
  start)
    start_diagnostics
    ;;
  stop)
    docker stop "$container"
    ;;
  logs)
    docker logs "$container"
    ;;
  shell)
    docker exec -it "$container" bash -c 'source /opt/ros/jazzy/setup.bash && source /opt/robotics/install/setup.bash && exec bash --norc -i'
    ;;
  camera)
    run_hardware uvc_stereo.launch.py
    ;;
  preview)
    shift
    run_preview "$@"
    ;;
  preview-saved)
    run_saved_preview
    ;;
  integrated-preview)
    run_perception integrated
    ;;
  preview-stop)
    if docker container inspect "$preview_container" >/dev/null 2>&1; then
      docker stop "$preview_container"
      docker rm "$preview_container"
    fi
    ;;
  perception)
    run_perception
    ;;
  capture)
    shift
    run_capture "$@"
    ;;
  calibrate)
    shift
    run_calibration "$@"
    ;;
  telemetry)
    run_hardware read_only_telemetry.launch.py
    ;;
  integration)
    run_hardware hardware_integration.launch.py
    ;;
  sensors)
    run_hardware sensor_diagnostics.launch.py
    ;;
  bench-shell)
    docker exec -it "$bench_container" bash -c 'source /opt/ros/jazzy/setup.bash && source /opt/robotics/install/setup.bash && exec bash --norc -i'
    ;;
  preflight)
    # Query only. A false response means flight is blocked, not tool failure.
    docker exec "${ROBOTICS_QUERY_CONTAINER:-$container}" bash -lc 'source /opt/ros/jazzy/setup.bash && source /opt/robotics/install/setup.bash && timeout 10s ros2 service call /preflight/check std_srvs/srv/Trigger {}'
    ;;
  diagnose)
    require_linux
    prepare_data
    "$script_dir/pi_diagnostics.sh" "$data/diagnostics/$(date -u +%Y%m%dT%H%M%SZ)"
    ;;
  update)
    update_diagnostics
    ;;
  status)
    deployment_status
    ;;
  rollback)
    rollback_diagnostics
    ;;
  accept-update)
    require_inert_lifecycle
    # Only the specifically retained, stopped diagnostics container is removed.
    docker rm "$rollback_container"
    ;;
  *)
    echo "usage: $0 {manual|flight|build|start|stop|logs|shell|bench-shell|preflight|capture WIDTH HEIGHT FPS DELTA_MS COUNT [NAME] [FOURCC]|calibrate NAME COLUMNS ROWS SQUARE_M|camera|preview WIDTH HEIGHT FPS [FOURCC]|preview-saved|preview-stop|perception|integrated-preview|telemetry|sensors|integration|diagnose|update|status|rollback|accept-update}" >&2
    exit 2
    ;;
esac
