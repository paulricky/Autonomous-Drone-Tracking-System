#!/usr/bin/env bash
set -euo pipefail
script_dir="$(cd "$(dirname "$0")" && pwd)"
cd "$script_dir/.."
image="${ROBOTICS_IMAGE:-robotics-jazzy:local}"
container="${ROBOTICS_CONTAINER:-robotics-stack}"
data="${ROBOTICS_DATA_DIR:-$PWD/deployment_data}"
bench_container="${ROBOTICS_BENCH_CONTAINER:-robotics-bench}"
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
  mkdir -p "$data/calibration" "$data/logs" "$data/config"
  data="$(cd "$data" && pwd)"
  if [[ ! -e "$data/config/hardware.yaml" ]]; then
    cp src/robotics_bringup/config/hardware.yaml "$data/config/hardware.yaml"
  fi
  if [[ ! -e "$data/config/physical_flight.yaml" ]]; then
    cp src/robotics_bringup/config/physical_flight.yaml "$data/config/physical_flight.yaml"
  fi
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
  docker build --platform "$platform" --pull -t "$image" -f Dockerfile . 2>&1 | tee "$data/logs/build_$(date -u +%Y%m%dT%H%M%SZ).log"
  record_build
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
  docker run --rm -it --init --stop-timeout 10 --name "$bench_container" --network host --restart no --env "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42}" \
    "${devices[@]}" \
    --mount "type=bind,src=$data/calibration,dst=/var/lib/robotics/calibration,readonly" \
    --mount "type=bind,src=$data/logs,dst=/var/log/robotics" \
    --mount "type=bind,src=$data/config,dst=/var/lib/robotics/config,readonly" \
    "$image" bash -lc 'source /opt/ros/jazzy/setup.bash && source /opt/robotics/install/setup.bash && exec ros2 launch robotics_bringup "$@"' \
    bench_launch "$launch" config:=/var/lib/robotics/config/hardware.yaml "$@"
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
  docker run --rm -it --init --stop-timeout 10 --network host \
    "${devices[@]}" \
    --mount "type=bind,src=$data/calibration,dst=/var/lib/robotics/calibration" \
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
    "$image" bash -lc 'source /opt/ros/jazzy/setup.bash && source /opt/robotics/install/setup.bash && exec ros2 run stereo_perception calibrate_stereo "$@"' \
    calibrate_stereo "/var/lib/robotics/calibration/$name/left_*.png" "/var/lib/robotics/calibration/$name/right_*.png" \
    "$columns" "$rows" "$square" "/var/lib/robotics/calibration/$name/stereo.yaml" \
    "$LEFT_CAMERA_DEVICE" "$RIGHT_CAMERA_DEVICE"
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
  docker run --rm -it --init --stop-timeout 15 --name "$container-flight" --network host --restart no \
    --env "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42}" "${devices[@]}" \
    --mount "type=bind,src=$data/calibration,dst=/var/lib/robotics/calibration,readonly" \
    --mount "type=bind,src=$data/config,dst=/var/lib/robotics/config,readonly" \
    --mount "type=bind,src=$data/logs,dst=/var/log/robotics" \
    --mount "type=bind,src=$script_dir/run_drone.py,dst=/opt/robotics/run_drone.py,readonly" \
    "$image" bash -lc 'source /opt/ros/jazzy/setup.bash && source /opt/robotics/install/setup.bash && exec python3 /opt/robotics/run_drone.py --config /var/lib/robotics/config/physical_flight.yaml'
}
case "${1:-}" in
  flight)
    run_flight
    ;;
  build)
    build_image
    ;;
  start)
    prepare_data
    if docker container inspect "$container" >/dev/null 2>&1; then
      [[ "$(docker container inspect --format '{{.Image}}' "$container")" == "$(docker image inspect --format '{{.Id}}' "$image")" ]] ||
        fail "existing diagnostics container uses an older image; use update to replace it while preserving deployment_data"
      docker start "$container"
      exit 0
    fi
    # Diagnostics only. Hardware transport and autonomous output stay disabled.
    docker run -d --init --stop-timeout 10 --name "$container" --network host --restart no --env "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42}" \
      --mount "type=bind,src=$data/calibration,dst=/var/lib/robotics/calibration" \
      --mount "type=bind,src=$data/logs,dst=/var/log/robotics" \
      --mount "type=bind,src=$data/config,dst=/var/lib/robotics/config,readonly" \
      "$image"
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
    build_image
    if docker container inspect "$container" >/dev/null 2>&1; then
      docker stop "$container" || true
      docker rm "$container"
    fi
    "$script_dir/pi_deploy.sh" start
    ;;
  *)
    echo "usage: $0 {flight|build|start|stop|logs|shell|bench-shell|preflight|capture WIDTH HEIGHT FPS DELTA_MS COUNT [NAME] [FOURCC]|calibrate NAME COLUMNS ROWS SQUARE_M|camera|telemetry|sensors|integration|diagnose|update}" >&2
    exit 2
    ;;
esac
