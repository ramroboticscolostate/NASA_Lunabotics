set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CONFIG="$SCRIPT_DIR/config/ps5_teleop.yaml"
LOG_DIR="$SCRIPT_DIR/logs"
ROS_SETUP="/opt/ros/jazzy/setup.bash"
AGENT_IMAGE="microros/micro-ros-agent:jazzy"
AGENT_NAME="ramrobotics_microros_agent"

# checks
if [ ! -f "$ROS_SETUP" ]; then
  echo "ERROR: ROS 2 Jazzy not found at $ROS_SETUP"
  exit 1
fi

if [ ! -f "$CONFIG" ]; then
  echo "ERROR: teleop config not found at $CONFIG"
  exit 1
fi

DEVICE="${1:-}"
if [ -z "$DEVICE" ]; then
  DEVICE="$(ls /dev/ttyACM* 2>/dev/null | head -n 1 || true)"
fi
if [ -z "$DEVICE" ] || [ ! -e "$DEVICE" ]; then
  echo "ERROR: no Arduino GIGA found on /dev/ttyACM*."
  echo "Check the USB-C cable and that the Arduino Serial Monitor is closed."
  exit 1
fi

# shellcheck disable=SC1090
source "$ROS_SETUP"
mkdir -p "$LOG_DIR"

# cleanup
JOY_PID=""
TELEOP_PID=""

cleanup() {
  echo ""
  echo "Stopping drive stack..."
  [ -n "$TELEOP_PID" ] && kill -INT "$TELEOP_PID" 2>/dev/null || true
  [ -n "$JOY_PID" ] && kill -INT "$JOY_PID" 2>/dev/null || true
  docker stop "$AGENT_NAME" >/dev/null 2>&1 || true
  wait 2>/dev/null || true
  echo "Stopped."
}
trap cleanup EXIT

# Remove a leftover agent container from a previous run, if any.
docker rm -f "$AGENT_NAME" >/dev/null 2>&1 || true

# "term 1' PS5 controller -> /joy
echo "[1/3] Starting joy node        (log: logs/joy.log)"
ros2 run joy joy_node --ros-args \
  -p device_id:=0 \
  -p autorepeat_rate:=20.0 \
  -p coalesce_interval_ms:=2 \
  > "$LOG_DIR/joy.log" 2>&1 &
JOY_PID=$!

# "term 2" /joy -> /cmd_vel
echo "[2/3] Starting teleop node     (log: logs/teleop.log)"
ros2 run teleop_twist_joy teleop_node --ros-args \
  --params-file "$CONFIG" \
  > "$LOG_DIR/teleop.log" 2>&1 &
TELEOP_PID=$!

sleep 2
if ! kill -0 "$JOY_PID" 2>/dev/null; then
  echo "ERROR: joy node exited. See $LOG_DIR/joy.log"
  exit 1
fi
if ! kill -0 "$TELEOP_PID" 2>/dev/null; then
  echo "ERROR: teleop node exited. See $LOG_DIR/teleop.log"
  exit 1
fi

# "term 3" micro-ROS agent (watch it connect)
echo "[3/3] Starting micro-ROS agent on $DEVICE"
echo ""
echo ">>> Press RESET on the GIGA now."
echo ">>> Wait for 'session established' and two 'subscriber created' lines."
echo ">>> Then hold L2 and drive. Ctrl+C stops everything."
echo ""

docker run --rm -it \
  --name "$AGENT_NAME" \
  --net=host \
  --privileged \
  -v /dev:/dev \
  -v /dev/shm:/dev/shm \
  "$AGENT_IMAGE" \
  serial --dev "$DEVICE" -v1
