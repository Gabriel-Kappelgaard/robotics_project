#!/usr/bin/env bash
# Start the whole UR test environment (ur_rtde, no MoveIt) in one tmux session.
# Usage: ./start_env.sh [ursim|real] [--build] [--no-arduino]
#   ursim        : URSim in docker (container "ursim", host networking)
#   real         : physical UR5e, set ROBOT_IP=<ip>
#   --build      : colcon build the workspace first
#   --no-arduino : skip arduino_bridge and run waypoints with force_stop:=false
# Env overrides: ROBOT_IP, PORT (Arduino serial port), THRESHOLD, WS (workspace)
# Stop everything: tmux kill-session -t ur
set -euo pipefail

MODE="${1:-ursim}"
shift || true
BUILD=false
ARDUINO=true
for arg in "$@"; do
  case "$arg" in
    --build) BUILD=true ;;
    --no-arduino) ARDUINO=false ;;
    *) echo "unknown option: $arg"; exit 1 ;;
  esac
done
WS="${WS:-$HOME/robotics_project}"
PORT="${PORT:-/dev/ttyACM0}"
THRESHOLD="${THRESHOLD:-512}"
SESSION=ur

case "$MODE" in
  ursim) ROBOT_IP="${ROBOT_IP:-127.0.0.1}" ;;
  real)  : "${ROBOT_IP:?set ROBOT_IP=<robot ip> for real mode}" ;;
  *) echo "mode must be ursim|real"; exit 1 ;;
esac

command -v tmux >/dev/null || { echo "install tmux: sudo apt install tmux"; exit 1; }
python3 -c "import rtde_control" 2>/dev/null \
  || { echo "ur_rtde missing: pip install ur_rtde (see README)"; exit 1; }
[[ -d /opt/ros/jazzy/share/rmw_cyclonedds_cpp ]] \
  || { echo "Cyclone missing: sudo apt install ros-jazzy-rmw-cyclonedds-cpp"; exit 1; }

if $BUILD; then
  (cd "$WS" && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install)
fi

# Prefix run in every pane: Cyclone DDS on loopback (see cyclonedds.xml)
SRC="source /opt/ros/jazzy/setup.bash && source $WS/install/setup.bash && export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=file://$WS/cyclonedds.xml"

tmux kill-session -t "$SESSION" 2>/dev/null || true
tmux new-session -d -s "$SESSION" -n shell
tmux set-option -t "$SESSION" mouse on

# win <name> <delay_s> <command>
win() {
  tmux new-window -t "$SESSION:" -n "$1"
  tmux send-keys -t "$SESSION:$1" "$SRC; sleep $2; $3" C-m
}

# 1. URSim (only in ursim mode). Pendant: http://localhost:6080/vnc.html
if [[ "$MODE" == "ursim" ]]; then
  win ursim 0 "docker start -ai ursim"
fi

# 2. RViz view: joint states read over RTDE (read-only, safe alongside motion)
win view 3 "ros2 launch ur_app_demo view_rtde.launch.py robot_ip:=$ROBOT_IP"

# 3. Arduino bridge (top), live sensor echo (bottom)
if $ARDUINO; then
  win bridge 3 "ros2 launch ur_app_demo arduino_bridge.launch.py port:=$PORT"
  ECHO_PANE=$(tmux split-window -t "$SESSION:bridge" -v -P -F '#{pane_id}')
  tmux send-keys -t "$ECHO_PANE" "$SRC; sleep 6; ros2 topic echo /arduino_force std_msgs/msg/Int32 --no-daemon" C-m
  FORCE_ARGS="-p threshold:=$THRESHOLD"
else
  FORCE_ARGS="-p force_stop:=false"
fi

# 4. Shell (first window) with the waypoints command pre-typed (not executed)
tmux send-keys -t "$SESSION:shell" "$SRC" C-m
tmux send-keys -t "$SESSION:shell" "ros2 run ur_app_demo waypoints --ros-args -p robot_ip:=$ROBOT_IP $FORCE_ARGS"

tmux select-window -t "$SESSION:shell"
tmux attach -t "$SESSION"
