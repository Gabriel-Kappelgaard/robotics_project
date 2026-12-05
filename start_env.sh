#!/usr/bin/env bash
# Start the whole UR test environment (ur_rtde, no MoveIt) in one tmux session.
# Usage: ./start_env.sh [ursim|real] [--build] [--no-arduino] [--driver]
#   ursim        : URSim in docker (container "ursim", host networking)
#   real         : physical robot, set ROBOT_IP=<ip>
#   --build      : colcon build the workspace first
#   --no-arduino : skip arduino_bridge and run waypoints with force_stop:=false
#   --driver     : run ur_robot_driver (External Control) with its RViz instead of
#                  the RTDE view; waypoints/main.py can't run while it is running
# Env overrides: UR_TYPE (ur3e, ur5e, ur10e, ...; default ur3e), ROBOT_IP, PORT (Arduino serial port), THRESHOLD, WS (workspace)
# Stop everything: tmux kill-session -t ur
set -euo pipefail

MODE="${1:-ursim}"
shift || true
BUILD=false
ARDUINO=true
DRIVER=false
for arg in "$@"; do
  case "$arg" in
    --build) BUILD=true ;;
    --no-arduino) ARDUINO=false ;;
    --driver) DRIVER=true ;;
    *) echo "unknown option: $arg"; exit 1 ;;
  esac
done
WS="${WS:-$HOME/robotics_project}"
PORT="${PORT:-/dev/ttyACM0}"
THRESHOLD="${THRESHOLD:-512}"
UR_TYPE="${UR_TYPE:-ur3e}"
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
if $DRIVER; then
  [[ -d /opt/ros/jazzy/share/ur_robot_driver ]] \
    || { echo "driver missing: sudo apt install ros-jazzy-ur-robot-driver"; exit 1; }
fi
# The tmux windows get ROS, the workspace and the DDS settings from ~/.bashrc
[[ "${RMW_IMPLEMENTATION:-}" == rmw_cyclonedds_cpp && -n "${CYCLONEDDS_URI:-}" ]] \
  || { echo "shell not set up: see README, Setup step 5 (Shell setup)"; exit 1; }

# URSim's controller (URControl) binds ports 30001-30004 at startup and exits if
# any is taken; the pendant then only says "no controller". The container uses
# host networking, and with WSL mirrored networking Windows programs share these
# ports too (PyCharm has been seen holding 30001), so look on both sides.
UR_PORTS=(30001 30002 30003 30004)

urcontrol_running() { docker exec ursim ps -C URControl -o pid= >/dev/null 2>&1; }

ur_port_holders() {
  local filter
  filter=$(printf 'sport = :%s or ' "${UR_PORTS[@]}")
  ss -ltnpH "( ${filter% or } )" | awk '{print "  WSL     " $4, $6}'
  if command -v powershell.exe >/dev/null \
      && [[ "$(wslinfo --networking-mode 2>/dev/null)" == mirrored ]]; then
    powershell.exe -NoProfile -Command "Get-NetTCPConnection -LocalPort $(IFS=,; echo "${UR_PORTS[*]}") -State Listen -ErrorAction SilentlyContinue | ForEach-Object { '  Windows {0}:{1} {2} (pid {3})' -f \$_.LocalAddress, \$_.LocalPort, (Get-Process -Id \$_.OwningProcess).ProcessName, \$_.OwningProcess }" 2>/dev/null | tr -d '\r'
  fi
}

check_ursim() {
  local running holders
  running=$(docker inspect -f '{{.State.Running}}' ursim 2>/dev/null) \
    || { echo "no 'ursim' container: see README, Setup step 3"; exit 1; }
  if [[ "$running" == true ]]; then
    # give a freshly started container a few seconds to launch URControl
    for _ in 1 2 3 4 5; do urcontrol_running && return 0; sleep 2; done
  fi
  holders=$(ur_port_holders)
  if [[ -n "$holders" ]]; then
    echo "URSim's controller can't start: ports ${UR_PORTS[*]} must be free, but are held by:"
    echo "$holders"
    echo "Close those programs and run $0 again."
    exit 1
  fi
  if [[ "$running" == true ]]; then
    echo "URSim is running without its controller (URControl); restarting the container"
    docker restart ursim >/dev/null
  fi
}

if [[ "$MODE" == ursim ]]; then
  check_ursim
fi

if $BUILD; then
  # ROS setup scripts use unset variables, so allow them while sourcing
  (cd "$WS" && set +u && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install)
fi

# ros2 CLI tools (topic echo/list, ...) look for the ros2 daemon on 127.0.0.1:11511
# and only cope with "connection refused". With WSL mirrored networking a closed
# localhost port times out instead, so they hang and crash. Starting the daemon
# here (it binds the port directly, no probe) avoids that.
ros2 daemon start >/dev/null || true

tmux kill-session -t "$SESSION" 2>/dev/null || true
tmux new-session -d -s "$SESSION" -n shell
tmux set-option -t "$SESSION" mouse on

# win <name> <delay_s> <command>
win() {
  tmux new-window -t "$SESSION:" -n "$1"
  tmux send-keys -t "$SESSION:$1" "sleep $2; $3" C-m
}

# 1. URSim (only in ursim mode). Pendant: http://localhost:6080/vnc.html
if [[ "$MODE" == "ursim" ]]; then
  win ursim 0 "docker start -ai ursim"
fi

# 2. Either UR's driver (the robot's External Control program connects back to
#    this machine) or the RTDE view (joint states read-only, safe alongside motion)
if $DRIVER; then
  # this machine's address on the robot's network, for External Control's host IP
  HOST_IP=$(ip -4 route get "$ROBOT_IP" | sed -n 's/.* src \([0-9.]*\).*/\1/p')
  win driver 3 "ros2 launch ur_robot_driver ur_control.launch.py ur_type:=$UR_TYPE robot_ip:=$ROBOT_IP reverse_ip:=$HOST_IP"
else
  win view 3 "ros2 launch ur_app_demo view_rtde.launch.py robot_ip:=$ROBOT_IP ur_type:=$UR_TYPE"
fi

# 3. Arduino bridge (top), live sensor echo (bottom), force plot
if $ARDUINO; then
  win bridge 3 "ros2 launch ur_app_demo arduino_bridge.launch.py port:=$PORT"
  ECHO_PANE=$(tmux split-window -t "$SESSION:bridge" -v -P -F '#{pane_id}')
  tmux send-keys -t "$ECHO_PANE" "sleep 6; ros2 topic echo /arduino_force std_msgs/msg/Int32" C-m
  # live plot of corrected vs raw force
  win plot 6 "ros2 run rqt_plot rqt_plot /arduino_force/data /arduino_force_raw/data"
  FORCE_ARGS="-p threshold:=$THRESHOLD"
else
  FORCE_ARGS="-p force_stop:=false"
fi

# 4. Shell (first window): pendant hint for the driver, else the waypoints
#    command pre-typed (not executed)
if $DRIVER; then
  tmux send-keys -t "$SESSION:shell" "echo 'Pendant: External Control host IP $HOST_IP, port 50002, then press play'" C-m
else
  tmux send-keys -t "$SESSION:shell" "ros2 run ur_app_demo waypoints --ros-args -p robot_ip:=$ROBOT_IP $FORCE_ARGS"
fi

tmux select-window -t "$SESSION:shell"
tmux attach -t "$SESSION"
