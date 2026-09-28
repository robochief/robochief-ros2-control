#!/usr/bin/env bash
# One straight-line run: Vicon + joy up -> preflight -> bag -> deadman-armed
# profile -> analysis. Run it ON THE ROBOT (ssh + tmux), so a Wi-Fi drop can't
# sit between the safety checks and the wheels.
#
#   ZONE=-14,14,-4.5,4.5 ./run.sh -v 3 -a 2 -l 0 -y open
#
# Bringup must be running with use_joy:=false (teleop_twist_joy would publish
# on /cmd_vel while the deadman is held). Preflight refuses otherwise.
set -euo pipefail

usage() {
  cat <<EOF
usage: ZONE=xmin,xmax,ymin,ymax $0 -v SPEED -a ACCEL [options]
  -v m/s     cruise speed                 -a m/s^2  speed-up ramp
  -b m/s^2   braking ramp (2)             -c m      cruise distance (10)
  -l kg      payload (0)                  -m x,y    payload CoM offset, mm (0,0)
  -y MODE    open | closed | keep (keep)  -d 1|-1   body +x or -x (1)
  -n TEXT    free-text note               -p        preflight only
  -k m/s^2   decel after a zero command, for the geofence (2.0; measure it)
env: ZONE (required, Vicon frame, m), ROBOT (rc99), OUT_ROOT (~/straight_runs),
     CLOSED_PID (gains for -y closed, default: whatever is loaded),
     RUNNER_EXTRA (extra runner.py flags, e.g. "--yaw-abort 0.4"; see runner.py --help)
EOF
  exit 1
}

HERE=$(cd "$(dirname "$0")" && pwd)
ROBOT=${ROBOT:-rc99}
OUT_ROOT=${OUT_ROOT:-$HOME/straight_runs}
: "${ZONE:?set ZONE=xmin,xmax,ymin,ymax (Vicon frame, m): walk the robot to the corners of the safe area and read /$ROBOT/vicon_pose}"
V= A= B=2.0 CRUISE=10 LOAD=0 COM=0,0 YAW=keep DIR=1 NOTE= PREFLIGHT=0 BRAKE_ASSUMED=2.0
while getopts "v:a:b:c:l:m:y:d:n:k:ph" o; do
  case $o in
    v) V=$OPTARG ;; a) A=$OPTARG ;; b) B=$OPTARG ;; c) CRUISE=$OPTARG ;;
    l) LOAD=$OPTARG ;; m) COM=$OPTARG ;; y) YAW=$OPTARG ;; d) DIR=$OPTARG ;;
    n) NOTE=$OPTARG ;; k) BRAKE_ASSUMED=$OPTARG ;; p) PREFLIGHT=1 ;; *) usage ;;
  esac
done
[[ -n $V && -n $A ]] || usage
[[ $YAW =~ ^(open|closed|keep)$ ]] || usage

set +u; source /opt/ros/humble/setup.bash; source "$HOME/Works/robochief_ws/install/setup.bash"; set -u

VICON_TOPIC=/$ROBOT/vicon_pose
PIDS=()
PID_BEFORE=
cleanup() {
  if [[ -n $PID_BEFORE ]]; then
    ros2 param set /omni_drive_controller pid_vyaw "$PID_BEFORE" >/dev/null && echo "restored pid_vyaw $PID_BEFORE"
  fi
  for p in "${PIDS[@]}"; do kill -INT "$p" 2>/dev/null || true; done
  wait 2>/dev/null || true
}
trap cleanup EXIT

topics=$(ros2 topic list)
if ! grep -qx "$VICON_TOPIC" <<<"$topics"; then
  echo "starting Vicon MQTT bridge at full rate -> $VICON_TOPIC"
  CFG=$(ros2 pkg prefix vicon_subscriber)/share/vicon_subscriber/config/config.yaml
  ros2 run vicon_subscriber sub_mqtt --ros-args -r __node:=RosPublisher \
    --params-file "$CFG" -p path_to_config:="$CFG" -p topic_hz:=0.0 >/dev/null 2>&1 &
  PIDS+=($!)
fi
if ! grep -qx /joy <<<"$topics"; then
  echo "starting joy_node"
  ros2 run joy joy_node --ros-args -p autorepeat_rate:=50.0 -p deadzone:=0.05 >/dev/null 2>&1 &
  PIDS+=($!)
fi
sleep 2

pid_now() { ros2 param get /omni_drive_controller pid_vyaw | grep -o '\[.*\]'; }
case $YAW in
  open)
    PID_BEFORE=$(pid_now)
    ros2 param set /omni_drive_controller pid_vyaw "[0.0, 0.0, 0.0]" >/dev/null ;;
  closed)
    if [[ -n ${CLOSED_PID:-} ]]; then
      PID_BEFORE=$(pid_now)
      ros2 param set /omni_drive_controller pid_vyaw "$CLOSED_PID" >/dev/null
    fi ;;
esac
PID_USED=$(pid_now)
echo "pid_vyaw = $PID_USED"
if [[ $YAW == closed && $PID_USED == "[0.0, 0.0, 0.0]" ]]; then
  echo "yaw mode 'closed' but pid_vyaw is all zero: set CLOSED_PID" >&2
  exit 1
fi

RUN_ARGS=(--speed "$V" --accel "$A" --brake "$B" --cruise "$CRUISE" --direction "$DIR"
          --zone="$ZONE" --vicon-topic "$VICON_TOPIC" --brake-assumed "$BRAKE_ASSUMED"
          --label "load_kg=$LOAD" --label "com=$COM" --label "yaw=$YAW"
          --label "pid_vyaw=$PID_USED" --label "note=$NOTE" --label "robot=$ROBOT")
# shellcheck disable=SC2206  # word-splitting RUNNER_EXTRA is the point
RUN_ARGS+=(${RUNNER_EXTRA:-})

if (( PREFLIGHT )); then
  python3 "$HERE/runner.py" "${RUN_ARGS[@]}" --preflight-only
  exit $?
fi

OUT=$OUT_ROOT/$(date +%F)/$(date +%H%M%S)_v${V}_a${A}_l${LOAD}_${YAW}_d${DIR}
mkdir -p "$OUT"
ros2 bag record -o "$OUT/bag" \
  /cmd_vel /joy /odom /joint_states "$VICON_TOPIC" \
  /omni_drive_controller/controlled_cmd /battery_state_broadcaster/battery_state /rosout \
  >"$OUT/bag.log" 2>&1 &
BAG=$!
sleep 1.5

set +e
python3 "$HERE/runner.py" "${RUN_ARGS[@]}" --meta "$OUT/meta.json"
RC=$?
set -e
sleep 1  # catch the robot coming to rest
kill -INT "$BAG"; wait "$BAG" || true

case $RC in
  0)   ;;
  4)   echo "ABORTED: bag kept for analysis" ;;
  *)   echo "run did not start (exit $RC): removing $OUT"; rm -rf "$OUT"; exit $RC ;;
esac

if python3 -c 'import matplotlib, scipy' 2>/dev/null; then
  python3 "$HERE/analyze.py" "$OUT"
  python3 "$HERE/analyze.py" --summary "$(dirname "$OUT")" >/dev/null
  echo "plots: $OUT/run.png   session summary: $(dirname "$OUT")/summary.md"
else
  echo "matplotlib/scipy missing here: copy $OUT off the robot and run analyze.py there"
fi
exit $RC
