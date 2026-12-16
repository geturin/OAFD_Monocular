#!/usr/bin/env bash
# Exercise real Gazebo sensors, ORB-SLAM3, MiDaS, ToF alignment and EGO without a display.
set -eo pipefail
if [[ -z ${DISPLAY:-} ]]; then exec xvfb-run -a "$0" "$@"; fi
source "${OAFD_WS:-$HOME/oafd_ws}/devel/setup.bash"
export ROS_HOSTNAME=127.0.0.1
export PYTHONUNBUFFERED=1 OMP_WAIT_POLICY=PASSIVE OPENBLAS_NUM_THREADS=1 LP_NUM_THREADS=2
export ROS_MASTER_URI=http://127.0.0.1:11321
export GAZEBO_MASTER_URI=http://127.0.0.1:11355
export GAZEBO_MODEL_DATABASE_URI=""
if rosparam list >/dev/null 2>&1; then
    echo "ROS master already active at $ROS_MASTER_URI" >&2
    exit 2
fi
for option in "$@"; do
    case "$option" in
        sim_rate:=*|threads:=*|device:=*) ;;
        *) echo "Expected sim_rate:=..., threads:=... or device:=..." >&2; exit 2 ;;
    esac
done
roslaunch -p 11321 oafd experiment.launch backend:=gazebo gui:=false rviz:=false "$@" &
pid=$!
cleanup() {
    kill -TERM "$pid" 2>/dev/null || true
    wait "$pid" || true
}
trap cleanup EXIT
trap 'exit 130' INT TERM
for attempt in $(seq 1 60); do
    kill -0 "$pid"
    if [[ $(rosparam get /use_sim_time 2>/dev/null || true) == true ]]; then break; fi
    sleep .5
done
rosrun oafd check_experiment.py _timeout:="${OAFD_TIMEOUT:-120}" _require_goal:="${OAFD_REQUIRE_GOAL:-false}"
