#!/usr/bin/env bash
set -eo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "${ROS_SETUP:-/opt/ros/humble/setup.bash}"
source "$root/install/setup.bash"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"
sim="${USE_SIM_TIME:-false}"
case "$sim" in 1) sim=true ;; 0) sim=false ;; esac
if [[ "${1:-}" == "--replay-test1" ]]; then
  shift
  sim=true
  set -- "replay_mount:=$root/rosbag_home/test1.yaml" "$@"
elif [[ "${1:-}" == "--static" ]]; then
  shift
  export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID="${STATIC_ROS_DOMAIN_ID:-187}"
  set -- "$@" mode:=static
fi
exec ros2 launch "$root/perception.launch.py" \
  use_sim_time:="$sim" use_rviz:="${USE_RVIZ:-true}" \
  map_pcd:="${MAP_PCD:-$root/src/fast_lio/PCD/scans.pcd}" "$@"
