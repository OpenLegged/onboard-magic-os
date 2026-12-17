#!/bin/bash
# Called by the user service. Do not replace existing ROS nodes on another master.
set -e
prefix="$HOME/hightorque_five_param_ws/install"
source "$prefix/setup.bash"
unset ROS_HOSTNAME
export ROS_IP=127.0.0.1 ROS_MASTER_URI=http://127.0.0.1:11311
/usr/bin/python3 - <<'PY'
import socket
with socket.socket() as probe:
    if probe.connect_ex(("127.0.0.1", 11311)) == 0:
        raise SystemExit("ROS Master already running. Stop the existing launch before development.")
PY
"$prefix/lib/hightorque_five_param/five_param_driver" --check-ports
exec /opt/ros/noetic/bin/roslaunch hightorque_five_param development.launch
