#!/bin/bash

source /opt/ros/noetic/setup.bash
source /home/dtc/ws/devel/setup.bash

# roscore &
# sleep 5

if [ "$RUN" = true ]; then
    echo "[RR_TRACKER] Launching resperation rate tracker"
    roslaunch rr_tracker full_system_live.launch night_mode:="$NIGHT" --wait timeout:=10
else
    echo "[RR_TRACKER] RUN set to false, not launching resperation rate tracker"
fi