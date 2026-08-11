#!/usr/bin/env bash
set -eo pipefail

if [[ "${TASK3_ZED_CLEAN_RUNTIME:-}" != "1" ]]; then
    launcher_log_directory=/home/gelidonya_2/task2/logs/task3/zed_launcher
    mkdir -p "$launcher_log_directory"

    exec env -i \
        HOME="${HOME:?HOME is required}" \
        USER="${USER:-gelidonya_2}" \
        TERM="${TERM:-dumb}" \
        PATH="/usr/bin:/bin:/usr/sbin:/sbin" \
        ROS_LOG_DIR="$launcher_log_directory" \
        TASK3_ZED_CLEAN_RUNTIME=1 \
        /bin/bash --noprofile --norc "$0"
fi

source /opt/ros/humble/setup.bash
source /home/gelidonya_2/zed_ws/install/local_setup.bash
source /home/gelidonya_2/task2/ros2_ws/install/local_setup.bash

set -u

exec ros2 launch gelidonya_task3_docking task3_zed.launch.py
