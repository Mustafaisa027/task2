#!/usr/bin/env bash
set -eo pipefail

if [[ "${TASK3_CLEAN_RUNTIME:-}" != "1" ]]; then
    launcher_log_directory=/home/gelidonya_2/task2/logs/task3/launcher
    mkdir -p "$launcher_log_directory"

    exec env -i \
        HOME="${HOME:?HOME is required}" \
        USER="${USER:-gelidonya_2}" \
        TERM="${TERM:-dumb}" \
        PATH="/usr/bin:/bin:/usr/sbin:/sbin" \
        ROS_LOG_DIR="$launcher_log_directory" \
        TASK3_CLEAN_RUNTIME=1 \
        /bin/bash --noprofile --norc "$0" "$@"
fi

source /opt/ros/humble/setup.bash
source /home/gelidonya_2/zed_ws/install/local_setup.bash
source /home/gelidonya_2/task2/ros2_ws/install/local_setup.bash
source /home/gelidonya_2/task2/ros2_ws/install/gelidonya_task3_interfaces/share/gelidonya_task3_interfaces/local_setup.bash

set -u

launch_arguments=("$@")

add_safe_default() {
    local argument_name="$1"
    local default_value="$2"
    local supplied_argument

    for supplied_argument in "${launch_arguments[@]}"; do
        if [[ "$supplied_argument" == "${argument_name}:="* ]]; then
            return
        fi
    done

    launch_arguments+=("${argument_name}:=${default_value}")
}

add_safe_default start_zed false
add_safe_default start_mavros false
add_safe_default actuation_enabled false
add_safe_default task_mode idle

exec ros2 launch gelidonya_task3_docking task3_recorded.launch.py \
    "${launch_arguments[@]}"
