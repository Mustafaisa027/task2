#!/usr/bin/env bash
set -eo pipefail

if [[ "${TASK3_CLEAN_COMPETITION_RUNTIME:-}" != "1" ]]; then
    competition_log_directory=/home/gelidonya_2/task2/logs/task3/launcher
    mkdir -p "$competition_log_directory"
    task3_actuation="${TASK3_ACTUATION:-0}"
    if [[ "$task3_actuation" != "0" && "$task3_actuation" != "1" ]]; then
        echo "TASK3_ACTUATION must be 0 or 1" >&2
        exit 2
    fi
    exec env -i \
        HOME=/home/gelidonya_2 \
        USER=gelidonya_2 \
        TERM="${TERM:-dumb}" \
        PATH=/usr/bin:/bin:/usr/sbin:/sbin \
        ROS_LOG_DIR="$competition_log_directory" \
        TASK3_ACTUATION="$task3_actuation" \
        TASK3_CLEAN_COMPETITION_RUNTIME=1 \
        /bin/bash --noprofile --norc "$0" "$@"
fi

source /opt/ros/humble/setup.bash
source /home/gelidonya_2/zed_ws/install/local_setup.bash
source /home/gelidonya_2/task2/ros2_ws/install/setup.bash
set -u

for required_package in gelidonya_task3_interfaces gelidonya_task3_docking; do
    if ! ros2 pkg prefix "$required_package" >/dev/null 2>&1; then
        echo "FATAL: required ROS package is unavailable after competition environment setup: $required_package" >&2
        exit 3
    fi
done

actuation_enabled=false
if [[ "$TASK3_ACTUATION" == "1" ]]; then actuation_enabled=true; fi

exec ros2 launch gelidonya_task3_docking task3_recorded.launch.py \
    start_zed:=true \
    start_mavros:=true \
    record_run:=true \
    task_mode:=auto_sequence \
    actuation_enabled:="$actuation_enabled" \
    fcu_url:=serial:///dev/serial/by-id/usb-FTDI_FT232R_USB_UART_A50285BI-if00-port0:115200 \
    "$@"
