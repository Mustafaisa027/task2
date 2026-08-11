# Gelidonya ASV Task 3 Docking

ROS 2 Humble dry-run-first stack for Njord 2026 Task 3. It wraps the existing `parkur3.py` without altering its semantic map, fuses registered ZED depth independently of solvePnP, and controls only body surge and yaw rate. Default actuation is **disabled**.

Build: `cd ~/task2/ros2_ws && source /opt/ros/humble/setup.bash && colcon build --symlink-install`

Dry run: `source ~/task2/ros2_ws/install/setup.bash && ros2 launch gelidonya_task3_docking task3_docking.launch.py start_zed:=false start_mavros:=false actuation_enabled:=false task_mode:=idle`

Race sequencing uses `task_mode:=auto_sequence`. It selects Task 3.1/3.2 from fresh GPS, the current FCU mission, mission events, FCU mode edges, and ArUco-family validation; manual start services are not required. Race coordinates are never configured locally: six NAV waypoints from the latest `/mavros/mission/waypoints` snapshot resolve to GPS7–GPS12 by navigation order.

The manual Trigger services work in dry-run. Do not enable actuation until every TODO in configuration is measured, TF is verified, waypoint indices are mapped, and the field-test gates pass.
