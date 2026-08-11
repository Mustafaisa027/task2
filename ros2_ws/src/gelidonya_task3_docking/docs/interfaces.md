# Interfaces

Inputs are configurable in `topics.yaml`. Defaults: RGB `/zed/zed_node/rgb/color/rect/image`, CameraInfo `/zed/zed_node/rgb/color/rect/camera_info`, depth `/zed/zed_node/depth/depth_registered`, state `/mavros/state`, setpoint `/mavros/setpoint_raw/local`, reached `/mavros/mission/reached`, waypoints `/mavros/mission/waypoints`, mode service `/mavros/set_mode`.

Outputs: `/task3/state`, `/task3/target_locked`, `/task3/target_pose`, `/task3/dock_distance`, `/task3/lateral_error`, `/task3/yaw_error`, `/task3/cmd_debug`, `/task3/failsafe_reason`, `/task3/debug_image`, and `/task3/marker_observation`. Services: `/task3/start_normal`, `/task3/start_parallel`, `/task3/abort`, `/task3/reset`.

Sequence debug: `/task3/sequence_state`, `/task3/selected_task`, `/task3/context_reason`, `/task3/current_waypoint_context`, `/task3/distance_to_task31_trigger`, `/task3/distance_to_task32_trigger`, `/task3/mission_mapping_valid`, `/task3/context_mismatch`.

Verified live inputs are `/mavros/global_position/global` (`NavSatFix`) and `/mavros/mission/set_current` (`WaypointSetCurrent`). Mission-current requests use the resolved role's real sequence number.

Verified refresh service: `/mavros/mission/pull` (`mavros_msgs/srv/WaypointPull`). Refresh debug includes `/task3/mission_refresh_state`, `/task3/mission_snapshot_age`, `/task3/mission_pull_success`, `/task3/mission_home_detected`, received/NAV/HOME counts, generation, content hash, and the role-to-FCU-sequence mapping. There is no mission push or clear client.

Mission debug: `/task3/mission_source`, `/task3/mission_hash`, `/task3/mission_generation`, `/task3/mission_valid`, `/task3/mission_mapping_reason`.

The PositionTarget frame is BODY_NED. Position, vertical velocity, acceleration/force, and yaw are ignored; body `velocity.x`, zero `velocity.y`, and `yaw_rate` are used.
