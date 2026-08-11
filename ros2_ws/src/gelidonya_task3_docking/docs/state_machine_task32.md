# Task 3.2 state machine

`IDLE → WAIT_TASK32_TRIGGER → REQUEST_GUIDED → ACQUIRE_PARALLEL_TARGET → LOCK_TARGET → ESTIMATE_DOCK_LINE → CREATE_STAGING_POSE → MOVE_TO_STAGING → APPROACH_AT_ANGLE → PARALLEL_ARC → FINAL_PARALLEL → DOCKED → HOLD_5_SEC → FORWARD_EXIT → CLEAR_DOCK → RESUME_AUTO → WAIT_WP12 → COMPLETE`.

Staging and arc/S-path segments use forward surge plus yaw/curvature. No lateral command exists. Completion checks normal distance, along-dock error, heading, and low speed.
