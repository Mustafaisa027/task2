# Task 3.1 state machine

`IDLE → WAIT_TASK31_TRIGGER → REQUEST_GUIDED → ACQUIRE_BERTH → LOCK_BERTH → ESTIMATE_BERTH → ALIGN_NORMAL → CENTER_BERTH → APPROACH → FINAL_APPROACH → DOCKED → HOLD_10_SEC → REVERSE_EXIT → CLEAR_DOCK → STOP_AFTER_EXIT → RESUME_AUTO → WAIT_WP9 → COMPLETE`.

The hold clock starts only after docked and stationary. Reverse exit is autonomous and may correct heading while perception remains valid. Soft target loss zeros motion; hard loss requests HOLD when actuation is enabled and latches FAILSAFE.
