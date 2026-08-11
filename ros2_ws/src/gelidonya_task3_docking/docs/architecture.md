# Architecture

RGB + registered depth are approximately timestamp-synchronized; CameraInfo is cached. The unchanged parkur detector supplies marker semantics, pixels, and solvePnP. A polygon-shrunk robust depth estimator independently supplies stereo XYZ, then tf2 converts optical coordinates to `base_link`. Large PnP/stereo disagreement degrades confidence and stereo remains the distance source.

Target resolution feeds a consecutive-frame lock. Geometry uses pair midpoint/tangent/normal for Task 3.1 and marker/dock tangent/normal for Task 3.2. The controller emits only `(vx, yaw_rate)`; `vy=0`. RoverInterface is the sole MAVROS boundary and contains no arm, disarm, PWM, or RC override capability.

`TaskSequenceSupervisor` is above the two independent docking state machines. It infers context after every boot from fresh physical position plus mission/FCU evidence. An AUTO edge authorizes travel toward the appropriate trigger; GPS8/GPS11 selects the subordinate machine. GPS9 and GPS12 force zero then HOLD. MANUAL is an abort only while docking authority is active and is legal in inter-task standby.

`MissionResolver` fingerprints the complete relevant mission representation and filters the current FCU mission for `MAV_CMD_NAV_WAYPOINT`. Exactly six navigation waypoints map by order to GPS7–GPS12 while retaining their real MAVROS sequence indices. Any other count fails closed. A changed hash remaps only in passive states; during active docking it zeros, requests HOLD, revokes authority, and latches `MISSION_CHANGED_DURING_ACTIVE_TASK`.

The leading live FCU record is classified as HOME only when it has the CUAV/ArduPilot HOME structure (`seq=0`, global frame, `MAV_CMD_NAV_WAYPOINT`). HOME is excluded before assigning exactly six Task3 NAV records to GPS7 through GPS12 by order. On boot, a live mission is authoritative only after `/mavros/mission/pull` succeeds and a corresponding `WaypointList` is received. Passive refresh runs at `mission.passive_refresh_period_sec`; context activation requires age below `mission.max_snapshot_age_sec`. No local mission-file resolver or mission-writing interface exists.

Optional dock-plane fitting is disabled until a non-water ROI is surveyed. Final clearance uses a separate configurable structure-only ROI and must be valid before final motion.
