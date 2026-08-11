# Safety

Actuation defaults false. Enabling it is insufficient by itself: MAVROS must be connected, vehicle already armed by an operator, GUIDED authority explicitly acquired, fresh perception available, calibrated geometry nonzero, and valid final clearance present. The software never arms/disarms, uses RC override, sends PWM, or changes ArduPilot parameters.

Soft loss first commands zero. Persistent loss requests HOLD and latches FAILSAFE. FCU disconnect suppresses setpoints. An operator mode change revokes authority immediately and enters MANUAL_OVERRIDE; software does not request GUIDED again. Test with motors physically made safe.

That override rule applies only during an active docking attempt. After HOLD at GPS9, authority and the attempt-local manual latch are cleared; MANUAL repositioning to GPS10 is expected. Missing or ambiguous live mission mapping blocks docking. Mission content is read only from the FCU; the operator owns mission creation in Mission Planner.
