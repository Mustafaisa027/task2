# Task 3 production-candidate assumptions and field gates

Physical actuation requires both `TASK3_ACTUATION=1` and the ROS parameter
`actuation_enabled=true`; competition deployment is installed/staged with the
environment gate set to `0`. The software never arms, disarms, changes FCU
parameters, sends RC override, or sends PWM.

The wall-clearance ROI is not a fixed pixel rectangle and does not assume that
ArUco tags lie on the wall plane. It is a band derived from the two current
semantic boundary anchors, with the marker squares excluded. Registered-depth
samples are back-projected with the live CameraInfo calibration, transformed to
`base_link`, robustly trimmed, and fit with an SVD plane. Sparse, inconsistent,
water-horizontal, non-forward, jumping, stale, or TF-invalid estimates fail
closed. The published wall distance is perpendicular distance from the
`base_link` origin to the plane. Bow clearance subtracts
`0.525 * abs(wall_normal.x)`.

Task 32 initial line acquisition requires all three semantic parallel anchors.
Two anchors may only maintain a previously acquired line for the configured
short maintenance interval. The `toward_gps12` policy requires fresh compass
heading, current GPS, and resolved GPS12; missing global-to-body heading data
fails closed. `force_left` and `force_right` are bench-only policies.

The control gains and clearance/tolerance defaults are conservative software
defaults, not hydrodynamic calibration. Before setting `TASK3_ACTUATION=1`, field
validation must confirm BODY_NED yaw sign on a propulsion-safe setup, wall-plane
ROI visibility in both layouts, stopping distance under wind/current, centerline
LOS gains, final clearance accuracy, reverse/forward clear thresholds, Task 32
arc gains, and GPS12 heading selection. ArduPilot parameters and vehicle
failsafes remain operator-managed and are never written by this stack.
