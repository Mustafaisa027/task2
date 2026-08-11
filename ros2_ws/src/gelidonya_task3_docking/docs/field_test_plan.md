# Field test plan

1. Bench: propulsive power isolated; build/tests; validate topics, encodings, timestamps, CameraInfo, and TF.
2. Dry run: actuation false; use printed tags; verify pair ambiguity, lock/loss, stereo/PnP diagnostics, berth normals, state transitions, and command debug.
3. Simulation/tethered: validate BODY_NED signs, mode takeover, disconnect, soft/hard timeout, HOLD request, saturation and rate limits.
4. Low-risk water: safety observer and manual takeover ready; enable one gated behavior at a time at conservative speeds.
5. Full rehearsal only after measuring every TODO. Record rosbag for RGB/depth/CameraInfo/TF, observations, target, state, MAVROS state, mission reached, and command debug. No automated motor test is included.
