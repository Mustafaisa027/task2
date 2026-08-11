# Vessel and camera calibration

## Authoritative `base_link`

The vessel is 1.05 m long and 0.89 m wide. The `base_link` X/Y origin is the
vessel geometric center: 0.525 m from the bow and stern and 0.445 m from the
port and starboard sides. Its Z=0 plane is the main chassis reference plane.

ROS axes are +X forward toward the bow, +Y port/left, and +Z up.

## Measured ZED2i mount

The authoritative rigid transform from `base_link` to the camera mounting
frame `zed_camera_link` is:

| Component | Value |
| --- | ---: |
| x | +0.305 m |
| y | 0.000 m |
| z | +0.190 m |
| roll | 0.0 rad |
| pitch | 0.0 rad |
| yaw | 0.0 rad |

The ZED2i is level, laterally centered, and points exactly forward. The
`task3_zed_mount_tf` static publisher is the sole owner of this transform.

The remaining camera transforms are not hand-copied calibration values.
`task3_zed.launch.py` enables the robot-state-publisher built into the
installed Stereolabs ZED launch (`publish_urdf:=true`) with
`camera_model:=zed2i`. It processes the installed official
`zed_description/urdf/zed_descr.urdf.xacro` and publishes:

`zed_camera_link -> zed_camera_center -> zed_left_camera_frame -> zed_left_camera_frame_optical`

The ZED runtime TF, map TF, and IMU TF publishers remain disabled. Do not run
the standalone `run_zed_task3.sh` camera launch at the same time as
`task3_docking.launch.py start_zed:=true`; either entrypoint provides the same
complete camera TF architecture and running both would duplicate the camera,
robot-state-publisher, and static mount publisher.

Before actuation, establish safe berth stopping/exit distance, desired berth clearance, and
desired parallel standoff; survey single-marker offsets and dock-normal sign;
select structure-only final-clearance and optional plane ROIs; and validate
that the uploaded FCU mission contains exactly six Task 3 NAV waypoints in
GPS7-GPS12 order.

Validate axes with a known target: transformed forward must be base +X, port
must be base +Y, and up must be base +Z.

## ArUco metric size

The authoritative Task 3 `marker_size_m` is **0.210 m**. This is the physically
measured side length of the ArUco **black outer square**. The surrounding white
printed margin is excluded from the metric size.

The value is configured in `config/tag_map.yaml`. Metric PnP uses camera matrix
and distortion values received from the live rectified-color `CameraInfo`; no
intrinsics are stored or inferred here. PnP remains optional diagnostic metric
information and does not determine whether the underlying 2D detection is
valid.
