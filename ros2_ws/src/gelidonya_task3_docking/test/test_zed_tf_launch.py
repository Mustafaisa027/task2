from pathlib import Path


PACKAGE_ROOT = Path(__file__).parents[1]
ZED_LAUNCH = PACKAGE_ROOT / 'launch' / 'task3_zed.launch.py'


def launch_text():
    return ZED_LAUNCH.read_text()


def test_complete_tf_chain_has_one_owner_per_boundary():
    text = launch_text()

    assert text.count("executable='static_transform_publisher'") == 1
    assert "'--x', '0.305', '--y', '0.000', '--z', '0.190'" in text
    assert "'--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0'" in text
    assert "'--frame-id', 'base_link'" in text
    assert "'--child-frame-id', 'zed_camera_link'" in text
    assert "'camera_model': 'zed2i'" in text
    assert "'publish_urdf': 'true'" in text


def test_unrelated_zed_runtime_features_remain_disabled():
    text = launch_text()

    assert "'publish_tf': 'false'" in text
    assert "'publish_map_tf': 'false'" in text
    assert "'publish_imu_tf': 'false'" in text
    assert 'depth.publish_point_cloud:=false' in text
    assert 'pos_tracking.pos_tracking_enabled:=false' in text
    assert 'sensors.publish_imu:=false' in text
    assert 'sensors.publish_imu_raw:=false' in text


def test_task3_live_launch_reuses_canonical_camera_launch():
    text = (PACKAGE_ROOT / 'launch' / 'task3_docking.launch.py').read_text()

    assert "[share,'launch','task3_zed.launch.py']" in text
    assert "FindPackageShare('zed_wrapper'),'launch','zed_camera.launch.py'" not in text


def test_actuation_safe_default_is_unchanged():
    text = (PACKAGE_ROOT / 'launch' / 'task3_docking.launch.py').read_text()

    assert "DeclareLaunchArgument('actuation_enabled',default_value='false')" in text
