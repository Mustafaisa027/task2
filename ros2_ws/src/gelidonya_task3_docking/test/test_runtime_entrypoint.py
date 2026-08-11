from pathlib import Path


RUNTIME_SCRIPT = Path('/home/gelidonya_2/task2/run_task3.sh')


def test_runtime_entrypoint_uses_only_canonical_overlays():
    script = RUNTIME_SCRIPT.read_text()

    assert 'exec env -i' in script
    assert 'ROS_LOG_DIR="$launcher_log_directory"' in script
    assert 'source /opt/ros/humble/setup.bash' in script
    assert 'source /home/gelidonya_2/zed_ws/install/local_setup.bash' in script
    assert (
        'source /home/gelidonya_2/task2/ros2_ws/install/local_setup.bash'
        in script
    )
    assert (
        'source /home/gelidonya_2/task2/ros2_ws/install/'
        'gelidonya_task3_interfaces/share/gelidonya_task3_interfaces/'
        'local_setup.bash'
        in script
    )
    assert 'obstacle_map_ws' not in script
    assert '/home/gelidonya_2/ros2_ws' not in script


def test_runtime_entrypoint_defaults_are_safe_and_overridable():
    script = RUNTIME_SCRIPT.read_text()

    assert 'add_safe_default start_zed false' in script
    assert 'add_safe_default start_mavros false' in script
    assert 'add_safe_default actuation_enabled false' in script
    assert 'add_safe_default task_mode idle' in script
    assert '"${argument_name}:="*' in script
    assert 'task3_recorded.launch.py' in script
