import os
from pathlib import Path


ZED_RUNTIME_SCRIPT = Path('/home/gelidonya_2/task2/run_zed_task3.sh')


def script_text():
    return ZED_RUNTIME_SCRIPT.read_text()


def test_zed_runtime_entrypoint_is_executable():
    assert ZED_RUNTIME_SCRIPT.is_file()
    assert os.access(ZED_RUNTIME_SCRIPT, os.X_OK)


def test_zed_runtime_entrypoint_uses_clean_canonical_environment():
    script = script_text()

    assert 'exec env -i' in script
    assert 'source /opt/ros/humble/setup.bash' in script
    assert 'source /home/gelidonya_2/zed_ws/install/local_setup.bash' in script
    assert 'obstacle_map_ws' not in script
    assert '/home/gelidonya_2/ros2_ws' not in script
    assert script.count(
        'source /home/gelidonya_2/task2/ros2_ws/install/local_setup.bash'
    ) == 1


def test_zed_runtime_entrypoint_has_exact_verified_configuration():
    script = script_text()

    assert script.count(
        'ros2 launch gelidonya_task3_docking task3_zed.launch.py'
    ) == 1
    assert 'source /home/gelidonya_2/task2/ros2_ws/install/local_setup.bash' in script
