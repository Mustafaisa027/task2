from gelidonya_task3_docking.run_recording import (
    CORE_TOPICS,
    unique_run_directory,
)
from pathlib import Path


def test_core_profile_excludes_high_bandwidth_topics():
    forbidden_fragments = ('image', 'depth', 'pointcloud', 'debug_image')
    assert not any(
        fragment in topic.lower()
        for topic in CORE_TOPICS
        for fragment in forbidden_fragments
    )


def test_core_profile_records_empty_berth_decisions():
    assert {
        '/task3/berth_left_occupancy',
        '/task3/berth_right_occupancy',
        '/task3/empty_berth_candidate',
        '/task3/empty_berth_confirmation_count',
        '/task3/empty_berth_locked',
        '/task3/empty_berth_reason',
        '/task3/selected_berth',
        '/task3/berth_estimate_valid',
        '/task3/berth_estimate_reason',
        '/task3/berth_geometry_confirmation_count',
        '/task3/berth_geometry_ready',
        '/task3/align_normal_preview_valid',
        '/task3/align_normal_preview_reason',
        '/task3/normal_alignment_confirmation_count',
        '/task3/normal_alignment_ready',
        '/task3/normal_alignment_reason',
        '/task3/dock_distance',
        '/task3/lateral_error',
        '/task3/yaw_error',
    }.issubset(CORE_TOPICS)
    assert '/task3/berth_middle_occupancy' not in CORE_TOPICS


def test_run_directories_are_unique_and_separate_ros_logs(tmp_path):
    first = unique_run_directory(tmp_path)
    second = unique_run_directory(tmp_path)
    assert first != second
    assert (first / 'ros').is_dir()
    assert (second / 'ros').is_dir()
    assert not (first / 'bag').exists()


def test_rosbag_uses_default_log_level_without_forwarding_cli_option():
    launch_text = (
        Path(__file__).parents[1] / 'launch' / 'task3_recorded.launch.py'
    ).read_text()
    assert "'ros2', 'bag', 'record'" in launch_text
    assert '--log-level' not in launch_text
    assert "'-o', str(bag_directory)" in launch_text
    assert '*CORE_TOPICS' in launch_text
