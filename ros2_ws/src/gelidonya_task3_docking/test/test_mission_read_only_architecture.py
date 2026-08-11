from pathlib import Path


PACKAGE = Path(__file__).parents[1]
WORKSPACE = PACKAGE.parents[2]
PRODUCTION = [PACKAGE / 'gelidonya_task3_docking', PACKAGE / 'config', PACKAGE / 'launch',
              WORKSPACE / 'deploy']
PRODUCTION_FILES = [WORKSPACE / 'run_task3.sh', WORKSPACE / 'run_task3_competition.sh',
                    WORKSPACE / 'run_zed_task3.sh']


def production_text():
    for root in PRODUCTION:
        for path in root.rglob('*'):
            if path.is_file() and path.suffix in {'.py', '.yaml', '.yml', '.xml', '.md'}:
                yield path, path.read_text(encoding='utf-8')
    for path in PRODUCTION_FILES:
        if path.is_file():
            yield path, path.read_text(encoding='utf-8')


def test_no_production_race_coordinates():
    forbidden = ('63.440', '10.423', '10.424')
    assert not [(path, value) for path, text in production_text() for value in forbidden if value in text]


def test_no_mission_write_api_or_file_resolver():
    forbidden = ('WaypointPush', '/mavros/mission/push', 'WaypointClear',
                 '/mavros/mission/clear', 'resolve_static_yaml', 'from_qgc_wpl',
                 'resolve_file(', 'mission.file_path', 'NjordWaypoint')
    assert not [(path, value) for path, text in production_text() for value in forbidden if value in text]


def test_no_production_waypoint_file():
    assert not [path for root in PRODUCTION for path in root.rglob('*.waypoints')]


def test_mission_pull_and_set_current_paths_remain():
    text = (PACKAGE / 'gelidonya_task3_docking' / 'rover_interface.py').read_text(encoding='utf-8')
    assert 'WaypointPull' in text and '/mavros/mission/pull' in text
    assert 'WaypointSetCurrent' in text
