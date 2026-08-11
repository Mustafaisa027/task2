from pathlib import Path

from gelidonya_task3_docking.state_machine import (
    StateMachine,
    Task31,
    Task31BerthSelector,
    acquire_task31_berth,
)


PACKAGE = Path(__file__).parents[1]


def acquiring_machine():
    machine = StateMachine('31')
    machine.set(Task31.ACQUIRE_BERTH, 0.0)
    return machine


def test_none_does_not_acquire():
    selector = Task31BerthSelector()
    selector.observe('none', 1.0)
    machine = acquiring_machine()
    assert not acquire_task31_berth(machine, selector, 1.1)
    assert machine.state == Task31.ACQUIRE_BERTH
    assert selector.diagnostic == 'none'


def test_fresh_left_and_right_each_select_without_extra_confirmation():
    for berth in ('left', 'right'):
        selector = Task31BerthSelector()
        selector.observe(berth, 1.0)
        machine = acquiring_machine()
        assert acquire_task31_berth(machine, selector, 1.0)
        assert machine.state == Task31.ESTIMATE_BERTH
        assert selector.diagnostic == berth
        assert selector.reason == f'accepted {berth}'


def test_invalid_string_fails_closed():
    for invalid in ('middle', 'LEFT', '', ' left'):
        selector = Task31BerthSelector()
        selector.observe(invalid, 1.0)
        machine = acquiring_machine()
        assert not acquire_task31_berth(machine, selector, 1.1)
        assert machine.state == Task31.ACQUIRE_BERTH
        assert selector.diagnostic == 'none'
        assert selector.reason == f'invalid berth lock: {invalid}'


def test_stale_lock_fails_closed():
    selector = Task31BerthSelector(timeout_sec=1.5)
    selector.observe('left', 1.0)
    machine = acquiring_machine()
    assert not acquire_task31_berth(machine, selector, 2.6)
    assert machine.state == Task31.ACQUIRE_BERTH
    assert selector.reason == 'stale berth lock: left'


def test_selected_left_cannot_switch_to_right_and_vice_versa():
    for first, second in (('left', 'right'), ('right', 'left')):
        selector = Task31BerthSelector()
        selector.observe(first, 1.0)
        assert selector.acquire(1.0) == first
        selector.observe(second, 1.1)
        assert selector.diagnostic == first
        assert selector.acquire(1.2) == first
        assert 'already latched' in selector.reason


def test_reset_clears_and_new_attempt_can_select_opposite():
    selector = Task31BerthSelector()
    selector.observe('left', 1.0)
    assert selector.acquire(1.0) == 'left'
    selector.reset()
    assert selector.diagnostic == 'none'
    assert selector.reason == 'reset clears selected berth'
    selector.observe('right', 2.0)
    assert selector.acquire(2.0) == 'right'


def test_node_wires_selected_berth_and_confirmed_guided_handshake():
    text = (PACKAGE / 'gelidonya_task3_docking' / 'docking_node.py').read_text()
    assert "create_subscription(String,'/task3/empty_berth_locked'" in text
    assert "create_publisher(String,'/task3/selected_berth'" in text
    assert 'self.berth_selected_pub.publish(String(data=self.berth_selector.diagnostic))' in text
    assert "self.mode_handshake.begin(mode,purpose" in text
    assert "dry-run: GUIDED request blocked by dual actuation gate" in text


def test_dry_run_defaults_and_no_new_arm_or_setpoint_path():
    node = (PACKAGE / 'gelidonya_task3_docking' / 'docking_node.py').read_text()
    state_machine = (PACKAGE / 'gelidonya_task3_docking' / 'state_machine.py').read_text()
    config = (PACKAGE / 'config' / 'docking.yaml').read_text()
    launch = (PACKAGE / 'launch' / 'task3_docking.launch.py').read_text()
    assert "'actuation_enabled':False" in node
    assert 'actuation_enabled: false' in config
    assert "DeclareLaunchArgument('actuation_enabled',default_value='false')" in launch
    selector_section = state_machine.split('class Task31BerthSelector:', 1)[1].split('class Task31(', 1)[0]
    assert not any(term in selector_section.lower() for term in ('mavros', 'set_mode', 'setpoint', 'arm'))
    assert "self.environment_actuation=os.environ.get('TASK3_ACTUATION','0')=='1'" in node


def test_task31_selector_has_no_frame_counter():
    selector_source = (PACKAGE / 'gelidonya_task3_docking' / 'state_machine.py').read_text()
    section = selector_source.split('class Task31BerthSelector:', 1)[1].split('def acquire_task31_berth(', 1)[0]
    assert 'confirmation' not in section
    assert 'required_frames' not in section
