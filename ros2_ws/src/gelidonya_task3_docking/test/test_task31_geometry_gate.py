from pathlib import Path

from gelidonya_task3_docking.state_machine import (
    StateMachine,
    Task31,
    Task31BerthSelector,
    Task31GeometryGate,
)


PACKAGE = Path(__file__).parents[1]


def estimating_machine():
    machine = StateMachine('31')
    machine.set(Task31.ESTIMATE_BERTH, 0.0)
    return machine


def test_one_and_four_valid_cycles_remain_estimating():
    for cycles in (1, 4):
        machine = estimating_machine()
        gate = Task31GeometryGate(5)
        for index in range(cycles):
            assert not gate.update(True, machine, index)
        assert machine.state == Task31.ESTIMATE_BERTH
        assert gate.count == cycles
        assert not gate.ready


def test_fifth_consecutive_valid_cycle_enters_align_and_clamps():
    machine = estimating_machine()
    gate = Task31GeometryGate(5)
    for index in range(5):
        transitioned = gate.update(True, machine, index)
    assert transitioned
    assert machine.state == Task31.ALIGN_NORMAL
    assert gate.count == 5
    assert gate.ready
    assert not gate.update(True, machine, 6.0)
    assert gate.count == 5


def test_invalid_estimate_resets_and_sequence_does_not_transition_early():
    machine = estimating_machine()
    gate = Task31GeometryGate(5)
    gate.update(True, machine, 0.0)
    gate.update(True, machine, 1.0)
    assert not gate.update(False, machine, 2.0)
    assert gate.count == 0
    assert gate.reason == 'confirmation reset because estimate invalid'
    assert not gate.update(True, machine, 3.0)
    assert gate.count == 1
    assert machine.state == Task31.ESTIMATE_BERTH


def test_gate_does_not_count_outside_estimate_state():
    machine = StateMachine('31')
    machine.set(Task31.ACQUIRE_BERTH, 0.0)
    gate = Task31GeometryGate(5)
    assert not gate.update(True, machine, 0.0)
    assert gate.count == 0


def test_reset_abort_and_new_attempt_clear_count_and_ready():
    for reason in (
        'reset clears berth geometry readiness',
        'abort clears berth geometry readiness',
        'waiting for valid berth geometry',
    ):
        machine = estimating_machine()
        gate = Task31GeometryGate(2)
        gate.update(True, machine, 0.0)
        gate.update(True, machine, 1.0)
        assert gate.ready
        gate.reset(reason)
        assert gate.count == 0
        assert not gate.ready
        assert gate.reason == reason


def test_opposite_perception_lock_does_not_affect_geometry_gate():
    selector = Task31BerthSelector()
    selector.observe('left', 0.0)
    assert selector.acquire(0.0) == 'left'
    machine = estimating_machine()
    gate = Task31GeometryGate(5)
    gate.update(True, machine, 0.0)
    selector.observe('right', 0.1)
    gate.update(True, machine, 0.1)
    assert selector.diagnostic == 'left'
    assert gate.count == 2


def test_geometry_gate_remains_isolated_from_actuation_boundary():
    source = (PACKAGE / 'gelidonya_task3_docking' / 'docking_node.py').read_text()
    gate_block = source.split('if estimate is not None:', 1)[1].split('t=Twist()', 1)[0]
    assert 'self.ctrl.' not in gate_block
    assert 'self.rover.' not in gate_block
    assert 'self.berth_geometry_gate.update(estimate.valid,self.sm,now)' in source
    assert 'ctrl.normal(' not in source


def test_no_actuation_api_in_geometry_gate_and_default_stays_disabled():
    state_source = (PACKAGE / 'gelidonya_task3_docking' / 'state_machine.py').read_text()
    gate_source = state_source.split('class Task31GeometryGate:', 1)[1].split('class Task31(', 1)[0].lower()
    assert not any(term in gate_source for term in ('mavros', 'set_mode', 'setpoint', 'arm', 'pwm', 'rc override', 'roverinterface', 'controller'))
    node = (PACKAGE / 'gelidonya_task3_docking' / 'docking_node.py').read_text()
    config = (PACKAGE / 'config' / 'docking.yaml').read_text()
    assert "'actuation_enabled':False" in node
    assert 'actuation_enabled: false' in config
