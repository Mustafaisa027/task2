from pathlib import Path

from gelidonya_task3_docking.align_normal_preview import AlignNormalPreviewLaw
from gelidonya_task3_docking.geometry import BerthMetricEstimate
from gelidonya_task3_docking.state_machine import (
    StateMachine,
    Task31,
    Task31AlignmentGate,
    Task31BerthSelector,
    Task31GeometryGate,
)


PACKAGE = Path(__file__).parents[1]


def estimate(yaw=0.0, valid=True):
    return BerthMetricEstimate(valid, 'synthetic', yaw_error=yaw)


def aligning_machine():
    machine = StateMachine('31')
    machine.set(Task31.ALIGN_NORMAL, 0.0)
    return machine


def test_existing_aligned_event_transitions_to_center_berth():
    machine = aligning_machine()
    assert machine.step31('aligned', 1.0) == Task31.CENTER_BERTH


def test_one_and_four_aligned_frames_remain_aligning():
    for cycles in (1, 4):
        machine = aligning_machine()
        gate = Task31AlignmentGate(5, 0.05)
        for index in range(cycles):
            assert not gate.update(estimate(), machine, index)
        assert machine.state == Task31.ALIGN_NORMAL
        assert gate.count == cycles
        assert not gate.ready


def test_fifth_aligned_frame_enters_center_and_count_clamps():
    machine = aligning_machine()
    gate = Task31AlignmentGate(5, 0.05)
    for index in range(5):
        transitioned = gate.update(estimate(), machine, index)
    assert transitioned
    assert machine.state == Task31.CENTER_BERTH
    assert gate.count == 5
    assert gate.ready
    assert not gate.update(estimate(), machine, 6.0)
    assert gate.count == 5


def test_invalid_and_outside_tolerance_reset_count():
    for bad, reason in (
        (estimate(valid=False), 'waiting for valid berth geometry'),
        (estimate(0.051), 'yaw outside alignment tolerance'),
    ):
        machine = aligning_machine()
        gate = Task31AlignmentGate()
        gate.update(estimate(), machine, 0.0)
        gate.update(estimate(), machine, 0.1)
        assert not gate.update(bad, machine, 0.2)
        assert gate.count == 0
        assert gate.reason == reason
        assert not gate.update(estimate(), machine, 0.3)
        assert gate.count == 1
        assert machine.state == Task31.ALIGN_NORMAL


def test_gate_does_not_count_outside_align_normal():
    machine = StateMachine('31')
    machine.set(Task31.ESTIMATE_BERTH, 0.0)
    gate = Task31AlignmentGate()
    assert not gate.update(estimate(), machine, 0.0)
    assert gate.count == 0


def test_reset_abort_and_new_attempt_clear_gate():
    for reason in ('not in ALIGN_NORMAL', 'abort clears normal alignment readiness', 'reset clears normal alignment readiness'):
        machine = aligning_machine()
        gate = Task31AlignmentGate(2)
        gate.update(estimate(), machine, 0.0)
        gate.update(estimate(), machine, 0.1)
        assert gate.ready
        gate.reset(reason)
        assert gate.count == 0
        assert not gate.ready


def test_selected_latch_and_geometry_gate_are_unchanged():
    selector = Task31BerthSelector()
    selector.observe('left', 0.0)
    assert selector.acquire(0.0) == 'left'
    selector.observe('right', 0.1)
    assert selector.diagnostic == 'left'
    geometry_gate = Task31GeometryGate(5)
    geometry_gate.count = 5; geometry_gate.ready = True
    machine = aligning_machine()
    assert not geometry_gate.update(True, machine, 0.1)
    assert geometry_gate.count == 5 and geometry_gate.ready


def test_preview_runs_before_transition_and_stops_at_center():
    law = AlignNormalPreviewLaw()
    assert law.evaluate(True, estimate(0.04)).valid
    machine = aligning_machine()
    gate = Task31AlignmentGate(2, 0.05)
    assert not gate.update(estimate(0.04), machine, 0.0)
    assert gate.update(estimate(0.04), machine, 0.0)
    assert machine.state == Task31.CENTER_BERTH
    assert law.evaluate(False, estimate(0.04)).yaw_rate == 0.0


def test_center_berth_is_nonholonomic_and_explicitly_completed():
    source = (PACKAGE / 'gelidonya_task3_docking' / 'docking_node.py').read_text()
    center = source.split("elif state==Task31.CENTER_BERTH:", 1)[1].split("elif state==Task31.APPROACH", 1)[0]
    assert 'center_berth_command(estimate)' in center
    assert "step31('centered'" in center


def test_no_actuation_api_in_gate_and_hard_loss_restored_for_motion():
    state_source = (PACKAGE / 'gelidonya_task3_docking' / 'state_machine.py').read_text()
    gate_source = state_source.split('class Task31AlignmentGate:', 1)[1].split('class Task31(', 1)[0].lower()
    assert not any(term in gate_source for term in ('mavros', 'setpoint', 'set_mode', 'arm', 'pwm', 'rc override', 'controller', 'roverinterface'))
    node = (PACKAGE / 'gelidonya_task3_docking' / 'docking_node.py').read_text()
    hard_loss = node.split("if active and loss=='hard'", 1)[1].split('\n', 1)[0]
    assert 'motion_state_allowed' in hard_loss
    config = (PACKAGE / 'config' / 'docking.yaml').read_text()
    assert "'actuation_enabled':False" in node
    assert 'actuation_enabled: false' in config
