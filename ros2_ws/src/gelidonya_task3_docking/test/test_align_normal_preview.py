from pathlib import Path

import pytest

from gelidonya_task3_docking.align_normal_preview import AlignNormalPreviewLaw
from gelidonya_task3_docking.geometry import BerthMetricEstimate, Task31BerthEstimator
from gelidonya_task3_docking.state_machine import StateMachine, Task31, Task31BerthSelector, Task31GeometryGate


PACKAGE = Path(__file__).parents[1]


def metric(yaw_error, valid=True, reason='valid right berth estimate'):
    return BerthMetricEstimate(valid, reason, yaw_error=yaw_error)


@pytest.mark.parametrize('yaw_error,expected', [(0.10, 0.08), (-0.10, -0.08)])
def test_preview_gain_and_sign(yaw_error, expected):
    result = AlignNormalPreviewLaw().evaluate(True, metric(yaw_error))
    assert result.valid
    assert result.yaw_rate == pytest.approx(expected)


@pytest.mark.parametrize('yaw_error,expected', [(1.0, 0.20), (-1.0, -0.20)])
def test_preview_saturates_symmetrically(yaw_error, expected):
    assert AlignNormalPreviewLaw().evaluate(True, metric(yaw_error)).yaw_rate == pytest.approx(expected)


@pytest.mark.parametrize('yaw_error', [-0.05, -0.03, 0.0, 0.03, 0.05])
def test_deadband_is_zero_but_geometry_remains_valid(yaw_error):
    result = AlignNormalPreviewLaw().evaluate(True, metric(yaw_error))
    assert result.valid
    assert result.yaw_rate == 0.0
    assert result.reason == 'yaw within alignment deadband'


def test_invalid_or_stale_geometry_zeros_immediately():
    law = AlignNormalPreviewLaw()
    for reason in ('invalid stereo point', 'stale anchor observation'):
        result = law.evaluate(True, metric(1.0, False, reason))
        assert not result.valid
        assert result.yaw_rate == 0.0
        assert result.reason == f'invalid berth geometry: {reason}'


def test_preview_does_nothing_outside_align_normal():
    result = AlignNormalPreviewLaw().evaluate(False, metric(1.0))
    assert not result.valid
    assert result.yaw_rate == 0.0
    assert result.reason == 'not in ALIGN_NORMAL'


def test_estimator_stays_live_in_align_without_gate_retrigger_or_state_change():
    estimator = Task31BerthEstimator()
    estimator.observe('berth', 'middle', (2.0, 1.0, 0.0), True, 10.0)
    estimator.observe('berth', 'right', (2.2, -1.0, 0.0), True, 10.0)
    machine = StateMachine('31')
    machine.set(Task31.ALIGN_NORMAL, 10.0)
    gate = Task31GeometryGate(5)
    gate.count = 5; gate.ready = True
    estimate = estimator.estimate('right', 10.1)
    assert estimate.valid
    assert not gate.update(True, machine, 10.1)
    assert gate.count == 5
    assert machine.state == Task31.ALIGN_NORMAL


def test_selected_berth_latch_does_not_switch_during_preview():
    selector = Task31BerthSelector()
    selector.observe('right', 0.0)
    assert selector.acquire(0.0) == 'right'
    selector.observe('left', 0.1)
    assert selector.diagnostic == 'right'


def test_node_align_preview_has_zero_linear_and_no_rover_command_path():
    source = (PACKAGE / 'gelidonya_task3_docking' / 'docking_node.py').read_text()
    block = source.split("if state==Task31.ALIGN_NORMAL:", 1)[1].split("elif state==Task31.CENTER_BERTH", 1)[0]
    assert 'Command(0.,preview.yaw_rate,0.)' in block
    assert 'self.rover.' not in block
    hard_loss = source.split("if active and loss=='hard'", 1)[1].split('\n', 1)[0]
    assert 'motion_state_allowed' in hard_loss
    assert "step31('aligned'" not in source


def test_preview_module_has_no_actuation_api_and_default_remains_disabled():
    preview = (PACKAGE / 'gelidonya_task3_docking' / 'align_normal_preview.py').read_text().lower()
    assert not any(term in preview for term in ('mavros', 'set_mode', 'setpoint', 'arm', 'pwm', 'rc override', 'roverinterface'))
    node = (PACKAGE / 'gelidonya_task3_docking' / 'docking_node.py').read_text()
    config = (PACKAGE / 'config' / 'docking.yaml').read_text()
    assert "'actuation_enabled':False" in node
    assert 'actuation_enabled: false' in config
