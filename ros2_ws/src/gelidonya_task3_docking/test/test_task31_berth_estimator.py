import math
from pathlib import Path

import pytest

from gelidonya_task3_docking.geometry import Task31BerthEstimator
from gelidonya_task3_docking.state_machine import StateMachine, Task31


PACKAGE = Path(__file__).parents[1]


def observe(estimator, position, point, stamp=10.0, valid=True, task='berth'):
    return estimator.observe(task, position, point, valid, stamp)


def test_left_selected_uses_left_and_middle_center():
    estimator = Task31BerthEstimator()
    observe(estimator, 'left', (3.0, 2.0, 0.2))
    observe(estimator, 'middle', (1.0, 0.0, 0.4))
    observe(estimator, 'right', (99.0, 99.0, 99.0))
    result = estimator.estimate('left', 10.1)
    assert result.valid
    assert result.center == pytest.approx((2.0, 1.0, 0.3))


def test_right_selected_uses_middle_and_right_center():
    estimator = Task31BerthEstimator()
    observe(estimator, 'left', (99.0, 99.0, 99.0))
    observe(estimator, 'middle', (4.0, 1.0, 0.0))
    observe(estimator, 'right', (2.0, -1.0, 0.0))
    result = estimator.estimate('right', 10.1)
    assert result.valid
    assert result.center == pytest.approx((3.0, 0.0, 0.0))


def test_none_and_invalid_selection_fail_closed():
    estimator = Task31BerthEstimator()
    assert estimator.estimate('none', 0.0).reason == 'no selected berth'
    assert estimator.estimate('middle', 0.0).reason == 'invalid selected berth'


def test_ambiguous_and_non_berth_observations_are_ignored():
    estimator = Task31BerthEstimator()
    assert not observe(estimator, 'left/right', (2.0, 1.0, 0.0))
    assert not observe(estimator, 'left', (2.0, 1.0, 0.0), task='parallel')
    assert estimator.estimate('left', 10.0).reason == 'waiting for left anchor'


@pytest.mark.parametrize(
    'selected,observed,reason',
    [('left', ('left',), 'waiting for middle anchor'),
     ('right', ('middle',), 'waiting for right anchor')],
)
def test_missing_required_anchor(selected, observed, reason):
    estimator = Task31BerthEstimator()
    for position in observed:
        observe(estimator, position, (2.0, 0.0, 0.0))
    assert estimator.estimate(selected, 10.0).reason == reason


def test_stale_anchor_and_excessive_pair_skew_fail_closed():
    stale = Task31BerthEstimator(obs_timeout_sec=0.75)
    observe(stale, 'left', (2.0, 1.0, 0.0), 9.0)
    observe(stale, 'middle', (2.0, -1.0, 0.0), 9.0)
    assert stale.estimate('left', 10.0).reason == 'stale anchor observation'
    skew = Task31BerthEstimator(pair_max_skew_sec=0.20)
    observe(skew, 'left', (2.0, 1.0, 0.0), 10.0)
    observe(skew, 'middle', (2.0, -1.0, 0.0), 10.21)
    assert skew.estimate('left', 10.21).reason == 'anchor timestamp skew'


@pytest.mark.parametrize('point', [(float('nan'), 0.0, 0.0), (2.0, float('inf'), 0.0)])
def test_invalid_stereo_and_nonfinite_points(point):
    estimator = Task31BerthEstimator()
    observe(estimator, 'left', point)
    observe(estimator, 'middle', (2.0, -1.0, 0.0))
    assert estimator.estimate('left', 10.0).reason == 'invalid stereo point'
    estimator = Task31BerthEstimator()
    observe(estimator, 'left', (2.0, 1.0, 0.0), valid=False)
    observe(estimator, 'middle', (2.0, -1.0, 0.0))
    assert estimator.estimate('left', 10.0).reason == 'invalid stereo point'


def test_degenerate_geometry_fails_closed():
    estimator = Task31BerthEstimator()
    observe(estimator, 'left', (2.0, 1.0, 0.0))
    observe(estimator, 'middle', (2.0, 1.0, 0.0))
    assert estimator.estimate('left', 10.0).reason == 'degenerate berth geometry'


def test_ideal_baseline_metric_and_yaw_convention():
    estimator = Task31BerthEstimator()
    observe(estimator, 'left', (2.0, 1.0, 0.0))
    observe(estimator, 'middle', (2.0, -1.0, 0.0))
    result = estimator.estimate('left', 10.0)
    assert result.dock_distance == pytest.approx(2.0)
    assert result.lateral_error == pytest.approx(0.0)
    assert result.yaw_error == pytest.approx(0.0)


def test_lateral_center_and_yaw_signs():
    for offset, expected_sign in ((1.0, 1), (-1.0, -1)):
        estimator = Task31BerthEstimator()
        observe(estimator, 'left', (2.0, 1.0 + offset, 0.0))
        observe(estimator, 'middle', (2.0, -1.0 + offset, 0.0))
        assert math.copysign(1, estimator.estimate('left', 10.0).lateral_error) == expected_sign
    positive = Task31BerthEstimator()
    observe(positive, 'left', (1.0, 1.0, 0.0))
    observe(positive, 'middle', (2.0, -1.0, 0.0))
    negative = Task31BerthEstimator()
    observe(negative, 'left', (2.0, 1.0, 0.0))
    observe(negative, 'middle', (1.0, -1.0, 0.0))
    assert positive.estimate('left', 10.0).yaw_error > 0.0
    assert negative.estimate('left', 10.0).yaw_error < 0.0


def test_valid_estimate_does_not_advance_state_or_expose_control_path():
    machine = StateMachine('31')
    machine.set(Task31.ESTIMATE_BERTH, 1.0)
    estimator = Task31BerthEstimator()
    observe(estimator, 'left', (2.0, 1.0, 0.0))
    observe(estimator, 'middle', (2.0, -1.0, 0.0))
    assert estimator.estimate('left', 10.0).valid
    assert machine.state == Task31.ESTIMATE_BERTH
    source = (PACKAGE / 'gelidonya_task3_docking' / 'geometry.py').read_text().lower()
    assert not any(term in source for term in ('mavros', 'set_mode', 'setpoint', 'roverinterface', 'controller'))


def test_node_publishes_metrics_only_for_valid_estimate_and_no_geometry_event():
    source = (PACKAGE / 'gelidonya_task3_docking' / 'docking_node.py').read_text()
    estimate_block = source.split("estimate=self.berth_estimator.estimate", 1)[1].split("t=Twist()", 1)[0]
    assert "if estimate and estimate.valid:" in estimate_block
    assert "step31('geometry'" not in estimate_block
    assert 'self.rover.' not in estimate_block
    assert 'self.ctrl.' not in estimate_block
