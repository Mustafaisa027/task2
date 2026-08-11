from dataclasses import dataclass

import cv2
import numpy as np

from gelidonya_task3_docking.berth_occupancy import (
    BERTH_NAMES,
    EmptyBerthTracker,
    Occupancy,
    OccupancyConfig,
    OccupancyEvidence,
    analyze_all_berths,
    draw_berth_debug,
    resolve_normal_berth_rois,
    unique_safe_empty,
)


@dataclass
class Detection:
    marker_id: int
    task: str
    corners: np.ndarray


def marker(marker_id, center, side):
    x, y = center
    half = side / 2.0
    return Detection(
        marker_id,
        'berth',
        np.array([
            [x - half, y - half], [x + half, y - half],
            [x + half, y + half], [x - half, y + half],
        ]),
    )


def normal_geometry(width=640, height=360):
    side = width * 0.04
    detections = [
        marker(3, (width * 0.25, height * 0.20), side),
        marker(2, (width * 0.50, height * 0.21), side),
        marker(0, (width * 0.75, height * 0.22), side),
    ]
    return detections, resolve_normal_berth_rois(detections, (height, width, 3))


def polygon_mask(shape, polygon):
    mask = np.zeros(shape, np.uint8)
    cv2.fillConvexPoly(mask, np.rint(polygon).astype(np.int32), 1)
    return mask.astype(bool)


def scene(occupied=(), width=640, height=360):
    _, geometry = normal_geometry(width, height)
    depth = np.full((height, width), 5.0, dtype=np.float32)
    for name in occupied:
        mask = polygon_mask(depth.shape, geometry.rois[name])
        ys, xs = np.nonzero(mask)
        distributed = mask & ((np.indices(depth.shape)[1] % 5) == 0)
        assert len(xs) and np.any(distributed)
        depth[distributed] = 2.0
    return depth, geometry


def evidence(left, right):
    return {
        'left': OccupancyEvidence(Occupancy(left)),
        'right': OccupancyEvidence(Occupancy(right)),
    }


def test_no_tags_has_no_geometry_candidate_or_lock():
    geometry = resolve_normal_berth_rois([], (360, 640, 3))
    states = analyze_all_berths(np.full((360, 640), 5.0), geometry)
    decision = EmptyBerthTracker(3).update(states, 0.0, geometry.reason)
    assert not geometry.valid
    assert decision.candidate == 'none'
    assert decision.locked == 'none'
    assert decision.reason == 'no normal berth tags'


def test_id1_alone_is_ambiguous_and_does_not_assume_a_side():
    geometry = resolve_normal_berth_rois([marker(1, (320, 80), 25)], (360, 640, 3))
    assert not geometry.valid
    assert all(geometry.rois[name] is None for name in BERTH_NAMES)
    assert 'ID1 is ambiguous' in geometry.reason


def test_each_missing_required_anchor_fails_closed():
    detections, _ = normal_geometry()
    for missing_id in (3, 2, 0):
        geometry = resolve_normal_berth_rois(
            [item for item in detections if item.marker_id != missing_id],
            (360, 640, 3),
        )
        assert not geometry.valid


def test_three_anchors_resolve_exactly_two_physical_berths():
    _, geometry = normal_geometry()
    assert geometry.valid
    assert set(geometry.rois) == {'left', 'right'}
    assert 'middle' not in geometry.rois


def test_resolved_geometry_with_invalid_depth_is_unknown():
    _, geometry = normal_geometry()
    states = analyze_all_berths(np.zeros((360, 640)), geometry)
    assert {item.state for item in states.values()} == {Occupancy.UNKNOWN}


def test_depth_ratio_below_threshold_is_unknown():
    depth, geometry = scene()
    mask = polygon_mask(depth.shape, geometry.rois['left'])
    depth[mask] = 0.0
    ys, xs = np.nonzero(mask)
    depth[ys[: max(1, len(ys) // 10)], xs[: max(1, len(xs) // 10)]] = 5.0
    states = analyze_all_berths(depth, geometry)
    assert states['left'].state == Occupancy.UNKNOWN


def test_clear_distributed_foreground_is_occupied():
    depth, geometry = scene(('right',))
    states = analyze_all_berths(depth, geometry)
    assert states['right'].state == Occupancy.OCCUPIED
    assert states['right'].foreground_cells >= 2


def test_clear_open_berth_is_empty():
    depth, geometry = scene()
    states = analyze_all_berths(depth, geometry)
    assert all(item.state == Occupancy.EMPTY for item in states.values())


def test_one_empty_frame_does_not_lock():
    tracker = EmptyBerthTracker(required_frames=3)
    decision = tracker.update(evidence('empty', 'occupied'), 0.0)
    assert decision.candidate == 'left'
    assert decision.confirmation_count == 1
    assert decision.locked == 'none'


def test_ten_frame_left_and_right_locks():
    for candidate, states in (
        ('left', evidence('empty', 'occupied')),
        ('right', evidence('occupied', 'empty')),
    ):
        tracker = EmptyBerthTracker()
        for frame in range(9):
            assert tracker.update(states, frame * 0.05).locked == 'none'
        decision = tracker.update(states, 0.45)
        assert decision.locked == candidate


def test_candidate_change_resets_confirmation():
    tracker = EmptyBerthTracker(required_frames=3)
    tracker.update(evidence('empty', 'occupied'), 0.0)
    tracker.update(evidence('empty', 'occupied'), 0.1)
    decision = tracker.update(evidence('occupied', 'empty'), 0.2)
    assert decision.candidate == 'right'
    assert decision.confirmation_count == 1
    assert decision.locked == 'none'


def test_candidate_disappearance_resets_safely():
    tracker = EmptyBerthTracker(required_frames=3)
    tracker.update(evidence('empty', 'occupied'), 0.0)
    decision = tracker.update(evidence('unknown', 'occupied'), 0.1)
    assert decision.candidate == 'none'
    assert decision.confirmation_count == 0
    assert decision.locked == 'none'


def test_stale_observations_clear_candidate_and_lock():
    tracker = EmptyBerthTracker(required_frames=2, stale_timeout_sec=0.5)
    states = evidence('empty', 'occupied')
    tracker.update(states, 0.0)
    assert tracker.update(states, 0.1).locked == 'left'
    assert tracker.expire(0.7)
    stale = tracker.stale_snapshot()
    assert stale.candidate == 'none'
    assert stale.locked == 'none'


def test_two_empty_berths_are_ambiguous():
    states = evidence('empty', 'empty')
    assert unique_safe_empty(states) is None


def test_all_unknown_has_no_candidate():
    states = evidence('unknown', 'unknown')
    assert unique_safe_empty(states) is None


def test_two_berth_candidate_truth_table():
    assert unique_safe_empty(evidence('empty', 'occupied')) == 'left'
    assert unique_safe_empty(evidence('occupied', 'empty')) == 'right'
    assert unique_safe_empty(evidence('empty', 'empty')) is None
    assert unique_safe_empty(evidence('occupied', 'occupied')) is None
    assert unique_safe_empty(evidence('unknown', 'occupied')) is None
    assert unique_safe_empty(evidence('empty', 'unknown')) is None


def test_occupied_left_case():
    depth, geometry = scene(('left',))
    assert analyze_all_berths(depth, geometry)['left'].state == Occupancy.OCCUPIED


def test_occupied_right_case():
    depth, geometry = scene(('right',))
    assert analyze_all_berths(depth, geometry)['right'].state == Occupancy.OCCUPIED


def test_debug_rendering_does_not_influence_decision():
    _, geometry = normal_geometry()
    states = evidence('empty', 'occupied')
    tracker = EmptyBerthTracker(required_frames=3)
    decision = tracker.update(states, 0.0)
    before = decision
    image = np.zeros((360, 640, 3), np.uint8)
    rendered = draw_berth_debug(image, geometry, decision, 3)
    assert np.any(rendered)
    assert decision == before
    assert tracker.count == 1


def test_geometry_scales_without_1280_by_720_constants():
    normalized = []
    for width, height in ((320, 240), (640, 360), (1920, 1080)):
        _, geometry = normal_geometry(width, height)
        assert geometry.valid
        centers = [geometry.rois[name].mean(axis=0) / (width, height) for name in BERTH_NAMES]
        normalized.append(np.asarray(centers))
    assert np.max(np.abs(normalized[0][:, 0] - normalized[1][:, 0])) < 0.02
    assert np.max(np.abs(normalized[1] - normalized[2])) < 0.02


def test_unknown_neighbor_prevents_unsafe_unique_lock():
    states = evidence('unknown', 'empty')
    assert unique_safe_empty(states) is None


def test_reset_behavior_clear_does_not_count_changed_frame():
    tracker = EmptyBerthTracker(required_frames=3, reset_behavior='clear')
    decision = tracker.update(evidence('empty', 'occupied'), 0.0)
    assert decision.candidate == 'left'
    assert decision.confirmation_count == 0
