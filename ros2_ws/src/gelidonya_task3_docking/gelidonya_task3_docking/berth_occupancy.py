"""Fail-closed image-space berth geometry and registered-depth occupancy."""

from dataclasses import dataclass
from enum import Enum

import cv2
import numpy as np


ANCHOR_NAMES = ('left', 'middle', 'right')
BERTH_NAMES = ('left', 'right')
UNAMBIGUOUS_NORMAL_IDS = {0: 'right', 2: 'middle', 3: 'left', 7: 'middle'}


class Occupancy(str, Enum):
    OCCUPIED = 'occupied'
    EMPTY = 'empty'
    UNKNOWN = 'unknown'


@dataclass(frozen=True)
class RoiResolution:
    rois: dict
    reason: str

    @property
    def valid(self):
        return all(self.rois.get(name) is not None for name in BERTH_NAMES)


@dataclass(frozen=True)
class OccupancyEvidence:
    state: Occupancy
    valid_ratio: float = 0.0
    median_depth_m: float = float('nan')
    mad_m: float = float('nan')
    foreground_ratio: float = 0.0
    foreground_cells: int = 0
    valid_cells: int = 0
    reason: str = ''


@dataclass(frozen=True)
class OccupancyConfig:
    min_depth_m: float = 0.25
    max_depth_m: float = 12.0
    min_valid_ratio: float = 0.45
    background_quantile: float = 0.80
    foreground_abs_delta_m: float = 0.45
    foreground_relative_delta: float = 0.12
    occupied_min_foreground_ratio: float = 0.10
    empty_max_foreground_ratio: float = 0.03
    empty_max_relative_mad: float = 0.08
    grid_size: int = 3
    min_valid_cells: int = 5
    min_foreground_cells: int = 2
    cell_foreground_ratio: float = 0.12
    min_cell_samples: int = 12


@dataclass(frozen=True)
class EmptyBerthDecision:
    states: dict
    candidate: str
    confirmation_count: int
    locked: str
    reason: str


def _unknown_rois(reason):
    return RoiResolution({name: None for name in BERTH_NAMES}, reason)


def _marker_side(corners):
    points = np.asarray(corners, dtype=float).reshape(4, 2)
    return float(np.median(np.linalg.norm(points - np.roll(points, -1, axis=0), axis=1)))


def resolve_normal_berth_rois(
    detections,
    image_shape,
    near_marker_scale=1.0,
    depth_spacing_scale=0.90,
    max_spacing_ratio=2.5,
    max_middle_line_error_ratio=0.30,
):
    """Resolve two berth polygons from three unambiguous normal-tag anchors.

    ID1 is intentionally never assigned to a side here. Requiring all three
    anchors avoids extrapolating a missing boundary or assuming fixed pixels.
    The middle anchor is the divider between the two physical berths.
    """
    height, width = tuple(image_shape)[:2]
    if height <= 0 or width <= 0:
        return _unknown_rois('invalid image dimensions')

    grouped = {name: [] for name in ANCHOR_NAMES}
    normal_count = 0
    for detection in detections:
        if getattr(detection, 'task', None) != 'berth':
            continue
        normal_count += 1
        marker_id = int(getattr(detection, 'marker_id'))
        position = UNAMBIGUOUS_NORMAL_IDS.get(marker_id)
        if position is None:  # ID1 alone remains deliberately ambiguous.
            continue
        corners = np.asarray(getattr(detection, 'corners'), dtype=float).reshape(4, 2)
        if np.all(np.isfinite(corners)):
            grouped[position].append(corners)

    if normal_count == 0:
        return _unknown_rois('no normal berth tags')
    missing = [name for name in ANCHOR_NAMES if not grouped[name]]
    if missing:
        suffix = ' (ID1 is ambiguous)' if normal_count and not any(grouped.values()) else ''
        return _unknown_rois(f'insufficient unambiguous berth geometry: {",".join(missing)}{suffix}')

    centers = {}
    marker_sides = []
    for name in ANCHOR_NAMES:
        marker_centers = [corners.mean(axis=0) for corners in grouped[name]]
        centers[name] = np.median(np.asarray(marker_centers), axis=0)
        marker_sides.extend(_marker_side(corners) for corners in grouped[name])

    left, middle, right = (centers[name] for name in ANCHOR_NAMES)
    if not (left[0] < middle[0] < right[0]):
        return _unknown_rois('normal-tag horizontal order is contradictory')

    left_spacing = float(np.linalg.norm(middle - left))
    right_spacing = float(np.linalg.norm(right - middle))
    minimum_spacing = min(left_spacing, right_spacing)
    if minimum_spacing <= 1.0:
        return _unknown_rois('normal-tag spacing is degenerate')
    if max(left_spacing, right_spacing) / minimum_spacing > float(max_spacing_ratio):
        return _unknown_rois('normal-tag spacing is inconsistent')

    dock_axis = right - left
    dock_span = float(np.linalg.norm(dock_axis))
    tangent = dock_axis / dock_span
    middle_line_error = abs(float(np.cross(dock_axis, middle - left))) / dock_span
    if middle_line_error > float(max_middle_line_error_ratio) * minimum_spacing:
        return _unknown_rois('middle tag is inconsistent with dock baseline')

    normal = np.array((-tangent[1], tangent[0]), dtype=float)
    if normal[1] < 0.0:
        normal *= -1.0

    marker_scale = float(np.median(marker_sides))
    if not np.isfinite(marker_scale) or marker_scale < 2.0:
        return _unknown_rois('normal-tag pixel scale is invalid')

    boundaries = (left, middle, right)
    near_offset = float(near_marker_scale) * marker_scale
    roi_depth = float(depth_spacing_scale) * 0.5 * (left_spacing + right_spacing)
    if roi_depth <= near_offset:
        return _unknown_rois('resolved berth depth is degenerate')

    rois = {}
    image_bounds = np.array((width - 1.0, height - 1.0))
    for index, name in enumerate(BERTH_NAMES):
        near_left = boundaries[index] + normal * near_offset
        near_right = boundaries[index + 1] + normal * near_offset
        far_right = boundaries[index + 1] + normal * roi_depth
        far_left = boundaries[index] + normal * roi_depth
        polygon = np.asarray((near_left, near_right, far_right, far_left), dtype=float)
        polygon = np.clip(polygon, (0.0, 0.0), image_bounds)
        if abs(float(cv2.contourArea(polygon.astype(np.float32)))) < marker_scale ** 2:
            return _unknown_rois(f'{name} berth ROI is outside or too small')
        rois[name] = polygon
    return RoiResolution(rois, 'two-berth normal geometry resolved')


def _roi_samples(depth, polygon, config):
    mask = np.zeros(depth.shape[:2], dtype=np.uint8)
    cv2.fillConvexPoly(mask, np.rint(polygon).astype(np.int32), 1)
    values = np.asarray(depth, dtype=float)[mask.astype(bool)]
    valid = np.isfinite(values) & (values >= config.min_depth_m) & (values <= config.max_depth_m)
    return mask.astype(bool), values, values[valid]


def _cell_counts(depth, roi_mask, foreground_threshold, config):
    ys, xs = np.nonzero(roi_mask)
    if not len(xs):
        return 0, 0
    x_edges = np.linspace(xs.min(), xs.max() + 1, config.grid_size + 1, dtype=int)
    y_edges = np.linspace(ys.min(), ys.max() + 1, config.grid_size + 1, dtype=int)
    valid_cells = foreground_cells = 0
    for yi in range(config.grid_size):
        for xi in range(config.grid_size):
            cell_mask = np.zeros_like(roi_mask)
            cell_mask[y_edges[yi]:y_edges[yi + 1], x_edges[xi]:x_edges[xi + 1]] = True
            values = np.asarray(depth, dtype=float)[roi_mask & cell_mask]
            valid = values[
                np.isfinite(values)
                & (values >= config.min_depth_m)
                & (values <= config.max_depth_m)
            ]
            if valid.size < config.min_cell_samples:
                continue
            valid_cells += 1
            if np.mean(valid <= foreground_threshold) >= config.cell_foreground_ratio:
                foreground_cells += 1
    return valid_cells, foreground_cells


def analyze_berth_occupancy(depth, polygon, scene_background_m, config=OccupancyConfig()):
    depth = np.asarray(depth, dtype=float)
    if depth.ndim != 2 or polygon is None:
        return OccupancyEvidence(Occupancy.UNKNOWN, reason='invalid depth or ROI')
    roi_mask, raw, valid = _roi_samples(depth, polygon, config)
    valid_ratio = float(valid.size / raw.size) if raw.size else 0.0
    if valid.size < 3 or valid_ratio < config.min_valid_ratio:
        return OccupancyEvidence(
            Occupancy.UNKNOWN, valid_ratio=valid_ratio,
            reason='insufficient valid registered depth')
    if not np.isfinite(scene_background_m):
        return OccupancyEvidence(
            Occupancy.UNKNOWN, valid_ratio=valid_ratio,
            reason='no scene-relative background depth')

    median = float(np.median(valid))
    mad = float(np.median(np.abs(valid - median)))
    delta = max(
        config.foreground_abs_delta_m,
        config.foreground_relative_delta * float(scene_background_m),
    )
    foreground_threshold = float(scene_background_m) - delta
    foreground_ratio = float(np.mean(valid <= foreground_threshold))
    valid_cells, foreground_cells = _cell_counts(
        depth, roi_mask, foreground_threshold, config)

    common = dict(
        valid_ratio=valid_ratio,
        median_depth_m=median,
        mad_m=mad,
        foreground_ratio=foreground_ratio,
        foreground_cells=foreground_cells,
        valid_cells=valid_cells,
    )
    if valid_cells < config.min_valid_cells:
        return OccupancyEvidence(
            Occupancy.UNKNOWN, **common,
            reason='valid depth is not spatially distributed')
    if (
        foreground_ratio >= config.occupied_min_foreground_ratio
        and foreground_cells >= config.min_foreground_cells
    ):
        return OccupancyEvidence(
            Occupancy.OCCUPIED, **common,
            reason='persistent spatial foreground structure')

    relative_mad = mad / max(median, 1e-6)
    background_consistent = abs(median - scene_background_m) <= delta
    if (
        foreground_ratio <= config.empty_max_foreground_ratio
        and relative_mad <= config.empty_max_relative_mad
        and background_consistent
    ):
        return OccupancyEvidence(
            Occupancy.EMPTY, **common,
            reason='spatially valid depth matches local background')
    return OccupancyEvidence(
        Occupancy.UNKNOWN, **common,
        reason='depth evidence is mixed or inconclusive')


def analyze_all_berths(depth, resolution, config=OccupancyConfig()):
    if not resolution.valid:
        return {
            name: OccupancyEvidence(Occupancy.UNKNOWN, reason=resolution.reason)
            for name in BERTH_NAMES
        }
    all_valid = []
    for polygon in resolution.rois.values():
        _, _, valid = _roi_samples(np.asarray(depth, dtype=float), polygon, config)
        if valid.size:
            all_valid.append(valid)
    if not all_valid:
        background = float('nan')
    else:
        background = float(np.quantile(np.concatenate(all_valid), config.background_quantile))
    return {
        name: analyze_berth_occupancy(depth, resolution.rois[name], background, config)
        for name in BERTH_NAMES
    }


def unique_safe_empty(states):
    normalized = {
        name: value.state if isinstance(value, OccupancyEvidence) else Occupancy(value)
        for name, value in states.items()
    }
    empty = [name for name in BERTH_NAMES if normalized.get(name) == Occupancy.EMPTY]
    if len(empty) != 1:
        return None
    candidate = empty[0]
    if all(normalized.get(name) == Occupancy.OCCUPIED for name in BERTH_NAMES if name != candidate):
        return candidate
    return None


class EmptyBerthTracker:
    def __init__(
        self,
        required_frames=10,
        stale_timeout_sec=1.0,
        reset_behavior='restart',
        clear_lock_on_stale=True,
    ):
        if required_frames < 2:
            raise ValueError('empty berth confirmation requires at least two frames')
        if stale_timeout_sec <= 0.0:
            raise ValueError('stale timeout must be positive')
        if reset_behavior not in ('restart', 'clear'):
            raise ValueError('reset_behavior must be restart or clear')
        self.required_frames = int(required_frames)
        self.stale_timeout_sec = float(stale_timeout_sec)
        self.reset_behavior = reset_behavior
        self.clear_lock_on_stale = bool(clear_lock_on_stale)
        self.reset()

    def reset(self):
        self.candidate = None
        self.count = 0
        self.locked = None
        self.last_update = None
        self.reason = 'waiting for berth evidence'

    def _snapshot(self, states):
        return EmptyBerthDecision(
            {name: states[name].state.value for name in BERTH_NAMES},
            self.candidate or 'none', self.count, self.locked or 'none', self.reason)

    def update(self, states, now, prerequisite_reason=''):
        self.last_update = float(now)
        candidate = unique_safe_empty(states)
        if candidate is None:
            self.candidate = None
            self.count = 0
            if self.clear_lock_on_stale:
                self.locked = None
            self.reason = prerequisite_reason or 'no unique safely empty berth'
            return self._snapshot(states)
        if candidate != self.candidate:
            self.candidate = candidate
            self.count = 1 if self.reset_behavior == 'restart' else 0
            self.locked = None
            self.reason = f'confirming {candidate}'
        else:
            self.count += 1
        if self.count >= self.required_frames:
            self.locked = candidate
            self.reason = f'confirmed empty berth: {candidate}'
        return self._snapshot(states)

    def expire(self, now):
        if self.last_update is None or float(now) - self.last_update <= self.stale_timeout_sec:
            return False
        self.candidate = None
        self.count = 0
        if self.clear_lock_on_stale:
            self.locked = None
        self.reason = 'berth observations stale'
        self.last_update = None
        return True

    def stale_snapshot(self):
        states = {
            name: OccupancyEvidence(Occupancy.UNKNOWN, reason=self.reason)
            for name in BERTH_NAMES
        }
        return self._snapshot(states)


def draw_berth_debug(image, resolution, decision, required_frames):
    """Draw a display-only overlay; it is never read by decision functions."""
    canvas = image
    colors = {
        Occupancy.OCCUPIED.value: (0, 0, 255),
        Occupancy.EMPTY.value: (0, 255, 0),
        Occupancy.UNKNOWN.value: (0, 255, 255),
    }
    for index, name in enumerate(BERTH_NAMES):
        polygon = resolution.rois.get(name)
        state = decision.states[name]
        if polygon is not None:
            points = np.rint(polygon).astype(np.int32)
            cv2.polylines(canvas, [points], True, colors[state], 2)
            origin = tuple(points[0])
        else:
            origin = (10, 25 + index * 22)
        cv2.putText(
            canvas, f'{name.upper()} BERTH: {state.upper()}', origin,
            cv2.FONT_HERSHEY_SIMPLEX, 0.5, colors[state], 1, cv2.LINE_AA)
    lines = (
        f'candidate: {decision.candidate}',
        f'confirm: {decision.confirmation_count}/{required_frames}',
        f'LOCK: {decision.locked}',
    )
    height = canvas.shape[0]
    for index, text in enumerate(lines):
        cv2.putText(
            canvas, text, (10, height - 55 + index * 20),
            cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2, cv2.LINE_AA)
    return canvas
