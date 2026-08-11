"""Dry-run-only ALIGN_NORMAL yaw preview; this module has no actuation boundary."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class AlignNormalPreview:
    valid: bool
    reason: str
    yaw_rate: float = 0.0


class AlignNormalPreviewLaw:
    def __init__(self, yaw_kp=0.8, deadband_rad=0.05, max_yaw_rate_radps=0.20):
        if yaw_kp < 0.0 or deadband_rad < 0.0 or max_yaw_rate_radps <= 0.0:
            raise ValueError('invalid ALIGN_NORMAL preview parameters')
        self.yaw_kp = float(yaw_kp)
        self.deadband_rad = float(deadband_rad)
        self.max_yaw_rate_radps = float(max_yaw_rate_radps)

    def evaluate(self, in_align_normal, estimate):
        if not in_align_normal:
            return AlignNormalPreview(False, 'not in ALIGN_NORMAL')
        if estimate is None or not estimate.valid:
            reason = estimate.reason if estimate is not None else 'estimate unavailable'
            return AlignNormalPreview(False, f'invalid berth geometry: {reason}')
        yaw_error = float(estimate.yaw_error)
        if not math.isfinite(yaw_error):
            return AlignNormalPreview(False, 'invalid berth geometry: non-finite yaw error')
        if abs(yaw_error) <= self.deadband_rad:
            return AlignNormalPreview(True, 'yaw within alignment deadband')
        yaw_rate = max(
            -self.max_yaw_rate_radps,
            min(self.max_yaw_rate_radps, self.yaw_kp * yaw_error),
        )
        direction = 'turn left' if yaw_rate > 0.0 else 'turn right'
        return AlignNormalPreview(
            True, f'valid live ALIGN_NORMAL yaw preview: {direction}', yaw_rate)
