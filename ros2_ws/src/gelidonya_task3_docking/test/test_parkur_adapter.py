from gelidonya_task3_docking.parkur_adapter import load_detector
from pathlib import Path

import cv2
import numpy as np
import yaml


FAKE_DETECTOR = '''
class ArucoDockDetector:
    def __init__(self, marker_size_m, camera_matrix, dist_coeffs):
        self.marker_size_m = marker_size_m
        self.camera_matrix = camera_matrix
        self.dist_coeffs = dist_coeffs
'''


def test_non_positive_marker_size_keeps_2d_detector_and_disables_pnp(tmp_path):
    detector_file = tmp_path / 'parkur3.py'
    detector_file.write_text(FAKE_DETECTOR)
    detector = load_detector(detector_file, 0.0, [1.0] * 9, [2.0] * 5)
    assert detector.marker_size_m > 0.0
    assert detector.camera_matrix is None
    assert detector.dist_coeffs is None


def test_measured_marker_size_enables_calibrated_pnp(tmp_path):
    detector_file = tmp_path / 'parkur3.py'
    detector_file.write_text(FAKE_DETECTOR)
    camera_matrix = [1.0] * 9
    dist_coeffs = [2.0] * 5
    detector = load_detector(detector_file, 0.210, camera_matrix, dist_coeffs)
    assert detector.marker_size_m == 0.210
    assert detector.camera_matrix is camera_matrix
    assert detector.dist_coeffs is dist_coeffs


def test_task3_marker_size_source_of_truth_is_measured_black_square():
    config_path = Path(__file__).parents[1] / 'config' / 'tag_map.yaml'
    parameters = yaml.safe_load(config_path.read_text())['/**']['ros__parameters']

    assert parameters['marker_size_m'] == 0.210
    assert parameters['aruco_dictionary'] == 'DICT_4X4_50'


def real_detector():
    return load_detector(
        Path('/home/gelidonya_2/Downloads/parkur3.py'),
        0.210,
        [500.0, 0.0, 320.0, 0.0, 500.0, 240.0, 0.0, 0.0, 1.0],
        [0.0] * 5,
    )


def test_rejected_pnp_does_not_break_valid_2d_detection(monkeypatch):
    detector = real_detector()
    corners = np.array(
        [[[200, 160], [260, 160], [260, 220], [200, 220]]], dtype=np.float32
    )
    monkeypatch.setattr(
        detector, '_detect_raw', lambda _gray: ([corners], np.array([[3]]), [])
    )
    monkeypatch.setattr(detector, '_estimate_pose', lambda _corners: None)

    detections = detector.detect(np.zeros((480, 640, 3), dtype=np.uint8))

    assert len(detections) == 1
    assert detections[0].marker_id == 3
    assert detections[0].center_px == (230.0, 190.0)
    assert detections[0].rvec is None
    assert detections[0].tvec is None


def test_solvepnp_failure_is_rejected_fail_closed(monkeypatch):
    detector = real_detector()
    monkeypatch.setattr(
        cv2,
        'solvePnP',
        lambda *_args, **_kwargs: (False, np.zeros((3, 1)), np.zeros((3, 1))),
    )
    corners = np.array(
        [[200, 160], [260, 160], [260, 220], [200, 220]], dtype=np.float32
    )

    assert detector._estimate_pose(corners) is None
    assert detector.max_reprojection_error_px == 5.0
