"""Loads the existing parkur3.py unchanged and presents it as a module."""
import importlib.util

def load_detector(path, marker_size, camera_matrix, dist_coeffs):
    spec=importlib.util.spec_from_file_location('gelidonya_existing_parkur3',path)
    if spec is None or spec.loader is None: raise RuntimeError(f'cannot load parkur3: {path}')
    mod=importlib.util.module_from_spec(spec); spec.loader.exec_module(mod)
    metric_pose_enabled=marker_size>0
    return mod.ArucoDockDetector(
        marker_size_m=marker_size if metric_pose_enabled else 1.0,
        camera_matrix=camera_matrix if metric_pose_enabled else None,
        dist_coeffs=dist_coeffs if metric_pose_enabled else None,
    )
