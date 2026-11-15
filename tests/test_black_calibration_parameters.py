"""Verify measured model dimensions and the independent degree/radian exports."""
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

ROOT = Path(__file__).resolve().parents[1]
RESULT = ROOT / 'config/black_vehicle/extrinsics/20261113'


def test_intrinsic_models_match_all_installed_cameras():
    result = yaml.safe_load((RESULT / 'extrinsics_all_14.yaml').read_text())
    cameras = {n for n in result['sensors'] if n.startswith(('gmsl_', 'fisheye_'))}
    assert len(cameras) == 10
    for name in cameras:
        directory = ROOT / 'config/black_vehicle/intrinsics'
        flat = directory / f'{name}.yaml'
        assert flat.read_bytes() == (directory / name / 'camera_info.yaml').read_bytes()
        info = yaml.safe_load(flat.read_text())
        assert (info['image_width'], info['image_height']) == ((800, 600) if name.startswith('fisheye_') else (1920, 1080))
        assert info['camera_name'] == name
        distortion = info['distortion_coefficients']['data']
        assert len(distortion) == {'equidistant': 4, 'plumb_bob': 5, 'rational_polynomial': 8}[info['distortion_model']]
        assert np.isfinite(distortion).all()


def test_radian_tf_tree_reconstructs_reviewed_optical_and_lidar_poses():
    result = yaml.safe_load((RESULT / 'extrinsics_all_14.yaml').read_text())
    assert len(result['sensors']) == 14
    assert sum(v['quality_pass'] is True for v in result['sensors'].values()) == 13
    assert not result['traffic_light_camera']['installed']
    tree = yaml.safe_load((RESULT / 'autoware_sensor_kit_calibration_candidate.yaml').read_text())
    poses = {'sensor_kit_base_link': np.eye(4)}
    edges = [(p, c, v) for p, children in tree.items() for c, v in children.items()]
    assert len({c for _, c, _ in edges}) == len(edges)
    while edges:
        remaining = []
        for parent, child, value in edges:
            if parent not in poses:
                remaining.append((parent, child, value))
                continue
            relative = np.eye(4)
            relative[:3, :3] = Rotation.from_euler('xyz', [value[k] for k in ('roll', 'pitch', 'yaw')]).as_matrix()
            relative[:3, 3] = [value[k] for k in ('x', 'y', 'z')]
            poses[child] = poses[parent] @ relative
        assert len(remaining) < len(edges), 'cycle or missing TF parent'
        edges = remaining
    for frame, item in result['transforms'].items():
        expected = np.asarray(item['matrix_parent_from_sensor'])
        np.testing.assert_allclose(poses[frame], expected, atol=1e-9)
        np.testing.assert_allclose(Rotation.from_euler('xyz', item['rpy_deg'], degrees=True).as_matrix(), expected[:3, :3], atol=1e-9)
        np.testing.assert_allclose(Rotation.from_quat(item['quaternion_xyzw']).as_matrix(), expected[:3, :3], atol=1e-9)
    integrity = json.loads((RESULT / 'review_integrity.json').read_text())
    assert integrity['passed_sensor_count'] == 13 and integrity['candidate_sensor_count'] == 0
