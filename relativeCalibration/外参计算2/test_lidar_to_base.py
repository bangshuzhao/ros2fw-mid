import importlib.util
from pathlib import Path
import sys

import numpy as np
import pytest
import yaml

MODULE_PATH = Path(__file__).resolve().parents[1] / 'solve_lidar_to_base.py'
SPEC = importlib.util.spec_from_file_location('lidar_base_solver', MODULE_PATH)
solver = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = solver
SPEC.loader.exec_module(solver)


def rotation(roll, pitch, yaw):
    a, b, c = np.cos([roll, pitch, yaw])
    u, v, w = np.sin([roll, pitch, yaw])
    return (np.array([[c, -w, 0], [w, c, 0], [0, 0, 1]])
            @ np.array([[b, 0, v], [0, 1, 0], [-v, 0, b]])
            @ np.array([[1, 0, 0], [0, a, -u], [0, u, a]]))


def make_case(folder, R, t, side=1.2, front=1.6, seed=13, frame='laser_link'):
    folder.mkdir()
    rng = np.random.default_rng(seed)
    data = {'base_frame': 'base_link', 'lidar_frame': 'laser_link', 'base_reference': 'test axle origin',
            'base_origin_height_m': .12, 'front_x_m': front, 'side_y_m': side, 'planes': {}}
    for name, dim, value in [('ground', 2, -.12), ('front', 0, front), ('side', 1, side)]:
        p = rng.uniform(-.55, .55, (700, 3))
        p[:, dim] = value
        p += rng.normal(0, .002, p.shape)
        p = (p - t) @ R
        lo, hi = p.min(axis=0) - .025, p.max(axis=0) + .025
        xyz = np.concatenate([p, rng.uniform(lo, hi, (140, 3))])
        name_file = f'{name}.npz'
        np.savez_compressed(folder / name_file, frame_id=frame, xyz=xyz)
        data['planes'][name] = {'cloud': name_file, 'roi_min_m': lo.tolist(), 'roi_max_m': hi.tolist()}
    path = folder / 'case.yaml'
    path.write_text(yaml.safe_dump(data))
    return path


@pytest.mark.parametrize('side,yaw', [(1.2, 1.57), (-1.2, -2.83)])
def test_recovers_transform_and_direction(tmp_path, side, yaw):
    rpy = np.array([.04, -.08, yaw])
    R = rotation(*rpy)
    t = np.array([.043, -.026, .751])
    case = make_case(tmp_path / 'fit', R, t, side=side)
    val = make_case(tmp_path / 'val', R, t, side=-side, front=2.2, seed=333)
    tf, report = solver.run(case, tmp_path / 'output', val)
    assert report['independent_validation'] is not None
    assert report['status'] == 'candidate_not_deployed'
    assert tf['header']['frame_id'] == 'base_link'
    assert tf['child_frame_id'] == 'laser_link'
    np.testing.assert_allclose(list(tf['transform']['translation'].values()), t, atol=.006)
    np.testing.assert_allclose(report['rotation_matrix'], R, atol=.004)
    np.testing.assert_allclose(report['rpy_rad'], rpy, atol=.004)
    q = np.array(list(tf['transform']['rotation'].values()))
    np.testing.assert_allclose(q, solver.quaternion(rpy), atol=.002)
    assert (tmp_path / 'output/transform_candidate.yaml').is_file()


def test_rejects_mismatched_signed_side(tmp_path):
    case = make_case(tmp_path / 'fit', np.eye(3), [.04, -.03, .7])
    data = yaml.safe_load(case.read_text())
    data['side_y_m'] *= -1
    case.write_text(yaml.safe_dump(data))
    with pytest.raises(ValueError, match='consistently oriented'):
        solver.run(case, tmp_path / 'output')
    assert not (tmp_path / 'output').exists()


def test_rejects_wrong_cloud_frame(tmp_path):
    case = make_case(tmp_path / 'fit', np.eye(3), [.04, -.03, .7], frame='map')
    with pytest.raises(ValueError, match='expected raw frame'):
        solver.run(case, tmp_path / 'output')


def test_rejects_narrow_ransac_patch():
    rng = np.random.default_rng(13)
    line = np.column_stack([rng.uniform(-1, 1, 500), rng.normal(0, .001, 500), np.ones(500)])
    with pytest.raises(ValueError, match='too narrow'):
        solver.fit_plane(line, [-2, -2, 0], [2, 2, 2], 'side', .03, 80, .55, .05, 1)


def test_rejects_validation_translation_disagreement(tmp_path):
    t = [.04, -.03, .7]
    case = make_case(tmp_path / 'fit', np.eye(3), t)
    val = make_case(tmp_path / 'val', np.eye(3), [.24, -.03, .7])
    with pytest.raises(ValueError, match='point-to-plane P95'):
        solver.run(case, tmp_path / 'output', val)
    assert not (tmp_path / 'output').exists()


def test_rejects_reusing_capture_for_validation(tmp_path):
    case = make_case(tmp_path / 'fit', np.eye(3), [.04, -.03, .7])
    with pytest.raises(ValueError, match='different capture files'):
        solver.run(case, tmp_path / 'output', case)


def test_template_has_no_default_measurement(tmp_path):
    template = MODULE_PATH.with_name('lidar_to_base.template.yaml')
    with pytest.raises(ValueError, match='base_frame'):
        solver.run(template, tmp_path / 'output')
