import importlib.util
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
LAUNCH = ROOT / 'src/fw_mid_bringup/launch/sensor_extrinsics.launch.py'
spec = importlib.util.spec_from_file_location('mounting', LAUNCH)
mounting = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mounting)


def write_config(tmp_path, data):
    path = tmp_path / 'test.yaml'
    path.write_text(yaml.safe_dump(data))
    return path


def poses():
    return {frame: {'xyz': [0.2, -0.1, 0.7], 'rpy': [0, 0, 1.5708]}
            for frame in ('laser_link', 'imu_link', 'camera_link')}


def test_three_sensor_mounts(tmp_path):
    status, result = mounting._load_extrinsics(write_config(tmp_path, poses()))
    assert status == 'measured'
    assert [item[0] for item in result] == list(mounting.SENSOR_FRAMES)
    assert result[2][1] == ['0.2', '-0.1', '0.7']


def test_legacy_two_sensor_file(tmp_path):
    data = poses()
    del data['camera_link']
    assert len(mounting._load_extrinsics(write_config(tmp_path, data))[1]) == 2


@pytest.mark.parametrize('value', [None, True, float('nan'), float('inf'), '0.1'])
def test_bad_numeric_values_rejected(tmp_path, value):
    data = poses()
    data['camera_link']['rpy'][0] = value
    with pytest.raises(ValueError, match='finite measured numbers'):
        mounting._load_extrinsics(write_config(tmp_path, data))


def test_photo_profile_requires_explicit_opt_in():
    path = ROOT / 'src/fw_mid_bringup/config/sensor_extrinsics.photo_initial.yaml'
    with pytest.raises(ValueError, match='NOT calibrated'):
        mounting._load_extrinsics(path)
    assert mounting._load_extrinsics(path, True)[0] == 'photo_initial'


def test_strict_template_stays_unconfigured():
    with pytest.raises(ValueError, match='no nulls'):
        mounting._load_extrinsics(ROOT / 'src/fw_mid_bringup/config/sensor_extrinsics.yaml')


@pytest.mark.parametrize('data', [None, [], {}, {'laser_link': {}},
                                  {**poses(), 'map': {}},
                                  {**poses(), 'calibration': {'status': 'bogus'}}])
def test_invalid_structure(tmp_path, data):
    with pytest.raises(ValueError):
        mounting._load_extrinsics(write_config(tmp_path, data))


def test_run01_preview_requires_opt_in_and_only_loads_lidar():
    path = ROOT / 'src/fw_mid_bringup/config/sensor_extrinsics.lidar_run01_preview.yaml'
    with pytest.raises(ValueError, match='NOT calibrated'):
        mounting._load_extrinsics(path)
    status, result = mounting._load_extrinsics(path, True)
    assert status == 'lidar_run01_preview'
    assert [pose[0] for pose in result] == ['laser_link']
