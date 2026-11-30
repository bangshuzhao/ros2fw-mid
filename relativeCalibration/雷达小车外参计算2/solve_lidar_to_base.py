#!/usr/bin/env python3
"""Offline stationary lidar-to-base calibration from three labeled plane ROIs."""
import argparse
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml


@dataclass
class Plane:
    normal: np.ndarray
    offset: float
    points: np.ndarray
    report: dict


def mapping(value, label):
    if not isinstance(value, dict):
        raise ValueError(f'{label}: expected a mapping')
    return value


def number(value, label):
    if type(value) not in (float, int) or not np.isfinite(value):
        raise ValueError(f'{label}: enter a finite measured number')
    return float(value)


def text(value, label):
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f'{label}: enter nonempty text')
    return value.strip()


def vec3(value, label):
    if not isinstance(value, list) or len(value) != 3:
        raise ValueError(f'{label}: expected three finite numbers in XYZ order')
    return np.array([number(v, label) for v in value])


def load_cloud(path, frame):
    try:
        with np.load(path, allow_pickle=False) as archive:
            actual = archive['frame_id'].item()
            xyz = archive['xyz']
    except (KeyError, TypeError, AttributeError) as exc:
        raise ValueError(f'{path}: expected a capture_cloud.py .npz file') from exc
    if actual != frame:
        raise ValueError(f'{path}: expected raw frame {frame!r}, got {actual!r}')
    if xyz.ndim != 2 or xyz.shape[1] != 3 or xyz.dtype.kind not in 'fiu':
        raise ValueError(f'{path}: expected a numeric Nx3 XYZ array')
    return xyz[np.isfinite(xyz).all(axis=1)]


def fit_plane(xyz, lo, hi, label, threshold, min_points, min_ratio, min_spread, seed):
    if np.any(lo >= hi):
        raise ValueError(f'{label}: each roi_min_m must be less than roi_max_m')
    roi = xyz[np.all((xyz >= lo) & (xyz <= hi), axis=1)].astype(np.float64)
    if len(roi) < min_points:
        raise ValueError(f'{label}: only {len(roi)} points in ROI; check raw-frame bounds')
    rng = np.random.default_rng(seed)
    sample = roi if len(roi) <= 3000 else roi[rng.choice(len(roi), 3000, replace=False)]
    best_count, model = 0, None
    for _ in range(320):
        p, q, r = sample[rng.choice(len(sample), 3, replace=False)]
        n = np.cross(q - p, r - p)
        norm = np.linalg.norm(n)
        if norm < 1e-8:
            continue
        n /= norm
        d = -float(n @ p)
        count = np.count_nonzero(np.abs(np.einsum('ij,j->i', sample, n) + d) <= threshold)
        if count > best_count:
            model, best_count = (n, d), count
    if model is None:
        raise ValueError(f'{label}: no plane found (points may be collinear)')
    n, d = model
    for _ in range(3):
        inliers = roi[np.abs(np.einsum('ij,j->i', roi, n) + d) <= threshold]
        if len(inliers) < min_points or len(inliers) / len(roi) < min_ratio:
            raise ValueError(f'{label}: insufficient inliers ({len(inliers)}/{len(roi)}); isolate the plane')
        center = inliers.mean(axis=0)
        centered = inliers - center
        eigenvalues, eigenvectors = np.linalg.eigh(centered.T @ centered / len(inliers))
        spread = float(np.sqrt(max(eigenvalues[1], 0.0)))
        n = eigenvectors[:, 0]
        d = -float(n @ center)
    if spread < min_spread:
        raise ValueError(f'{label}: returns too narrow ({spread:.3f} m minor RMS span); need a 2D patch')
    if abs(d) <= threshold:
        raise ValueError(f'{label}: plane too close to lidar origin to orient its normal')
    if d < 0:  # Normal points towards the lidar origin (the sensor-facing half-space).
        n, d = -n, -d
    residual = inliers @ n + d
    return Plane(n, d, inliers, {
        'roi_points': len(roi), 'inliers': len(inliers),
        'inlier_ratio': float(len(inliers) / len(roi)),
        'minor_rms_span_m': spread,
        'fit_rmse_m': float(np.sqrt(np.mean(residual**2))),
        'normal_lidar': n.tolist(), 'offset_lidar_m': d,
    })


def estimate(planes, normals_base, offsets_base):
    normals_lidar = np.stack([p.normal for p in planes])
    # Rows are unit normals. In column-vector convention, n_B = R_BL @ n_L.
    # Solve the best proper rotation, rejecting reflection / wrongly oriented ROIs.
    u, singular, vh = np.linalg.svd(normals_base.T @ normals_lidar)
    if singular[-1] < 0.5 or np.linalg.det(u @ vh) < 0:
        raise ValueError('Planes are not three independent, consistently oriented directions; '
                         'check board side, capture labels and ROIs')
    rotation = u @ vh
    # Substitution into n_B·p_B+d_B=0 gives n_B·t = d_L−d_B.
    translation = np.linalg.solve(normals_base,
                                  np.array([p.offset for p in planes]) - offsets_base)
    return rotation, translation


def check_planes(planes, normals, offsets, rotation, translation, limits):
    result = {}
    for name, p, n, d in zip(('ground', 'front', 'side'), planes, normals, offsets):
        dot = float(n @ rotation @ p.normal)
        angle = float(np.degrees(np.arccos(np.clip(dot, -1, 1))))
        residual = p.points @ (rotation.T @ n) + n @ translation + d
        p95 = float(np.percentile(np.abs(residual), 95))
        if angle > limits['max_normal_error_deg'] or p95 > limits['max_plane_p95_m']:
            raise ValueError(f'{name}: {angle:.2f}° normal error, {p95:.3f} m point-to-plane P95; '
                             'check placement, signed measurements and ROI')
        result[name] = {**p.report, 'normal_error_deg': angle,
                        'target_normal_base': n.tolist(), 'target_offset_m': float(d),
                        'target_abs_residual_p95_m': p95}
    return result


def pose_angles(r):
    # Fixed-axis roll/pitch/yaw: R = Rz(yaw) Ry(pitch) Rx(roll).
    c = np.hypot(r[0, 0], r[1, 0])
    p = np.arctan2(-r[2, 0], c)
    if c < 1e-10:
        return np.array([0, p, np.arctan2(-r[0, 1], r[1, 1])])
    return np.array([np.arctan2(r[2, 1], r[2, 2]), p, np.arctan2(r[1, 0], r[0, 0])])


def quaternion(rpy):
    sr, sp, sy = np.sin(rpy / 2)
    cr, cp, cy = np.cos(rpy / 2)
    return [float(v) for v in (sr*cp*cy-cr*sp*sy, cr*sp*cy+sr*cp*sy,
                               cr*cp*sy-sr*sp*cy, cr*cp*cy+sr*sp*sy)]


def read_case(path):
    config = mapping(yaml.safe_load(path.read_text(encoding='utf-8')), str(path))
    base_frame = text(config.get('base_frame'), 'base_frame')
    lidar_frame = text(config.get('lidar_frame'), 'lidar_frame')
    if base_frame == lidar_frame:
        raise ValueError('base_frame and lidar_frame must differ')
    reference = text(config.get('base_reference'), 'base_reference (document origin and axes)')
    h = number(config.get('base_origin_height_m'), 'base_origin_height_m')
    front = number(config.get('front_x_m'), 'front_x_m')
    side = number(config.get('side_y_m'), 'side_y_m')
    if h < 0 or front <= 0 or side == 0:
        raise ValueError('Expected height >= 0, front_x_m > 0 and nonzero signed side_y_m')
    # The plane-facing side contains both base and lidar origins. Front is +X;
    # side plates may be either +Y (left) or -Y (right).
    norms = np.array([[0., 0., 1.], [-1., 0., 0.], [0., -np.sign(side), 0.]])
    offsets = np.array([h, front, abs(side)])
    fit = mapping(config.get('fit', {}), 'fit')
    defaults = {'distance_threshold_m': 0.025, 'min_inlier_points': 80,
                'min_inlier_ratio': 0.55, 'min_minor_rms_span_m': 0.05,
                'max_normal_error_deg': 2., 'max_plane_p95_m': 0.05}
    opts = {k: number(fit.get(k, v), f'fit.{k}') for k, v in defaults.items()}
    if (min(opts.values()) <= 0 or not opts['min_inlier_points'].is_integer()
            or opts['min_inlier_points'] < 3 or opts['min_inlier_ratio'] > 1
            or opts['max_normal_error_deg'] >= 90):
        raise ValueError('Invalid fit limits')
    clouds = {}
    planes_config = mapping(config.get('planes'), 'planes')
    reports = {}
    planes = []
    for seed, name in enumerate(('ground', 'front', 'side')):
        item = mapping(planes_config.get(name), f'planes.{name}')
        p = (path.parent / text(item.get('cloud'), f'{name}.cloud')).resolve()
        lo = vec3(item.get('roi_min_m'), f'{name}.roi_min_m')
        hi = vec3(item.get('roi_max_m'), f'{name}.roi_max_m')
        if p not in clouds:
            clouds[p] = load_cloud(p, lidar_frame)
        planes.append(fit_plane(clouds[p], lo, hi, name, opts['distance_threshold_m'],
                                int(opts['min_inlier_points']), opts['min_inlier_ratio'],
                                opts['min_minor_rms_span_m'], seed))
        reports[name] = str(p)
    if reports['front'] == reports['side']:
        raise ValueError('Use separate captures for the two board placements')
    return (base_frame, lidar_frame, reference), planes, norms, offsets, opts, reports


def run(case_path, out, validation_path=None):
    frames, planes, normals, offsets, limits, files = read_case(case_path)
    rotation, translation = estimate(planes, normals, offsets)
    fit = check_planes(planes, normals, offsets, rotation, translation, limits)
    verification = None
    if validation_path is not None:
        vf, vp, vn, vo, vl, vfiles = read_case(validation_path)
        if vf != frames:
            raise ValueError('Validation must use the exact same frames and base_reference')
        if set(files.values()) & set(vfiles.values()):
            raise ValueError('Validation must use different capture files from fitting')
        verification = check_planes(vp, vn, vo, rotation, translation, vl)
    rpy = pose_angles(rotation)
    base, lidar, reference = frames
    tf = {'header': {'stamp': {'sec': 0, 'nanosec': 0}, 'frame_id': base},
          'child_frame_id': lidar,
          'transform': {'translation': dict(zip('xyz', translation.tolist())),
                        'rotation': dict(zip('xyzw', quaternion(rpy)))}}
    report = {'status': 'candidate_not_deployed', 'base_reference': reference,
              'convention': 'p_base = R_base_lidar @ p_lidar + t_base_lidar',
              'xyz_m': translation.tolist(), 'rpy_rad': rpy.tolist(),
              'rpy_deg': np.degrees(rpy).tolist(), 'rotation_matrix': rotation.tolist(),
              'fit_limits': limits, 'fit_planes': fit, 'independent_validation': verification}
    out.mkdir(parents=True, exist_ok=False)
    for name, data in [('transform_candidate.yaml', tf), ('report.yaml', report)]:
        (out / name).write_text(yaml.safe_dump(data, sort_keys=False, allow_unicode=True), encoding='utf-8')
    print(f'Candidate {lidar} -> {base}: XYZ (m) {translation.round(5).tolist()}, '
          f'RPY (deg) {np.degrees(rpy).round(3).tolist()}')
    print(f'{"Independent re-capture passed configured checks." if verification else "No independent validation supplied."} Saved to {out}; no TF published.')
    return tf, report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('case', type=Path)
    parser.add_argument('--out', type=Path, required=True, help='new output directory')
    parser.add_argument('--validation', type=Path, help='independent captures and measured plane offsets')
    args = parser.parse_args()
    try:
        run(args.case, args.out, args.validation)
    except (OSError, ValueError, yaml.YAMLError, np.linalg.LinAlgError) as exc:
        parser.exit(1, f'Calibration failed: {exc}\n')


if __name__ == '__main__':
    main()
