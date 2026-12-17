#!/usr/bin/env python3
"""Convert a Kalibr camera-IMU calibration (<bag>-camchain-imucam.yaml) into a Basalt calibration JSON
(state_estimation/config/<camera>_calib_<car>.json, loaded by vio_composed.launch.py), with sanity checks.

  python3 state_estimation/calibration/kalibr_to_basalt.py --check [<bag>] [--camera d436]
  python3 state_estimation/calibration/kalibr_to_basalt.py [<bag>] [--camera d436] [--car NUC6] [--force]

<bag> is the bag name (calib_1209_1645), bags/<name>, bags/<name>_kalibr or the Kalibr yaml itself; without it
the newest calibration in bags/ is used. The script picks <name>-camchain.yaml with --check, else
<name>-camchain-imucam.yaml.

--check runs only the camera checks on the result of kalibr_calibrate_cameras and writes nothing: run it before the
long camera-IMU step, a bad camera calibration (wrong tagSize, poor coverage) makes that step worthless.

What is converted:
  T_imu_cam           inverse of Kalibr's T_cam_imu (Kalibr maps IMU -> camera, Basalt camera -> IMU)
  intrinsics          pinhole-radtan -> pinhole-radtan8 (same model, k3..k6 = 0), pinhole-equidistant -> kb4
  cam_time_offset_ns  Kalibr timeshift_cam_imu (t_imu = t_cam + shift)
  IMU noise           fixed BASALT_IMU_NOISE (tuned on bags, independent of the camera calibration)
  calib_*_bias        zeros: Basalt's IMU intrinsics are per unit, a value of another camera would be wrong
Refuses to overwrite an existing file or to write after a failed check unless --force.
"""
import argparse
import json
import os
import re
import sys
from pathlib import Path

import numpy as np
import yaml

REPO = Path(__file__).resolve().parents[2]
BASELINE_M = {'d435': 0.050, 'd436': 0.050, 'd455': 0.095}   # nominal stereo baselines, RealSense D400 datasheet
BASELINE_TOL_M = 0.005
MAX_IMU_OFFSET_M = 0.10        # the IMU is inside the camera housing
MAX_IMU_ROT_DEG = 5.0          # imu topic is in camera_imu_optical_frame, aligned with the infra optical frames
MAX_STEREO_ROT_DEG = 1.0       # rectified streams share the orientation
MAX_TIMESHIFT_S = 0.010
MAX_FX_FY_REL = 0.01
# Basalt IMU noise values tuned on bags: x10 the datasheet level, for the vibration on the car. Independent of the camera calibration, so used for every calibration; the Kalibr imu yaml is for the handheld calibration only.
BASALT_IMU_NOISE = {'accel_noise_std': 0.07, 'gyro_noise_std': 0.005, 'accel_bias_std': 0.0012, 'gyro_bias_std': 3e-5}


def rot_to_quat(R):
    """Rotation matrix -> (qx, qy, qz, qw), qw >= 0."""
    m = R
    tr = np.trace(m)
    if tr > 0:
        s = 2.0 * np.sqrt(tr + 1.0)
        q = [(m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s, 0.25 * s]
    else:
        i = int(np.argmax(np.diag(m)))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = 2.0 * np.sqrt(1.0 + m[i, i] - m[j, j] - m[k, k])
        q = [0.0] * 4
        q[i] = 0.25 * s
        q[j] = (m[j, i] + m[i, j]) / s
        q[k] = (m[k, i] + m[i, k]) / s
        q[3] = (m[k, j] - m[j, k]) / s
    q = np.array(q) / np.linalg.norm(q)
    return q if q[3] >= 0 else -q


def rot_angle_deg(R):
    return np.degrees(np.arccos(np.clip((np.trace(R) - 1.0) / 2.0, -1.0, 1.0)))


def max_radtan_shift_px(intr, dist, res):
    """Largest pixel displacement of the radtan distortion along the image border."""
    fx, fy, cx, cy = intr
    k1, k2, p1, p2 = dist
    w, h = res
    u = np.concatenate([np.linspace(0, w, 50), np.linspace(0, w, 50), np.zeros(50), np.full(50, w)])
    v = np.concatenate([np.zeros(50), np.full(50, h), np.linspace(0, h, 50), np.linspace(0, h, 50)])
    x, y = (u - cx) / fx, (v - cy) / fy
    r2 = x * x + y * y
    radial = 1 + k1 * r2 + k2 * r2 * r2
    xd = x * radial + 2 * p1 * x * y + p2 * (r2 + 2 * x * x)
    yd = y * radial + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y
    return float(np.max(np.hypot(fx * (xd - x), fy * (yd - y))))


def infra_resolution(camera):
    """Infra stream resolution set in stack_master/config/camera/<camera>_config.yaml, None if not pinned."""
    path = REPO / 'stack_master/config/camera' / f'{camera}_config.yaml'
    params = yaml.safe_load(path.read_text())['camera']['camera']['ros__parameters']
    profile = params.get('depth_module.infra_profile')
    if profile is None:
        return None, path
    w, h, _ = (int(v) for v in str(profile).split('x'))
    return [w, h], path


class Checks:
    def __init__(self):
        self.failed = []

    def __call__(self, ok, msg):
        print(f"  [{'ok' if ok else 'FAIL'}] {msg}")
        if not ok:
            self.failed.append(msg)


def convert_intrinsics(cam, name, check):
    fx, fy, cx, cy = cam['intrinsics']
    model, dist = cam.get('distortion_model', 'none'), cam.get('distortion_coeffs', [])
    if cam.get('camera_model', 'pinhole') != 'pinhole':
        sys.exit(f"{name}: camera_model {cam['camera_model']} not supported, calibrate with pinhole-radtan or pinhole-equi")
    check(abs(fx - fy) / fx < MAX_FX_FY_REL, f'{name}: fx {fx:.2f} ~ fy {fy:.2f}')
    if model == 'equidistant':
        k1, k2, k3, k4 = dist
        return {'camera_type': 'kb4', 'intrinsics': {'fx': fx, 'fy': fy, 'cx': cx, 'cy': cy,
                                                     'k1': k1, 'k2': k2, 'k3': k3, 'k4': k4}}
    if model == 'radtan':
        # Basalt's pinhole-radtan8 is OpenCV's rational model; with k3..k6 = 0 it is exactly Kalibr's radtan.
        # rpmax -1: Basalt computes the radius in which the distortion is invertible when it loads the file.
        k1, k2, p1, p2 = dist
        shift = max_radtan_shift_px(cam['intrinsics'], dist, cam['resolution'])
        print(f'  [info] {name}: radtan distortion moves the image border by up to {shift:.2f} px')
        return {'camera_type': 'pinhole-radtan8', 'intrinsics': {
            'fx': fx, 'fy': fy, 'cx': cx, 'cy': cy, 'k1': k1, 'k2': k2, 'p1': p1, 'p2': p2,
            'k3': 0.0, 'k4': 0.0, 'k5': 0.0, 'k6': 0.0, 'rpmax': -1.0}}
    if model != 'none':
        sys.exit(f'{name}: distortion_model {model} not supported')
    return {'camera_type': 'pinhole', 'intrinsics': {'fx': fx, 'fy': fy, 'cx': cx, 'cy': cy}}


def camera_checks(cams, T_c0_c1, camera, check):
    """Checks that only need the stereo calibration; returns the Basalt intrinsics."""
    baseline = np.linalg.norm(T_c0_c1[:3, 3])
    check(abs(baseline - BASELINE_M[camera]) < BASELINE_TOL_M,
          f'stereo baseline {1000 * baseline:.2f} mm (nominal {1000 * BASELINE_M[camera]:.0f} mm for {camera}, '
          f'a scaled baseline means a wrong tagSize)')
    check(rot_angle_deg(T_c0_c1[:3, :3]) < MAX_STEREO_ROT_DEG,
          f'stereo rotation {rot_angle_deg(T_c0_c1[:3, :3]):.2f} deg (< {MAX_STEREO_ROT_DEG} deg for rectified streams)')
    check(cams[0]['resolution'] == cams[1]['resolution'], f"resolutions {cams[0]['resolution']}, {cams[1]['resolution']} match")
    res, cfg = infra_resolution(camera)
    if res is None:
        check(False, f'{cfg.relative_to(REPO)} does not set depth_module.infra_profile, the driver default is used '
                     f'and the resolution cannot be verified')
    else:
        check(cams[0]['resolution'] == res,
              f"resolution {cams[0]['resolution']} matches the infra_profile {res} of {cfg.relative_to(REPO)}")
    return [convert_intrinsics(c, f'cam{i}', check) for i, c in enumerate(cams)]


def print_reprojection(results):
    if results.exists():
        print(f'from {results.name} (Kalibr prints mean +- std per axis; want std < ~0.3 px):')
        for line in results.read_text().splitlines():
            if re.search(r'reprojection error', line, re.I):
                print('  ' + line.strip())


def summarize(calib):
    """Key numbers of a Basalt calib JSON, for the old/new comparison."""
    v = calib['value0']
    t = [np.array([p['px'], p['py'], p['pz']]) for p in v['T_imu_cam']]
    i0 = v['intrinsics'][0]['intrinsics']
    return {
        'resolution': 'x'.join(str(r) for r in v['resolution'][0]),
        'camera_type': v['intrinsics'][0]['camera_type'],
        'fx cam0': f"{i0['fx']:.2f}",
        'cx, cy cam0': f"{i0['cx']:.1f}, {i0['cy']:.1f}",
        'baseline [mm]': f'{1000 * np.linalg.norm(t[1] - t[0]):.2f}',
        'p_imu_cam0 [mm]': ', '.join(f'{1000 * x:.1f}' for x in t[0]),
        'cam_time_offset [ms]': f"{v['cam_time_offset_ns'] / 1e6:.3f}",
        'accel/gyro noise': f"{v['accel_noise_std'][0]:.3g} / {v['gyro_noise_std'][0]:.3g}",
    }


def find_camchain(bag, suffix):
    """Kalibr result <name><suffix> of a bag given by name, folder or the yaml itself; newest in bags/ if None."""
    if bag is None:
        found = sorted((REPO / 'bags').glob(f'*_kalibr/*{suffix}'), key=lambda f: f.stat().st_mtime)
        found = [f for f in found if f.name == f.parent.name[:-len('_kalibr')] + suffix]
        if not found:
            sys.exit(f'no bags/*_kalibr/<name>{suffix} found, run Kalibr first')
        print(f'using the newest calibration {found[-1].relative_to(REPO)}')
        return found[-1]
    path = Path(bag)
    if path.is_file():
        return path
    name = path.name.removesuffix('_kalibr')
    for folder in (path.parent / f'{name}_kalibr', REPO / 'bags' / f'{name}_kalibr'):
        if (folder / f'{name}{suffix}').exists():
            return folder / f'{name}{suffix}'
    sys.exit(f'no {name}{suffix} in bags/{name}_kalibr/, has the Kalibr step run?')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag', nargs='?', help='bag name, bags/<name>[_kalibr] or Kalibr yaml (default: newest in bags/)')
    ap.add_argument('--check', action='store_true', help='only check a camera calibration, write nothing')
    ap.add_argument('--camera', default=os.environ.get('CAMERA_MODEL', 'd436'), choices=sorted(BASELINE_M),
                    help='camera model (default: $CAMERA_MODEL, else d436)')
    ap.add_argument('--car', default=os.environ.get('RACECAR_VERSION'), help='NUCx (default: $RACECAR_VERSION)')
    ap.add_argument('--imu', type=Path, default=REPO / 'state_estimation/calibration/imu/realsense_d4xx.yaml',
                    help='Kalibr imu yaml used for the calibration (for the IMU update rate)')
    ap.add_argument('-o', '--output', type=Path, help='default: state_estimation/config/<camera>_calib_<car>.json')
    ap.add_argument('--force', action='store_true', help='overwrite the output and write despite failed checks')
    args = ap.parse_args()
    args.camchain = find_camchain(args.bag, '-camchain.yaml' if args.check else '-camchain-imucam.yaml')

    if args.check:
        chain = yaml.safe_load(args.camchain.read_text())
        cams = [chain[k] for k in sorted(chain) if k.startswith('cam')]
        if len(cams) != 2 or 'T_cn_cnm1' not in cams[1]:
            sys.exit(f'{args.camchain}: expected cam0 and cam1 with T_cn_cnm1, is this a camchain.yaml?')
        print(f'camera checks ({args.camchain}):')
        check = Checks()
        camera_checks(cams, np.linalg.inv(np.array(cams[1]['T_cn_cnm1'])), args.camera, check)
        print_reprojection(args.camchain.with_name(args.camchain.name.replace('-camchain.yaml', '-results-cam.txt')))
        if check.failed:
            sys.exit(f'\n{len(check.failed)} check(s) failed: fix the camera calibration before the camera-IMU step')
        print('\ncamera calibration ok, go on with the camera-IMU step')
        return

    if args.output is None:
        if not args.car or args.car == 'SIM':
            ap.error('--car NUCx is required (RACECAR_VERSION is unset or SIM)')
        args.output = REPO / 'state_estimation/config' / f'{args.camera}_calib_{args.car}.json'
    old = json.loads(args.output.read_text()) if args.output.exists() else None

    chain = yaml.safe_load(args.camchain.read_text())
    imu = yaml.safe_load(args.imu.read_text())
    cams = [chain[k] for k in sorted(chain) if k.startswith('cam')]
    if len(cams) != 2 or any('T_cam_imu' not in c for c in cams):
        sys.exit(f'{args.camchain}: expected cam0 and cam1 with T_cam_imu, is this a camchain-imucam.yaml?')

    print(f'checks ({args.camchain}):')
    check = Checks()
    T_imu_cam = [np.linalg.inv(np.array(c['T_cam_imu'])) for c in cams]
    for i, T in enumerate(T_imu_cam):
        check(np.linalg.norm(T[:3, 3]) < MAX_IMU_OFFSET_M,
              f'cam{i}: IMU offset {1000 * np.linalg.norm(T[:3, 3]):.1f} mm (< {1000 * MAX_IMU_OFFSET_M:.0f} mm)')
        check(rot_angle_deg(T[:3, :3]) < MAX_IMU_ROT_DEG,
              f'cam{i}: IMU rotation {rot_angle_deg(T[:3, :3]):.2f} deg (< {MAX_IMU_ROT_DEG} deg)')
    T_c0_c1 = np.linalg.inv(T_imu_cam[0]) @ T_imu_cam[1]
    intrinsics = camera_checks(cams, T_c0_c1, args.camera, check)
    shift = float(cams[0].get('timeshift_cam_imu', 0.0))
    check(abs(shift) < MAX_TIMESHIFT_S, f'cam-IMU time shift {1000 * shift:.2f} ms (< {1000 * MAX_TIMESHIFT_S:.0f} ms)')

    print_reprojection(args.camchain.with_name(args.camchain.name.replace('-camchain-imucam.yaml', '-results-imucam.txt')))

    noise_vals = {k: [v] * 3 for k, v in BASALT_IMU_NOISE.items()}

    def pose(T):
        q = rot_to_quat(T[:3, :3])
        return {'px': T[0, 3], 'py': T[1, 3], 'pz': T[2, 3], 'qx': q[0], 'qy': q[1], 'qz': q[2], 'qw': q[3]}

    new = {'value0': {
        'T_imu_cam': [pose(T) for T in T_imu_cam],
        'intrinsics': intrinsics,
        'resolution': [c['resolution'] for c in cams],
        'calib_accel_bias': [0.0] * 9,
        'calib_gyro_bias': [0.0] * 12,
        'imu_update_rate': float(imu['update_rate']),
        **noise_vals,
        'cam_time_offset_ns': int(round(shift * 1e9)),
        'vignette': [],
    }}
    new = json.loads(json.dumps(new, default=float))   # numpy -> python floats

    rows = summarize(new)
    old_rows = summarize(old) if old else {}
    print(f"\n{'':22}{'old' if old else '':>24}{'new':>24}")
    for k, v in rows.items():
        print(f'{k:22}{old_rows.get(k, ""):>24}{v:>24}')

    if check.failed and not args.force:
        sys.exit(f'\n{len(check.failed)} check(s) failed, nothing written (--force to write anyway)')
    if old and not args.force:
        sys.exit(f'\n{args.output} exists, nothing written (--force to overwrite)')
    args.output.write_text(json.dumps(new, indent=4) + '\n')
    print(f'\nwrote {args.output}')
    if args.output.parent == REPO / 'state_estimation/config':
        print(f'used when CAMERA_MODEL={args.camera} and RACECAR_VERSION={args.car}; rebuild state_estimation to install it')


if __name__ == '__main__':
    main()
