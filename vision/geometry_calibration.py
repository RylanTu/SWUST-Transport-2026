"""Fit the measured image response to the two PID translation arguments.

CSV columns: dx_mm,dy_mm,before_u,before_v,after_u,after_v.
Track the SAME fixed target before/after each measured translation.
This tool never sends movement commands or changes production calibration.
"""
import argparse
import csv
import json
from pathlib import Path
import numpy as np


def fit_motion(samples, target_uv, camera_profile):
    rows = np.asarray(samples, dtype=float)
    target = np.asarray(target_uv, dtype=float)
    if rows.ndim != 2 or rows.shape[1] != 6 or len(rows) < 6:
        raise ValueError('Need at least six measured translations with six columns')
    if target.shape != (2,) or not np.isfinite(rows).all() or not np.isfinite(target).all():
        raise ValueError('Measurements must be finite')
    if not camera_profile.strip():
        raise ValueError('A fixed camera profile is required')
    commands = rows[:, :2]
    if np.linalg.matrix_rank(commands) != 2:
        raise ValueError('Both motion axes must be measured independently')
    # Require positive and negative measurements on each axis to expose backlash.
    if any(not (np.any(commands[:, i] > 0) and np.any(commands[:, i] < 0)) for i in range(2)):
        raise ValueError('Measure both directions of each motion axis')
    shifts = rows[:, 4:6] - rows[:, 2:4]
    coefficient, _, _, _ = np.linalg.lstsq(commands, shifts, rcond=None)
    jacobian = coefficient.T
    if np.linalg.matrix_rank(jacobian) != 2 or np.linalg.cond(jacobian) > 15:
        raise ValueError('Image response is degenerate or poorly conditioned')
    errors = np.linalg.norm(shifts - commands @ coefficient, axis=1)
    rms = float(np.sqrt(np.mean(errors**2)))
    # Leave-one-out prediction: a fit must predict samples it did not use.
    held_out = []
    for index in range(len(rows)):
        keep = np.arange(len(rows)) != index
        if np.linalg.matrix_rank(commands[keep]) != 2:
            raise ValueError('Need redundant independent measurements')
        fit, _, _, _ = np.linalg.lstsq(commands[keep], shifts[keep], rcond=None)
        held_out.append(float(np.linalg.norm(commands[index] @ fit - shifts[index])))
    if rms > 2 or max(held_out) > 5:
        raise ValueError('Inconsistent measurements: check target identity, motion and camera pose')
    return dict(version=1, camera_profile=camera_profile,
                target_uv=target.tolist(), sample_count=len(rows),
                pixels_per_command_mm=jacobian.tolist(),
                command_mm_per_pixel=np.linalg.inv(jacobian).tolist(),
                fit_rms_pixels=rms, held_out_max_pixels=max(held_out),
                status='measured_fit_pending_physical_validation')


def correction(calibration, observed_uv, camera_profile):
    if calibration['camera_profile'] != camera_profile:
        raise ValueError('Camera profile differs from the calibrated profile')
    observed = np.asarray(observed_uv, dtype=float)
    if observed.shape != (2,) or not np.isfinite(observed).all():
        raise ValueError('Invalid observed image coordinates')
    return np.asarray(calibration['command_mm_per_pixel']) @ (
        np.asarray(calibration['target_uv']) - observed)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('samples', type=Path)
    parser.add_argument('--target', type=float, nargs=2, required=True,
                        metavar=('U', 'V'), help='Measured claw contact point in image coordinates')
    parser.add_argument('--camera-profile', required=True,
                        help='Sensor mode, resolution, crop, arm pose and target height')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    fields = ('dx_mm', 'dy_mm', 'before_u', 'before_v', 'after_u', 'after_v')
    with args.samples.open(encoding='utf-8-sig', newline='') as stream:
        rows = [[float(row[key]) for key in fields] for row in csv.DictReader(stream)]
    fitted = fit_motion(rows, args.target, args.camera_profile)
    args.output.write_text(json.dumps(fitted, indent=2) + '\n', encoding='utf-8')
    print(json.dumps(fitted, indent=2))


if __name__ == '__main__':
    main()
