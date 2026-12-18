#!/usr/bin/env python3
"""Independent FK of the user's Delta_Forward_Kinematics.m + CSV cross-check.
Coordinates: MATLAB XYZ mm. Angles: MATLAB degrees.
"""
import argparse
import csv
import math
import os
from pathlib import Path


def forward_kinematics(t1, t2, t3):
    wb, up, upper, lower, h = 94.0, 37.5, 180.28, 382.0, 32.0
    a, b, c = [math.radians(float(v)) for v in (t1, t2, t3)]
    rt3 = math.sqrt(3.0)
    centers = [
        (0.0, -wb - upper * math.cos(a) + up, h + upper * math.sin(a)),
        (rt3 / 2 * (wb + upper * math.cos(b)) - rt3 * up / 2,
         (wb + upper * math.cos(b)) / 2 - up / 2, h + upper * math.sin(b)),
        (-rt3 / 2 * (wb + upper * math.cos(c)) + rt3 * up / 2,
         (wb + upper * math.cos(c)) / 2 - up / 2, h + upper * math.sin(c)),
    ]
    (x1, y1, z1), (x2, y2, z2), (x3, y3, z3) = centers
    a1, b1, c1 = 2 * (x1 - x2), 2 * (y1 - y2), 2 * (z1 - z2)
    a2, b2, c2 = 2 * (x1 - x3), 2 * (y1 - y3), 2 * (z1 - z3)
    d1 = x1*x1 + y1*y1 + z1*z1 - x2*x2 - y2*y2 - z2*z2
    d2 = x1*x1 + y1*y1 + z1*z1 - x3*x3 - y3*y3 - z3*z3
    determinant = a1*b2 - a2*b1
    if abs(determinant) < 1e-12:
        raise ValueError('FK singularity')
    f1 = (d1*b2 - d2*b1) / determinant
    f2 = -(c1*b2 - c2*b1) / determinant
    f3 = (a1*d2 - a2*d1) / determinant
    f4 = -(a1*c2 - a2*c1) / determinant
    aq = f2*f2 + f4*f4 + 1.0
    bq = 2*f2*(f1-x1) + 2*f4*(f3-y1) - 2*z1
    cq = (f1-x1)**2 + (f3-y1)**2 + z1*z1 - lower*lower
    disc = bq*bq - 4*aq*cq
    if disc < -1e-8:
        raise ValueError('FK no real solution')
    s = math.sqrt(max(0.0, disc))
    zp = (-bq + s) / (2*aq)
    zm = (-bq - s) / (2*aq)
    # Same lower branch as Delta_Forward_Kinematics.m
    z = min(zp, zm) if zp < 0 and zm < 0 else (zp if zp < 0 else zm)
    return (f1 + f2*z, f3 + f4*z, z)


def verify_file(path, tolerance=0.05, print_rows=True):
    if not math.isfinite(tolerance) or tolerance <= 0:
        raise ValueError('Tolerance must be > 0')
    path = Path(path).expanduser()
    max_error = 0.0
    count = 0
    last_t = -math.inf
    seen_draw = False
    with path.open(newline='', encoding='utf-8-sig') as f:
        reader = csv.DictReader(f)
        required = ('phase', 't_s', 'x_mm', 'y_mm', 'z_mm',
                    'theta1_matlab_deg', 'theta2_matlab_deg', 'theta3_matlab_deg',
                    'theta1_urdf_deg', 'theta2_urdf_deg', 'theta3_urdf_deg')
        if not reader.fieldnames or any(k not in reader.fieldnames for k in required):
            raise ValueError('CSV header is incomplete (use delta_ik_generate.py)')
        for row in reader:
            count += 1
            phase = row['phase']
            if phase not in ('approach', 'draw'):
                raise ValueError(f'Row {count}: invalid phase')
            if phase == 'draw':
                seen_draw = True
            elif seen_draw:
                raise ValueError('Approach must precede draw')
            t = float(row['t_s'])
            xyz = tuple(float(row[k]) for k in ('x_mm', 'y_mm', 'z_mm'))
            theta = tuple(float(row[f'theta{i}_matlab_deg']) for i in (1, 2, 3))
            urdf = tuple(float(row[f'theta{i}_urdf_deg']) for i in (1, 2, 3))
            if not all(math.isfinite(v) for v in (t, *xyz, *theta, *urdf)):
                raise ValueError(f'Row {count}: non-finite data')
            if t <= last_t and count > 1:
                raise ValueError(f'Row {count}: time is not increasing')
            last_t = t
            for i, (a, b) in enumerate(zip(theta, urdf), 1):
                if abs(a + b) > 0.0001:
                    raise ValueError(f'Row {count}: URDF/MATLAB sign mismatch on joint {i}')
                if not (-45.0 - 1e-5 <= a <= 30.0 + 1e-5):
                    raise ValueError(f'Row {count}: MATLAB joint {i} outside [-45,30]')
            calculated = forward_kinematics(*theta)
            error = math.dist(calculated, xyz)
            if error > tolerance:
                raise ValueError(
                    f'Row {count}: FK mismatch {error:.6f} mm at {xyz}; FK={calculated}')
            max_error = max(max_error, error)
            if print_rows:
                print(
                    f'{count:04d} {phase:8s} XYZ={xyz}  '
                    f'FK={tuple(round(q, 4) for q in calculated)}  err={error:.6f} mm')
    if count < 2 or not seen_draw:
        raise ValueError('CSV must contain at least 2 points and one draw phase')
    print(f'FK PASS: {count} points, max XYZ error = {max_error:.7f} mm (tolerance {tolerance} mm)')
    return count, max_error


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('csv', nargs='?', default=str(Path(os.environ.get('DELTA_WS', str(
        Path(__file__).resolve().parents[1]))) / 'data/generated/latest_trajectory.csv'))
    p.add_argument('--tolerance', type=float, default=0.05)
    p.add_argument('--brief', action='store_true')
    args = p.parse_args()
    try:
        verify_file(args.csv, args.tolerance, not args.brief)
    except (ValueError, OSError) as exc:
        p.exit(1, f'FK FAILED: {exc}\n')


if __name__ == '__main__':
    main()
