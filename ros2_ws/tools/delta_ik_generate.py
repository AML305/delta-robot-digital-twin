#!/usr/bin/env python3
"""Keyboard/CLI shape -> sampled MATLAB XYZ -> MATLAB IK -> CSV, WITHOUT ROS.
Models the user's Delta_Inverse_Kinematics(2).m with joint limits [-45,+30] deg.
Approach from zero-angle home is included; shape trace is marked 'draw'.
"""
import argparse
import bisect
import csv
import math
import os
from pathlib import Path

from delta_fk_verify import forward_kinematics

DEFAULT_OUT = Path(os.environ.get('DELTA_WS', str(
    Path(__file__).resolve().parents[1]))) / 'data/generated/latest_trajectory.csv'
JOINT_MIN, JOINT_MAX = -45.0, 30.0


def _arm_angle(x, y, z):
    wb, up, upper, lower, zb = 94.0, 37.5, 180.28, 382.0, 32.0
    if abs(x) > lower:
        raise ValueError('outside lower-arm transverse reach')
    r = math.sqrt(max(0., lower * lower - x*x))
    yb, yp = -wb, y - up
    dy, dz = yp - yb, z - zb
    d = math.hypot(dy, dz)
    if d < 1e-6 or d > upper+r or d < abs(upper-r):
        raise ValueError('no IK circle intersection')
    a = (upper*upper-r*r+d*d)/(2*d)
    h2 = upper*upper-a*a
    if h2 < -1e-7:
        raise ValueError('IK negative chord')
    h = math.sqrt(max(0., h2))
    yc, zc = yb+a*dy/d, zb+a*dz/d
    candidates = ((yc+h*dz/d, zc-h*dy/d), (yc-h*dz/d, zc+h*dy/d))
    for ya, za in candidates:
        if ya < yb:
            return math.degrees(math.asin(max(-1., min(1., (za-zb)/upper))))
    raise ValueError('no IK solution in MATLAB yA < yB elbow branch')


def inverse_kinematics(x, y, z):
    rt = math.sqrt(3.) / 2
    return (
        _arm_angle(x, y, z),
        _arm_angle(-0.5*x+rt*y, -rt*x-0.5*y, z),
        _arm_angle(-0.5*x-rt*y, rt*x-0.5*y, z),
    )


def shape_vertices(shape, size, z, cx, cy, circle_segments):
    if shape == 'square':
        a = size / 2
        xy = [(-a, -a), (a, -a), (a, a), (-a, a), (-a, -a)]
    elif shape == 'triangle':
        r = size / math.sqrt(3.)
        xy = [(0, r), (-size/2, -r/2), (size/2, -r/2), (0, r)]
    elif shape == 'circle':
        xy = [(size*math.cos(2*math.pi*i/circle_segments),
               size*math.sin(2*math.pi*i/circle_segments))
              for i in range(circle_segments+1)]
    else:
        raise ValueError('invalid shape')
    return [(cx+x, cy+y, z) for x, y in xy]


def profile(distance, speed, accel):
    ta = speed/accel
    da = accel*ta*ta/2
    if 2*da >= distance:
        ta, da, flat, peak = math.sqrt(distance/accel), distance/2, 0., math.sqrt(distance*accel)
    else:
        flat, peak = (distance-2*da)/speed, speed
    return ta, da, flat, peak, 2*ta+flat


def polyline_samples(points, speed, accel, rate, step):
    seg = [math.dist(a, b) for a, b in zip(points, points[1:])]
    if any(s <= 1e-8 for s in seg):
        raise ValueError('two consecutive points are identical')
    cum = [0.]
    for length in seg:
        cum.append(cum[-1]+length)
    total_length = cum[-1]
    ta, da, flat, peak, total_time = profile(total_length, speed, accel)
    count = max(1, math.ceil(total_time*rate), math.ceil(total_time*speed/step))
    if count > 30000:
        raise ValueError('too many samples: reduce rate or increase step')
    for i in range(1, count+1):
        t = i*total_time/count
        if t < ta:
            s = accel*t*t/2
        elif t < ta+flat:
            s = da+peak*(t-ta)
        else:
            s = total_length-accel*(total_time-t)**2/2
        if i == count:
            s = total_length
        j = max(0, min(len(seg)-1, bisect.bisect_right(cum, s)-1))
        f = max(0., min(1., (s-cum[j])/seg[j]))
        xyz = tuple(points[j][k]+f*(points[j+1][k]-points[j][k]) for k in range(3))
        yield t, xyz


def read_custom_vertices(path):
    with Path(path).expanduser().open(newline='', encoding='utf-8-sig') as f:
        reader = csv.DictReader(f)
        cols = {k.strip().lower(): k for k in (reader.fieldnames or [])}
        if not all(k in cols for k in ('x_mm', 'y_mm', 'z_mm')):
            raise ValueError('Custom CSV header must be x_mm,y_mm,z_mm')
        vertices = []
        for row in reader:
            v = tuple(float(row[cols[k]]) for k in ('x_mm', 'y_mm', 'z_mm'))
            if any(not math.isfinite(a) for a in v):
                raise ValueError('Invalid custom XYZ')
            vertices.append(v)
    if len(vertices) < 2:
        raise ValueError('Custom CSV needs at least 2 points')
    return vertices


def generate(shape, size, z, cx=0., cy=0., speed=15., accel=60., rate=20., step=1.,
             circle_segments=72, custom_points=None):
    if any(not math.isfinite(v) for v in (speed, accel, rate, step)) or min(speed, accel, rate, step) <= 0:
        raise ValueError('speed, accel, rate, step must be positive finite numbers')
    if custom_points is not None:
        corners = custom_points
    else:
        if any(not math.isfinite(v) for v in (size, z, cx, cy)) or size <= 0:
            raise ValueError('size must be >0; XYZ/center must be finite')
        if not (12 <= circle_segments <= 2000):
            raise ValueError('circle-segments must be 12..2000')
        corners = shape_vertices(shape, size, z, cx, cy, circle_segments)
    home = forward_kinematics(0., 0., 0.)
    # stage 1: move from zero-angle HOME to first drawing point (not part of shape)
    times_xyz = [('approach', 0., home)]
    cursor = 0.
    if math.dist(home, corners[0]) > 1e-9:
        for t, xyz in polyline_samples([home, corners[0]], speed, accel, rate, step):
            times_xyz.append(('approach', cursor+t, xyz))
        cursor = times_xyz[-1][1]
    # include the first drawing point explicitly; it is not a new motion command.
    # To maintain strictly increasing timestamps, make its time 1ms after approach.
    cursor += 0.001
    times_xyz.append(('draw', cursor, corners[0]))
    if shape == 'circle':
        for t, xyz in polyline_samples(corners, speed, accel, rate, step):
            times_xyz.append(('draw', cursor+t, xyz))
    else:
        for a, b in zip(corners, corners[1:]):
            pts = list(polyline_samples([a, b], speed, accel, rate, step))
            for t, xyz in pts:
                times_xyz.append(('draw', cursor+t, xyz))
            cursor = times_xyz[-1][1]
    rows = []
    for i, (phase, t, xyz) in enumerate(times_xyz):
        try:
            theta = inverse_kinematics(*xyz)
        except ValueError as exc:
            raise ValueError(
                f'Waypoint {i}, phase={phase}, XYZ={tuple(round(v, 3) for v in xyz)}: {exc}') from exc
        if any(not JOINT_MIN-1e-7 <= a <= JOINT_MAX+1e-7 for a in theta):
            raise ValueError(f'Waypoint {i}, phase={phase}, XYZ={tuple(round(v, 3) for v in xyz)}: '
                             f'MATLAB angles={tuple(round(a, 3) for a in theta)} exceed [{JOINT_MIN},{JOINT_MAX}]')
        rows.append({
            'index': i, 'phase': phase, 't_s': f'{t:.9f}',
            **dict(zip(('x_mm', 'y_mm', 'z_mm'), (f'{v:.9f}' for v in xyz))),
            **{f'theta{j}_matlab_deg': f'{a:.9f}' for j, a in enumerate(theta, 1)},
            **{f'theta{j}_urdf_deg': f'{-a:.9f}' for j, a in enumerate(theta, 1)},
        })
    return rows, corners


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--shape', choices=['square', 'triangle', 'circle', 'custom'])
    p.add_argument('--points-file', type=Path,
                   help='CSV with x_mm,y_mm,z_mm for an arbitrary point sequence')
    p.add_argument('--size', type=float)
    p.add_argument('--z', type=float)
    p.add_argument('--cx', type=float, default=0.)
    p.add_argument('--cy', type=float, default=0.)
    p.add_argument('--speed', type=float, default=15.)
    p.add_argument('--accel', type=float, default=60.)
    p.add_argument('--rate', type=float, default=20.)
    p.add_argument('--step', type=float, default=1.)
    p.add_argument('--circle-segments', type=int, default=72)
    p.add_argument('--output', type=Path, default=DEFAULT_OUT)
    p.add_argument('--brief', action='store_true',
                   help='Print vertices only (not every generated waypoint)')
    args = p.parse_args()
    if args.points_file and args.shape is None:
        args.shape = 'custom'
    if args.shape is None:
        args.shape = {'1': 'square', '2': 'triangle', '3': 'circle', '4': 'custom'}.get(
            input('Shape (1=square, 2=triangle, 3=circle, 4=CSV list): ').strip())
        if args.shape is None:
            p.error('Choose 1, 2, 3 or 4')
    if args.shape == 'custom':
        if args.points_file is None:
            args.points_file = Path(input('Enter the path of the points CSV: ').strip())
    else:
        if args.size is None:
            args.size = float(input('Side length (mm), or RADIUS for a circle (mm): '))
        if args.z is None:
            args.z = float(input('Z plane (mm), e.g. -300: '))
    try:
        custom_points = read_custom_vertices(args.points_file) if args.shape == 'custom' else None
        rows, vertices = generate(args.shape, args.size, args.z, args.cx, args.cy,
                                  args.speed, args.accel, args.rate, args.step, args.circle_segments, custom_points)
        args.output = args.output.expanduser()
        args.output.parent.mkdir(parents=True, exist_ok=True)
        # Write only after every point was validated.
        tmp = args.output.with_suffix('.csv.tmp')
        # Public CSV: one angle convention only (the values sent to ROS2).
        public_cols = ('x', 'y', 'z', 'theta1', 'theta2', 'theta3')
        with tmp.open('w', newline='', encoding='utf-8') as f:
            writer = csv.DictWriter(f, fieldnames=public_cols)
            writer.writeheader()
            for r in rows:
                writer.writerow({
                    **{k: f'{float(r[source]):.9f}' for k, source in
                       zip(('x', 'y', 'z'), ('x_mm', 'y_mm', 'z_mm'))},
                    **{f'theta{i}': r[f'theta{i}_urdf_deg'] for i in (1, 2, 3)}
                })
        tmp.replace(args.output)
    except (ValueError, OSError) as exc:
        p.exit(1, f'BLOCKED: {exc}\n')
    print('\nSHAPE VERTICES (MATLAB XYZ, mm):')
    for i, v in enumerate(vertices):
        print(f' {i}: {tuple(round(x, 3) for x in v)}')
    print(f'\nGENERATED: {len(rows)} rows, duration {float(rows[-1]["t_s"]):.3f}s')
    print(f'SAVED: {args.output}')
    if not args.brief:
        print('     X         Y         Z       theta1    theta2    theta3  (mm, degrees)')
        for r in rows:
            xyz = [float(r[k]) for k in ('x_mm', 'y_mm', 'z_mm')]
            th = [float(r[f'theta{i}_urdf_deg']) for i in (1, 2, 3)]
            print(' '.join(f'{v:9.4f}' for v in (*xyz, *th)))
    print('Use delta_auto_ik_move_fk.py to generate, move, and check FK afterward.')


if __name__ == '__main__':
    main()
