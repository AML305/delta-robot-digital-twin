#!/usr/bin/env python3
"""Delta Robot - independent FK cross-check.

Input IK CSV:
    x_target_mm,y_target_mm,z_target_mm,theta1,theta2,theta3

Output FK CSV:
    theta1,theta2,theta3,x_fk_mm,y_fk_mm,z_fk_mm

FK uses ONLY theta to calculate XYZ.
Target XYZ is used solely to calculate errors.

Run after the IK terminal reports completion.
"""

import argparse
import csv
import hashlib
import json
import math
import statistics
import sys

import os
from pathlib import Path

from delta_fk_verify import forward_kinematics


WS = Path(os.environ.get('DELTA_WS', str(Path(__file__).resolve().parents[1])))

INPUT = (
    WS / 'data/generated/latest_trajectory.csv'
)

OUTPUT = (
    WS / 'data/generated/latest_fk_after_run.csv'
)

THETA = (
    'theta1',
    'theta2',
    'theta3'
)

IK_TARGET = (
    'x_target_mm',
    'y_target_mm',
    'z_target_mm'
)

LEGACY_TARGET = (
    'x',
    'y',
    'z'
)

FK_FIELDS = (
    'theta1',
    'theta2',
    'theta3',
    'x_fk_mm',
    'y_fk_mm',
    'z_fk_mm'
)


def file_sha256(path):

    h = hashlib.sha256()

    with path.open('rb') as stream:

        for block in iter(
            lambda: stream.read(65536),
            b''
        ):
            h.update(block)

    return h.hexdigest()


def require_ik_complete(path):
    """Ensure IK finished sending all commands."""

    marker = Path(
        str(path) + '.complete.json'
    )

    if not marker.is_file():
        raise ValueError(
            'No confirmation that IK has published all angles. '
            'Wait for the IK terminal to report COMPLETE.'
        )

    meta = json.loads(
        marker.read_text(
            encoding='utf-8'
        )
    )

    if (
        meta.get('status')
        != 'all_commands_published'
        or meta.get('source_sha256')
        != file_sha256(path)
    ):
        raise ValueError(
            'IK CSV has changed or '
            'does not match the confirmation. '
            'Run IK again.'
        )

    return meta


def load_ik_rows(path):
    """Read theta input and XYZ target separately."""

    with path.open(
        'r',
        newline='',
        encoding='utf-8-sig'
    ) as source:

        reader = csv.DictReader(
            source
        )

        headers = set(
            reader.fieldnames or []
        )

        if (
            set(THETA) | set(IK_TARGET)
        ) <= headers:

            xyz_keys = IK_TARGET

        elif (
            set(THETA) | set(LEGACY_TARGET)
        ) <= headers:

            print(
                'NOTE: reading CSV in the legacy format.'
            )

            xyz_keys = LEGACY_TARGET

        else:
            raise ValueError(
                'IK CSV must have: '
                'x_target_mm,y_target_mm,z_target_mm,'
                'theta1,theta2,theta3'
            )

        rows = []

        for i, item in enumerate(reader, 1):

            theta = tuple(
                float(item[k])
                for k in THETA
            )

            target = tuple(
                float(item[k])
                for k in xyz_keys
            )

            if not all(
                math.isfinite(v)
                for v in (
                    *theta,
                    *target
                )
            ):
                raise ValueError(
                    f'Row {i}: invalid value'
                )

            if not all(
                -30.00001 <= a <= 45.00001
                for a in theta
            ):
                raise ValueError(
                    f'Row {i}: angle exceeds URDF limit'
                )

            rows.append((
                theta,
                target
            ))

    if not rows:
        raise ValueError(
            'IK CSV has no data'
        )

    return rows


def save_fk(path, rows):

    path = path.expanduser().resolve()

    path.parent.mkdir(
        parents=True,
        exist_ok=True
    )

    tmp = path.with_name(
        path.name + '.tmp'
    )

    with tmp.open(
        'w',
        newline='',
        encoding='utf-8'
    ) as output:

        writer = csv.DictWriter(
            output,
            fieldnames=FK_FIELDS
        )

        writer.writeheader()
        writer.writerows(rows)

    tmp.replace(path)

    return path


def check(args):

    input_path = (
        args.csv.expanduser().resolve()
    )

    meta = require_ik_complete(
        input_path
    )

    ik_rows = load_ik_rows(
        input_path
    )

    if (
        meta.get('rows_published')
        != len(ik_rows)
    ):
        raise ValueError(
            'Number of published angles does not match CSV'
        )

    fk_rows = []
    errors = []

    print(
        '\nFK CHECK'
    )

    print(
        '  No.    theta1    theta2    theta3 '
        '     X_FK       Y_FK       Z_FK'
        '       error'
    )

    for i, (theta, target) in enumerate(
        ik_rows, 1
    ):

        # The MATLAB FK function uses the
        # opposite positive joint direction.
        # Convert theta internally.
        xyz_fk = forward_kinematics(
            *(-v for v in theta)
        )

        if not all(
            math.isfinite(v)
            for v in xyz_fk
        ):
            raise ValueError(
                f'Row {i}: invalid FK'
            )

        # Target XYZ is used ONLY for comparison.
        error = math.dist(
            xyz_fk,
            target
        )

        errors.append(
            error
        )

        # This CSV stores the independently
        # calculated XYZ, not target XYZ.
        fk_rows.append({
            key: f'{value:.9f}'
            for key, value in zip(
                FK_FIELDS,
                (*theta, *xyz_fk)
            )
        })

        if (
            not args.brief
            or i <= 5
            or i > len(ik_rows) - 5
        ):

            print(
                f'{i:5d} '
                + ' '.join(
                    f'{v:9.4f}'
                    for v in (
                        *theta,
                        *xyz_fk
                    )
                )
                + f'   {error:.9f}'
            )

        elif args.brief and i == 6:

            print(
                f' ... hiding '
                f'{max(0, len(ik_rows)-10)} '
                'intermediate points ...'
            )

    output_path = save_fk(
        args.output,
        fk_rows
    )

    maximum = max(
        errors
    )

    average = statistics.fmean(
        errors
    )

    worst = errors.index(
        maximum
    ) + 1

    passed = (
        maximum <= args.tolerance
    )

    print(
        '\nRESULT'
    )

    print(
        'FK:',
        'PASS' if passed else 'FAIL'
    )

    print(
        f'Points: {len(errors)}'
    )

    print(
        f'Max error: '
        f'{maximum:.9f} mm '
        f'(row {worst})'
    )

    print(
        f'Mean error: '
        f'{average:.9f} mm'
    )

    print(
        f'Error tolerance: '
        f'{args.tolerance:.6f} mm'
    )

    print(
        f'CSV IK: {input_path}'
    )

    print(
        f'CSV FK: {output_path}'
    )
    return (
        0 if passed else 1
    )


def main():

    parser = argparse.ArgumentParser(
        description=__doc__
    )

    parser.add_argument(
        '--csv',
        type=Path,
        default=INPUT
    )

    parser.add_argument(
        '--output',
        type=Path,
        default=OUTPUT
    )

    parser.add_argument(
        '--tolerance',
        type=float,
        default=0.05
    )

    parser.add_argument(
        '--brief',
        action='store_true'
    )

    args = parser.parse_args()

    if (
        not math.isfinite(args.tolerance)
        or args.tolerance <= 0
    ):
        parser.error(
            'Tolerance must be finite and > 0'
        )

    try:
        return check(
            args
        )

    except (
        OSError,
        ValueError,
        KeyError,
        TypeError,
        json.JSONDecodeError
    ) as exc:

        print(
            f'FK BLOCKED: {exc}',
            file=sys.stderr
        )

        return 1


if __name__ == '__main__':
    raise SystemExit(main())
