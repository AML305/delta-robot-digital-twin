#!/usr/bin/env python3
"""Delta robot: XYZ -> IK -> theta -> ROS2.

IK CSV:
x_target_mm,y_target_mm,z_target_mm,theta1,theta2,theta3

FK check:
python3 delta_fk_check.py --brief
"""

import argparse
import csv
import hashlib
import json
import math
import sys
import time
import xml.etree.ElementTree as ET
from datetime import datetime, timezone
import os
from pathlib import Path

from delta_ik_generate import (
    generate,
    read_custom_vertices,
    inverse_kinematics,
    polyline_samples,
)

WS = Path(os.environ.get('DELTA_WS', str(Path(__file__).resolve().parents[1])))
DEFAULT_OUTPUT = WS / "data/generated/latest_trajectory.csv"
URDF = WS / "src/delta_description/urdf/delta_robot.urdf"
TOPIC = "/delta_twin/angles_deg"

COLUMNS = (
    "x_target_mm",
    "y_target_mm",
    "z_target_mm",
    "theta1",
    "theta2",
    "theta3",
)


def parse_args():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument(
        "--shape",
        choices=("square", "triangle", "circle", "line"),
    )
    p.add_argument("--points-file", type=Path)
    p.add_argument("--size", type=float)
    p.add_argument("--z", type=float)
    p.add_argument("--cx", type=float, default=0.0)
    p.add_argument("--cy", type=float, default=0.0)
    p.add_argument("--speed", type=float, default=15.0)
    p.add_argument("--accel", type=float, default=60.0)
    p.add_argument("--rate", type=float, default=20.0)
    p.add_argument("--step", type=float, default=1.0)
    p.add_argument("--segments", type=int, default=72)
    p.add_argument("--settle", type=float, default=0.8)
    p.add_argument(
        "--output", type=Path, default=DEFAULT_OUTPUT
    )
    p.add_argument("--brief", action="store_true")
    p.add_argument("--plan-only", action="store_true")
    a = p.parse_args()

    for name in ("speed", "accel", "rate", "step"):
        v = getattr(a, name)
        if not math.isfinite(v) or v <= 0:
            p.error(f"--{name} must be finite and > 0")

    if not math.isfinite(a.settle) or not 0 <= a.settle <= 10:
        p.error("--settle must be between 0 and 10")

    if not all(math.isfinite(v) for v in (a.cx, a.cy)):
        p.error("Invalid center coordinates")

    if not 12 <= a.segments <= 2000:
        p.error("--segments must be 12..2000")

    return a


def validate_urdf():
    root = ET.parse(URDF).getroot()

    for j in range(1, 4):
        name = f"motor_joint_{j}"
        joint = next(
            (
                e for e in root.findall("joint")
                if e.get("name") == name
            ),
            None,
        )

        if joint is None or joint.find("limit") is None:
            raise ValueError(f"{name} is missing from URDF")

        limits = joint.find("limit")
        lo = math.degrees(float(limits.attrib["lower"]))
        hi = math.degrees(float(limits.attrib["upper"]))

        if abs(lo + 30) > 0.02 or abs(hi - 45) > 0.02:
            raise ValueError(
                f"{name}: limits [{lo:.2f},{hi:.2f}] "
                "must match [-30,+45]"
            )


def public_row(raw):
    theta = [
        float(raw[f"theta{j}_urdf_deg"])
        for j in range(1, 4)
    ]
    target = [
        float(raw[k])
        for k in ("x_mm", "y_mm", "z_mm")
    ]
    matlab = [
        float(raw[f"theta{j}_matlab_deg"])
        for j in range(1, 4)
    ]

    if not all(
        math.isfinite(v)
        for v in (*theta, *target, *matlab)
    ):
        raise ValueError("Non-finite coordinate or angle")

    for a, b in zip(theta, matlab):
        if (
            abs(a + b) > 1e-5
            or not -30.00001 <= a <= 45.00001
        ):
            raise ValueError(
                "Invalid theta convention or joint limit"
            )

    return {
        k: f"{v:.9f}"
        for k, v in zip(COLUMNS, (*target, *theta))
    }


def completion_file(csv_path):
    return Path(str(csv_path) + ".complete.json")


def sha256_file(path):
    h = hashlib.sha256()

    with path.open("rb") as f:
        for block in iter(lambda: f.read(65536), b""):
            h.update(block)

    return h.hexdigest()


def write_csv(path, rows):
    path = path.expanduser().resolve()
    path.parent.mkdir(parents=True, exist_ok=True)

    completion_file(path).unlink(missing_ok=True)
    tmp = path.with_name(path.name + ".tmp")

    with tmp.open(
        "w", encoding="utf-8", newline=""
    ) as f:
        writer = csv.DictWriter(f, fieldnames=COLUMNS)
        writer.writeheader()
        writer.writerows(rows)

    tmp.replace(path)
    return path


def print_data(rows, brief):
    print(
        "\n{:>14} {:>14} {:>14} "
        "{:>11} {:>11} {:>11}".format(*COLUMNS)
    )

    if brief and len(rows) > 12:
        indices = (
            list(range(5))
            + list(range(len(rows) - 5, len(rows)))
        )
    else:
        indices = range(len(rows))

    for i in indices:
        if brief and len(rows) > 12 and i == len(rows) - 5:
            print(
                f" ... {len(rows)-10} "
                "intermediate points ..."
            )

        row = rows[i]
        print(
            " ".join(
                f"{float(row[c]):14.5f}"
                for c in COLUMNS
            )
        )


def publish_angles(raw_rows, settle, quiet=False):
    """Publish joint angles to ROS2."""

    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import Float64MultiArray

    rclpy.init()
    node = Node("delta_ik_move_generator")
    pub = node.create_publisher(
        Float64MultiArray, TOPIC, 10
    )

    try:
        deadline = time.monotonic() + 5.0

        while (
            pub.get_subscription_count() == 0
            and time.monotonic() < deadline
        ):
            rclpy.spin_once(node, timeout_sec=0.1)

        if pub.get_subscription_count() == 0:
            raise RuntimeError(
                f"No subscriber on {TOPIC}. "
                "Start the robot launch."
            )

        other = [
            v.node_name
            for v in node.get_publishers_info_by_topic(TOPIC)
            if v.node_name != node.get_name()
        ]

        if other:
            raise RuntimeError(
                "Other angle publishers running: "
                f"{sorted(set(other))}"
            )

        start = time.monotonic()
        previous_t = -math.inf

        for i, row in enumerate(raw_rows):
            t = float(row["t_s"])

            if not math.isfinite(t) or t <= previous_t:
                raise ValueError(
                    f"Invalid timestamp at row {i}"
                )

            previous_t = t
            delay = start + t - time.monotonic()

            if delay > 0:
                time.sleep(delay)

            if not rclpy.ok():
                raise RuntimeError(
                    "ROS2 shutdown during movement"
                )

            angles = [
                float(row[f"theta{j}_urdf_deg"])
                for j in (1, 2, 3)
            ]

            msg = Float64MultiArray()
            msg.data = angles
            pub.publish(msg)
            rclpy.spin_once(node, timeout_sec=0.0)

            if not quiet and (
                i == 0
                or (i + 1) % 50 == 0
                or i == len(raw_rows) - 1
            ):
                print(
                    f"Publishing angles: {i+1}/{len(raw_rows)} "
                    f"theta={tuple(round(v, 3) for v in angles)}"
                )

        deadline = time.monotonic() + settle

        while time.monotonic() < deadline:
            rclpy.spin_once(
                node,
                timeout_sec=min(
                    0.05,
                    max(0.0, deadline - time.monotonic()),
                ),
            )

        return len(raw_rows)

    finally:
        node.destroy_node()
        rclpy.shutdown()


def ask_float(label, *, positive=False):
    value = float(input(label).strip())

    if not math.isfinite(value) or (
        positive and value <= 0
    ):
        raise ValueError("Invalid input value")

    return value


def ik_row(xyz, t, phase, index):
    """Calculate IK for one Cartesian waypoint."""

    angles = inverse_kinematics(*xyz)

    if any(
        not -45.0000001 <= v <= 30.0000001
        for v in angles
    ):
        raise ValueError(
            "Waypoint outside joint limits: "
            f"XYZ={xyz}, theta={angles}"
        )

    return {
        "index": index,
        "phase": phase,
        "t_s": f"{t:.9f}",
        **{
            k: f"{v:.9f}"
            for k, v in zip(
                ("x_mm", "y_mm", "z_mm"), xyz
            )
        },
        **{
            f"theta{j}_matlab_deg": f"{v:.9f}"
            for j, v in enumerate(angles, 1)
        },
        **{
            f"theta{j}_urdf_deg": f"{-v:.9f}"
            for j, v in enumerate(angles, 1)
        },
    }


def continue_from_last(raw, previous_xyz, a):
    """Move smoothly to the start of the next shape."""

    draw = [
        dict(r)
        for r in raw
        if r["phase"] == "draw"
    ]

    if not draw:
        raise ValueError("No draw points")

    begin_draw = float(draw[0]["t_s"])
    first_draw = tuple(
        float(draw[0][k])
        for k in ("x_mm", "y_mm", "z_mm")
    )

    approach = [
        ik_row(previous_xyz, 0.0, "approach", 0)
    ]

    elapsed = 0.0

    if math.dist(previous_xyz, first_draw) > 1e-8:
        for t, xyz in polyline_samples(
            [previous_xyz, first_draw],
            a.speed,
            a.accel,
            a.rate,
            a.step,
        ):
            if (
                float(t)
                <= float(approach[-1]["t_s"]) + 1e-9
            ):
                continue

            approach.append(
                ik_row(
                    xyz, t, "approach", len(approach)
                )
            )

        elapsed = float(approach[-1]["t_s"])

    elapsed += 0.001

    for r in draw:
        r["t_s"] = (
            f'{elapsed + float(r["t_s"]) - begin_draw:.9f}'
        )
        r["index"] = len(approach)
        approach.append(r)

    return approach


def reset_rviz_path():
    """Clear trajectory via ROS2 service."""

    import rclpy
    from rclpy.node import Node
    from std_srvs.srv import Empty

    rclpy.init()
    node = Node("delta_ik_menu_reset")

    try:
        client = node.create_client(
            Empty,
            "/delta_twin/trajectory/reset",
        )

        if not client.wait_for_service(
            timeout_sec=2.0
        ):
            print(
                "NOT CLEARED: "
                "trajectory drawing node is not running."
            )
            return False

        future = client.call_async(Empty.Request())

        rclpy.spin_until_future_complete(
            node, future, timeout_sec=3.0
        )

        if (
            not future.done()
            or future.exception() is not None
        ):
            print(
                "No Reset acknowledgement received."
            )
            return False

        print("CLEARED the RViz2 path.")
        return True

    finally:
        node.destroy_node()
        rclpy.shutdown()


def execute_one(
    a,
    *,
    shape=None,
    size=None,
    z=None,
    points_file=None,
    previous_xyz=None,
):
    """Generate trajectory, solve IK, and move the robot."""

    custom = (
        read_custom_vertices(points_file)
        if points_file is not None
        else None
    )

    # Straight line: X from -L/2 to L/2,
    # at constant Y=cy and Z=z.
    if shape == "line" and custom is None:
        if (
            size is None
            or z is None
            or not math.isfinite(size)
            or size <= 0
            or not math.isfinite(z)
        ):
            raise ValueError(
                "Length must be > 0 and Z must be valid"
            )

        half = size / 2.0
        custom = [
            (a.cx - half, a.cy, z),
            (a.cx + half, a.cy, z),
        ]

    shape = "custom" if custom is not None else shape

    raw, vertices = generate(
        shape=shape,
        size=size,
        z=z,
        cx=a.cx,
        cy=a.cy,
        speed=a.speed,
        accel=a.accel,
        rate=a.rate,
        step=a.step,
        circle_segments=a.segments,
        custom_points=custom,
    )

    if previous_xyz is not None:
        raw = continue_from_last(
            raw, previous_xyz, a
        )

    rows = [public_row(r) for r in raw]
    file = write_csv(a.output, rows)

    print(
        f"\nGENERATED {len(rows)} POINTS / "
        f'{float(raw[-1]["t_s"]):.3f} s'
    )
    print("TARGET VERTICES (mm):")

    for k, xyz in enumerate(vertices):
        print(
            f"  {k}: "
            f"{tuple(round(float(v), 3) for v in xyz)}"
        )

    print_data(rows, a.brief)
    print(f"CSV IK: {file}")

    if a.plan_only:
        print("PLAN ONLY: angles not published.")
        return None

    validate_urdf()

    count = publish_angles(
        raw, a.settle
    )

    meta = {
        "status": "all_commands_published",
        "source_csv": str(file),
        "source_sha256": sha256_file(file),
        "rows_published": count,
        "completed_utc": datetime.now(
            timezone.utc
        ).isoformat(),
        "note": (
            "Joint commands only; "
            "not encoder feedback."
        ),
    }

    completion_file(file).write_text(
        json.dumps(meta, indent=2),
        encoding="utf-8",
    )

    print(f"\nCOMPLETE: published {count} commands.")
    print("RViz2 path is KEPT.")
    print(
        "FK in a separate terminal: "
        "python3 delta_fk_check.py --brief"
    )

    return tuple(
        float(raw[-1][k])
        for k in ("x_mm", "y_mm", "z_mm")
    )


def current_xyz_from_tf(timeout=2.0):
    """Read simulated platform XYZ from TF, in millimetres."""

    import rclpy
    from rclpy.node import Node
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformListener

    rclpy.init()
    node = Node("delta_home_current_pose")
    buffer = Buffer()
    listener = TransformListener(
        buffer, node, spin_thread=False
    )

    try:
        deadline = time.monotonic() + timeout

        while time.monotonic() < deadline:
            rclpy.spin_once(
                node, timeout_sec=0.05
            )

            if buffer.can_transform(
                "base_link",
                "moving_platform",
                Time(),
            ):
                transform = buffer.lookup_transform(
                    "base_link",
                    "moving_platform",
                    Time(),
                ).transform.translation

                xyz = tuple(
                    float(v) * 1000.0
                    for v in (
                        transform.x,
                        transform.y,
                        transform.z,
                    )
                )

                if all(
                    math.isfinite(v)
                    for v in xyz
                ):
                    return xyz

                break

    finally:
        del listener
        node.destroy_node()
        rclpy.shutdown()

    raise RuntimeError(
        "Could not read TF moving_platform."
    )


def go_home(previous_xyz, a):
    """Move smoothly from current XYZ to zero-angle HOME."""

    from delta_fk_verify import forward_kinematics

    home_xyz = tuple(
        float(v)
        for v in forward_kinematics(
            0.0, 0.0, 0.0
        )
    )

    start_xyz = (
        tuple(float(v) for v in previous_xyz)
        if previous_xyz is not None
        else current_xyz_from_tf()
    )

    if not all(
        math.isfinite(v)
        for v in (*start_xyz, *home_xyz)
    ):
        raise ValueError(
            "Invalid HOME coordinates"
        )

    path = [
        ik_row(
            start_xyz, 0.0, "home", 0
        )
    ]

    if math.dist(start_xyz, home_xyz) > 1e-7:
        home_speed = min(a.speed, 10.0)
        home_accel = min(a.accel, 30.0)
        home_rate = max(a.rate, 30.0)
        home_step = min(a.step, 0.5)

        for t, xyz in polyline_samples(
            [start_xyz, home_xyz],
            home_speed,
            home_accel,
            home_rate,
            home_step,
        ):
            path.append(
                ik_row(
                    xyz, t, "home", len(path)
                )
            )

    # Ensure exact zero at the final command.
    for j in (1, 2, 3):
        path[-1][f"theta{j}_urdf_deg"] = "0.000000000"
        path[-1][f"theta{j}_matlab_deg"] = "0.000000000"

    if a.plan_only:
        return None

    validate_urdf()

    # quiet=True: no extra HOME output.
    publish_angles(
        path, a.settle, quiet=True
    )

    # Do not overwrite the IK CSV.
    return home_xyz


def interactive_menu(a):
    last_xyz = None

    choices = {
        "1": "square",
        "2": "triangle",
        "3": "circle",
        "7": "line",
    }

    while True:
        print("\nDELTA TRAJECTORY CONTROL")
        print("1. Square (mm)")
        print("2. Triangle (mm)")
        print("3. Circle (mm)")
        print("4. Read XYZ list from CSV")
        print("5. CLEAR all RViz2 paths")
        print("6. GO HOME ")
        print("7. Straight line ")

        print("0. Exit")

        choice = input("Choice: ").strip()

        if choice == "0":
            print(

            )
            return 0

        if choice == "5":
            confirm = input(
                "Confirm clear (yes/no): "
            ).strip().lower()

            if confirm == "yes":
                reset_rviz_path()

            continue

        if choice == "6":
            try:
                home_xyz = go_home(
                    last_xyz, a
                )

                if home_xyz is not None:
                    last_xyz = home_xyz

            except (
                OSError,
                ValueError,
                RuntimeError,
                ET.ParseError,
            ) as exc:
                print(
                    f"HOME ERROR: {exc}",
                    file=sys.stderr,
                )
                last_xyz = None

            except KeyboardInterrupt:
                print("\nHOME stopped.")
                return 130

            continue

        if choice not in (*choices, "4"):
            print("Invalid choice.")
            continue

        try:
            if choice == "4":
                path = input(
                    "CSV path "
                    "(e.g. data/paths/my_path.csv): "
                ).strip()

                if not path:
                    print(
                        "No path entered."
                    )
                    continue

                config = {
                    "shape": None,
                    "size": None,
                    "z": None,
                    "points_file": Path(path),
                }

            else:
                size_prompt = (
                    "Enter RADIUS (mm): "
                    if choice == "3"
                    else "Enter LENGTH (mm): "
                    if choice == "7"
                    else "Enter SIDE LENGTH (mm): "
                )

                size = ask_float(
                    size_prompt,
                    positive=True,
                )

                z = ask_float(
                    "Enter height Z (mm): "
                )

                config = {
                    "shape": choices[choice],
                    "size": size,
                    "z": z,
                    "points_file": None,
                }

            result = execute_one(
                a,
                previous_xyz=last_xyz,
                **config,
            )

            if result is not None:
                last_xyz = result

        except (
            OSError,
            ValueError,
            RuntimeError,
            ET.ParseError,
        ) as exc:
            print(
                f"ERROR: {exc}",
                file=sys.stderr,
            )
            last_xyz = None

        except KeyboardInterrupt:
            print(
                "\nProgram stopped."
            )
            return 130


def main():
    try:
        a = parse_args()

        if (
            a.shape is None
            and a.points_file is None
        ):
            return interactive_menu(a)

        if a.points_file is None:
            size = (
                a.size
                if a.size is not None
                else ask_float(
                    "Enter side length / radius (mm): ",
                    positive=True,
                )
            )

            z = (
                a.z
                if a.z is not None
                else ask_float(
                    "Enter height Z (mm): "
                )
            )
        else:
            size = None
            z = None

        execute_one(
            a,
            shape=a.shape,
            size=size,
            z=z,
            points_file=a.points_file,
        )

        return 0

    except (
        KeyboardInterrupt,
        EOFError,
    ):
        print("\nExited.")
        return 130

    except (
        OSError,
        ValueError,
        RuntimeError,
        ET.ParseError,
    ) as exc:
        print(
            f"ERROR: {exc}",
            file=sys.stderr,
        )
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
