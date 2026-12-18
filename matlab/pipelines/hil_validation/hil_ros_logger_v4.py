#!/usr/bin/env python3
import csv
import os
import sys
import time
import traceback

import rclpy
from rclpy.node import Node
from delta_msgs.msg import DigitalTwinState
from sensor_msgs.msg import JointState

OUT_DIR = sys.argv[1] if len(sys.argv) > 1 else os.environ.get('ROBOTDELTA_HIL_DIR', '.')
MAX_DURATION_S = float(sys.argv[2]) if len(sys.argv) > 2 else 180.0

READY = os.path.join(OUT_DIR, 'logger_ready.flag')
STOP = os.path.join(OUT_DIR, 'stop_logger.flag')
DONE = os.path.join(OUT_DIR, 'logger_done.flag')
ERR = os.path.join(OUT_DIR, 'logger_error.txt')
DT_CSV = os.path.join(OUT_DIR, 'ros_dt.csv')
JS_CSV = os.path.join(OUT_DIR, 'ros_joint.csv')


def header_ns(header):
    return int(header.stamp.sec) * 1_000_000_000 + int(header.stamp.nanosec)


class Logger(Node):
    def __init__(self):
        super().__init__('delta_hil_logger_v4')
        self.dt = []
        self.js = []
        self.first_dt = None

        self.create_subscription(
            DigitalTwinState,
            '/delta/digital_twin_state',
            self.dt_cb,
            1000,
        )
        self.create_subscription(
            JointState,
            '/delta/joint_states',
            self.js_cb,
            1000,
        )

    def dt_cb(self, m):
        row = [
            time.perf_counter_ns(),
            header_ns(m.header),
            int(m.timestamp_us),
            int(m.encoder_pulse_1),
            int(m.encoder_pulse_2),
            int(m.encoder_pulse_3),
            float(m.joint_angle_1_rad),
            float(m.joint_angle_2_rad),
            float(m.joint_angle_3_rad),
            float(m.q1_cmd_rad),
            float(m.q2_cmd_rad),
            float(m.q3_cmd_rad),
            int(m.trajectory_index),
            float(m.trajectory_time_s),
            int(m.trajectory_state),
            int(m.robot_state),
        ]
        self.dt.append(row)

        if self.first_dt is None:
            self.first_dt = row[2]
            with open(READY, 'w') as f:
                f.write(str(self.first_dt))
            print(f'LOGGER READY timestamp_us={self.first_dt}', flush=True)

    def js_cb(self, m):
        p = list(m.position)
        p += [float('nan')] * max(0, 3 - len(p))
        self.js.append([
            time.perf_counter_ns(),
            header_ns(m.header),
            float(p[0]), float(p[1]), float(p[2])
        ])


def write_csv(path, header, rows):
    with open(path, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(header)
        w.writerows(rows)


def run():
    os.makedirs(OUT_DIR, exist_ok=True)

    for p in [READY, STOP, DONE, ERR]:
        try:
            os.remove(p)
        except FileNotFoundError:
            pass

    rclpy.init()
    node = Logger()
    t0 = time.perf_counter()

    print('Waiting for /delta/digital_twin_state ...', flush=True)

    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.01)

            if os.path.exists(STOP) and node.first_dt is not None:
                break

            if time.perf_counter() - t0 > MAX_DURATION_S:
                raise TimeoutError(
                    f'Logger timed out after {MAX_DURATION_S:.1f}s before stop flag.'
                )

        write_csv(
            DT_CSV,
            [
                'host_perf_ns', 'ros_header_ns', 'timestamp_us',
                'enc1', 'enc2', 'enc3',
                'angle1_rad', 'angle2_rad', 'angle3_rad',
                'q1_cmd_rad', 'q2_cmd_rad', 'q3_cmd_rad',
                'trajectory_index', 'trajectory_time_s',
                'trajectory_state', 'robot_state'
            ],
            node.dt
        )

        write_csv(
            JS_CSV,
            ['host_perf_ns', 'ros_header_ns', 'position1', 'position2', 'position3'],
            node.js
        )

        first_ts = node.dt[0][2] if node.dt else -1
        last_ts = node.dt[-1][2] if node.dt else -1

        with open(DONE, 'w') as f:
            f.write(
                f'dt_rows={len(node.dt)}\n'
                f'js_rows={len(node.js)}\n'
                f'first_timestamp_us={first_ts}\n'
                f'last_timestamp_us={last_ts}\n'
            )

        print(
            f'LOGGER DONE dt={len(node.dt)} js={len(node.js)} '
            f'first={first_ts} last={last_ts}',
            flush=True
        )

    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    try:
        run()
    except Exception:
        os.makedirs(OUT_DIR, exist_ok=True)
        with open(ERR, 'w') as f:
            f.write(traceback.format_exc())
        traceback.print_exc()
        raise
