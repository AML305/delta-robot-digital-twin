#!/usr/bin/env python3
"""Delta ROS2 Humble - persistent observed TF trajectory.

Tracks moving_platform relative to base_link.

The complete recorded path is saved to:
    $DELTA_WS/data/delta_rviz_trace_history.jsonl

The path remains after motion completes or the node restarts.
Only the explicit ROS2 Reset service clears the path.

RViz2 MarkerArray topic:
    /delta_twin/trajectory_markers

Manual reset service:
    /delta_twin/trajectory/reset

No MATLAB reference path or target path is plotted.
"""

import argparse
import json
import math
import threading
import time
from collections import deque
import os
from pathlib import Path

import rclpy

from geometry_msgs.msg import Point
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy
)
from rclpy.time import Time

from std_srvs.srv import Empty
from tf2_ros import (
    Buffer,
    TransformException,
    TransformListener
)
from visualization_msgs.msg import Marker, MarkerArray

BASE = 'base_link'
TRACKED = 'moving_platform'
TOPIC = '/delta_twin/trajectory_markers'
NAMESPACE = 'delta_live_trajectory'

OUT_DIR = Path(os.environ.get('DELTA_WS', str(Path(__file__).resolve().parents[1]))) / 'data'
TRACE_STORE = (
    OUT_DIR / 'delta_rviz_trace_history.jsonl'
)


def to_point(xyz_mm):
    point = Point()

    point.x = float(xyz_mm[0]) / 1000.0
    point.y = float(xyz_mm[1]) / 1000.0
    point.z = float(xyz_mm[2]) / 1000.0

    return point


def decimate(values, limit):
    """Reduce display points without losing endpoints."""

    count = len(values)

    if count <= limit:
        return values

    return [
        values[i * (count - 1) // (limit - 1)]
        for i in range(limit)
    ]


class ROSLiveTrace(Node):

    def __init__(
        self,
        *,
        sample_hz=40.0,
        rviz_hz=12.0,
        max_points=6000,
        rviz_points=900,
        min_distance_mm=0.04,
        ema_alpha=0.45
    ):
        super().__init__('delta_live_trajectory')

        self._lock = threading.RLock()

        self._start = time.monotonic()

        self._max_points = int(max_points)
        self._rviz_points = int(rviz_points)

        self._min_distance_mm = float(
            min_distance_mm
        )

        self._ema_alpha = float(
            ema_alpha
        )

        # The trace is NOT automatically truncated.
        self.trace = []

        # Dynamics history is bounded to limit memory usage.
        self.dynamics = deque(
            maxlen=self._max_points
        )

        self.version = 0
        self.reset_id = 0

        self._last_tf_stamp = None
        self._last_observation = None
        self._last_filtered_speed = 0.0

        self._missing_tf_logged = False
        self._markers_dirty = False

        OUT_DIR.mkdir(
            parents=True,
            exist_ok=True
        )

        self._restore_trace()

        self._trail_store = TRACE_STORE.open(
            'a',
            encoding='utf-8',
            buffering=1
        )

        self.tf_buffer = Buffer()

        self.tf_listener = TransformListener(
            self.tf_buffer,
            self,
            spin_thread=False
        )

        qos = QoSProfile(
            depth=3,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )

        self.publisher = self.create_publisher(
            MarkerArray,
            TOPIC,
            qos
        )

        self.create_service(
            Empty,
            '/delta_twin/trajectory/reset',
            self.on_reset
        )

        self.create_timer(
            1.0 / sample_hz,
            self.sample_tf
        )

        self.create_timer(
            1.0 / rviz_hz,
            self.publish_rviz
        )

        self._clear_timer = self.create_timer(
            0.50,
            self._clear_old_markers
        )

        self.get_logger().info(
            f'TF trajectory: {BASE} -> {TRACKED}'
        )

        self.get_logger().info(
            'Trajectory preserved until manual Reset'
        )

        self.get_logger().info(
            f'MarkerArray: {TOPIC}'
        )

        self.get_logger().info(
            f'History file: {TRACE_STORE}'
        )

    def _restore_trace(self):
        """Load saved TF points after program restart."""

        count = 0

        if not TRACE_STORE.exists():
            return

        with TRACE_STORE.open(
            'r',
            encoding='utf-8'
        ) as store:

            for line in store:

                if not line.strip():
                    continue

                try:
                    item = json.loads(line)

                    xyz = (
                        float(item['x']),
                        float(item['y']),
                        float(item['z'])
                    )

                    if not all(
                        math.isfinite(v)
                        for v in xyz
                    ):
                        continue

                    self.trace.append((
                        0.0,
                        xyz
                    ))

                    count += 1

                except (
                    ValueError,
                    KeyError,
                    TypeError,
                    json.JSONDecodeError
                ):
                    self.get_logger().warning(
                        'Skipped invalid stored point'
                    )

        if count:
            self.version += 1
            self._markers_dirty = True

            self.get_logger().info(
                f'Restored {count} trail points'
            )

    def seconds(self):
        return time.monotonic() - self._start

    def _delete_old_marker_ids(self):
        """Clear Marker IDs only after explicit Reset."""

        array = MarkerArray()

        for marker_id in (0, 1, 2):
            marker = Marker()

            marker.header.frame_id = BASE
            marker.ns = NAMESPACE
            marker.id = marker_id
            marker.action = Marker.DELETE

            array.markers.append(marker)

        self.publisher.publish(array)

    def _clear_old_markers(self):
        """Remove legacy Target marker but retain current trace."""

        self._clear_timer.cancel()

        with self._lock:
            data = decimate(
                list(self.trace),
                self._rviz_points
            )

        legacy = Marker()

        legacy.header.frame_id = BASE
        legacy.ns = NAMESPACE
        legacy.id = 0
        legacy.action = Marker.DELETE

        array = MarkerArray()
        array.markers.append(legacy)

        if not data:
            for marker_id in (1, 2):
                stale = Marker()
                stale.header.frame_id = BASE
                stale.ns = NAMESPACE
                stale.id = marker_id
                stale.action = Marker.DELETE

                array.markers.append(stale)

        if data:
            if len(data) >= 2:
                array.markers.append(
                    self._line_marker(data)
                )

            array.markers.append(
                self._tip_marker(
                    data[-1][1]
                )
            )

        self.publisher.publish(array)

    def sample_tf(self):
        """Read the newest robot TF and append actual movement."""

        try:
            transform = self.tf_buffer.lookup_transform(
                BASE,
                TRACKED,
                Time()
            )

        except TransformException as exc:
            if not self._missing_tf_logged:
                self.get_logger().warning(
                    f'Waiting for TF {BASE}->{TRACKED}: {exc}'
                )

                self._missing_tf_logged = True

            return

        self._missing_tf_logged = False

        stamp = (
            float(transform.header.stamp.sec)
            + float(transform.header.stamp.nanosec) * 1e-9
        )

        translation = transform.transform.translation

        xyz = (
            translation.x * 1000.0,
            translation.y * 1000.0,
            translation.z * 1000.0
        )

        if not all(
            math.isfinite(v)
            for v in (stamp, *xyz)
        ):
            return

        with self._lock:

            if (
                self._last_tf_stamp is not None
                and stamp <= self._last_tf_stamp
            ):
                return

            self._last_tf_stamp = stamp

            current_t = self.seconds()

            speed = 0.0
            acceleration = 0.0

            if self._last_observation is not None:

                old_stamp, old_xyz, _ = (
                    self._last_observation
                )

                delta_t = stamp - old_stamp

                distance = math.dist(
                    old_xyz,
                    xyz
                )

                if 0.005 <= delta_t <= 2.0:

                    raw_speed = distance / delta_t

                    speed = (
                        self._ema_alpha * raw_speed
                        + (1 - self._ema_alpha)
                        * self._last_filtered_speed
                    )

                    acceleration = (
                        speed - self._last_filtered_speed
                    ) / delta_t

            self._last_filtered_speed = speed

            self._last_observation = (
                stamp,
                xyz,
                speed
            )

            self.dynamics.append((
                current_t,
                speed,
                acceleration
            ))

            if (
                not self.trace
                or math.dist(
                    self.trace[-1][1],
                    xyz
                ) >= self._min_distance_mm
            ):

                self.trace.append((
                    current_t,
                    xyz
                ))

                self._trail_store.write(
                    json.dumps(
                        {
                            'x': xyz[0],
                            'y': xyz[1],
                            'z': xyz[2]
                        },
                        ensure_ascii=False,
                        separators=(',', ':')
                    ) + '\n'
                )

                self._markers_dirty = True
                self.version += 1

    def _line_marker(self, data):
        """Orange trajectory line."""

        marker = Marker()

        marker.header.frame_id = BASE

        # Timestamp 0 requests the latest transform.
        marker.header.stamp = Time().to_msg()

        marker.ns = NAMESPACE
        marker.id = 1

        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD

        marker.pose.orientation.w = 1.0

        marker.scale.x = 0.0016

        marker.color.r = 1.0
        marker.color.g = 0.25
        marker.color.b = 0.12
        marker.color.a = 1.0

        marker.points = [
            to_point(xyz)
            for _, xyz in data
        ]

        # Lifetime 0 means no automatic expiration.
        marker.lifetime.sec = 0
        marker.lifetime.nanosec = 0

        return marker

    def _tip_marker(self, xyz):
        """Marker for the latest robot position."""

        marker = Marker()

        marker.header.frame_id = BASE
        marker.header.stamp = Time().to_msg()

        marker.ns = NAMESPACE
        marker.id = 2

        marker.type = Marker.SPHERE
        marker.action = Marker.ADD

        marker.pose.orientation.w = 1.0

        marker.scale.x = 0.007
        marker.scale.y = 0.007
        marker.scale.z = 0.007

        marker.color.r = 1.0
        marker.color.g = 0.7
        marker.color.b = 0.10
        marker.color.a = 1.0

        marker.pose.position = to_point(xyz)

        return marker

    def publish_rviz(self):
        """Publish current trail to RViz2."""

        with self._lock:

            if not self._markers_dirty:
                return

            self._markers_dirty = False

            data = decimate(
                list(self.trace),
                self._rviz_points
            )

        if not data:
            return

        array = MarkerArray()

        if len(data) >= 2:
            array.markers.append(
                self._line_marker(data)
            )

        array.markers.append(
            self._tip_marker(
                data[-1][1]
            )
        )

        self.publisher.publish(array)

    def on_reset(self, request, response):
        """Only explicit user Reset clears the trajectory."""

        with self._lock:

            self.trace.clear()
            self.dynamics.clear()

            self._trail_store.close()

            TRACE_STORE.write_text(
                '',
                encoding='utf-8'
            )

            self._trail_store = TRACE_STORE.open(
                'a',
                encoding='utf-8',
                buffering=1
            )

            self._last_observation = None
            self._last_filtered_speed = 0.0

            # Keep last stamp to avoid replaying stale TF.
            self._markers_dirty = False

            self.version += 1
            self.reset_id += 1

        self._delete_old_marker_ids()

        self.get_logger().info(
            'Manual Reset: trajectory and history cleared'
        )

        return response

    def snapshot(self):
        with self._lock:
            return (
                self.version,
                self.reset_id,
                list(self.trace),
                list(self.dynamics)
            )

    def close(self):
        if not self._trail_store.closed:
            self._trail_store.flush()
            self._trail_store.close()

        self.get_logger().info(
            f'Trail preserved: {TRACE_STORE}'
        )


def run_gui(
    node,
    *,
    gui_hz,
    plot_points,
    show_dynamics,
    window_s,
    v_axis_max,
    a_axis_max
):
    import matplotlib.pyplot as plt

    plt.ion()

    fig = plt.figure(
        figsize=(11.5, 7.2)
        if not show_dynamics
        else (14.5, 8.1)
    )

    if show_dynamics:
        ax = fig.add_subplot(
            1, 2, 1,
            projection='3d'
        )

        ax_speed = fig.add_subplot(
            2, 2, 2
        )

        ax_accel = fig.add_subplot(
            2, 2, 4,
            sharex=ax_speed
        )

        speed_line, = ax_speed.plot(
            [], [],
            color='tab:orange',
            linewidth=1.5
        )

        accel_line, = ax_accel.plot(
            [], [],
            color='tab:orange',
            linewidth=1.3
        )

        ax_speed.set(
            ylabel='Speed from TF (mm/s)',
            title='Observed speed (EMA)'
        )

        ax_accel.set(
            xlabel='Time (s)',
            ylabel='Acceleration (mm/s2)'
        )

        ax_speed.set_ylim(
            0,
            v_axis_max
        )

        ax_accel.set_ylim(
            -a_axis_max,
            a_axis_max
        )

        ax_speed.grid(alpha=0.3)
        ax_accel.grid(alpha=0.3)

    else:
        ax = fig.add_subplot(
            111,
            projection='3d'
        )

    line, = ax.plot(
        [], [], [],
        color='tab:orange',
        linewidth=2.0
    )

    tip, = ax.plot(
        [], [], [],
        linestyle='None',
        marker='None'
    )
    ax.set(
        xlabel='X base_link (mm)',
        ylabel='Y base_link (mm)',
        zlabel='Z base_link (mm)',
        title='Delta ROS2 - TF trajectory only'
    )

    fig.tight_layout()

    last_version = -1
    last_reset = -1
    latest_draw = 0.0

    plot_interval = 1.0 / gui_hz

    try:
        while (
            rclpy.ok()
            and plt.fignum_exists(fig.number)
        ):

            now = time.monotonic()

            if now - latest_draw >= plot_interval:

                version, reset_id, history, dynamics = (
                    node.snapshot()
                )

                changed = version != last_version
                reset_changed = reset_id != last_reset

                if changed or (show_dynamics and dynamics):

                    latest_draw = now
                    last_version = version
                    last_reset = reset_id

                    if reset_changed:
                        line.set_data_3d([], [], [])
                        tip.set_data_3d([], [], [])

                    if history:
                        sampled = decimate(
                            history,
                            plot_points
                        )

                        x = [p[0] for _, p in sampled]
                        y = [p[1] for _, p in sampled]
                        z = [p[2] for _, p in sampled]

                        line.set_data_3d(x, y, z)

                        tip.set_data_3d(
                            x[-1:],
                            y[-1:],
                            z[-1:]
                        )

                        mins = [
                            min(x),
                            min(y),
                            min(z)
                        ]

                        maxs = [
                            max(x),
                            max(y),
                            max(z)
                        ]

                        pads = [
                            max(
                                (b - a) * 0.12,
                                5.0
                            )
                            for a, b in zip(mins, maxs)
                        ]

                        want = [
                            (a - pad, b + pad)
                            for a, b, pad in zip(
                                mins, maxs, pads
                            )
                        ]

                        old = [
                            ax.get_xlim(),
                            ax.get_ylim(),
                            ax.get_zlim()
                        ]

                        if (
                            reset_changed
                            or any(
                                lo < prior[0]
                                or hi > prior[1]
                                for (lo, hi), prior in zip(
                                    want,
                                    old
                                )
                            )
                        ):
                            ax.set_xlim(*want[0])
                            ax.set_ylim(*want[1])
                            ax.set_zlim(*want[2])

                    else:
                        line.set_data_3d([], [], [])
                        tip.set_data_3d([], [], [])

                    if show_dynamics:
                        last_time = node.seconds()

                        visible = [
                            d
                            for d in dynamics
                            if d[0] >= last_time - window_s
                        ]

                        if visible:
                            tx = [d[0] for d in visible]
                            vv = [d[1] for d in visible]
                            aa = [d[2] for d in visible]

                            speed_line.set_data(tx, vv)
                            accel_line.set_data(tx, aa)

                        else:
                            speed_line.set_data([], [])
                            accel_line.set_data([], [])

                        ax_accel.set_xlim(
                            max(
                                0,
                                last_time - window_s
                            ),
                            max(
                                window_s,
                                last_time + 0.2
                            )
                        )

                    fig.canvas.draw_idle()

            plt.pause(0.008)

    finally:
        plt.close(fig)


def parse_args():
    p = argparse.ArgumentParser(description=__doc__)

    p.add_argument(
        '--no-gui',
        action='store_true',
        help='RViz2 trail without a Matplotlib window'
    )

    p.add_argument(
        '--sample-hz',
        type=float,
        default=40.0
    )

    p.add_argument(
        '--rviz-hz',
        type=float,
        default=12.0
    )

    p.add_argument(
        '--gui-hz',
        type=float,
        default=12.0
    )

    p.add_argument(
        '--min-distance-mm',
        type=float,
        default=0.04
    )

    p.add_argument(
        '--max-points',
        type=int,
        default=6000
    )

    p.add_argument(
        '--plot-points',
        type=int,
        default=900
    )

    p.add_argument(
        '--rviz-points',
        type=int,
        default=900
    )

    p.add_argument(
        '--show-dynamics',
        action='store_true'
    )

    p.add_argument(
        '--window',
        type=float,
        default=30.0
    )

    p.add_argument(
        '--v-axis-max',
        type=float,
        default=40.0
    )

    p.add_argument(
        '--a-axis-max',
        type=float,
        default=160.0
    )

    args = p.parse_args()

    for key in (
        'sample_hz',
        'rviz_hz',
        'gui_hz',
        'min_distance_mm',
        'window',
        'v_axis_max',
        'a_axis_max'
    ):
        value = getattr(
            args,
            key
        )

        if (
            not math.isfinite(value)
            or value <= 0
        ):
            p.error(
                f'--{key.replace("_", "-")} '
                'must be > 0 and finite'
            )

    for key in (
        'max_points',
        'plot_points',
        'rviz_points'
    ):
        if getattr(args, key) < 2:
            p.error(
                f'--{key.replace("_", "-")} '
                'must be >= 2'
            )

    return args


def main():
    args = parse_args()

    rclpy.init()

    node = None
    executor = None
    spinner = None

    try:
        node = ROSLiveTrace(
            sample_hz=args.sample_hz,
            rviz_hz=args.rviz_hz,
            max_points=args.max_points,
            rviz_points=args.rviz_points,
            min_distance_mm=args.min_distance_mm
        )

        executor = SingleThreadedExecutor()
        executor.add_node(node)

        if args.no_gui:
            executor.spin()

        else:
            spinner = threading.Thread(
                target=executor.spin,
                name='delta_ros_executor',
                daemon=True
            )

            spinner.start()

            run_gui(
                node,
                gui_hz=args.gui_hz,
                plot_points=args.plot_points,
                show_dynamics=args.show_dynamics,
                window_s=args.window,
                v_axis_max=args.v_axis_max,
                a_axis_max=args.a_axis_max
            )

    except KeyboardInterrupt:
        pass

    finally:
        if executor is not None:
            executor.shutdown()

        if spinner is not None:
            spinner.join(timeout=2.0)

        if node is not None:
            node.close()
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
