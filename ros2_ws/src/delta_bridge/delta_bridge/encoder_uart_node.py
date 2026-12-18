#!/usr/bin/env python3

"""
Delta Robot ROS 2 UART bridge - STABLE R3

Architecture:
    STM32 UART @ 460800 baud
        -> dedicated blocking readline() RX thread
        -> strict DT parser supporting 14 / 22 / 26 CSV fields
        -> bounded queue
        -> dedicated ROS publisher thread
        -> /delta/joint_states
        -> /delta/robot_state
        -> /delta/trajectory_state
        -> /delta/digital_twin_state

Important design rules:
    - STM32 timestamp_us is preserved as the authoritative data clock.
    - UART acquisition is independent of the ROS executor.
    - No 1 ms ROS timer is used for telemetry forwarding.
    - One STM32 DT frame creates all ROS state messages from the same sample.
    - q1/q2/q3 command values are already in mathematical Delta order.
    - Physical encoder channels remain CH1/CH2/CH3.
    - 26-field Move + Cycle lifecycle telemetry is preserved.

This file is intended to replace encoder_uart_node.py completely.
"""

import math
import queue
import threading
import time

import serial
import serial.tools.list_ports

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from sensor_msgs.msg import JointState
from std_msgs.msg import String
from delta_msgs.msg import (
    RobotState,
    TrajectoryState,
    ControlCommand,
    DigitalTwinState,
)


BUILD_ID = 'STABLE_R3_DT26_THREAD_BRIDGE_20261008'


class EncoderUARTNode(Node):

    def __init__(self):
        super().__init__('encoder_uart_node')

        # ==========================================================
        # PARAMETERS
        # ==========================================================
        self.declare_parameter('port', '/dev/ttyUSB0')
        self.declare_parameter('baudrate', 460800)
        self.declare_parameter('auto_detect_cp210x', False)
        self.declare_parameter('queue_size', 1000)
        self.declare_parameter('status_period_s', 5.0)

        self.port = str(self.get_parameter('port').value)
        self.baudrate = int(self.get_parameter('baudrate').value)
        self.auto_detect_cp210x = bool(
            self.get_parameter('auto_detect_cp210x').value
        )
        self.queue_size = max(
            100,
            int(self.get_parameter('queue_size').value)
        )
        self.status_period_s = max(
            1.0,
            float(self.get_parameter('status_period_s').value)
        )

        # ==========================================================
        # VERIFY MESSAGE SCHEMA BEFORE OPENING UART
        # ==========================================================
        self._validate_message_schema()

        # ==========================================================
        # OPTIONAL CP210x AUTO DETECTION
        # ==========================================================
        if self.auto_detect_cp210x:
            detected = self.find_cp210x_port()
            if detected is not None:
                self.port = detected
            else:
                self.get_logger().warn(
                    f'CP210x not found; using configured port {self.port}'
                )

        self.get_logger().info(f'Bridge build: {BUILD_ID}')
        self.get_logger().info(f'UART device: {self.port}')
        self.get_logger().info(f'Baudrate: {self.baudrate}')
        self.get_logger().info('DT parser: 14 / 22 / 26 fields')
        self.get_logger().info(
            'Telemetry architecture: UART RX thread -> queue -> ROS publisher thread'
        )

        # ==========================================================
        # UART
        # ==========================================================
        try:
            try:
                self.ser = serial.Serial(
                    port=self.port,
                    baudrate=self.baudrate,
                    timeout=0.10,
                    write_timeout=0.10,
                    bytesize=serial.EIGHTBITS,
                    parity=serial.PARITY_NONE,
                    stopbits=serial.STOPBITS_ONE,
                    exclusive=True,
                )
            except TypeError:
                # Compatibility with an older pyserial build.
                self.ser = serial.Serial(
                    port=self.port,
                    baudrate=self.baudrate,
                    timeout=0.10,
                    write_timeout=0.10,
                    bytesize=serial.EIGHTBITS,
                    parity=serial.PARITY_NONE,
                    stopbits=serial.STOPBITS_ONE,
                )

            # Discard only stale bytes that existed before this node opened.
            # The dedicated RX thread starts immediately afterwards.
            self.ser.reset_input_buffer()

        except serial.SerialException as exc:
            self.get_logger().error(
                f'Cannot open UART {self.port}: {exc}'
            )
            raise

        self.get_logger().info(
            f'UART connected: {self.port} @ {self.baudrate}'
        )

        # ==========================================================
        # ROS PUBLISHERS
        # Keep the established reliable/depth semantics for MATLAB /
        # Simulink compatibility.
        # ==========================================================
        self.joint_state_pub = self.create_publisher(
            JointState,
            '/delta/joint_states',
            50
        )

        self.robot_state_pub = self.create_publisher(
            RobotState,
            '/delta/robot_state',
            50
        )

        self.trajectory_state_pub = self.create_publisher(
            TrajectoryState,
            '/delta/trajectory_state',
            50
        )

        self.digital_twin_state_pub = self.create_publisher(
            DigitalTwinState,
            '/delta/digital_twin_state',
            50
        )

        # ==========================================================
        # ROS COMMAND SUBSCRIBERS
        # ==========================================================
        self.uart_tx_lock = threading.Lock()

        self.command_sub = self.create_subscription(
            String,
            '/delta/command',
            self.command_callback,
            20
        )

        self.control_command_sub = self.create_subscription(
            ControlCommand,
            '/delta/control_command',
            self.control_command_callback,
            20
        )

        self.tx_command_count = 0
        self.tx_command_error_count = 0

        # ==========================================================
        # TELEMETRY QUEUE + CONTROL
        # ==========================================================
        self.frame_queue = queue.Queue(maxsize=self.queue_size)
        self.running = True

        # ==========================================================
        # COUNTERS
        # ==========================================================
        self.raw_line_count = 0
        self.rx_frame_count = 0
        self.rx_enc_count = 0
        self.rx_dt_count = 0
        self.parse_error_count = 0
        self.ignored_line_count = 0
        self.malformed_telemetry_count = 0

        self.publish_count = 0
        self.trajectory_publish_count = 0
        self.digital_twin_publish_count = 0
        self.publish_error_count = 0
        self.dropped_frame_count = 0

        self.queue_high_water = 0
        self.max_raw_line_bytes = 0

        # ==========================================================
        # TIMING DIAGNOSTICS
        # ==========================================================
        self.last_receive_monotonic = None
        self.last_valid_receive_monotonic = None
        self.last_publish_monotonic = None

        self.prev_rx_host_s = None
        self.prev_rx_source_us = None
        self.prev_pub_host_s = None
        self.prev_pub_source_us = None

        self.rx_host_max_ms = 0.0
        self.rx_source_max_ms = 0.0
        self.pub_host_max_ms = 0.0
        self.pub_source_max_ms = 0.0
        self.publish_work_max_ms = 0.0

        self.rx_host_gap20_count = 0
        self.rx_source_gap20_count = 0
        self.pub_host_gap20_count = 0
        self.pub_source_gap20_count = 0

        self._invalid_examples_logged = 0
        self._ignored_examples_logged = 0
        self._first_valid_logged = False
        self._last_status_time = time.monotonic()

        # ==========================================================
        # THREADS
        # ==========================================================
        self.uart_thread = threading.Thread(
            target=self.uart_reader,
            name='delta-uart-rx',
            daemon=True,
        )

        self.publisher_thread = threading.Thread(
            target=self.publisher_worker,
            name='delta-ros-publisher',
            daemon=True,
        )

        self.uart_thread.start()
        self.publisher_thread.start()

        self.get_logger().info('Delta UART Digital Twin node started')
        self.get_logger().info('Waiting for STM32 telemetry frames...')

    # ==============================================================
    # MESSAGE SCHEMA CHECK
    # ==============================================================
    def _validate_message_schema(self):
        dt = DigitalTwinState()

        required = (
            'timestamp_us',
            'encoder_pulse_1', 'encoder_pulse_2', 'encoder_pulse_3',
            'joint_angle_1_deg', 'joint_angle_2_deg', 'joint_angle_3_deg',
            'joint_angle_1_rad', 'joint_angle_2_rad', 'joint_angle_3_rad',
            'q1_cmd_rad', 'q2_cmd_rad', 'q3_cmd_rad',
            'trajectory_index', 'trajectory_time_s', 'trajectory_state',
            'cycle_active', 'cycle_state', 'motion_active',
            'move_id', 'move_done_id', 'move_step_id',
            'move_start_us', 'move_finish_us',
            'cycle_id', 'cycle_done_id',
            'cycle_start_us', 'cycle_finish_us',
            'robot_state',
        )

        missing = [name for name in required if not hasattr(dt, name)]

        if missing:
            raise RuntimeError(
                'delta_msgs/DigitalTwinState is older than the 26-field '
                'bridge. Missing fields: ' + ', '.join(missing) + '. '
                'Rebuild delta_msgs before running delta_ros.'
            )

    # ==============================================================
    # CP210x DETECTION
    # ==============================================================

    def find_cp210x_port(self):

        ports = serial.tools.list_ports.comports()

        self.get_logger().info(
            'Scanning USB serial devices...'
        )

        for port in ports:

            self.get_logger().info(
                f'Found: {port.device} | '
                f'{port.description} | '
                f'VID={port.vid} PID={port.pid}'
            )

            if (
                port.vid == 0x10C4
                and port.pid == 0xEA60
            ):

                return port.device

        return None

    # ==============================================================
    # PARSE LEGACY ENC FRAME
    #
    # STM32:
    #
    # ENC,timestamp_us,pulse1,pulse2,pulse3,
    #     angle1_deg,angle2_deg,angle3_deg
    #
    # angle1/2/3 are REAL encoder arm angles for:
    #   angle1 -> CH1
    #   angle2 -> CH2
    #   angle3 -> CH3
    #
    # This format has NO command-side information.
    # It is kept only for backward compatibility while firmware is
    # being upgraded.
    # ==============================================================

    def parse_enc_line(self, line):

        try:

            line = line.strip()

            if not line.startswith('ENC,'):
                return None

            parts = line.split(',')

            if len(parts) != 8:
                self.parse_error_count += 1
                return None

            timestamp_us = int(parts[1])

            pulse1 = int(parts[2])
            pulse2 = int(parts[3])
            pulse3 = int(parts[4])

            angle1_deg = float(parts[5])
            angle2_deg = float(parts[6])
            angle3_deg = float(parts[7])

            angle1_rad = math.radians(
                angle1_deg
            )

            angle2_rad = math.radians(
                angle2_deg
            )

            angle3_rad = math.radians(
                angle3_deg
            )

            return {
                'frame_type': 'ENC',
                'has_command': False,

                'timestamp_us': timestamp_us,

                'pulse1': pulse1,
                'pulse2': pulse2,
                'pulse3': pulse3,

                'angle1_deg': angle1_deg,
                'angle2_deg': angle2_deg,
                'angle3_deg': angle3_deg,

                'angle1_rad': angle1_rad,
                'angle2_rad': angle2_rad,
                'angle3_rad': angle3_rad,

                # Host-side receive time is diagnostic only.
                # Digital Twin synchronization uses MCU timestamp_us.
                'receive_time': time.monotonic()
            }

        except (ValueError, TypeError):

            self.parse_error_count += 1

            return None

    # ==============================================================
    # PARSE SYNCHRONIZED DIGITAL-TWIN FRAME
    #
    # Current STM32 format (Move Lifecycle extension):
    #
    # DT,timestamp_us,
    #    pulse1,pulse2,pulse3,
    #    angle1_deg,angle2_deg,angle3_deg,
    #    q1_cmd_deg,q2_cmd_deg,q3_cmd_deg,
    #    trajectory_index,trajectory_time_s,trajectory_state,
    #    cycle_active,cycle_state,motion_active,
    #    move_id,move_done_id,move_step_id,
    #    move_start_us,move_finish_us,
    #    cycle_id,cycle_done_id,cycle_start_us,cycle_finish_us
    #
    # Backward compatibility:
    #   The previous 14-field DT frame is still accepted.  New Move
    #   Lifecycle fields are then published as zero, which lets the ROS
    #   side be upgraded before the STM32 firmware is flashed.
    #
    # IMPORTANT
    # ---------
    # REAL encoder fields:
    #   angle1 = physical CH1
    #   angle2 = physical CH2
    #   angle3 = physical CH3
    #
    # COMMAND fields are ALREADY in mathematical Delta order:
    #   q1_cmd = theta1
    #   q2_cmd = theta2
    #   q3_cmd = theta3
    #
    # Physical actuator mapping remains inside STM32:
    #   CH1 <- theta2
    #   CH2 <- theta3
    #   CH3 <- theta1
    #
    # Therefore the ROS bridge MUST NOT remap q1/q2/q3 again.
    # ==============================================================

    def parse_dt_line(self, line):

        try:

            line = line.strip()

            if not line.startswith('DT,'):
                return None

            parts = line.split(',')

            # Legacy DT frame: 14 comma-separated fields including "DT".
            # Move-Lifecycle frame: 22 fields including "DT".
            # Current Move+Cycle Lifecycle frame: 26 fields including "DT".
            if len(parts) not in (14, 22, 26):
                self.parse_error_count += 1
                return None

            timestamp_us = int(parts[1])

            # ------------------------------------------------------
            # REAL ROBOT / ENCODER
            # ------------------------------------------------------

            pulse1 = int(parts[2])
            pulse2 = int(parts[3])
            pulse3 = int(parts[4])

            angle1_deg = float(parts[5])
            angle2_deg = float(parts[6])
            angle3_deg = float(parts[7])

            angle1_rad = math.radians(
                angle1_deg
            )

            angle2_rad = math.radians(
                angle2_deg
            )

            angle3_rad = math.radians(
                angle3_deg
            )

            # ------------------------------------------------------
            # STM32 INSTANTANEOUS COMMAND POSITION
            # Mathematical joint order q1,q2,q3
            # ------------------------------------------------------

            q1_cmd_deg = float(parts[8])
            q2_cmd_deg = float(parts[9])
            q3_cmd_deg = float(parts[10])

            q1_cmd_rad = math.radians(
                q1_cmd_deg
            )

            q2_cmd_rad = math.radians(
                q2_cmd_deg
            )

            q3_cmd_rad = math.radians(
                q3_cmd_deg
            )

            # ------------------------------------------------------
            # TRAJECTORY-MANAGER METADATA
            # ------------------------------------------------------

            trajectory_index = int(parts[11])

            trajectory_time_s = float(
                parts[12]
            )

            trajectory_state = int(parts[13])

            # ------------------------------------------------------
            # PICK/PLACE MOVE LIFECYCLE METADATA
            #
            # Defaults keep the bridge compatible with the previous
            # 14-field STM32 firmware during the upgrade sequence.
            # ------------------------------------------------------

            cycle_active = 0
            cycle_state = 0
            motion_active = 0

            move_id = 0
            move_done_id = 0
            move_step_id = 0

            move_start_us = 0
            move_finish_us = 0

            cycle_id = 0
            cycle_done_id = 0
            cycle_start_us = 0
            cycle_finish_us = 0

            if len(parts) in (22, 26):

                cycle_active = int(parts[14])
                cycle_state = int(parts[15])
                motion_active = int(parts[16])

                move_id = int(parts[17])
                move_done_id = int(parts[18])
                move_step_id = int(parts[19])

                move_start_us = int(parts[20])
                move_finish_us = int(parts[21])

            if len(parts) == 26:
                cycle_id = int(parts[22])
                cycle_done_id = int(parts[23])
                cycle_start_us = int(parts[24])
                cycle_finish_us = int(parts[25])

            # ------------------------------------------------------
            # RANGE / SANITY VALIDATION
            # ------------------------------------------------------

            if timestamp_us < 0 or timestamp_us > 0xFFFFFFFFFFFFFFFF:
                self.parse_error_count += 1
                return None

            if trajectory_index < 0 or trajectory_index > 65535:
                self.parse_error_count += 1
                return None

            if trajectory_state < 0 or trajectory_state > 255:
                self.parse_error_count += 1
                return None

            if cycle_active not in (0, 1):
                self.parse_error_count += 1
                return None

            if cycle_state < 0 or cycle_state > 255:
                self.parse_error_count += 1
                return None

            if motion_active not in (0, 1):
                self.parse_error_count += 1
                return None

            if move_id < 0 or move_id > 0xFFFFFFFF:
                self.parse_error_count += 1
                return None

            if move_done_id < 0 or move_done_id > 0xFFFFFFFF:
                self.parse_error_count += 1
                return None

            if move_step_id < 0 or move_step_id > 255:
                self.parse_error_count += 1
                return None

            if move_start_us < 0 or move_start_us > 0xFFFFFFFFFFFFFFFF:
                self.parse_error_count += 1
                return None

            if move_finish_us < 0 or move_finish_us > 0xFFFFFFFFFFFFFFFF:
                self.parse_error_count += 1
                return None

            if cycle_id < 0 or cycle_id > 0xFFFFFFFF:
                self.parse_error_count += 1
                return None

            if cycle_done_id < 0 or cycle_done_id > 0xFFFFFFFF:
                self.parse_error_count += 1
                return None

            if cycle_start_us < 0 or cycle_start_us > 0xFFFFFFFFFFFFFFFF:
                self.parse_error_count += 1
                return None

            if cycle_finish_us < 0 or cycle_finish_us > 0xFFFFFFFFFFFFFFFF:
                self.parse_error_count += 1
                return None

            return {
                'frame_type': 'DT',
                'has_command': True,

                'timestamp_us': timestamp_us,

                'pulse1': pulse1,
                'pulse2': pulse2,
                'pulse3': pulse3,

                'angle1_deg': angle1_deg,
                'angle2_deg': angle2_deg,
                'angle3_deg': angle3_deg,

                'angle1_rad': angle1_rad,
                'angle2_rad': angle2_rad,
                'angle3_rad': angle3_rad,

                'q1_cmd_deg': q1_cmd_deg,
                'q2_cmd_deg': q2_cmd_deg,
                'q3_cmd_deg': q3_cmd_deg,

                'q1_cmd_rad': q1_cmd_rad,
                'q2_cmd_rad': q2_cmd_rad,
                'q3_cmd_rad': q3_cmd_rad,

                'trajectory_index': trajectory_index,
                'trajectory_time_s': trajectory_time_s,
                'trajectory_state': trajectory_state,

                'cycle_active': cycle_active,
                'cycle_state': cycle_state,
                'motion_active': motion_active,

                'move_id': move_id,
                'move_done_id': move_done_id,
                'move_step_id': move_step_id,

                'move_start_us': move_start_us,
                'move_finish_us': move_finish_us,

                'cycle_id': cycle_id,
                'cycle_done_id': cycle_done_id,
                'cycle_start_us': cycle_start_us,
                'cycle_finish_us': cycle_finish_us,

                # Host-side receive time is diagnostic only.
                'receive_time': time.monotonic()
            }

        except (ValueError, TypeError):

            self.parse_error_count += 1

            return None

    # ==============================================================
    # PARSE ANY SUPPORTED ASCII TELEMETRY
    # ==============================================================

    def parse_telemetry_line(self, line):

        if line.startswith('DT,'):

            result = self.parse_dt_line(
                line
            )

            if result is not None:
                self.rx_dt_count += 1

            return result

        if line.startswith('ENC,'):

            result = self.parse_enc_line(
                line
            )

            if result is not None:
                self.rx_enc_count += 1

            return result

        # Other STM32 ASCII replies such as ACK, ERROR, TRJ, FW...
        # are intentionally ignored by this telemetry node.
        return None

    # ==============================================================
    # UART READER
    # ==============================================================
    def uart_reader(self):
        """Read complete STM32 ASCII lines in a dedicated thread.

        This deliberately uses pyserial.readline(), because the same method
        was verified with the direct UART arrival test and showed continuous
        ~10 ms source frames without >20 ms host gaps.
        """
        while self.running:
            try:
                raw = self.ser.readline()

                if not raw:
                    self._maybe_log_status()
                    continue

                host_now = time.monotonic()
                self.last_receive_monotonic = host_now
                self.raw_line_count += 1

                if len(raw) > self.max_raw_line_bytes:
                    self.max_raw_line_bytes = len(raw)

                # Hard safety bound: telemetry lines are far below 1024 B.
                if len(raw) > 1024:
                    self.malformed_telemetry_count += 1
                    self.parse_error_count += 1
                    if self._invalid_examples_logged < 5:
                        self._invalid_examples_logged += 1
                        self.get_logger().warn(
                            f'[RX_INVALID] oversized line: {len(raw)} bytes'
                        )
                    continue

                try:
                    line = raw.decode('ascii', errors='ignore').strip()
                except Exception as exc:
                    self.parse_error_count += 1
                    if self._invalid_examples_logged < 5:
                        self._invalid_examples_logged += 1
                        self.get_logger().warn(
                            f'[RX_INVALID] decode error: {exc}'
                        )
                    continue

                if not line:
                    continue

                parse_before = self.parse_error_count
                result = self.parse_telemetry_line(line)

                if result is None:
                    if line.startswith('DT,') or line.startswith('ENC,'):
                        self.malformed_telemetry_count += 1

                        # parse_dt_line()/parse_enc_line() normally increments
                        # parse_error_count itself. Protect against an invalid
                        # frame path that returns None without incrementing it.
                        if self.parse_error_count == parse_before:
                            self.parse_error_count += 1

                        if self._invalid_examples_logged < 5:
                            self._invalid_examples_logged += 1
                            fields = len(line.split(','))
                            preview = line[:220]
                            self.get_logger().warn(
                                f'[RX_INVALID] fields={fields} line={preview}'
                            )
                    else:
                        self.ignored_line_count += 1
                        if self._ignored_examples_logged < 3:
                            self._ignored_examples_logged += 1
                            self.get_logger().info(
                                f'[UART_REPLY] {line[:220]}'
                            )

                    self._maybe_log_status()
                    continue

                # Stamp the diagnostic receive time at the actual serial read,
                # not after numeric parsing.
                result['receive_time'] = host_now

                self.rx_frame_count += 1
                self.last_valid_receive_monotonic = host_now

                self._update_rx_timing(result, host_now)

                if not self._first_valid_logged:
                    self._first_valid_logged = True
                    self.get_logger().info(
                        '[FIRST_TELEMETRY] '
                        f"type={result['frame_type']} "
                        f"timestamp_us={result['timestamp_us']} "
                        f'raw_fields={len(line.split(","))}'
                    )

                self._queue_frame(result)
                self._maybe_log_status()

            except serial.SerialException as exc:
                if self.running:
                    self.get_logger().error(f'UART reader error: {exc}')
                break

            except Exception as exc:
                if self.running:
                    self.get_logger().error(
                        f'UART reader unexpected error: {type(exc).__name__}: {exc}'
                    )
                time.sleep(0.05)

    def _queue_frame(self, frame):
        try:
            self.frame_queue.put_nowait(frame)

        except queue.Full:
            # Preserve the newest physical state if downstream stalls.
            try:
                self.frame_queue.get_nowait()
                self.frame_queue.task_done()
            except queue.Empty:
                pass

            self.dropped_frame_count += 1

            try:
                self.frame_queue.put_nowait(frame)
            except queue.Full:
                self.dropped_frame_count += 1
                return

        qsize = self.frame_queue.qsize()
        if qsize > self.queue_high_water:
            self.queue_high_water = qsize

    def _update_rx_timing(self, frame, host_now):
        if frame.get('frame_type') != 'DT':
            return

        src_us = int(frame['timestamp_us'])

        if self.prev_rx_host_s is not None:
            host_dt_ms = (host_now - self.prev_rx_host_s) * 1000.0
            src_dt_ms = (src_us - self.prev_rx_source_us) / 1000.0

            self.rx_host_max_ms = max(self.rx_host_max_ms, host_dt_ms)
            self.rx_source_max_ms = max(self.rx_source_max_ms, src_dt_ms)

            if host_dt_ms > 20.0:
                self.rx_host_gap20_count += 1
                self.get_logger().warn(
                    '[RX_HOST_GAP] '
                    f'host_dt={host_dt_ms:.3f} ms | '
                    f'source_dt={src_dt_ms:.3f} ms | '
                    f'queue={self.frame_queue.qsize()}'
                )

            if src_dt_ms > 20.0:
                self.rx_source_gap20_count += 1
                self.get_logger().warn(
                    '[RX_SOURCE_GAP] '
                    f'source_dt={src_dt_ms:.3f} ms | '
                    f'host_dt={host_dt_ms:.3f} ms | '
                    f'timestamp_us={src_us}'
                )

        self.prev_rx_host_s = host_now
        self.prev_rx_source_us = src_us

    # ==============================================================
    # ROS PUBLISHER THREAD
    # ==============================================================
    def publisher_worker(self):
        while self.running:
            try:
                try:
                    frame = self.frame_queue.get(timeout=0.10)
                except queue.Empty:
                    self._maybe_log_status()
                    continue

                pub_now = time.monotonic()
                self._update_publish_timing(frame, pub_now)

                t0 = time.monotonic()
                try:
                    self.publish_frame(frame)
                except Exception as exc:
                    self.publish_error_count += 1
                    self.get_logger().error(
                        '[PUBLISH_ERROR] '
                        f'{type(exc).__name__}: {exc} | '
                        f"timestamp_us={frame.get('timestamp_us', -1)}"
                    )
                finally:
                    work_ms = (time.monotonic() - t0) * 1000.0
                    if work_ms > self.publish_work_max_ms:
                        self.publish_work_max_ms = work_ms
                    self.frame_queue.task_done()

                self._maybe_log_status()

            except Exception as exc:
                if self.running:
                    self.publish_error_count += 1
                    self.get_logger().error(
                        f'Publisher worker error: {type(exc).__name__}: {exc}'
                    )
                time.sleep(0.05)

    def _update_publish_timing(self, frame, pub_now):
        if frame.get('frame_type') != 'DT':
            return

        src_us = int(frame['timestamp_us'])

        if self.prev_pub_host_s is not None:
            host_dt_ms = (pub_now - self.prev_pub_host_s) * 1000.0
            src_dt_ms = (src_us - self.prev_pub_source_us) / 1000.0

            self.pub_host_max_ms = max(self.pub_host_max_ms, host_dt_ms)
            self.pub_source_max_ms = max(self.pub_source_max_ms, src_dt_ms)

            if host_dt_ms > 20.0:
                self.pub_host_gap20_count += 1
                self.get_logger().warn(
                    '[ROS_PUB_GAP] '
                    f'host_dt={host_dt_ms:.3f} ms | '
                    f'source_dt={src_dt_ms:.3f} ms | '
                    f'queue={self.frame_queue.qsize()}'
                )

            if src_dt_ms > 20.0:
                self.pub_source_gap20_count += 1

        self.prev_pub_host_s = pub_now
        self.prev_pub_source_us = src_us

    # ==============================================================
    # PUBLISH ONE FRAME
    # ==============================================================
    def publish_frame(self, frame):
        # One ROS time for every ROS message derived from this STM32 frame.
        publish_time = self.get_clock().now().to_msg()

        # ----------------------------------------------------------
        # JointState: established physical channel order CH1/CH2/CH3.
        # ----------------------------------------------------------
        joint_msg = JointState()
        joint_msg.header.stamp = publish_time
        joint_msg.name = ['joint_1', 'joint_2', 'joint_3']
        joint_msg.position = [
            frame['angle1_rad'],
            frame['angle2_rad'],
            frame['angle3_rad'],
        ]
        joint_msg.velocity = []
        joint_msg.effort = []
        self.joint_state_pub.publish(joint_msg)

        # ----------------------------------------------------------
        # RobotState
        # ----------------------------------------------------------
        state_msg = RobotState()
        state_msg.header.stamp = publish_time
        state_msg.timestamp_us = frame['timestamp_us']
        state_msg.encoder_pulse_1 = frame['pulse1']
        state_msg.encoder_pulse_2 = frame['pulse2']
        state_msg.encoder_pulse_3 = frame['pulse3']
        state_msg.joint_angle_1_deg = frame['angle1_deg']
        state_msg.joint_angle_2_deg = frame['angle2_deg']
        state_msg.joint_angle_3_deg = frame['angle3_deg']
        state_msg.joint_angle_1_rad = frame['angle1_rad']
        state_msg.joint_angle_2_rad = frame['angle2_rad']
        state_msg.joint_angle_3_rad = frame['angle3_rad']
        state_msg.robot_state = int(frame.get('cycle_state', 0))
        self.robot_state_pub.publish(state_msg)

        # ENC legacy has no command-side state.
        if not frame.get('has_command', False):
            self.publish_count += 1
            return

        # ----------------------------------------------------------
        # TrajectoryState
        # ----------------------------------------------------------
        traj_msg = TrajectoryState()
        traj_msg.header.stamp = publish_time
        traj_msg.timestamp_us = frame['timestamp_us']
        traj_msg.trajectory_index = frame['trajectory_index']
        traj_msg.trajectory_time_s = frame['trajectory_time_s']
        traj_msg.q1_cmd_rad = frame['q1_cmd_rad']
        traj_msg.q2_cmd_rad = frame['q2_cmd_rad']
        traj_msg.q3_cmd_rad = frame['q3_cmd_rad']
        traj_msg.trajectory_state = frame['trajectory_state']
        self.trajectory_state_pub.publish(traj_msg)
        self.trajectory_publish_count += 1

        # ----------------------------------------------------------
        # DigitalTwinState - SAME STM32 sample / timestamp_us.
        # ----------------------------------------------------------
        dt_msg = DigitalTwinState()
        dt_msg.header.stamp = publish_time
        dt_msg.timestamp_us = frame['timestamp_us']

        dt_msg.encoder_pulse_1 = frame['pulse1']
        dt_msg.encoder_pulse_2 = frame['pulse2']
        dt_msg.encoder_pulse_3 = frame['pulse3']

        dt_msg.joint_angle_1_deg = frame['angle1_deg']
        dt_msg.joint_angle_2_deg = frame['angle2_deg']
        dt_msg.joint_angle_3_deg = frame['angle3_deg']

        dt_msg.joint_angle_1_rad = frame['angle1_rad']
        dt_msg.joint_angle_2_rad = frame['angle2_rad']
        dt_msg.joint_angle_3_rad = frame['angle3_rad']

        dt_msg.q1_cmd_rad = frame['q1_cmd_rad']
        dt_msg.q2_cmd_rad = frame['q2_cmd_rad']
        dt_msg.q3_cmd_rad = frame['q3_cmd_rad']

        dt_msg.trajectory_index = frame['trajectory_index']
        dt_msg.trajectory_time_s = frame['trajectory_time_s']
        dt_msg.trajectory_state = frame['trajectory_state']

        dt_msg.cycle_active = frame['cycle_active']
        dt_msg.cycle_state = frame['cycle_state']
        dt_msg.motion_active = frame['motion_active']

        dt_msg.move_id = frame['move_id']
        dt_msg.move_done_id = frame['move_done_id']
        dt_msg.move_step_id = frame['move_step_id']
        dt_msg.move_start_us = frame['move_start_us']
        dt_msg.move_finish_us = frame['move_finish_us']

        dt_msg.cycle_id = frame['cycle_id']
        dt_msg.cycle_done_id = frame['cycle_done_id']
        dt_msg.cycle_start_us = frame['cycle_start_us']
        dt_msg.cycle_finish_us = frame['cycle_finish_us']

        dt_msg.robot_state = frame['cycle_state']

        self.digital_twin_state_pub.publish(dt_msg)
        self.digital_twin_publish_count += 1
        self.publish_count += 1

    # ==============================================================
    # STATUS / HEALTH REPORT
    # ==============================================================
    def _maybe_log_status(self, force=False):
        now = time.monotonic()
        if not force and (now - self._last_status_time) < self.status_period_s:
            return

        self._last_status_time = now

        raw_age = (
            -1.0
            if self.last_receive_monotonic is None
            else now - self.last_receive_monotonic
        )
        valid_age = (
            -1.0
            if self.last_valid_receive_monotonic is None
            else now - self.last_valid_receive_monotonic
        )

        self.get_logger().info(
            '[BRIDGE_STATUS] '
            f'raw={self.raw_line_count} | '
            f'valid={self.rx_frame_count} | '
            f'DT={self.rx_dt_count} | '
            f'ENC={self.rx_enc_count} | '
            f'published={self.publish_count} | '
            f'DTpub={self.digital_twin_publish_count} | '
            f'parse_err={self.parse_error_count} | '
            f'malformed={self.malformed_telemetry_count} | '
            f'ignored={self.ignored_line_count} | '
            f'queue={self.frame_queue.qsize()} | '
            f'queue_hi={self.queue_high_water} | '
            f'dropped={self.dropped_frame_count} | '
            f'pub_err={self.publish_error_count} | '
            f'raw_age={raw_age:.3f}s | '
            f'valid_age={valid_age:.3f}s | '
            f'rx_host_max={self.rx_host_max_ms:.3f}ms | '
            f'rx_src_max={self.rx_source_max_ms:.3f}ms | '
            f'pub_host_max={self.pub_host_max_ms:.3f}ms | '
            f'pub_work_max={self.publish_work_max_ms:.3f}ms | '
            f'rx_host_gap20={self.rx_host_gap20_count} | '
            f'rx_src_gap20={self.rx_source_gap20_count} | '
            f'pub_host_gap20={self.pub_host_gap20_count}'
        )

    # ==============================================================
    # UART COMMAND TX
    # ==============================================================

    def send_uart_command(self, command, source='ROS'):
        """Send one complete ASCII command line to STM32.

        Telemetry RX remains active on the same serial port.  Commands
        are terminated with CRLF because the STM32 command parser accepts
        line-oriented ASCII commands.
        """

        try:
            command = str(command).strip()

            if not command:
                self.get_logger().warn(
                    f'Ignored empty command from {source}'
                )
                return False

            # Prevent one ROS string from injecting multiple UART lines.
            if '\r' in command or '\n' in command:
                self.get_logger().error(
                    f'Rejected multi-line command from {source}'
                )
                self.tx_command_error_count += 1
                return False

            if len(command) > 512:
                self.get_logger().error(
                    f'Rejected overlength command from {source}'
                )
                self.tx_command_error_count += 1
                return False

            payload = (command + '\r\n').encode('ascii')

            with self.uart_tx_lock:
                if not self.ser.is_open:
                    raise serial.SerialException('UART is closed')

                written = self.ser.write(payload)

            if written != len(payload):
                self.get_logger().error(
                    f'UART short write: {written}/{len(payload)} bytes'
                )
                self.tx_command_error_count += 1
                return False

            self.tx_command_count += 1

            self.get_logger().info(
                f'TX[{source}] -> STM32: {command}'
            )

            return True

        except (serial.SerialException, serial.SerialTimeoutException) as exc:

            self.tx_command_error_count += 1

            self.get_logger().error(
                f'UART command TX error ({source}): {exc}'
            )

            return False

        except UnicodeEncodeError:

            self.tx_command_error_count += 1

            self.get_logger().error(
                f'Command from {source} contains non-ASCII characters'
            )

            return False

        except Exception as exc:

            self.tx_command_error_count += 1

            self.get_logger().error(
                f'Command TX error ({source}): {exc}'
            )

            return False

    # ==============================================================
    # RAW STRING COMMAND CALLBACK
    #
    # /delta/command (std_msgs/String) is the commissioning/debug path.
    # It forwards the command text without changing its semantics.
    # ==============================================================

    def command_callback(self, msg):

        self.send_uart_command(
            msg.data,
            source='/delta/command'
        )

    # ==============================================================
    # STRUCTURED CONTROL COMMAND CALLBACK
    #
    # /delta/control_command is the production / AI path.
    #
    # Existing STM32 commands are preserved for immediate compatibility:
    #   HOME                         -> HOME
    #   STOP                         -> STOP
    #   JOINT_TARGET (rad in ROS)    -> FK,q1_deg,q2_deg,q3_deg
    #   CARTESIAN_TARGET (mm in ROS) -> IK,x_mm,y_mm,z_mm
    #
    # New AI/correction/profile commands use the CMD,... UART protocol.
    # STM32 support for those CMD frames is added in the firmware step.
    # ==============================================================

    def control_command_callback(self, msg):

        try:
            command_type = int(msg.command_type)
            apply_policy = int(msg.apply_policy)
            command_id = int(msg.command_id)

            if apply_policy not in (
                ControlCommand.APPLY_WHEN_IDLE,
                ControlCommand.APPLY_NEXT_MOVE,
                ControlCommand.APPLY_NEXT_CYCLE
            ):
                self.get_logger().error(
                    f'Rejected ControlCommand id={command_id}: '
                    f'invalid apply_policy={apply_policy}'
                )
                return

            if command_type == ControlCommand.CMD_NONE:
                self.get_logger().warn(
                    f'Ignored ControlCommand id={command_id}: CMD_NONE'
                )
                return

            if command_type == ControlCommand.CMD_HOME:
                uart_command = 'HOME'

            elif command_type == ControlCommand.CMD_STOP:
                uart_command = 'STOP'

            elif command_type == ControlCommand.CMD_JOINT_TARGET:

                values = [
                    msg.target_q1_rad,
                    msg.target_q2_rad,
                    msg.target_q3_rad
                ]

                if not all(math.isfinite(v) for v in values):
                    raise ValueError('joint target contains NaN/Inf')

                # Existing STM32 FK command expects degrees.
                q1_deg = math.degrees(msg.target_q1_rad)
                q2_deg = math.degrees(msg.target_q2_rad)
                q3_deg = math.degrees(msg.target_q3_rad)

                uart_command = (
                    f'FK,{q1_deg:.6f},{q2_deg:.6f},{q3_deg:.6f}'
                )

            elif command_type == ControlCommand.CMD_CARTESIAN_TARGET:

                values = [
                    msg.target_x_mm,
                    msg.target_y_mm,
                    msg.target_z_mm
                ]

                if not all(math.isfinite(v) for v in values):
                    raise ValueError('Cartesian target contains NaN/Inf')

                uart_command = (
                    f'IK,{msg.target_x_mm:.6f},'
                    f'{msg.target_y_mm:.6f},'
                    f'{msg.target_z_mm:.6f}'
                )

            elif command_type == ControlCommand.CMD_SET_CORRECTION:

                values = [
                    msg.correction_q1_rad,
                    msg.correction_q2_rad,
                    msg.correction_q3_rad
                ]

                if not all(math.isfinite(v) for v in values):
                    raise ValueError('correction contains NaN/Inf')

                enabled = 1 if msg.correction_enabled else 0

                uart_command = (
                    f'CMD,CORR,{command_id},{apply_policy},{enabled},'
                    f'{msg.correction_q1_rad:.9g},'
                    f'{msg.correction_q2_rad:.9g},'
                    f'{msg.correction_q3_rad:.9g}'
                )

            elif command_type == ControlCommand.CMD_SET_PROFILE:

                values = [
                    msg.velocity_scale,
                    msg.acceleration_scale,
                    msg.jerk_scale
                ]

                if not all(math.isfinite(v) for v in values):
                    raise ValueError('profile contains NaN/Inf')

                if msg.profile_enabled and any(v <= 0.0 for v in values):
                    raise ValueError(
                        'enabled profile scales must be > 0'
                    )

                enabled = 1 if msg.profile_enabled else 0

                uart_command = (
                    f'CMD,PROF,{command_id},{apply_policy},{enabled},'
                    f'{msg.velocity_scale:.9g},'
                    f'{msg.acceleration_scale:.9g},'
                    f'{msg.jerk_scale:.9g}'
                )

            elif command_type == ControlCommand.CMD_AI_UPDATE:

                correction_values = [
                    msg.correction_q1_rad,
                    msg.correction_q2_rad,
                    msg.correction_q3_rad
                ]

                profile_values = [
                    msg.velocity_scale,
                    msg.acceleration_scale,
                    msg.jerk_scale
                ]

                ai_values = list(msg.ai_parameters)

                all_values = (
                    correction_values
                    + profile_values
                    + ai_values
                    + [msg.confidence]
                )

                if not all(math.isfinite(v) for v in all_values):
                    raise ValueError('AI update contains NaN/Inf')

                if (
                    msg.profile_enabled
                    and any(v <= 0.0 for v in profile_values)
                ):
                    raise ValueError(
                        'enabled AI profile scales must be > 0'
                    )

                if msg.confidence < 0.0 or msg.confidence > 1.0:
                    raise ValueError('confidence must be in [0, 1]')

                corr_enabled = 1 if msg.correction_enabled else 0
                prof_enabled = 1 if msg.profile_enabled else 0

                ai_text = ','.join(
                    f'{value:.9g}' for value in ai_values
                )

                uart_command = (
                    f'CMD,AI,{command_id},{apply_policy},'
                    f'{corr_enabled},{prof_enabled},'
                    f'{msg.correction_q1_rad:.9g},'
                    f'{msg.correction_q2_rad:.9g},'
                    f'{msg.correction_q3_rad:.9g},'
                    f'{msg.velocity_scale:.9g},'
                    f'{msg.acceleration_scale:.9g},'
                    f'{msg.jerk_scale:.9g},'
                    f'{ai_text},'
                    f'{int(msg.ai_model_version)},'
                    f'{msg.confidence:.9g}'
                )

            else:
                self.get_logger().error(
                    f'Rejected ControlCommand id={command_id}: '
                    f'unsupported command_type={command_type}'
                )
                return

            sent = self.send_uart_command(
                uart_command,
                source=(
                    f'/delta/control_command id={command_id} '
                    f'type={command_type}'
                )
            )

            if not sent:
                return

        except (ValueError, TypeError) as exc:

            self.get_logger().error(
                f'Rejected ControlCommand: {exc}'
            )

        except Exception as exc:

            self.get_logger().error(
                f'ControlCommand callback error: {exc}'
            )

    # ==============================================================
    # SHUTDOWN
    # ==============================================================
    def destroy_node(self):
        self.running = False

        # Closing the serial port unblocks readline() immediately.
        try:
            if hasattr(self, 'ser') and self.ser.is_open:
                self.ser.close()
        except Exception:
            pass

        try:
            if hasattr(self, 'uart_thread') and self.uart_thread.is_alive():
                self.uart_thread.join(timeout=1.0)
        except Exception:
            pass

        try:
            if (
                hasattr(self, 'publisher_thread')
                and self.publisher_thread.is_alive()
            ):
                self.publisher_thread.join(timeout=1.0)
        except Exception:
            pass

        try:
            self._maybe_log_status(force=True)
        except Exception:
            pass

        super().destroy_node()


# ==================================================================
# MAIN
# ==================================================================
def main(args=None):
    rclpy.init(args=args)

    node = None
    executor = None

    try:
        node = EncoderUARTNode()

        # Command subscriptions use the executor. Telemetry RX and publish
        # are deliberately independent background workers.
        executor = MultiThreadedExecutor(num_threads=2)
        executor.add_node(node)
        executor.spin()

    except KeyboardInterrupt:
        pass

    except Exception as exc:
        print(f'Node error: {type(exc).__name__}: {exc}')

    finally:
        if executor is not None:
            try:
                executor.shutdown(timeout_sec=1.0)
            except Exception:
                pass

        if node is not None:
            try:
                node.destroy_node()
            except Exception:
                pass

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
