# Robot Delta Digital Twin: User Manual

This manual explains how to build, flash, run and operate the Delta robot platform in this repository. It covers the STM32 controller firmware, the serial command interface, the ROS 2 bridge, the MATLAB/Simulink twin and the legacy MATLAB GUI.

> **Read the [Safety](#8-operating-safety) section before powering the robot.** The joint range is ±45°, but the firmware does not enforce the lower limit; check every joint command.

Contents

1. [System overview](#1-system-overview)
2. [Hardware and wiring reference](#2-hardware-and-wiring-reference)
3. [Getting the full source tree](#3-getting-the-full-source-tree)
4. [Firmware: build and flash](#4-firmware-build-and-flash)
5. [Serial interface (USART1)](#5-serial-interface-usart1)
6. [ROS 2 bridge and visualisation](#6-ros-2-bridge-and-visualisation)
7. [MATLAB / Simulink twin and GUI](#7-matlab--simulink-twin-and-gui)
8. [Operating safety](#8-operating-safety)
9. [Troubleshooting](#9-troubleshooting)
10. [What has and has not been tested](#10-what-has-and-has-not-been-tested)

---

## 1. System overview

```
 +-------------------+   USART1 460800 8N1    +-------------------------+
 | STM32F407VGT6     | <--------------------> | PC: ROS 2 Humble bridge |
 | firmware R2       |   ASCII commands,      | (delta_bridge)          |
 | 100 Hz DT frames  |   binary trajectories  +-----------+-------------+
 +----+---------+----+                                    | /delta/* topics
      | step/dir|encoders                                 v
 +----v---------+----+                         +-------------------------+
 | 3 x Panasonic     |                         | RViz2 twin, MATLAB /    |
 | MINAS A4 drives   |                         | Simulink / Simscape twin|
 +-------------------+                         +-------------------------+
```

- **Controller** (`firmware/stm32/`): generates step pulses for three servo drives, reads three incremental encoders, runs homing, point-to-point, linear and pick-and-place motions, plays back binary joint trajectories, and streams a 26-field telemetry frame (`DT,...`) at 100 Hz.
- **ROS 2** (`ros2_ws/`): `delta_bridge` turns the serial link into ROS 2 topics; `delta_description` and `delta_digital_twin` show the robot in RViz2.
- **MATLAB** (`matlab/`): kinematics, workspace, trajectory generation, a ROS-connected Simulink twin, offline Simscape models, and the learned (TCN) position-error model.

Geometry used everywhere (mm): base radius `R_BASE = 94.0`, end-effector radius `R_END = 37.5`, upper arm `L1 = 180.28`, lower arm `L2 = 382.0`, tool offset `TOOL_OFFSET_Z = 32.0`. `python tools/verify_release.py` checks that MATLAB, STM32 and ROS 2 agree.

## 2. Hardware and wiring reference

MCU: STM32F407VGT6 (HSE crystal, SWD on PA13/PA14). Pin assignment from `firmware/stm32/codeTest.ioc` and `main.c`:

| Function | Axis 1 (CH1) | Axis 2 (CH2) | Axis 3 (CH3) |
|---|---|---|---|
| Step pulse (TIM1 output compare) | PE9 (TIM1_CH1) | PE11 (TIM1_CH2) | PE13 (TIM1_CH3) |
| Direction | PE10 | PE12 | PE14 |
| Encoder A/B | PA6/PA7 (TIM3) | PA0/PA1 (TIM5) | PD12/PD13 (TIM4) |
| Encoder Z (index), EXTI | PC6 | PC7 | PC8 |
| Limit switch, EXTI | PC10 | PB13 | PB14 |
| Axis status LED | PD8 | PD9 | PD10 |

| Other | Pin |
|---|---|
| USART1 TX / RX (PC link, 460800 8N1, TX via DMA2 Stream7) | PA9 / PA10 |
| USART2 (9600 baud) | see `.ioc` |
| START / STOP / RESET buttons (EXTI, 200 ms debounce); STOP is the hardware-wired emergency stop | PC11 / PD1 / PD2 |
| Buzzer | PB3 |
| LEDs green / red / yellow | PE0 / PE1 / PE2 |
| Red tower lamp (on = stopped/error) | PD11 |
| Heartbeat output | PD7 |
| TIM1 break input | PB12 |

Channel mapping: the firmware's kinematics work in "mathematical" joint order θ1, θ2, θ3. The physical channels are wired as **CH1 ← θ2, CH2 ← θ3, CH3 ← θ1**. The mapping is applied once inside the firmware; send commands in mathematical order.

Joint angle from encoder count: `angle_deg = 30 − count / 10000 · 36` (10 000 pulses per motor revolution, gear ratio 10). Homing sets the count so that the home pose is 8333 pulses from the index mark.

PCB schematics, BOM and drawings are in `hardware/` (KiCad 7+).

## 3. Getting the full source tree

The git repository holds the text sources. Large or third-party files (ST HAL drivers, data CSVs, STEP/STL meshes, figures, the trained model) are added by a script run on the machine that holds the original project folder:

```bash
python tools/assemble_release.py --src "<path to the original project folder>" --dest . --dry-run
python tools/assemble_release.py --src "<path to the original project folder>" --dest .
python tools/verify_release.py --assets
```

Without that folder you can still get the ST drivers from ST: install STM32Cube FW_F4 V1.28.3 and copy its `Drivers/STM32F4xx_HAL_Driver` and `Drivers/CMSIS` into `firmware/stm32/Drivers/`.

Binary files (`*.slx`, `*.mat`, `*.STEP`, `*.STL`) are tracked with Git LFS (see `.gitattributes`). Run `git lfs install` once before cloning.

## 4. Firmware: build and flash

Requirements: Keil MDK-ARM 5 (ARM Compiler 5 or 6 as set in the project), an ST-LINK probe, STM32CubeMX 6.x only if you change peripherals.

1. Make sure `firmware/stm32/Drivers/` exists (section 3).
2. Open `firmware/stm32/MDK-ARM/codeTest.uvprojx` in Keil. The project keeps its original name `codeTest` because Keil and CubeMX files reference it.
3. **Build** (F7), then **Download** (F8) with the ST-LINK connected to SWD.
4. Open a serial terminal on the USB-UART at **460800 8N1** and send `PING`. The reply is `PONG`. Send `DTSTAT` to read the telemetry counters.

About CubeMX: the `.ioc` file predates firmware R2. R2 added the USART1 TX DMA and NVIC priority changes directly in code (see `firmware/stm32/docs/R2_STABLE_100HZ_NOTES.md`). If you press *Generate Code*, diff `main.c`, `stm32f4xx_hal_msp.c` and `stm32f4xx_it.c` afterwards and restore anything that was lost. All hand-written initialisation is inside `USER CODE` blocks.

Compile check without Keil: the sources compile with `arm-none-eabi-gcc` (`-mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx`) against the ST HAL and CMSIS headers. This is a syntax check only; the release is built and linked with Keil.

### Start-up behaviour

After reset the firmware initialises the peripherals, starts the 100 Hz telemetry and waits. It does **not** home by itself.

- **RESET button** or the `HOME` command: home all three axes (move up to the limit switch, reverse slowly, latch the encoder index, then move to the home pose). The buzzer reports a homing error.
- **START button** (only when idle and homed): starts the built-in pick-and-place cycle A → B → C → A.
- **STOP button** (emergency stop): the button is wired in hardware as the emergency stop. The firmware also reads it on PD1: it stops pulse output on all axes at once, cancels the cycle and any trajectory and turns on the red lamp. Motion resumes only on a new command.

## 5. Serial interface (USART1)

Commands are ASCII lines ending in `\n` or `\r`. Angles in degrees, positions in millimetres, in the robot base frame (z is negative below the base).

| Command | Reply | Effect |
|---|---|---|
| `PING` | `PONG` | Link check |
| `DTSTAT` | `STAT,generated=…,telemetry_drop=…,sched_missed=…,txq_drop=…,txdma_err=…,rx_overflow=…,rx_err=…` | Telemetry and UART counters |
| `STOP` | `STOPPED` | Same firmware reaction as the STOP button (software only; it does not open the hardware emergency-stop circuit) |
| `HOME` | (none) | Homing sequence |
| `FK,t1,t2,t3` | `ACK_FK` | Move the joints to θ1, θ2, θ3 (deg, mathematical order) |
| `IK,x,y,z` | `ACK_IK` | Point-to-point move of the tool to (x, y, z) mm |
| `JOG,axis,value` | `ACK_JOG`, or `ERROR_JOG_OUT_OF_REACH` | Straight-line move by `value` mm along `X`, `Y` or `Z` from the current position |
| `TRJINFO` | `TRJINFO,id,sample_count,received,sample_time,duration,joint_unit,state` | State of the uploaded trajectory |
| `TRJSTART` | `TRJ_START` or `TRJ_NOT_READY` | Play back the uploaded trajectory |
| `TRJSTOP` | `TRJ_STOP` | Stop playback |
| `TRJGETIDX,n` | `TRJIDX,n,segment,q1,q2,q3` | Read sample `n` of the uploaded trajectory |
| `TRJGET` | `TRJ,index,time,q1,q2,q3,state` | Current playback sample |

Errors: `ERROR_PARSE_FAILED`, `ERROR_UNKNOWN_CMD`, `ERROR_CMD_OVERFLOW` (line too long), `TRJIDX_PARSE_ERROR`, `TRJIDX_OUT_OF_RANGE`. `DONE` is sent once each time the robot comes to rest after a move (it is also sent after a stop).

### 5.1 Telemetry frame (100 Hz)

```
DT,t_us,enc1,enc2,enc3,a1,a2,a3,q1_cmd,q2_cmd,q3_cmd,trj_index,trj_time_s,trj_state,
   cycle_active,cycle_state,motion_active,move_id,move_done_id,move_step_id,
   move_start_us,move_finish_us,cycle_id,cycle_done_id,cycle_start_us,cycle_finish_us
```

- `t_us`: DWT microsecond timestamp of the encoder sample.
- `enc1..3`, `a1..3`: encoder counts and joint angles (deg) in **physical channel order** (CH1, CH2, CH3).
- `q1_cmd..q3_cmd`: commanded joint angles (deg) in **mathematical order** (θ1, θ2, θ3). Note that the two groups use different orders.
- The remaining fields are trajectory playback status and move/cycle bookkeeping used by the twin and the logger.

### 5.2 Binary trajectory protocol v1

Used to upload a joint trajectory (up to 2048 samples) for exact playback. Defined in `firmware/stm32/Core/Inc/trajectory_protocol.h`.

```
[0xAA 0x55][header 15 B][payload][CRC16 2 B]       little-endian
header = version(1)=1, type(1), flags(1), trajectory_id(4),
         packet_seq(2), sample_start(2), sample_count(2), payload_length(2)
```

| Type | Code | Direction | Content |
|---|---|---|---|
| BEGIN | 0x01 | PC → MCU | Metadata: id, sample count, sample time, duration, units, segment count |
| DATA | 0x02 | PC → MCU | Up to 16 samples of 14 bytes: `uint16 segment_id, float q1, float q2, float q3` (deg, mathematical order) |
| END | 0x03 | PC → MCU | Closes the upload, carries a CRC32 over all samples |
| ACK | 0x80 | MCU → PC | Packet accepted |
| READY | 0x81 | MCU → PC | Trajectory complete and valid |
| ERROR | 0xFF | MCU → PC | Error code (bad version, type, sequence, length, CRC, metadata, overflow, total CRC, not ready, busy) |

CRC16 is CRC-16/MODBUS (init 0xFFFF, reflected polynomial 0xA001) over header and payload. After READY, send `TRJSTART`. The controller first moves to the first sample, then plays the samples at the given sample time. Do **not** send angles that are already channel-mapped; the firmware maps them once.

## 6. ROS 2 bridge and visualisation

Requirements: Ubuntu 22.04, ROS 2 Humble, `python3-serial`. On Windows, WSL2 with `usbipd-win` works.

```bash
cd ros2_ws
colcon build --symlink-install
source install/setup.bash
export DELTA_WS=$PWD
ros2 run delta_bridge encoder_uart_node --ros-args -p port:=/dev/ttyUSB0
```

Parameters: `port` (default `/dev/ttyUSB0`), `baudrate` (460800), `auto_detect_cp210x` (false), `queue_size` (1000), `status_period_s` (5.0).

| Topic | Type | Direction |
|---|---|---|
| `/delta/joint_states` | `sensor_msgs/JointState` | published |
| `/delta/robot_state` | `delta_msgs/RobotState` | published |
| `/delta/trajectory_state` | `delta_msgs/TrajectoryState` | published |
| `/delta/digital_twin_state` | `delta_msgs/DigitalTwinState` | published, ~100 Hz |
| `/delta/command` | `std_msgs/String` | subscribed; text is sent to the controller as a command (section 5) |
| `/delta/control_command` | `delta_msgs/ControlCommand` | subscribed |

```bash
ros2 topic hz /delta/digital_twin_state            # expect ~100 Hz
ros2 topic pub --once /delta/command std_msgs/String "data: 'PING'"
ros2 launch delta_description view_delta_twin.launch.py
```

WSL2: from an administrator PowerShell run `usbipd list`, then `usbipd attach --wsl --busid <BUSID>`.

Stand-alone tools in `ros2_ws/tools/` (run with `python3`): `delta_fk_check.py` / `delta_fk_verify.py` (kinematics checks), `delta_ik_generate.py` (IK trajectory generation), `delta_ik_move.py` (interactive moves over serial), `delta_live_trajectory.py`, `delta_twin_tf.py`, `hil_ros_logger_v4.py`. Each script prints its options with `--help` where it uses `argparse`.

## 7. MATLAB / Simulink twin and GUI

Requirements: MATLAB R2025a with Simulink, Simscape, Simscape Multibody, ROS Toolbox, Deep Learning Toolbox, Statistics and Machine Learning Toolbox.

```matlab
cd matlab
run('SETUP_PROJECT.m')         % adds paths; refuses to run if physical AI correction is on
run('VERIFY_GEOMETRY_SYNC.m')  % MATLAB vs STM32 geometry check
run('main.m')                  % kinematic checks + offline Simscape helix, output in output/main_runs/
run('main_circle.m')           % offline Simscape circle, output in output/circle_runs/
```

ROS-connected twin: generate the custom messages for MATLAB once with `matlab/TOOLS/ROS2_MATLAB_MSG_GENERATION/FIX_AND_RUN_ROS2GENMSG_DELTA.m` (Windows needs Visual Studio 2019 and Windows SDK 10.0.19041; edit the paths at the top of `fix_ros2genmsg_delta.m` if yours differ). Then open `SIMULINK/banDiChuyen_ROS_FINAL01_10_26_AI_CONTINUOUS_CYCLE.slx`. Model and data file names keep their original Vietnamese names (`banDiChuyen` = moving platform) because the models reference each other by name.

Learned error model: `PREPARE_AI_DATASET.m` then `TRAIN_AI_ERROR_MODELS.m` train classical regressors from `data/real_robot/valid/`. The released TCN model is the 2026-10-03 run (see `results/ai_tcn/`). Physical AI correction stays disabled (`AI_CONTINUOUS_CONFIG.physicalCorrectionEnable = false`).

### Legacy GUI

`matlab/SIMULINK/app/DeltaRobotGUI.m` is the English source of the App Designer GUI (FK/IK calculator, jog, simulation tab). `Recovered_DeltaRobot_GUI.mlapp` is the original binary app with a Vietnamese interface, kept for reference.

The GUI was written for the older R1 firmware and **does not work with firmware R2 as is**: its baud-rate list stops at 115200 (R2 uses 460800) and it waits for replies (`POS`, `READY`, `HOMEOK`) that R2 no longer sends. Use the serial commands in section 5 or the ROS 2 bridge instead. Details are in `docs/CODE_REVIEW.md`.

## 8. Operating safety

The robot moves fast and the arms can trap fingers. Follow these rules every time.

1. **Emergency stop.** The STOP button is the hardware-wired emergency stop. Keep it within reach and test it before each session. The `STOP` serial command and ROS 2 `/delta/command` only stop pulse generation in software; they are not a substitute for the button.
2. **Home before any motion.** Press RESET or send `HOME`, and stay clear of the arms while homing. Do not command FK/IK/JOG/trajectories before homing has finished.
3. **Joint limits.** The allowed joint range is ±45°. The firmware clamps joint commands only above +30° and does not enforce the −45° lower limit, so check every FK command and every uploaded trajectory before sending it. Reachability is checked for IK and JOG moves only.
4. **Limit switches.** During normal motion a limit switch stops only its own axis; the other axes keep going and the controller stays in the "running" state. Press STOP if a limit switch trips.
5. **Workspace.** Keep people out of the working envelope while the drives are enabled. Test new trajectories at low speed first, and in the Simscape model before the real robot.
6. **Physical AI correction** must stay off (`physicalCorrectionEnable = false`). It has not been validated on the robot.
7. **Do not regenerate CubeMX code** on a robot in use without checking the diff (section 4).
8. **Power off** the drives before touching the mechanism or the wiring.

## 9. Troubleshooting

| Symptom | Likely cause and fix |
|---|---|
| No reply to `PING` | Wrong baud rate (must be 460800), TX/RX swapped, or the USB-UART is not attached to WSL. |
| `ros2 topic hz` well below 100 Hz | Check `DTSTAT`: `telemetry_drop` or `txq_drop` rising means the PC side is not reading fast enough; `rx_err` means line noise. Use a short USB cable and a CP210x/FTDI adapter. |
| `TRJ_NOT_READY` | The upload is incomplete or failed its CRC. Check `TRJINFO` and resend. |
| `ERROR_JOG_OUT_OF_REACH` | Target outside the workspace; jog in smaller steps. |
| Homing beeps and stops | A limit switch or index pulse was not found; check the switch and encoder Z wiring for that axis. |
| GUI cannot connect | Expected with firmware R2, see section 7. |
| MATLAB cannot find the custom ROS messages | Run the ros2genmsg helper (section 7) and restart MATLAB. |

## 10. What has and has not been tested

Tested for this release (December 2026), without the robot:

- The firmware sources compile with `arm-none-eabi-gcc 13.2` against ST HAL, and the generated machine code of every source file is identical before and after the English translation and clean-up.
- All Python files compile, `tools/verify_release.py` passes, and comparison of the code token streams shows that only comments, user-facing strings and the GUI identifiers listed in `CHANGELOG.md` changed.

Not tested from this tree: the Keil build and link, flashing, `colcon build`, any MATLAB/Simulink run, the GUI, and anything on the physical robot. Please report results through the issue tracker.
