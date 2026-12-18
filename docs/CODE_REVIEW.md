# Code review (December 2026)

Review of the `v1.0.0-rc1` tree done while translating the sources to English. **No behaviour was changed**: the findings below are recorded for the authors to decide on. Line numbers refer to this commit.

Severity: **High** = can move the robot unexpectedly or damage it; **Medium** = wrong result or feature that does not work; **Low** = maintenance.

## Firmware (`firmware/stm32/Core/Src`)

| # | Severity | Where | Finding | Suggested fix |
|---|---|---|---|---|
| F1 | High | `main.c:1504`, `trajectory.c:154-164` | The joint range is ±45° (confirmed by the authors). `Move_To_Angles` and the IK path clamp joint commands only above +30°, and nothing enforces −45°, so a bad FK command or trajectory sample can drive an arm into the frame. | Add a −45° lower clamp and reject, rather than clamp, out-of-range trajectory samples. Check whether the +30° upper clamp should stay (it is the angle at encoder count 0, the homing index position) or become +45°. |
| F2 | High | `main.c:1269-1310` (EXTI) | A limit switch during normal motion stops only its own axis; the other two keep moving and `is_running` stays 1. | Treat any limit switch outside homing as a full stop (same code path as the STOP button). |
| F3 | Low | `main.c` EXTI (PD1) | The STOP button is wired in hardware as the emergency stop (confirmed by the authors); the firmware also reacts to it on PD1. The `STOP` serial command is software only. | No change needed. Optionally route the stop signal to the TIM1 break input (PB12, already configured) so pulse output is cut in hardware too. |
| F4 | Medium | `main.c:381` | `HAL_UART_ErrorCallback` clears the TX-active flag on any USART1 error, including RX-only errors, which can restart a DMA transfer that is still running and resend a frame. | Only clear TX state for TX/DMA errors; clear RX errors separately. |
| F5 | Medium | `main.c:2741` | `Set_Servo_Angle` writes PWM to TIM4 CH2, but TIM4 is configured as the axis-3 encoder. The gripper servo therefore probably never moves (calls are commented out in the cycle). | Move the gripper PWM to a free timer channel and update the `.ioc`. |
| F6 | Medium | `trajectory.c:724` (pick-and-place cycle delay) | Delays compare `HAL_GetTick() < deadline`, which fails when the 32-bit millisecond tick wraps (after about 49.7 days of uptime). | Use `(int32_t)(HAL_GetTick() - deadline) < 0`. |
| F7 | Low | `main.c` telemetry | In the `DT` frame, encoder angles are in physical channel order while `q_cmd` is in mathematical order. Consumers must know this. | Documented in `MANUAL.md` §5.1; consider one order in a future protocol version. |
| F8 | Low | `main.c:1237-1265` | The buzzer beeps on every encoder index pulse when the cycle is not running. | Beep only during homing. |
| F9 | Low | `main.c:2024` | `TrajectoryCommand_StateString` is unused (the only compiler warning). | Remove or use it in `TRJGET`. |
| F10 | Low | `main.c` START handler | Many commented-out test scenarios (circle, line, triangle, square). | Move them behind a compile-time option or delete. |
| F11 | Low | `codeTest.ioc` | The `.ioc` predates R2 (USART1 TX DMA, NVIC). | Re-save the `.ioc` from the R2 configuration so CubeMX regeneration is safe. |

## MATLAB GUI (`matlab/SIMULINK/app/DeltaRobotGUI.m`)

The GUI targets firmware R1 and is not usable with R2 without changes.

| # | Severity | Finding |
|---|---|---|
| G1 | Medium | Baud list stops at 115200 (default 115200, lines 3854-3860); firmware R2 uses 460800. |
| G2 | Medium | Expects `POS`/`ACT`/`FEEDBACK`, `READY` and `HOMEOK` replies (lines 562-611) that R2 does not send. |
| G3 | Medium | Default model `banDiChuyen_tichhop1` (line 132) is not in the release. |
| G4 | Low | `DISCONNECT` button is never re-enabled after connecting (line 1890). |
| G5 | Low | Sends CR/LF and configures the serial callback twice. |
| G6 | Low | X jog buttons are labelled the wrong way round; the θ2/θ3 IK output fields sit next to the wrong labels. |
| G7 | Low | The "compute IK first" check never triggers; the HOME packet can be throttled; errors after HOME are not caught; `Image2` is placed off-screen. |

## MATLAB scripts and pipelines

| # | Severity | Finding |
|---|---|---|
| M1 | Medium | `PREPARE_AI_DATASET.m` defines the error as `q_cmd − q_actual`, while `data/README.md` says "actual − command". One of the two must change before the numbers are quoted. |
| M2 | Low | `PREPARE_AI_DATASET.m` writes its `.mat` output into the data folder; write to `output/` instead. |
| M3 | Low | `Delta_Reference_Trajectory.m` applies a channel mapping that is then undone; it can be simplified. |
| M4 | Low | `pipelines/hil_validation` targets the model `banDiChuyen_ROS_FIXSUBCRIBER`, which is not released. |
| M5 | Low | `TOOLS/ROS2_MATLAB_MSG_GENERATION/fix_ros2genmsg_delta.m:30,33` hard-codes Windows SDK and Visual Studio paths. |
| M6 | Medium | `run_results/HELIX_CONFIG.m:6` sets the helix start at z = −290 mm; the experiment used z = −296 mm. Kept at −290 mm by the authors' decision; documented in `KNOWN_ISSUES.md`. |

## ROS 2 and Python

| # | Severity | Finding |
|---|---|---|
| P1 | Low | `ros2_ws/tools/delta_ik_generate.py:235` refers to a file that is not in the repository. |
| P2 | Low | `package.xml` maintainers and `CITATION.cff` authors are still TODO. |

## Security and privacy scan

- No API keys, passwords, tokens or private keys were found.
- Personal data: student names appear in the KiCad title blocks (`hardware/pcb/kicad/*.kicad_sch`) and in `tools/assemble_release.py` (source folder names). Confirm the team agrees to publication, or remove the names.
- `delta_robot_reference.urdf` keeps the third-party exporter's notice, including its author's e-mail; this is part of the tool's licence header.
- `tools/assemble_release.py` contains the original Dropbox folder names (in Vietnamese) as data paths; they are needed only on the original machine.

## Not verified

Keil build and link, flashing, `colcon build`, MATLAB/Simulink runs and any test on the robot.
