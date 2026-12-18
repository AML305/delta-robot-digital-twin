# Robot Delta Digital Twin

Open-source digital twin platform for a 3-DOF Delta parallel robot: STM32 motion firmware, a ROS 2 bridge and visualisation, a MATLAB/Simulink/Simscape Multibody twin, a learned (TCN) position-error model, the controller PCB (KiCad) and the mechanical drawings.

> Status: release candidate `v1.0.0-rc2`, prepared from the project snapshot of 3 October 2026 (firmware R2, 8 October 2026). It is the code and data behind the ICCAE 2027 submission. Build steps below were assembled from the original project notes and **have not yet been re-run on a clean machine**; see [docs/KNOWN_ISSUES.md](docs/KNOWN_ISSUES.md).

**Full instructions, the serial protocol and the safety rules are in [MANUAL.md](MANUAL.md).** A code review with open findings is in [docs/CODE_REVIEW.md](docs/CODE_REVIEW.md).

## Repository layout

```
firmware/stm32/      STM32F407VGT6 firmware (Keil MDK project + STM32CubeMX .ioc), R2 "stable 100 Hz"
ros2_ws/src/         ROS 2 Humble packages
  delta_msgs/          custom messages (DigitalTwinState, ControlCommand, RobotState, TrajectoryState)
  delta_bridge/        STM32 <-> ROS 2 UART bridge (460800 8N1, 100 Hz telemetry)
  delta_description/   URDF + meshes for RViz2
  delta_digital_twin/  Python kinematics / TF node
ros2_ws/tools/       stand-alone FK/IK, live-trajectory and TF scripts, HIL logger
matlab/              MATLAB + Simulink + Simscape twin (keeps the original MATLAB/ and SIMULINK/ layout)
  MATLAB/              kinematics, Jacobian, workspace, trajectory, AI data/training, real-time sync
  SIMULINK/            main ROS-connected twin model, smiData, CAD import reference,
                       legacy GUI (app/DeltaRobotGUI.m, written for firmware R1)
  run_results/         offline Simscape helix/circle models and helpers (used by main.m)
  pipelines/           calibration/shadow compensation, offline AI v2, HIL validation (reference)
  TOOLS/               ros2genmsg helper for the custom messages on Windows
hardware/            KiCad schematics + symbol library, interactive BOM, PCB STEP, 2D fabrication drawings
data/                real-robot cycle logs (CSV) and calibration tables
results/             training reports, figures and Simscape tracking results used in the paper
models/              pretrained TCN error model (2026-10-03 run)
docs/                architecture, reproduction notes, known issues, provenance
tools/               assemble_release.py (adds large/binary assets), verify_release.py (static checks)
```

Large binary assets (data CSVs, STEP/STL, STM32 HAL drivers, figures, model) are added by `tools/assemble_release.py`; see "Assembling the release" below.

## Requirements

| Part | Tested with (original development machine) |
|---|---|
| Controller | STM32F407VGT6, 3 × Panasonic MINAS A4 servo drives (step/dir), incremental encoders |
| Firmware | Keil MDK-ARM 5 (project `MDK-ARM/codeTest.uvprojx`), STM32CubeMX with STM32Cube FW_F4 V1.28.3 |
| ROS 2 | ROS 2 Humble on Ubuntu 22.04 (WSL2 on Windows was used), `python3-serial`, `usbipd-win` for USB passthrough |
| MATLAB | R2025a Update 1 with Simulink, Simscape, Simscape Multibody, ROS Toolbox, Deep Learning Toolbox, Statistics and Machine Learning Toolbox |
| ros2genmsg on Windows | Visual Studio 2019 (MSVC 14.29) + Windows SDK 10.0.19041.0 |

## Quick start

### 1. Firmware

```text
1. Run tools/assemble_release.py once so firmware/stm32/Drivers/ exists (ST HAL + CMSIS).
2. Open firmware/stm32/MDK-ARM/codeTest.uvprojx in Keil, Build, Flash.
3. USART1 (PA9/PA10) runs at 460800 8N1. Send "DTSTAT" to read the telemetry counters.
```

Do **not** press "Generate Code" in CubeMX without diffing afterwards: the R2 DMA/NVIC changes live partly in generated regions (see `firmware/stm32/docs/R2_STABLE_100HZ_NOTES.md`).

### 2. ROS 2

```bash
cd ros2_ws
colcon build --symlink-install
source install/setup.bash
export DELTA_WS=$PWD                       # used by tools/ and the twin launch file
ros2 run delta_bridge encoder_uart_node --ros-args -p port:=/dev/ttyUSB0
ros2 topic hz /delta/digital_twin_state    # expect ~100 Hz
ros2 launch delta_description view_delta_twin.launch.py
```

On WSL2, attach the USB-UART first from an administrator PowerShell: `usbipd list`, then `usbipd attach --wsl --busid <BUSID>`.

### 3. MATLAB / Simulink twin

```matlab
cd matlab
run('SETUP_PROJECT.m')          % adds paths, checks physicalCorrectionEnable == false
run('VERIFY_GEOMETRY_SYNC.m')   % MATLAB vs STM32 geometry check (static)
open_system('SIMULINK/banDiChuyen_ROS_FINAL01_10_26_AI_CONTINUOUS_CYCLE.slx')
```

The ROS-connected model needs the custom messages compiled for MATLAB once: run `matlab/TOOLS/ROS2_MATLAB_MSG_GENERATION/FIX_AND_RUN_ROS2GENMSG_DELTA.m` (it builds from `ros2_ws/src`; override with env `ROBOTDELTA_MSG_ROOT`). The generated `+bus_conv_fcns` and `matlab_msg_gen` folders are not tracked.

## Videos

Videos of the robot (pick-and-place, control from software, Z-axis error test) are published as release assets, not in git. See [docs/VIDEOS.md](docs/VIDEOS.md).

## Reproducing the paper results

| Result | How to reproduce | Needs robot? |
|---|---|---|
| FK/IK/Jacobian consistency (5/5 checks, error ~1e-13) | `matlab/main.m` (step "kinematic verification") | No |
| Simscape helix tracking (R 25 mm, 3 turns, 15 s) | `matlab/main.m` → `output/main_runs/<timestamp>/` | No |
| Simscape circle (R 25 mm, z = −300 mm) | `matlab/main_circle.m`, `matlab/verify_circle_matlab.m` | No |
| Real-robot error statistics and joint drift | `data/real_robot/valid/*.csv` (29 cycles), see `data/README.md` | No (logs included) |
| TCN error model, run 2026-10-03 (10 cycles, 3364 windows) | `results/ai_tcn/Train_20261003_094248/`, model in `models/` | Retraining needs the cycle archive (not released, see below) |
| Classical regressors from CSV (linear / tree / bagged) | `matlab/MATLAB/PREPARE_AI_DATASET.m`, then `TRAIN_AI_ERROR_MODELS.m` | No |
| Calibration baseline (77 moves) | `matlab/pipelines/calibration/` with `data/calibration/` | No |

Important: the Simscape results are prescribed-motion simulations (the plant follows the commanded joint angles); they validate the twin geometry and pipeline, not the accuracy of the physical robot. The 2026-10-07 TCN retraining (16 cycles) did **not** generalise (test residual 5.79 mm, R² z = −0.35) and is reported for transparency only.

## Safety

Read [MANUAL.md §8](MANUAL.md#8-operating-safety) before powering the robot: the STOP button is the hardware-wired emergency stop, the joint range is ±45° and the firmware does not enforce the lower joint limit. Physical AI correction is disabled (`AI_CONTINUOUS_CONFIG.physicalCorrectionEnable = false`) and `SETUP_PROJECT.m` refuses to run if it is enabled. Nothing in `matlab/` sends motion commands unless you run the real-time sync scripts with the robot connected. Keep the emergency stop within reach when running the firmware.

## Assembling the release

The source tree in this folder contains the curated text sources. To add the binary assets, run once on the machine that holds the original project:

```bash
python tools/assemble_release.py --src "<path to '60. Delta robot'>" --dest . --dry-run
python tools/assemble_release.py --src "<path to '60. Delta robot'>" --dest .
python tools/verify_release.py --assets
```

The script only reads the source folder, writes inside `--dest`, and records a SHA-256 list in `release_assets_SHA256SUMS.txt`. The full SolidWorks archive (168 MB) is copied only with `--with-large` and is meant for a GitHub Release / Zenodo asset, not for git history. Use Git LFS for `*.STEP`, `*.STL`, `*.slx`, `*.mat` (see `.gitattributes`).

## Licences

| Content | Licence |
|---|---|
| Software: firmware user code, ROS 2 packages, MATLAB code, scripts | Apache-2.0 (`LICENSE`) |
| Hardware design: KiCad files, BOM, PCB STEP, mechanical drawings, STEP/STL CAD | CERN-OHL-P-2.0 (`LICENSES/CERN-OHL-P-2.0.txt`) |
| Data, figures, documentation | CC BY 4.0 (`LICENSES/CC-BY-4.0.txt`) |
| STM32 HAL / CMSIS (`firmware/stm32/Drivers`, startup file, CubeMX-generated code) | STMicroelectronics / Arm licences in their own headers and `LICENSE.txt` files |

## Citation

See `CITATION.cff`. Please cite the ICCAE 2027 paper once published.

## Acknowledgements

Mechanical design, PCB and first firmware were developed by the student project team credited in the KiCad title blocks; see `docs/PROVENANCE.md`.
