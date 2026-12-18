# What is in and out of the release

Source snapshot: `1. Data/Delta_Robot_matlab+ros2+stm32/Code matlab/RobotDelta_FINAL_20261003/RobotDelta_FINAL_20261003` (the extracted copy). The two other copies of the same package (`RobotDelta_FINAL.zip`, 162 MB, and the copy inside `RobotDelta_FINAL_20261012_APP_TEACH_RECIPE_V1`) are not used. The 2026-10-12 APP_TEACH_RECIPE_V1 variant is a later development line (758 CSVs, bridge V11/V12, teach-recipe app) and is a candidate for a future v1.1.

## Included

| Release path | Source |
|---|---|
| `firmware/stm32/Core` | `STM32/STM32_FINAL_R2_STABLE_100HZ/.../Core` + `main.h`, `stm32f4xx_it.h`, `system_stm32f4xx.c` from `code_STM/codeTest/Core` |
| `firmware/stm32/*.ioc, MDK-ARM/*.uvprojx, startup` | `code_STM/codeTest` (top level, not the nested `codeTest/codeTest` copy from July) |
| `firmware/stm32/Drivers` (assembled) | `code_STM/codeTest/Drivers` |
| `ros2_ws/src/delta_msgs` | `ROS2/delta_msgs` |
| `ros2_ws/src/delta_bridge` | `ROS2/encoder_uart_node.py` |
| `ros2_ws/src/delta_description`, `delta_digital_twin`, `ros2_ws/tools` | `Delta_Robot_Package/.../delta_ws` |
| `matlab/MATLAB` | `MATLAB/*.m` |
| `matlab/SIMULINK` | current model `.slx`, `smiData.mat`, 6 STEP (assembled), `AI_CYCLE_COMMIT_CSV20.m`, `AI_CSV_ASYNC_WRITE.m`, patch/test scripts, `CAD_IMPORT_REFERENCE`, GUI app |
| `matlab/TOOLS`, `matlab/pipelines` | `TOOLS/`, `REFERENCE_PIPELINES/{CALIBRATION_SHADOW,HIL_VALIDATION,OFFLINE_AI_V2}` (scripts) |
| `matlab/main.m`, `main_circle.m`, `verify_circle_matlab.m`, `matlab/run_results/*` | `1. Data/output/main_source/main.m`, `1. Data/*.m`, `1. Data/run_results/` scripts + `DeltaRobot_Simscape_Offline.slx`, `DeltaRobot_Simscape_Helix.slx` |
| `data/real_robot` (assembled) | `SIMULINK/AI_CSV_Data/Valid` (29) and `Rejected` (18) |
| `data/calibration` | `REFERENCE_PIPELINES/CALIBRATION_SHADOW/*.csv` |
| `results/` | training reports and figures (03/10, 07/10), offline AI v2 figures, Simscape helix results |
| `models/` (assembled) | `AI_Error_Model.mat` (03/10) |
| `hardware/` | group folder `3_Thiết kế mạch` ("circuit design": KiCad, iBOM, symbol), `7_Bản vẽ 2D` ("2D drawings": 4 PDF, renamed to ASCII), `PCB_DELTA.step` |

## Excluded (and why)

| Item | Reason |
|---|---|
| `.venv/` (~190 MB, incl. two 0-byte wheels) | environment, not source |
| `RobotDelta_FINAL.zip`, `codeTest - backup` (+ zip), nested `codeTest/codeTest`, `STM32_DigitalTwin_29.09.26.zip`, `STM32_FINAL_R2_STABLE_100HZ.zip` | duplicates / backups |
| `slprj/`, `*.slxc`, `+bus_conv_fcns/` (3 copies), Keil build outputs (`*.o, *.axf, *.crf, *.map …`), `*.uvguix.ADMIN` | generated or per-user |
| `SIMULINK/BACKUP_*`, `banDiChuyen_..._CYCLE1.slx`, `REFERENCE_HISTORY/` | superseded model versions |
| `ROS2/encoder_uart_node_STABLE_R4.py`, `ROS2/DigitalTwinState.msg` (root copy) | duplicate / older variant |
| root `AI_CYCLE_COMMIT_CSV20.m`, `AI_CSV_ASYNC_WRITE.m` (05/11) | later 12-column variant, does not match released data |
| `AI_CYCLE_ARCHIVE/`, `DIAGNOSTIC_INVALID_CYCLES/`, `AI_MODELS_CONTINUOUS/` (14–20 MB candidates, state files) | duplicate ids, internal state; see KNOWN_ISSUES |
| `AI_CSV_Data/Valid/AI_ERROR_MODELS_FROM_CSV.mat` (68 MB), `Valid_BEFORE_QACTUAL_FIX_*` | reproducible output / superseded data |
| `OFFLINE_AI_V2/*.mat` (6.5 MB dataset etc.), `LEGACY_TRAJECTORY_EXPORT`, `SUPERSEDED_GENERALIZED_AUTOLEARN` | intermediate or superseded |
| `DATA_REFERENCE/MULTI_AMPLITUDE_TIMING` | CSV contains calculation errors |
| `run_results_rerun_20261113/` | failed run (MATLAB licence error 5201), no results |
| `output/` (main_runs, circle_runs, QA, ~18 docx) | run outputs and drafts |
| `vao_ros.txt` | personal notes with local paths |
| `papers/` (third-party PDFs), `9_Datasheet/` | third-party copyright |
| Reports, slides, poster, progress reports, videos, `Phụ lục` (appendices), `~$*.docx` lock file, `* - Copy.docx` | not part of the platform; contain personal data; large |
| `FULL ROBOT DELTA.rar` (168 MB) | release asset only (`--with-large`) |
