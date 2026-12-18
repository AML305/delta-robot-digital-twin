# Changelog

## v1.0.0-rc2 (2026-12-13): English translation and clean-up

Code behaviour is unchanged. The machine code of every firmware source file (compiled with arm-none-eabi-gcc 13.2 against ST HAL) is identical before and after, and a token-level comparison of all C, MATLAB and Python files shows that only comments, user-facing strings and the identifiers below changed. Python formatting changes were checked by comparing ASTs.

- Translated all Vietnamese comments, messages and UI strings to English in the firmware, MATLAB scripts, the GUI source and the Python tools. `firmware/stm32/docs/R2_STABLE_100HZ_NOTES_VI.md` became `R2_STABLE_100HZ_NOTES.md`.
- GUI: `Recovered_DeltaRobot_GUI_Source.m` renamed to `DeltaRobotGUI.m` (class `DeltaRobotGUI`); components renamed `TINHTOANTab`→`KinematicsTab`, `MOPHONGTab`→`SimulationTab`, `Thongsoquydao`→`TrajectoryParamsPanel`, `Dieukhienmophong`→`SimControlPanel`, `Ketqua`→`ResultsPanel`, `ChiucaoHmmLabel`→`HeightHmmLabel`, `KchthcquoLmmLabel`→`SizeLmmLabel`, `LoiquoDropDownLabel`→`TrajectoryTypeDropDownLabel`; warning ids now `DeltaRobotGUI:*`; logo images are loaded only if the files exist (they are not in the repository). The binary `.mlapp` is unchanged.
- Firmware: the UART RXNE enable and trajectory module init moved into the `USER CODE BEGIN 2` block of `main.c` so CubeMX regeneration keeps them (same place in the init order, same machine code). Comments corrected to match the code (command timeout 200 ms; motor speed about 15.4 RPM).
- MATLAB: fixed the `%#codegen` pragma in `Delta_Inverse_Kinematics.m` (was `%#codege`).
- Python: formatted to PEP 8 (`flake8` clean, `.flake8` added); shebang moved to the first line and executable bit set on the scripts.
- Line endings normalised to LF for source files; `.gitattributes` now sets `* text=auto` and keeps CubeMX/Keil files, the startup file and CSV data byte-for-byte. Added `.editorconfig`.
- Added `MANUAL.md` (build, flash, serial protocol, ROS 2, MATLAB, safety, troubleshooting) and `docs/CODE_REVIEW.md` (open findings, not fixed).
- Added `docs/VIDEOS.md` and the `--with-videos` option of `tools/assemble_release.py`, which collects the three test videos into `release_assets/videos/` for the GitHub Release.

## v1.0.0-rc1 (2026-12-10) — first public release candidate

Built from `RobotDelta_FINAL_20261003` (extracted copy under `Code matlab/RobotDelta_FINAL_20261003/RobotDelta_FINAL_20261003`), firmware `STM32_FINAL_R2_STABLE_100HZ` (2026-10-08), the `delta_ws` ROS 2 workspace and the offline Simscape helix/circle flow.

Changes against the original files (code behaviour unchanged unless stated):

- Firmware: R2 user sources + `main.h`, `stm32f4xx_it.h`, `system_stm32f4xx.c`, `.ioc`, Keil project and startup file from `code_STM/codeTest` so the project is complete. `trajectory_protocol.h` comment corrected from 115200 to 460800 baud (code already used 460800).
- ROS 2: `encoder_uart_node.py` wrapped as the `delta_bridge` ament_python package; `delta_description` licence aligned to Apache-2.0; placeholder maintainers (`thuyaml@todo.todo`, `robotdelta@todo.todo`, `delta@example.com`) replaced by a single TODO contact; `~/delta_ws` hard-coded paths replaced by `$DELTA_WS` (default: this repo's `ros2_ws`).
- MATLAB: machine paths removed (`D:\ROS2_MSG_GEN`, `C:\ros2_custom_msgs`, `C:\RobotDelta\hil_test` and its WSL form) and replaced by env variables with repo-relative defaults; `VERIFY_GEOMETRY_SYNC.m` now points at `firmware/stm32/Core/Inc/delta_kinematics.h` (the old `STM32/delta_kinematics.h` did not exist in the package); `PREPARE_AI_DATASET.m` and `TRAIN_AI_ERROR_MODELS.m` read `data/real_robot/valid` when present.
- Documentation rewritten: the old `README_FINAL.md`, `MASTER_RELEASE_NOTES.md`, `FINAL_STATIC_AUDIT.txt`, `DOCS/FINAL_AUDIT_REPORT.md`, `SYSTEM_MANIFEST.txt`, `SHA256SUMS.txt` and `VERIFY_FINAL_PACKAGE.m` described a state that no longer matched the files; see `docs/DOC_CORRECTIONS.md`.
- Removed: Simulink caches (`slprj`, `*.slxc`), autosave/backup models, duplicate copies, debug variants, generated `+bus_conv_fcns`, build outputs, personal notes; full list in `docs/RELEASE_MANIFEST.md`.
