# Corrections to the original package documentation

The original `RobotDelta_FINAL_20261003` documentation (README_FINAL.md, MASTER_RELEASE_NOTES.md, FINAL_STATIC_AUDIT.txt, DOCS/FINAL_AUDIT_REPORT.md, DOCS/SYSTEM_STATUS_20261003.md, SYSTEM_MANIFEST.txt, SHA256SUMS.txt, VERIFY_FINAL_PACKAGE.m) was written on 2026-10-03; files kept changing until 2026-11-05. Checked on 2026-12-10 against the files on disk:

| Original statement | Actual state | Handling in this release |
|---|---|---|
| `AI_Error_Model_PENDING.mat` exists; no `AI_Error_Model.mat` at root | No PENDING file; `AI_Error_Model.mat` exists (2026-10-03, 318,949 bytes, same size as the PENDING entry in the manifest, so most likely promoted/renamed) | Released as `models/AI_Error_Model_TCN_20261003.mat`; checksum to be confirmed |
| 10 valid cycles in `AI_CYCLE_ARCHIVE` (2, 3, 4, 6, 126, 127, 128, 130, 131, 299) | 20 files: the 10 listed + Cycle 544 (03/10) + 9 from 07/10 (1–5, 59–62). Ids 2, 3, 4 appear twice; Cycle 1 (07/10) sits in the valid archive although "Cycle 1" is listed as invalid | Archive not released (see KNOWN_ISSUES 4) |
| Training state: COMPLETE on 10 cycles, test residual 0.99 mm, improvement 71.78 % | True for run 2026-10-03 only. A later run 2026-10-07 (16 cycles) gives test residual 5.79 mm, R² z −0.35 | Both reports released; paper must quote the 03/10 run and disclose the 07/10 run |
| STM32 sources at `STM32/main.c`, `STM32/delta_kinematics.h`, … plus `STM32/README_STM32_SOURCE.md` | Those 13 files do not exist; sources are in `STM32/STM32_FINAL_R2_STABLE_100HZ/.../Core/` (2026-10-08). `main.h` is missing there | Firmware rebuilt from R2 Core + `main.h`, `stm32f4xx_it.h`, `system_stm32f4xx.c`, `.ioc`, Keil project from `code_STM/codeTest` |
| `trajectory_protocol.h` documentation synchronized to 460800 | R2 header still said 115200 | Comment fixed to 460800 |
| `MATLAB/AI_CYCLE_COMMIT.m` present | Missing; logging is done by `SIMULINK/AI_CYCLE_COMMIT_CSV20.m` | Not referenced any more |
| No `.slxc` / cache files in the package | `MATLAB/*.slxc`, `SIMULINK/*.slxc`, `slprj/` present | Excluded, ignored by `.gitignore` |
| Manifest lists 170 files | 304 files on disk (outside `slprj`): 15 missing, 6 changed, 147 not listed (CSV data, backups, 07/10 results, R2 firmware…) | Replaced by `release_assets_SHA256SUMS.txt` generated at assembly time |
| `VERIFY_GEOMETRY_SYNC.m` checks `STM32/delta_kinematics.h` | Path did not exist, so the check could not pass | Points to `firmware/stm32/Core/Inc/delta_kinematics.h` |
| Custom messages at `D:\ROS2_MSG_GEN\...`; extract to `D:\DATN\...` | Machine-specific | Repo-relative defaults + env variables |
| `encoder_uart_node.py` 44,782 bytes; Simulink model 1,236,852 bytes; `delta_system_sync_setup.m` 1,256 bytes | 51,131 / 1,297,266 / 31,602 bytes (edited 08–09 Oct) | Current files released; the README describes the released state |

Two copies of the root scripts also diverged: `AI_CYCLE_COMMIT_CSV20.m` and `AI_CSV_ASYNC_WRITE.m` at the package root (2026-11-05, 12-column output) differ from the copies in `SIMULINK/` (2026-10-09, 20-column output). The released CSVs have 20 columns, so the `SIMULINK/` versions are released and the root versions are excluded.
