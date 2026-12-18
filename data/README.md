# Data

Licence: CC BY 4.0. Collected on the physical robot, October 2026.

## real_robot/

One CSV per pick-and-place cycle (15 moves A→B→C→A), logged at 100 Hz by `matlab/SIMULINK/AI_CYCLE_COMMIT_CSV20.m` from the STM32 telemetry stream (via ROS 2 and Simulink).

- `valid/` — 29 cycles accepted by the cycle validity check (complete 15-move cycle, no startup partial cycle).
- `rejected/` — 18 cycles rejected by the same check; kept for transparency, not used for training.

File name: `Cycle_<cycle_id>_Start_<mcu_start_us>.csv`. `cycle_id` restarts with each logging session, so the same id appears more than once; `mcu_start_us` (microseconds since the controller booted) makes the name unique.

Columns (20):

| Column | Unit | Meaning |
|---|---|---|
| `cycle_id` | – | cycle counter within the session |
| `t_sync_s` | s | STM32 DWT timestamp (synchronised data clock) |
| `cycle_time_s`, `move_time_s` | s | time since cycle / move start |
| `move_id` | – | move counter |
| `q1_cmd_rad` … `q3_cmd_rad` | rad | commanded joint angles (mathematical joint order) |
| `q1_actual_rad` … `q3_actual_rad` | rad | encoder joint angles |
| `e_q1_rad` … `e_q3_rad` | rad | joint error = actual − command |
| `x_cmd_mm`, `y_cmd_mm`, `z_cmd_mm` | mm | commanded TCP position (FK of commands) |
| `e_x_mm`, `e_y_mm`, `e_z_mm` | mm | Cartesian error = FK(actual) − FK(command) |

Logging sessions (inferred from file dates and `mcu_start_us`; please confirm):

| Session | Logged | Valid cycles |
|---|---|---|
| S1 | 2026-10-09, MCU time 481–533 s | 5, 6, 7, 8, 9 |
| S2 | 2026-10-09, MCU time 3388–3580 s | 12–27 (16 cycles) |
| S3 | 2026-10-15 | 1, 2, 3, 4, 5, 6, 8, 15 |

Known properties: telemetry period 10.000 ms ± 8.7 µs with no gaps; session S2 shows a cumulative joint drift of about 0.08°/cycle.

## calibration/

Static calibration and shadow-compensation tables (29 Sep 2026, 77 moves / 16 steps), produced by `matlab/pipelines/calibration/`. `settle_valid` is 0 for all moves (settling detector status 4), so no settling-time data is available.
