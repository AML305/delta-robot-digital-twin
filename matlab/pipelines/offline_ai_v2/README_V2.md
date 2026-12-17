# Robot Delta AI COMPLETE V2

## What was fixed
The previous AI_COMPLETE model loaded with `Attempt to set DstPort with invalid Destination`.
Those warnings meant Simulink discarded some newly added AI wiring. V2 corrects the SLX
system ordering so the AI logger and visualization blocks are registered before their lines.

## Correct execution order
1. Open `banDiChuyen_ROS_FINAL29_09_26_AI_COMPLETE_V2.slx`.
2. Run `VERIFY_AI_COMPLETE_MODEL_V2`.
3. Start ROS2/STM32 telemetry.
4. Run Simulink and execute the already-safe robot cycle/moves.
5. Stop Simulink after enough data has been collected.
6. Run `AI_CHECK_STREAM`.
7. Run `AI_RUN_ALL`.

`AI_RUN_ALL` cannot train before step 4 because `AI_Stream_Log` is runtime data produced by
the real STM32 + encoder stream through ROS2 and Simulink.

## AI stream
`AI_Stream_Log` contains 47 synchronized columns. The main training script uses continuous
samples grouped by whole Move IDs and predicts future Cartesian tracking error.

## Safety
AI/LUT physical compensation remains OFF. No AI output is connected to the robot command path.
