# MATLAB / Simulink twin

Keep this folder's layout: scripts find each other through `MATLAB/` and `SIMULINK/` relative paths.

- `SETUP_PROJECT.m` — add paths, check safety flag. Env `ROBOTDELTA_MSG_GEN_DIR` overrides the generated-messages path.
- `VERIFY_GEOMETRY_SYNC.m` — static geometry check against the firmware header.
- `main.m` — offline Simscape helix run with FK/IK/Jacobian checks (writes `output/main_runs/<timestamp>`). `main_circle.m` / `verify_circle_matlab.m` — circle run.
- `SIMULINK/banDiChuyen_ROS_FINAL01_10_26_AI_CONTINUOUS_CYCLE.slx` — ROS-connected twin used with the real robot (needs the `*.STEP` files next to it).
- `SIMULINK/app/` — operator GUI (App Designer), recovered source.
- `MATLAB/PREPARE_AI_DATASET.m`, `MATLAB/TRAIN_AI_ERROR_MODELS.m` — CSV-based error models (use `data/real_robot/valid`).
- `MATLAB/AI_*` — continuous cycle collection and background TCN training (needs a cycle archive, see `docs/KNOWN_ISSUES.md`).
- `pipelines/` — calibration/shadow compensation, offline AI v2, HIL validation (reference workflows).
