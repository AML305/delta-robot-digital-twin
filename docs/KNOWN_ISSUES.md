# Known issues and limitations (v1.0.0-rc2)

1. **Not rebuilt on a clean machine.** Firmware, ROS 2 packages and MATLAB models were assembled from the working project. Python files compile (`py_compile`), `tools/verify_release.py` passes and the firmware sources compile with arm-none-eabi-gcc, but the Keil build and link, `colcon build` and the Simulink models have not been re-run from this tree.
2. **CubeMX `.ioc` predates firmware R2.** R2 added USART1 TX DMA (DMA2 Stream7) and NVIC changes directly in code. Regenerating from the `.ioc` can overwrite them.
3. **TCN retraining does not generalise.** The 2026-10-07 run (16 cycles) has test residual 5.79 mm and R² z = −0.35, against 0.99 mm for the 2026-10-03 run (10 cycles). The released model is the 2026-10-03 one.
4. **Cycle archive (`AI_CYCLE_ARCHIVE/*.mat`) is not released.** It contains duplicate cycle ids from two sessions (cycles 2, 3, 4 on 01/10 and 07/10) and needs re-labelling first. Continuous retraining (`AI_LAUNCH_BACKGROUND_TRAINING`) therefore cannot be reproduced from this release; the CSV-based training can.
5. **Simscape results are prescribed-motion.** The first strict joint-tracking check failed (2.19e-4 rad > 1e-4 rad) and passed after comparing against the filtered reference; report this when quoting those numbers.
6. **No `.kicad_pcb` layout.** Only schematics, BOM and a PCB STEP export exist.
7. **Joint-order convention.** `trajectory_manager.c` expects mathematical order and maps once (`CH1←θ2, CH2←θ3, CH3←θ1`). Older MATLAB exporters output already-mapped angles; do not feed them to the binary trajectory protocol.
8. **HIL pipeline** (`matlab/pipelines/hil_validation`) targets the historical model `banDiChuyen_ROS_FIXSUBCRIBER`, which is not part of this release.
9. **Multi-amplitude timing data (25/09) excluded** because its CSV contains calculation errors (Delay50 ≈ 5750 ms, negative rise times, NaN rows).
10. **Open code-review findings.** Safety-relevant items (the −45° lower joint limit is not enforced, a limit switch stops only one axis) and other findings are listed in [CODE_REVIEW.md](CODE_REVIEW.md). None were changed in this release.
11. **Legacy GUI is not compatible with firmware R2** (baud rate and reply format). See `MANUAL.md` §7.
12. **Vietnamese file names kept** for Simulink models and data (`banDiChuyen_*`) because models reference each other by name; renaming needs MATLAB.
13. **Helix start height differs from the experiment.** `matlab/run_results/HELIX_CONFIG.m` sets `cfg.start_z_mm = -290`, while the helix in the experiment started at z = −296 mm (confirmed by the authors). The authors chose to keep −290 mm in the code; expect this 6 mm offset when comparing simulation with the experiment.
