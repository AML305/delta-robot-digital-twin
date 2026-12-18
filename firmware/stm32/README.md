# STM32 firmware (R2 stable 100 Hz)

MCU: STM32F407VGT6, HAL (STM32Cube FW_F4 V1.28.3). Toolchain: Keil MDK-ARM (`MDK-ARM/codeTest.uvprojx`).

- `Core/Src/main.c` — motion state machine (homing, pick-and-place A→B→C→A), 100 Hz Digital Twin telemetry (`DT,...` 26 fields, DWT µs clock), USART1 460800 8N1 with TX DMA queue.
- `delta_kinematics.*` — FK/IK (R_BASE 94.0, R_END 37.5, L1 180.28, L2 382.0, TOOL_OFFSET_Z 32.0 mm).
- `trajectory*.*` — binary trajectory protocol (CRC), buffer and manager.
- `Drivers/` — ST HAL + CMSIS, added by `tools/assemble_release.py` (keep ST's own licence files).

Build: open the `.uvprojx`, Build, Flash. The project and `.ioc` keep the original name `codeTest` because the Keil project references it. Diagnostics: send `DTSTAT` on USART1. Change history R1→R2: `docs/R2_STABLE_100HZ_NOTES.md` and `docs/main_R1_to_R2.diff` (added by `tools/assemble_release.py`). Serial commands, telemetry and the trajectory protocol are described in the top-level `MANUAL.md`.
