# Robot Delta STM32 - FINAL R2 STABLE 100 Hz

This revision is built from exactly the current firmware files that were provided. The goal is to keep the Digital Twin/ROS protocol, q_cmd/q_actual, the trajectory mechanism and the A->B->C->A cycle unchanged, while removing the main causes that could interrupt the 100 Hz telemetry.

## R2 architecture goals

- The STM32 still owns hard real-time motion.
- TIM1 still generates STEP for the 3 axes, but the ISR now does only bounded work: load the next compare value, update the counter, and stop the channel when it reaches the target.
- Segment/path switching is no longer done inside the TIM1 ISR; the main loop handles it.
- The Digital Twin keeps the current `DT,...` line schema unchanged; no fields are added or removed, so the ROS parser does not need to change.
- The 100 Hz telemetry schedule uses `DWT_GetMicros64()` with a 10,000 us period; `HAL_GetTick()` is not used as the main clock of the stream.
- No catch-up/burst of fake frames after a stall. If a deadline is missed, the firmware sends one fresh snapshot and realigns the deadline; the `ros2_scheduler_missed_count` counter records the number of missed periods.
- UART1 TX moves to DMA2 Stream7 Channel4 + a software queue. ACK/DONE/STAT/DT frames no longer block the main loop with `HAL_UART_Transmit()`.
- UART1 RX still uses the lightweight RXNE ring buffer, with added overflow/error counters.
- Homing becomes a non-blocking state machine; there is no longer a `while` loop waiting for homing and no active `HAL_Delay()` in homing.
- `TrajectoryManager` does not allow a base delay below 4200 ticks, matching the firmware's existing speed limit (~240 RPM), to avoid an excessive interrupt rate.

## Replacement files

Copy the files in `Core/Src` into the project's `Core/Src`:

- `main.c`
- `stm32f4xx_it.c`
- `stm32f4xx_hal_msp.c`
- `trajectory.c`
- `trajectory_manager.c`
- `trajectory_protocol.c`
- `trajectory_buffer.c`
- `delta_kinematics.c`

Copy the files in `Core/Inc` into `Core/Inc`:

- `stm32f4xx_hal_conf.h`
- `trajectory.h`
- `trajectory_manager.h`
- `trajectory_protocol.h`
- `trajectory_buffer.h`
- `delta_kinematics.h`

Keep the current project's `main.h` and `stm32f4xx_it.h`. R2 does not require any pin-mapping change in these two files.

## Interrupt/DMA configuration in R2

- EXTI safety/limit: keep priority 0 in `MX_GPIO_Init()`.
- TIM1_CC: priority 1.
- SysTick/HAL tick: priority 2 (`TICK_INT_PRIORITY = 2`).
- USART1: priority 3.
- DMA2 Stream7: priority 4.
- USART1: PA9 TX / PA10 RX, 460800 8N1.
- USART1 TX DMA: DMA2 Stream7, Channel 4, memory-to-peripheral, normal mode.

The DMA configuration above applies to the STM32F407 and matches the current project's USART1_TX. If the actual project has another peripheral using DMA2 Stream7 that does not appear in the provided file set, change the stream before flashing.

## New diagnostics

The firmware keeps these internal counters:

- `ros2_telemetry_generated_count`
- `ros2_telemetry_drop_count`
- `ros2_scheduler_missed_count`
- `uart1_tx_queue_drop_count`
- `uart1_tx_dma_error_count`
- `uart1_rx_overflow_count`
- `uart1_rx_error_count`

You can send the ASCII command:

```text
DTSTAT
```

The STM32 replies with a line of the form:

```text
STAT,generated=...,telemetry_drop=...,sched_missed=...,txq_drop=...,txdma_err=...,rx_overflow=...,rx_err=...
```

The `DT,...` line schema does not change.

## Test sequence after a successful build

1. Clean + Build the project first; do not enable motion yet if you only want to check compile/link.
2. Flash the firmware, run the ROS bridge with Simulink off; check `/delta/digital_twin_state` and `DTSTAT` while the robot is idle.
3. Check homing and confirm that the DT stream keeps running throughout homing.
4. Run the cycle at low speed first, then at 100 RPM.
5. Run `GAP_DIAG`/`ros2 topic hz` as in the previous test and compare against `DTSTAT`.
6. Only after ROS/STM32 are clean, turn on Simulink and record CSV.

## CubeMX/CubeIDE notes

The DMA/NVIC changes live in `stm32f4xx_hal_msp.c`, `stm32f4xx_it.c`, `stm32f4xx_hal_conf.h` and some generated regions of `main.c`. If you press Generate Code from the `.ioc`, CubeMX may overwrite part of this configuration. Keep this R2 set as a baseline and diff against it after every regeneration.

## Unchanged

- UART1 baud 460800.
- `DT` format with 26 CSV entries.
- Existing q_cmd mapping.
- Existing encoder/q_actual.
- DWT microsecond timestamp.
- Trajectory protocol packet format/CRC.
- Pick/place state machine and the A/B/C coordinates.
- ROS messages/parser need no changes because the DT schema is unchanged.
