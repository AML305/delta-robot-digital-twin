#ifndef __TRAJECTORY_H
#define __TRAJECTORY_H

#include "delta_kinematics.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// PICK AND PLACE CYCLE PARAMETERS
// ====================================================================
// Coordinates of points A, B, C (adjust to the actual work table)
#define POS_X_A 125.0f
#define POS_Y_A 70.0f

#define POS_X_B 1.0f
#define POS_Y_B -58.0f

#define POS_X_C -125.5f
#define POS_Y_C 66.0f

// Z levels for the safe approach point (1) and the work point (2)
#define Z_HIGH -300.0f // Safe height for horizontal moves (A1, B1, C1)
#define Z_LOW -362.0f  // Lowered height for pick/release (A2, B2, C2)

// Gripper servo angles
#define SERVO_GRIP 180  // Grip angle
#define SERVO_RELEASE 0 // Release angle

/* Exported variables defined in trajectory.c
 * ---------------------------------*/
extern volatile uint16_t current_point_idx;
extern volatile uint8_t run_sequence_state;
extern volatile uint8_t path_running;
extern volatile uint16_t start_delay_ms;
extern volatile uint16_t path_repeat_count;

extern volatile uint8_t cycle_active;
extern volatile uint8_t cycle_state;
extern volatile uint32_t cycle_delay_tick;

/* Digital Twin per-Move lifecycle (authoritative STM32 task metadata). */
extern volatile uint8_t dt_motion_active;
extern volatile uint32_t dt_move_id;
extern volatile uint32_t dt_move_done_id;
extern volatile uint8_t dt_move_step_id;
extern volatile uint64_t dt_move_start_us;
extern volatile uint64_t dt_move_finish_us;

/* Digital Twin per-Cycle lifecycle. */
extern volatile uint8_t dt_cycle_tracking_active;
extern volatile uint32_t dt_cycle_id;
extern volatile uint32_t dt_cycle_done_id;
extern volatile uint64_t dt_cycle_start_us;
extern volatile uint64_t dt_cycle_finish_us;

/* Extern variables defined in main.c
 * -----------------------------------------*/
extern volatile uint8_t is_running;
extern volatile uint8_t beep_flag;
extern Position3D current_pos;
extern volatile JointAngles test_angles;

extern volatile uint32_t toggle_count_ch1;
extern volatile uint32_t toggle_count_ch2;
extern volatile uint32_t toggle_count_ch3;

extern volatile uint8_t accel_ch1, decel_ch1;
extern volatile uint8_t accel_ch2, decel_ch2;
extern volatile uint8_t accel_ch3, decel_ch3;

extern volatile uint32_t segment_start_ch1;
extern volatile uint32_t segment_start_ch2;
extern volatile uint32_t segment_start_ch3;

/* Exported functions prototypes ---------------------------------------------*/
uint8_t Draw_Circle_Trajectory(float xc, float yc, float z_target,
                               float r_circle, uint16_t total_points);
uint8_t Move_To_Circle(float xc, float yc, float z_target, float r_circle,
                       uint16_t total_points, uint16_t repeat_count);
uint8_t Draw_Triangle_Trajectory(float xc, float yc, float z_target, float side,
                                 uint16_t total_points);
uint8_t Move_To_Triangle(float xc, float yc, float z_target, float side,
                         uint16_t total_points);
uint8_t Draw_Square_Trajectory(float xc, float yc, float z_target, float side,
                               uint16_t total_points);
uint8_t Move_To_Square(float xc, float yc, float z_target, float side,
                       uint16_t total_points);
uint8_t Draw_Line_Trajectory(float start_x, float start_y, float start_z,
                             float end_x, float end_y, float end_z,
                             uint16_t total_points);
void Move_To_Pos(float target_x, float target_y, float target_z);
uint8_t Move_To_Pos_Line(float target_x, float target_y, float target_z);
uint8_t Move_To_Line_AB(float x1, float y1, float z1, float x2, float y2,
                        float z2);
uint8_t Jog_Robot(char axis, float val);
void Process_Pick_Place_Cycle(void);

/* Digital Twin Move lifecycle helpers.
 * DT_Move_Abort() cancels the currently active lifecycle Move without
 * publishing a normal completion (move_done_id is NOT advanced). */
void DT_Move_Abort(void);

void DT_Cycle_Begin(void);
void DT_Cycle_Finish(void);
void DT_Cycle_Abort(void);

/* Implemented in main.c; exposed here so trajectory.c can timestamp lifecycle events. */
uint64_t DWT_GetMicros64(void);

#ifdef __cplusplus
}
#endif

#endif /* __TRAJECTORY_H */
