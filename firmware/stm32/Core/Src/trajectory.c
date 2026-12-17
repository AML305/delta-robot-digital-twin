/* RobotDelta_STM32_FINAL_R2_STABLE_100HZ_2026-10-08 - non-blocking runtime cleanup */
#include "trajectory.h"
#include "main.h"
#include <math.h>

/* Global variables defined in trajectory library ---------------------------*/
volatile WayPointDebug circle_test_path[TEST_POINTS];
volatile uint16_t path_total_points = 0;
volatile uint16_t current_point_idx = 0;
volatile uint8_t run_sequence_state = 0;
volatile uint8_t path_running = 0;
volatile uint16_t start_delay_ms = 0;
volatile uint16_t path_repeat_count = 1;

volatile uint8_t cycle_active = 0;
volatile uint8_t cycle_state = 0;
volatile uint32_t cycle_delay_tick = 0;

/* ================================================================
 * DIGITAL TWIN - AUTHORITATIVE PER-MOVE LIFECYCLE
 *
 * move_id       : current/latest commanded Move ID (0 = none yet)
 * move_done_id  : most recently completed normal Move ID
 * move_step_id  : cycle_state captured when the current/latest Move started
 * move_start_us : start timestamp of current/latest Move
 * move_finish_us: finish timestamp of most recently completed Move
 *                 IMPORTANT: it is intentionally NOT cleared when the next
 *                 Move starts, so a Done(N)+Start(N+1) telemetry frame still
 *                 retains the finish timestamp for N.
 * ================================================================ */
volatile uint8_t dt_motion_active = 0;
volatile uint32_t dt_move_id = 0;
volatile uint32_t dt_move_done_id = 0;
volatile uint8_t dt_move_step_id = 0;
volatile uint64_t dt_move_start_us = 0ULL;
volatile uint64_t dt_move_finish_us = 0ULL;

/* ================================================================
 * DIGITAL TWIN - AUTHORITATIVE PER-CYCLE LIFECYCLE
 *
 * Repeated production Cycle:
 *   Begin  : immediately before pick/place step 2 is issued.
 *   Finish : only after the step-25 Move has completed.
 *
 * Step 1 (Home -> A1) is initialization and intentionally excluded,
 * so every reported production Cycle has the same semantic boundary.
 *
 * cycle_finish_us is intentionally NOT cleared when the next Cycle
 * starts, preserving Done(N)+Start(N+1) in one telemetry snapshot.
 * ================================================================ */
volatile uint8_t dt_cycle_tracking_active = 0U;
volatile uint32_t dt_cycle_id = 0U;
volatile uint32_t dt_cycle_done_id = 0U;
volatile uint64_t dt_cycle_start_us = 0ULL;
volatile uint64_t dt_cycle_finish_us = 0ULL;

void DT_Cycle_Begin(void) {
  uint32_t next_id;

  if (dt_cycle_tracking_active != 0U) {
    return;
  }

  next_id = dt_cycle_id + 1U;
  if (next_id == 0U) {
    next_id = 1U;
  }

  dt_cycle_id = next_id;
  dt_cycle_start_us = DWT_GetMicros64();
  dt_cycle_tracking_active = 1U;
}

void DT_Cycle_Finish(void) {
  if (dt_cycle_tracking_active == 0U) {
    return;
  }

  dt_cycle_finish_us = DWT_GetMicros64();
  dt_cycle_done_id = dt_cycle_id;
  dt_cycle_tracking_active = 0U;
}

void DT_Cycle_Abort(void) {
  /* STOP/RESET is not a successful Cycle completion. */
  dt_cycle_tracking_active = 0U;
}

static void DT_Move_Begin(uint8_t step_id) {
  uint32_t next_id = dt_move_id + 1U;

  /* Reserve ID 0 for "no Move has been issued yet" even after wraparound. */
  if (next_id == 0U) {
    next_id = 1U;
  }

  dt_move_id = next_id;
  dt_move_step_id = step_id;
  dt_move_start_us = DWT_GetMicros64();
  dt_motion_active = 1U;

  /* Do NOT clear dt_move_finish_us here. It belongs to dt_move_done_id. */
}

static void DT_Move_Finish(void) {
  if (dt_motion_active == 0U) {
    return;
  }

  dt_move_finish_us = DWT_GetMicros64();
  dt_move_done_id = dt_move_id;
  dt_motion_active = 0U;
}

void DT_Move_Abort(void) {
  /* STOP/RESET is not a successful Move completion.
   * Keep move_id/start metadata for diagnostics, but do not advance done_id. */
  dt_motion_active = 0U;
}

// ====================================================================
// DISCRETIZE A CIRCULAR PATH AND COMPUTE THE TARGET POINTS
// ====================================================================
uint8_t Draw_Circle_Trajectory(float xc, float yc, float z_target,
                               float r_circle, uint16_t total_points) {
  if (total_points > TEST_POINTS) {
    total_points = TEST_POINTS;
  }
  if (total_points < 12) {
    total_points = 12; // At least 12 points are needed because the first 10 are the pen-down approach
  }

  // Make sure the radius is positive
  if (r_circle < 0.0f) {
    r_circle = -r_circle;
  }

  // The first 10 points (indices 0 to 9) slowly lower the pen vertically from
  // z_target + 5.0 mm down to z_target. The touch-down point (index 10) is the
  // actual start of the drawing.
  float start_x = xc + r_circle; // Start point of the circle (alpha = 0)
  float start_y = yc;

  for (uint16_t i = 0; i < 10; i++) {
    float t = (float)i / 10.0f;
    float target_x = start_x;
    float target_y = start_y;
    float target_z = z_target + 5.0f * (1.0f - t);

    JointAngles target_angles =
        Delta_Inverse_Kinematics(target_x, target_y, target_z);
    if (target_angles.error == 0) {
      float angle1 =
          (target_angles.theta1 > 30.0f) ? 30.0f : target_angles.theta1;
      uint32_t target_steps_ch1 =
          (uint32_t)(((30.0f - angle1) * GEAR_RATIO * 10000.0f) / 360.0f);

      float angle2 =
          (target_angles.theta2 > 30.0f) ? 30.0f : target_angles.theta2;
      uint32_t target_steps_ch2 =
          (uint32_t)(((30.0f - angle2) * GEAR_RATIO * 10000.0f) / 360.0f);

      float angle3 =
          (target_angles.theta3 > 30.0f) ? 30.0f : target_angles.theta3;
      uint32_t target_steps_ch3 =
          (uint32_t)(((30.0f - angle3) * GEAR_RATIO * 10000.0f) / 360.0f);

      circle_test_path[i].x = target_x;
      circle_test_path[i].y = target_y;
      circle_test_path[i].theta1 = angle1;
      circle_test_path[i].theta2 = angle2;
      circle_test_path[i].theta3 = angle3;
      circle_test_path[i].step1 = target_steps_ch1;
      circle_test_path[i].step2 = target_steps_ch2;
      circle_test_path[i].step3 = target_steps_ch3;
    } else {
      beep_flag = 1;
      return 0;
    }
  }

  // The remaining points (10 to total_points - 1) draw the full circle
  uint16_t circle_points = total_points - 10;
  for (uint16_t i = 10; i < total_points; i++) {
    float t = (float)(i - 10) / (float)(circle_points - 1);
    float alpha = t * 2.0f * M_PI;

    float target_x = xc + r_circle * cosf(alpha);
    float target_y = yc + r_circle * sinf(alpha);
    float target_z = z_target;

    JointAngles target_angles =
        Delta_Inverse_Kinematics(target_x, target_y, target_z);
    if (target_angles.error == 0) {
      float angle1 =
          (target_angles.theta1 > 30.0f) ? 30.0f : target_angles.theta1;
      uint32_t target_steps_ch1 =
          (uint32_t)(((30.0f - angle1) * GEAR_RATIO * 10000.0f) / 360.0f);

      float angle2 =
          (target_angles.theta2 > 30.0f) ? 30.0f : target_angles.theta2;
      uint32_t target_steps_ch2 =
          (uint32_t)(((30.0f - angle2) * GEAR_RATIO * 10000.0f) / 360.0f);

      float angle3 =
          (target_angles.theta3 > 30.0f) ? 30.0f : target_angles.theta3;
      uint32_t target_steps_ch3 =
          (uint32_t)(((30.0f - angle3) * GEAR_RATIO * 10000.0f) / 360.0f);

      circle_test_path[i].x = target_x;
      circle_test_path[i].y = target_y;
      circle_test_path[i].theta1 = angle1;
      circle_test_path[i].theta2 = angle2;
      circle_test_path[i].theta3 = angle3;
      circle_test_path[i].step1 = target_steps_ch1;
      circle_test_path[i].step2 = target_steps_ch2;
      circle_test_path[i].step3 = target_steps_ch3;
    } else {
      beep_flag = 1;
      return 0;
    }
  }

  path_total_points = total_points;
  Generate_Speed_Profile();
  return 1;
}

// ====================================================================
// RUN A CIRCLE (COMPUTE THE PATH, MOVE AUTOMATICALLY FROM THE CURRENT POSITION
// TO THE START POINT, THEN DRAW)
// ====================================================================
uint8_t Move_To_Circle(float xc, float yc, float z_target, float r_circle,
                       uint16_t total_points, uint16_t repeat_count) {
  // 1. Compute the circular path
  if (Draw_Circle_Trajectory(xc, yc, z_target, r_circle, total_points)) {
    run_sequence_state = 1;
    path_running = 1;
    start_delay_ms = 0;
    path_repeat_count = repeat_count;

    // PTP move to the start point (point 0, 5 mm above z_target)
    Move_To_Angles(circle_test_path[0].theta1, circle_test_path[0].theta2,
                   circle_test_path[0].theta3);
    return 1; // Success
  } else {
    beep_flag = 1;
    return 0; // Failure
  }
}

// ====================================================================
// DISCRETIZE AN EQUILATERAL TRIANGLE PATH AND COMPUTE THE TARGET POINTS
// ====================================================================
uint8_t Draw_Triangle_Trajectory(float xc, float yc, float z_target, float side,
                                 uint16_t total_points) {
  if (total_points > TEST_POINTS) {
    total_points = TEST_POINTS;
  }
  if (total_points < 4) {
    total_points = 4; // A triangle needs at least 4 points
  }
  if (side < 0.0f) {
    side = -side;
  }

  // Compute the 3 vertices of the equilateral triangle, apex pointing up (+Y)
  float R = side / SQRT3;          // Circumradius
  float r = side / (2.0f * SQRT3); // Inradius

  float x0 = xc;
  float y0 = yc + R;

  float x1 = xc - side / 2.0f;
  float y1 = yc - r;

  float x2 = xc + side / 2.0f;
  float y2 = yc - r;

  uint16_t points_per_edge = total_points / 3;

  for (uint16_t i = 0; i < total_points; i++) {
    // Distribute points over the 3 edges; each edge has its own minimum-jerk profile
    uint8_t edge = i / points_per_edge;
    if (edge > 2)
      edge = 2; // Guard the edge index

    uint16_t step_idx = i - edge * points_per_edge;
    uint16_t steps_in_this_edge =
        (edge == 2) ? (total_points - 2 * points_per_edge) : points_per_edge;

    float t = (steps_in_this_edge > 1)
                  ? ((float)step_idx / (float)(steps_in_this_edge - 1))
                  : 1.0f;
    float fraction = t * t * t * (10.0f - 15.0f * t + 6.0f * t * t);

    float target_x, target_y;
    float target_z = z_target;

    if (edge == 0) { // Edge 1: V0 -> V1
      target_x = x0 + (x1 - x0) * fraction;
      target_y = y0 + (y1 - y0) * fraction;
    } else if (edge == 1) { // Edge 2: V1 -> V2
      target_x = x1 + (x2 - x1) * fraction;
      target_y = y1 + (y2 - y1) * fraction;
    } else { // Edge 3: V2 -> V0
      target_x = x2 + (x0 - x2) * fraction;
      target_y = y2 + (y0 - y2) * fraction;
    }

    // Solve inverse kinematics
    JointAngles target_angles =
        Delta_Inverse_Kinematics(target_x, target_y, target_z);

    if (target_angles.error == 0) {
      float angle1 =
          (target_angles.theta1 > 30.0f) ? 30.0f : target_angles.theta1;
      uint32_t target_steps_ch1 =
          (uint32_t)(((30.0f - angle1) * GEAR_RATIO * 10000.0f) / 360.0f);

      float angle2 =
          (target_angles.theta2 > 30.0f) ? 30.0f : target_angles.theta2;
      uint32_t target_steps_ch2 =
          (uint32_t)(((30.0f - angle2) * GEAR_RATIO * 10000.0f) / 360.0f);

      float angle3 =
          (target_angles.theta3 > 30.0f) ? 30.0f : target_angles.theta3;
      uint32_t target_steps_ch3 =
          (uint32_t)(((30.0f - angle3) * GEAR_RATIO * 10000.0f) / 360.0f);

      circle_test_path[i].x = target_x;
      circle_test_path[i].y = target_y;
      circle_test_path[i].theta1 = angle1;
      circle_test_path[i].theta2 = angle2;
      circle_test_path[i].theta3 = angle3;
      circle_test_path[i].step1 = target_steps_ch1;
      circle_test_path[i].step2 = target_steps_ch2;
      circle_test_path[i].step3 = target_steps_ch3;
    } else {
      beep_flag = 1;
      return 0; // Failure
    }
  }
  path_total_points = total_points;
  Generate_Speed_Profile();
  return 1;
}

// ====================================================================
// RUN AN EQUILATERAL TRIANGLE (COMPUTE THE PATH AND RUN IT AUTOMATICALLY)
// ====================================================================
uint8_t Move_To_Triangle(float xc, float yc, float z_target, float side,
                         uint16_t total_points) {
  if (Draw_Triangle_Trajectory(xc, yc, z_target, side, total_points)) {
    // Compute joint angles for the point 5 mm above the drawing start point
    float start_x = circle_test_path[0].x;
    float start_y = circle_test_path[0].y;
    float start_z = z_target;

    JointAngles high_angles =
        Delta_Inverse_Kinematics(start_x, start_y, start_z + 5.0f);
    if (high_angles.error == 0) {
      run_sequence_state = 1;
      path_running = 1;
      start_delay_ms = 0;
      path_repeat_count = 1;
      Move_To_Angles(high_angles.theta1, high_angles.theta2,
                     high_angles.theta3);
      return 1;
    } else {
      beep_flag = 1;
      return 0; // Failure (out of reach)
    }
  } else {
    beep_flag = 1;
    return 0;
  }
}

// ====================================================================
// DISCRETIZE A SQUARE PATH AND COMPUTE THE TARGET POINTS
// ====================================================================
uint8_t Draw_Square_Trajectory(float xc, float yc, float z_target, float side,
                               uint16_t total_points) {
  if (total_points > TEST_POINTS) {
    total_points = TEST_POINTS;
  }
  if (total_points < 5) {
    total_points = 5; // A square needs at least 5 points
  }
  if (side < 0.0f) {
    side = -side;
  }

  // Compute the 4 vertices of the square, edges parallel to the coordinate axes
  float half_side = side / 2.0f;
  float x0 = xc - half_side;
  float y0 = yc + half_side; // Top-Left
  float x1 = xc - half_side;
  float y1 = yc - half_side; // Bottom-Left
  float x2 = xc + half_side;
  float y2 = yc - half_side; // Bottom-Right
  float x3 = xc + half_side;
  float y3 = yc + half_side; // Top-Right

  uint16_t points_per_edge = total_points / 4;

  for (uint16_t i = 0; i < total_points; i++) {
    // Distribute points over the 4 edges; each edge has its own minimum-jerk profile
    uint8_t edge = i / points_per_edge;
    if (edge > 3)
      edge = 3; // Guard the edge index

    uint16_t step_idx = i - edge * points_per_edge;
    uint16_t steps_in_this_edge =
        (edge == 3) ? (total_points - 3 * points_per_edge) : points_per_edge;

    float t = (steps_in_this_edge > 1)
                  ? ((float)step_idx / (float)(steps_in_this_edge - 1))
                  : 1.0f;
    float fraction = t * t * t * (10.0f - 15.0f * t + 6.0f * t * t);

    float target_x, target_y;
    float target_z = z_target;

    if (edge == 0) { // Edge 1: V0 -> V1
      target_x = x0 + (x1 - x0) * fraction;
      target_y = y0 + (y1 - y0) * fraction;
    } else if (edge == 1) { // Edge 2: V1 -> V2
      target_x = x1 + (x2 - x1) * fraction;
      target_y = y1 + (y2 - y1) * fraction;
    } else if (edge == 2) { // Edge 3: V2 -> V3
      target_x = x2 + (x3 - x2) * fraction;
      target_y = y2 + (y3 - y2) * fraction;
    } else { // Edge 4: V3 -> V0
      target_x = x3 + (x0 - x3) * fraction;
      target_y = y3 + (y0 - y3) * fraction;
    }

    // Solve inverse kinematics
    JointAngles target_angles =
        Delta_Inverse_Kinematics(target_x, target_y, target_z);

    if (target_angles.error == 0) {
      float angle1 =
          (target_angles.theta1 > 30.0f) ? 30.0f : target_angles.theta1;
      uint32_t target_steps_ch1 =
          (uint32_t)(((30.0f - angle1) * GEAR_RATIO * 10000.0f) / 360.0f);

      float angle2 =
          (target_angles.theta2 > 30.0f) ? 30.0f : target_angles.theta2;
      uint32_t target_steps_ch2 =
          (uint32_t)(((30.0f - angle2) * GEAR_RATIO * 10000.0f) / 360.0f);

      float angle3 =
          (target_angles.theta3 > 30.0f) ? 30.0f : target_angles.theta3;
      uint32_t target_steps_ch3 =
          (uint32_t)(((30.0f - angle3) * GEAR_RATIO * 10000.0f) / 360.0f);

      circle_test_path[i].x = target_x;
      circle_test_path[i].y = target_y;
      circle_test_path[i].theta1 = angle1;
      circle_test_path[i].theta2 = angle2;
      circle_test_path[i].theta3 = angle3;
      circle_test_path[i].step1 = target_steps_ch1;
      circle_test_path[i].step2 = target_steps_ch2;
      circle_test_path[i].step3 = target_steps_ch3;
    } else {
      beep_flag = 1;
      return 0; // Failure
    }
  }
  path_total_points = total_points;
  Generate_Speed_Profile();
  return 1;
}

// ====================================================================
// RUN A SQUARE (COMPUTE THE PATH AND RUN IT AUTOMATICALLY)
// ====================================================================
uint8_t Move_To_Square(float xc, float yc, float z_target, float side,
                       uint16_t total_points) {
  if (Draw_Square_Trajectory(xc, yc, z_target, side, total_points)) {
    // Compute joint angles for the point 5 mm above the drawing start point
    float start_x = circle_test_path[0].x;
    float start_y = circle_test_path[0].y;
    float start_z = z_target;

    JointAngles high_angles =
        Delta_Inverse_Kinematics(start_x, start_y, start_z + 5.0f);
    if (high_angles.error == 0) {
      run_sequence_state = 1;
      path_running = 1;
      start_delay_ms = 0;
      path_repeat_count = 1;
      Move_To_Angles(high_angles.theta1, high_angles.theta2,
                     high_angles.theta3);
      return 1;
    } else {
      beep_flag = 1;
      return 0; // Failure (out of reach)
    }
  } else {
    beep_flag = 1;
    return 0;
  }
}

// ====================================================================
// DISCRETIZE A STRAIGHT-LINE PATH (LINEAR INTERPOLATION)
// ====================================================================
uint8_t Draw_Line_Trajectory(float start_x, float start_y, float start_z,
                             float end_x, float end_y, float end_z,
                             uint16_t total_points) {

  if (total_points > TEST_POINTS) {
    total_points = TEST_POINTS;
  }
  if (total_points < 2) {
    total_points = 2;
  }

  float dX = end_x - start_x;
  float dY = end_y - start_y;
  float dZ = end_z - start_z;

  for (uint16_t i = 0; i < total_points; i++) {

    // Use a 5th-order polynomial for Cartesian minimum-jerk interpolation
    float t =
        (total_points > 1) ? ((float)i / (float)(total_points - 1)) : 1.0f;
    float fraction = t * t * t * (10.0f - 15.0f * t + 6.0f * t * t);

    float target_x = start_x + dX * fraction;
    float target_y = start_y + dY * fraction;
    float target_z = start_z + dZ * fraction;

    JointAngles target_angles =
        Delta_Inverse_Kinematics(target_x, target_y, target_z);

    if (target_angles.error == 0) {
      float angle1 =
          (target_angles.theta1 > 30.0f) ? 30.0f : target_angles.theta1;
      uint32_t target_steps_ch1 =
          (uint32_t)(((30.0f - angle1) * GEAR_RATIO * 10000.0f) / 360.0f);

      float angle2 =
          (target_angles.theta2 > 30.0f) ? 30.0f : target_angles.theta2;
      uint32_t target_steps_ch2 =
          (uint32_t)(((30.0f - angle2) * GEAR_RATIO * 10000.0f) / 360.0f);

      float angle3 =
          (target_angles.theta3 > 30.0f) ? 30.0f : target_angles.theta3;
      uint32_t target_steps_ch3 =
          (uint32_t)(((30.0f - angle3) * GEAR_RATIO * 10000.0f) / 360.0f);

      circle_test_path[i].x = target_x;
      circle_test_path[i].y = target_y;
      circle_test_path[i].theta1 = angle1;
      circle_test_path[i].theta2 = angle2;
      circle_test_path[i].theta3 = angle3;
      circle_test_path[i].step1 = target_steps_ch1;
      circle_test_path[i].step2 = target_steps_ch2;
      circle_test_path[i].step3 = target_steps_ch3;
    } else {
      beep_flag = 1;
      return 0; // Failure
    }
  }
  path_total_points = total_points;
  Generate_Speed_Profile();
  return 1; // Success
}

// ====================================================================
// CARTESIAN MOTION CONTROL (INPUT X, Y, Z -> LINEAR INTERPOLATION -> RUN)
// ====================================================================
void Move_To_Pos(float target_x, float target_y, float target_z) {
  // Use the optimized straight-line interpolation for every Cartesian move
  Move_To_Pos_Line(target_x, target_y, target_z);
}

// ====================================================================
// STRAIGHT LINE FROM THE CURRENT POSITION TO THE TARGET (AUTOMATIC JOINT SPLITTING)
// ====================================================================
uint8_t Move_To_Pos_Line(float target_x, float target_y, float target_z) {
  // 1. Compute the distance from the current position to the target
  float dx = target_x - current_pos.x;
  float dy = target_y - current_pos.y;
  float dz = target_z - current_pos.z;
  float distance = sqrtf(dx * dx + dy * dy + dz * dz);

  // 2. Automatically compute the number of interpolation points from the
  // distance (e.g. 1 point per 5 mm)
  uint16_t total_points = (uint16_t)(distance / 5.0f);
  if (total_points < 10)
    total_points = 10;
  if (total_points > TEST_POINTS)
    total_points = TEST_POINTS;

  // 3. Generate the straight-line path
  if (Draw_Line_Trajectory(current_pos.x, current_pos.y, current_pos.z,
                           target_x, target_y, target_z, total_points)) {
    // 4. Set the running flag and start the point-array state machine
    run_sequence_state =
        2; // Start directly in state 2 (run directly in the interrupt)
    path_running = 1;
    path_repeat_count = 1;

    // Accelerate only, no deceleration, on the first transition of the linear path
    accel_ch1 = 1;
    decel_ch1 = 0;
    accel_ch2 = 1;
    decel_ch2 = 0;
    accel_ch3 = 1;
    decel_ch3 = 0;

    // Start the move to point 1 (the robot is already at point 0).
    // Set index before Move_To_Angles so the segment speed_factor is correct.
    current_point_idx = 1U;
    Move_To_Angles(circle_test_path[1].theta1, circle_test_path[1].theta2,
                   circle_test_path[1].theta3);
    current_point_idx = 2U;
    return 1;              // Success
  } else {
    // Non-blocking error report; the main loop sounds the buzzer without blocking telemetry.
    beep_flag = 1;
    return 0; // Failure (out of reach)
  }
}

// ====================================================================
// STRAIGHT LINE FROM POINT A TO POINT B (MOVE TO A FIRST, THEN DRAW THE
// LINE TO B)
// ====================================================================
uint8_t Move_To_Line_AB(float x1, float y1, float z1, float x2, float y2,
                        float z2) {
  float dx = x2 - x1;
  float dy = y2 - y1;
  float dz = z2 - z1;
  float distance = sqrtf(dx * dx + dy * dy + dz * dz);

  // Automatically compute the number of interpolation points from the distance
  // (e.g. 1 point per 5 mm)
  uint16_t total_points = (uint16_t)(distance / 5.0f);
  if (total_points < 10)
    total_points = 10;
  if (total_points > TEST_POINTS)
    total_points = TEST_POINTS;

  if (Draw_Line_Trajectory(x1, y1, z1, x2, y2, z2, total_points)) {
    // Compute joint angles for the point 5 mm above the drawing start point
    float start_x = x1;
    float start_y = y1;
    float start_z = z1;

    JointAngles high_angles =
        Delta_Inverse_Kinematics(start_x, start_y, start_z + 5.0f);
    if (high_angles.error == 0) {
      run_sequence_state = 1;
      path_running = 1;
      start_delay_ms = 1000;
      path_repeat_count = 1;

      // PTP move to the point 5 mm above the start point
      Move_To_Angles(high_angles.theta1, high_angles.theta2,
                     high_angles.theta3);
      return 1; // Success
    } else {
      beep_flag = 1;
      return 0; // Failure (out of reach)
    }
  } else {
    // Non-blocking error report; the main loop sounds the buzzer without blocking telemetry.
    beep_flag = 1;
    return 0; // Failure (out of reach)
  }
}

// ====================================================================
// LINEAR JOG ALONG THE X, Y, Z AXES
// ====================================================================
uint8_t Jog_Robot(char axis, float val) {
  float target_x = current_pos.x;
  float target_y = current_pos.y;
  float target_z = current_pos.z;

  if (axis == 'X' || axis == 'x') {
    target_x += val;
  } else if (axis == 'Y' || axis == 'y') {
    target_y += val;
  } else if (axis == 'Z' || axis == 'z') {
    target_z += val;
  } else {
    return 0; // Invalid axis
  }

  return Move_To_Pos_Line(target_x, target_y, target_z);
}

// CYCLE STATE MACHINE A -> B -> C -> A
// ====================================================================
void Process_Pick_Place_Cycle(void) {
  uint8_t issued_step;

  /* Close the previous Move as soon as the motion layer reports idle.
   * This is evaluated before cycle delay/state handling so adjacent Moves can
   * finish and start in the same main-loop invocation without losing Done(N). */
  if (dt_motion_active && !is_running && !path_running) {
    uint8_t finished_step = dt_move_step_id;

    DT_Move_Finish();

    if (finished_step == 25U) {
      DT_Cycle_Finish();
    }
  }

  if (!cycle_active)
    return; // Exit if the cycle is not active

  // Background (non-blocking) delay for the servo (no HAL_Delay, to avoid stalling the MCU)
  if (cycle_delay_tick > 0) {
    if (HAL_GetTick() < cycle_delay_tick) {
      return;
    } else {
      cycle_delay_tick = 0; // Delay elapsed, continue
    }
  }

  // Wait until the robot finishes the current interpolated move before changing state
  if (is_running || path_running)
    return;

  /* cycle_state is incremented immediately after issuing a motion command,
   * therefore latch the issuing state BEFORE entering the switch. */
  issued_step = cycle_state;

  switch (cycle_state) {
  case 1: // Home -> A1
    Move_To_Pos_Line(POS_X_A, POS_Y_A, Z_HIGH);
    cycle_state++;
    break;

  case 2: // A1 -> A2 (move down to pick)
    DT_Cycle_Begin();
    Move_To_Pos_Line(POS_X_A, POS_Y_A, Z_LOW);
    cycle_state++;
    break;

  case 3: // Pause 200 ms (code value; older comment said 500 ms) for the robot to settle completely
    cycle_delay_tick = HAL_GetTick() + 200;
    cycle_state++;
    break;

  case 4: // ONLY grip the object at A + 200 ms delay (code value; older comment said 500 ms) for the servo to close
    Set_Servo_Angle(SERVO_GRIP);
    cycle_delay_tick = HAL_GetTick() + 200;
    cycle_state++;
    break;

  case 5: // Only after gripping firmly, retract up to A1
    Move_To_Pos_Line(POS_X_A, POS_Y_A, Z_HIGH);
    cycle_state++;
    break;

  case 6: // A1 -> B1
    Move_To_Pos_Line(POS_X_B, POS_Y_B, Z_HIGH);
    cycle_state++;
    break;

  case 7: // B1 -> B2 (move down to release)
    Move_To_Pos_Line(POS_X_B, POS_Y_B, Z_LOW);
    cycle_state++;
    break;

  case 8: // ONLY release the object at B + 200 ms delay (code value; older comment said 1000 ms) for the release to finish
    Set_Servo_Angle(SERVO_RELEASE);
    cycle_delay_tick = HAL_GetTick() + 200;
    cycle_state++;
    break;

  case 9: // Only after the release is done, retract up to B1
    Move_To_Pos_Line(POS_X_B, POS_Y_B, Z_HIGH);
    cycle_state++;
    break;

  case 10: // B1 -> B2 (move down to pick again)
    Move_To_Pos_Line(POS_X_B, POS_Y_B, Z_LOW);
    cycle_state++;
    break;

  case 11: // Pause 200 ms (code value; older comment said 500 ms) for the robot to settle
    cycle_delay_tick = HAL_GetTick() + 200;
    cycle_state++;
    break;

  case 12: // ONLY grip the object at B + 200 ms delay (code value; older comment said 500 ms) for the servo to close
    Set_Servo_Angle(SERVO_GRIP);
    cycle_delay_tick = HAL_GetTick() + 200;
    cycle_state++;
    break;

  case 13: // Gripped; now retract up to B1
    Move_To_Pos_Line(POS_X_B, POS_Y_B, Z_HIGH);
    cycle_state++;
    break;

  case 14: // B1 -> C1
    Move_To_Pos_Line(POS_X_C, POS_Y_C, Z_HIGH);
    cycle_state++;
    break;

  case 15: // C1 -> C2 (move down to release)
    Move_To_Pos_Line(POS_X_C, POS_Y_C, Z_LOW);
    cycle_state++;
    break;

  case 16: // ONLY release the object at C + 200 ms delay (code value; older comment said 1000 ms) for the release to finish
    Set_Servo_Angle(SERVO_RELEASE);
    cycle_delay_tick = HAL_GetTick() + 200;
    cycle_state++;
    break;

  case 17: // Released; now retract up to C1
    Move_To_Pos_Line(POS_X_C, POS_Y_C, Z_HIGH);
    cycle_state++;
    break;

  case 18: // C1 -> C2 (move down to pick again)
    Move_To_Pos_Line(POS_X_C, POS_Y_C, Z_LOW);
    cycle_state++;
    break;

  case 19: // Pause 200 ms (code value; older comment said 500 ms) for the robot to settle
    cycle_delay_tick = HAL_GetTick() + 200;
    cycle_state++;
    break;

  case 20: // ONLY grip the object at C + 200 ms delay (code value; older comment said 500 ms) for the servo to close
    Set_Servo_Angle(SERVO_GRIP);
    cycle_delay_tick = HAL_GetTick() + 200;
    cycle_state++;
    break;

  case 21: // Gripped; now retract up to C1
    Move_To_Pos_Line(POS_X_C, POS_Y_C, Z_HIGH);
    cycle_state++;
    break;

  case 22: // C1 -> A1
    Move_To_Pos_Line(POS_X_A, POS_Y_A, Z_HIGH);
    cycle_state++;
    break;

  case 23: // A1 -> A2 (move down to release)
    Move_To_Pos_Line(POS_X_A, POS_Y_A, Z_LOW);
    cycle_state++;
    break;

  case 24: // ONLY release the object at A + 200 ms delay (code value; older comment said 1000 ms) for the release to finish
    Set_Servo_Angle(SERVO_RELEASE);
    cycle_delay_tick = HAL_GetTick() + 200;
    cycle_state++;
    break;

  case 25: // Released; now retract up to A1
    Move_To_Pos_Line(POS_X_A, POS_Y_A, Z_HIGH);
    // Loop: go back to step 2 to move down to A2, pick, and repeat from the start
    cycle_state = 2;
    break;

  default:
    DT_Cycle_Abort();
    cycle_active = 0;
    break;
  }

  /* Begin lifecycle only if this state actually started the motion layer.
   * Delay/servo states therefore never create a Move ID. */
  if (!dt_motion_active && (is_running || path_running)) {
    DT_Move_Begin(issued_step);
  }
}