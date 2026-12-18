#include "delta_kinematics.h"
#include <math.h>

// COMPUTE AND SET THE GLOBAL VELOCITY PROFILE (SPEED FACTOR) FOR THE
// PATH
void Generate_Speed_Profile(void) {
  if (path_total_points == 0)
    return;

  // 1. Find the corners where the motion direction changes abruptly
  static uint8_t corners[TEST_POINTS];
  for (uint16_t i = 0; i < TEST_POINTS; i++) {
    corners[i] = 0;
  }
  corners[0] =
      1; // First point always ramps to 0 (starts from standstill)
  corners[path_total_points - 1] = 1; // Last point always ramps to 0 (full stop)

  for (uint16_t i = 1; i < path_total_points - 1; i++) {
    float dx1 = circle_test_path[i].x - circle_test_path[i - 1].x;
    float dy1 = circle_test_path[i].y - circle_test_path[i - 1].y;
    float len1 = sqrtf(dx1 * dx1 + dy1 * dy1);

    float dx2 = circle_test_path[i + 1].x - circle_test_path[i].x;
    float dy2 = circle_test_path[i + 1].y - circle_test_path[i].y;
    float len2 = sqrtf(dx2 * dx2 + dy2 * dy2);

    if (len1 > 0.01f && len2 > 0.01f) {
      float dot = (dx1 * dx2 + dy1 * dy2) / (len1 * len2);
      // Turn angle between 2 consecutive segments greater than 15 deg (cos(15) ~ 0.9659)
      if (dot < 0.9659f) {
        corners[i] = 1;
      }
    }
  }

  // 2. Smoothly interpolate speed_factor for each point based on the distance
  // to the nearest corner (S-curve)
  const uint16_t RAMP_LEN = 8; // Number of points used to decelerate / accelerate
  const float MIN_SPEED_FACTOR =
      0.15f; // Minimum speed ratio at a corner (15% of max speed)

  for (uint16_t i = 0; i < path_total_points; i++) {
    uint16_t min_dist = 9999;
    for (uint16_t c = 0; c < path_total_points; c++) {
      if (corners[c]) {
        uint16_t dist = (i > c) ? (i - c) : (c - i);
        if (dist < min_dist) {
          min_dist = dist;
        }
      }
    }

    if (min_dist >= RAMP_LEN) {
      circle_test_path[i].speed_factor = 1.0f;
    } else {
      float t = (float)min_dist / (float)RAMP_LEN;
      // Cubic smoothstep polynomial: f(t) = 3t^2 - 2t^3
      float f_t = t * t * (3.0f - 2.0f * t);
      circle_test_path[i].speed_factor =
          MIN_SPEED_FACTOR + (1.0f - MIN_SPEED_FACTOR) * f_t;
    }
  }
}

// Convert the toggle count to the actual arm rotation angle (deg)
float Get_Joint_Angle(uint32_t toggle_count) {
  // 10000 pulses (toggle count) = 1 motor revolution
  // Offset: 30.0 deg corresponds to 0 pulses (new sign convention: rotating up is +)
  return 30.0f - ((float)toggle_count / 10000.0f) * (360.0f / GEAR_RATIO);
}

// ====================================================================
// FORWARD KINEMATICS (FIXED TO MATCH THE PHYSICAL AXIS FRAME)
// ====================================================================
Position3D Delta_Forward_Kinematics(float theta1, float theta2, float theta3) {
  Position3D pos = {0.0f, 0.0f, 0.0f, 0};

  // Flip sign from the new user convention to the old kinematic convention
  // (physics/math)
  theta1 = -theta1;
  theta2 = -theta2;
  theta3 = -theta3;

  // 1. Motor mapping: convert angles from the physical hardware to the code math
  // frame. Channel 1 = top-right (math axis 2), Channel 2 = top-left (math
  // axis 3), Channel 3 = bottom (math axis 1)
  float t1 = theta3 * (M_PI / 180.0f); // Math Axis 1 = Channel 3 (bottom)
  float t2 = theta1 * (M_PI / 180.0f); // Math Axis 2 = Channel 1 (top-right)
  float t3 = theta2 * (M_PI / 180.0f); // Math Axis 3 = Channel 2 (top-left)

  float t = R_BASE - R_END;

  // Three-sphere intersection (core algorithm unchanged)
  float y1 = -(t + L1 * cosf(t1));
  float z1 = -L1 * sinf(t1);

  float y2 = (t + L1 * cosf(t2)) * SIN30;
  float x2 = y2 * TAN60;
  float z2 = -L1 * sinf(t2);

  float y3 = (t + L1 * cosf(t3)) * SIN30;
  float x3 = -y3 * TAN60;
  float z3 = -L1 * sinf(t3);

  float dnm = (y2 - y1) * x3 - (y3 - y1) * x2;
  float w1 = y1 * y1 + z1 * z1;
  float w2 = x2 * x2 + y2 * y2 + z2 * z2;
  float w3 = x3 * x3 + y3 * y3 + z3 * z3;

  float a1 = (z2 - z1) * (y3 - y1) - (z3 - z1) * (y2 - y1);
  float b1 = -((w2 - w1) * (y3 - y1) - (w3 - w1) * (y2 - y1)) / 2.0f;

  float a2 = -(z2 - z1) * x3 + (z3 - z1) * x2;
  float b2 = ((w2 - w1) * x3 - (w3 - w1) * x2) / 2.0f;

  float a = a1 * a1 + a2 * a2 + dnm * dnm;
  float b = 2.0f * (a1 * b1 + a2 * (b2 - y1 * dnm) - z1 * dnm * dnm);
  float c = (b2 - y1 * dnm) * (b2 - y1 * dnm) + b1 * b1 +
            dnm * dnm * (z1 * z1 - L2 * L2);

  float d = b * b - 4.0f * a * c;

  if (d < 0.0f) {
    pos.error = 1;
    return pos;
  }

  // Raw coordinates in the code frame
  float z_code = -0.5f * (b + sqrtf(d)) / a;
  float x_code = (a1 * z_code + b1) / dnm;
  float y_code = (a2 * z_code + b2) / dnm;

  // 2. Map back to the user (physical) frame: X_user = X_code, Y_user = Y_code
  pos.x = x_code;
  pos.y = y_code;
  pos.z = z_code + TOOL_OFFSET_Z;

  return pos;
}

// ====================================================================
// INVERSE KINEMATICS
// ====================================================================
JointAngles Delta_Inverse_Kinematics(float x, float y, float z_user) {
  JointAngles angles = {0.0f, 0.0f, 0.0f, 0};

  // 1. Convert user coordinates to the code math frame (axis directions
  // unchanged)
  float x_code = x;
  float y_code = y;
  float z = z_user - TOOL_OFFSET_Z;

  float t = R_BASE - R_END;
  float sqrt3_div2 = SQRT3 * 0.5f;

  // --- MATH AXIS 1 -> MOTOR ON CHANNEL 3 (bottom) ---
  float E1 = 2.0f * L1 * (y_code + t);
  float F1 = 2.0f * L1 * z;
  float G1 =
      x_code * x_code + (y_code + t) * (y_code + t) + z * z + L1 * L1 - L2 * L2;
  float R1 = sqrtf(E1 * E1 + F1 * F1);
  if (R1 < 1e-5f || (-G1 / R1) < -1.0f || (-G1 / R1) > 1.0f) {
    angles.error = 1;
    return angles;
  }
  // Flip the angle sign per the new convention (rotating up is +)
  angles.theta3 = -((atan2f(F1, E1) + acosf(-G1 / R1)) *
                    (180.0f / M_PI)); // Output to THETA 3 (channel 3)

  // --- MATH AXIS 2 -> MOTOR ON CHANNEL 1 (top-right)
  // ---
  float E2 = -2.0f * L1 * (x_code * sqrt3_div2 + y_code * 0.5f - t);
  float F2 = 2.0f * L1 * z;
  float x_m2 = x_code - t * sqrt3_div2;
  float y_m2 = y_code - t * 0.5f;
  float G2 = x_m2 * x_m2 + y_m2 * y_m2 + z * z + L1 * L1 - L2 * L2;
  float R2 = sqrtf(E2 * E2 + F2 * F2);
  if (R2 < 1e-5f || (-G2 / R2) < -1.0f || (-G2 / R2) > 1.0f) {
    angles.error = 1;
    return angles;
  }
  // Flip the angle sign per the new convention (rotating up is +)
  angles.theta1 = -((atan2f(F2, E2) + acosf(-G2 / R2)) *
                    (180.0f / M_PI)); // Output to THETA 1 (channel 1)

  // --- MATH AXIS 3 -> MOTOR ON CHANNEL 2 (top-left)
  // ---
  float E3 = -2.0f * L1 * (-x_code * sqrt3_div2 + y_code * 0.5f - t);
  float F3 = 2.0f * L1 * z;
  float x_m3 = x_code + t * sqrt3_div2;
  float y_m3 = y_code - t * 0.5f;
  float G3 = x_m3 * x_m3 + y_m3 * y_m3 + z * z + L1 * L1 - L2 * L2;
  float R3 = sqrtf(E3 * E3 + F3 * F3);
  if (R3 < 1e-5f || (-G3 / R3) < -1.0f || (-G3 / R3) > 1.0f) {
    angles.error = 1;
    return angles;
  }
  // Flip the angle sign per the new convention (rotating up is +)
  angles.theta2 = -((atan2f(F3, E3) + acosf(-G3 / R3)) *
                    (180.0f / M_PI)); // Output to THETA 2 (channel 2)

  return angles;
}

// ====================================================================
// SET ROBOT SPEED IN REVOLUTIONS PER MINUTE (RPM FROM 1 TO 240)
// ====================================================================
void Set_Robot_Speed(uint8_t speed_rpm) {
  if (speed_rpm > 240)
    speed_rpm = 240;
  if (speed_rpm < 1)
    speed_rpm = 1;

  // Delay (ticks) computed from the RPM speed:
  // RPM = (6 * f_timer) / (1000 * D) = 1008000 / D  => D = 1008000 / RPM
  uint32_t calc_delay = 1008000 / speed_rpm;

  // Hardware limits of the 16-bit timer at 168 MHz (Prescaler = 0):
  // - Max speed 240 RPM corresponds to a delay of 4200 ticks.
  // - The practical min speed is limited by the 16-bit register (max 65535
  // ticks), approx. 15.4 RPM.
  // - The delay is clamped to the safe range [4200, 60000] ticks (equivalent
  // to [16.8 RPM, 240 RPM]).
  if (calc_delay > 60000) {
    base_move_delay = 60000;
  } else if (calc_delay < 4200) {
    base_move_delay = 4200;
  } else {
    base_move_delay = (uint16_t)calc_delay;
  }
}
