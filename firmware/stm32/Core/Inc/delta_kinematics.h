#ifndef __DELTA_KINEMATICS_H
#define __DELTA_KINEMATICS_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Private typedef -----------------------------------------------------------*/
typedef struct {
  float x;
  float y;
  float z;
  uint8_t error; // 0: OK, 1: math error (cannot be computed)
} Position3D;

typedef struct {
  float theta1;
  float theta2;
  float theta3;
  uint8_t error; // 0: OK, 1: error (outside the robot's reach)
} JointAngles;

typedef struct {
  float x;
  float y;
  float theta1;
  float theta2;
  float theta3;
  uint32_t step1;
  uint32_t step2;
  uint32_t step3;
  float speed_factor; // Velocity scaling factor [0.15 - 1.0]
} WayPointDebug;

/* Private define ------------------------------------------------------------*/
// --- ROBOT DIMENSIONS ---
#define GEAR_RATIO 10.0f // Gearbox ratio
#define R_BASE 94.0f     // Base (upper) platform radius (mm)
#define R_END 37.5f      // End-effector (lower) platform radius (mm)
#define L1 180.28f       // Upper arm length (mm)
#define L2 382.0f        // Forearm length (mm)

#define TOOL_OFFSET_Z 32.0f

// Precomputed trigonometric constants to save CPU time
#define SQRT3 1.73205081f
#define SIN30 0.5f
#define TAN60 1.73205081f

// --- M_PI FALLBACK (fixes missing M_PI) ---
#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

#define TEST_POINTS 120

/* Exported variables --------------------------------------------------------*/
extern volatile uint16_t base_move_delay;
extern volatile WayPointDebug circle_test_path[TEST_POINTS];
extern volatile uint16_t path_total_points;

/* Exported functions prototypes ---------------------------------------------*/
Position3D Delta_Forward_Kinematics(float theta1, float theta2, float theta3);
JointAngles Delta_Inverse_Kinematics(float x, float y, float z_user);
float Get_Joint_Angle(uint32_t toggle_count);
void Generate_Speed_Profile(void);
void Set_Robot_Speed(uint8_t speed_rpm);

#ifdef __cplusplus
}
#endif

#endif /* __DELTA_KINEMATICS_H */
