/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : Main program body
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 STMicroelectronics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
/* ================================================================
 * ROBOT DELTA DIGITAL TWIN - CANONICAL FIRMWARE REVISION
 * RobotDelta_STM32_FINAL_R2_STABLE_100HZ_2026-10-08
 *
 * Stable Digital Twin revision: non-blocking homing, lean TIM1 ISR,
 * DMA queued UART1 TX and DWT-based 100 Hz telemetry scheduling.
 * Architecture preserved:
 *   - STM32 owns realtime motion
 *   - qCmd comes from toggle_count
 *   - UART1 Digital Twin stream = 460800 baud, ~100 Hz
 *   - ROS topics / DT frame / mathematical mapping unchanged
 * ================================================================ */

	#include <math.h>
	#include <stdio.h>
  #include <string.h>
  #include "trajectory.h"
	
	// Add the MATLAB/ROS trajectory protocol modules
	#include "trajectory_protocol.h"
	#include "trajectory_buffer.h"
	#include "trajectory_manager.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;
TIM_HandleTypeDef htim5;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;
DMA_HandleTypeDef hdma_usart1_tx;

/* USER CODE BEGIN PV */
// --- SPEED (DELAY TICKS) ---
// Formula: delay = 1,008,000 / speed_RPM (with PSC = 0)
	volatile uint16_t delay_ch1 = 16800;  // ~ 60 RPM
	volatile uint16_t delay_ch2 = 16800;   // ~ 60 RPM
	volatile uint16_t delay_ch3 = 16800;   // ~ 60 RPM
	volatile uint16_t base_move_delay = 30000; // FINAL_R1: tuned PTP baseline // Base path speed


// --- Step (toggle) counters ---
	volatile uint32_t toggle_count_ch1 = 0;
	volatile uint32_t toggle_count_ch2 = 0;
	volatile uint32_t toggle_count_ch3 = 0;

// --- RUN STATE & BUTTON DEBOUNCE ---
	volatile uint8_t is_running = 0;         // 0: stopped, 1: running
	volatile uint32_t last_start_press = 0;  // Time of the last START press
	volatile uint32_t last_stop_press = 0;   // Time of the last STOP press	

	// --- BUZZER ---
	volatile uint8_t beep_flag = 0;
	volatile uint8_t buzzer_active = 0;
	volatile uint32_t buzzer_start_tick = 0;
	volatile uint8_t trigger_home_flag = 0; // Flag: RESET button requested return to Home

	
	// --- HOMING STATE VARIABLES ---
	volatile uint8_t is_homing = 0;      // 0: not homing, 1: homing in progress
	volatile uint8_t home_state_ch1 = 0; // 0: idle, 1: moving up to the limit switch, 2: moving down to find Z, 3: done
	volatile uint8_t home_state_ch2 = 0; 
	volatile uint8_t home_state_ch3 = 0;
	
	Position3D current_pos; // Current Cartesian position of the robot
	volatile JointAngles test_angles;
	
	// --- ACCELERATION / DECELERATION (RAMPING) FLAGS ---
	volatile uint8_t accel_ch1 = 1, decel_ch1 = 1;
	volatile uint8_t accel_ch2 = 1, decel_ch2 = 1;
	volatile uint8_t accel_ch3 = 1, decel_ch3 = 1;

	volatile uint32_t segment_start_ch1 = 0;
	volatile uint32_t segment_start_ch2 = 0;
	volatile uint32_t segment_start_ch3 = 0;


	
	// --- JOINT-SPACE (PTP) MOTION TARGETS ---
	volatile uint32_t target_pulses_ch1 = 0;
	volatile uint32_t target_pulses_ch2 = 0;
	volatile uint32_t target_pulses_ch3 = 0;
	
	uint32_t led_last_blink = 0; // Time of the last LED toggle
	uint32_t last_fk_update_tick = 0;        // Rate-limits command-side FK to ~100 Hz
	uint32_t path_start_wait_tick = 0;       // Non-blocking phase-transition delay
	uint8_t path_start_wait_active = 0;

	
	// --- ENCODER READINGS OF THE 3 SERVOS (FOR MONITORING / DEBUG) ---
	volatile int32_t encoder_pulse_ch1 = 0;
	volatile int32_t encoder_pulse_ch2 = 0;
	volatile int32_t encoder_pulse_ch3 = 0;

	volatile float encoder_angle_ch1 = 0.0f;
	volatile float encoder_angle_ch2 = 0.0f;
	volatile float encoder_angle_ch3 = 0.0f;

	volatile float encoder_arm_angle_ch1 = 0.0f;
	volatile float encoder_arm_angle_ch2 = 0.0f;
	volatile float encoder_arm_angle_ch3 = 0.0f;

	// --- DIGITAL TWIN STREAM 100 Hz: authoritative schedule uses DWT microseconds ---
	volatile uint8_t ros2_stream_enabled = 1;
	static const uint64_t ros2_tx_interval_us = 10000ULL;
	static uint64_t next_ros2_tx_us = 0ULL;
	volatile uint32_t ros2_telemetry_generated_count = 0U;
	volatile uint32_t ros2_telemetry_drop_count = 0U;
	volatile uint32_t ros2_scheduler_missed_count = 0U;

	// --- UART1 RX diagnostics ---
	volatile uint32_t uart1_rx_overflow_count = 0U;
	volatile uint32_t uart1_rx_error_count = 0U;

	// --- UART1 TX queue + DMA: all UART1 responses and DT frames are non-blocking ---
	#define UART1_TX_QUEUE_DEPTH 16U
	#define UART1_TX_SLOT_SIZE   384U
	typedef struct {
		uint16_t len;
		uint8_t data[UART1_TX_SLOT_SIZE];
	} UART1_TxSlot_t;
	static UART1_TxSlot_t uart1_tx_queue[UART1_TX_QUEUE_DEPTH];
	static volatile uint8_t uart1_tx_head = 0U;
	static volatile uint8_t uart1_tx_tail = 0U;
	static volatile uint8_t uart1_tx_active = 0U;
	volatile uint32_t uart1_tx_queue_drop_count = 0U;
	volatile uint32_t uart1_tx_dma_error_count = 0U;

	// --- Non-blocking homing state ---
	typedef enum {
		HOME_PHASE_IDLE = 0U,
		HOME_PHASE_SEEK,
		HOME_PHASE_SETTLE,
		HOME_PHASE_SUCCESS_BEEP,
		HOME_PHASE_ERROR_BEEP
	} HomePhase_t;
	static volatile HomePhase_t home_phase = HOME_PHASE_IDLE;
	static uint32_t home_start_tick = 0U;
	static uint32_t home_buzzer_tick = 0U;
	static uint32_t home_phase_tick = 0U;
	static uint8_t home_beep_toggle_count = 0U;

	// --- Precomputed ramp lengths reduce arithmetic inside TIM1 ISR ---
	static volatile uint16_t ramp_len_ch1 = 0U;
	static volatile uint16_t ramp_len_ch2 = 0U;
	static volatile uint16_t ramp_len_ch3 = 0U;

	// --- MCU MICROSECOND-RESOLUTION TIMESTAMP BASED ON DWT CYCCNT ---
	volatile uint64_t encoder_timestamp_us = 0;
	static uint32_t dwt_last_cycle = 0;
	static uint64_t dwt_cycle_high = 0;
	static uint32_t dwt_cycles_per_us = 0;

	#define RING_BUF_SIZE 256
	volatile uint8_t rx_ring_buf[RING_BUF_SIZE];
	volatile uint16_t ring_head = 0;
	volatile uint16_t ring_tail = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM1_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_TIM4_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM5_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */
	void Robot_Home(void);
	void Robot_Home_Update(void);
	void Move_To_Angles(float target_a1, float target_a2, float target_a3);
	static void Start_Path_Segment(uint16_t index);
	void Process_MATLAB_Command(void);
	void Set_Servo_Angle(uint16_t angle);
	void UART1_Send_ROS2_DigitalTwin_Data(void);
	void DWT_Micros_Init(void);
	uint64_t DWT_GetMicros64(void);
	HAL_StatusTypeDef UART1_Transmit_Queued(UART_HandleTypeDef *huart, uint8_t *pData, uint16_t Size, uint32_t Timeout);
	void UART1_TxService(void);
	
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/**
  * @brief  Initialize DWT CYCCNT to provide microsecond timestamps.
  * @note   Does not use TIM3/TIM4/TIM5, which are used by the encoders.
  */
void DWT_Micros_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;

    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    dwt_last_cycle = 0U;
    dwt_cycle_high = 0ULL;
    dwt_cycles_per_us = SystemCoreClock / 1000000U;
}

/**
  * @brief  Return the time since DWT initialization, in microseconds.
  * @note   Extends the 32-bit cycle counter to 64 bits by detecting rollover.
  */
uint64_t DWT_GetMicros64(void)
{
    uint32_t current_cycle = DWT->CYCCNT;

    if (current_cycle < dwt_last_cycle)
    {
        dwt_cycle_high += (1ULL << 32);
    }

    dwt_last_cycle = current_cycle;

    if (dwt_cycles_per_us == 0U)
    {
        return 0ULL;
    }

    return (dwt_cycle_high + (uint64_t)current_cycle) /
           (uint64_t)dwt_cycles_per_us;
}

/* ================================================================
 * UART1 queued DMA transport
 * - Keeps ROS/command TX out of the main-loop critical path.
 * - Copies each outgoing frame into a private static slot.
 * - One DMA transfer is active at a time; completion starts the next.
 * ================================================================ */
static HAL_StatusTypeDef UART1_TxStartLocked(void)
{
    HAL_StatusTypeDef st;

    if (uart1_tx_active != 0U || uart1_tx_tail == uart1_tx_head)
    {
        return HAL_OK;
    }

    if (huart1.gState != HAL_UART_STATE_READY)
    {
        return HAL_BUSY;
    }

    uart1_tx_active = 1U;
    st = HAL_UART_Transmit_DMA(
        &huart1,
        uart1_tx_queue[uart1_tx_tail].data,
        uart1_tx_queue[uart1_tx_tail].len);

    if (st != HAL_OK)
    {
        uart1_tx_active = 0U;
        uart1_tx_dma_error_count++;
    }

    return st;
}

HAL_StatusTypeDef UART1_Transmit_Queued(
    UART_HandleTypeDef *huart,
    uint8_t *pData,
    uint16_t Size,
    uint32_t Timeout)
{
    uint8_t head;
    uint8_t next_head;
    uint32_t primask;
    HAL_StatusTypeDef st = HAL_OK;

    (void)Timeout;

    if (huart != &huart1)
    {
        /* Keep normal blocking behavior for other UARTs, if used later. */
        return HAL_UART_Transmit(huart, pData, Size, Timeout);
    }

    if (pData == NULL || Size == 0U || Size > UART1_TX_SLOT_SIZE)
    {
        return HAL_ERROR;
    }

    head = uart1_tx_head;
    next_head = (uint8_t)((head + 1U) % UART1_TX_QUEUE_DEPTH);

    if (next_head == uart1_tx_tail)
    {
        uart1_tx_queue_drop_count++;
        return HAL_BUSY;
    }

    memcpy(uart1_tx_queue[head].data, pData, Size);
    uart1_tx_queue[head].len = Size;

    primask = __get_PRIMASK();
    __disable_irq();

    /* Publish the completed slot only after its bytes are fully copied. */
    uart1_tx_head = next_head;
    st = UART1_TxStartLocked();

    if (primask == 0U)
    {
        __enable_irq();
    }

    /* HAL_BUSY here only means the slot is queued and will be retried. */
    return (st == HAL_ERROR) ? HAL_ERROR : HAL_OK;
}

void UART1_TxService(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    (void)UART1_TxStartLocked();
    if (primask == 0U)
    {
        __enable_irq();
    }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == NULL || huart->Instance != USART1)
    {
        return;
    }

    if (uart1_tx_active != 0U)
    {
        uart1_tx_tail = (uint8_t)((uart1_tx_tail + 1U) % UART1_TX_QUEUE_DEPTH);
    }

    uart1_tx_active = 0U;
    (void)UART1_TxStartLocked();
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart != NULL && huart->Instance == USART1)
    {
        uart1_tx_active = 0U;
        uart1_tx_dma_error_count++;
    }
}

/* Redirect every legacy UART1 HAL_UART_Transmit() call in this translation
 * unit to the queued DMA transport without rewriting the command protocol. */
#define HAL_UART_Transmit UART1_Transmit_Queued

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM1_Init();
  MX_USART1_UART_Init();
  MX_TIM4_Init();
  MX_TIM3_Init();
  MX_TIM5_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */

  // Enable the RXNE receive interrupt directly via the register (lightweight RX path).
  // Kept inside USER CODE 2 so that CubeMX code regeneration does not delete it.
  __HAL_UART_ENABLE_IT(&huart1, UART_IT_RXNE);

  TrajectoryProtocol_Init();
  TrajectoryManager_Init();

  // Initialize the MCU microsecond timestamp before the data stream starts
  DWT_Micros_Init();
  next_ros2_tx_us = DWT_GetMicros64() + ros2_tx_interval_us;
	
  // 0. Initialize encoder reading for the 3 servos (TIM5: PA0,PA1; TIM3: PA6,PA7; TIM4: PD12,PD13)
  Encoder_Init();
  Encoder_Reset_All();

  // 1. Set the direction pins (PE10, PE12, PE14)
  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_10 | GPIO_PIN_12 | GPIO_PIN_14, GPIO_PIN_SET); 
  
  // 2. Reset the step counters (start at the Home position = 8333 pulses)
  toggle_count_ch1 = 8333;
  toggle_count_ch2 = 8333;
  toggle_count_ch3 = 8333;
  
  // 3. Lock the initial state
  is_running = 0; // Make sure the robot stays idle after power-up until a button is pressed
	
	
	// 4. RUN HOMING RIGHT AFTER STARTUP
  // ============================================
  Robot_Home();
	
	// Inverse kinematics test
	// test_angles = Delta_Inverse_Kinematics(0.0f, 0.0f, -265.252258f); // enter the coordinates of the home (origin) position
	
	// Draw a circle centered at (0,0), Z = -350 mm, radius R = 50 mm, split into 12 points
  // Draw_Circle_Trajectory(0.0f, 0.0f, -262.0f, 80.0f, TEST_POINTS);
	
	
	
	// PWM output on TIM4 is disabled to avoid a conflict with the axis-3 encoder counter (TIM4 CH1/CH2)
	// HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_2);
	
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1) {
		uint64_t now_us;

		// Continuously update the encoders; homing and UART TX both run non-blocking.
		Encoder_Update();
		Robot_Home_Update();
		UART1_TxService();

		// Digital Twin 100 Hz uses the authoritative DWT clock, not HAL_GetTick().
		// Never burst/replay missed samples: one fresh frame is generated at most
		// once per main-loop pass, and a long stall realigns the next deadline.
		now_us = DWT_GetMicros64();
		if (ros2_stream_enabled == 1U && now_us >= next_ros2_tx_us) {
			uint64_t late_us = now_us - next_ros2_tx_us;
			if (late_us >= ros2_tx_interval_us) {
				ros2_scheduler_missed_count +=
					(uint32_t)(late_us / ros2_tx_interval_us);
			}
			UART1_Send_ROS2_DigitalTwin_Data();
			if (late_us >= (3ULL * ros2_tx_interval_us)) {
				next_ros2_tx_us = now_us + ros2_tx_interval_us;
			} else {
				next_ros2_tx_us += ros2_tx_interval_us;
			}
		}

		// Continuously check whether MATLAB / ROS2 has sent a complete packet to process
    Process_MATLAB_Command();
		
		
		TrajectoryManager_Update();
		
		// Set_Servo_Angle(0);    // angle = 50 -> grip object, angle = 0 -> release object
    // HAL_Delay(1000);
		
		// Run the pick-and-place cycle state machine in the background
      Process_Pick_Place_Cycle();
		
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
		
		// Check whether the RESET button requested a return to Home
		if (trigger_home_flag == 1) {
            trigger_home_flag = 0; // Clear the flag
            
            // Emergency-stop all current activity (same as the STOP button)
            DT_Move_Abort();
            DT_Cycle_Abort();
            cycle_active = 0;
            cycle_state = 0;
            cycle_delay_tick = 0;
            is_running = 0;
            path_running = 0;
            run_sequence_state = 0;
            HAL_TIM_OC_Stop_IT(&htim1, TIM_CHANNEL_1);
            HAL_TIM_OC_Stop_IT(&htim1, TIM_CHANNEL_2);
            HAL_TIM_OC_Stop_IT(&htim1, TIM_CHANNEL_3);
            HAL_GPIO_WritePin(GPIOD, GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10, GPIO_PIN_RESET);
            
            // Run homing to return to Home
            Robot_Home();
        }

		
		// HAL_GPIO_TogglePin(GPIOD, GPIO_PIN_7);
  
  // Wait 500 ms
		// HAL_Delay(500);
		
	// 0. NON-BLOCKING PD7 LED BLINK (500 ms on, 500 ms off) ---
        if (HAL_GetTick() - led_last_blink >= 500) {
            HAL_GPIO_TogglePin(GPIOD, GPIO_PIN_7); // Toggle pin PD7
            led_last_blink = HAL_GetTick();        // Update the timestamp
        }
		
		// NON-BLOCKING BUZZER: no HAL_Delay(200), so telemetry is not interrupted.
		if (beep_flag == 1U && !cycle_active && buzzer_active == 0U) {
            HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3, GPIO_PIN_RESET);
            buzzer_start_tick = HAL_GetTick();
            buzzer_active = 1U;
            beep_flag = 0U;
        } else if (beep_flag == 1U && cycle_active) {
            beep_flag = 0U;
        }

        if (buzzer_active == 1U &&
            (HAL_GetTick() - buzzer_start_tick >= 200U)) {
            HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3, GPIO_PIN_SET);
            buzzer_active = 0U;
        }
		if (is_homing == 0) {
            // current_pos is only needed for high-level planning/IK; FK does not need to run on every pulse.
            // Limited to ~100 Hz max to reduce CPU load while the 3 motors are running.
            static uint32_t last_t1 = 0xFFFFFFFFU;
            static uint32_t last_t2 = 0xFFFFFFFFU;
            static uint32_t last_t3 = 0xFFFFFFFFU;

            uint32_t now_fk = HAL_GetTick();

            if ((now_fk - last_fk_update_tick) >= 10U &&
                (toggle_count_ch1 != last_t1 ||
                 toggle_count_ch2 != last_t2 ||
                 toggle_count_ch3 != last_t3)) {

                uint32_t c1 = toggle_count_ch1;
                uint32_t c2 = toggle_count_ch2;
                uint32_t c3 = toggle_count_ch3;

                float t1 = Get_Joint_Angle(c1);
                float t2 = Get_Joint_Angle(c2);
                float t3 = Get_Joint_Angle(c3);

                current_pos = Delta_Forward_Kinematics(t1, t2, t3);

                last_t1 = c1;
                last_t2 = c2;
                last_t3 = c3;
                last_fk_update_tick = now_fk;
            }
        }
		if (run_sequence_state == 1) {
            // When Move_To_Angles reaches its target, wait start_delay_ms (NON-BLOCKING).
            if (is_running == 0) {
                uint8_t wait_done = 1U;

                if (start_delay_ms > 0U) {
                    if (path_start_wait_active == 0U) {
                        path_start_wait_tick = HAL_GetTick();
                        path_start_wait_active = 1U;
                        wait_done = 0U;
                    } else if ((HAL_GetTick() - path_start_wait_tick) < start_delay_ms) {
                        wait_done = 0U;
                    }
                }

                if (wait_done != 0U) {
                    path_start_wait_active = 0U;
                    start_delay_ms = 0U;

                    run_sequence_state = 2;
                    path_running = 1;

                    // Accelerate only, no deceleration, on the first transition segment.
                    accel_ch1 = 1; decel_ch1 = 0;
                    accel_ch2 = 1; decel_ch2 = 0;
                    accel_ch3 = 1; decel_ch3 = 0;

                    Start_Path_Segment(1U);
                    current_point_idx = 2U;
                }
            } else {
                path_start_wait_active = 0U;
            }
        } else {
            path_start_wait_active = 0U;
        }
        if (run_sequence_state == 2 && is_running == 0 && path_running == 1) {
            // A path is running but the robot has stopped (because the pulse difference between consecutive points is 0)
            if (current_point_idx < path_total_points) {
                segment_start_ch1 = toggle_count_ch1;
                segment_start_ch2 = toggle_count_ch2;
                segment_start_ch3 = toggle_count_ch3;

                // Start the next precomputed segment from main context.
                Start_Path_Segment(current_point_idx);
                current_point_idx++;
            } else {
                // One pass of the geometric path (from MATLAB) is complete
                if (path_repeat_count > 1) {
                    path_repeat_count--;
                    
                    // Start the next repetition from point 1 (the robot is already at the end/start point)
                    Start_Path_Segment(1U);
                    current_point_idx = 2U;
                } else {
                    path_repeat_count = 0;
                    path_running = 0;
                    run_sequence_state = 0;
                    current_point_idx = 0;
                    beep_flag = 1;

                    // DONE is emitted once by the is_running falling-edge detector below.
                }
            }
        }

        // --- REPORT COMPLETION OF A SINGLE (FK/IK) MOVE ---
        static uint8_t last_is_running = 0;
        if (last_is_running == 1 && is_running == 0 && path_running == 0 && run_sequence_state == 0) {
            // The robot has just fully stopped a point-to-point move (falling edge of is_running)
            HAL_UART_Transmit(&huart1, (uint8_t*)"DONE\n", 5, 100);
        }
        last_is_running = is_running;
        // -------------------------------------------------------------------


  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 25;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 65535;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_OC_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_TOGGLE;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_OC_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_OC_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_OC_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_ENABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 65535;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 8;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 8;
  if (HAL_TIM_Encoder_Init(&htim3, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 0;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 65535;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 8;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 8;
  if (HAL_TIM_Encoder_Init(&htim4, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */

}

/**
  * @brief TIM5 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM5_Init(void)
{

  /* USER CODE BEGIN TIM5_Init 0 */

  /* USER CODE END TIM5_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM5_Init 1 */

  /* USER CODE END TIM5_Init 1 */
  htim5.Instance = TIM5;
  htim5.Init.Prescaler = 0;
  htim5.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim5.Init.Period = 4294967295;
  htim5.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim5.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 8;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 8;
  if (HAL_TIM_Encoder_Init(&htim5, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim5, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM5_Init 2 */

  /* USER CODE END TIM5_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  /* Digital Twin UART1: MUST match ROS bridge baudrate. */
  huart1.Init.BaudRate = 460800;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 9600;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOE, LED_YELLOW_Pin|GPIO_PIN_3|GPIO_PIN_10|GPIO_PIN_12
                          |GPIO_PIN_14|LED_GREEN_Pin|LED_RED_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_8|GPIO_PIN_9|GPIO_PIN_10|GPIO_PIN_11
                          |GPIO_PIN_7, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(Buzzer_GPIO_Port, Buzzer_Pin, GPIO_PIN_SET);

  /*Configure GPIO pins : LED_YELLOW_Pin PE3 LED_GREEN_Pin LED_RED_Pin */
  GPIO_InitStruct.Pin = LED_YELLOW_Pin|GPIO_PIN_3|LED_GREEN_Pin|LED_RED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pins : PE10 PE12 PE14 */
  GPIO_InitStruct.Pin = GPIO_PIN_10|GPIO_PIN_12|GPIO_PIN_14;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pins : PB13 PB14 */
  GPIO_InitStruct.Pin = GPIO_PIN_13|GPIO_PIN_14;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : PD8 PD9 PD10 PD11
                           PD7 */
  GPIO_InitStruct.Pin = GPIO_PIN_8|GPIO_PIN_9|GPIO_PIN_10|GPIO_PIN_11
                          |GPIO_PIN_7;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pins : PC6 PC7 PC8 */
  GPIO_InitStruct.Pin = GPIO_PIN_6|GPIO_PIN_7|GPIO_PIN_8;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : PC10 BTN_START_Pin */
  GPIO_InitStruct.Pin = GPIO_PIN_10|BTN_START_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : BTN_STOP_Pin BTN_RESET_Pin */
  GPIO_InitStruct.Pin = BTN_STOP_Pin|BTN_RESET_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pin : Buzzer_Pin */
  GPIO_InitStruct.Pin = Buzzer_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(Buzzer_GPIO_Port, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI1_IRQn);

  HAL_NVIC_SetPriority(EXTI2_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI2_IRQn);

  HAL_NVIC_SetPriority(EXTI9_5_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);

  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
// ====================================================================
// EXTERNAL BUTTON INTERRUPT (EXTI) - HANDLES START (PC11) AND STOP (PD1)
// ====================================================================
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    uint32_t current_time = HAL_GetTick(); // Current system time (ms)

    // START button pressed (pin PC11)
    if (GPIO_Pin == GPIO_PIN_11) {
        if (current_time - last_start_press > 200) { // 200 ms debounce
					
            // Beep only when NOT in the pick-and-place cycle
            if (!cycle_active) beep_flag = 1;
            
            // If the robot is idle (homing finished)
            if (is_running == 0 && is_homing == 0 && run_sequence_state == 0) {
							
						   	Set_Robot_Speed(100); 
						//	Move_Servo1_Pulses(10000);
                // [SCENARIO 2] - CIRCULAR PATH (automatic smooth, closed-path interpolation)
							
							// Run the circle with a configurable repeat count (e.g. 10 times)
						//	Move_To_Circle(0.0f, 0.0f, -355.0f, 80.0f, TEST_POINTS, 1);
							
						//	Set_Robot_Speed(100); 
                
                // START THE PICK-AND-PLACE CYCLE
             cycle_active = 1;
             cycle_state = 1;
           //  Set_Servo_Angle(SERVO_RELEASE); // Open the gripper, ready
							
						//	Set_Servo_Angle(180);
							
							//	Set_Robot_Speed(60);
                // [SCENARIO 3] - STRAIGHT-LINE PATH (NEW)
                   // Move_To_Pos_Line(0.0f, 0.0f, -300.0f);
							
										 // Move_To_Pos_Line(100.0f, 0.0f, -400.0f);

                // [SCENARIO 4] - EQUILATERAL TRIANGLE PATH (smooth minimum-jerk interpolation)
                //    Move_To_Triangle(0.0f, 0.0f, -350.0f, 300.0f, TEST_POINTS);
								// Set_Robot_Speed(1);
                // [SCENARIO 5] - SQUARE PATH (smooth minimum-jerk interpolation - enabled for test runs)
              //  Move_To_Square(0.0f, 0.0f, -300.0f, 300.0f, TEST_POINTS);
                // ==============================================================
							
							// Set the speed to 60 RPM
	// Set_Robot_Speed(240); 

	// Draw a straight line from A(0, 0, -300) to B(100, 0, -300)
	// Move_To_Line_AB(0.0f, 50.0f, -300.0f, -100.0f, 80.0f, -350.0f);


                // Turn off the red light to signal that motion starts
                HAL_GPIO_WritePin(GPIOD, GPIO_PIN_11, GPIO_PIN_RESET); 
                HAL_GPIO_WritePin(GPIOE, LED_RED_Pin, GPIO_PIN_RESET);
            }
            
            last_start_press = current_time;
        }
    }

    // STOP button pressed (pin PD1)
    if (GPIO_Pin == GPIO_PIN_1) {
        if (current_time - last_stop_press > 200) { // 200 ms software debounce
					
					beep_flag = 1;
					
					TrajectoryManager_Stop();
					DT_Move_Abort();
            DT_Cycle_Abort();
					
            is_running = 0; // Switch state to STOPPED
						is_homing = 0;
						path_running = 0; // ADDED: cancels the path sequence
            
						 // Emergency-stop pulse output on all 3 channels immediately
            HAL_TIM_OC_Stop_IT(&htim1, TIM_CHANNEL_1);
            HAL_TIM_OC_Stop_IT(&htim1, TIM_CHANNEL_2);
            HAL_TIM_OC_Stop_IT(&htim1, TIM_CHANNEL_3);
						// Turn on the error light
						HAL_GPIO_WritePin(GPIOD, GPIO_PIN_11, GPIO_PIN_SET); 
            HAL_GPIO_WritePin(GPIOE, LED_RED_Pin, GPIO_PIN_SET);
						HAL_GPIO_WritePin(GPIOE, LED_GREEN_Pin, GPIO_PIN_RESET);
					
						// CANCEL THE PICK-AND-PLACE CYCLE IMMEDIATELY
            cycle_active = 0;
            cycle_state = 0;
            cycle_delay_tick = 0;
            
            last_stop_press = current_time;
        }
    }
		
    // RESET button pressed (pin PD2): return to the Home position
    if (GPIO_Pin == GPIO_PIN_2) {
        static uint32_t last_reset_press = 0;
        if (current_time - last_reset_press > 200) { // 200 ms software debounce
            beep_flag = 1;
            trigger_home_flag = 1; // Set the return-to-Home flag
					
						TrajectoryManager_Stop();
					
            last_reset_press = current_time;
        }
    }

		
    // READ THE Z-PHASE (INDEX) SIGNALS OF THE 3 MOTORS (PC6, PC7, PC8)
    // =========================================================
    // Axis 1 (PC6)
    if (GPIO_Pin == GPIO_PIN_6) {
        if (is_homing == 1 && home_state_ch1 == 2) { 
            HAL_TIM_OC_Stop_IT(&htim1, TIM_CHANNEL_1); // Hard-stop axis 1
            home_state_ch1 = 3;                        // Home latched successfully
            Encoder_Reset_Servo1();                    // Reset the axis-1 encoder to 0 as soon as Z-phase is latched
        }
        if (cycle_active == 0) beep_flag = 1; // No beep while the pick-and-place cycle is running
    }
    // Axis 2 (PC7)
    if (GPIO_Pin == GPIO_PIN_7) {
        if (is_homing == 1 && home_state_ch2 == 2) {
            HAL_TIM_OC_Stop_IT(&htim1, TIM_CHANNEL_2); 
            home_state_ch2 = 3; 
            Encoder_Reset_Servo2();                    // Reset the axis-2 encoder to 0 as soon as Z-phase is latched
        }
        if (cycle_active == 0) beep_flag = 1; // No beep while the pick-and-place cycle is running
    }
    // Axis 3 (PC8)
    if (GPIO_Pin == GPIO_PIN_8) {
        if (is_homing == 1 && home_state_ch3 == 2) {
            HAL_TIM_OC_Stop_IT(&htim1, TIM_CHANNEL_3); 
            home_state_ch3 = 3; 
            Encoder_Reset_Servo3();                    // Reset the axis-3 encoder to 0 as soon as Z-phase is latched
        }
        if (cycle_active == 0) beep_flag = 1; // No beep while the pick-and-place cycle is running
    }
        
    // =========================================================
    // LIMIT SWITCH HANDLING - CONTACT-BOUNCE FIX
    // =========================================================
    
    // Axis 1 hits its limit switch (pin PC10)
    if (GPIO_Pin == GPIO_PIN_10) {
        if (is_homing == 1) {
            if (home_state_ch1 == 1) { // Reverse only on the first valid contact
                HAL_GPIO_WritePin(GPIOE, GPIO_PIN_10, GPIO_PIN_RESET); // Reverse: move down
                delay_ch1 = 30000;  // Slow down to search for Z-phase
                home_state_ch1 = 2; // Go to state 2 (search for Z)
            }
            // If home_state_ch1 = 2 (contact bounce), ignore and do nothing
        } else {
            // Limit switch hit during normal operation -> emergency-stop axis 1
            HAL_TIM_OC_Stop_IT(&htim1, TIM_CHANNEL_1); 
            // HAL_GPIO_WritePin(GPIOE, GPIO_PIN_0, GPIO_PIN_SET); // Turn on the warning buzzer (if a PE0 pin is wired)
        }
    }
    
    // Axis 2 hits its limit switch (pin PB13)
    if (GPIO_Pin == GPIO_PIN_13) {
        if (is_homing == 1) {
            if (home_state_ch2 == 1) {
                HAL_GPIO_WritePin(GPIOE, GPIO_PIN_12, GPIO_PIN_RESET); // Reverse direction (pin PE12)
                delay_ch2 = 30000;  
                home_state_ch2 = 2; 
            }
        } else {
            HAL_TIM_OC_Stop_IT(&htim1, TIM_CHANNEL_2); 
        }
    }
    
    // Axis 3 hits its limit switch (pin PB14)
    if (GPIO_Pin == GPIO_PIN_14) {
        if (is_homing == 1) {
            if (home_state_ch3 == 1) {
                HAL_GPIO_WritePin(GPIOE, GPIO_PIN_14, GPIO_PIN_RESET); // Reverse direction (pin PE14)
                delay_ch3 = 30000;  
                home_state_ch3 = 2; 
            }
        } else {
            HAL_TIM_OC_Stop_IT(&htim1, TIM_CHANNEL_3); 
        }
    }
}
		


/// ====================================================================
// TIMER 1 OUTPUT COMPARE INTERRUPT CALLBACK
// ====================================================================
void HAL_TIM_OC_DelayElapsedCallback(TIM_HandleTypeDef *htim)
{
    uint16_t dynamic_delay;
    uint16_t ramp_len;
    uint32_t moved;
    uint32_t remaining;
    uint32_t ratio;
    uint32_t smooth_ratio;
    uint32_t ccr;

    if (htim == NULL || htim->Instance != TIM1)
    {
        return;
    }

    /* TIM1 ISR is deliberately bounded and deterministic.
     * It only emits the next step event, updates one command counter and stops
     * a channel at target. Path/trajectory segment switching is handled in main.
     */
    if (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_1)
    {
        if (is_homing == 1U && home_state_ch1 != 3U)
        {
            ccr = __HAL_TIM_GET_COMPARE(htim, TIM_CHANNEL_1);
            __HAL_TIM_SET_COMPARE(htim, TIM_CHANNEL_1, (uint16_t)(ccr + delay_ch1));
        }
        else if (is_running == 1U && toggle_count_ch1 != target_pulses_ch1)
        {
            ccr = __HAL_TIM_GET_COMPARE(htim, TIM_CHANNEL_1);
            dynamic_delay = delay_ch1;
            ramp_len = ramp_len_ch1;

            if (ramp_len > 0U)
            {
                moved = (toggle_count_ch1 >= segment_start_ch1) ?
                        (toggle_count_ch1 - segment_start_ch1) :
                        (segment_start_ch1 - toggle_count_ch1);
                remaining = (target_pulses_ch1 >= toggle_count_ch1) ?
                            (target_pulses_ch1 - toggle_count_ch1) :
                            (toggle_count_ch1 - target_pulses_ch1);

                if (accel_ch1 != 0U && moved < ramp_len)
                {
                    ratio = (moved * 256U) / ramp_len;
                    smooth_ratio = (ratio * ratio * (768U - 2U * ratio)) >> 16;
                    dynamic_delay = (uint16_t)(delay_ch1 +
                        (((uint32_t)(60000U - delay_ch1) * (256U - smooth_ratio)) / 256U));
                }
                else if (decel_ch1 != 0U && remaining < ramp_len)
                {
                    ratio = (remaining * 256U) / ramp_len;
                    smooth_ratio = (ratio * ratio * (768U - 2U * ratio)) >> 16;
                    dynamic_delay = (uint16_t)(delay_ch1 +
                        (((uint32_t)(60000U - delay_ch1) * (256U - smooth_ratio)) / 256U));
                }
            }

            __HAL_TIM_SET_COMPARE(htim, TIM_CHANNEL_1, (uint16_t)(ccr + dynamic_delay));
            if (target_pulses_ch1 > toggle_count_ch1) toggle_count_ch1++;
            else toggle_count_ch1--;

            if (toggle_count_ch1 == target_pulses_ch1)
            {
                HAL_TIM_OC_Stop_IT(htim, TIM_CHANNEL_1);
                htim->Instance->CCMR1 =
                    (htim->Instance->CCMR1 & ~TIM_CCMR1_OC1M) |
                    TIM_OCMODE_FORCED_INACTIVE;
                HAL_GPIO_WritePin(GPIOD, GPIO_PIN_8, GPIO_PIN_RESET);
            }
        }
    }
    else if (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_2)
    {
        if (is_homing == 1U && home_state_ch2 != 3U)
        {
            ccr = __HAL_TIM_GET_COMPARE(htim, TIM_CHANNEL_2);
            __HAL_TIM_SET_COMPARE(htim, TIM_CHANNEL_2, (uint16_t)(ccr + delay_ch2));
        }
        else if (is_running == 1U && toggle_count_ch2 != target_pulses_ch2)
        {
            ccr = __HAL_TIM_GET_COMPARE(htim, TIM_CHANNEL_2);
            dynamic_delay = delay_ch2;
            ramp_len = ramp_len_ch2;

            if (ramp_len > 0U)
            {
                moved = (toggle_count_ch2 >= segment_start_ch2) ?
                        (toggle_count_ch2 - segment_start_ch2) :
                        (segment_start_ch2 - toggle_count_ch2);
                remaining = (target_pulses_ch2 >= toggle_count_ch2) ?
                            (target_pulses_ch2 - toggle_count_ch2) :
                            (toggle_count_ch2 - target_pulses_ch2);

                if (accel_ch2 != 0U && moved < ramp_len)
                {
                    ratio = (moved * 256U) / ramp_len;
                    smooth_ratio = (ratio * ratio * (768U - 2U * ratio)) >> 16;
                    dynamic_delay = (uint16_t)(delay_ch2 +
                        (((uint32_t)(60000U - delay_ch2) * (256U - smooth_ratio)) / 256U));
                }
                else if (decel_ch2 != 0U && remaining < ramp_len)
                {
                    ratio = (remaining * 256U) / ramp_len;
                    smooth_ratio = (ratio * ratio * (768U - 2U * ratio)) >> 16;
                    dynamic_delay = (uint16_t)(delay_ch2 +
                        (((uint32_t)(60000U - delay_ch2) * (256U - smooth_ratio)) / 256U));
                }
            }

            __HAL_TIM_SET_COMPARE(htim, TIM_CHANNEL_2, (uint16_t)(ccr + dynamic_delay));
            if (target_pulses_ch2 > toggle_count_ch2) toggle_count_ch2++;
            else toggle_count_ch2--;

            if (toggle_count_ch2 == target_pulses_ch2)
            {
                HAL_TIM_OC_Stop_IT(htim, TIM_CHANNEL_2);
                htim->Instance->CCMR1 =
                    (htim->Instance->CCMR1 & ~TIM_CCMR1_OC2M) |
                    (TIM_OCMODE_FORCED_INACTIVE << 8);
                HAL_GPIO_WritePin(GPIOD, GPIO_PIN_9, GPIO_PIN_RESET);
            }
        }
    }
    else if (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_3)
    {
        if (is_homing == 1U && home_state_ch3 != 3U)
        {
            ccr = __HAL_TIM_GET_COMPARE(htim, TIM_CHANNEL_3);
            __HAL_TIM_SET_COMPARE(htim, TIM_CHANNEL_3, (uint16_t)(ccr + delay_ch3));
        }
        else if (is_running == 1U && toggle_count_ch3 != target_pulses_ch3)
        {
            ccr = __HAL_TIM_GET_COMPARE(htim, TIM_CHANNEL_3);
            dynamic_delay = delay_ch3;
            ramp_len = ramp_len_ch3;

            if (ramp_len > 0U)
            {
                moved = (toggle_count_ch3 >= segment_start_ch3) ?
                        (toggle_count_ch3 - segment_start_ch3) :
                        (segment_start_ch3 - toggle_count_ch3);
                remaining = (target_pulses_ch3 >= toggle_count_ch3) ?
                            (target_pulses_ch3 - toggle_count_ch3) :
                            (toggle_count_ch3 - target_pulses_ch3);

                if (accel_ch3 != 0U && moved < ramp_len)
                {
                    ratio = (moved * 256U) / ramp_len;
                    smooth_ratio = (ratio * ratio * (768U - 2U * ratio)) >> 16;
                    dynamic_delay = (uint16_t)(delay_ch3 +
                        (((uint32_t)(60000U - delay_ch3) * (256U - smooth_ratio)) / 256U));
                }
                else if (decel_ch3 != 0U && remaining < ramp_len)
                {
                    ratio = (remaining * 256U) / ramp_len;
                    smooth_ratio = (ratio * ratio * (768U - 2U * ratio)) >> 16;
                    dynamic_delay = (uint16_t)(delay_ch3 +
                        (((uint32_t)(60000U - delay_ch3) * (256U - smooth_ratio)) / 256U));
                }
            }

            __HAL_TIM_SET_COMPARE(htim, TIM_CHANNEL_3, (uint16_t)(ccr + dynamic_delay));
            if (target_pulses_ch3 > toggle_count_ch3) toggle_count_ch3++;
            else toggle_count_ch3--;

            if (toggle_count_ch3 == target_pulses_ch3)
            {
                HAL_TIM_OC_Stop_IT(htim, TIM_CHANNEL_3);
                htim->Instance->CCMR2 =
                    (htim->Instance->CCMR2 & ~TIM_CCMR2_OC3M) |
                    TIM_OCMODE_FORCED_INACTIVE;
                HAL_GPIO_WritePin(GPIOD, GPIO_PIN_10, GPIO_PIN_RESET);
            }
        }
    }

    if (is_running == 1U &&
        toggle_count_ch1 == target_pulses_ch1 &&
        toggle_count_ch2 == target_pulses_ch2 &&
        toggle_count_ch3 == target_pulses_ch3)
    {
        is_running = 0U;
    }
}

// ====================================================================
// JOINT-ANGLE MOTION CONTROL (INPUT ANGLES -> MOVE TO ANGLES)
// ====================================================================
void Move_To_Angles(float target_a1, float target_a2, float target_a3) {
    // Clamp to a maximum angle of 30.0 deg
    if (target_a1 > 30.0f) target_a1 = 30.0f;
    if (target_a2 > 30.0f) target_a2 = 30.0f;
    if (target_a3 > 30.0f) target_a3 = 30.0f;

    // 1. Convert angles to absolute pulse counts (the max angle 30.0 deg = 0 pulses)
    target_pulses_ch1 = (uint32_t)(((30.0f - target_a1) * GEAR_RATIO * 10000.0f) / 360.0f);
    target_pulses_ch2 = (uint32_t)(((30.0f - target_a2) * GEAR_RATIO * 10000.0f) / 360.0f);
    target_pulses_ch3 = (uint32_t)(((30.0f - target_a3) * GEAR_RATIO * 10000.0f) / 360.0f);

    // Save the segment start position
    segment_start_ch1 = toggle_count_ch1;
    segment_start_ch2 = toggle_count_ch2;
    segment_start_ch3 = toggle_count_ch3;

    // Enable both accel and decel for a single PTP move
    accel_ch1 = 1; decel_ch1 = 1;
    accel_ch2 = 1; decel_ch2 = 1;
    accel_ch3 = 1; decel_ch3 = 1;

    // 2. Determine the rotation direction (as in homing: up = SET, down = RESET)
    // If target pulses > current pulses => moving away from Home => must move DOWN => RESET
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_10, (target_pulses_ch1 > toggle_count_ch1) ? GPIO_PIN_RESET : GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_12, (target_pulses_ch2 > toggle_count_ch2) ? GPIO_PIN_RESET : GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_14, (target_pulses_ch3 > toggle_count_ch3) ? GPIO_PIN_RESET : GPIO_PIN_SET);

    // 3. Compute synchronized per-axis speeds from the pulses to travel and speed_factor
    uint32_t ptp_base_delay = base_move_delay;
    if (path_running == 1U) {
        uint16_t sf_index = 1U;
        if (run_sequence_state == 2U &&
            current_point_idx > 0U &&
            current_point_idx < path_total_points) {
            sf_index = current_point_idx;
        }
        if (path_total_points > 1U) {
            float sf = circle_test_path[sf_index].speed_factor;
            if (sf > 0.01f) {
                ptp_base_delay = (uint32_t)(base_move_delay / sf);
                if (ptp_base_delay > 60000U) ptp_base_delay = 60000U;
            }
        }
    }

    uint32_t diff1 = (target_pulses_ch1 > toggle_count_ch1) ? (target_pulses_ch1 - toggle_count_ch1) : (toggle_count_ch1 - target_pulses_ch1);
    uint32_t diff2 = (target_pulses_ch2 > toggle_count_ch2) ? (target_pulses_ch2 - toggle_count_ch2) : (toggle_count_ch2 - target_pulses_ch2);
    uint32_t diff3 = (target_pulses_ch3 > toggle_count_ch3) ? (target_pulses_ch3 - toggle_count_ch3) : (toggle_count_ch3 - target_pulses_ch3);

    uint32_t max_diff = diff1;
    if (diff2 > max_diff) max_diff = diff2;
    if (diff3 > max_diff) max_diff = diff3;

    if (max_diff > 0) {
        if (diff1 > 0) {
            uint32_t d1 = (ptp_base_delay * max_diff) / diff1;
            delay_ch1 = (d1 > 60000) ? 60000 : (uint16_t)d1;
        } else {
            delay_ch1 = ptp_base_delay;
        }

        if (diff2 > 0) {
            uint32_t d2 = (ptp_base_delay * max_diff) / diff2;
            delay_ch2 = (d2 > 60000) ? 60000 : (uint16_t)d2;
        } else {
            delay_ch2 = ptp_base_delay;
        }

        if (diff3 > 0) {
            uint32_t d3 = (ptp_base_delay * max_diff) / diff3;
            delay_ch3 = (d3 > 60000) ? 60000 : (uint16_t)d3;
        } else {
            delay_ch3 = ptp_base_delay;
        }
    } else {
        delay_ch1 = (uint16_t)ptp_base_delay;
        delay_ch2 = (uint16_t)ptp_base_delay;
        delay_ch3 = (uint16_t)ptp_base_delay;
    }

    /* Precompute ramp lengths outside the high-rate TIM1 ISR. Continuous
     * geometric paths and streamed trajectory references intentionally use
     * fixed per-segment delay to keep the ISR deterministic. */
    if (!TrajectoryManager_IsActive() &&
        !(path_running == 1U && run_sequence_state == 2U)) {
        ramp_len_ch1 = (diff1 > 15U) ? (uint16_t)(diff1 / 3U) : 0U;
        ramp_len_ch2 = (diff2 > 15U) ? (uint16_t)(diff2 / 3U) : 0U;
        ramp_len_ch3 = (diff3 > 15U) ? (uint16_t)(diff3 / 3U) : 0U;
        if (ramp_len_ch1 > 200U) ramp_len_ch1 = 200U;
        if (ramp_len_ch2 > 200U) ramp_len_ch2 = 200U;
        if (ramp_len_ch3 > 200U) ramp_len_ch3 = 200U;
    } else {
        ramp_len_ch1 = 0U;
        ramp_len_ch2 = 0U;
        ramp_len_ch3 = 0U;
    }

    // 4. Set the running flag and start the required timer channels
    if (target_pulses_ch1 == toggle_count_ch1 && 
        target_pulses_ch2 == toggle_count_ch2 && 
        target_pulses_ch3 == toggle_count_ch3) {
        is_running = 0; // Avoid a deadlock when the target equals the current position
        return;
    }

    is_running = 1;
    uint16_t cnt = __HAL_TIM_GET_COUNTER(&htim1);
    if (target_pulses_ch1 != toggle_count_ch1) {
        htim1.Instance->CCMR1 = (htim1.Instance->CCMR1 & ~TIM_CCMR1_OC1M) | TIM_OCMODE_TOGGLE;
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, (uint16_t)(cnt + delay_ch1));
        HAL_GPIO_WritePin(GPIOD, GPIO_PIN_8, GPIO_PIN_SET); // Turn on the axis-1 LED
        HAL_TIM_OC_Start_IT(&htim1, TIM_CHANNEL_1);
    }
    if (target_pulses_ch2 != toggle_count_ch2) {
        htim1.Instance->CCMR1 = (htim1.Instance->CCMR1 & ~TIM_CCMR1_OC2M) | (TIM_OCMODE_TOGGLE << 8);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, (uint16_t)(cnt + delay_ch2));
        HAL_GPIO_WritePin(GPIOD, GPIO_PIN_9, GPIO_PIN_SET); // Turn on the axis-2 LED
        HAL_TIM_OC_Start_IT(&htim1, TIM_CHANNEL_2);
    }
    if (target_pulses_ch3 != toggle_count_ch3) {
        htim1.Instance->CCMR2 = (htim1.Instance->CCMR2 & ~TIM_CCMR2_OC3M) | TIM_OCMODE_TOGGLE;
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, (uint16_t)(cnt + delay_ch3));
        HAL_GPIO_WritePin(GPIOD, GPIO_PIN_10, GPIO_PIN_SET); // Turn on the axis-3 LED
        HAL_TIM_OC_Start_IT(&htim1, TIM_CHANNEL_3);
    }
}

/* Start one precomputed geometric-path segment from main context.
 * This is the old segment-switching math moved OUT of TIM1 ISR. */
static void Start_Path_Segment(uint16_t index)
{
    uint32_t diff1, diff2, diff3, max_diff;
    uint32_t segment_base_delay;
    uint32_t d;
    uint16_t cnt;
    float sf;
    uint8_t started = 0U;

    if (index >= path_total_points)
    {
        is_running = 0U;
        return;
    }

    segment_start_ch1 = toggle_count_ch1;
    segment_start_ch2 = toggle_count_ch2;
    segment_start_ch3 = toggle_count_ch3;

    target_pulses_ch1 = circle_test_path[index].step1;
    target_pulses_ch2 = circle_test_path[index].step2;
    target_pulses_ch3 = circle_test_path[index].step3;

    diff1 = (target_pulses_ch1 >= toggle_count_ch1) ?
            (target_pulses_ch1 - toggle_count_ch1) :
            (toggle_count_ch1 - target_pulses_ch1);
    diff2 = (target_pulses_ch2 >= toggle_count_ch2) ?
            (target_pulses_ch2 - toggle_count_ch2) :
            (toggle_count_ch2 - target_pulses_ch2);
    diff3 = (target_pulses_ch3 >= toggle_count_ch3) ?
            (target_pulses_ch3 - toggle_count_ch3) :
            (toggle_count_ch3 - target_pulses_ch3);

    max_diff = diff1;
    if (diff2 > max_diff) max_diff = diff2;
    if (diff3 > max_diff) max_diff = diff3;

    if (max_diff == 0U)
    {
        is_running = 0U;
        return;
    }

    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_10,
        (target_pulses_ch1 > toggle_count_ch1) ? GPIO_PIN_RESET : GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_12,
        (target_pulses_ch2 > toggle_count_ch2) ? GPIO_PIN_RESET : GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_14,
        (target_pulses_ch3 > toggle_count_ch3) ? GPIO_PIN_RESET : GPIO_PIN_SET);

    segment_base_delay = base_move_delay;
    sf = circle_test_path[index].speed_factor;
    if (sf > 0.01f)
    {
        segment_base_delay = (uint32_t)(base_move_delay / sf);
        if (segment_base_delay > 60000U) segment_base_delay = 60000U;
        if (segment_base_delay < 4200U) segment_base_delay = 4200U;
    }

    delay_ch1 = (uint16_t)segment_base_delay;
    delay_ch2 = (uint16_t)segment_base_delay;
    delay_ch3 = (uint16_t)segment_base_delay;

    if (diff1 > 0U)
    {
        d = (segment_base_delay * max_diff) / diff1;
        delay_ch1 = (d > 60000U) ? 60000U : (uint16_t)d;
    }
    if (diff2 > 0U)
    {
        d = (segment_base_delay * max_diff) / diff2;
        delay_ch2 = (d > 60000U) ? 60000U : (uint16_t)d;
    }
    if (diff3 > 0U)
    {
        d = (segment_base_delay * max_diff) / diff3;
        delay_ch3 = (d > 60000U) ? 60000U : (uint16_t)d;
    }

    ramp_len_ch1 = 0U;
    ramp_len_ch2 = 0U;
    ramp_len_ch3 = 0U;
    accel_ch1 = 1U; decel_ch1 = 0U;
    accel_ch2 = 1U; decel_ch2 = 0U;
    accel_ch3 = 1U; decel_ch3 = 0U;

    cnt = __HAL_TIM_GET_COUNTER(&htim1);
    is_running = 1U;

    if (diff1 > 0U)
    {
        htim1.Instance->CCMR1 =
            (htim1.Instance->CCMR1 & ~TIM_CCMR1_OC1M) | TIM_OCMODE_TOGGLE;
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, (uint16_t)(cnt + delay_ch1));
        HAL_GPIO_WritePin(GPIOD, GPIO_PIN_8, GPIO_PIN_SET);
        HAL_TIM_OC_Start_IT(&htim1, TIM_CHANNEL_1);
        started = 1U;
    }
    if (diff2 > 0U)
    {
        htim1.Instance->CCMR1 =
            (htim1.Instance->CCMR1 & ~TIM_CCMR1_OC2M) | (TIM_OCMODE_TOGGLE << 8);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, (uint16_t)(cnt + delay_ch2));
        HAL_GPIO_WritePin(GPIOD, GPIO_PIN_9, GPIO_PIN_SET);
        HAL_TIM_OC_Start_IT(&htim1, TIM_CHANNEL_2);
        started = 1U;
    }
    if (diff3 > 0U)
    {
        htim1.Instance->CCMR2 =
            (htim1.Instance->CCMR2 & ~TIM_CCMR2_OC3M) | TIM_OCMODE_TOGGLE;
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, (uint16_t)(cnt + delay_ch3));
        HAL_GPIO_WritePin(GPIOD, GPIO_PIN_10, GPIO_PIN_SET);
        HAL_TIM_OC_Start_IT(&htim1, TIM_CHANNEL_3);
        started = 1U;
    }

    if (started == 0U)
    {
        is_running = 0U;
    }
}

/**
  * @brief  Rotate motor 1 by a given number of pulses (for testing the encoder readout)
  * @param  num_pulses Number of pulses to move (positive: forward, negative: reverse)
  */
void Move_Servo1_Pulses(int32_t num_pulses)
{
    if (num_pulses == 0) return;

    // 1. Reset the servo-1 encoder counter to 0 before moving
    Encoder_Reset_Servo1();

    // 2. Set the start point and the target pulse position for axis 1
    segment_start_ch1 = toggle_count_ch1;
    if (num_pulses > 0) {
        target_pulses_ch1 = toggle_count_ch1 + (uint32_t)num_pulses;
        HAL_GPIO_WritePin(GPIOE, GPIO_PIN_10, GPIO_PIN_RESET); // Set forward direction
    } else {
        uint32_t abs_pulses = (uint32_t)(-num_pulses);
        if (toggle_count_ch1 >= abs_pulses) {
            target_pulses_ch1 = toggle_count_ch1 - abs_pulses;
        } else {
            target_pulses_ch1 = 0;
        }
        HAL_GPIO_WritePin(GPIOE, GPIO_PIN_10, GPIO_PIN_SET); // Set reverse direction
    }

    // 3. Configure acceleration and running speed
    accel_ch1 = 1; decel_ch1 = 1;
    delay_ch1 = 16800; // Standard speed (~60 RPM)
    {
        uint32_t diff = (target_pulses_ch1 >= toggle_count_ch1) ?
                        (target_pulses_ch1 - toggle_count_ch1) :
                        (toggle_count_ch1 - target_pulses_ch1);
        ramp_len_ch1 = (diff > 15U) ? (uint16_t)(diff / 3U) : 0U;
        if (ramp_len_ch1 > 200U) ramp_len_ch1 = 200U;
        ramp_len_ch2 = 0U;
        ramp_len_ch3 = 0U;
    }

    // 4. Set the running flag and start channel-1 pulse output via the TIM1 interrupt
    if (target_pulses_ch1 != toggle_count_ch1) {
        is_running = 1;
        uint16_t cnt = __HAL_TIM_GET_COUNTER(&htim1);
        htim1.Instance->CCMR1 = (htim1.Instance->CCMR1 & ~TIM_CCMR1_OC1M) | TIM_OCMODE_TOGGLE;
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, (uint16_t)(cnt + delay_ch1));
        HAL_GPIO_WritePin(GPIOD, GPIO_PIN_8, GPIO_PIN_SET); // Turn on the axis-1 indicator LED
        HAL_TIM_OC_Start_IT(&htim1, TIM_CHANNEL_1);
    }
}

// ====================================================================
// HOMING ROUTINE
// ====================================================================
void Robot_Home(void)
{
    uint16_t cnt;

    /* Abort any active production/path/streamed trajectory before homing. */
    TrajectoryManager_Stop();
    DT_Move_Abort();
    DT_Cycle_Abort();
    cycle_active = 0U;
    cycle_state = 0U;
    cycle_delay_tick = 0U;
    path_running = 0U;
    run_sequence_state = 0U;
    current_point_idx = 0U;
    is_running = 0U;

    HAL_TIM_OC_Stop_IT(&htim1, TIM_CHANNEL_1);
    HAL_TIM_OC_Stop_IT(&htim1, TIM_CHANNEL_2);
    HAL_TIM_OC_Stop_IT(&htim1, TIM_CHANNEL_3);

    HAL_GPIO_WritePin(GPIOE, LED_RED_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOE, LED_GREEN_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOE, LED_YELLOW_Pin, GPIO_PIN_SET);

    HAL_GPIO_WritePin(
        GPIOE,
        GPIO_PIN_10 | GPIO_PIN_12 | GPIO_PIN_14,
        GPIO_PIN_SET);

    delay_ch1 = 16800U;
    delay_ch2 = 16800U;
    delay_ch3 = 16800U;
    ramp_len_ch1 = 0U;
    ramp_len_ch2 = 0U;
    ramp_len_ch3 = 0U;

    home_state_ch1 = 1U;
    home_state_ch2 = 1U;
    home_state_ch3 = 1U;
    is_homing = 1U;

    cnt = __HAL_TIM_GET_COUNTER(&htim1);
    htim1.Instance->CCMR1 =
        (htim1.Instance->CCMR1 & ~TIM_CCMR1_OC1M) | TIM_OCMODE_TOGGLE;
    htim1.Instance->CCMR1 =
        (htim1.Instance->CCMR1 & ~TIM_CCMR1_OC2M) | (TIM_OCMODE_TOGGLE << 8);
    htim1.Instance->CCMR2 =
        (htim1.Instance->CCMR2 & ~TIM_CCMR2_OC3M) | TIM_OCMODE_TOGGLE;

    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, (uint16_t)(cnt + delay_ch1));
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, (uint16_t)(cnt + delay_ch2));
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, (uint16_t)(cnt + delay_ch3));

    HAL_TIM_OC_Start_IT(&htim1, TIM_CHANNEL_1);
    HAL_TIM_OC_Start_IT(&htim1, TIM_CHANNEL_2);
    HAL_TIM_OC_Start_IT(&htim1, TIM_CHANNEL_3);

    home_start_tick = HAL_GetTick();
    home_buzzer_tick = home_start_tick;
    home_phase_tick = home_start_tick;
    home_beep_toggle_count = 0U;
    home_phase = HOME_PHASE_SEEK;
}

void Robot_Home_Update(void)
{
    uint32_t now = HAL_GetTick();

    if (home_phase == HOME_PHASE_IDLE)
    {
        return;
    }

    if (home_phase == HOME_PHASE_SEEK)
    {
        if (is_homing == 0U)
        {
            home_phase = HOME_PHASE_IDLE;
            HAL_GPIO_WritePin(Buzzer_GPIO_Port, Buzzer_Pin, GPIO_PIN_SET);
            return;
        }

        if ((now - home_buzzer_tick) >= 500U)
        {
            HAL_GPIO_TogglePin(Buzzer_GPIO_Port, Buzzer_Pin);
            home_buzzer_tick = now;
        }

        if (home_state_ch1 == 3U && home_state_ch2 == 3U && home_state_ch3 == 3U)
        {
            HAL_GPIO_WritePin(Buzzer_GPIO_Port, Buzzer_Pin, GPIO_PIN_SET);
            is_homing = 0U;
            toggle_count_ch1 = 8333U;
            toggle_count_ch2 = 8333U;
            toggle_count_ch3 = 8333U;
            home_phase_tick = now;
            home_phase = HOME_PHASE_SETTLE;
            return;
        }

        if ((now - home_start_tick) > 15000U)
        {
            HAL_TIM_OC_Stop_IT(&htim1, TIM_CHANNEL_1);
            HAL_TIM_OC_Stop_IT(&htim1, TIM_CHANNEL_2);
            HAL_TIM_OC_Stop_IT(&htim1, TIM_CHANNEL_3);
            HAL_GPIO_WritePin(
                GPIOD,
                GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10,
                GPIO_PIN_RESET);
            is_homing = 0U;
            is_running = 0U;
            HAL_GPIO_WritePin(Buzzer_GPIO_Port, Buzzer_Pin, GPIO_PIN_RESET);
            home_phase_tick = now;
            home_phase = HOME_PHASE_ERROR_BEEP;
        }
        return;
    }

    if (home_phase == HOME_PHASE_SETTLE)
    {
        if ((now - home_phase_tick) < 100U)
        {
            return;
        }

        Encoder_Reset_All();
        HAL_GPIO_WritePin(GPIOD, GPIO_PIN_11, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOE, LED_RED_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOE, LED_YELLOW_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOE, LED_GREEN_Pin, GPIO_PIN_SET);

        home_beep_toggle_count = 0U;
        home_phase_tick = now;
        HAL_GPIO_WritePin(Buzzer_GPIO_Port, Buzzer_Pin, GPIO_PIN_SET);
        home_phase = HOME_PHASE_SUCCESS_BEEP;
        return;
    }

    if (home_phase == HOME_PHASE_SUCCESS_BEEP)
    {
        if ((now - home_phase_tick) >= 100U)
        {
            home_phase_tick = now;
            HAL_GPIO_TogglePin(Buzzer_GPIO_Port, Buzzer_Pin);
            home_beep_toggle_count++;
            if (home_beep_toggle_count >= 6U)
            {
                HAL_GPIO_WritePin(Buzzer_GPIO_Port, Buzzer_Pin, GPIO_PIN_SET);
                home_phase = HOME_PHASE_IDLE;
            }
        }
        return;
    }

    if (home_phase == HOME_PHASE_ERROR_BEEP)
    {
        if ((now - home_phase_tick) >= 1000U)
        {
            HAL_GPIO_WritePin(Buzzer_GPIO_Port, Buzzer_Pin, GPIO_PIN_SET);
            HAL_GPIO_WritePin(GPIOE, LED_YELLOW_Pin, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(GPIOE, LED_RED_Pin, GPIO_PIN_SET);
            home_phase = HOME_PHASE_IDLE;
        }
    }
}

// Kinematics and speed functions have been moved to the delta_kinematics module
// Path-execution functions have been moved to the trajectory module


// The HAL_UART_RxCpltCallback receive callback was removed in favor of a direct RXNE interrupt and a ring buffer.

/**
  * @brief  Central decoder - dispatches every command received from MATLAB
  */
/* =========================================================
 * MATLAB / UART COMMAND PROCESSOR
 *
 * Supports:
 *
 * ASCII:
 *   STOP
 *   HOME
 *   FK,q1,q2,q3
 *   IK,x,y,z
 *   JOG,X,value
 *   TRJINFO
 *   TRJSTART
 *   TRJSTOP
 *   TRJGET
 *
 * BINARY:
 *   AA 55 ...
 *
 * Binary trajectory packets are forwarded to:
 *
 *   TrajectoryProtocol_ProcessByte()
 *
 * ========================================================= */

/* =========================================================
 * MATLAB / UART COMMAND PROCESSOR
 * ========================================================= */

#define MATLAB_CMD_BUFFER_SIZE 64U
#define MATLAB_RX_BUDGET_PER_LOOP 96U

static char matlab_cmd_buffer[MATLAB_CMD_BUFFER_SIZE];
static uint8_t matlab_cmd_length = 0U;


/* =========================================================
 * TRAJECTORY STATE -> STRING
 * ========================================================= */

static const char *TrajectoryCommand_StateString(
    TrajectoryState_t state)
{
    switch (state)
    {
        case TRAJ_STATE_EMPTY:
            return "EMPTY";

        case TRAJ_STATE_RECEIVING:
            return "RECEIVING";

        case TRAJ_STATE_READY:
            return "READY";

        case TRAJ_STATE_RUNNING:
            return "RUNNING";

        case TRAJ_STATE_FINISHED:
            return "FINISHED";

        case TRAJ_STATE_ERROR:
            return "ERROR";

        default:
            return "UNKNOWN";
    }
}


/* =========================================================
 * PROCESS MATLAB COMMAND
 * ========================================================= */

void Process_MATLAB_Command(void)
{
    uint16_t processed_bytes = 0U;

    // Do not drain the whole ring buffer without limit in a single main-loop pass.
    // Leave CPU time for the encoder/telemetry/trajectory scheduler.
    while ((ring_head != ring_tail) &&
           (processed_bytes < MATLAB_RX_BUDGET_PER_LOOP))
    {
        uint8_t data;
        processed_bytes++;

        data = rx_ring_buf[ring_tail];

        ring_tail =
            (uint16_t)(
                (ring_tail + 1U) %
                RING_BUF_SIZE
            );


        /* =====================================================
         * BINARY TRAJECTORY PACKET
         * ===================================================== */

        if (TrajectoryProtocol_IsActive() ||
            data == TRAJ_SOF_1)
        {
            (void)TrajectoryProtocol_ProcessByte(data);

            continue;
        }


        /* =====================================================
         * ASCII COMMAND TERMINATOR
         * ===================================================== */

        if (data == '\r' ||
            data == '\n')
        {
            float t1 = 0.0f;
            float t2 = 0.0f;
            float t3 = 0.0f;

            float x = 0.0f;
            float y = 0.0f;
            float z = 0.0f;


            /* -------------------------------------------------
             * Empty command
             * ------------------------------------------------- */

            if (matlab_cmd_length == 0U)
            {
                continue;
            }


            matlab_cmd_buffer[
                matlab_cmd_length
            ] = '\0';


            /* =================================================
             * PING TEST
             * ================================================= */

            if (
                strcmp(
                    matlab_cmd_buffer,
                    "PING"
                ) == 0
            )
            {
                HAL_UART_Transmit(
                    &huart1,
                    (uint8_t *)"PONG\n",
                    5U,
                    100U
                );
            }


            /* =================================================
             * DIGITAL TWIN INTERNAL DIAGNOSTICS
             * Command: DTSTAT
             * ================================================= */

            else if (
                strcmp(
                    matlab_cmd_buffer,
                    "DTSTAT"
                ) == 0
            )
            {
                char stat_tx[220];
                int stat_len = snprintf(
                    stat_tx,
                    sizeof(stat_tx),
                    "STAT,generated=%lu,telemetry_drop=%lu,sched_missed=%lu,txq_drop=%lu,txdma_err=%lu,rx_overflow=%lu,rx_err=%lu\n",
                    (unsigned long)ros2_telemetry_generated_count,
                    (unsigned long)ros2_telemetry_drop_count,
                    (unsigned long)ros2_scheduler_missed_count,
                    (unsigned long)uart1_tx_queue_drop_count,
                    (unsigned long)uart1_tx_dma_error_count,
                    (unsigned long)uart1_rx_overflow_count,
                    (unsigned long)uart1_rx_error_count);

                if (stat_len > 0 && stat_len < (int)sizeof(stat_tx))
                {
                    HAL_UART_Transmit(
                        &huart1,
                        (uint8_t *)stat_tx,
                        (uint16_t)stat_len,
                        0U);
                }
            }


            /* =================================================
             * STOP
             * ================================================= */

            else if (
                strcmp(
                    matlab_cmd_buffer,
                    "STOP"
                ) == 0
            )
            {
                DT_Move_Abort();
            DT_Cycle_Abort();

                cycle_active = 0U;
                cycle_state = 0U;
                cycle_delay_tick = 0U;

                is_running = 0U;
                is_homing = 0U;
                path_running = 0U;

                run_sequence_state = 0U;

                current_point_idx = 0;


                TrajectoryManager_Stop();


                HAL_TIM_OC_Stop_IT(
                    &htim1,
                    TIM_CHANNEL_1
                );

                HAL_TIM_OC_Stop_IT(
                    &htim1,
                    TIM_CHANNEL_2
                );

                HAL_TIM_OC_Stop_IT(
                    &htim1,
                    TIM_CHANNEL_3
                );


                HAL_GPIO_WritePin(
                    GPIOD,
                    GPIO_PIN_8 |
                    GPIO_PIN_9 |
                    GPIO_PIN_10,
                    GPIO_PIN_RESET
                );


                HAL_UART_Transmit(
                    &huart1,
                    (uint8_t *)"STOPPED\n",
                    8U,
                    100U
                );
            }


            /* =================================================
             * FK
             * ================================================= */

            else if (
                sscanf(
                    matlab_cmd_buffer,
                    "FK,%f,%f,%f",
                    &t1,
                    &t2,
                    &t3
                ) == 3
            )
            {
                HAL_UART_Transmit(
                    &huart1,
                    (uint8_t *)"ACK_FK\n",
                    7U,
                    100U
                );


                Move_To_Angles(
                    t2,
                    t3,
                    t1
                );
            }


            /* =================================================
             * IK
             * ================================================= */

            else if (
                sscanf(
                    matlab_cmd_buffer,
                    "IK,%f,%f,%f",
                    &x,
                    &y,
                    &z
                ) == 3
            )
            {
                HAL_UART_Transmit(
                    &huart1,
                    (uint8_t *)"ACK_IK\n",
                    7U,
                    100U
                );


                Move_To_Pos(
                    x,
                    y,
                    z
                );
            }


            /* =================================================
             * TRAJECTORY INFO
             * ================================================= */

            else if (
                strcmp(
                    matlab_cmd_buffer,
                    "TRJINFO"
                ) == 0
            )
            {
                TrajectoryRuntimeInfo_t info;

                char tx[180];

                int len;


                TrajectoryProtocol_GetInfo(
                    &info
                );


                len = snprintf(
                    tx,
                    sizeof(tx),

                    "TRJINFO,%lu,%u,%u,%.6f,%.3f,%u,%u\r\n",

                    (unsigned long)
                        info.meta.trajectory_id,

                    (unsigned)
                        info.meta.sample_count,

                    (unsigned)
                        info.received_samples,

                    info.meta.sample_time,

                    info.meta.duration,

                    (unsigned)
                        info.meta.joint_unit,

                    (unsigned)
                        info.state
                );


                if (len > 0)
                {
                    HAL_UART_Transmit(
                        &huart1,
                        (uint8_t *)tx,
                        (uint16_t)len,
                        100U
                    );
                }
            }


            /* =================================================
             * TRAJECTORY START
             * ================================================= */

            else if (
                strcmp(
                    matlab_cmd_buffer,
                    "TRJSTART"
                ) == 0
            )
            {
                int result;


                result =
                    TrajectoryManager_Start();


                if (result == 0)
                {
                    HAL_UART_Transmit(
                        &huart1,
                        (uint8_t *)"TRJ_START\n",
                        10U,
                        100U
                    );
                }
                else
                {
                    HAL_UART_Transmit(
                        &huart1,
                        (uint8_t *)"TRJ_NOT_READY\n",
                        14U,
                        100U
                    );
                }
            }


            /* =================================================
             * TRAJECTORY STOP
             * ================================================= */

            else if (
                strcmp(
                    matlab_cmd_buffer,
                    "TRJSTOP"
                ) == 0
            )
            {
                TrajectoryManager_Stop();


                HAL_UART_Transmit(
                    &huart1,
                    (uint8_t *)"TRJ_STOP\n",
                    9U,
                    100U
                );
            }


            /* =================================================
             * TRAJECTORY GET
             * ================================================= */

						/* =================================================
 * TRAJECTORY GET SAMPLE BY INDEX
 *
 * Command:
 *
 * TRJGETIDX,0
 * TRJGETIDX,250
 * TRJGETIDX,500
 *
 * Response:
 *
 * TRJIDX,index,segment_id,q1,q2,q3
 * ================================================= */

else if (
    strncmp(
        matlab_cmd_buffer,
        "TRJGETIDX,",
        10U
    ) == 0
)
{
    unsigned int requested_index = 0U;

    uint16_t index;

    const TrajectoryJointSample_t *sample;

    char tx[180];

    int len;


    /*
     * Parse index.
     */
    if (
        sscanf(
            matlab_cmd_buffer,
            "TRJGETIDX,%u",
            &requested_index
        ) != 1
    )
    {
        HAL_UART_Transmit(
            &huart1,
            (uint8_t *)
            "TRJIDX_PARSE_ERROR\n",
            20U,
            100U
        );
    }
    else
    {
        /*
         * Prevent uint16_t overflow.
         */
        if (requested_index > 65535U)
        {
            HAL_UART_Transmit(
                &huart1,
                (uint8_t *)
                "TRJIDX_OUT_OF_RANGE\n",
                21U,
                100U
            );
        }
        else
        {
            index =
                (uint16_t)requested_index;


            /*
             * Read sample directly from trajectory buffer.
             */
            sample =
                TrajectoryBuffer_GetSample(
                    index
                );


            if (sample == NULL)
            {
                HAL_UART_Transmit(
                    &huart1,
                    (uint8_t *)
                    "TRJIDX_OUT_OF_RANGE\n",
                    21U,
                    100U
                );
            }
            else
            {
                len =
                    snprintf(
                        tx,
                        sizeof(tx),

                        "TRJIDX,%u,%u,%.9f,%.9f,%.9f\r\n",

                        (unsigned)index,

                        (unsigned)
                            sample->segment_id,

                        sample->q1,

                        sample->q2,

                        sample->q3
                    );


                if (len > 0)
                {
                    HAL_UART_Transmit(
                        &huart1,
                        (uint8_t *)tx,
                        (uint16_t)len,
                        100U
                    );
                }
            }
        }
    }
}
						
            else if (
    strcmp(
        matlab_cmd_buffer,
        "TRJGET"
    ) == 0
)
{
    float q1 = 0.0f;
    float q2 = 0.0f;
    float q3 = 0.0f;

    char tx[180];
    int len;

    TrajectoryManager_GetReference(
        &q1,
        &q2,
        &q3
    );

    len = snprintf(
        tx,
        sizeof(tx),

        "TRJ,%u,%.3f,%.6f,%.6f,%.6f,%s\r\n",

        (unsigned)
            TrajectoryManager_GetIndex(),

        TrajectoryManager_GetTime(),

        q1,
        q2,
        q3,

        TrajectoryManager_GetStateString()
    );

    if (len > 0)
    {
        HAL_UART_Transmit(
            &huart1,
            (uint8_t *)tx,
            (uint16_t)len,
            100U
        );
    }
}
            /* =================================================
             * HOME
             * ================================================= */

            else if (
                strcmp(
                    matlab_cmd_buffer,
                    "HOME"
                ) == 0
            )
            {
                TrajectoryManager_Stop();

                Robot_Home();
            }


            /* =================================================
             * JOG
             * ================================================= */

            else if (
                strncmp(
                    matlab_cmd_buffer,
                    "JOG,",
                    4U
                ) == 0
            )
            {
                char axis = 0;

                float value = 0.0f;


                if (
                    sscanf(
                        matlab_cmd_buffer,
                        "JOG,%c,%f",
                        &axis,
                        &value
                    ) == 2
                )
                {
                    HAL_UART_Transmit(
                        &huart1,
                        (uint8_t *)"ACK_JOG\n",
                        8U,
                        100U
                    );


                    if (!Jog_Robot(
                            axis,
                            value))
                    {
                        HAL_UART_Transmit(
                            &huart1,
                            (uint8_t *)
                            "ERROR_JOG_OUT_OF_REACH\n",
                            24U,
                            100U
                        );
                    }
                }
                else
                {
                    HAL_UART_Transmit(
                        &huart1,
                        (uint8_t *)
                        "ERROR_PARSE_FAILED\n",
                        20U,
                        100U
                    );
                }
            }


            /* =================================================
             * UNKNOWN COMMAND
             * ================================================= */

            else
            {
                HAL_UART_Transmit(
                    &huart1,
                    (uint8_t *)
                    "ERROR_UNKNOWN_CMD\n",
                    19U,
                    100U
                );
            }


            /* -------------------------------------------------
             * RESET ASCII BUFFER
             * ------------------------------------------------- */

            matlab_cmd_length = 0U;
        }


        /* =====================================================
         * NORMAL ASCII CHARACTER
         * ===================================================== */

        else
        {
            if (
                matlab_cmd_length <
                (MATLAB_CMD_BUFFER_SIZE - 1U)
            )
            {
                matlab_cmd_buffer[
                    matlab_cmd_length
                ] = (char)data;

                matlab_cmd_length++;
            }
            else
            {
                matlab_cmd_length = 0U;

                HAL_UART_Transmit(
                    &huart1,
                    (uint8_t *)
                    "ERROR_CMD_OVERFLOW\n",
                    20U,
                    100U
                );
            }
        }
    }
}

// Servo (gripper) angle control
void Set_Servo_Angle(uint16_t angle)
{
  // Clamp the input angle to 0..180 to avoid exceeding the mechanical travel
  if(angle > 180) angle = 180;
  
  // Convert the angle (0-180) to a pulse value (1000-2000) for a PSC=83, ARR=19999 configuration
  // 0 deg   -> 1.0 ms -> Pulse = 1000
  // 180 deg -> 2.0 ms -> Pulse = 2000
  uint16_t pulse_value = 1000 + ((angle * 1000) / 180);
  
  // Write the value to the TIM4 Channel 2 compare register
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_2, pulse_value);
}

// The pick-and-place cycle has been moved to the trajectory module

/* ==================================================================== */
/*                 SERVO ENCODER READ AND MANAGEMENT                    */
/* ==================================================================== */

/**
  * @brief  Initialize and start encoder counting mode on all 3 timers
  *         Servo 1: TIM5 (PA0, PA1 - 32 bit)
  *         Servo 2: TIM3 (PA6, PA7 - 16 bit)
  *         Servo 3: TIM4 (PD12, PD13 - 16 bit)
  */
void Encoder_Init(void)
{
    HAL_TIM_Encoder_Start(&htim5, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);
}

/**
  * @brief  Copy pulse and angle values of the 3 servo encoders into global variables for monitoring/debug
  */
void Encoder_Update(void)
{
    encoder_pulse_ch1 = Encoder_Read_Servo1();
    encoder_pulse_ch2 = (int32_t)Encoder_Read_Servo2();
    encoder_pulse_ch3 = (int32_t)Encoder_Read_Servo3();

    // 1. Motor shaft angle (10,000 pulses/rev = 360.0 deg)
    encoder_angle_ch1 = Encoder_Get_Angle_Servo1(10000.0f);
    encoder_angle_ch2 = Encoder_Get_Angle_Servo2(10000.0f);
    encoder_angle_ch3 = Encoder_Get_Angle_Servo3(10000.0f);

    // 2. Actual Delta arm joint angle (includes the GEAR_RATIO 10:1 reduction, Home = 0.0 deg)
    encoder_arm_angle_ch1 = 0.0f - ((float)encoder_pulse_ch1 / 10000.0f) * (360.0f / GEAR_RATIO);
    encoder_arm_angle_ch2 = 0.0f - ((float)encoder_pulse_ch2 / 10000.0f) * (360.0f / GEAR_RATIO);
    encoder_arm_angle_ch3 = 0.0f - ((float)encoder_pulse_ch3 / 10000.0f) * (360.0f / GEAR_RATIO);
}

/**
  * @brief  Read the servo-1 encoder pulse count (PA0, PA1 - TIM5)
  * @retval Signed 32-bit counter value (int32_t)
  */
int32_t Encoder_Read_Servo1(void)
{
    return (int32_t)__HAL_TIM_GET_COUNTER(&htim5);
}

/**
  * @brief  Read the servo-2 encoder pulse count (PA6, PA7 - TIM3)
  * @retval Signed 16-bit counter value (int16_t)
  */
int16_t Encoder_Read_Servo2(void)
{
    return (int16_t)__HAL_TIM_GET_COUNTER(&htim3);
}

/**
  * @brief  Read the servo-3 encoder pulse count (PD12, PD13 - TIM4)
  * @retval Signed 16-bit counter value (int16_t)
  */
int16_t Encoder_Read_Servo3(void)
{
    return (int16_t)__HAL_TIM_GET_COUNTER(&htim4);
}

/**
  * @brief  Reset the servo-1 encoder counter to 0
  */
void Encoder_Reset_Servo1(void)
{
    __HAL_TIM_SET_COUNTER(&htim5, 0);
}

/**
  * @brief  Reset the servo-2 encoder counter to 0
  */
void Encoder_Reset_Servo2(void)
{
    __HAL_TIM_SET_COUNTER(&htim3, 0);
}

/**
  * @brief  Reset the servo-3 encoder counter to 0
  */
void Encoder_Reset_Servo3(void)
{
    __HAL_TIM_SET_COUNTER(&htim4, 0);
}

/**
  * @brief  Reset the encoder counters of all 3 servos to 0
  */
void Encoder_Reset_All(void)
{
    Encoder_Reset_Servo1();
    Encoder_Reset_Servo2();
    Encoder_Reset_Servo3();
}

/**
  * @brief  Read the pulse counts of all 3 encoders together
  * @param  s1 Pointer that receives the servo-1 pulse count
  * @param  s2 Pointer that receives the servo-2 pulse count
  * @param  s3 Pointer that receives the servo-3 pulse count
  */
void Encoder_Read_All(int32_t *s1, int32_t *s2, int32_t *s3)
{
    if (s1 != NULL) *s1 = Encoder_Read_Servo1();
    if (s2 != NULL) *s2 = (int32_t)Encoder_Read_Servo2();
    if (s3 != NULL) *s3 = (int32_t)Encoder_Read_Servo3();
}

/**
  * @brief  Compute the servo-1 rotation angle (deg) from PPR (pulses per revolution)
  * @param  ppr Encoder pulses per revolution (x4 if both channels are counted in TI12 mode)
  * @retval Rotation angle in degrees (float)
  */
float Encoder_Get_Angle_Servo1(float ppr)
{
    if (ppr <= 0.0f) return 0.0f;
    return ((float)Encoder_Read_Servo1() / ppr) * 360.0f;
}

/**
  * @brief  Compute the servo-2 rotation angle (deg) from PPR (pulses per revolution)
  * @param  ppr Encoder pulses per revolution (x4 if both channels are counted in TI12 mode)
  * @retval Rotation angle in degrees (float)
  */
float Encoder_Get_Angle_Servo2(float ppr)
{
    if (ppr <= 0.0f) return 0.0f;
    return ((float)Encoder_Read_Servo2() / ppr) * 360.0f;
}

/**
  * @brief  Compute the servo-3 rotation angle (deg) from PPR (pulses per revolution)
  * @param  ppr Encoder pulses per revolution (x4 if both channels are counted in TI12 mode)
  * @retval Rotation angle in degrees (float)
  */
float Encoder_Get_Angle_Servo3(float ppr)
{
    if (ppr <= 0.0f) return 0.0f;
    return ((float)Encoder_Read_Servo3() / ppr) * 360.0f;
}

/**
  * @brief  Send one coherent Digital Twin snapshot to ROS2 over UART1.
  *
  * New frame (26 CSV entries including the "DT" token):
  * DT,<timestamp_us>,
  *    <enc_pulse_ch1>,<enc_pulse_ch2>,<enc_pulse_ch3>,
  *    <enc_angle_ch1_deg>,<enc_angle_ch2_deg>,<enc_angle_ch3_deg>,
  *    <q1_cmd_deg>,<q2_cmd_deg>,<q3_cmd_deg>,
  *    <trajectory_index>,<trajectory_time_s>,<trajectory_state>,
  *    <cycle_active>,<cycle_state>,<motion_active>,
  *    <move_id>,<move_done_id>,<move_step_id>,
  *    <move_start_us>,<move_finish_us>,
  *    <cycle_id>,<cycle_done_id>,<cycle_start_us>,<cycle_finish_us>
  *
  * Lifecycle conventions:
  *   - move_id increments exactly once per Move of Process_Pick_Place_Cycle().
  *   - move_done_id increments only when a Move completes normally.
  *   - STOP/RESET call DT_Move_Abort() and never create a fake completion.
  *   - move_finish_us belongs to the latest move_done_id and is NOT cleared
  *     when the next Move starts. This preserves Done(N) when Start(N+1)
  *     happens before the next UART snapshot.
  */
void UART1_Send_ROS2_DigitalTwin_Data(void)
{
    uint32_t primask;

    uint32_t cmd_count_ch1;
    uint32_t cmd_count_ch2;
    uint32_t cmd_count_ch3;

    int32_t enc_pulse_ch1;
    int32_t enc_pulse_ch2;
    int32_t enc_pulse_ch3;

    float enc_angle_ch1_deg;
    float enc_angle_ch2_deg;
    float enc_angle_ch3_deg;

    float cmd_angle_ch1_deg;
    float cmd_angle_ch2_deg;
    float cmd_angle_ch3_deg;

    float q1_cmd_deg;
    float q2_cmd_deg;
    float q3_cmd_deg;

    uint8_t cycle_active_snapshot;
    uint8_t cycle_state_snapshot;
    uint8_t motion_active_snapshot;
    uint32_t move_id_snapshot;
    uint32_t move_done_id_snapshot;
    uint8_t move_step_id_snapshot;
    uint64_t move_start_us_snapshot;
    uint64_t move_finish_us_snapshot;

    uint32_t cycle_id_snapshot;
    uint32_t cycle_done_id_snapshot;
    uint64_t cycle_start_us_snapshot;
    uint64_t cycle_finish_us_snapshot;

    uint64_t sample_timestamp_us;

    TrajectoryManagerStatus_t traj_status;

    char tx_buf[320];
    int len;

    sample_timestamp_us = DWT_GetMicros64();

    /* Snapshot command, encoder and lifecycle state coherently. */
    primask = __get_PRIMASK();
    __disable_irq();

    cmd_count_ch1 = toggle_count_ch1;
    cmd_count_ch2 = toggle_count_ch2;
    cmd_count_ch3 = toggle_count_ch3;

    enc_pulse_ch1 = encoder_pulse_ch1;
    enc_pulse_ch2 = encoder_pulse_ch2;
    enc_pulse_ch3 = encoder_pulse_ch3;

    enc_angle_ch1_deg = encoder_arm_angle_ch1;
    enc_angle_ch2_deg = encoder_arm_angle_ch2;
    enc_angle_ch3_deg = encoder_arm_angle_ch3;

    cycle_active_snapshot = cycle_active;
    cycle_state_snapshot = cycle_state;
    motion_active_snapshot = dt_motion_active;
    move_id_snapshot = dt_move_id;
    move_done_id_snapshot = dt_move_done_id;
    move_step_id_snapshot = dt_move_step_id;
    move_start_us_snapshot = dt_move_start_us;
    move_finish_us_snapshot = dt_move_finish_us;

    cycle_id_snapshot = dt_cycle_id;
    cycle_done_id_snapshot = dt_cycle_done_id;
    cycle_start_us_snapshot = dt_cycle_start_us;
    cycle_finish_us_snapshot = dt_cycle_finish_us;

    if (primask == 0U)
    {
        __enable_irq();
    }

    cmd_angle_ch1_deg = Get_Joint_Angle(cmd_count_ch1);
    cmd_angle_ch2_deg = Get_Joint_Angle(cmd_count_ch2);
    cmd_angle_ch3_deg = Get_Joint_Angle(cmd_count_ch3);

    /* Physical channel -> mathematical Delta command order. */
    q1_cmd_deg = cmd_angle_ch3_deg;
    q2_cmd_deg = cmd_angle_ch1_deg;
    q3_cmd_deg = cmd_angle_ch2_deg;

    TrajectoryManager_GetStatus(&traj_status);

    encoder_timestamp_us = sample_timestamp_us;

    len = snprintf(
        tx_buf,
        sizeof(tx_buf),
        "DT,%llu,%ld,%ld,%ld,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%u,%.3f,%u,%u,%u,%u,%lu,%lu,%u,%llu,%llu,%lu,%lu,%llu,%llu\n",
        (unsigned long long)sample_timestamp_us,

        (long)enc_pulse_ch1,
        (long)enc_pulse_ch2,
        (long)enc_pulse_ch3,

        (double)enc_angle_ch1_deg,
        (double)enc_angle_ch2_deg,
        (double)enc_angle_ch3_deg,

        (double)q1_cmd_deg,
        (double)q2_cmd_deg,
        (double)q3_cmd_deg,

        (unsigned)traj_status.index,
        (double)traj_status.time_s,
        (unsigned)traj_status.state,

        (unsigned)cycle_active_snapshot,
        (unsigned)cycle_state_snapshot,
        (unsigned)motion_active_snapshot,
        (unsigned long)move_id_snapshot,
        (unsigned long)move_done_id_snapshot,
        (unsigned)move_step_id_snapshot,
        (unsigned long long)move_start_us_snapshot,
        (unsigned long long)move_finish_us_snapshot,
        (unsigned long)cycle_id_snapshot,
        (unsigned long)cycle_done_id_snapshot,
        (unsigned long long)cycle_start_us_snapshot,
        (unsigned long long)cycle_finish_us_snapshot
    );

    if (len > 0 && len < (int)sizeof(tx_buf))
    {
        ros2_telemetry_generated_count++;
        if (UART1_Transmit_Queued(
                &huart1,
                (uint8_t *)tx_buf,
                (uint16_t)len,
                0U) != HAL_OK)
        {
            ros2_telemetry_drop_count++;
        }
    }
    else
    {
        ros2_telemetry_drop_count++;
    }
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1) {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line
     number, ex: printf("Wrong parameters value: file %s on line %d\r\n", file,
     line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
