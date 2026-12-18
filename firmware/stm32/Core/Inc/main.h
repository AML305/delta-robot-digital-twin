/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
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

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */
extern UART_HandleTypeDef huart1;
/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */
void Move_To_Angles(float target_a1, float target_a2, float target_a3);
void Set_Servo_Angle(uint16_t angle);
void Move_Servo1_Pulses(int32_t num_pulses);

/* --- ENCODER READ/MANAGEMENT FUNCTIONS FOR THE 3 SERVO MOTORS --- */
extern volatile int32_t encoder_pulse_ch1;
extern volatile int32_t encoder_pulse_ch2;
extern volatile int32_t encoder_pulse_ch3;

extern volatile float encoder_angle_ch1;
extern volatile float encoder_angle_ch2;
extern volatile float encoder_angle_ch3;

extern volatile float encoder_arm_angle_ch1;
extern volatile float encoder_arm_angle_ch2;
extern volatile float encoder_arm_angle_ch3;

void Encoder_Init(void);
void Encoder_Update(void);
int32_t Encoder_Read_Servo1(void);
int16_t Encoder_Read_Servo2(void);
int16_t Encoder_Read_Servo3(void);

void Encoder_Reset_Servo1(void);
void Encoder_Reset_Servo2(void);
void Encoder_Reset_Servo3(void);
void Encoder_Reset_All(void);

void Encoder_Read_All(int32_t *s1, int32_t *s2, int32_t *s3);

float Encoder_Get_Angle_Servo1(float ppr);
float Encoder_Get_Angle_Servo2(float ppr);
float Encoder_Get_Angle_Servo3(float ppr);
/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define LED_YELLOW_Pin GPIO_PIN_2
#define LED_YELLOW_GPIO_Port GPIOE
#define BTN_START_Pin GPIO_PIN_11
#define BTN_START_GPIO_Port GPIOC
#define BTN_START_EXTI_IRQn EXTI15_10_IRQn
#define BTN_STOP_Pin GPIO_PIN_1
#define BTN_STOP_GPIO_Port GPIOD
#define BTN_STOP_EXTI_IRQn EXTI1_IRQn
#define BTN_RESET_Pin GPIO_PIN_2
#define BTN_RESET_GPIO_Port GPIOD
#define BTN_RESET_EXTI_IRQn EXTI2_IRQn
#define Buzzer_Pin GPIO_PIN_3
#define Buzzer_GPIO_Port GPIOB
#define LED_GREEN_Pin GPIO_PIN_0
#define LED_GREEN_GPIO_Port GPIOE
#define LED_RED_Pin GPIO_PIN_1
#define LED_RED_GPIO_Port GPIOE

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
