/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    stm32f4xx_it.c
  * @brief   Interrupt Service Routines - RobotDelta R2 stable 100 Hz DT
  ******************************************************************************
  */
/* USER CODE END Header */

#include "main.h"
#include "stm32f4xx_it.h"

extern TIM_HandleTypeDef htim1;
extern UART_HandleTypeDef huart1;
extern DMA_HandleTypeDef hdma_usart1_tx;

extern volatile uint8_t rx_ring_buf[];
extern volatile uint16_t ring_head;
extern volatile uint16_t ring_tail;
extern volatile uint32_t uart1_rx_overflow_count;
extern volatile uint32_t uart1_rx_error_count;

#define UART1_RX_RING_SIZE 256U

void NMI_Handler(void)
{
  while (1) { }
}

void HardFault_Handler(void)
{
  while (1) { }
}

void MemManage_Handler(void)
{
  while (1) { }
}

void BusFault_Handler(void)
{
  while (1) { }
}

void UsageFault_Handler(void)
{
  while (1) { }
}

void SVC_Handler(void)
{
}

void DebugMon_Handler(void)
{
}

void PendSV_Handler(void)
{
}

void SysTick_Handler(void)
{
  HAL_IncTick();
}

void EXTI1_IRQHandler(void)
{
  HAL_GPIO_EXTI_IRQHandler(BTN_STOP_Pin);
}

void EXTI2_IRQHandler(void)
{
  HAL_GPIO_EXTI_IRQHandler(BTN_RESET_Pin);
}

void EXTI9_5_IRQHandler(void)
{
  HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_6);
  HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_7);
  HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_8);
}

void TIM1_CC_IRQHandler(void)
{
  HAL_TIM_IRQHandler(&htim1);
}

void DMA2_Stream7_IRQHandler(void)
{
  HAL_DMA_IRQHandler(&hdma_usart1_tx);
}

void USART1_IRQHandler(void)
{
  uint32_t sr = USART1->SR;
  uint32_t cr1 = USART1->CR1;
  uint32_t error_flags = sr & (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE);

  /* Direct RXNE path: one byte, O(1), no HAL receive state machine. */
  if (((sr & USART_SR_RXNE) != 0U) && ((cr1 & USART_CR1_RXNEIE) != 0U))
  {
    uint8_t data = (uint8_t)(USART1->DR & 0xFFU);
    uint16_t next_head = (uint16_t)((ring_head + 1U) % UART1_RX_RING_SIZE);

    if (next_head != ring_tail)
    {
      rx_ring_buf[ring_head] = data;
      ring_head = next_head;
    }
    else
    {
      uart1_rx_overflow_count++;
    }
  }
  else if (error_flags != 0U)
  {
    /* Reading DR after SR clears ORE/FE/NE/PE when no RX byte was consumed. */
    volatile uint32_t dummy = USART1->DR;
    (void)dummy;
  }

  if (error_flags != 0U)
  {
    uart1_rx_error_count++;
  }

  /* HAL owns only the TX-complete state transition used by DMA TX.
   * Do not call HAL_UART_IRQHandler for RXNE because RX uses our ring buffer. */
  if (((USART1->SR & USART_SR_TC) != 0U) &&
      ((USART1->CR1 & USART_CR1_TCIE) != 0U))
  {
    uint32_t rxneie = USART1->CR1 & USART_CR1_RXNEIE;
    USART1->CR1 &= ~USART_CR1_RXNEIE;
    HAL_UART_IRQHandler(&huart1);
    if (rxneie != 0U)
    {
      USART1->CR1 |= USART_CR1_RXNEIE;
    }
  }
}

void EXTI15_10_IRQHandler(void)
{
  HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_10);
  HAL_GPIO_EXTI_IRQHandler(BTN_START_Pin);
  HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_13);
  HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_14);
}
