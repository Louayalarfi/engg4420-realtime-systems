/**
  ******************************************************************************
  * @file    stm32f4xx_it.c
  * @brief   Interrupt Service Routines.
  ******************************************************************************
  * COPYRIGHT(c) 2018 STMicroelectronics
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_hal.h"
#include "stm32f4xx.h"
#include "stm32f4xx_it.h"

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/* External variables --------------------------------------------------------*/
extern PCD_HandleTypeDef hpcd_USB_OTG_HS;
extern TIM_HandleTypeDef htim1;

/* ========= uC/OS-III Port Handlers (provided by the OS port) ============== */
#ifdef __cplusplus
extern "C" {
#endif
extern void OS_CPU_SysTickHandler(void);
extern void OS_CPU_PendSVHandler(void);
extern void OS_CPU_SVCHandler(void);
#ifdef __cplusplus
}
#endif
/* ========================================================================= */

/******************************************************************************/
/*            Cortex-M4 Processor Interruption and Exception Handlers         */
/******************************************************************************/

/**
  * @brief This function handles SVCall (supervisor call) interrupt.
  *        Forward to uC/OS-III.
  */
void SVC_Handler(void)
{
  OS_CPU_SVCHandler();
}

/**
  * @brief This function handles PendSV interrupt.
  *        Forward to uC/OS-III.
  */
void PendSV_Handler(void)
{
  OS_CPU_PendSVHandler();
}

/**
  * @brief This function handles System tick timer.
  *        Reserved for uC/OS-III ONLY (no HAL_IncTick here).
  */
void SysTick_Handler(void)
{
  OS_CPU_SysTickHandler();
}

/******************************************************************************/
/* STM32F4xx Peripheral Interrupt Handlers                                    */
/* For available handler names, see startup_stm32f4xx.s                       */
/******************************************************************************/

/**
  * @brief This function handles TIM1 update interrupt and TIM10 global interrupt.
  *        Drives HAL timebase (1 ms) via HAL_TIM_PeriodElapsedCallback().
  */
void TIM1_UP_TIM10_IRQHandler(void)
{
  HAL_TIM_IRQHandler(&htim1);
}

/**
  * @brief This function handles USB On The Go HS global interrupt.
  */
void OTG_HS_IRQHandler(void)
{
  HAL_PCD_IRQHandler(&hpcd_USB_OTG_HS);
}

/* ===================== HAL Callback Section =============================== */
/**
  * @brief  Period elapsed callback in non-blocking mode.
  *         Increment HAL tick when TIM1 updates (1 kHz).
  * @param  htim TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM1)
  {
    HAL_IncTick();
  }
}
/* ========================================================================== */

/* USER CODE BEGIN 1 */
/* USER CODE END 1 */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
