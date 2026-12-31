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
#include "stm32g0xx_hal.h"

#include "motorcontrol.h"

#include "stm32g0xx_ll_adc.h"
#include "stm32g0xx_ll_comp.h"
#include "stm32g0xx_ll_exti.h"
#include "stm32g0xx_ll_dac.h"
#include "stm32g0xx_ll_dma.h"
#include "stm32g0xx_ll_iwdg.h"
#include "stm32g0xx_ll_rcc.h"
#include "stm32g0xx_ll_bus.h"
#include "stm32g0xx_ll_crs.h"
#include "stm32g0xx_ll_system.h"
#include "stm32g0xx_ll_cortex.h"
#include "stm32g0xx_ll_utils.h"
#include "stm32g0xx_ll_pwr.h"
#include "stm32g0xx_ll_rtc.h"
#include "stm32g0xx_ll_tim.h"
#include "stm32g0xx_ll_usart.h"
#include "stm32g0xx_ll_gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "mc_protection.h"
#include "sensor.h"
#include "power_save.h"

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* Set by SysTick_Handler once per millisecond, cleared by the main loop */
extern volatile uint8_t g_1msFlag;

/* Defined in main.c; also re-run by power_save.c after leaving STOP1 */
void SystemClock_Config(void);

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define M1_BUS_VOLTAGE_Pin LL_GPIO_PIN_0
#define M1_BUS_VOLTAGE_GPIO_Port GPIOA
#define M1_CURR_AMPL_U_Pin LL_GPIO_PIN_2
#define M1_CURR_AMPL_U_GPIO_Port GPIOA
#define M1_CURR_AMPL_V_Pin LL_GPIO_PIN_3
#define M1_CURR_AMPL_V_GPIO_Port GPIOA
#define M1_CURR_AMPL_W_Pin LL_GPIO_PIN_4
#define M1_CURR_AMPL_W_GPIO_Port GPIOA
#define M1_TEMPERATURE_Pin LL_GPIO_PIN_5
#define M1_TEMPERATURE_GPIO_Port GPIOA
#define I_REF_Pin LL_GPIO_PIN_1
#define I_REF_GPIO_Port GPIOB
#define I2C2_INT_Pin LL_GPIO_PIN_2
#define I2C2_INT_GPIO_Port GPIOB
#define I2C2_INT_EXTI_IRQn EXTI2_3_IRQn
#define WheelSpeed_Pin LL_GPIO_PIN_12
#define WheelSpeed_GPIO_Port GPIOB
#define WheelSpeed_EXTI_IRQn EXTI4_15_IRQn
#define M1_PWM_UL_Pin LL_GPIO_PIN_13
#define M1_PWM_UL_GPIO_Port GPIOB
#define M1_PWM_VL_Pin LL_GPIO_PIN_14
#define M1_PWM_VL_GPIO_Port GPIOB
#define M1_PWM_WL_Pin LL_GPIO_PIN_15
#define M1_PWM_WL_GPIO_Port GPIOB
#define M1_PWM_UH_Pin LL_GPIO_PIN_8
#define M1_PWM_UH_GPIO_Port GPIOA
#define M1_PWM_VH_Pin LL_GPIO_PIN_9
#define M1_PWM_VH_GPIO_Port GPIOA
#define PS_SDO_Pin LL_GPIO_PIN_6
#define PS_SDO_GPIO_Port GPIOC
#define PS_SCK_Pin LL_GPIO_PIN_7
#define PS_SCK_GPIO_Port GPIOC
/* CAN 收發器靜默控制：0 = 正常收發，1 = 靜默 */
#define CAN_Silent_Pin LL_GPIO_PIN_13
#define CAN_Silent_GPIO_Port GPIOC
#define M1_PWM_WH_Pin LL_GPIO_PIN_10
#define M1_PWM_WH_GPIO_Port GPIOA
#define ENCODER_B_Pin LL_GPIO_PIN_0
#define ENCODER_B_GPIO_Port GPIOD
#define ENCODER_B_EXTI_IRQn EXTI0_1_IRQn
#define ENCODER_A_Pin LL_GPIO_PIN_1
#define ENCODER_A_GPIO_Port GPIOD
#define ENCODER_A_EXTI_IRQn EXTI0_1_IRQn
#define SENSE_EN_Pin LL_GPIO_PIN_3
#define SENSE_EN_GPIO_Port GPIOB
#define M1_HALL_H1_Pin LL_GPIO_PIN_6
#define M1_HALL_H1_GPIO_Port GPIOB
#define M1_HALL_H2_Pin LL_GPIO_PIN_7
#define M1_HALL_H2_GPIO_Port GPIOB
#define M1_HALL_H3_Pin LL_GPIO_PIN_8
#define M1_HALL_H3_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
