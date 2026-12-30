#include "main.h"

#include "adc.h"
#include "comp.h"
#include "dac.h"
#include "dma.h"
#include "fdcan.h"
#include "gpio.h"
#include "iwdg.h"
#include "rtc.h"
#include "tim.h"
#include "usart.h"

#include "mc_protection.h"
#include "encoder.h"

/* Set by SysTick_Handler every millisecond, cleared by the task below */
volatile uint8_t g_1msFlag = 0u;

static void SystemClock_Config(void);

int main(void)
{
  HAL_Init();

  SystemClock_Config();

  SysTick_Config(SystemCoreClock / SYS_TICK_FREQUENCY);

  MX_GPIO_Init();
  /* Enable the current-sense front-end (PB3 is reset low by MX_GPIO_Init). */
  LL_GPIO_SetOutputPin(SENSE_EN_GPIO_Port, SENSE_EN_Pin);
  MX_DMA_Init();
  MX_USART3_UART_Init();
  MX_ADC1_Init();
  MX_TIM1_Init();
  MX_TIM4_Init();
  MX_COMP1_Init();
  MX_COMP2_Init();
  MX_COMP3_Init();
  MX_DAC1_Init();
  MX_FDCAN1_Init();
  MX_IWDG_Init();
  MX_RTC_Init();
  /* Keep the PWM outputs off until the motor is started. The repetition
     counter is left as configured in MX_TIM1_Init (REP_COUNTER) because the
     FOC tick and the ADC trigger are derived from the update event. */
  LL_TIM_DisableAllOutputs(TIM1);

  Motor_Overcurrent_Filter_Init_LL();
  LL_DAC_Enable(DAC1, LL_DAC_CHANNEL_1);
  /* High default threshold until the offset calibration refines it relative to
     the measured current-sense bias (see MC_APP_PostMediumFrequencyHook_M1). */
  Motor_SetOvercurrentThreshold_mV_LL(3100u);
  LL_COMP_Enable(COMP1);
  LL_COMP_Enable(COMP2);
  LL_COMP_Enable(COMP3);
  /* Hardware overcurrent break is armed only after the DAC threshold and the
     comparators are active. */
  LL_TIM_ClearFlag_BRK(TIM1);
  LL_TIM_EnableBRK(TIM1);

  Encoder_Init();

  /* Boots the Motor Control subsystem: registers the VBUS/temperature regular
     conversions, starts ASPEP/MCP (Motor Pilot link), initialises the FOC
     (ADC1 enable + calibration) and starts TIM1. Must be called last, after
     every peripheral initialisation above. */
  MX_MotorControl_Init();

  while (1)
  {

	  if (g_1msFlag != 0u)
    {
      g_1msFlag = 0u;
      LL_IWDG_ReloadCounter(IWDG);
      Encoder_Update1ms();
    }
  }
}

static void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  RCC_OscInitStruct.OscillatorType      = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState            = RCC_HSI_ON;
  RCC_OscInitStruct.HSIDiv              = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState        = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource       = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM            = RCC_PLLM_DIV2;
  RCC_OscInitStruct.PLL.PLLN            = 32;
  RCC_OscInitStruct.PLL.PLLP            = RCC_PLLP_DIV8;
  RCC_OscInitStruct.PLL.PLLQ            = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR            = RCC_PLLR_DIV4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /* ADC kernel clock is PLLP (32 MHz) and TIM1 kernel clock is PLLQ (128 MHz):
     HAL_RCC_OscConfig only enables the PLLR output, so enable PLLP and PLLQ. */
  __HAL_RCC_PLLCLKOUT_ENABLE(RCC_PLLPCLK);
  __HAL_RCC_PLLCLKOUT_ENABLE(RCC_PLLQCLK);

  RCC_ClkInitStruct.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1;
  RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

void Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
  }
}
