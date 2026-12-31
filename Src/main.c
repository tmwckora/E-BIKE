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
#include "wheel_speed.h"
#include "can_motor.h"
#include "power_save.h"
#include "sensor.h"

/* Set by SysTick_Handler every millisecond, cleared by the task below */
volatile uint8_t g_1msFlag = 0u;

void SystemClock_Config(void);

int main(void)
{
  uint8_t accelReady;

  HAL_Init();

  SystemClock_Config();

  SysTick_Config(SystemCoreClock / SYS_TICK_FREQUENCY);

  MX_GPIO_Init();
  /* Enable the current-sense front-end (PB3 is reset low by MX_GPIO_Init). */
  LL_GPIO_SetOutputPin(SENSE_EN_GPIO_Port, SENSE_EN_Pin);
  /* CAN transceiver silent control (PC13): 0 = normal, 1 = silent.
     MX_GPIO_Init() leaves PC13 unconfigured, so set it up here (start at 0). */
  LL_GPIO_SetPinMode(CAN_Silent_GPIO_Port, CAN_Silent_Pin, LL_GPIO_MODE_OUTPUT);
  LL_GPIO_SetPinOutputType(CAN_Silent_GPIO_Port, CAN_Silent_Pin,
                           LL_GPIO_OUTPUT_PUSHPULL);
  LL_GPIO_SetPinPull(CAN_Silent_GPIO_Port, CAN_Silent_Pin, LL_GPIO_PULL_NO);
  LL_GPIO_ResetOutputPin(CAN_Silent_GPIO_Port, CAN_Silent_Pin);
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
  WheelSpeed_Init();
  /* I2C2 + QMA6100P must be up before the power-save manager is initialised:
     the accelerometer provides both the still detection and a wake-up source. */
  Sensor_I2C2_Init();
  accelReady = (QMA6100P_Init_LL() != 0u) ? 1u : 0u;
  /* Programs the FDCAN standard filter and starts the CAN controller (the
     bit timing is set in MX_FDCAN1_Init). */
  CanMotor_Init();

  /* Boots the Motor Control subsystem: registers the VBUS/temperature regular
     conversions, starts ASPEP/MCP (Motor Pilot link), initialises the FOC
     (ADC1 enable + calibration) and starts TIM1. Must be called last, after
     every peripheral initialisation above. */
  MX_MotorControl_Init();

  /* Needs the ASPEP RX DMA to be armed by MX_MotorControl_Init(). */
  PowerSave_Init(accelReady != 0u);

  while (1)
  {

	  if (g_1msFlag != 0u)
    {
      g_1msFlag = 0u;
      LL_IWDG_ReloadCounter(IWDG);
      Encoder_Update1ms();
      WheelSpeed_Update1ms();
      CanMotor_Update1ms();
      /* May block here for a long time while the MCU sits in Sleep / STOP1. */
      PowerSave_Update1ms();
    }
  }
}

void SystemClock_Config(void)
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
  /* 任何時刻都可能進來（包含 HAL_Init() / SystemClock_Config() 失敗，
     此時外設時脈可能還沒使能），所以先開啟要動到的時脈，
     否則暫存器寫入會被忽略、功率級維持導通。 */
  __disable_irq();

  LL_IOP_GRP1_EnableClock(LL_IOP_GRP1_PERIPH_GPIOB |
                           LL_IOP_GRP1_PERIPH_GPIOC);
  LL_APB2_GRP1_EnableClock(LL_APB2_GRP1_PERIPH_TIM1 |
                           LL_APB2_GRP1_PERIPH_SYSCFG);
  LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_TIM4 |
                           LL_APB1_GRP1_PERIPH_DAC1 |
                           LL_APB1_GRP1_PERIPH_RTC);

  /* 1. 功率級：關 PWM 輸出（MOE / OSSR / OSSI 全清）。
        與 MCSDK 的 R3_1_SwitchOffPWM() 相同；本專案 LowSideOutputs 為
        ES_PWM，沒有額外的 pwm_en GPIO 要拉低。 */
  LL_TIM_DisableAllOutputs(TIM1);
  LL_TIM_DisableCounter(TIM1);

  /* 2. TIM1 硬體 break：避免關斷過程中被誤判成過流而鎖死故障狀態 */
  LL_TIM_DisableBRK(TIM1);
  LL_TIM_ClearFlag_BRK(TIM1);
  LL_TIM_ClearFlag_BRK2(TIM1);
  NVIC_ClearPendingIRQ(TIM1_BRK_UP_TRG_COM_IRQn);

  /* 3. HALL 計時器（TIM4，PCLK1 自由執行、約 1 kHz 更新中斷） */
  LL_TIM_DisableCounter(TIM4);
  NVIC_ClearPendingIRQ(TIM3_TIM4_IRQn);

  /* 4. 過流保護：比較器與 DAC 參考 */
  LL_COMP_Disable(COMP1);
  LL_COMP_Disable(COMP2);
  LL_COMP_Disable(COMP3);
  LL_DAC_Disable(DAC1, LL_DAC_CHANNEL_1);

  /* 5. 電流偵測前端電源（VSEN） */
  LL_GPIO_ResetOutputPin(SENSE_EN_GPIO_Port, SENSE_EN_Pin);

  /* 6. CAN_Silent（PC13）設 1 = 靜默。
        出錯時全部關閉，節點不再干擾匯流排
        （不送 ACK、不送錯誤幀、不送資料）。 */
  LL_GPIO_SetOutputPin(CAN_Silent_GPIO_Port, CAN_Silent_Pin);

  /* 7. 進入 STOP1 並週期餵 IWDG，維持故障態。
        IWDG 一旦啟動就無法用軟體關閉（STM32 硬體限制），只能靠持續餵狗
        阻止復位；用 RTC wake-up timer 每 10 秒醒來餵一次
        （IWDG 逾時約 32.8 秒，10 秒留有充足餘裕）。
        PRIMASK = 1 不影響 WFI 被 pending 中斷喚醒，只是不會進 ISR，
        所以 RTC / EXTI 旗標必須在迴圈裡手動清除。 */
  {
    uint32_t timeout = 100000u;

    LL_PWR_EnableBkUpAccess();
    LL_RTC_DisableIT_WUT(RTC);
    LL_RTC_WAKEUP_Disable(RTC);
    while ((LL_RTC_IsActiveFlag_WUTW(RTC) == 0u) && (--timeout != 0u))
    {
      /* 等待 WUTR 可寫入 */
    }

    if (timeout != 0u)
    {
      LL_RTC_WAKEUP_SetClock(RTC, LL_RTC_WAKEUPCLOCK_CKSPRE);
      LL_RTC_WAKEUP_SetAutoReload(RTC, 9u);   /* ck_spre = 1 Hz -> 10 秒 */
      LL_RTC_ClearFlag_WUT(RTC);
      LL_EXTI_ClearRisingFlag_0_31(LL_EXTI_LINE_19);
      LL_EXTI_EnableRisingTrig_0_31(LL_EXTI_LINE_19);
      LL_EXTI_EnableIT_0_31(LL_EXTI_LINE_19);
      NVIC_EnableIRQ(RTC_TAMP_IRQn);   /* WFI 需 NVIC enabled 才會被喚醒 */
      LL_RTC_EnableIT_WUT(RTC);
      LL_RTC_WAKEUP_Enable(RTC);

      LL_PWR_SetPowerMode(LL_PWR_MODE_STOP1);
      SCB->SCR |= SCB_SCR_SLEEPDEEP_Msk;

      while (1)
      {
        __DSB();
        __WFI();
        __ISB();
        LL_IWDG_ReloadCounter(IWDG);
        LL_RTC_ClearFlag_WUT(RTC);
        LL_EXTI_ClearRisingFlag_0_31(LL_EXTI_LINE_19);
      }
    }
  }

  /* RTC 不可用（Error_Handler 在 MX_RTC_Init() 之前被呼叫，例如
     SystemClock_Config() 失敗）：無法靠 wake-up timer 餵狗，
     只能原地餵狗維持故障態，避免 32.8 秒後被 IWDG 復位。 */
  while (1)
  {
    LL_IWDG_ReloadCounter(IWDG);
  }
}
