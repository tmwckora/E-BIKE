#include "main.h"
#include "power_save.h"
#include "sensor.h"
#include "encoder.h"
#include "wheel_speed.h"
#include "mc_api.h"
#include "mc_config.h"
#include "mc_interface.h"
#include "mc_stm_types.h"
#include "mcp_config.h"
#include "aspep.h"
#include "fdcan.h"
#include "parameters_conversion.h"

#include "stm32g0xx_ll_dma.h"
#include "stm32g0xx_ll_exti.h"
#include "stm32g0xx_ll_iwdg.h"
#include "stm32g0xx_ll_pwr.h"
#include "stm32g0xx_ll_rcc.h"
#include "stm32g0xx_ll_rtc.h"
#include "stm32g0xx_ll_system.h"
#include "stm32g0xx_ll_tim.h"
#include "stm32g0xx_ll_usart.h"

/* ==================================================================== */
/* 內部狀態                                                             */
/* ==================================================================== */
static PowerSave_State_t s_state         = PS_STATE_ACTIVE;
static bool              s_enabled       = true;
static bool              s_accel_ok      = false;
static bool              s_accel_no_mot  = false;

static uint32_t          s_still_ms      = 0u;
static uint32_t          s_uart_idle_ms  = 0u;
static uint32_t          s_poll_ms       = 0u;
static uint32_t          s_vsen_ms       = 0u;
static uint32_t          s_sleep_count   = 0u;
static uint32_t          s_deep_count    = 0u;
static uint32_t          s_wake_count    = 0u;

/* 由各 ISR 設定、由 PowerSave_Update1ms() 原子取走 */
static volatile uint8_t  s_motion_irq    = 0u;
static volatile uint8_t  s_wheel_irq     = 0u;
static volatile uint8_t  s_encoder_irq   = 0u;
static volatile uint8_t  s_uart_irq      = 0u;
static volatile uint8_t  s_rtc_irq       = 0u;

/* 進入睡眠前保存的 USART3 設定（喚醒後原樣還原） */
static uint32_t          s_usart_cr1     = 0u;
static uint32_t          s_rx_dma_len    = 0u;

/* 只有 STOP1 階段才會把 USART3 核心時脈切到 HSI16（PCLK1 在 STOP 下停止） */
static bool              s_usart_clk_sw  = false;

/* 入睡前是否真的把 FDCAN 停進 INIT 模式（只有停過才需要喚醒後重新啟動） */
static bool              s_can_stopped   = false;

/* ==================================================================== */
/* 私有函式                                                             */
/* ==================================================================== */

/* 以 RX DMA 剩餘長度 / TX DMA 忙碌 / USART BUSY 判斷 UART3 是否有活動 */
static bool PowerSave_IsUartBusy(void)
{
  bool     busy = false;
  uint32_t len  = LL_DMA_GetDataLength(DMA_RX_A, DMACH_RX_A);

  if (len != s_rx_dma_len)
  {
    s_rx_dma_len = len;
    busy         = true;
  }
  if (LL_DMA_IsEnabledChannel(DMA_TX_A, DMACH_TX_A) != 0u)
  {
    busy = true;
  }
  if (LL_USART_IsActiveFlag_BUSY(USARTA) != 0u)
  {
    busy = true;
  }
  return busy;
}

/* 消化加速度計狀態：any-motion 事件、NO_MOT 位、並在 I2C 空閒時補讀 */
static void PowerSave_ServiceAccel(void)
{
  uint8_t st0;

  if (s_accel_ok == false)
  {
    return;
  }

  if (g_accel_int_valid != 0u)
  {
    st0               = g_accel_int_st0;
    g_accel_int_valid = 0u;

    if ((st0 & QMA6100P_INT_ST0_ANY_MOT_MASK) != 0u)
    {
      s_motion_irq = 1u;
    }
    s_accel_no_mot = ((st0 & QMA6100P_INT_ST0_NO_MOT) != 0u);
  }

  /* 讀取 INT_ST 會釋放 INT1（INT_RD_CLR + LATCH），必須週期性讀取，
     否則 INT1 停在高電位就再也沒有上升緣可供 EXTI2 偵測。 */
  if ((g_i2c2_transfer.state == I2C_STATE_READY) &&
      ((g_accel_irq_pending != 0u) || (s_poll_ms == 0u)))
  {
    (void)QMA6100P_LL_ReadBurst_IT(QMA6100P_REG_X_AXIS_LSB,
                                   g_async_raw_buf,
                                   QMA6100P_BURST_LEN);
  }

  if (s_poll_ms > 0u)
  {
    s_poll_ms--;
  }
  else
  {
    s_poll_ms = PS_ACCEL_POLL_MS;
  }
}

/* 「靜止」判定：必須同時排除等速行駛（等速時加速度計也會報 NO_MOT） */
static bool PowerSave_IsMoving(void)
{
  int16_t hall_rpm;

  if (WheelSpeed_GetRpm() != 0u)
  {
    return true;
  }
  if (Encoder_GetSpeedRpm() != 0)
  {
    return true;
  }

  if (HALL_M1.SensorIsReliable != false)
  {
    hall_rpm = SPEED_UNIT_2_RPM(HALL_M1._Super.hAvrMecSpeedUnit);
    if (hall_rpm != 0)
    {
      return true;
    }
  }

  if (MC_GetSTMStateMotor1() != IDLE)
  {
    return true;
  }
  if (MC_GetCurrentFaultsMotor1() != 0u)
  {
    return true;
  }

  if (s_uart_idle_ms < PS_UART_IDLE_MS)
  {
    return true;
  }

#if (PS_REQUIRE_NO_MOT != 0u)
  if (s_accel_no_mot == false)
  {
    return true;
  }
#endif

  return false;
}

/* ==================================================================== */
/* 時脈樹還原（只有 STOP1 階段需要）                                    */
/* ==================================================================== */

/* STOP1 醒來後 SYSCLK 自動回到 HSI16（16 MHz），AHB 分頻與 Flash latency
   都維持睡眠前的值。PLL 必須重新鎖定並把 SYSCLK 切回去；
   SysTick 在睡眠期間已停止，先用 HSI16 給它一個時基，
   讓 SystemClock_Config() 內的 HAL_InitTick() 算出正確的 1 ms。 */
static void PowerSave_RestoreClockFromStop(void)
{
  (void)SysTick_Config(HSI_VALUE / 1000u);
  SystemClock_Config();
  (void)SysTick_Config(SystemCoreClock / SYS_TICK_FREQUENCY);
}

/* ==================================================================== */
/* RTC wake-up timer（唯一用途：睡眠期間週期餵 IWDG）                   */
/* ==================================================================== */
static void PowerSave_ArmRtcWakeup(void)
{
  uint32_t timeout = 100000u;

  LL_PWR_EnableBkUpAccess();

  LL_RTC_DisableIT_WUT(RTC);
  LL_RTC_WAKEUP_Disable(RTC);
  while ((LL_RTC_IsActiveFlag_WUTW(RTC) == 0u) && (--timeout != 0u))
  {
    /* 等待 WUTR 可寫入 */
  }
  if (timeout == 0u)
  {
    return;
  }

  LL_RTC_WAKEUP_SetClock(RTC, LL_RTC_WAKEUPCLOCK_CKSPRE);
  LL_RTC_WAKEUP_SetAutoReload(RTC, PS_RTC_WAKEUP_S - 1u);

  LL_RTC_ClearFlag_WUT(RTC);
  LL_EXTI_ClearRisingFlag_0_31(LL_EXTI_LINE_19);
  s_rtc_irq = 0u;

  LL_RTC_EnableIT_WUT(RTC);
  LL_RTC_WAKEUP_Enable(RTC);
}

static void PowerSave_DisarmRtcWakeup(void)
{
  uint32_t timeout = 100000u;

  LL_PWR_EnableBkUpAccess();

  LL_RTC_DisableIT_WUT(RTC);
  LL_RTC_WAKEUP_Disable(RTC);
  while ((LL_RTC_IsActiveFlag_WUTW(RTC) == 0u) && (--timeout != 0u))
  {
    /* 等待 WUTE 生效 */
  }
  LL_RTC_ClearFlag_WUT(RTC);
  LL_EXTI_ClearRisingFlag_0_31(LL_EXTI_LINE_19);
}

/* ==================================================================== */
/* USART3 喚醒                                                          */
/* ==================================================================== */

/* 階段一（Sleep）用的喚醒設定。
   Sleep 只有 CPU 時脈關閉，PLL 與 PCLK1 都照常運作，
   所以 USART3 的時脈源與 BRR 完全不必動，只需多開一個 IDLE 中斷：
   RX DMA 在 Sleep 下照常運作，但 ASPEP 是在 SysTick 裡才處理收到的資料，
   而 SysTick 睡眠期間是關閉的，需要一個中斷把 CPU 叫醒。
   IDLE 中斷在一幀結束後才觸發，比 RXNE 省電（不必每個位元組都醒）。 */
static void PowerSave_ArmUartWakeup(void)
{
  s_usart_cr1 = USARTA->CR1;

  LL_USART_ClearFlag_IDLE(USARTA);
  LL_USART_EnableIT_IDLE(USARTA);
}

static void PowerSave_DisarmUartWakeup(void)
{
  /* 收掉 STOP1 階段才會用到的喚醒功能（Sleep 階段沒開，這裡是冪等的）。
     UESM 由下面 USARTA->CR1 = s_usart_cr1 一併還原。 */
  LL_USART_DisableIT_WKUP(USARTA);
  LL_USART_ClearFlag_WKUP(USARTA);
  LL_RCC_HSI_DisableInStopMode();

  if (s_usart_clk_sw != false)
  {
    /* 只有 STOP1 階段真的把核心時脈切到 HSI16 過。
       Sleep 階段時脈源沒動過，不必關 USART，喚醒路徑可以很短。 */
    uint32_t timeout = 100000u;

    s_usart_clk_sw = false;

    LL_USART_Disable(USARTA);
    LL_RCC_SetUSARTClockSource(LL_RCC_USART3_CLKSOURCE_PCLK1);
    LL_USART_SetBaudRate(USARTA, SystemCoreClock, LL_USART_PRESCALER_DIV1,
                         LL_USART_OVERSAMPLING_16, PS_USART_BAUD);

    while (((LL_USART_IsActiveFlag_TEACK(USARTA) == 0u) ||
            (LL_USART_IsActiveFlag_REACK(USARTA) == 0u)) && (--timeout != 0u))
    {
      /* 等待收發器就緒 */
    }
  }

  /* 還原（含睡眠前就存在的 IDLEIE / EIE 狀態） */
  USARTA->CR1 = s_usart_cr1;

  WRITE_REG(USARTA->ICR, USART_ICR_FECF | USART_ICR_ORECF | USART_ICR_NECF |
                         USART_ICR_IDLECF);
  LL_USART_ClearFlag_TC(USARTA);

  /* 重新武裝 ASPEP / RX DMA：睡眠期間開啟的 IDLE 中斷與 STOP1 的時脈切換
     都可能讓第一個封包不完整，靠重新同步讓後續封包恢復正常。 */
  ASPEP_HWReset(&aspepOverUartA);
  s_rx_dma_len = LL_DMA_GetDataLength(DMA_RX_A, DMACH_RX_A);
}

/* ==================================================================== */
/* 階段一：Sleep（淺睡）                                                */
/* ==================================================================== */

/* Sleep 主迴圈：RTC 週期醒來只餵狗。
   回傳 true  = 已連續靜止滿 PS_DEEP_SLEEP_S，應升級到 STOP1；
   回傳 false = 被真實事件（運動 / UART）喚醒。 */
static bool PowerSave_SleepLoop(void)
{
  uint32_t ticks = 0u;

  /* 睡眠期間不需要 2 kHz 的馬達控制任務 */
  SysTick->CTRL = 0u;

  /* 真正的 Sleep（不是 LP sleep）：只有 CPU 時脈關閉，
     PLL 維持鎖定、SYSCLK 維持 64 MHz，HSI16 / PCLK1 / LSI 全部照常，
     所以醒來不必重跑時脈樹，喚醒只花幾微秒。
     （LP sleep 必須先降到 LP run，而 PLL 最低輸出 3.09 MHz 高於
       LP run 的 2 MHz 上限，因此 LP sleep 物理上無法維持 PLL。） */
  SCB->SCR &= ~SCB_SCR_SLEEPDEEP_Msk;

  while (1)
  {
    __DSB();
    __WFI();
    __ISB();

    LL_IWDG_ReloadCounter(IWDG);
    s_rtc_irq = 0u;

    if ((s_motion_irq | s_wheel_irq | s_encoder_irq | s_uart_irq) != 0u)
    {
      return false;
    }

    ticks++;
    if (ticks >= PS_DEEP_SLEEP_TICKS)
    {
      return true;
    }
  }
}

/* 離開睡眠：還原 UART、RTC、SysTick，並重新打開 VSEN */
static void PowerSave_ExitSleep(void)
{
  /* 1. 還原 USART3 / RTC */
  PowerSave_DisarmUartWakeup();
  PowerSave_DisarmRtcWakeup();

  /* CAN 收發器離開靜默（PC13 = 0 = 正常收發）。
     只有進過 STOP1 才會是 1，這裡設 0 是冪等的。 */
  LL_GPIO_ResetOutputPin(CAN_Silent_GPIO_Port, CAN_Silent_Pin);

  /* 2. SysTick 在入睡時關閉；STOP1 階段已由 PowerSave_RestoreClockFromStop()
        一併還原，這裡再設定一次是冪等的。 */
  (void)SysTick_Config(SystemCoreClock / SYS_TICK_FREQUENCY);

  /* 3. 先重新打開電流偵測前端，再啟動計時器（睡眠前已停止，
        避免還原期間觸發 FOC / HALL 中斷） */
  LL_GPIO_SetOutputPin(SENSE_EN_GPIO_Port, SENSE_EN_Pin);
  LL_TIM_EnableCounter(HALL_M1.TIMx);
  LL_TIM_EnableCounter(TIM1);
  if (s_can_stopped != false)
  {
    (void)HAL_FDCAN_Start(&hfdcan1);
    s_can_stopped = false;
  }

  /* VSEN 關閉期間量到的偏移已失效，強制下次啟動前重新校準 */
  PWM_Handle_M1._Super.offsetCalibStatus = false;

  s_vsen_ms      = PS_VSEN_SETTLE_MS;
  s_still_ms     = 0u;
  s_uart_idle_ms = 0u;
  s_state        = PS_STATE_WAKE;
  s_wake_count++;
}

/* ==================================================================== */
/* 階段二：STOP1（深睡），Sleep 連續靜止滿 PS_DEEP_SLEEP_S 後升級       */
/* ==================================================================== */

/* USART3 在 STOP1 下的喚醒設定。
   STOP1 會停掉 PCLK1，USART3 必須改用 HSI16 當核心時脈才能偵測 START bit；
   BRR 只能在 UE = 0 時寫入，所以要短暫關閉 USART
   （此時 UART3 早已靜默，不會有在途位元組）。 */
static void PowerSave_ArmUartStopWakeup(void)
{
  uint32_t timeout = 100000u;

  s_usart_cr1 = USARTA->CR1;

  LL_USART_Disable(USARTA);
  LL_RCC_SetUSARTClockSource(LL_RCC_USART3_CLKSOURCE_HSI);
  LL_USART_SetBaudRate(USARTA, PS_USART_WAKE_CLK_HZ, LL_USART_PRESCALER_DIV1,
                       LL_USART_OVERSAMPLING_16, PS_USART_BAUD);
  /* 還原 UE / TE / RE（USART 隨即重新啟用） */
  USARTA->CR1 = s_usart_cr1;

  while (((LL_USART_IsActiveFlag_TEACK(USARTA) == 0u) ||
          (LL_USART_IsActiveFlag_REACK(USARTA) == 0u)) && (--timeout != 0u))
  {
    /* 等待收發器就緒 */
  }

  s_usart_clk_sw = true;

  LL_RCC_HSI_EnableInStopMode();
  LL_USART_SetWKUPType(USARTA, LL_USART_WAKEUP_ON_STARTBIT);
  LL_USART_ClearFlag_WKUP(USARTA);
  LL_USART_EnableInStopMode(USARTA);
  LL_USART_EnableIT_WKUP(USARTA);
}

/* 由 Sleep 升級到 STOP1，並在真正的事件發生後離開。
   RTC wake-up timer 仍會每 PS_RTC_WAKEUP_S 醒來餵 IWDG，但不算喚醒事件。 */
static void PowerSave_EnterStop(void)
{
  /* 1. CAN 收發器進入靜默（PC13 = 1）：睡眠期間不干擾匯流排。
        離開 STOP 後由 PowerSave_ExitSleep() 還原為 0。 */
  LL_GPIO_SetOutputPin(CAN_Silent_GPIO_Port, CAN_Silent_Pin);

  /* 2. USART3 切到 HSI16 並開啟 Stop 模式喚醒偵測 */
  PowerSave_ArmUartStopWakeup();

  /* 3. 進入 STOP1：HSI16 / PLL / PCLK1 全部停止，只有 LSI、RTC、EXTI
        與 USART3 的 START bit 偵測維持運作。 */
  s_state = PS_STATE_DEEP_SLEEP;
  LL_PWR_SetPowerMode(LL_PWR_MODE_STOP1);
  SCB->SCR |= SCB_SCR_SLEEPDEEP_Msk;

  while (1)
  {
    __DSB();
    __WFI();
    __ISB();

    LL_IWDG_ReloadCounter(IWDG);
    s_rtc_irq = 0u;

    if ((s_motion_irq | s_wheel_irq | s_encoder_irq | s_uart_irq) != 0u)
    {
      break;
    }
  }

  SCB->SCR &= ~SCB_SCR_SLEEPDEEP_Msk;
  LL_PWR_SetPowerMode(LL_PWR_MODE_STOP0);

  /* 4. 醒來：SYSCLK 自動回到 HSI16，重跑時脈樹回 64 MHz。
        USART3 / RTC / CAN_Silent 的還原交給 PowerSave_ExitSleep() 統一處理。 */
  PowerSave_RestoreClockFromStop();
}

/* 嘗試入睡；回傳 true = 真的睡過一輪 */
static bool PowerSave_EnterSleep(void)
{
  uint8_t  st0 = 0u;
  bool     ok;

  if (g_i2c2_transfer.state != I2C_STATE_READY)
  {
    return false;
  }

  /* 1. 清除加速度計中斷鎖存，並確認 INT1 已回到低電位。
        若 INT1 維持高電位，之後的運動事件不會再產生上升緣，會睡到天荒地老。 */
  if (QMA6100P_LL_ReadReg_Polling(QMA6100P_REG_INT_ST0, &st0) == 0u)
  {
    return false;
  }
  if ((st0 & QMA6100P_INT_ST0_ANY_MOT_MASK) != 0u)
  {
    s_motion_irq = 1u;
    return false;
  }
  s_accel_no_mot = ((st0 & QMA6100P_INT_ST0_NO_MOT) != 0u);
  (void)QMA6100P_LL_ReadReg_Polling(QMA6100P_REG_INT_ST1, &st0);
  (void)QMA6100P_LL_ReadReg_Polling(QMA6100P_REG_INT_ST2, &st0);

  if (LL_GPIO_IsInputPinSet(I2C2_INT_GPIO_Port, I2C2_INT_Pin) != 0u)
  {
    return false;
  }
  if (LL_EXTI_IsActiveRisingFlag_0_31(LL_EXTI_LINE_2) != 0u)
  {
    return false;
  }

  /* 2. 先把 FDCAN 停進 INIT 模式。
        Sleep 階段時脈正常，CAN 技術上可以繼續收發，但 RX 中斷會反覆把 CPU
        叫醒、抵銷省電效果；STOP1 階段 PCLK1 停止，FDCAN 會直接凍結而在
        匯流排上留下半幀。
        刻意排在關 VSEN / 停 TIM1 之前：HAL_FDCAN_Stop() 依賴 HAL_GetTick()
        （SysTick 必須還在跑），而且失敗時還能無損放棄入睡。
        逾時會把 State 設成 ERROR，而 HAL_FDCAN_Start() 只接受 READY，
        不修正的話 CAN 會永久停擺。 */
  if (hfdcan1.State == HAL_FDCAN_STATE_BUSY)
  {
    if (HAL_FDCAN_Stop(&hfdcan1) != HAL_OK)
    {
      hfdcan1.State = HAL_FDCAN_STATE_READY;
      (void)HAL_FDCAN_Start(&hfdcan1);
      return false;
    }
    s_can_stopped = true;
  }
  else
  {
    s_can_stopped = false;
  }

  /* 3. 關鍵區段：確認馬達仍為 IDLE 後才切斷 VSEN。
        關 VSEN 會讓 COMP1..3 輸出改變，必須先停用 TIM1 硬體 break，
        否則會誤判成過流並鎖死故障狀態。 */
  __disable_irq();

  ok = true;
  if (MC_GetSTMStateMotor1() != IDLE)
  {
    ok = false;
  }
  else if (MC_GetCurrentFaultsMotor1() != 0u)
  {
    ok = false;
  }
  else if ((s_motion_irq | s_wheel_irq | s_encoder_irq | s_uart_irq) != 0u)
  {
    ok = false;
  }
  else if ((LL_DMA_IsEnabledChannel(DMA_TX_A, DMACH_TX_A) != 0u) ||
           (LL_USART_IsActiveFlag_BUSY(USARTA) != 0u))
  {
    ok = false;
  }

  if (ok != false)
  {
    LL_TIM_DisableAllOutputs(TIM1);
    LL_TIM_DisableCounter(TIM1);
    LL_TIM_DisableBRK(TIM1);
    LL_TIM_ClearFlag_BRK(TIM1);
    LL_TIM_ClearFlag_BRK2(TIM1);
    NVIC_ClearPendingIRQ(TIM1_BRK_UP_TRG_COM_IRQn);
    LL_GPIO_ResetOutputPin(SENSE_EN_GPIO_Port, SENSE_EN_Pin);
  }

  __enable_irq();

  if (ok == false)
  {
    if (s_can_stopped != false)
    {
      (void)HAL_FDCAN_Start(&hfdcan1);
      s_can_stopped = false;
    }
    return false;
  }

  /* 4. 停掉睡眠期間會把 CPU 叫醒的週期性中斷。
        TIM4（HALL）以 PCLK1 自由執行、ARR = 65535，更新中斷約 1 kHz，
        不停掉的話 CPU 每毫秒就會被叫醒一次。 */
  LL_TIM_DisableCounter(HALL_M1.TIMx);
  LL_TIM_ClearFlag_UPDATE(HALL_M1.TIMx);
  LL_TIM_ClearFlag_CC1(HALL_M1.TIMx);
  NVIC_ClearPendingIRQ(TIM3_TIM4_IRQn);

  /* 5. USART3 開啟 IDLE 喚醒中斷（Sleep 階段時脈源與 BRR 都不必動） */
  PowerSave_ArmUartWakeup();

  /* 6. RTC 週期喚醒（唯一用途：餵 IWDG） */
  PowerSave_ArmRtcWakeup();

  s_state = PS_STATE_SLEEP;
  s_sleep_count++;

  /* 7. 階段一：Sleep。PLL 維持鎖定、SYSCLK 維持 64 MHz，只有 CPU 時脈關閉，
        醒來不必重跑時脈樹。真實事件直接離開；
        連續靜止滿 PS_DEEP_SLEEP_S 則升級到階段二的 STOP1。 */
  if (PowerSave_SleepLoop() != false)
  {
    PowerSave_EnterStop();
    s_deep_count++;
  }

  /* 8. 醒來後還原 */
  PowerSave_ExitSleep();
  return true;
}

/* ==================================================================== */
/* 公開 API                                                             */
/* ==================================================================== */
void PowerSave_Init(bool accelReady)
{
  s_state        = PS_STATE_ACTIVE;
  s_enabled      = true;
  s_accel_ok     = accelReady;
  s_accel_no_mot = false;

  s_still_ms     = 0u;
  s_uart_idle_ms = 0u;
  s_poll_ms      = 0u;
  s_vsen_ms      = 0u;
  s_sleep_count  = 0u;
  s_deep_count   = 0u;
  s_wake_count   = 0u;

  s_motion_irq   = 0u;
  s_wheel_irq    = 0u;
  s_encoder_irq  = 0u;
  s_uart_irq     = 0u;
  s_rtc_irq      = 0u;

  s_usart_cr1    = 0u;
  s_rx_dma_len   = LL_DMA_GetDataLength(DMA_RX_A, DMACH_RX_A);
  s_usart_clk_sw = false;
  s_can_stopped  = false;

  /* RTC wake-up timer 走 EXTI line 19 */
  LL_PWR_EnableBkUpAccess();
  LL_EXTI_ClearRisingFlag_0_31(LL_EXTI_LINE_19);
  LL_EXTI_EnableRisingTrig_0_31(LL_EXTI_LINE_19);
  LL_EXTI_EnableIT_0_31(LL_EXTI_LINE_19);
  NVIC_SetPriority(RTC_TAMP_IRQn, 3);
  NVIC_EnableIRQ(RTC_TAMP_IRQn);
}

void PowerSave_Update1ms(void)
{
  uint32_t primask;
  uint8_t  motion;
  uint8_t  wheel;
  uint8_t  encoder;
  uint8_t  uart;

  PowerSave_ServiceAccel();

  /* 原子取走各 ISR 設定的旗標 */
  primask = __get_PRIMASK();
  __disable_irq();
  motion         = s_motion_irq;
  wheel          = s_wheel_irq;
  encoder        = s_encoder_irq;
  uart           = s_uart_irq;
  s_motion_irq   = 0u;
  s_wheel_irq    = 0u;
  s_encoder_irq  = 0u;
  s_uart_irq     = 0u;
  __set_PRIMASK(primask);

  if ((motion != 0u) || (wheel != 0u) || (encoder != 0u))
  {
    s_still_ms = 0u;
  }

  if ((uart != 0u) || (PowerSave_IsUartBusy() != false))
  {
    s_uart_idle_ms = 0u;
  }
  else if (s_uart_idle_ms < 0xFFFFFFFFu)
  {
    s_uart_idle_ms++;
  }

  if (s_state == PS_STATE_WAKE)
  {
    if (s_vsen_ms > 0u)
    {
      s_vsen_ms--;
    }
    if (s_vsen_ms == 0u)
    {
      /* VSEN 已穩定：先用保守的高門檻重新武裝硬體過流保護。
         真正的門檻會在偏移校準完成後由
         MC_APP_PostMediumFrequencyHook_M1() 依新的零電流偏壓重新設定。 */
      (void)Motor_SetOvercurrentThreshold_mV_LL(3100u);
      LL_TIM_ClearFlag_BRK(TIM1);
      LL_TIM_ClearFlag_BRK2(TIM1);
      NVIC_ClearPendingIRQ(TIM1_BRK_UP_TRG_COM_IRQn);
      LL_TIM_EnableBRK(TIM1);
      s_state = PS_STATE_ACTIVE;
    }
  }
  else if (s_state == PS_STATE_ACTIVE)
  {
    if ((s_enabled != false) && (s_accel_ok != false) && (PowerSave_IsMoving() == false))
    {
      if (s_still_ms < PS_STILL_TIME_MS)
      {
        s_still_ms++;
      }
      if (s_still_ms >= PS_STILL_TIME_MS)
      {
        if (PowerSave_EnterSleep() == false)
        {
          /* 條件在最後一刻不成立（例如 I2C 忙碌或剛好有事件），重新累計 */
          s_still_ms = 0u;
        }
      }
    }
    else
    {
      s_still_ms = 0u;
    }
  }
  else
  {
    /* PS_STATE_SLEEP：不會在這裡被呼叫 */
  }
}

void PowerSave_SetEnabled(bool enable)
{
  s_enabled = enable;
  if (enable == false)
  {
    s_still_ms = 0u;
  }
}

bool PowerSave_IsEnabled(void)
{
  return s_enabled;
}

bool PowerSave_IsSleeping(void)
{
  return ((s_state == PS_STATE_SLEEP) || (s_state == PS_STATE_DEEP_SLEEP));
}

bool PowerSave_IsMotorAllowed(void)
{
  return (s_state == PS_STATE_ACTIVE);
}

PowerSave_State_t PowerSave_GetState(void)
{
  return s_state;
}

uint32_t PowerSave_GetSleepCount(void)
{
  return s_sleep_count;
}

uint32_t PowerSave_GetDeepSleepCount(void)
{
  return s_deep_count;
}

uint32_t PowerSave_GetWakeCount(void)
{
  return s_wake_count;
}

bool PowerSave_IsAccelNoMotion(void)
{
  return s_accel_no_mot;
}

/* ---- 中斷服務 ---- */
void PowerSave_AccelMotionIsr(void)
{
  s_motion_irq = 1u;
}

void PowerSave_WheelPulseIsr(void)
{
  s_wheel_irq = 1u;
}

void PowerSave_EncoderIsr(void)
{
  s_encoder_irq = 1u;
}

void PowerSave_UartActivityIsr(void)
{
  s_uart_irq = 1u;
}

void PowerSave_RtcWakeupIsr(void)
{
  s_rtc_irq = 1u;
}
