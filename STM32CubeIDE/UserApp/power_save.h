#ifndef __POWER_SAVE_H
#define __POWER_SAVE_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

/* ====================================================================
 * 靜止省電（VSEN 關閉 + 兩階段睡眠）
 *
 *   進入條件（全部成立並持續 PS_STILL_TIME_MS）：
 *     - 加速度計 QMA6100P 無 any-motion 事件，且 NO_MOT 位成立
 *     - 輪速 / 編碼器 / HALL 轉速皆為 0（排除「等速行駛」——等速時加速度也是 0）
 *     - 馬達狀態機為 IDLE 且無目前故障
 *     - UART3（MCP/ASPEP）靜默達 PS_UART_IDLE_MS
 *
 *   階段一：Sleep（淺睡，喚醒最快）
 *     - 關閉 SENSE_EN（PB3，電流偵測前端電源）
 *     - 停用 TIM1 硬體過流保護（VSEN 關閉會讓 COMP1..3 誤動作）
 *     - 停止 TIM1（PWM/FOC）與 TIM4（HALL，否則約 1 kHz 更新中斷）
 *     - FDCAN 進入 INIT 模式（避免 CAN RX 中斷反覆叫醒 CPU）
 *     - 關閉 SysTick（睡眠期間不需要 2 kHz 馬達控制任務）
 *     - 只有 CPU 時脈關閉：PLL 維持鎖定、SYSCLK 維持 64 MHz，
 *       HSI16 / PCLK1 / LSI 全部照常，醒來不必重跑時脈樹
 *
 *   階段二：STOP1（深睡，連續靜止滿 PS_DEEP_SLEEP_S 後升級）
 *     - HSI16 / PLL / PCLK1 全部停止，僅 LSI、RTC、EXTI 與 USART3 喚醒偵測維持
 *     - USART3 改用 HSI16 當核心時脈，並追加 UESM / WUFIE / HSIKERON，
 *       以 START bit 偵測喚醒
 *     - 醒來後 SYSCLK 自動回到 HSI16，需重跑 SystemClock_Config() 回 64 MHz
 *
 *   喚醒源：
 *     - 加速度計 INT1（PB2 / EXTI2，任何運動）
 *     - USART3（Sleep 用 IDLE 中斷；STOP1 用 START bit 喚醒）
 *     - 編碼器（EXTI0/1）與輪速（EXTI12）也會一併喚醒
 *     - RTC wake-up timer：僅用來週期餵 IWDG，不算喚醒事件
 *
 *   注意：
 *     - 不用 Low-power sleep：它必須先降到 Low-power run（SYSCLK < 2 MHz），
 *       而 PLL 最低輸出 3.09 MHz 高於該上限，物理上無法維持 PLL，
 *       醒來得重跑整個時脈樹，反而比 STOP1 還慢。
 *     - 兩階段睡眠期間 CAN 都不收發。
 *     - 兩階段都以 RTC wake-up timer（PS_RTC_WAKEUP_S）週期餵 IWDG，
 *       而 IWDG 逾時約 32.8 秒（prescaler 256 / reload 4095 / LSI 32 kHz），
 *       因此 PS_RTC_WAKEUP_S 必須明顯小於 32 秒。
 * ==================================================================== */

/* ---- 可調參數 ---------------------------------------------------------- */
#define PS_STILL_TIME_MS        5000u    /* 需連續靜止多久才入睡 */
#define PS_UART_IDLE_MS         1000u    /* UART3 至少靜默多久 */
#define PS_ACCEL_POLL_MS        100u     /* 輪詢加速度計 INT_ST0 的週期 */
#define PS_VSEN_SETTLE_MS       50u      /* VSEN 重新上電後等待前端穩定 */
#define PS_RTC_WAKEUP_S         10u      /* RTC 週期喚醒秒數（餵 IWDG） */
#define PS_DEEP_SLEEP_S         600u     /* 連續靜止多久後由 Sleep 升級到 STOP1（10 分鐘） */
#define PS_DEEP_SLEEP_TICKS     (PS_DEEP_SLEEP_S / PS_RTC_WAKEUP_S)

/* 1 = 必須等到加速度計回報 NO_MOT 才允許入睡（較保守） */
#define PS_REQUIRE_NO_MOT       1u

#define PS_USART_BAUD           921600u
#define PS_USART_WAKE_CLK_HZ    16000000u /* HSI16：USART3 在 STOP1 下的核心時脈 */

typedef enum
{
    PS_STATE_ACTIVE = 0,   /* 正常運轉 */
    PS_STATE_SLEEP,        /* VSEN 已關閉 + Sleep（淺睡，喚醒最快） */
    PS_STATE_DEEP_SLEEP,   /* VSEN 已關閉 + STOP1（深睡） */
    PS_STATE_WAKE          /* VSEN 已重新上電，等待電流偵測前端穩定 */
} PowerSave_State_t;

/* ---- 生命週期 ---------------------------------------------------------- */
/* accelReady：QMA6100P_Init_LL() 是否成功；失敗時永不入睡 */
void    PowerSave_Init(bool accelReady);
/* 主迴圈每 1 ms 呼叫一次（可能在此函式內長時間阻塞於 Sleep / STOP1） */
void    PowerSave_Update1ms(void);

void    PowerSave_SetEnabled(bool enable);
bool    PowerSave_IsEnabled(void);
bool    PowerSave_IsSleeping(void);
/* false = 馬達指令（啟動 / 斜率）必須先暫存，不可下給 MCI */
bool    PowerSave_IsMotorAllowed(void);
PowerSave_State_t PowerSave_GetState(void);
uint32_t PowerSave_GetSleepCount(void);
uint32_t PowerSave_GetDeepSleepCount(void);
uint32_t PowerSave_GetWakeCount(void);
bool    PowerSave_IsAccelNoMotion(void);

/* ---- 中斷服務（由 stm32g0xx_it.c / stm32_mc_common_it.c 呼叫） -------- */
void PowerSave_AccelMotionIsr(void);   /* EXTI2  ：加速度計 INT1 */
void PowerSave_WheelPulseIsr(void);    /* EXTI12 ：輪速脈波 */
void PowerSave_EncoderIsr(void);       /* EXTI0/1：編碼器 */
void PowerSave_UartActivityIsr(void);  /* USART3 ：含 IDLE 喚醒 */
void PowerSave_RtcWakeupIsr(void);     /* RTC    ：wake-up timer（僅餵狗） */

#ifdef __cplusplus
}
#endif

#endif /* __POWER_SAVE_H */
