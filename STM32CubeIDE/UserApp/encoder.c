#include "main.h"
#include "encoder.h"

#define ENC_A_PIN    LL_GPIO_PIN_1
#define ENC_B_PIN    LL_GPIO_PIN_0
#define ENC_TIM      TIM3
#define ENC_RPM_MAX  600

static const int8_t QUAD_TABLE[16] =
{
   0, -1, +1,  0,
  +1,  0,  0, -1,
  -1,  0,  0, +1,
   0, +1, -1,  0
};

static volatile int32_t  s_count;
static volatile int8_t   s_dir;
static volatile uint8_t  s_prev;
static volatile uint16_t s_edge_tick;
static volatile uint16_t s_dt_us;
static volatile int16_t  s_rpm;
static volatile uint32_t s_last_ms;

static void Enc_TimeBaseInit(void)
{
  LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_TIM3);
  LL_TIM_SetPrescaler(ENC_TIM, 63u);
  LL_TIM_SetCounterMode(ENC_TIM, LL_TIM_COUNTERMODE_UP);
  LL_TIM_SetAutoReload(ENC_TIM, 0xFFFFu);
  LL_TIM_GenerateEvent_UPDATE(ENC_TIM);
  LL_TIM_EnableCounter(ENC_TIM);
}

static uint8_t Enc_ReadState(void)
{
  uint32_t a = (LL_GPIO_IsInputPinSet(GPIOD, ENC_A_PIN) != 0u) ? 1u : 0u;
  uint32_t b = (LL_GPIO_IsInputPinSet(GPIOD, ENC_B_PIN) != 0u) ? 1u : 0u;
  return (uint8_t)((a << 1) | b);
}

void Encoder_Init(void)
{
  LL_GPIO_InitTypeDef gpio = {0};
  LL_EXTI_InitTypeDef exti = {0};

  Enc_TimeBaseInit();

  gpio.Pin   = ENC_A_PIN | ENC_B_PIN;
  gpio.Mode  = LL_GPIO_MODE_INPUT;
  gpio.Pull  = LL_GPIO_PULL_NO;
  gpio.Speed = LL_GPIO_SPEED_FREQ_HIGH;
  LL_GPIO_Init(GPIOD, &gpio);

  exti.Line_0_31   = LL_EXTI_LINE_0 | LL_EXTI_LINE_1;
  exti.LineCommand = ENABLE;
  exti.Mode        = LL_EXTI_MODE_IT;
  exti.Trigger     = LL_EXTI_TRIGGER_RISING_FALLING;
  LL_EXTI_Init(&exti);

  NVIC_SetPriority(EXTI0_1_IRQn, 2);
  NVIC_EnableIRQ(EXTI0_1_IRQn);

  s_count     = 0;
  s_dir       = 0;
  s_prev      = Enc_ReadState();
  s_dt_us     = 0u;
  s_rpm       = 0;
  s_edge_tick = (uint16_t)LL_TIM_GetCounter(ENC_TIM);
  s_last_ms   = HAL_GetTick();
}

void Encoder_IrqHandler(void)
{
  uint8_t  cur  = Enc_ReadState();
  int8_t   step = QUAD_TABLE[(uint8_t)((s_prev << 2) | cur)];
  uint16_t now  = (uint16_t)LL_TIM_GetCounter(ENC_TIM);

  s_prev = cur;

  if (step != 0)
  {
    s_count    += (int32_t)step * ENCODER_DIR_SIGN;
    s_dir       = (int8_t)(step * ENCODER_DIR_SIGN);
    s_dt_us     = (uint16_t)(now - s_edge_tick);
    s_edge_tick = now;
    s_last_ms   = HAL_GetTick();
  }
}

void Encoder_Update1ms(void)
{
  int32_t  rpm;
  uint16_t dt;

  if ((uint32_t)(HAL_GetTick() - s_last_ms) > 200u)
  {
    s_rpm   = 0;
    s_dir   = 0;
    s_dt_us = 0u;
    return;
  }

  dt = s_dt_us;
  if (dt == 0u)
  {
    return;
  }

  rpm = (int32_t)(60000000u / ((uint32_t)dt * ENCODER_COUNTS_PER_REV));
  if (s_dir < 0)
  {
    rpm = -rpm;
  }
  if ((rpm > ENC_RPM_MAX) || (rpm < -ENC_RPM_MAX))
  {
    rpm = 0;
  }

  s_rpm = (int16_t)(((int32_t)s_rpm * 3 + rpm) / 4);
}

int32_t Encoder_GetCount(void)
{
  return s_count;
}

int8_t Encoder_GetDir(void)
{
  return s_dir;
}

int16_t Encoder_GetSpeedRpm(void)
{
  return s_rpm;
}

int16_t Encoder_GetSpeedKmhX10(void)
{
  int32_t rpm = (int32_t)s_rpm;

  if (rpm < 0)
  {
    rpm = -rpm;
  }
  return (int16_t)((rpm * (int32_t)ENCODER_WHEEL_CIRC_MM * 6) / 10000);
}