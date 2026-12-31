#include "main.h"
#include "wheel_speed.h"

static volatile uint32_t s_last_edge_ms;
static volatile uint16_t s_period_ms;
static volatile uint16_t s_rpm;
static volatile uint32_t s_pulse_cnt;

/* Runtime wheel circumference [mm] and distance per pulse [mm] (both rounded). */
static volatile uint16_t s_circ_mm = WHEEL_CIRC_MM;
static volatile uint16_t s_step_mm = WHEEL_CIRC_MM / WHEEL_PULSES_PER_REV;

/* Odometer, updated from the main loop using the pulse counter delta. */
static uint64_t s_odo_mm;
static uint32_t s_pulse_prev;

static uint16_t WheelSpeed_CalcStepMm(uint16_t circ_mm)
{
  uint32_t step = ((uint32_t)circ_mm + (WHEEL_PULSES_PER_REV / 2u)) / WHEEL_PULSES_PER_REV;

  if (step == 0u)
  {
    step = 1u;
  }
  if (step > 0xFFFFu)
  {
    step = 0xFFFFu;
  }
  return (uint16_t)step;
}

void WheelSpeed_Init(void)
{
  s_last_edge_ms = HAL_GetTick();
  s_period_ms    = 0u;
  s_rpm          = 0u;
  s_pulse_cnt    = 0u;
  s_pulse_prev   = 0u;
  s_odo_mm       = 0u;
  s_circ_mm      = WHEEL_CIRC_MM;
  s_step_mm      = WheelSpeed_CalcStepMm(WHEEL_CIRC_MM);
}

bool WheelSpeed_SetCircumferenceMm(uint16_t circ_mm)
{
  if ((circ_mm < WHEEL_CIRC_MIN_MM) || (circ_mm > WHEEL_CIRC_MAX_MM))
  {
    return false;
  }
  s_circ_mm = circ_mm;
  s_step_mm = WheelSpeed_CalcStepMm(circ_mm);
  return true;
}

bool WheelSpeed_SetDiameterMm(uint16_t dia_mm)
{
  uint32_t circ;

  if ((dia_mm < WHEEL_DIA_MIN_MM) || (dia_mm > WHEEL_DIA_MAX_MM))
  {
    return false;
  }
  /* circumference = pi * diameter, pi approximated as 3142 / 1000 */
  circ = ((uint32_t)dia_mm * 3142u + 500u) / 1000u;
  if (circ > WHEEL_CIRC_MAX_MM)
  {
    circ = WHEEL_CIRC_MAX_MM;
  }
  return WheelSpeed_SetCircumferenceMm((uint16_t)circ);
}

uint16_t WheelSpeed_GetCircumferenceMm(void)
{
  return s_circ_mm;
}

/* PB12/WheelSpeed rising edge, called from EXTI4_15_IRQHandler. */
void WheelSpeed_IrqHandler(void)
{
  uint32_t now = HAL_GetTick();
  uint16_t dt  = (uint16_t)(now - s_last_edge_ms);

  if (dt == 0u)
  {
    dt = 1u;
  }
  s_last_edge_ms = now;
  s_period_ms    = dt;
  s_pulse_cnt++;
}

void WheelSpeed_Update1ms(void)
{
  uint32_t rpm;
  uint32_t cnt;
  uint32_t delta;

  /* Odometer: one pulse covers s_step_mm millimetres. */
  cnt          = s_pulse_cnt;
  delta        = cnt - s_pulse_prev;
  s_pulse_prev = cnt;
  if (delta != 0u)
  {
    s_odo_mm += (uint64_t)delta * (uint64_t)s_step_mm;
  }

  if ((uint32_t)(HAL_GetTick() - s_last_edge_ms) > WHEEL_SPEED_TIMEOUT_MS)
  {
    s_period_ms = 0u;
    s_rpm       = 0u;
    return;
  }

  if (s_period_ms == 0u)
  {
    return;
  }

  rpm = 60000u / ((uint32_t)s_period_ms * WHEEL_PULSES_PER_REV);
  if (rpm > 0xFFFFu)
  {
    rpm = 0xFFFFu;
  }
  s_rpm = (uint16_t)(((uint32_t)s_rpm * 3u + rpm) / 4u);
}

uint16_t WheelSpeed_GetRpm(void)
{
  return s_rpm;
}

uint16_t WheelSpeed_GetKmhX10(void)
{
  uint32_t kmh_x10 = ((uint32_t)s_rpm * (uint32_t)s_circ_mm * 6u) / 10000u;

  if (kmh_x10 > 0xFFFFu)
  {
    kmh_x10 = 0xFFFFu;
  }
  return (uint16_t)kmh_x10;
}

uint32_t WheelSpeed_GetDistanceM(void)
{
  return (uint32_t)(s_odo_mm / 1000u);
}
