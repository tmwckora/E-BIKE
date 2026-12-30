#include "main.h"
#include "stm32g0xx_ll_comp.h"
#include "stm32g0xx_ll_tim.h"
#include "stm32g0xx_ll_dac.h"
#include "power_stage_parameters.h"
#include "pwm_curr_fdbk.h"
#include "mc_protection.h"

/* Current sense front-end (board BLDC-FOC-G0B1): 1 mOhm shunt, x100
   amplifier (INA181), bidirectional output centred on 1.25 V. */
#define OC_DAC_VREF_MV       3300U
#define OC_DAC_MAX_CODE      4095U
#define OC_ADC_FULL_SCALE    65535U
#define OC_SENSE_MV_PER_A    ((uint32_t)(RSHUNT * AMPLIFICATION_GAIN * 1000.0f))

/**
  * @brief  Configures the comparator hysteresis and the TIM1 break input
  *         (polarity, filter and comparator sources). LL_TIM_EnableBRK() must
  *         be called afterwards, once DAC1 and the comparators are running.
  * @param  None
  * @retval None
  */
void Motor_Overcurrent_Filter_Init_LL(void)
{
  LL_COMP_SetInputHysteresis(COMP1, LL_COMP_HYSTERESIS_MEDIUM);
  LL_COMP_SetInputHysteresis(COMP2, LL_COMP_HYSTERESIS_MEDIUM);
  LL_COMP_SetInputHysteresis(COMP3, LL_COMP_HYSTERESIS_MEDIUM);

  /* TIM1 break input: active high, fSAMPLING = fDTS/32, N = 8 (~4 us). */
  LL_TIM_ConfigBRK(TIM1, LL_TIM_BREAK_POLARITY_HIGH, LL_TIM_BREAK_FILTER_FDIV32_N8,
                   LL_TIM_BREAK_AFMODE_INPUT);

  /* Route the three comparator outputs to the TIM1 break input (TIM1_AF1).
     BKE is not touched by LL_TIM_ConfigBRK: it is enabled by LL_TIM_EnableBRK()
     in main.c once DAC1 and COMP1..3 are running. */
  LL_TIM_EnableBreakInputSource(TIM1, LL_TIM_BREAK_INPUT_BKIN, LL_TIM_BKIN_SOURCE_BKCOMP1);
  LL_TIM_EnableBreakInputSource(TIM1, LL_TIM_BREAK_INPUT_BKIN, LL_TIM_BKIN_SOURCE_BKCOMP2);
  LL_TIM_EnableBreakInputSource(TIM1, LL_TIM_BREAK_INPUT_BKIN, LL_TIM_BKIN_SOURCE_BKCOMP3);
}

/**
  * @brief  Programs DAC1 with an absolute comparator threshold.
  * @param  trip_mV: Sense amplifier output voltage at which the comparators trip.
  * @retval The actual 12-bit digital value written to the DAC.
  */
uint32_t Motor_SetOvercurrentThreshold_mV_LL(uint32_t trip_mV)
{
  uint32_t dac_value = (uint32_t)(((uint64_t)trip_mV * OC_DAC_MAX_CODE) /
                                  OC_DAC_VREF_MV);

  if (dac_value > OC_DAC_MAX_CODE)
  {
    dac_value = OC_DAC_MAX_CODE;
  }

  LL_DAC_ConvertData12RightAligned(DAC1, LL_DAC_CHANNEL_1, dac_value);

  return dac_value;
}

/**
  * @brief  Programs the overcurrent threshold relative to the measured zero-current bias.
  * @param  zeroCurrentOffset16: 16-bit left-aligned ADC average of the sense amplifier
  *         output at zero current (R3_1 PhasexOffset after offset calibration).
  * @param  overcurrent_mA: Overcurrent threshold in milliamperes above zero.
  * @retval The actual 12-bit digital value written to the DAC.
  */
uint32_t Motor_SetOvercurrentBiasThreshold_LL(uint32_t zeroCurrentOffset16, uint32_t overcurrent_mA)
{
  uint32_t bias_mV = (uint32_t)(((uint64_t)zeroCurrentOffset16 * OC_DAC_VREF_MV) /
                                OC_ADC_FULL_SCALE);
  uint32_t trip_mV = bias_mV + (overcurrent_mA * OC_SENSE_MV_PER_A) / 1000U;

  return Motor_SetOvercurrentThreshold_mV_LL(trip_mV);
}

/* The TIM1 break input is wired to the three phase-current comparators
   (COMP1..3), not to a bus-voltage comparator. Override the weak MCSDK handler
   so this trip is reported as MC_OVER_CURR instead of MC_OVER_VOLT. */
void *PWMC_OVP_Handler(PWMC_Handle_t *pHandle, TIM_TypeDef *TIMx)
{
  TIMx->BDTR |= LL_TIM_OSSI_ENABLE;
  pHandle->OverCurrentFlag = true;
  pHandle->BrakeActionLock = true;
  return &(pHandle->Motor);
}
