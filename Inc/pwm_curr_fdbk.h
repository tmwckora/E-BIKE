#ifndef PWMNCURRFDBK_H
#define PWMNCURRFDBK_H

#ifdef __cplusplus
extern "C" {
#endif

#include "mc_type.h"

#define SECTOR_1  0U
#define SECTOR_2  1U
#define SECTOR_3  2U
#define SECTOR_4  3U
#define SECTOR_5  4U
#define SECTOR_6  5U
#define SQRT3FACTOR ((uint16_t)0xDDB4)

typedef struct PWMC_Handle PWMC_Handle_t;

typedef void     (*PWMC_Generic_Cb_t)(PWMC_Handle_t *pHandle);
typedef uint16_t (*PWMC_SetSampPointSectX_Cb_t)(PWMC_Handle_t *pHandle);
typedef void     (*PWMC_GetPhaseCurr_Cb_t)(PWMC_Handle_t *pHandle, ab_t *pStator_Currents);
typedef void     (*PWMC_TurnOnLowSides_Cb_t)(PWMC_Handle_t *pHandle, uint32_t ticks);
typedef uint16_t (*PWMC_SetOcpRefVolt_Cb_t)(PWMC_Handle_t *pHandle, uint16_t hDACVref);
typedef uint16_t (*PWMC_RLDetectSetDuty_Cb_t)(PWMC_Handle_t *pHandle, uint16_t hDuty);

struct PWMC_Handle
{
  PWMC_GetPhaseCurr_Cb_t        pFctGetPhaseCurrents;
  PWMC_SetSampPointSectX_Cb_t   pFctSetADCSampPointSectX;
  void (*pFctSetOffsetCalib)(PWMC_Handle_t *pHandle, PolarizationOffsets_t *offsets);
  void (*pFctGetOffsetCalib)(PWMC_Handle_t *pHandle, PolarizationOffsets_t *offsets);
  PWMC_Generic_Cb_t             pFctSwitchOffPwm;
  PWMC_Generic_Cb_t             pFctSwitchOnPwm;
  PWMC_Generic_Cb_t             pFctCurrReadingCalib;
  PWMC_TurnOnLowSides_Cb_t      pFctTurnOnLowSides;
  PWMC_SetOcpRefVolt_Cb_t       pFctOCPSetReferenceVoltage;
  PWMC_Generic_Cb_t             pFctRLDetectionModeEnable;
  PWMC_Generic_Cb_t             pFctRLDetectionModeDisable;
  PWMC_RLDetectSetDuty_Cb_t     pFctRLDetectionModeSetDuty;
  PWMC_Generic_Cb_t             pFctRLTurnOnLowSidesAndStart;

  int32_t   LPFIqBuf;
  int32_t   LPFIdBuf;
  GPIO_TypeDef * pwm_en_u_port;
  GPIO_TypeDef * pwm_en_v_port;
  GPIO_TypeDef * pwm_en_w_port;
  uint16_t pwm_en_u_pin;
  uint16_t pwm_en_v_pin;
  uint16_t pwm_en_w_pin;
  uint16_t  hT_Sqrt3;
  uint16_t  CntPhA;
  uint16_t  CntPhB;
  uint16_t  CntPhC;
  uint16_t  SWerror;
  uint16_t  lowDuty;
  uint16_t  midDuty;
  uint16_t  highDuty;
  uint16_t  HighDutyStored;
  uint16_t  OffCalibrWaitTimeCounter;
  int16_t   Ia;
  int16_t   Ib;
  int16_t   Ic;
  int16_t   IaEst;
  int16_t   IbEst;
  int16_t   IcEst;
  int16_t   LPFIqd_const;
  uint16_t PWMperiod;
  uint16_t DTCompCnt;
  uint16_t  Ton;
  uint16_t  Toff;
  uint8_t   Motor;
  uint8_t   AlignFlag;
  uint8_t   Sector;
  LowSideOutputsFunction_t LowSideOutputs;
  bool TurnOnLowSidesAction;
  bool      DPWM_Mode;
  bool      RLDetectionMode;
  bool offsetCalibStatus;
  bool OverCurrentFlag;
  bool OverVoltageFlag;
  bool driverProtectionFlag;
  bool BrakeActionLock;
  bool PWMState;
  volatile  bool      useEstCurrent;
  bool SingleShuntTopology;
  uint16_t  DTTest;
};

typedef enum
{
  CRC_START,
  CRC_EXEC
} CRCAction_t;

void PWMC_GetPhaseCurrents(PWMC_Handle_t *pHandle, ab_t *Iab);
uint16_t PWMC_SetPhaseVoltage(PWMC_Handle_t *pHandle, alphabeta_t Valfa_beta);
void PWMC_SwitchOffPWM(PWMC_Handle_t *pHandle);
void PWMC_SwitchOnPWM(PWMC_Handle_t *pHandle);
bool PWMC_CurrentReadingCalibr(PWMC_Handle_t *pHandle, CRCAction_t action);
void PWMC_TurnOnLowSides(PWMC_Handle_t *pHandle, uint32_t ticks);
void PWMC_SetOffsetCalib(PWMC_Handle_t *pHandle, PolarizationOffsets_t *offsets);
void PWMC_GetOffsetCalib(PWMC_Handle_t *pHandle, PolarizationOffsets_t *offsets);
void *PWMC_OCP_Handler(PWMC_Handle_t *pHandle);
void *PWMC_DP_Handler(PWMC_Handle_t *pHandle);
void *PWMC_OVP_Handler(PWMC_Handle_t *pHandle, TIM_TypeDef *TIMx);
uint16_t PWMC_IsFaultOccurred(PWMC_Handle_t *pHandle);
void PWMC_OCPSetReferenceVoltage(PWMC_Handle_t *pHandle, uint16_t hDACVref);
void PWMC_DPWM_ModeEnable(PWMC_Handle_t *pHandle);
void PWMC_DPWM_ModeDisable(PWMC_Handle_t *pHandle);
bool PWMC_GetDPWM_Mode(PWMC_Handle_t *pHandle);
void PWMC_RLDetectionModeEnable(PWMC_Handle_t *pHandle);
void PWMC_RLDetectionModeDisable(PWMC_Handle_t *pHandle);
uint16_t PWMC_RLDetectionModeSetDuty(PWMC_Handle_t *pHandle, uint16_t hDuty);
void PWMC_RLTurnOnLowSidesAndStart(PWMC_Handle_t *pHandle);
void PWMC_Clear(PWMC_Handle_t *pHandle);
void PWMC_CalcPhaseCurrentsEst(PWMC_Handle_t *pHandle, qd_t Iqd, int16_t hElAngledpp);
uint16_t PWMC_SetPhaseVoltage_OVM(PWMC_Handle_t *pHandle, alphabeta_t Valfa_beta);

static inline bool PWMC_GetTurnOnLowSidesAction(const PWMC_Handle_t *pHandle)
{
  return (pHandle->TurnOnLowSidesAction);
}

static inline void PWMC_SetAlignFlag(PWMC_Handle_t *pHandle, uint8_t flag)
{
  pHandle->AlignFlag = flag;
}

static inline bool PWMC_GetPWMState(PWMC_Handle_t *pHandle)
{
  return (pHandle->PWMState);
}

#ifdef __cplusplus
}
#endif

#endif /* PWMNCURRFDBK_H */