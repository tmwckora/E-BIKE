/* Define to prevent recursive inclusion */
#ifndef PWMNCURRFDBK_H
#define PWMNCURRFDBK_H

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

/* Includes ------------------------------------------------------------------*/
#include "mc_type.h"

/* Exported defines ------------------------------------------------------------*/

#define SECTOR_1  0U
#define SECTOR_2  1U
#define SECTOR_3  2U
#define SECTOR_4  3U
#define SECTOR_5  4U
#define SECTOR_6  5U
/*  @brief Used in calculation of Ia, Ib and Ic
  *
  * See function PWMC_CalcPhaseCurrentsEst
  */
#define SQRT3FACTOR ((uint16_t)0xDDB4) /* = (16384 * 1.732051 * 2)*/

/* Exported types ------------------------------------------------------------*/

/** @brief PWM & Current Sensing component handle type */
typedef struct PWMC_Handle PWMC_Handle_t;

/* Callback types bound to the PWM & Current Feedback handle. */
typedef void     (*PWMC_Generic_Cb_t)(PWMC_Handle_t *pHandle);
typedef uint16_t (*PWMC_SetSampPointSectX_Cb_t)(PWMC_Handle_t *pHandle);
typedef void     (*PWMC_GetPhaseCurr_Cb_t)(PWMC_Handle_t *pHandle, ab_t *pStator_Currents);
typedef void     (*PWMC_TurnOnLowSides_Cb_t)(PWMC_Handle_t *pHandle, uint32_t ticks);
typedef uint16_t (*PWMC_SetOcpRefVolt_Cb_t)(PWMC_Handle_t *pHandle, uint16_t hDACVref);
typedef uint16_t (*PWMC_RLDetectSetDuty_Cb_t)(PWMC_Handle_t *pHandle, uint16_t hDuty);

/**
  * @brief This structure is used to handle the data of an instance of the PWM & Current Feedback component.
  *
  * The hardware actions are dispatched through the callback pointers below, which the
  * configuration binds to the G0 three-shunt driver (R3_1).
  */
struct PWMC_Handle
{
  PWMC_GetPhaseCurr_Cb_t        pFctGetPhaseCurrents;      /*!< Returns the phase currents. */
  PWMC_SetSampPointSectX_Cb_t   pFctSetADCSampPointSectX;  /*!< Sets the ADC sampling point. */
  void (*pFctSetOffsetCalib)(PWMC_Handle_t *pHandle, PolarizationOffsets_t *offsets); /*!< Stores the current offset calibration. */
  void (*pFctGetOffsetCalib)(PWMC_Handle_t *pHandle, PolarizationOffsets_t *offsets); /*!< Retrieves the current offset calibration. */
  PWMC_Generic_Cb_t             pFctSwitchOffPwm;          /*!< Disables PWM generation. */
  PWMC_Generic_Cb_t             pFctSwitchOnPwm;           /*!< Enables PWM generation. */
  PWMC_Generic_Cb_t             pFctCurrReadingCalib;      /*!< Runs the current reading calibration. */
  PWMC_TurnOnLowSides_Cb_t      pFctTurnOnLowSides;        /*!< Turns the low side switches on. */
  PWMC_SetOcpRefVolt_Cb_t       pFctOCPSetReferenceVoltage;/*!< Sets the overcurrent reference voltage. */
  PWMC_Generic_Cb_t             pFctRLDetectionModeEnable; /*!< Enables RL detection mode. */
  PWMC_Generic_Cb_t             pFctRLDetectionModeDisable;/*!< Disables RL detection mode. */
  PWMC_RLDetectSetDuty_Cb_t     pFctRLDetectionModeSetDuty;/*!< Sets the duty cycle in RL detection mode. */
  PWMC_Generic_Cb_t             pFctRLTurnOnLowSidesAndStart;/*!< Turns on low sides and starts in RL detection mode. */

  int32_t   LPFIqBuf;                        /**< Low Pass Filter buffer used for averaged @f$ I_q @f$ value computation. */
  int32_t   LPFIdBuf;                        /**< Low Pass Filter Buffer used for averaged @f$ I_d @f$ value computation. */
  GPIO_TypeDef * pwm_en_u_port;                        /*!< Channel 1N (low side) GPIO output */
  GPIO_TypeDef * pwm_en_v_port;                        /*!< Channel 2N (low side) GPIO output*/
  GPIO_TypeDef * pwm_en_w_port;                        /*!< Channel 3N (low side)  GPIO output */
  uint16_t pwm_en_u_pin;                               /*!< Channel 1N (low side) GPIO output pin. */
  uint16_t pwm_en_v_pin;                               /*!< Channel 2N (low side) GPIO output pin. */
  uint16_t pwm_en_w_pin;                               /*!< Channel 3N (low side)  GPIO output pin. */
  uint16_t  hT_Sqrt3;                                  /**< Constant used by PWM algorithm (@f$\sqrt{3}@f$). */
  uint16_t  CntPhA;                                    /**< PWM Duty cycle for phase A. */
  uint16_t  CntPhB;                                    /**< PWM Duty cycle for phase B. */
  uint16_t  CntPhC;                                    /**< PWM Duty cycle for phase C. */
  uint16_t  SWerror;                                   /**< Contains status about SW error. */
  uint16_t  lowDuty;
  uint16_t  midDuty;
  uint16_t  highDuty;
  uint16_t  HighDutyStored;                            /**< Discontinuous PWM Store current Highest Duty for recovering.  */
  uint16_t  OffCalibrWaitTimeCounter;                  /**< Counter to wait fixed time before motor
                                                            current measurement offset calibration. */
  int16_t   Ia;                                        /**< Last @f$I_{a}@f$ measurement. */
  int16_t   Ib;                                        /**< Last @f$I_{b}@f$ measurement. */
  int16_t   Ic;                                        /**< Last @f$I_{c}@f$ measurement. */
  int16_t   IaEst;                           /**< Estimated @f$I_{a}@f$ based on averaged @f$ I_q @f$,@f$ I_d @f$ values and used when @f$I_{a}@f$ current is not available. */
  int16_t   IbEst;                           /**< Estimated @f$I_{b}@f$ based on averaged @f$ I_q @f$,@f$ I_d @f$ values and used when @f$I_{b}@f$ current is not available. */
  int16_t   IcEst;                           /**< Estimated @f$I_{c}@f$ based on averaged @f$ I_q @f$,@f$ I_d @f$ values and used when @f$I_{c}@f$ current is not available. */
  int16_t   LPFIqd_const;                              /**< Low pass filter constant (averaging coeficient). */
  uint16_t PWMperiod;                                  /**< PWM period expressed in timer clock cycles unit:
                                                         *  @f$hPWMPeriod = TimerFreq_{CLK} / F_{PWM}@f$    */
  uint16_t DTCompCnt;                                  /**< Half of Dead time expressed
                                                          *  in timer clock cycles unit:
                                                          *  @f$hDTCompCnt = (DT_s \cdot TimerFreq_{CLK})/2@f$ */
  uint16_t  Ton;                                       /**< Reserved. */
  uint16_t  Toff;                                      /**< Reserved. */
  uint8_t   Motor;                                     /**< Motor reference number. */
  uint8_t   AlignFlag;                                 /**< Phase current 0 is reliable, 1 is not. */
  uint8_t   Sector;                                    /**< Space vector sector number. */
  LowSideOutputsFunction_t LowSideOutputs;             /*!< Low side or enabling signals generation method are defined here. */
  bool TurnOnLowSidesAction;                           /**< True if TurnOnLowSides action is active,
                                                            false otherwise. */
  bool      DPWM_Mode;                                 /**< Discontinuous PWM mode activation. */
  bool      RLDetectionMode;                           /**< True if enabled, false if disabled. */
  bool offsetCalibStatus;                              /**< True if offset calibration completed, false otherwise. */
  bool OverCurrentFlag;         /* This flag is set when an overcurrent occurs.*/
  bool OverVoltageFlag;         /* This flag is set when an overvoltage occurs.*/
  bool driverProtectionFlag;     /* This flag is set when a driver protection occurs.*/
  bool BrakeActionLock;         /* This flag is set to avoid that brake action is interrupted.*/
  bool PWMState;
  volatile  bool      useEstCurrent;                   /**< Estimated current flag. */

  bool SingleShuntTopology;                            /*!< This flag is set when Single Shunt topology is used */
  uint16_t  DTTest;                                    /**< Reserved. */
};

/**
  * @brief  Current reading calibration definition.
  */
typedef enum
{
  CRC_START, /**< Initializes the current reading calibration. */
  CRC_EXEC   /**< Executes the current reading calibration. */
} CRCAction_t;

/* Returns the phase current of the motor as read by the ADC (in s16A unit). */
void PWMC_GetPhaseCurrents(PWMC_Handle_t *pHandle, ab_t *Iab);

/* Converts input voltages @f$ V_{\alpha} @f$ and @f$ V_{\beta} @f$ into PWM duty cycles
 * and feed them to the inverter. */
uint16_t PWMC_SetPhaseVoltage(PWMC_Handle_t *pHandle, alphabeta_t Valfa_beta);

/* Switches PWM generation off, inactivating the outputs. */
void PWMC_SwitchOffPWM(PWMC_Handle_t *pHandle);

/* Enables PWM generation on the proper Timer peripheral. */
void PWMC_SwitchOnPWM(PWMC_Handle_t *pHandle);

/* Calibrates ADC current conversions by reading the offset voltage
 * present on ADC pins when no motor current is flowing in. */
bool PWMC_CurrentReadingCalibr(PWMC_Handle_t *pHandle, CRCAction_t action);

/* Switches power stage Low Sides transistors on. */
void PWMC_TurnOnLowSides(PWMC_Handle_t *pHandle, uint32_t ticks);

/* Sets the calibrated @p offsets for each of the phases in the @p pHandle handler. In case
 * of single shunt only phase A is relevant. */
void PWMC_SetOffsetCalib(PWMC_Handle_t *pHandle, PolarizationOffsets_t *offsets);

/* Gets the calibrated @p offsets for each of the phases in the @p pHandle handler. In case
 * of single shunt only phase A is relevant. */
void PWMC_GetOffsetCalib(PWMC_Handle_t *pHandle, PolarizationOffsets_t *offsets);

/* Manages HW overcurrent protection. */
void *PWMC_OCP_Handler(PWMC_Handle_t *pHandle);

/* Manages driver protection. */
void *PWMC_DP_Handler(PWMC_Handle_t *pHandle);

/* Manages HW overvoltage protection. */
void *PWMC_OVP_Handler(PWMC_Handle_t *pHandle, TIM_TypeDef *TIMx);

/* Checks if a fault (OCP, DP or OVP) occurred since last call. */
uint16_t PWMC_IsFaultOccurred(PWMC_Handle_t *pHandle);

/* Sets the over current threshold through the DAC reference voltage. */
void PWMC_OCPSetReferenceVoltage(PWMC_Handle_t *pHandle, uint16_t hDACVref);

/* Enables Discontinuous PWM mode using the @p pHandle PWMC component. */
void PWMC_DPWM_ModeEnable(PWMC_Handle_t *pHandle);

/* Disables Discontinuous PWM mode using the @p pHandle PWMC component. */
void PWMC_DPWM_ModeDisable(PWMC_Handle_t *pHandle);

/* Returns the status of the Discontinuous PWM Mode stored in the @p pHandle PWMC component. */
bool PWMC_GetDPWM_Mode(PWMC_Handle_t *pHandle);

/* Enables the RL detection mode by calling the function in @p pHandle PWMC component. */
void PWMC_RLDetectionModeEnable(PWMC_Handle_t *pHandle);

/* Disables the RL detection mode by calling the function in @p pHandle PWMC component. */
void PWMC_RLDetectionModeDisable(PWMC_Handle_t *pHandle);

/* Sets the PWM duty cycle to apply in the RL Detection mode. */
uint16_t PWMC_RLDetectionModeSetDuty(PWMC_Handle_t *pHandle, uint16_t hDuty);

/* Turns on low sides switches and starts ADC triggerin. */
void PWMC_RLTurnOnLowSidesAndStart(PWMC_Handle_t *pHandle);

/* Used to clear variables in CPWMC. */
void PWMC_Clear(PWMC_Handle_t *pHandle);

/* Converts input currents components Iqd into estimated currents Ia, Ib and Ic. */
void PWMC_CalcPhaseCurrentsEst(PWMC_Handle_t *pHandle, qd_t Iqd, int16_t hElAngledpp);

/* Converts input voltage components @f$ V_{\alpha} @f$ and @f$ V_{\beta} @f$ into duty cycles
 * and feed them to the inverter with overmodulation function. */
uint16_t PWMC_SetPhaseVoltage_OVM(PWMC_Handle_t *pHandle, alphabeta_t Valfa_beta);

/**
  * @brief  Retrieves the satus of TurnOnLowSides action.
  *
  * @param  pHandle: Handler of the current instance of the PWMC component.
  * @retval bool State of TurnOnLowSides action:
  *         **true** if TurnOnLowSides action is active, **false** otherwise.
  */
static inline bool PWMC_GetTurnOnLowSidesAction(const PWMC_Handle_t *pHandle)
{
#ifdef NULL_PTR_CHECK_PWR_CUR_FDB
  return ((MC_NULL == pHandle) ? false : pHandle->TurnOnLowSidesAction);
#else
  return (pHandle->TurnOnLowSidesAction);
#endif
}

/**
  * @brief  Sets the aligned motor flag.
  *
  * @param  pHandle: Handler of the current instance of the PWMC component.
  * @param  flag: Value to be applied as an 8 bit unsigned integer.
  *				  1: motor is in aligned stage.
  *               2: motor is not in aligned stage.
  */
static inline void PWMC_SetAlignFlag(PWMC_Handle_t *pHandle, uint8_t flag)
{
#ifdef NULL_PTR_CHECK_PWR_CUR_FDB
  if (MC_NULL ==  pHandle)
  {
    /* Nothing to do */
  }
  else
  {
#endif
    pHandle->AlignFlag = flag;
#ifdef NULL_PTR_CHECK_PWR_CUR_FDB
  }
#endif
}

/**
  * @brief  Gets PWM status.
  *
  * @param  pHandle: Handler of the current instance of the PWMC component.
  * @retval bool State of PWM:
  *         **true** if PWM is active, **false** otherwise.
  */
static inline bool PWMC_GetPWMState(PWMC_Handle_t *pHandle)
{
#ifdef NULL_PTR_CHECK_PWR_CUR_FDB
  return ((MC_NULL == pHandle) ? false : pHandle->PWMState);
#else
  return (pHandle->PWMState);
#endif
}

#ifdef __cplusplus
}
#endif /* __cplusplus */

#endif /* PWMNCURRFDBK_H */
