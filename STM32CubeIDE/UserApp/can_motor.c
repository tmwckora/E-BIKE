#include "main.h"
#include "fdcan.h"
#include "can_motor.h"
#include "mc_api.h"
#include "mc_config.h"
#include "drive_parameters.h"
#include "encoder.h"
#include "wheel_speed.h"
#include "power_save.h"

#define CAN_FRAME_LEN_MAX    8u

/* Command mailbox: written by the main loop (CAN RX poll), consumed by the
   medium frequency task running in the SysTick context. */
static volatile int16_t  s_target_rpm = (int16_t)DEFAULT_TARGET_SPEED_RPM;
static volatile uint16_t s_ramp_ms    = CAN_RAMP_DEFAULT_MS;
static volatile uint8_t  s_req_start  = 0u;
static volatile uint8_t  s_req_stop   = 0u;
static volatile uint8_t  s_req_ramp   = 0u;
static volatile uint8_t  s_req_ack    = 0u;

static uint16_t s_status_div = 0u;

static uint16_t CanMotor_GetU16(const uint8_t *p)
{
  return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static void CanMotor_PutU16(uint8_t *p, uint16_t v)
{
  p[0] = (uint8_t)(v & 0xFFu);
  p[1] = (uint8_t)(v >> 8);
}

static void CanMotor_PutU32(uint8_t *p, uint32_t v)
{
  p[0] = (uint8_t)(v & 0xFFu);
  p[1] = (uint8_t)((v >> 8) & 0xFFu);
  p[2] = (uint8_t)((v >> 16) & 0xFFu);
  p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static void CanMotor_HandleCmd(const uint8_t *data, uint8_t len)
{
  int16_t  rpm;
  uint16_t ramp;

  switch (data[0])
  {
    case CAN_CMD_OP_STOP:
      s_req_start = 0u;
      s_req_stop  = 1u;
      break;

    case CAN_CMD_OP_START:
      s_req_stop  = 0u;
      s_req_start = 1u;
      break;

    case CAN_CMD_OP_SET_SPEED:
      if (len < 3u)
      {
        break;
      }
      rpm = (int16_t)CanMotor_GetU16(&data[1]);
      /* Sensorless start-up cannot reverse the rotation. */
      if (rpm < 0)
      {
        rpm = 0;
      }
      if (rpm > (int16_t)MAX_APPLICATION_SPEED_RPM)
      {
        rpm = (int16_t)MAX_APPLICATION_SPEED_RPM;
      }
      s_target_rpm = rpm;
      if (len >= 5u)
      {
        ramp = CanMotor_GetU16(&data[3]);
        if (ramp != 0u)
        {
          s_ramp_ms = ramp;
        }
      }
      s_req_ramp = 1u;
      break;

    case CAN_CMD_OP_ACK_FAULT:
      s_req_ack = 1u;
      break;

    case CAN_CMD_OP_SET_WHEEL_DIA:
      if (len >= 3u)
      {
        (void)WheelSpeed_SetDiameterMm(CanMotor_GetU16(&data[1]));
      }
      break;

    case CAN_CMD_OP_SET_WHEEL_CIRC:
      if (len >= 3u)
      {
        (void)WheelSpeed_SetCircumferenceMm(CanMotor_GetU16(&data[1]));
      }
      break;

    default:
      break;
  }
}

static void CanMotor_PollRx(void)
{
  FDCAN_RxHeaderTypeDef header;
  uint8_t data[CAN_FRAME_LEN_MAX];
  uint8_t len;

  while (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO0) > 0u)
  {
    if (HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO0, &header, data) != HAL_OK)
    {
      break;
    }

    if ((header.IdType == FDCAN_STANDARD_ID) &&
        (header.Identifier == CAN_CMD_ID) &&
        (header.RxFrameType == FDCAN_DATA_FRAME))
    {
      len = (header.DataLength <= CAN_FRAME_LEN_MAX) ? (uint8_t)header.DataLength
                                                     : (uint8_t)CAN_FRAME_LEN_MAX;
      if (len >= 1u)
      {
        CanMotor_HandleCmd(data, len);
      }
    }
  }
}

static void CanMotor_Send(uint32_t id, const uint8_t *data, uint32_t dlc)
{
  FDCAN_TxHeaderTypeDef header;

  if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) == 0u)
  {
    return; /* no free Tx element: drop this periodic frame */
  }

  header.Identifier          = id;
  header.IdType              = FDCAN_STANDARD_ID;
  header.TxFrameType         = FDCAN_DATA_FRAME;
  header.DataLength          = dlc;
  header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  header.BitRateSwitch       = FDCAN_BRS_OFF;
  header.FDFormat            = FDCAN_CLASSIC_CAN;
  header.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
  header.MessageMarker       = 0u;

  (void)HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &header, data);
}

static void CanMotor_SendStatus(void)
{
  uint8_t  data[CAN_FRAME_LEN_MAX];
  int16_t  enc_rpm = Encoder_GetSpeedRpm();
  uint16_t whl_rpm = WheelSpeed_GetRpm();
  int16_t  mec_rpm = SPEED_UNIT_2_RPM(MC_GetMecSpeedAverageMotor1());
  uint8_t  state   = (uint8_t)MC_GetSTMStateMotor1();
  uint16_t faults  = MC_GetCurrentFaultsMotor1();
  uint8_t  flags   = 0u;

  if (state == (uint8_t)RUN)
  {
    flags |= 0x01u;
  }
  if (faults != 0u)
  {
    flags |= 0x02u;
  }
  if (state == (uint8_t)FAULT_OVER)
  {
    flags |= 0x04u;
  }

  CanMotor_PutU16(&data[0], (uint16_t)enc_rpm);
  CanMotor_PutU16(&data[2], whl_rpm);
  CanMotor_PutU16(&data[4], (uint16_t)mec_rpm);
  data[6] = state;
  data[7] = flags;

  CanMotor_Send(CAN_STATUS_ID, data, FDCAN_DLC_BYTES_8);
}

static void CanMotor_SendFaults(void)
{
  uint8_t data[4];

  CanMotor_PutU16(&data[0], MC_GetCurrentFaultsMotor1());
  CanMotor_PutU16(&data[2], MC_GetOccurredFaultsMotor1());

  CanMotor_Send(CAN_STATUS_FAULT_ID, data, FDCAN_DLC_BYTES_4);
}

static void CanMotor_SendHallStatus(void)
{
  uint8_t data[CAN_FRAME_LEN_MAX];
  int16_t hall_rpm = SPEED_UNIT_2_RPM(HALL_M1._Super.hAvrMecSpeedUnit);
  uint8_t flags    = 0u;

  if (HALL_M1.SensorIsReliable)
  {
    flags |= 0x01u;
  }

  CanMotor_PutU16(&data[0], (uint16_t)hall_rpm);
  CanMotor_PutU16(&data[2], WheelSpeed_GetKmhX10());
  data[4] = flags;
  data[5] = 0u;
  data[6] = 0u;
  data[7] = 0u;

  CanMotor_Send(CAN_HALL_STATUS_ID, data, FDCAN_DLC_BYTES_8);
}

static void CanMotor_SendWheelStatus(void)
{
  uint8_t data[CAN_FRAME_LEN_MAX];
  uint8_t flags = 0u;

  if (WheelSpeed_GetRpm() != 0u)
  {
    flags |= 0x01u;
  }

  CanMotor_PutU32(&data[0], WheelSpeed_GetDistanceM());
  CanMotor_PutU16(&data[4], WheelSpeed_GetCircumferenceMm());
  data[6] = flags;
  data[7] = 0u;

  CanMotor_Send(CAN_WHEEL_STATUS_ID, data, FDCAN_DLC_BYTES_8);
}

void CanMotor_Init(void)
{
  FDCAN_FilterTypeDef filter = {0};

  filter.IdType       = FDCAN_STANDARD_ID;
  filter.FilterIndex  = 0u;
  filter.FilterType   = FDCAN_FILTER_MASK;
  filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
  filter.FilterID1    = CAN_CMD_ID;
  filter.FilterID2    = 0x7FFu;
  (void)HAL_FDCAN_ConfigFilter(&hfdcan1, &filter);

  (void)HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT,
                                     FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE);

  (void)HAL_FDCAN_Start(&hfdcan1);
}

/* Runs in the main loop, once per millisecond. */
void CanMotor_Update1ms(void)
{
  CanMotor_PollRx();

  s_status_div++;
  if (s_status_div >= CAN_STATUS_PERIOD_MS)
  {
    s_status_div = 0u;
    CanMotor_SendStatus();
    CanMotor_SendFaults();
    CanMotor_SendHallStatus();
    CanMotor_SendWheelStatus();
  }
}

/* Runs in the motor control medium frequency task (1 kHz, SysTick context) so
   that the MCI commands are issued from the same execution context as the
   state machine. */
void CanMotor_MediumFrequencyTask(void)
{
  int16_t speed_unit;

  if (s_req_ack != 0u)
  {
    s_req_ack = 0u;
    (void)MC_AcknowledgeFaultMotor1();
  }

  if (s_req_stop != 0u)
  {
    s_req_stop = 0u;
    (void)MC_StopMotor1();
  }

  /* While the current-sense front-end (VSEN) is powered down, or right after
     waking up, the phase offsets are not valid yet: keep the start / ramp
     requests pending instead of handing them to the MCI. */
  if (PowerSave_IsMotorAllowed() == false)
  {
    return;
  }

  /* Program the speed ramp before starting, MC_StartMotor1() expects a valid
     speed reference. A new set-point while running is applied immediately. */
  if ((s_req_ramp != 0u) || (s_req_start != 0u))
  {
    s_req_ramp = 0u;
    speed_unit = RPM_2_SPEED_UNIT(s_target_rpm);
    MC_ProgramSpeedRampMotor1(speed_unit, s_ramp_ms);
  }

  if (s_req_start != 0u)
  {
    s_req_start = 0u;
    (void)MC_StartMotor1();
  }
}
