#ifndef CAN_MOTOR_H
#define CAN_MOTOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/*
 * Classic CAN, 11-bit standard identifiers, 500 kbit/s (see MX_FDCAN1_Init).
 *
 * Command frame (host -> drive), ID CAN_CMD_ID:
 *   byte 0      opcode: 0x00 STOP, 0x01 START, 0x02 SET_SPEED, 0x03 ACK_FAULT,
 *                       0x04 SET_WHEEL_DIA, 0x05 SET_WHEEL_CIRC
 *   byte 1..2   int16  target speed [rpm], little endian          (SET_SPEED)
 *   byte 3..4   uint16 ramp duration [ms], little endian          (SET_SPEED, 0 = keep)
 *               uint16 wheel diameter [mm], little endian         (SET_WHEEL_DIA,
 *                       50..3200 mm, circumference = pi * diameter)
 *               uint16 wheel circumference [mm], little endian    (SET_WHEEL_CIRC,
 *                       100..10000 mm)
 *   byte 5..7   reserved, send 0
 *
 * Status frame (drive -> host), ID CAN_STATUS_ID, every CAN_STATUS_PERIOD_MS:
 *   byte 0..1   int16  ENCODER speed [rpm]          (PD0/PD1 quadrature, reduction shaft)
 *   byte 2..3   uint16 WheelSpeedR speed [rpm]      (PB12 pulse input, 0 when stopped)
 *   byte 4..5   int16  motor mechanical speed [rpm] (MCSDK estimate)
 *   byte 6      MCI state machine state (0 IDLE, 4 START, 6 RUN, 8 STOP, 10/11 FAULT)
 *   byte 7      flags: bit0 running, bit1 fault active, bit2 fault not acknowledged
 *
 * Fault frame (drive -> host), ID CAN_STATUS_FAULT_ID, every CAN_STATUS_PERIOD_MS:
 *   byte 0..1   uint16 current faults  (MC_OVER_VOLT, MC_UNDER_VOLT, ...)
 *   byte 2..3   uint16 faults occurred since the last fault event
 *
 * HALL speed frame (drive -> host), ID CAN_HALL_STATUS_ID, every CAN_STATUS_PERIOD_MS:
 *   byte 0..1   int16  HALL mechanical speed [rpm]  (TIM4 hall sensor, MCSDK estimate)
 *   byte 2..3   uint16 wheel speed [0.1 km/h]       (PB12 pulse input, 0 when stopped)
 *   byte 4      flags: bit0 HALL sensor reliable
 *   byte 5..7   reserved, 0
 *
 * Wheel / odometer frame (drive -> host), ID CAN_WHEEL_STATUS_ID, every CAN_STATUS_PERIOD_MS:
 *   byte 0..3   uint32 distance travelled [m], little endian (from PB12 pulses)
 *   byte 4..5   uint16 wheel circumference currently in use [mm], little endian
 *   byte 6      flags: bit0 wheel pulses active (speed non zero)
 *   byte 7      reserved, 0
 */

#define CAN_CMD_ID                0x100u
#define CAN_STATUS_ID             0x101u
#define CAN_STATUS_FAULT_ID       0x102u
#define CAN_HALL_STATUS_ID        0x103u
#define CAN_WHEEL_STATUS_ID       0x104u

#define CAN_CMD_OP_STOP           0x00u
#define CAN_CMD_OP_START          0x01u
#define CAN_CMD_OP_SET_SPEED      0x02u
#define CAN_CMD_OP_ACK_FAULT      0x03u
#define CAN_CMD_OP_SET_WHEEL_DIA  0x04u
#define CAN_CMD_OP_SET_WHEEL_CIRC 0x05u

#define CAN_STATUS_PERIOD_MS      100u
#define CAN_RAMP_DEFAULT_MS       1000u

void CanMotor_Init(void);
void CanMotor_Update1ms(void);
void CanMotor_MediumFrequencyTask(void);

#ifdef __cplusplus
}
#endif

#endif /* CAN_MOTOR_H */
