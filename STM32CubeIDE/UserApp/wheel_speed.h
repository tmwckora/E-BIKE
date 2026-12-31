#ifndef WHEEL_SPEED_H
#define WHEEL_SPEED_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

/* Pulses generated per wheel revolution (magnet / Hall sensor on the wheel). */
#define WHEEL_PULSES_PER_REV      1u

/* Default wheel circumference in mm, used until the host sets another value
   (see WheelSpeed_SetDiameterMm / WheelSpeed_SetCircumferenceMm). */
#define WHEEL_CIRC_MM             1900u

/* Accepted range for the wheel diameter and circumference settings [mm]. */
#define WHEEL_DIA_MIN_MM          50u
#define WHEEL_DIA_MAX_MM          3200u
#define WHEEL_CIRC_MIN_MM         100u
#define WHEEL_CIRC_MAX_MM         10000u

/* No edge for this long -> the wheel is reported as stopped. */
#define WHEEL_SPEED_TIMEOUT_MS    1000u

void     WheelSpeed_Init(void);
void     WheelSpeed_IrqHandler(void);
void     WheelSpeed_Update1ms(void);

/* Wheel size setting: diameter is converted to circumference with pi, both in
   mm. Return false when the value is out of range (setting is left unchanged). */
bool     WheelSpeed_SetDiameterMm(uint16_t dia_mm);
bool     WheelSpeed_SetCircumferenceMm(uint16_t circ_mm);
uint16_t WheelSpeed_GetCircumferenceMm(void);

uint16_t WheelSpeed_GetRpm(void);
uint16_t WheelSpeed_GetKmhX10(void);
uint32_t WheelSpeed_GetDistanceM(void);

#ifdef __cplusplus
}
#endif

#endif /* WHEEL_SPEED_H */
