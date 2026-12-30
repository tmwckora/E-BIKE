#ifndef ENCODER_H
#define ENCODER_H

#include <stdint.h>

/* Slots on the aperture disc of the reduction (output) shaft. */
#define ENCODER_SLOTS_PER_REV     24u
#define ENCODER_COUNTS_PER_REV    (ENCODER_SLOTS_PER_REV * 4u)

/* Wheel circumference in mm (set to the real tyre). */
#define ENCODER_WHEEL_CIRC_MM     1900u

/* Use -1 if the reported speed is negative while rolling forward. */
#define ENCODER_DIR_SIGN          (+1)

void     Encoder_Init(void);
void     Encoder_IrqHandler(void);
void     Encoder_Update1ms(void);

int32_t  Encoder_GetCount(void);
int8_t   Encoder_GetDir(void);
int16_t  Encoder_GetSpeedRpm(void);
int16_t  Encoder_GetSpeedKmhX10(void);

#endif /* ENCODER_H */
