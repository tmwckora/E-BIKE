#ifndef __SENSOR_H
#define __SENSOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "stm32g0xx_ll_i2c.h"

/* QMA6100P I2C Address (7-bit address aligned left) */
#define QMA6100P_I2C_ADDRESS        0x24

/* QMA6100P Registers */
#define QMA6100P_REG_CHIP_ID        0x00
#define QMA6100P_REG_X_AXIS_LSB     0x01
#define QMA6100P_REG_INT_STAT_0     0x0A
#define QMA6100P_REG_RANGE          0x0F
#define QMA6100P_REG_BW             0x10
#define QMA6100P_REG_POWER_MAN      0x11
#define QMA6100P_REG_INT_EN_0       0x16
#define QMA6100P_REG_INT_MAP_0      0x1A

/* I2C Transfer State Machine Enumeration */
typedef enum
{
    I2C_STATE_READY = 0,
    I2C_STATE_TX_REG,   /* Transmitting the target register address */
    I2C_STATE_RX_DATA,  /* Streaming back data bytes */
    I2C_STATE_COMPLETE, /* Entire transaction completed successfully */
    I2C_STATE_ERROR     /* An error occurred on the bus */
} I2C_TransferState_t;

/* I2C Run-time Control Structure */
typedef struct
{
    uint8_t             reg_addr;
    uint8_t             *p_buffer;
    uint8_t             data_len;
    uint8_t             curr_idx;
    volatile I2C_TransferState_t state;
} I2C_InterruptTransfer_t;

/* QMA6100P Data Structure */
typedef struct
{
    int16_t x_axis;
    int16_t y_axis;
    int16_t z_axis;
} QMA6100P_DataTypeDef;

/* Hardware Instance Macro */
#define QMA6100P_I2C_INSTANCE       I2C2
#define LL_I2C_ADDR_SLAVE_7BIT       7

/* ---- External Global Variables for Application Reference ---- */
extern QMA6100P_DataTypeDef     g_bike_accel;       /* Final acceleration values */
extern uint8_t                  g_async_raw_buf[6]; /* Global async raw buffer */
extern volatile I2C_InterruptTransfer_t g_i2c2_transfer; /* Async I2C state block */
/* ---- Function Prototypes ---- */
int32_t HX710_Read_LL(void);
uint8_t QMA6100P_Init_LL(void);
uint8_t QMA6100P_LL_ReadBurst_IT(uint8_t start_reg, uint8_t *buffer, uint8_t length);

/* ---- Unified Interrupt Handlers for stm32g0xx_it.c ---- */
void SENSOR_EXTI2_3_IRQHandler(void);
void SENSOR_I2C2_3_IRQHandler(void);

#ifdef __cplusplus
}
#endif

#endif /* __SENSOR_H */
