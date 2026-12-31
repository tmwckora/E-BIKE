#ifndef __SENSOR_H
#define __SENSOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "stm32g0xx_ll_i2c.h"

/* QMA6100P I2C Address (7-bit address aligned left) */
#define QMA6100P_I2C_ADDRESS        0x24
#define QMA6100P_CHIP_ID_VALUE      0x90

/* QMA6100P Registers (QMA6100P Preliminary Datasheet Rev A1, Table 14) */
#define QMA6100P_REG_CHIP_ID        0x00
#define QMA6100P_REG_X_AXIS_LSB     0x01
#define QMA6100P_REG_INT_ST0        0x09
#define QMA6100P_REG_INT_ST1        0x0A
#define QMA6100P_REG_INT_ST2        0x0B
#define QMA6100P_REG_RANGE          0x0F
#define QMA6100P_REG_BW             0x10
#define QMA6100P_REG_POWER_MAN      0x11
#define QMA6100P_REG_INT_EN_0       0x16
#define QMA6100P_REG_INT_EN_1       0x17
#define QMA6100P_REG_INT_EN_2       0x18
#define QMA6100P_REG_INT_MAP_1      0x1A
#define QMA6100P_REG_INT_PIN_CFG    0x20
#define QMA6100P_REG_INT_CFG        0x21
#define QMA6100P_REG_MOT_CONF0      0x2C
#define QMA6100P_REG_NO_MOT_TH      0x2D
#define QMA6100P_REG_ANY_MOT_TH     0x2E
#define QMA6100P_REG_MOT_CONF3      0x2F
#define QMA6100P_REG_RST_MOT        0x30
#define QMA6100P_REG_SOFT_RESET     0x36
#define QMA6100P_SOFT_RESET_CMD     0xB6

/* 0x09 INT_ST0 */
#define QMA6100P_INT_ST0_NO_MOT        (1u << 7)
#define QMA6100P_INT_ST0_STEP_FLAG     (1u << 6)
#define QMA6100P_INT_ST0_ANY_MOT_SIGN  (1u << 5)
#define QMA6100P_INT_ST0_ANY_MOT_Z     (1u << 2)
#define QMA6100P_INT_ST0_ANY_MOT_Y     (1u << 1)
#define QMA6100P_INT_ST0_ANY_MOT_X     (1u << 0)
#define QMA6100P_INT_ST0_ANY_MOT_MASK  (0x07u)

/* 0x18 INT_EN2 : NO_MOT_EN_Z/Y/X (bit7..5) + ANY_MOT_EN_Z/Y/X (bit4..2) */
#define QMA6100P_INT_EN2_ALL_MOTION    (0xFCu)

/* 0x1A INT1_MAP1 */
#define QMA6100P_INT1_MAP_NO_MOT       (1u << 7)
#define QMA6100P_INT1_MAP_ANY_MOT      (1u << 0)

/* 0x20 INTPIN_CONF : INT1 push-pull, active high (與 EXTI2 上升緣一致) */
#define QMA6100P_INTPIN_PUSH_PULL_HIGH (0x05u)

/* 0x21 INT_CFG */
#define QMA6100P_INT_CFG_RD_CLR        (1u << 7)  /* 讀取 INT_ST 後清除中斷 */
#define QMA6100P_INT_CFG_LATCH         (1u << 0)  /* 鎖存，直到被讀取才釋放腳位 */

/* 0x11 PM : MODE_BIT=1 (active) + MCLK_SEL=4 (51.2 kHz) */
#define QMA6100P_PM_ACTIVE             (1u << 7)
#define QMA6100P_PM_MCLK_51K2          (0x04u)

/* 0x0F RANGE / 0x10 BW (ODR = BW<4:0>) */
#define QMA6100P_RANGE_4G              (0x02u)
#define QMA6100P_ODR_50HZ              (0x05u)

/* 0x2C MOT_CONF0 : NO_MOT_DUR<5:0> = 4 -> (4+1)*1s = 5 s ;
                    ANY_MOT_DUR<1:0> = 0 -> 1 個取樣 */
#define QMA6100P_MOT_CONF0_VALUE       (0x10u)

/* 0x2D / 0x2E : TH = value * 16 * LSB，LSB = 488 ug @ +/-4 g -> 4 = 31 mg */
#define QMA6100P_NO_MOT_TH_VALUE       (0x04u)
#define QMA6100P_ANY_MOT_TH_VALUE      (0x04u)

/* 連續讀取 0x01..0x0B：X/Y/Z + STEP_CNT + INT_ST0..INT_ST2 */
#define QMA6100P_BURST_LEN             (11u)
#define QMA6100P_BURST_INT_ST0_INDEX   (8u)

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
extern QMA6100P_DataTypeDef     g_bike_accel;                       /* Final acceleration values */
extern uint8_t                  g_async_raw_buf[QMA6100P_BURST_LEN]; /* Global async raw buffer */
extern volatile I2C_InterruptTransfer_t g_i2c2_transfer;             /* Async I2C state block */
extern volatile uint8_t         g_accel_int_st0;      /* 最近一次讀到的 INT_ST0 */
extern volatile uint8_t         g_accel_int_valid;    /* 1 = 有尚未消化的 INT_ST0 */
extern volatile uint8_t         g_accel_irq_pending;  /* 1 = EXTI2 已觸發但尚未讀取狀態 */

/* ---- Function Prototypes ---- */
int32_t HX710_Read_LL(void);
void    Sensor_I2C2_Init(void);
uint8_t QMA6100P_Init_LL(void);
uint8_t QMA6100P_LL_ReadReg_Polling(uint8_t reg, uint8_t *pValue);
uint8_t QMA6100P_LL_ReadBurst_IT(uint8_t start_reg, uint8_t *buffer, uint8_t length);

/* ---- Unified Interrupt Handlers for stm32g0xx_it.c ---- */
void SENSOR_EXTI2_3_IRQHandler(void);
void SENSOR_I2C2_3_IRQHandler(void);

#ifdef __cplusplus
}
#endif

#endif /* __SENSOR_H */
