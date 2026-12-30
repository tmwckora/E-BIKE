#include "sensor.h"

/* Instantiation of global tracking structures */
QMA6100P_DataTypeDef     g_bike_accel = {0};
uint8_t                  g_async_raw_buf[6] = {0}; /* 修正：定義為 6 位元組緩衝區陣列 */
volatile I2C_InterruptTransfer_t g_i2c2_transfer = {I2C_STATE_READY};

static void HX710_Delay_us(uint32_t us)
{
    uint32_t count = us * 11;
    while (count--) { __NOP(); }
}

/* ==================================================================== */
/* =================== HX710C PURE LL DRIVER ========================== */
/* ==================================================================== */
int32_t HX710_Read_LL(void)
{
    uint32_t timeout = 0;
    int32_t adc_value = 0;
    while (LL_GPIO_IsInputPinSet(GPIOC, LL_GPIO_PIN_6) == 1)
    {
        timeout++;
        if (timeout > 60000) return 0;
        HX710_Delay_us(1);
    }
    for (uint8_t i = 0; i < 24; i++)
    {
        LL_GPIO_SetOutputPin(GPIOC, LL_GPIO_PIN_7);
        HX710_Delay_us(1);
        adc_value <<= 1;
        LL_GPIO_ResetOutputPin(GPIOC, LL_GPIO_PIN_7);
        HX710_Delay_us(1);
        if (LL_GPIO_IsInputPinSet(GPIOC, LL_GPIO_PIN_6) == 1) adc_value++;
    }
    LL_GPIO_SetOutputPin(GPIOC, LL_GPIO_PIN_7);
    HX710_Delay_us(1);
    LL_GPIO_ResetOutputPin(GPIOC, LL_GPIO_PIN_7);
    HX710_Delay_us(1);
    if (adc_value & 0x00800000) adc_value |= 0xFF000000;
    return adc_value;
}

/* ==================================================================== */
/* =================== QMA6100P ASYNC IT DRIVER ======================= */
/* ==================================================================== */

static uint8_t QMA6100P_LL_WriteReg_Polling(uint8_t reg, uint8_t data)
{
    uint32_t timeout = 50000;

    /* 修正：完全對齊官方標頭檔暫存器定義，長度巨集使用 LL_I2C_ADDRSLAVE_7BIT */
    LL_I2C_HandleTransfer(QMA6100P_I2C_INSTANCE, QMA6100P_I2C_ADDRESS, LL_I2C_ADDRSLAVE_7BIT, 2, LL_I2C_MODE_AUTOEND, LL_I2C_GENERATE_START_WRITE);

    while(!LL_I2C_IsActiveFlag_TXIS(QMA6100P_I2C_INSTANCE)) { if(--timeout == 0) return 0; }
    LL_I2C_TransmitData8(QMA6100P_I2C_INSTANCE, reg);

    while(!LL_I2C_IsActiveFlag_TXIS(QMA6100P_I2C_INSTANCE)) { if(--timeout == 0) return 0; }
    LL_I2C_TransmitData8(QMA6100P_I2C_INSTANCE, data);

    while(!LL_I2C_IsActiveFlag_STOP(QMA6100P_I2C_INSTANCE)) {}
    LL_I2C_ClearFlag_STOP(QMA6100P_I2C_INSTANCE);
    return 1;
}

uint8_t QMA6100P_Init_LL(void)
{
    QMA6100P_LL_WriteReg_Polling(QMA6100P_REG_RANGE, 0x02);
    QMA6100P_LL_WriteReg_Polling(QMA6100P_REG_BW, 0x02);
    QMA6100P_LL_WriteReg_Polling(QMA6100P_REG_POWER_MAN, 0x80);
    QMA6100P_LL_WriteReg_Polling(QMA6100P_REG_INT_EN_0, 0x01);
    QMA6100P_LL_WriteReg_Polling(QMA6100P_REG_INT_MAP_0, 0x01);
    return 1;
}

uint8_t QMA6100P_LL_ReadBurst_IT(uint8_t start_reg, uint8_t *buffer, uint8_t length)
{
    if (g_i2c2_transfer.state == I2C_STATE_TX_REG || g_i2c2_transfer.state == I2C_STATE_RX_DATA) return 0;

    g_i2c2_transfer.reg_addr = start_reg;
    g_i2c2_transfer.p_buffer = buffer;
    g_i2c2_transfer.data_len = length;
    g_i2c2_transfer.curr_idx = 0;
    g_i2c2_transfer.state    = I2C_STATE_TX_REG;

    /* 修正：使用 LL_I2C_ADDRSLAVE_7BIT 啟動寫入暫存器目標位址流程 */
    LL_I2C_HandleTransfer(QMA6100P_I2C_INSTANCE, QMA6100P_I2C_ADDRESS, LL_I2C_ADDRSLAVE_7BIT, 1, LL_I2C_MODE_SOFTEND, LL_I2C_GENERATE_START_WRITE);

    LL_I2C_ClearFlag_NACK(QMA6100P_I2C_INSTANCE);
    LL_I2C_ClearFlag_STOP(QMA6100P_I2C_INSTANCE);

    LL_I2C_EnableIT_TX(QMA6100P_I2C_INSTANCE);
    LL_I2C_EnableIT_RX(QMA6100P_I2C_INSTANCE);
    LL_I2C_EnableIT_TC(QMA6100P_I2C_INSTANCE);
    LL_I2C_EnableIT_NACK(QMA6100P_I2C_INSTANCE);
    LL_I2C_EnableIT_ERR(QMA6100P_I2C_INSTANCE);

    return 1;
}

/* ==================================================================== */
/* ================= UNIFIED INTERRUPT HANDLERS ======================= */
/* ==================================================================== */

void SENSOR_EXTI2_3_IRQHandler(void)
{
    if (LL_EXTI_IsActiveRisingFlag_0_31(LL_EXTI_LINE_2) != RESET)
    {
        LL_EXTI_ClearRisingFlag_0_31(LL_EXTI_LINE_2);

        /* 啟動全中斷傳輸讀取加速計數據 6 個位元組 */
        QMA6100P_LL_ReadBurst_IT(QMA6100P_REG_X_AXIS_LSB, g_async_raw_buf, 6);
    }
}

void SENSOR_I2C2_3_IRQHandler(void)
{
    /* 1. 總線故障安全攔截 */
    if (LL_I2C_IsActiveFlag_NACK(QMA6100P_I2C_INSTANCE) ||
        LL_I2C_IsActiveFlag_BERR(QMA6100P_I2C_INSTANCE) ||
        LL_I2C_IsActiveFlag_ARLO(QMA6100P_I2C_INSTANCE))
    {
        LL_I2C_ClearFlag_NACK(QMA6100P_I2C_INSTANCE);
        LL_I2C_ClearFlag_BERR(QMA6100P_I2C_INSTANCE);
        LL_I2C_ClearFlag_ARLO(QMA6100P_I2C_INSTANCE);
        g_i2c2_transfer.state = I2C_STATE_ERROR;
        goto disable_interrupts;
    }

    /* 2. TXIS 階段：將目標暫存器位址送入傳輸暫存器 */
    if (LL_I2C_IsEnabledIT_TX(QMA6100P_I2C_INSTANCE) && LL_I2C_IsActiveFlag_TXIS(QMA6100P_I2C_INSTANCE))
    {
        if (g_i2c2_transfer.state == I2C_STATE_TX_REG)
        {
            LL_I2C_TransmitData8(QMA6100P_I2C_INSTANCE, g_i2c2_transfer.reg_addr);
            LL_I2C_DisableIT_TX(QMA6100P_I2C_INSTANCE);
        }
    }

    /* 3. TC 階段：發送位址完成。修正：使用 LL_I2C_ADDRSLAVE_7BIT 發出 Repeated START 切換為讀取模式 */
    if (LL_I2C_IsEnabledIT_TC(QMA6100P_I2C_INSTANCE) && LL_I2C_IsActiveFlag_TC(QMA6100P_I2C_INSTANCE))
    {
        if (g_i2c2_transfer.state == I2C_STATE_TX_REG)
        {
            g_i2c2_transfer.state = I2C_STATE_RX_DATA;

            LL_I2C_HandleTransfer(QMA6100P_I2C_INSTANCE, QMA6100P_I2C_ADDRESS, LL_I2C_ADDRSLAVE_7BIT,
                                  g_i2c2_transfer.data_len, LL_I2C_MODE_AUTOEND, LL_I2C_GENERATE_START_READ);
        }
    }

    /* 4. RXNE 階段：從讀取暫存器連續將數據移出至緩衝區 */
    if (LL_I2C_IsEnabledIT_RX(QMA6100P_I2C_INSTANCE) && LL_I2C_IsActiveFlag_RXNE(QMA6100P_I2C_INSTANCE))
    {
        if (g_i2c2_transfer.state == I2C_STATE_RX_DATA)
        {
            g_i2c2_transfer.p_buffer[g_i2c2_transfer.curr_idx++] = LL_I2C_ReceiveData8(QMA6100P_I2C_INSTANCE);
        }
    }

    /* 5. STOP 階段：AUTOEND 所觸發的硬體停止訊號偵測 */
    if (LL_I2C_IsActiveFlag_STOP(QMA6100P_I2C_INSTANCE))
    {
        LL_I2C_ClearFlag_STOP(QMA6100P_I2C_INSTANCE);

        if (g_i2c2_transfer.state == I2C_STATE_RX_DATA && g_i2c2_transfer.curr_idx == g_i2c2_transfer.data_len)
        {
            g_i2c2_transfer.state = I2C_STATE_COMPLETE;

            /* 在中斷背景精準組合出 16-bit 原始有符號補碼數據 */
            g_bike_accel.x_axis = (int16_t)((g_async_raw_buf[1] << 8) | g_async_raw_buf[0]);
            g_bike_accel.y_axis = (int16_t)((g_async_raw_buf[3] << 8) | g_async_raw_buf[2]);
            g_bike_accel.z_axis = (int16_t)((g_async_raw_buf[5] << 8) | g_async_raw_buf[4]);
        }
        else
        {
            g_i2c2_transfer.state = I2C_STATE_ERROR;
        }
        goto disable_interrupts;
    }
    return;

disable_interrupts:
    LL_I2C_DisableIT_TX(QMA6100P_I2C_INSTANCE);
    LL_I2C_DisableIT_RX(QMA6100P_I2C_INSTANCE);
    LL_I2C_DisableIT_TC(QMA6100P_I2C_INSTANCE);
    LL_I2C_DisableIT_NACK(QMA6100P_I2C_INSTANCE);
    LL_I2C_DisableIT_ERR(QMA6100P_I2C_INSTANCE);
    g_i2c2_transfer.state = I2C_STATE_READY;
}
