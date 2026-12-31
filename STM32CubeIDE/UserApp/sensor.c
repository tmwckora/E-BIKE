#include "sensor.h"

/* Instantiation of global tracking structures */
QMA6100P_DataTypeDef     g_bike_accel = {0};
uint8_t                  g_async_raw_buf[QMA6100P_BURST_LEN] = {0};
volatile I2C_InterruptTransfer_t g_i2c2_transfer = {I2C_STATE_READY};
volatile uint8_t         g_accel_int_st0     = 0u;
volatile uint8_t         g_accel_int_valid   = 0u;
volatile uint8_t         g_accel_irq_pending = 0u;

static void HX710_Delay_us(uint32_t us)
{
    uint32_t count = us * 11;
    while (count--) { __NOP(); }
}

static void Sensor_Delay_ms(uint32_t ms)
{
    /* 僅用於初始化階段的粗略延遲（以 SystemCoreClock 為基準） */
    uint32_t count = ms * (SystemCoreClock / 4000u);
    while (count-- != 0u) { __NOP(); }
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

/* I2C2 初始化：100 kHz @ PCLK1 = 64 MHz（PA6=SDA、PA7=SCL 已由 MX_GPIO_Init 設為 AF8） */
void Sensor_I2C2_Init(void)
{
    /* I2C2 核心時脈使用 PCLK1（RCC_CCIPR.I2C2SEL 的預設值） */
    LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_I2C2);

    /* TIMINGR 必須在 PE = 0 時設定 */
    LL_I2C_Disable(QMA6100P_I2C_INSTANCE);

    /* PRESC=3 (62.5 ns)、SCLDEL=4、SDADEL=2、SCLH=79、SCLL=79 -> 100 kHz standard mode */
    LL_I2C_SetTiming(QMA6100P_I2C_INSTANCE, 0x30424F4FUL);

    LL_I2C_EnableAnalogFilter(QMA6100P_I2C_INSTANCE);
    LL_I2C_SetDigitalFilter(QMA6100P_I2C_INSTANCE, 0u);
    LL_I2C_EnableClockStretching(QMA6100P_I2C_INSTANCE);

    LL_I2C_Enable(QMA6100P_I2C_INSTANCE);

    NVIC_SetPriority(I2C2_3_IRQn, 2);
    NVIC_EnableIRQ(I2C2_3_IRQn);
}

static uint8_t QMA6100P_LL_WriteReg_Polling(uint8_t reg, uint8_t data)
{
    uint32_t timeout;

    /* 清除上一次傳輸可能殘留的旗標 */
    LL_I2C_ClearFlag_NACK(QMA6100P_I2C_INSTANCE);
    LL_I2C_ClearFlag_STOP(QMA6100P_I2C_INSTANCE);

    LL_I2C_HandleTransfer(QMA6100P_I2C_INSTANCE, QMA6100P_I2C_ADDRESS, LL_I2C_ADDRSLAVE_7BIT,
                          2u, LL_I2C_MODE_AUTOEND, LL_I2C_GENERATE_START_WRITE);

    timeout = 50000u;
    while (!LL_I2C_IsActiveFlag_TXIS(QMA6100P_I2C_INSTANCE))
    {
        if ((LL_I2C_IsActiveFlag_NACK(QMA6100P_I2C_INSTANCE) != 0u) || (--timeout == 0u))
        {
            LL_I2C_ClearFlag_NACK(QMA6100P_I2C_INSTANCE);
            return 0u;
        }
    }
    LL_I2C_TransmitData8(QMA6100P_I2C_INSTANCE, reg);

    timeout = 50000u;
    while (!LL_I2C_IsActiveFlag_TXIS(QMA6100P_I2C_INSTANCE))
    {
        if ((LL_I2C_IsActiveFlag_NACK(QMA6100P_I2C_INSTANCE) != 0u) || (--timeout == 0u))
        {
            LL_I2C_ClearFlag_NACK(QMA6100P_I2C_INSTANCE);
            return 0u;
        }
    }
    LL_I2C_TransmitData8(QMA6100P_I2C_INSTANCE, data);

    timeout = 50000u;
    while (!LL_I2C_IsActiveFlag_STOP(QMA6100P_I2C_INSTANCE))
    {
        if (--timeout == 0u)
        {
            return 0u;
        }
    }
    LL_I2C_ClearFlag_STOP(QMA6100P_I2C_INSTANCE);
    return 1u;
}

/* 阻塞式讀取單一暫存器（用於初始化驗證與入睡前清除中斷鎖存） */
uint8_t QMA6100P_LL_ReadReg_Polling(uint8_t reg, uint8_t *pValue)
{
    uint32_t timeout;

    if (pValue == 0) { return 0u; }

    LL_I2C_ClearFlag_NACK(QMA6100P_I2C_INSTANCE);
    LL_I2C_ClearFlag_STOP(QMA6100P_I2C_INSTANCE);

    /* 1. 寫入目標暫存器位址（SOFTEND，之後以 Repeated START 轉為讀取） */
    LL_I2C_HandleTransfer(QMA6100P_I2C_INSTANCE, QMA6100P_I2C_ADDRESS, LL_I2C_ADDRSLAVE_7BIT,
                          1u, LL_I2C_MODE_SOFTEND, LL_I2C_GENERATE_START_WRITE);

    timeout = 50000u;
    while (!LL_I2C_IsActiveFlag_TXIS(QMA6100P_I2C_INSTANCE))
    {
        if ((LL_I2C_IsActiveFlag_NACK(QMA6100P_I2C_INSTANCE) != 0u) || (--timeout == 0u))
        {
            LL_I2C_ClearFlag_NACK(QMA6100P_I2C_INSTANCE);
            return 0u;
        }
    }
    LL_I2C_TransmitData8(QMA6100P_I2C_INSTANCE, reg);

    timeout = 50000u;
    while (!LL_I2C_IsActiveFlag_TC(QMA6100P_I2C_INSTANCE))
    {
        if ((LL_I2C_IsActiveFlag_NACK(QMA6100P_I2C_INSTANCE) != 0u) || (--timeout == 0u))
        {
            LL_I2C_ClearFlag_NACK(QMA6100P_I2C_INSTANCE);
            return 0u;
        }
    }

    /* 2. Repeated START + 讀取 1 個位元組 */
    LL_I2C_HandleTransfer(QMA6100P_I2C_INSTANCE, QMA6100P_I2C_ADDRESS, LL_I2C_ADDRSLAVE_7BIT,
                          1u, LL_I2C_MODE_AUTOEND, LL_I2C_GENERATE_START_READ);

    timeout = 50000u;
    while (!LL_I2C_IsActiveFlag_RXNE(QMA6100P_I2C_INSTANCE))
    {
        if ((LL_I2C_IsActiveFlag_NACK(QMA6100P_I2C_INSTANCE) != 0u) || (--timeout == 0u))
        {
            LL_I2C_ClearFlag_NACK(QMA6100P_I2C_INSTANCE);
            return 0u;
        }
    }
    *pValue = LL_I2C_ReceiveData8(QMA6100P_I2C_INSTANCE);

    timeout = 50000u;
    while (!LL_I2C_IsActiveFlag_STOP(QMA6100P_I2C_INSTANCE))
    {
        if (--timeout == 0u)
        {
            return 0u;
        }
    }
    LL_I2C_ClearFlag_STOP(QMA6100P_I2C_INSTANCE);
    return 1u;
}

/* 配置 QMA6100P 的 any-motion / no-motion 中斷。
   回傳值：1 = 成功，0 = 裝置不存在或設定回讀失敗 */
uint8_t QMA6100P_Init_LL(void)
{
    uint8_t value   = 0u;
    uint8_t rst_mot = 0x3Fu;

    /* 1. 確認裝置存在 */
    if (QMA6100P_LL_ReadReg_Polling(QMA6100P_REG_CHIP_ID, &value) == 0u) { return 0u; }
    if (value != QMA6100P_CHIP_ID_VALUE) { return 0u; }

    /* 2. 軟體重置，讓所有暫存器回到預設值 */
    (void)QMA6100P_LL_WriteReg_Polling(QMA6100P_REG_SOFT_RESET, QMA6100P_SOFT_RESET_CMD);
    Sensor_Delay_ms(10u);

    /* 3. 量測範圍 ±4 g、ODR 50 Hz、MCLK 51.2 kHz、active mode */
    (void)QMA6100P_LL_WriteReg_Polling(QMA6100P_REG_RANGE, QMA6100P_RANGE_4G);
    (void)QMA6100P_LL_WriteReg_Polling(QMA6100P_REG_BW, QMA6100P_ODR_50HZ);
    (void)QMA6100P_LL_WriteReg_Polling(QMA6100P_REG_POWER_MAN,
                                       (uint8_t)(QMA6100P_PM_ACTIVE | QMA6100P_PM_MCLK_51K2));

    /* 4. 中斷腳：推挽、高電位有效（與 EXTI2 上升緣一致） */
    (void)QMA6100P_LL_WriteReg_Polling(QMA6100P_REG_INT_PIN_CFG, QMA6100P_INTPIN_PUSH_PULL_HIGH);

    /* 5. 中斷鎖存 + 讀取 INT_ST 後清除（避免在 STOP 模式下漏掉喚醒事件） */
    (void)QMA6100P_LL_WriteReg_Polling(QMA6100P_REG_INT_CFG,
                                       (uint8_t)(QMA6100P_INT_CFG_RD_CLR | QMA6100P_INT_CFG_LATCH));

    /* 6. 運動偵測參數：NO_MOT 持續 5 s、ANY_MOT 1 個取樣、門檻約 31 mg */
    (void)QMA6100P_LL_WriteReg_Polling(QMA6100P_REG_MOT_CONF0, QMA6100P_MOT_CONF0_VALUE);
    (void)QMA6100P_LL_WriteReg_Polling(QMA6100P_REG_NO_MOT_TH, QMA6100P_NO_MOT_TH_VALUE);
    (void)QMA6100P_LL_WriteReg_Polling(QMA6100P_REG_ANY_MOT_TH, QMA6100P_ANY_MOT_TH_VALUE);
    /* ANY_MOT_IN_SEL = 0（以斜率判斷）、SIG_MOT_SEL = 0（any motion） */
    (void)QMA6100P_LL_WriteReg_Polling(QMA6100P_REG_MOT_CONF3, 0x00u);

    /* 7. 致能三軸 any-motion / no-motion 偵測，但只把 ANY_MOT 映射到 INT1。
          NO_MOT 僅以輪詢讀取，避免靜止時 INT1 持續為高而造成中斷風暴。 */
    (void)QMA6100P_LL_WriteReg_Polling(QMA6100P_REG_INT_EN_2, QMA6100P_INT_EN2_ALL_MOTION);
    (void)QMA6100P_LL_WriteReg_Polling(QMA6100P_REG_INT_MAP_1, QMA6100P_INT1_MAP_ANY_MOT);

    /* 8. 重新啟動運動偵測狀態機（*_RST_N 為低準位致能，預設值 0x3F） */
    if (QMA6100P_LL_ReadReg_Polling(QMA6100P_REG_RST_MOT, &rst_mot) != 0u)
    {
        (void)QMA6100P_LL_WriteReg_Polling(QMA6100P_REG_RST_MOT,
                                           (uint8_t)(rst_mot & (uint8_t)~0x07u));
        (void)QMA6100P_LL_WriteReg_Polling(QMA6100P_REG_RST_MOT, rst_mot);
    }

    /* 9. 清除殘留的中斷鎖存，確保 INT1 一開始為低電位 */
    (void)QMA6100P_LL_ReadReg_Polling(QMA6100P_REG_INT_ST0, &value);
    g_accel_int_st0 = value;
    (void)QMA6100P_LL_ReadReg_Polling(QMA6100P_REG_INT_ST1, &value);
    (void)QMA6100P_LL_ReadReg_Polling(QMA6100P_REG_INT_ST2, &value);
    g_accel_int_valid   = 0u;
    g_accel_irq_pending = 0u;

    /* 10. 回讀驗證設定是否真的寫入 */
    if (QMA6100P_LL_ReadReg_Polling(QMA6100P_REG_RANGE, &value) == 0u) { return 0u; }
    if (value != QMA6100P_RANGE_4G) { return 0u; }
    if (QMA6100P_LL_ReadReg_Polling(QMA6100P_REG_INT_MAP_1, &value) == 0u) { return 0u; }
    if (value != QMA6100P_INT1_MAP_ANY_MOT) { return 0u; }

    return 1u;
}

uint8_t QMA6100P_LL_ReadBurst_IT(uint8_t start_reg, uint8_t *buffer, uint8_t length)
{
    if (g_i2c2_transfer.state != I2C_STATE_READY) return 0;

    g_i2c2_transfer.reg_addr = start_reg;
    g_i2c2_transfer.p_buffer = buffer;
    g_i2c2_transfer.data_len = length;
    g_i2c2_transfer.curr_idx = 0;
    g_i2c2_transfer.state    = I2C_STATE_TX_REG;

    /* 先清除上一次傳輸可能殘留的旗標，再啟動新的傳輸 */
    LL_I2C_ClearFlag_NACK(QMA6100P_I2C_INSTANCE);
    LL_I2C_ClearFlag_STOP(QMA6100P_I2C_INSTANCE);

    /* 修正：使用 LL_I2C_ADDRSLAVE_7BIT 啟動寫入暫存器目標位址流程 */
    LL_I2C_HandleTransfer(QMA6100P_I2C_INSTANCE, QMA6100P_I2C_ADDRESS, LL_I2C_ADDRSLAVE_7BIT, 1, LL_I2C_MODE_SOFTEND, LL_I2C_GENERATE_START_WRITE);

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

        /* 只先標記運動事件；實際的 INT_ST 讀取由 PowerSave_Update1ms() 在 I2C 空閒時發起，
           讀取完成後 INT_RD_CLR 會釋放 INT1 腳位（避免 I2C 忙碌時漏掉事件）。 */
        g_accel_irq_pending = 1u;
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

            if (g_i2c2_transfer.reg_addr == QMA6100P_REG_X_AXIS_LSB)
            {
                /* 在中斷背景精準組合出 16-bit 原始有符號補碼數據 */
                g_bike_accel.x_axis = (int16_t)((g_async_raw_buf[1] << 8) | g_async_raw_buf[0]);
                g_bike_accel.y_axis = (int16_t)((g_async_raw_buf[3] << 8) | g_async_raw_buf[2]);
                g_bike_accel.z_axis = (int16_t)((g_async_raw_buf[5] << 8) | g_async_raw_buf[4]);

                /* 同一個 burst 也帶回了 INT_ST0（0x09），讀取後硬體會釋放 INT1 腳位 */
                g_accel_int_st0     = g_async_raw_buf[QMA6100P_BURST_INT_ST0_INDEX];
                g_accel_int_valid   = 1u;
                g_accel_irq_pending = 0u;
            }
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
