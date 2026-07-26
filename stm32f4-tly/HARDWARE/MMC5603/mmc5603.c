#include "mmc5603.h"
#include "delay.h"

static uint8_t mmc5603_continuous_mode = 0;
static uint8_t mmc5603_ctrl2_cache = 0;

/*
 * 功能：检查 STM32 I2C 外设是否出现仲裁丢失、应答失败或总线错误。
 * 返回：1 表示检测到错误，0 表示当前没有错误标志。
 */
static uint8_t mmc5603_i2c_has_error(void)
{
    if (I2C_GetFlagStatus(MMC5603_I2C, I2C_FLAG_AF) != RESET)
        return 1;
    if (I2C_GetFlagStatus(MMC5603_I2C, I2C_FLAG_ARLO) != RESET)
        return 1;
    if (I2C_GetFlagStatus(MMC5603_I2C, I2C_FLAG_BERR) != RESET)
        return 1;
    if (I2C_GetFlagStatus(MMC5603_I2C, I2C_FLAG_OVR) != RESET)
        return 1;
    if (I2C_GetFlagStatus(MMC5603_I2C, I2C_FLAG_TIMEOUT) != RESET)
        return 1;

    return 0;
}

/*
* 功能：中止当前异常的 I2C 事务并清理错误状态。
* 说明：出错时主动发 STOP 并恢复 ACK，避免下一次事务卡在异常状态。
*/
static void mmc5603_i2c_abort(void)
{
    I2C_GenerateSTOP(MMC5603_I2C, ENABLE);
    I2C_AcknowledgeConfig(MMC5603_I2C, ENABLE);
    I2C_ClearFlag(MMC5603_I2C,
                  I2C_FLAG_AF | I2C_FLAG_ARLO | I2C_FLAG_BERR |
                  I2C_FLAG_OVR | I2C_FLAG_TIMEOUT);
}

static uint8_t mmc5603_wait_flag(uint32_t flag, FlagStatus expected)
{
    uint32_t timeout = MMC5603_I2C_TIMEOUT;

    /* 功能：等待指定 I2C 标志达到期望状态，并提供超时保护。 */
    while (I2C_GetFlagStatus(MMC5603_I2C, flag) != expected)
    {
        if (mmc5603_i2c_has_error())
            return 0;

        if (timeout == 0)
            return 0;
        timeout--;
    }

    return 1;
}

static uint8_t mmc5603_wait_event(uint32_t event)
{
    uint32_t timeout = MMC5603_I2C_TIMEOUT;

    /* 功能：等待指定 I2C 事件完成，返回 0 时由调用者执行异常恢复。 */
    while (I2C_CheckEvent(MMC5603_I2C, event) != SUCCESS)
    {
        if (mmc5603_i2c_has_error())
            return 0;

        if (timeout == 0)
            return 0;
        timeout--;
    }

    return 1;
}

/*
 * 功能：初始化 MMC5603 专用的 I2C3 和 GPIO 复用。
 * 硬件：默认使用 PA8=SCL、PC9=SDA，外部必须有上拉电阻。
 */
static void mmc5603_i2c_init(void)
{
    GPIO_InitTypeDef gpio_init;
    I2C_InitTypeDef i2c_init;

    /* MMC5603 使用独立的 I2C3，避免重新配置 ICM42688 使用的 PB10/PB11。 */
    RCC_AHB1PeriphClockCmd(MMC5603_I2C_GPIO_RCC, ENABLE);
    RCC_APB1PeriphClockCmd(MMC5603_I2C_RCC, ENABLE);

    gpio_init.GPIO_Pin = MMC5603_SCL_GPIO_PIN;
    gpio_init.GPIO_Mode = GPIO_Mode_AF;
    gpio_init.GPIO_OType = GPIO_OType_OD;
    gpio_init.GPIO_Speed = GPIO_Speed_50MHz;
    gpio_init.GPIO_PuPd = GPIO_PuPd_NOPULL;
    GPIO_Init(MMC5603_SCL_GPIO_PORT, &gpio_init);

    gpio_init.GPIO_Pin = MMC5603_SDA_GPIO_PIN;
    GPIO_Init(MMC5603_SDA_GPIO_PORT, &gpio_init);

    GPIO_PinAFConfig(MMC5603_SCL_GPIO_PORT,
                     MMC5603_SCL_GPIO_PIN_SOURCE,
                     MMC5603_I2C_GPIO_AF);
    GPIO_PinAFConfig(MMC5603_SDA_GPIO_PORT,
                     MMC5603_SDA_GPIO_PIN_SOURCE,
                     MMC5603_I2C_GPIO_AF);

    I2C_DeInit(MMC5603_I2C);
    I2C_StructInit(&i2c_init);
    i2c_init.I2C_ClockSpeed = MMC5603_I2C_CLOCK_SPEED;
    i2c_init.I2C_Mode = I2C_Mode_I2C;
    i2c_init.I2C_DutyCycle = I2C_DutyCycle_2;
    i2c_init.I2C_OwnAddress1 = 0;
    i2c_init.I2C_Ack = I2C_Ack_Enable;
    i2c_init.I2C_AcknowledgedAddress = I2C_AcknowledgedAddress_7bit;
    I2C_Init(MMC5603_I2C, &i2c_init);
    I2C_AcknowledgeConfig(MMC5603_I2C, ENABLE);
    I2C_Cmd(MMC5603_I2C, ENABLE);
}

/*
 * 功能：通过 I2C 向 MMC5603 的单个寄存器写入一个字节。
 * 参数：reg 为寄存器地址，value 为待写数据。
 * 返回：MMC5603_OK 表示事务完成。
 */
static mmc5603_status_t mmc5603_i2c_write(uint8_t reg, uint8_t value)
{
    /* 写事务：START -> 器件地址(写) -> 寄存器地址 -> 数据 -> STOP。 */
    if (!mmc5603_wait_flag(I2C_FLAG_BUSY, RESET))
        goto error;

    I2C_GenerateSTART(MMC5603_I2C, ENABLE);
    if (!mmc5603_wait_event(I2C_EVENT_MASTER_MODE_SELECT))
        goto error;

    I2C_Send7bitAddress(MMC5603_I2C,
                        (uint8_t)(MMC5603_I2C_ADDRESS << 1),
                        I2C_Direction_Transmitter);
    if (!mmc5603_wait_event(I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED))
        goto error;

    I2C_SendData(MMC5603_I2C, reg);
    if (!mmc5603_wait_event(I2C_EVENT_MASTER_BYTE_TRANSMITTING))
        goto error;

    I2C_SendData(MMC5603_I2C, value);
    if (!mmc5603_wait_event(I2C_EVENT_MASTER_BYTE_TRANSMITTED))
        goto error;

    I2C_GenerateSTOP(MMC5603_I2C, ENABLE);
    return MMC5603_OK;

error:
    mmc5603_i2c_abort();
    return MMC5603_ERR_I2C;
}

/*
 * 功能：通过 I2C 从指定寄存器连续读取多个字节。
 * 说明：先发送寄存器地址，再用重复 START 切换到接收方向。
 * 返回：MMC5603_OK 表示成功，失败时会执行 I2C 异常恢复。
 */
static mmc5603_status_t mmc5603_i2c_read(uint8_t reg, uint8_t *buffer, uint8_t length)
{
    uint8_t index;

    /* 先写入目标寄存器地址，再用重复 START 切换到接收方向。 */
    if ((buffer == 0) || (length == 0))
        return MMC5603_ERR_ARGUMENT;

    if (!mmc5603_wait_flag(I2C_FLAG_BUSY, RESET))
        goto error;

    I2C_AcknowledgeConfig(MMC5603_I2C, ENABLE);

    I2C_GenerateSTART(MMC5603_I2C, ENABLE);
    if (!mmc5603_wait_event(I2C_EVENT_MASTER_MODE_SELECT))
        goto error;

    I2C_Send7bitAddress(MMC5603_I2C,
                        (uint8_t)(MMC5603_I2C_ADDRESS << 1),
                        I2C_Direction_Transmitter);
    if (!mmc5603_wait_event(I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED))
        goto error;

    I2C_SendData(MMC5603_I2C, reg);
    if (!mmc5603_wait_event(I2C_EVENT_MASTER_BYTE_TRANSMITTED))
        goto error;

    I2C_GenerateSTART(MMC5603_I2C, ENABLE);
    if (!mmc5603_wait_event(I2C_EVENT_MASTER_MODE_SELECT))
        goto error;

    I2C_Send7bitAddress(MMC5603_I2C,
                        (uint8_t)(MMC5603_I2C_ADDRESS << 1),
                        I2C_Direction_Receiver);
    if (!mmc5603_wait_flag(I2C_FLAG_ADDR, SET))
        goto error;

    if (length == 1)
    {
        I2C_AcknowledgeConfig(MMC5603_I2C, DISABLE);
        (void)I2C_GetLastEvent(MMC5603_I2C);
        I2C_GenerateSTOP(MMC5603_I2C, ENABLE);

        if (!mmc5603_wait_flag(I2C_FLAG_RXNE, SET))
            goto error;
        buffer[0] = I2C_ReceiveData(MMC5603_I2C);
    }
    else
    {
        (void)I2C_GetLastEvent(MMC5603_I2C);

        for (index = 0; index < length; index++)
        {
            if (index == (uint8_t)(length - 1))
            {
                I2C_AcknowledgeConfig(MMC5603_I2C, DISABLE);
                I2C_GenerateSTOP(MMC5603_I2C, ENABLE);
            }

            if (!mmc5603_wait_flag(I2C_FLAG_RXNE, SET))
                goto error;
            buffer[index] = I2C_ReceiveData(MMC5603_I2C);
        }
    }

    I2C_AcknowledgeConfig(MMC5603_I2C, ENABLE);
    return MMC5603_OK;

error:
    mmc5603_i2c_abort();
    return MMC5603_ERR_I2C;
}

/*
 * 功能：轮询 STATUS 寄存器，等待磁场或温度测量完成。
 * 参数：ready_mask 指定要等待的完成位。
 * 返回：超时返回 MMC5603_ERR_TIMEOUT，I2C 失败返回 MMC5603_ERR_I2C。
 */
static mmc5603_status_t mmc5603_wait_data_ready(uint8_t ready_mask)
{
    uint16_t elapsed_ms = 0;
    uint8_t status;
    mmc5603_status_t result;

    /* 单次测量完成位置位后再读数据，避免读到上一帧或未完成的结果。 */
    while (elapsed_ms < MMC5603_MEAS_TIMEOUT_MS)
    {
        result = MMC5603_ReadStatus(&status);
        if (result != MMC5603_OK)
            return result;

        if ((status & ready_mask) != 0)
            return MMC5603_OK;

        delay_ms(1);
        elapsed_ms++;
    }

    return MMC5603_ERR_TIMEOUT;
}

/*
 * 功能：将 MMC5603 一个轴的三个寄存器字节拼成 20 位无符号原始值。
 * 参数：high、low、low_nibble 分别为该轴的高字节、低字节和低 4 位所在字节。
 */
static uint32_t mmc5603_decode_axis(uint8_t high, uint8_t low, uint8_t low_nibble)
{
    /* X/Y/Z 各占 20 位：高 8 位、次高 8 位和共享低字节的高 4 位。 */
    return ((uint32_t)high << 12) |
           ((uint32_t)low << 4) |
           ((uint32_t)low_nibble >> 4);
}

/*
 * 功能：初始化 MMC5603，校验产品 ID，并执行软件复位和磁性 Set/Reset。
 * 返回：MMC5603_OK 表示磁力计可以开始测量。
 */
mmc5603_status_t MMC5603_Init(void)
{
    uint8_t product_id;
    mmc5603_status_t result;

    /* 初始化独立 I2C 后先校验产品号，再执行复位和磁性 Set/Reset。 */
    mmc5603_i2c_init();
    mmc5603_continuous_mode = 0;
    mmc5603_ctrl2_cache = 0;

    result = MMC5603_ReadRegister(MMC5603_REG_PRODUCT_ID, &product_id);
    if (result != MMC5603_OK)
        return result;

    if (product_id != MMC5603_PRODUCT_ID_VALUE)
        return MMC5603_ERR_DEVICE_ID;

    return MMC5603_Reset();
}

/* 功能：执行 MMC5603 软件复位，并等待内部电路重新稳定。 */
mmc5603_status_t MMC5603_Reset(void)
{
    mmc5603_status_t result;

    /* CTRL1 的软件复位需要等待器件内部重新启动。 */
    result = MMC5603_WriteRegister(MMC5603_REG_CTRL1, 0x80);
    if (result != MMC5603_OK)
        return result;

    delay_ms(20);
    mmc5603_continuous_mode = 0;
    mmc5603_ctrl2_cache = 0;

    result = MMC5603_MagnetSetReset();
    return result;
}

/*
 * 功能：执行一次磁芯 SET/RESET 操作，减小残磁和磁滞造成的零点变化。
 * 使用时机：初始化后或连续运行一段时间后，可按系统需求再次调用。
 */
mmc5603_status_t MMC5603_MagnetSetReset(void)
{
    mmc5603_status_t result;

    /* 交替执行 SET/RESET，消除磁芯残磁和偏置，适合连续采样前调用。 */
    result = MMC5603_WriteRegister(MMC5603_REG_CTRL0,
                                   (uint8_t)(MMC5603_CTRL0_AUTO_SR_EN |
                                             MMC5603_CTRL0_DO_SET));
    if (result != MMC5603_OK)
        return result;
    delay_ms(1);

    result = MMC5603_WriteRegister(MMC5603_REG_CTRL0,
                                   (uint8_t)(MMC5603_CTRL0_AUTO_SR_EN |
                                             MMC5603_CTRL0_DO_RESET));
    if (result != MMC5603_OK)
        return result;
    delay_ms(1);

    return MMC5603_OK;
}

/* 功能：配置 MMC5603 的内部带宽档位，档位含义见 mmc5603.h。 */
mmc5603_status_t MMC5603_SetBandwidth(mmc5603_bandwidth_t bandwidth)
{
    if ((uint8_t)bandwidth > (uint8_t)MMC5603_BW_11)
        return MMC5603_ERR_ARGUMENT;

    return MMC5603_WriteRegister(MMC5603_REG_CTRL1, (uint8_t)bandwidth);
}

/*
 * 功能：开启或关闭连续测量模式，并设置目标输出速率。
 * 参数：enable 为 0 表示关闭；odr_hz 支持 1~255 Hz，1000 Hz 为特殊高速档。
 */
mmc5603_status_t MMC5603_SetContinuousMode(uint8_t enable, uint16_t odr_hz)
{
    uint8_t odr_value;
    mmc5603_status_t result;

    /* 连续模式由 ODR、CTRL0 的频率使能和 CTRL2 的 CMM_EN 共同配置。 */
    if (!enable)
    {
        mmc5603_ctrl2_cache &= (uint8_t)~MMC5603_CTRL2_CMM_EN;
        result = MMC5603_WriteRegister(MMC5603_REG_CTRL2, mmc5603_ctrl2_cache);
        if (result == MMC5603_OK)
            mmc5603_continuous_mode = 0;
        return result;
    }

    if (odr_hz == 0)
        return MMC5603_ERR_ARGUMENT;
    if ((odr_hz > 255) && (odr_hz != 1000))
        return MMC5603_ERR_ARGUMENT;

    if (mmc5603_continuous_mode)
    {
        mmc5603_ctrl2_cache &= (uint8_t)~MMC5603_CTRL2_CMM_EN;
        result = MMC5603_WriteRegister(MMC5603_REG_CTRL2, mmc5603_ctrl2_cache);
        if (result != MMC5603_OK)
            return result;
        mmc5603_continuous_mode = 0;
    }

    if (odr_hz == 1000)
    {
        odr_value = 255;
        mmc5603_ctrl2_cache |= MMC5603_CTRL2_HPOWER;
    }
    else
    {
        odr_value = (uint8_t)odr_hz;
        mmc5603_ctrl2_cache &= (uint8_t)~MMC5603_CTRL2_HPOWER;
    }

    result = MMC5603_WriteRegister(MMC5603_REG_ODR, odr_value);
    if (result != MMC5603_OK)
        return result;

    result = MMC5603_WriteRegister(MMC5603_REG_CTRL0,
                                   (uint8_t)(MMC5603_CTRL0_AUTO_SR_EN |
                                             MMC5603_CTRL0_CMM_FREQ_EN));
    if (result != MMC5603_OK)
        return result;

    mmc5603_ctrl2_cache |= MMC5603_CTRL2_CMM_EN;
    result = MMC5603_WriteRegister(MMC5603_REG_CTRL2, mmc5603_ctrl2_cache);
    if (result == MMC5603_OK)
        mmc5603_continuous_mode = 1;

    return result;
}

/* 功能：查询驱动当前是否已成功进入连续测量模式。 */
uint8_t MMC5603_IsContinuousMode(void)
{
    return mmc5603_continuous_mode;
}

/* 功能：读取 MMC5603 的单个寄存器。 */
mmc5603_status_t MMC5603_ReadRegister(uint8_t reg, uint8_t *value)
{
    return MMC5603_ReadRegisters(reg, value, 1);
}

/* 功能：写入 MMC5603 的单个寄存器。 */
mmc5603_status_t MMC5603_WriteRegister(uint8_t reg, uint8_t value)
{
    return mmc5603_i2c_write(reg, value);
}

/* 功能：从 MMC5603 指定寄存器开始连续读取 length 个字节。 */
mmc5603_status_t MMC5603_ReadRegisters(uint8_t reg, uint8_t *buffer, uint8_t length)
{
    return mmc5603_i2c_read(reg, buffer, length);
}

/* 功能：读取 STATUS 寄存器，用于判断测量是否完成。 */
mmc5603_status_t MMC5603_ReadStatus(uint8_t *status)
{
    if (status == 0)
        return MMC5603_ERR_ARGUMENT;

    return MMC5603_ReadRegister(MMC5603_REG_STATUS, status);
}

/*
 * 功能：触发或等待一次磁场测量，并返回 XYZ 三轴数据。
 * 输出：raw 为 20 位原始码，x/y/z 为减去中点后的有符号值，x_uT/y_uT/z_uT 为微特斯拉。
 */
mmc5603_status_t MMC5603_ReadMag(mmc5603_mag_data_t *data)
{
    uint8_t buffer[9];
    mmc5603_status_t result;

    if (data == 0)
        return MMC5603_ERR_ARGUMENT;

    /* 非连续模式下由本函数触发一次测量；连续模式下只等待新数据。 */
    if (!mmc5603_continuous_mode)
    {
        result = MMC5603_WriteRegister(MMC5603_REG_CTRL0,
                                       (uint8_t)(MMC5603_CTRL0_AUTO_SR_EN |
                                                 MMC5603_CTRL0_TM_M));
        if (result != MMC5603_OK)
            return result;
    }

    result = mmc5603_wait_data_ready(MMC5603_STATUS_MEAS_M_DONE);
    if (result != MMC5603_OK)
        return result;

    result = MMC5603_ReadRegisters(MMC5603_REG_XOUT0, buffer, 9);
    if (result != MMC5603_OK)
        return result;

    data->x_raw = mmc5603_decode_axis(buffer[0], buffer[1], buffer[6]);
    data->y_raw = mmc5603_decode_axis(buffer[2], buffer[3], buffer[7]);
    data->z_raw = mmc5603_decode_axis(buffer[4], buffer[5], buffer[8]);

    /* 先减去 20 位满量程中点，再换算成微特斯拉；后续校准应在此基础上叠加硬铁/软铁参数。 */
    data->x = (int32_t)data->x_raw - (int32_t)MMC5603_MAG_CENTER_CODE;
    data->y = (int32_t)data->y_raw - (int32_t)MMC5603_MAG_CENTER_CODE;
    data->z = (int32_t)data->z_raw - (int32_t)MMC5603_MAG_CENTER_CODE;

    data->x_uT = (float)data->x * MMC5603_MAG_UT_PER_LSB;
    data->y_uT = (float)data->y * MMC5603_MAG_UT_PER_LSB;
    data->z_uT = (float)data->z * MMC5603_MAG_UT_PER_LSB;

    return MMC5603_OK;
}

/* 功能：触发一次温度测量并按数据手册公式换算成摄氏度。 */
mmc5603_status_t MMC5603_ReadTemperature(float *temperature_c)
{
    uint8_t raw_temperature;
    mmc5603_status_t result;

    if (temperature_c == 0)
        return MMC5603_ERR_ARGUMENT;
    if (mmc5603_continuous_mode)
        return MMC5603_ERR_CONTINUOUS;

    result = MMC5603_WriteRegister(MMC5603_REG_CTRL0, MMC5603_CTRL0_TM_T);
    if (result != MMC5603_OK)
        return result;

    result = mmc5603_wait_data_ready(MMC5603_STATUS_MEAS_T_DONE);
    if (result != MMC5603_OK)
        return result;

    result = MMC5603_ReadRegister(MMC5603_REG_TEMP, &raw_temperature);
    if (result != MMC5603_OK)
        return result;

    *temperature_c = ((float)raw_temperature * 0.8f) - 75.0f;
    return MMC5603_OK;
}
