#include "mmc5603.h"
#include "delay.h"

static uint8_t mmc5603_continuous_mode = 0;
static uint8_t mmc5603_ctrl2_cache = 0;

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

static void mmc5603_i2c_init(void)
{
    GPIO_InitTypeDef gpio_init;
    I2C_InitTypeDef i2c_init;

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

static mmc5603_status_t mmc5603_i2c_write(uint8_t reg, uint8_t value)
{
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

static mmc5603_status_t mmc5603_i2c_read(uint8_t reg, uint8_t *buffer, uint8_t length)
{
    uint8_t index;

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

static mmc5603_status_t mmc5603_wait_data_ready(uint8_t ready_mask)
{
    uint16_t elapsed_ms = 0;
    uint8_t status;
    mmc5603_status_t result;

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

static uint32_t mmc5603_decode_axis(uint8_t high, uint8_t low, uint8_t low_nibble)
{
    return ((uint32_t)high << 12) |
           ((uint32_t)low << 4) |
           ((uint32_t)low_nibble >> 4);
}

mmc5603_status_t MMC5603_Init(void)
{
    uint8_t product_id;
    mmc5603_status_t result;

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

mmc5603_status_t MMC5603_Reset(void)
{
    mmc5603_status_t result;

    result = MMC5603_WriteRegister(MMC5603_REG_CTRL1, 0x80);
    if (result != MMC5603_OK)
        return result;

    delay_ms(20);
    mmc5603_continuous_mode = 0;
    mmc5603_ctrl2_cache = 0;

    result = MMC5603_MagnetSetReset();
    return result;
}

mmc5603_status_t MMC5603_MagnetSetReset(void)
{
    mmc5603_status_t result;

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

mmc5603_status_t MMC5603_SetBandwidth(mmc5603_bandwidth_t bandwidth)
{
    if ((uint8_t)bandwidth > (uint8_t)MMC5603_BW_11)
        return MMC5603_ERR_ARGUMENT;

    return MMC5603_WriteRegister(MMC5603_REG_CTRL1, (uint8_t)bandwidth);
}

mmc5603_status_t MMC5603_SetContinuousMode(uint8_t enable, uint16_t odr_hz)
{
    uint8_t odr_value;
    mmc5603_status_t result;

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

uint8_t MMC5603_IsContinuousMode(void)
{
    return mmc5603_continuous_mode;
}

mmc5603_status_t MMC5603_ReadRegister(uint8_t reg, uint8_t *value)
{
    return MMC5603_ReadRegisters(reg, value, 1);
}

mmc5603_status_t MMC5603_WriteRegister(uint8_t reg, uint8_t value)
{
    return mmc5603_i2c_write(reg, value);
}

mmc5603_status_t MMC5603_ReadRegisters(uint8_t reg, uint8_t *buffer, uint8_t length)
{
    return mmc5603_i2c_read(reg, buffer, length);
}

mmc5603_status_t MMC5603_ReadStatus(uint8_t *status)
{
    if (status == 0)
        return MMC5603_ERR_ARGUMENT;

    return MMC5603_ReadRegister(MMC5603_REG_STATUS, status);
}

mmc5603_status_t MMC5603_ReadMag(mmc5603_mag_data_t *data)
{
    uint8_t buffer[9];
    mmc5603_status_t result;

    if (data == 0)
        return MMC5603_ERR_ARGUMENT;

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

    data->x = (int32_t)data->x_raw - (int32_t)MMC5603_MAG_CENTER_CODE;
    data->y = (int32_t)data->y_raw - (int32_t)MMC5603_MAG_CENTER_CODE;
    data->z = (int32_t)data->z_raw - (int32_t)MMC5603_MAG_CENTER_CODE;

    data->x_uT = (float)data->x * MMC5603_MAG_UT_PER_LSB;
    data->y_uT = (float)data->y * MMC5603_MAG_UT_PER_LSB;
    data->z_uT = (float)data->z * MMC5603_MAG_UT_PER_LSB;

    return MMC5603_OK;
}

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
