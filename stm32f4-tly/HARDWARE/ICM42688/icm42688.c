#include "icm42688.h"
#include "delay.h"

#if (ICM42688_INTERFACE == ICM42688_INTERFACE_SPI)
#include "spi.h"
#elif (ICM42688_INTERFACE == ICM42688_INTERFACE_IIC)
#include "myiic.h"
#endif

static float icm42688_acc_sensitivity = 4000.0f / 32768.0f;
static float icm42688_gyro_sensitivity = 1000.0f / 32768.0f;

static int8_t icm42688_read_bus(uint8_t reg, uint8_t *buffer, uint8_t length)
{
#if (ICM42688_INTERFACE == ICM42688_INTERFACE_SPI)
    uint8_t index;
#endif

    if ((buffer == 0) || (length == 0))
        return ICM42688_ERR_ARGUMENT;

#if (ICM42688_INTERFACE == ICM42688_INTERFACE_SPI)
    ICM42688_SPI_CS = 0;
    SPI2_ReadWriteByte((uint8_t)(reg | 0x80));
    for (index = 0; index < length; index++)
        buffer[index] = SPI2_ReadWriteByte(0x00);
    ICM42688_SPI_CS = 1;
    return ICM42688_OK;
#else
    if (IICreadBytes(ICM42688_I2C_ADDRESS, reg, length, buffer) != length)
        return ICM42688_ERR_BUS;
    return ICM42688_OK;
#endif
}

static int8_t icm42688_write_bus(uint8_t reg, uint8_t value)
{
#if (ICM42688_INTERFACE == ICM42688_INTERFACE_SPI)
    ICM42688_SPI_CS = 0;
    SPI2_ReadWriteByte((uint8_t)(reg & 0x7F));
    SPI2_ReadWriteByte(value);
    ICM42688_SPI_CS = 1;
    return ICM42688_OK;
#else
    if (IICwriteByte(ICM42688_I2C_ADDRESS, reg, value) != 1)
        return ICM42688_ERR_BUS;
    return ICM42688_OK;
#endif
}

static int16_t icm42688_decode_int16(uint8_t high, uint8_t low)
{
    uint16_t value;

    value = (uint16_t)(((uint16_t)high << 8) | low);
    return (int16_t)value;
}

int8_t ICM42688_SelectBank(uint8_t bank)
{
    if (bank > 4)
        return ICM42688_ERR_ARGUMENT;

    return icm42688_write_bus(ICM42688_REG_BANK_SEL, bank);
}

int8_t ICM42688_ReadRegister(uint8_t reg, uint8_t *value)
{
    return icm42688_read_bus(reg, value, 1);
}

int8_t ICM42688_ReadRegisters(uint8_t reg, uint8_t *buffer, uint8_t length)
{
    return icm42688_read_bus(reg, buffer, length);
}

int8_t ICM42688_WriteRegister(uint8_t reg, uint8_t value)
{
    return icm42688_write_bus(reg, value);
}

float bsp_Icm42688GetAres(uint8_t accel_fs)
{
    switch (accel_fs)
    {
    case AFS_2G:
        icm42688_acc_sensitivity = 2000.0f / 32768.0f;
        break;
    case AFS_4G:
        icm42688_acc_sensitivity = 4000.0f / 32768.0f;
        break;
    case AFS_8G:
        icm42688_acc_sensitivity = 8000.0f / 32768.0f;
        break;
    case AFS_16G:
        icm42688_acc_sensitivity = 16000.0f / 32768.0f;
        break;
    default:
        return 0.0f;
    }

    return icm42688_acc_sensitivity;
}

float bsp_Icm42688GetGres(uint8_t gyro_fs)
{
    switch (gyro_fs)
    {
    case GFS_2000DPS:
        icm42688_gyro_sensitivity = 2000.0f / 32768.0f;
        break;
    case GFS_1000DPS:
        icm42688_gyro_sensitivity = 1000.0f / 32768.0f;
        break;
    case GFS_500DPS:
        icm42688_gyro_sensitivity = 500.0f / 32768.0f;
        break;
    case GFS_250DPS:
        icm42688_gyro_sensitivity = 250.0f / 32768.0f;
        break;
    case GFS_125DPS:
        icm42688_gyro_sensitivity = 125.0f / 32768.0f;
        break;
    case GFS_62_5DPS:
        icm42688_gyro_sensitivity = 62.5f / 32768.0f;
        break;
    case GFS_31_25DPS:
        icm42688_gyro_sensitivity = 31.25f / 32768.0f;
        break;
    case GFS_15_625DPS:
        icm42688_gyro_sensitivity = 15.625f / 32768.0f;
        break;
    default:
        return 0.0f;
    }

    return icm42688_gyro_sensitivity;
}

int8_t ICM42688_SetConfig(uint8_t accel_fs, uint8_t gyro_fs,
                          uint8_t accel_odr, uint8_t gyro_odr)
{
    int8_t result;

    if (accel_fs > AFS_2G || gyro_fs > GFS_15_625DPS)
        return ICM42688_ERR_ARGUMENT;

    result = ICM42688_SelectBank(0);
    if (result != ICM42688_OK)
        return result;

    result = ICM42688_WriteRegister(
        ICM42688_ACCEL_CONFIG0,
        (uint8_t)((accel_fs << 5) | (accel_odr & 0x0F)));
    if (result != ICM42688_OK)
        return result;

    result = ICM42688_WriteRegister(
        ICM42688_GYRO_CONFIG0,
        (uint8_t)((gyro_fs << 5) | (gyro_odr & 0x0F)));
    if (result != ICM42688_OK)
        return result;

    if (bsp_Icm42688GetAres(accel_fs) == 0.0f ||
        bsp_Icm42688GetGres(gyro_fs) == 0.0f)
        return ICM42688_ERR_ARGUMENT;

    return ICM42688_OK;
}

int8_t bsp_Icm42688RegCfg(void)
{
    uint8_t who_am_i;
    int8_t result;

    result = ICM42688_SelectBank(0);
    if (result != ICM42688_OK)
        return result;

    result = ICM42688_WriteRegister(ICM42688_DEVICE_CONFIG, 0x01);
    if (result != ICM42688_OK)
        return result;

    /* The datasheet requires at least 1 ms after SOFT_RESET_CONFIG. */
    delay_ms(2);

    result = ICM42688_ReadRegister(ICM42688_WHO_AM_I, &who_am_i);
    if (result != ICM42688_OK)
        return result;
    if (who_am_i != ICM42688_ID)
        return ICM42688_ERR_WHO_AM_I;

    result = ICM42688_SetConfig(ICM42688_DEFAULT_ACCEL_FS,
                                ICM42688_DEFAULT_GYRO_FS,
                                ICM42688_DEFAULT_ACCEL_ODR,
                                ICM42688_DEFAULT_GYRO_ODR);
    if (result != ICM42688_OK)
        return result;

    /* Enable temperature, accelerometer LN and gyroscope LN modes. */
    result = ICM42688_WriteRegister(ICM42688_PWR_MGMT0, 0x0F);
    if (result != ICM42688_OK)
        return result;

    /* The gyro needs at least 45 ms to start after an OFF -> LN transition. */
    delay_ms(50);
    return ICM42688_OK;
}

int8_t ICM42688_Init(void)
{
#if (ICM42688_INTERFACE == ICM42688_INTERFACE_SPI)
    SPI2_Init();
    ICM42688_SPI_CS = 1;
#else
    IIC_Init();
#endif

    delay_ms(1);
    return bsp_Icm42688RegCfg();
}

int8_t bsp_Icm42688Init(void)
{
    return ICM42688_Init();
}

int8_t ICM42688_ReadRawData(icm42688RawData_t *accel,
                            icm42688RawData_t *gyro)
{
    uint8_t buffer[12];
    int8_t result;

    if ((accel == 0) || (gyro == 0))
        return ICM42688_ERR_ARGUMENT;

    result = ICM42688_ReadRegisters(ICM42688_ACCEL_DATA_X1, buffer, 12);
    if (result != ICM42688_OK)
        return result;

    accel->x = icm42688_decode_int16(buffer[0], buffer[1]);
    accel->y = icm42688_decode_int16(buffer[2], buffer[3]);
    accel->z = icm42688_decode_int16(buffer[4], buffer[5]);
    gyro->x = icm42688_decode_int16(buffer[6], buffer[7]);
    gyro->y = icm42688_decode_int16(buffer[8], buffer[9]);
    gyro->z = icm42688_decode_int16(buffer[10], buffer[11]);

    return ICM42688_OK;
}

int8_t bsp_IcmGetAccelerometer(icm42688RawData_t *accel)
{
    uint8_t buffer[6];
    int8_t result;

    if (accel == 0)
        return ICM42688_ERR_ARGUMENT;

    result = ICM42688_ReadRegisters(ICM42688_ACCEL_DATA_X1, buffer, 6);
    if (result != ICM42688_OK)
        return result;

    accel->x = icm42688_decode_int16(buffer[0], buffer[1]);
    accel->y = icm42688_decode_int16(buffer[2], buffer[3]);
    accel->z = icm42688_decode_int16(buffer[4], buffer[5]);
    return ICM42688_OK;
}

int8_t bsp_IcmGetGyroscope(icm42688RawData_t *gyro)
{
    uint8_t buffer[6];
    int8_t result;

    if (gyro == 0)
        return ICM42688_ERR_ARGUMENT;

    result = ICM42688_ReadRegisters(ICM42688_GYRO_DATA_X1, buffer, 6);
    if (result != ICM42688_OK)
        return result;

    gyro->x = icm42688_decode_int16(buffer[0], buffer[1]);
    gyro->y = icm42688_decode_int16(buffer[2], buffer[3]);
    gyro->z = icm42688_decode_int16(buffer[4], buffer[5]);
    return ICM42688_OK;
}

int8_t bsp_IcmGetRawData(icm42688RealData_t *accel,
                         icm42688RealData_t *gyro)
{
    icm42688RawData_t accel_raw;
    icm42688RawData_t gyro_raw;
    int8_t result;

    if ((accel == 0) || (gyro == 0))
        return ICM42688_ERR_ARGUMENT;

    result = ICM42688_ReadRawData(&accel_raw, &gyro_raw);
    if (result != ICM42688_OK)
        return result;

    if ((accel_raw.x == ICM42688_INVALID_DATA) ||
        (accel_raw.y == ICM42688_INVALID_DATA) ||
        (accel_raw.z == ICM42688_INVALID_DATA) ||
        (gyro_raw.x == ICM42688_INVALID_DATA) ||
        (gyro_raw.y == ICM42688_INVALID_DATA) ||
        (gyro_raw.z == ICM42688_INVALID_DATA))
        return ICM42688_ERR_INVALID_DATA;

    accel->x = (float)accel_raw.x * icm42688_acc_sensitivity;
    accel->y = (float)accel_raw.y * icm42688_acc_sensitivity;
    accel->z = (float)accel_raw.z * icm42688_acc_sensitivity;
    gyro->x = (float)gyro_raw.x * icm42688_gyro_sensitivity;
    gyro->y = (float)gyro_raw.y * icm42688_gyro_sensitivity;
    gyro->z = (float)gyro_raw.z * icm42688_gyro_sensitivity;

    return ICM42688_OK;
}

int8_t ICM42688_ReadTemperature(float *temperature_c)
{
    uint8_t buffer[2];
    int16_t raw_temperature;
    int8_t result;

    if (temperature_c == 0)
        return ICM42688_ERR_ARGUMENT;

    result = ICM42688_ReadRegisters(ICM42688_TEMP_DATA1, buffer, 2);
    if (result != ICM42688_OK)
        return result;

    raw_temperature = icm42688_decode_int16(buffer[0], buffer[1]);
    *temperature_c = ((float)raw_temperature / 132.48f) + 25.0f;
    return ICM42688_OK;
}

int8_t bsp_IcmGetTemperature(int16_t *temperature_c)
{
    float temperature;
    int8_t result;

    if (temperature_c == 0)
        return ICM42688_ERR_ARGUMENT;

    result = ICM42688_ReadTemperature(&temperature);
    if (result != ICM42688_OK)
        return result;

    *temperature_c = (int16_t)temperature;
    return ICM42688_OK;
}
