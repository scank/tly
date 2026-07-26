#include "icm42688.h"
#include "delay.h"

#if (ICM42688_INTERFACE == ICM42688_INTERFACE_SPI)
#include "spi.h"
#elif (ICM42688_INTERFACE == ICM42688_INTERFACE_IIC)
#include "myiic.h"
#endif

static float icm42688_acc_sensitivity = 4000.0f / 32768.0f;
static float icm42688_gyro_sensitivity = 1000.0f / 32768.0f;

/*
 * 功能：按照当前总线配置，从 ICM42688 连续读取一个或多个寄存器。
 * 参数：reg 为起始寄存器，buffer 为数据缓存，length 为读取字节数。
 * 返回：ICM42688_OK 表示成功，其余值表示参数或总线错误。
 * SPI 读操作必须让 CS 在整个“寄存器地址 + 数据”期间保持有效，地址最高
 * 位置 1 表示读；I2C 则由底层驱动完成写寄存器地址、重复起始和连续读。
 */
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
    SPI2_WaitIdle();
    ICM42688_SPI_CS = 1;
    return ICM42688_OK;
#else
    if (IICreadBytes(ICM42688_I2C_ADDRESS, reg, length, buffer) != length)
        return ICM42688_ERR_BUS;
    return ICM42688_OK;
#endif
}
/*
* 功能：向 ICM42688 的单个寄存器写入一个字节。
* 参数：reg 为寄存器地址，value 为待写数据。
* 返回：ICM42688_OK 表示成功，其余值表示总线错误。
* SPI 写地址的最高位必须为 0；释放 CS 前等待最后一个字节真正发完。
*/
static int8_t icm42688_write_bus(uint8_t reg, uint8_t value)
{
#if (ICM42688_INTERFACE == ICM42688_INTERFACE_SPI)
    ICM42688_SPI_CS = 0;
    SPI2_ReadWriteByte((uint8_t)(reg & 0x7F));
    SPI2_ReadWriteByte(value);
    SPI2_WaitIdle();
    ICM42688_SPI_CS = 1;
    return ICM42688_OK;
#else
    if (IICwriteByte(ICM42688_I2C_ADDRESS, reg, value) != 1)
        return ICM42688_ERR_BUS;
    return ICM42688_OK;
#endif
}

/* 功能：将两个大端字节拼成有符号 16 位原始值。 */
static int16_t icm42688_decode_int16(uint8_t high, uint8_t low)
{
    uint16_t value;

    value = (uint16_t)(((uint16_t)high << 8) | low);
    return (int16_t)value;
}

/*
 * 功能：选择 ICM42688 的寄存器 Bank。
 * 参数：bank 为 0~4，对应芯片内部的用户寄存器分组。
 * 返回：ICM42688_OK 表示成功。
 * ICM42688 的寄存器按 Bank 分组，切换后再访问目标寄存器。
 */
int8_t ICM42688_SelectBank(uint8_t bank)
{
    if (bank > 4)
        return ICM42688_ERR_ARGUMENT;

    return icm42688_write_bus(ICM42688_REG_BANK_SEL, bank);
}

/* 功能：读取单个寄存器，value 返回寄存器内容。 */
int8_t ICM42688_ReadRegister(uint8_t reg, uint8_t *value)
{
    return icm42688_read_bus(reg, value, 1);
}

/* 功能：从 reg 开始连续读取 length 个寄存器，适合读取一整帧传感器数据。 */
int8_t ICM42688_ReadRegisters(uint8_t reg, uint8_t *buffer, uint8_t length)
{
    return icm42688_read_bus(reg, buffer, length);
}

/* 功能：向单个寄存器写入一个字节，供初始化和配置函数调用。 */
int8_t ICM42688_WriteRegister(uint8_t reg, uint8_t value)
{
    return icm42688_write_bus(reg, value);
}

/* 功能：根据加速度量程更新并返回加速度灵敏度，单位为 mg/LSB。 */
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

/* 功能：根据陀螺仪量程更新并返回角速度灵敏度，单位为 deg/s/LSB。 */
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
/*
* 功能：配置加速度计和陀螺仪的量程、输出数据率，并同步更新换算系数。
* 参数：fs 是量程枚举，odr 是数据率枚举。
* 返回：ICM42688_OK 表示配置成功。
*/
int8_t ICM42688_SetConfig(uint8_t accel_fs, uint8_t gyro_fs,
                          uint8_t accel_odr, uint8_t gyro_odr)
{
    int8_t result;

    if (accel_fs > AFS_2G || gyro_fs > GFS_15_625DPS)
        return ICM42688_ERR_ARGUMENT;

    result = ICM42688_SelectBank(0);
    if (result != ICM42688_OK)
        return result;

    /* FS 写入 CONFIG0[7:5]，ODR 写入 CONFIG0[3:0]。 */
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

/*
 * 功能：执行 ICM42688 上电后的完整寄存器配置流程。
 * 流程：软复位 -> 校验 WHO_AM_I -> 配置量程/ODR -> 打开低噪声工作模式。
 * 返回：ICM42688_OK 表示传感器已准备好采样。
 */
int8_t bsp_Icm42688RegCfg(void)
{
    uint8_t who_am_i;
    int8_t result;

    result = ICM42688_SelectBank(0);
    if (result != ICM42688_OK)
        return result;

    /* 上电后先软复位，保证寄存器处于已知状态。 */
    result = ICM42688_WriteRegister(ICM42688_DEVICE_CONFIG, 0x01);
    if (result != ICM42688_OK)
        return result;

    /* The datasheet requires at least 1 ms after SOFT_RESET_CONFIG. */
    delay_ms(2);

    /* WHO_AM_I 应为 0x47；读错通常意味着接口、片选或地址配置有问题。 */
    result = ICM42688_ReadRegister(ICM42688_WHO_AM_I, &who_am_i);
    if (result != ICM42688_OK)
        return result;
    if (who_am_i != ICM42688_ID)
        return ICM42688_ERR_WHO_AM_I;

    /* 设置量程和输出数据率，再打开温度、加速度和陀螺仪低噪声模式。 */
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

/*
* 功能：初始化 ICM42688 所使用的 SPI 或 I2C 接口，并完成芯片配置。
* 返回：初始化状态；失败时上层不应继续使用传感器数据。
*/
int8_t ICM42688_Init(void)
{
#if (ICM42688_INTERFACE == ICM42688_INTERFACE_SPI)
    /* SPI2 使用 PA2 作为软件片选，空闲时必须保持高电平。 */
    SPI2_Init();
    ICM42688_SPI_CS = 1;
#else
    IIC_Init();
#endif

    delay_ms(1);
    return bsp_Icm42688RegCfg();
}

/* 功能：兼容旧工程命名的初始化入口，实际调用 ICM42688_Init。 */
int8_t bsp_Icm42688Init(void)
{
    return ICM42688_Init();
}

/*
 * 功能：一次读取加速度和陀螺仪的 6 轴 16 位原始数据。
 * 参数：accel 和 gyro 分别返回原始 XYZ 数据，单位为 ADC counts。
 * 返回：ICM42688_OK 表示读取成功。
 */
int8_t ICM42688_ReadRawData(icm42688RawData_t *accel,
                            icm42688RawData_t *gyro)
{
    uint8_t buffer[12];
    int8_t result;

    if ((accel == 0) || (gyro == 0))
        return ICM42688_ERR_ARGUMENT;

    /* 从 ACCEL_DATA_X1 连续读取 12 字节，布局依次为加速度和陀螺仪 XYZ。 */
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

/* 功能：只读取加速度计 XYZ 原始数据，不做单位换算。 */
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

/* 功能：只读取陀螺仪 XYZ 原始数据，不做单位换算。 */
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

/*
 * 功能：读取一帧 6 轴数据并换算成姿态算法需要的物理单位。
 * 输出：加速度为 mg，角速度为 deg/s；同时过滤数据手册规定的无效值。
 */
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

    /* -32768 是数据手册约定的无效值，不能送入姿态算法。 */
    if ((accel_raw.x == ICM42688_INVALID_DATA) ||
        (accel_raw.y == ICM42688_INVALID_DATA) ||
        (accel_raw.z == ICM42688_INVALID_DATA) ||
        (gyro_raw.x == ICM42688_INVALID_DATA) ||
        (gyro_raw.y == ICM42688_INVALID_DATA) ||
        (gyro_raw.z == ICM42688_INVALID_DATA))
        return ICM42688_ERR_INVALID_DATA;

    /* 输出单位：加速度 mg，陀螺仪 deg/s。 */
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

    /* 功能：读取芯片温度并按数据手册公式换算成摄氏度。 */
    raw_temperature = icm42688_decode_int16(buffer[0], buffer[1]);
    *temperature_c = ((float)raw_temperature / 132.48f) + 25.0f;
    return ICM42688_OK;
}

/* 功能：兼容旧工程接口，读取温度并取整为摄氏度。 */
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
