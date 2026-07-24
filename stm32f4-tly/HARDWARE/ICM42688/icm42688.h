#ifndef __ICM42688_H
#define __ICM42688_H

#include <stdint.h>

/* Select the bus used by the driver. The current F4 board defaults to SPI2. */
#define ICM42688_INTERFACE_SPI 1
#define ICM42688_INTERFACE_IIC 2

#ifndef ICM42688_INTERFACE
#define ICM42688_INTERFACE ICM42688_INTERFACE_SPI
// #define ICM42688_INTERFACE ICM42688_INTERFACE_IIC
#endif

#if (ICM42688_INTERFACE != ICM42688_INTERFACE_SPI) && \
    (ICM42688_INTERFACE != ICM42688_INTERFACE_IIC)
#error "ICM42688_INTERFACE must be ICM42688_INTERFACE_SPI or ICM42688_INTERFACE_IIC"
#endif

#if (ICM42688_INTERFACE == ICM42688_INTERFACE_SPI)
#include "sys.h"

/* The existing stm32f4-tly SPI2 driver uses PA2 as the ICM chip select. */
#ifndef ICM42688_SPI_CS
#define ICM42688_SPI_CS PAout(2)
#endif
#endif

/* ICM42688-P uses 0x68 or 0x69 as its 7-bit I2C address. */
#ifndef ICM42688_I2C_ADDRESS_7BIT
#define ICM42688_I2C_ADDRESS_7BIT ((uint8_t)0x69)
#endif
#define ICM42688_I2C_ADDRESS \
    ((uint8_t)(ICM42688_I2C_ADDRESS_7BIT << 1))
/* Compatibility name used by the supplied reference drivers. */
#define ICM42688_ADDRESS ICM42688_I2C_ADDRESS

/* User bank 0 registers. */
#define ICM42688_DEVICE_CONFIG             ((uint8_t)0x11)
#define ICM42688_DRIVE_CONFIG              ((uint8_t)0x13)
#define ICM42688_INT_CONFIG                ((uint8_t)0x14)
#define ICM42688_FIFO_CONFIG               ((uint8_t)0x16)
#define ICM42688_TEMP_DATA1                ((uint8_t)0x1D)
#define ICM42688_TEMP_DATA0                ((uint8_t)0x1E)
#define ICM42688_ACCEL_DATA_X1             ((uint8_t)0x1F)
#define ICM42688_ACCEL_DATA_X0             ((uint8_t)0x20)
#define ICM42688_ACCEL_DATA_Y1             ((uint8_t)0x21)
#define ICM42688_ACCEL_DATA_Y0             ((uint8_t)0x22)
#define ICM42688_ACCEL_DATA_Z1             ((uint8_t)0x23)
#define ICM42688_ACCEL_DATA_Z0             ((uint8_t)0x24)
#define ICM42688_GYRO_DATA_X1              ((uint8_t)0x25)
#define ICM42688_GYRO_DATA_X0              ((uint8_t)0x26)
#define ICM42688_GYRO_DATA_Y1              ((uint8_t)0x27)
#define ICM42688_GYRO_DATA_Y0              ((uint8_t)0x28)
#define ICM42688_GYRO_DATA_Z1              ((uint8_t)0x29)
#define ICM42688_GYRO_DATA_Z0              ((uint8_t)0x2A)
#define ICM42688_INT_STATUS                ((uint8_t)0x2D)
#define ICM42688_SIGNAL_PATH_RESET         ((uint8_t)0x4B)
#define ICM42688_INTF_CONFIG0              ((uint8_t)0x4C)
#define ICM42688_INTF_CONFIG1              ((uint8_t)0x4D)
#define ICM42688_PWR_MGMT0                 ((uint8_t)0x4E)
#define ICM42688_GYRO_CONFIG0              ((uint8_t)0x4F)
#define ICM42688_ACCEL_CONFIG0             ((uint8_t)0x50)
#define ICM42688_GYRO_CONFIG1              ((uint8_t)0x51)
#define ICM42688_GYRO_ACCEL_CONFIG0        ((uint8_t)0x52)
#define ICM42688_ACCEL_CONFIG1             ((uint8_t)0x53)
#define ICM42688_INT_CONFIG1               ((uint8_t)0x64)
#define ICM42688_INT_SOURCE0               ((uint8_t)0x65)
#define ICM42688_WHO_AM_I                  ((uint8_t)0x75)
#define ICM42688_REG_BANK_SEL              ((uint8_t)0x76)

/* User bank 1 registers used when the serial interface is changed. */
#define ICM42688_INTF_CONFIG4              ((uint8_t)0x7A)
#define ICM42688_INTF_CONFIG5              ((uint8_t)0x7B)
#define ICM42688_INTF_CONFIG6              ((uint8_t)0x7C)

/* Full-scale selection values for ACCEL_CONFIG0[7:5]. */
#define AFS_2G                             ((uint8_t)0x03)
#define AFS_4G                             ((uint8_t)0x02)
#define AFS_8G                             ((uint8_t)0x01)
#define AFS_16G                            ((uint8_t)0x00)

/* Full-scale selection values for GYRO_CONFIG0[7:5]. */
#define GFS_2000DPS                        ((uint8_t)0x00)
#define GFS_1000DPS                        ((uint8_t)0x01)
#define GFS_500DPS                         ((uint8_t)0x02)
#define GFS_250DPS                         ((uint8_t)0x03)
#define GFS_125DPS                         ((uint8_t)0x04)
#define GFS_62_5DPS                        ((uint8_t)0x05)
#define GFS_31_25DPS                       ((uint8_t)0x06)
#define GFS_15_625DPS                      ((uint8_t)0x07)
/* Compatibility with the spelling used by the supplied reference driver. */
#define GFS_15_125DPS                      GFS_15_625DPS

/* ODR selection values for ACCEL_CONFIG0[3:0] and GYRO_CONFIG0[3:0]. */
#define AODR_8000Hz                        ((uint8_t)0x03)
#define AODR_4000Hz                        ((uint8_t)0x04)
#define AODR_2000Hz                        ((uint8_t)0x05)
#define AODR_1000Hz                        ((uint8_t)0x06)
#define AODR_200Hz                         ((uint8_t)0x07)
#define AODR_100Hz                         ((uint8_t)0x08)
#define AODR_50Hz                          ((uint8_t)0x09)
#define AODR_25Hz                          ((uint8_t)0x0A)
#define AODR_12_5Hz                        ((uint8_t)0x0B)
#define AODR_6_25Hz                        ((uint8_t)0x0C)
#define AODR_3_125Hz                       ((uint8_t)0x0D)
#define AODR_1_5625Hz                      ((uint8_t)0x0E)
#define AODR_500Hz                         ((uint8_t)0x0F)

#define GODR_8000Hz                        AODR_8000Hz
#define GODR_4000Hz                        AODR_4000Hz
#define GODR_2000Hz                        AODR_2000Hz
#define GODR_1000Hz                        AODR_1000Hz
#define GODR_200Hz                         AODR_200Hz
#define GODR_100Hz                         AODR_100Hz
#define GODR_50Hz                          AODR_50Hz
#define GODR_25Hz                          AODR_25Hz
#define GODR_12_5Hz                        AODR_12_5Hz
#define GODR_500Hz                         AODR_500Hz

#define ICM42688_ID                        ((uint8_t)0x47)
#define ICM42688_DATA_READY_MASK           ((uint8_t)0x08)
#define ICM42688_INVALID_DATA              ((int16_t)-32768)

/* Defaults are suitable for reading the sensor at 100 Hz. */
#ifndef ICM42688_DEFAULT_ACCEL_FS
#define ICM42688_DEFAULT_ACCEL_FS          AFS_4G
#endif
#ifndef ICM42688_DEFAULT_GYRO_FS
#define ICM42688_DEFAULT_GYRO_FS           GFS_1000DPS
#endif
#ifndef ICM42688_DEFAULT_ACCEL_ODR
#define ICM42688_DEFAULT_ACCEL_ODR         AODR_100Hz
#endif
#ifndef ICM42688_DEFAULT_GYRO_ODR
#define ICM42688_DEFAULT_GYRO_ODR          GODR_100Hz
#endif

typedef struct
{
    int16_t x;
    int16_t y;
    int16_t z;
} icm42688RawData_t;

/* Acceleration is returned in mg; gyro is returned in degrees per second. */
typedef struct
{
    float x;
    float y;
    float z;
} icm42688RealData_t;

typedef enum
{
    ICM42688_OK = 0,
    ICM42688_ERR_ARGUMENT = -1,
    ICM42688_ERR_BUS = -2,
    ICM42688_ERR_WHO_AM_I = -3,
    ICM42688_ERR_INVALID_DATA = -4
} icm42688_status_t;

int8_t ICM42688_Init(void);
int8_t ICM42688_SelectBank(uint8_t bank);
int8_t ICM42688_ReadRegister(uint8_t reg, uint8_t *value);
int8_t ICM42688_ReadRegisters(uint8_t reg, uint8_t *buffer, uint8_t length);
int8_t ICM42688_WriteRegister(uint8_t reg, uint8_t value);
int8_t ICM42688_SetConfig(uint8_t accel_fs, uint8_t gyro_fs,
                          uint8_t accel_odr, uint8_t gyro_odr);
int8_t ICM42688_ReadRawData(icm42688RawData_t *accel,
                            icm42688RawData_t *gyro);
int8_t ICM42688_ReadTemperature(float *temperature_c);

/* API names kept compatible with the supplied ICM42688 examples. */
int8_t bsp_Icm42688Init(void);
int8_t bsp_Icm42688RegCfg(void);
float bsp_Icm42688GetAres(uint8_t accel_fs);
float bsp_Icm42688GetGres(uint8_t gyro_fs);
int8_t bsp_IcmGetTemperature(int16_t *temperature_c);
int8_t bsp_IcmGetAccelerometer(icm42688RawData_t *accel);
int8_t bsp_IcmGetGyroscope(icm42688RawData_t *gyro);
int8_t bsp_IcmGetRawData(icm42688RealData_t *accel,
                         icm42688RealData_t *gyro);

#endif
