#ifndef __MMC5603_H
#define __MMC5603_H

#include "stm32f4xx_conf.h"

/*
 * MMC5603 is kept on a separate hardware I2C bus so the existing software
 * I2C/SPI drivers used by the ICM42688 are not reconfigured by this driver.
 * The defaults use I2C3: PA8=SCL and PC9=SDA.
 * External pull-up resistors are still required on both I2C lines.
 */
#ifndef MMC5603_I2C
#define MMC5603_I2C                     I2C3
#endif

#ifndef MMC5603_I2C_RCC
#define MMC5603_I2C_RCC                  RCC_APB1Periph_I2C3
#endif

#ifndef MMC5603_I2C_GPIO_RCC
#define MMC5603_I2C_GPIO_RCC             (RCC_AHB1Periph_GPIOA | RCC_AHB1Periph_GPIOC)
#endif

#ifndef MMC5603_SCL_GPIO_PORT
#define MMC5603_SCL_GPIO_PORT            GPIOA
#endif

#ifndef MMC5603_SCL_GPIO_PIN
#define MMC5603_SCL_GPIO_PIN             GPIO_Pin_8
#endif

#ifndef MMC5603_SCL_GPIO_PIN_SOURCE
#define MMC5603_SCL_GPIO_PIN_SOURCE      GPIO_PinSource8
#endif

#ifndef MMC5603_SDA_GPIO_PORT
#define MMC5603_SDA_GPIO_PORT            GPIOC
#endif

#ifndef MMC5603_SDA_GPIO_PIN
#define MMC5603_SDA_GPIO_PIN             GPIO_Pin_9
#endif

#ifndef MMC5603_SDA_GPIO_PIN_SOURCE
#define MMC5603_SDA_GPIO_PIN_SOURCE      GPIO_PinSource9
#endif

#ifndef MMC5603_I2C_GPIO_AF
#define MMC5603_I2C_GPIO_AF              GPIO_AF_I2C3
#endif

#ifndef MMC5603_I2C_CLOCK_SPEED
#define MMC5603_I2C_CLOCK_SPEED          ((uint32_t)100000)
#endif

#ifndef MMC5603_I2C_TIMEOUT
#define MMC5603_I2C_TIMEOUT              ((uint32_t)100000)
#endif

#ifndef MMC5603_I2C_ADDRESS
#define MMC5603_I2C_ADDRESS              ((uint8_t)0x30)
#endif

#define MMC5603_PRODUCT_ID_VALUE         ((uint8_t)0x10)
#define MMC5603_MAG_CENTER_CODE          ((uint32_t)524288)
#define MMC5603_MAG_UT_PER_LSB           (0.00625f)
#define MMC5603_MEAS_TIMEOUT_MS          ((uint16_t)20)

/* MMC5603 register map. */
#define MMC5603_REG_XOUT0                ((uint8_t)0x00)
#define MMC5603_REG_TEMP                 ((uint8_t)0x09)
#define MMC5603_REG_STATUS               ((uint8_t)0x18)
#define MMC5603_REG_ODR                  ((uint8_t)0x1A)
#define MMC5603_REG_CTRL0                ((uint8_t)0x1B)
#define MMC5603_REG_CTRL1                ((uint8_t)0x1C)
#define MMC5603_REG_CTRL2                ((uint8_t)0x1D)
#define MMC5603_REG_PRODUCT_ID           ((uint8_t)0x39)

/* CTRL0 write bits. */
#define MMC5603_CTRL0_TM_M               ((uint8_t)0x01)
#define MMC5603_CTRL0_TM_T               ((uint8_t)0x02)
#define MMC5603_CTRL0_DO_SET             ((uint8_t)0x08)
#define MMC5603_CTRL0_DO_RESET           ((uint8_t)0x10)
#define MMC5603_CTRL0_AUTO_SR_EN         ((uint8_t)0x20)
#define MMC5603_CTRL0_CMM_FREQ_EN        ((uint8_t)0x80)

/* CTRL2 bits. */
#define MMC5603_CTRL2_PRD_SET_MASK       ((uint8_t)0x07)
#define MMC5603_CTRL2_EN_PRD_SET         ((uint8_t)0x08)
#define MMC5603_CTRL2_CMM_EN             ((uint8_t)0x10)
#define MMC5603_CTRL2_HPOWER             ((uint8_t)0x80)

/* STATUS bits. */
#define MMC5603_STATUS_MEAS_M_DONE       ((uint8_t)0x40)
#define MMC5603_STATUS_MEAS_T_DONE       ((uint8_t)0x80)

typedef enum
{
    MMC5603_OK = 0,
    MMC5603_ERR_ARGUMENT = -1,
    MMC5603_ERR_I2C = -2,
    MMC5603_ERR_TIMEOUT = -3,
    MMC5603_ERR_DEVICE_ID = -4,
    MMC5603_ERR_NOT_READY = -5,
    MMC5603_ERR_CONTINUOUS = -6
} mmc5603_status_t;

typedef enum
{
    MMC5603_BW_00 = 0,
    MMC5603_BW_01 = 1,
    MMC5603_BW_10 = 2,
    MMC5603_BW_11 = 3
} mmc5603_bandwidth_t;

typedef struct
{
    uint32_t x_raw;
    uint32_t y_raw;
    uint32_t z_raw;

    /* Signed values after subtracting the 20-bit null-field code. */
    int32_t x;
    int32_t y;
    int32_t z;

    /* Magnetic field in microtesla. */
    float x_uT;
    float y_uT;
    float z_uT;
} mmc5603_mag_data_t;

mmc5603_status_t MMC5603_Init(void);
mmc5603_status_t MMC5603_Reset(void);
mmc5603_status_t MMC5603_MagnetSetReset(void);
mmc5603_status_t MMC5603_SetBandwidth(mmc5603_bandwidth_t bandwidth);
mmc5603_status_t MMC5603_SetContinuousMode(uint8_t enable, uint16_t odr_hz);
uint8_t MMC5603_IsContinuousMode(void);

mmc5603_status_t MMC5603_ReadRegister(uint8_t reg, uint8_t *value);
mmc5603_status_t MMC5603_WriteRegister(uint8_t reg, uint8_t value);
mmc5603_status_t MMC5603_ReadRegisters(uint8_t reg, uint8_t *buffer, uint8_t length);
mmc5603_status_t MMC5603_ReadStatus(uint8_t *status);
mmc5603_status_t MMC5603_ReadMag(mmc5603_mag_data_t *data);
mmc5603_status_t MMC5603_ReadTemperature(float *temperature_c);

#endif /* __MMC5603_H */
