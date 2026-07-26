#ifndef __IMU_H
#define __IMU_H

#include <stdint.h>

#define IMU_OK              ((int8_t)0)
#define IMU_ERR_NOT_READY   ((int8_t)-10)

/*
 * 磁力计校准模型：先减去硬铁偏置，再乘以软铁校准矩阵。
 * hard_iron 单位为 uT，soft_iron 通常接近单位矩阵。
 */
typedef struct
{
    float hard_iron[3];
    float soft_iron[3][3];
} imu_mag_calibration_t;

/* Initialize ICM42688, calibrate the stationary gyro bias and reset AHRS. */
int8_t IMU_Init(void);

/* Read one ICM42688 sample and update the current six-axis attitude. */
int8_t IMU_Update(void);

/* Return roll, pitch and fused yaw in degrees. Yaw is relative to startup heading. */
void IMU_GetAngles(float *roll, float *pitch, float *yaw);

/* Print the current attitude at the module's configured output interval. */
void IMU_PrintAngles(void);

/* Enable or disable MMC5603 updates used by the yaw EKF. */
void IMU_SetMagnetometerEnabled(uint8_t enable);

/* Apply hard-iron and soft-iron calibration to subsequent MMC5603 samples. */
void IMU_SetMagCalibration(const imu_mag_calibration_t *calibration);

/* Return the latest calibrated magnetic field in uT. */
void IMU_GetMagneticField(float *x_uT, float *y_uT, float *z_uT);

/* Return non-zero when the latest magnetic sample passed the validity gate. */
uint8_t IMU_IsMagnetometerValid(void);

#endif
