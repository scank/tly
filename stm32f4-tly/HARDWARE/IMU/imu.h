#ifndef __IMU_H
#define __IMU_H

#include <stdint.h>

#define IMU_OK              ((int8_t)0)
#define IMU_ERR_NOT_READY   ((int8_t)-10)

/* Initialize ICM42688, calibrate the stationary gyro bias and reset AHRS. */
int8_t IMU_Init(void);

/* Read one ICM42688 sample and update the current six-axis attitude. */
int8_t IMU_Update(void);

/* Return roll, pitch and yaw in degrees. Yaw is gyro-integrated for now. */
void IMU_GetAngles(float *roll, float *pitch, float *yaw);

/* Print the current attitude at the module's configured output interval. */
void IMU_PrintAngles(void);

#endif
