#include "imu.h"

#include <math.h>
#include <stdint.h>
#include "stm32f4xx.h"
#include "usart.h"
#include "delay.h"
#include "icm42688.h"

#define IMU_PI                         3.14159265358979323846f
#define IMU_RAD_TO_DEG                 (180.0f / IMU_PI)
#define IMU_DEG_TO_RAD                 (IMU_PI / 180.0f)
#define IMU_TWO_KP                     1.0f
#define IMU_TWO_KI                     0.1f
#define IMU_ACCEL_MIN_MG               700.0f
#define IMU_ACCEL_MAX_MG               1300.0f
#define IMU_GYRO_CALIBRATION_SAMPLES   ((uint16_t)200)
#define IMU_CALIBRATION_DELAY_MS       ((uint16_t)10)
#define IMU_PRINT_DIVIDER              ((uint8_t)10)

typedef struct
{
    float q0;
    float q1;
    float q2;
    float q3;
    float integral_fb_x;
    float integral_fb_y;
    float integral_fb_z;
} imu_ahrs_state_t;

static imu_ahrs_state_t imu_ahrs;
static float imu_gyro_bias[3];
static uint8_t imu_ready;
static uint8_t imu_angle_print_divider;
static uint8_t imu_angle_print_pending;
static uint8_t imu_time_initialized;
static uint32_t imu_last_cycle;

static void imu_ahrs_init(imu_ahrs_state_t *state)
{
    state->q0 = 1.0f;
    state->q1 = 0.0f;
    state->q2 = 0.0f;
    state->q3 = 0.0f;
    state->integral_fb_x = 0.0f;
    state->integral_fb_y = 0.0f;
    state->integral_fb_z = 0.0f;
}

static void imu_set_attitude_from_accel(imu_ahrs_state_t *state,
                                        float ax, float ay, float az)
{
    float roll;
    float pitch;
    float norm;
    float cr;
    float sr;
    float cp;
    float sp;

    norm = (float)sqrt(ax * ax + ay * ay + az * az);
    if (norm < 1.0f)
        return;

    roll = (float)atan2(ay, az);
    pitch = (float)atan2(-ax, (float)sqrt(ay * ay + az * az));

    cr = (float)cos(roll * 0.5f);
    sr = (float)sin(roll * 0.5f);
    cp = (float)cos(pitch * 0.5f);
    sp = (float)sin(pitch * 0.5f);

    state->q0 = cr * cp;
    state->q1 = sr * cp;
    state->q2 = cr * sp;
    state->q3 = -sr * sp;
}

static int8_t imu_calibrate_gyro(float gyro_bias[3], float accel_average[3])
{
    uint16_t sample;
    uint16_t valid_samples;
    icm42688RealData_t accel;
    icm42688RealData_t gyro;
    float gyro_sum[3];
    float accel_sum[3];

    valid_samples = 0;
    gyro_sum[0] = 0.0f;
    gyro_sum[1] = 0.0f;
    gyro_sum[2] = 0.0f;
    accel_sum[0] = 0.0f;
    accel_sum[1] = 0.0f;
    accel_sum[2] = 0.0f;

    for (sample = 0; sample < IMU_GYRO_CALIBRATION_SAMPLES; sample++)
    {
        if (bsp_IcmGetRawData(&accel, &gyro) == ICM42688_OK)
        {
            gyro_sum[0] += gyro.x;
            gyro_sum[1] += gyro.y;
            gyro_sum[2] += gyro.z;
            accel_sum[0] += accel.x;
            accel_sum[1] += accel.y;
            accel_sum[2] += accel.z;
            valid_samples++;
        }
        delay_ms(IMU_CALIBRATION_DELAY_MS);
    }

    if (valid_samples < (IMU_GYRO_CALIBRATION_SAMPLES / 2))
        return -1;

    gyro_bias[0] = gyro_sum[0] / (float)valid_samples;
    gyro_bias[1] = gyro_sum[1] / (float)valid_samples;
    gyro_bias[2] = gyro_sum[2] / (float)valid_samples;
    accel_average[0] = accel_sum[0] / (float)valid_samples;
    accel_average[1] = accel_sum[1] / (float)valid_samples;
    accel_average[2] = accel_sum[2] / (float)valid_samples;

    return 0;
}

static void imu_update_6dof(imu_ahrs_state_t *state,
                            float gx, float gy, float gz,
                            float ax, float ay, float az,
                            float dt)
{
    float accel_norm;
    float q0;
    float q1;
    float q2;
    float q3;
    float vx;
    float vy;
    float vz;
    float ex;
    float ey;
    float ez;
    float quaternion_norm;
    float half_dt;

    accel_norm = (float)sqrt(ax * ax + ay * ay + az * az);
    q0 = state->q0;
    q1 = state->q1;
    q2 = state->q2;
    q3 = state->q3;

    /* Ignore linear acceleration when correcting roll and pitch. */
    if ((accel_norm > IMU_ACCEL_MIN_MG) &&
        (accel_norm < IMU_ACCEL_MAX_MG))
    {
        ax /= accel_norm;
        ay /= accel_norm;
        az /= accel_norm;

        vx = 2.0f * (q1 * q3 - q0 * q2);
        vy = 2.0f * (q0 * q1 + q2 * q3);
        vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;

        ex = ay * vz - az * vy;
        ey = az * vx - ax * vz;
        ez = ax * vy - ay * vx;

        state->integral_fb_x += IMU_TWO_KI * ex * dt;
        state->integral_fb_y += IMU_TWO_KI * ey * dt;
        state->integral_fb_z += IMU_TWO_KI * ez * dt;

        if (state->integral_fb_x > 0.5f)
            state->integral_fb_x = 0.5f;
        if (state->integral_fb_x < -0.5f)
            state->integral_fb_x = -0.5f;
        if (state->integral_fb_y > 0.5f)
            state->integral_fb_y = 0.5f;
        if (state->integral_fb_y < -0.5f)
            state->integral_fb_y = -0.5f;
        if (state->integral_fb_z > 0.5f)
            state->integral_fb_z = 0.5f;
        if (state->integral_fb_z < -0.5f)
            state->integral_fb_z = -0.5f;

        gx += IMU_TWO_KP * ex + state->integral_fb_x;
        gy += IMU_TWO_KP * ey + state->integral_fb_y;
        gz += IMU_TWO_KP * ez + state->integral_fb_z;
    }

    half_dt = 0.5f * dt;
    state->q0 += (-q1 * gx - q2 * gy - q3 * gz) * half_dt;
    state->q1 += (q0 * gx + q2 * gz - q3 * gy) * half_dt;
    state->q2 += (q0 * gy - q1 * gz + q3 * gx) * half_dt;
    state->q3 += (q0 * gz + q1 * gy - q2 * gx) * half_dt;

    quaternion_norm = (float)sqrt(state->q0 * state->q0 +
                                  state->q1 * state->q1 +
                                  state->q2 * state->q2 +
                                  state->q3 * state->q3);
    if (quaternion_norm > 0.0f)
    {
        state->q0 /= quaternion_norm;
        state->q1 /= quaternion_norm;
        state->q2 /= quaternion_norm;
        state->q3 /= quaternion_norm;
    }
}

static void imu_get_angles(const imu_ahrs_state_t *state,
                           float *roll, float *pitch, float *yaw)
{
    float sin_pitch;

    *roll = (float)atan2(2.0f * (state->q0 * state->q1 +
                                 state->q2 * state->q3),
                         1.0f - 2.0f * (state->q1 * state->q1 +
                                         state->q2 * state->q2)) *
            IMU_RAD_TO_DEG;

    sin_pitch = 2.0f * (state->q0 * state->q2 - state->q3 * state->q1);
    if (sin_pitch > 1.0f)
        sin_pitch = 1.0f;
    if (sin_pitch < -1.0f)
        sin_pitch = -1.0f;
    *pitch = (float)asin(sin_pitch) * IMU_RAD_TO_DEG;

    *yaw = (float)atan2(2.0f * (state->q0 * state->q3 +
                                state->q1 * state->q2),
                        1.0f - 2.0f * (state->q2 * state->q2 +
                                        state->q3 * state->q3)) *
           IMU_RAD_TO_DEG;
    if (*yaw < 0.0f)
        *yaw += 360.0f;
}

static void imu_timer_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    imu_last_cycle = 0;
    imu_time_initialized = 0;
}

static float imu_get_dt(void)
{
    uint32_t now_cycle;
    uint32_t cycle_delta;
    float dt;

    now_cycle = DWT->CYCCNT;
    if (imu_time_initialized == 0)
    {
        imu_time_initialized = 1;
        imu_last_cycle = now_cycle;
        return 0.01f;
    }

    cycle_delta = now_cycle - imu_last_cycle;
    imu_last_cycle = now_cycle;
    if (SystemCoreClock == 0)
        return 0.01f;

    dt = (float)cycle_delta / (float)SystemCoreClock;
    if (dt < 0.001f)
        dt = 0.001f;
    if (dt > 0.05f)
        dt = 0.05f;
    return dt;
}

static long imu_angle_to_centidegree(float angle)
{
    if (angle >= 0.0f)
        return (long)(angle * 100.0f + 0.5f);
    return (long)(angle * 100.0f - 0.5f);
}

static void imu_print_angle(float angle)
{
    long value;

    value = imu_angle_to_centidegree(angle);
    if (value < 0)
    {
        printf("-");
        value = -value;
    }
    printf("%ld.%02ld", value / 100, value % 100);
}

int8_t IMU_Init(void)
{
    int8_t status;
    int8_t calibration_status;
    float accel_average[3];

    imu_ready = 0;
    imu_angle_print_divider = 0;
    imu_angle_print_pending = 0;
    imu_gyro_bias[0] = 0.0f;
    imu_gyro_bias[1] = 0.0f;
    imu_gyro_bias[2] = 0.0f;
    imu_ahrs_init(&imu_ahrs);

    status = bsp_Icm42688Init();
    if (status != ICM42688_OK)
    {
        printf("ICM42688 init failed: %d\r\n", (int)status);
        return status;
    }

    printf("ICM42688 ready, keep still for gyro calibration\r\n");
    calibration_status = imu_calibrate_gyro(imu_gyro_bias, accel_average);
    if (calibration_status == 0)
    {
        imu_set_attitude_from_accel(&imu_ahrs,
                                    accel_average[0],
                                    accel_average[1],
                                    accel_average[2]);
        printf("ICM gyro bias X=%ld Y=%ld Z=%ld (0.01 deg/s)\r\n",
               (long)(imu_gyro_bias[0] * 100.0f),
               (long)(imu_gyro_bias[1] * 100.0f),
               (long)(imu_gyro_bias[2] * 100.0f));
    }
    else
    {
        /* Keep the sensor usable when only the startup calibration times out. */
        printf("ICM gyro calibration failed, using zero bias\r\n");
    }

    imu_timer_init();
    imu_ready = 1;
    return IMU_OK;
}

int8_t IMU_Update(void)
{
    int8_t status;
    icm42688RealData_t accel;
    icm42688RealData_t gyro;
    float dt;

    if (imu_ready == 0)
        return IMU_ERR_NOT_READY;

    status = bsp_IcmGetRawData(&accel, &gyro);
    if (status != ICM42688_OK)
        return status;

    dt = imu_get_dt();
    imu_update_6dof(&imu_ahrs,
                    (gyro.x - imu_gyro_bias[0]) * IMU_DEG_TO_RAD,
                    (gyro.y - imu_gyro_bias[1]) * IMU_DEG_TO_RAD,
                    (gyro.z - imu_gyro_bias[2]) * IMU_DEG_TO_RAD,
                    accel.x, accel.y, accel.z, dt);

    imu_angle_print_divider++;
    if (imu_angle_print_divider >= IMU_PRINT_DIVIDER)
    {
        imu_angle_print_divider = 0;
        imu_angle_print_pending = 1;
    }

    return IMU_OK;
}

void IMU_GetAngles(float *roll, float *pitch, float *yaw)
{
    if ((roll == 0) || (pitch == 0) || (yaw == 0))
        return;

    imu_get_angles(&imu_ahrs, roll, pitch, yaw);
}

void IMU_PrintAngles(void)
{
    float roll;
    float pitch;
    float yaw;

    if (imu_angle_print_pending == 0)
        return;

    imu_angle_print_pending = 0;
    IMU_GetAngles(&roll, &pitch, &yaw);
    printf("ICM42688 ROLL=");
    imu_print_angle(roll);
    printf(" PITCH=");
    imu_print_angle(pitch);
    printf(" YAW=");
    imu_print_angle(yaw);
    printf(" deg\r\n");
}
