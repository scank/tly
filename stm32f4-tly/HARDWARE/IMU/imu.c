#include "imu.h"

#include <math.h>
#include <stdint.h>
#include "stm32f4xx.h"
#include "usart.h"
#include "delay.h"
#include "icm42688.h"
#include "mmc5603.h"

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

/* 磁力计每两帧更新一次，避免在 100 Hz 姿态任务中给 I2C 总线过大压力。 */
#define IMU_MAG_UPDATE_DIVIDER         ((uint8_t)2)
#define IMU_MAG_MIN_FIELD_UT           (10.0f)
#define IMU_MAG_MAX_FIELD_UT           (150.0f)
#define IMU_MAG_MIN_HORIZONTAL_UT      (5.0f)
#define IMU_MAG_FIELD_RATIO_MIN        (0.40f)
#define IMU_MAG_FIELD_RATIO_MAX        (1.60f)

/* 航向 EKF 参数：磁场异常时会被门限拒绝，参数可按实际噪声继续整定。 */
#define IMU_EKF_GYRO_NOISE_DPS         (0.50f)
#define IMU_EKF_BIAS_WALK_DPS          (0.01f)
#define IMU_EKF_MAG_NOISE_DEG          (6.0f)
#define IMU_EKF_INITIAL_YAW_STD_DEG    (30.0f)
#define IMU_EKF_INITIAL_BIAS_STD_DPS   (1.0f)

/* 若磁力计与 ICM42688 的安装方向相反，可将该宏改为 -1.0f。 */
#ifndef IMU_MAG_HEADING_SIGN
#define IMU_MAG_HEADING_SIGN            (1.0f)
#endif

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

/* 两状态误差 EKF：状态为 [yaw, gyro_z_bias]，单位分别为 rad、rad/s。 */
typedef struct
{
    float yaw_rad;
    float gyro_bias_rad_s;
    float p00;
    float p01;
    float p10;
    float p11;
} imu_yaw_ekf_state_t;

static imu_ahrs_state_t imu_ahrs;
static imu_yaw_ekf_state_t imu_yaw_ekf;
static float imu_gyro_bias[3];
static imu_mag_calibration_t imu_mag_calibration =
{
    {0.0f, 0.0f, 0.0f},
    {{1.0f, 0.0f, 0.0f},
     {0.0f, 1.0f, 0.0f},
     {0.0f, 0.0f, 1.0f}}
};
static float imu_mag_last[3];
static float imu_mag_field_reference;
static float imu_yaw_reference_rad;
static uint8_t imu_ready;
static uint8_t imu_mag_enabled;
static uint8_t imu_mag_initialized;
static uint8_t imu_mag_reference_valid;
static uint8_t imu_mag_sample_divider;
static uint8_t imu_mag_valid;
static uint8_t imu_angle_print_divider;
static uint8_t imu_angle_print_pending;
static uint8_t imu_time_initialized;
static uint32_t imu_last_cycle;

/*
 * 功能：把 AHRS 状态恢复为初始姿态。
 * 说明：四元数初始为单位姿态，积分反馈项也必须清零。
 */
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

/* 将角度限制到 [-pi, pi]，专门用于磁力计航向创新计算。 */
static float imu_wrap_pi(float angle)
{
    while (angle > IMU_PI)
        angle -= 2.0f * IMU_PI;
    while (angle < -IMU_PI)
        angle += 2.0f * IMU_PI;
    return angle;
}

/* 将角度限制到 [0, 2*pi)，用于最终输出。 */
static float imu_wrap_2pi(float angle)
{
    while (angle >= 2.0f * IMU_PI)
        angle -= 2.0f * IMU_PI;
    while (angle < 0.0f)
        angle += 2.0f * IMU_PI;
    return angle;
}

/* 初始化航向误差 EKF，启动时不预设磁北方向。 */
static void imu_yaw_ekf_init(imu_yaw_ekf_state_t *state)
{
    float yaw_std;
    float bias_std;

    yaw_std = IMU_EKF_INITIAL_YAW_STD_DEG * IMU_DEG_TO_RAD;
    bias_std = IMU_EKF_INITIAL_BIAS_STD_DPS * IMU_DEG_TO_RAD;
    state->yaw_rad = 0.0f;
    state->gyro_bias_rad_s = 0.0f;
    state->p00 = yaw_std * yaw_std;
    state->p01 = 0.0f;
    state->p10 = 0.0f;
    state->p11 = bias_std * bias_std;
}

/*
 * 航向 EKF 预测：陀螺仪提供短时角速度，第二个状态在线估计残余 Z 轴零偏。
 * 这一步即使没有磁力计也能运行；有磁力计时再由测量步骤把长期漂移拉回去。
 */
static void imu_yaw_ekf_predict(imu_yaw_ekf_state_t *state,
                                float gyro_z_rad_s,
                                float dt)
{
    float p00;
    float p01;
    float p10;
    float p11;
    float gyro_noise;
    float bias_walk;

    state->yaw_rad += (gyro_z_rad_s - state->gyro_bias_rad_s) * dt;
    state->yaw_rad = imu_wrap_pi(state->yaw_rad);

    p00 = state->p00;
    p01 = state->p01;
    p10 = state->p10;
    p11 = state->p11;
    gyro_noise = IMU_EKF_GYRO_NOISE_DPS * IMU_DEG_TO_RAD;
    bias_walk = IMU_EKF_BIAS_WALK_DPS * IMU_DEG_TO_RAD;

    /* F = [[1, -dt], [0, 1]]，过程噪声按采样时间累加。 */
    state->p00 = p00 - dt * (p01 + p10) + dt * dt * p11 +
                 gyro_noise * gyro_noise * dt;
    state->p01 = p01 - dt * p11;
    state->p10 = p10 - dt * p11;
    state->p11 = p11 + bias_walk * bias_walk * dt;
}

/* 磁力计航向测量更新，创新先做角度回绕，避免 359/0 度附近产生大跳变。 */
static void imu_yaw_ekf_update(imu_yaw_ekf_state_t *state,
                               float measured_yaw_rad)
{
    float innovation;
    float measurement_noise;
    float innovation_variance;
    float old_p00;
    float old_p01;
    float old_p10;
    float old_p11;
    float gain_yaw;
    float gain_bias;

    innovation = imu_wrap_pi(measured_yaw_rad - state->yaw_rad);
    /* 过大的创新通常来自铁磁干扰、轴向未配置或瞬态磁场，不直接强行校正。 */
    if (fabs(innovation) > (45.0f * IMU_DEG_TO_RAD))
        return;

    measurement_noise = IMU_EKF_MAG_NOISE_DEG * IMU_DEG_TO_RAD;
    measurement_noise *= measurement_noise;
    innovation_variance = state->p00 + measurement_noise;
    if (innovation_variance <= 0.0f)
        return;

    old_p00 = state->p00;
    old_p01 = state->p01;
    old_p10 = state->p10;
    old_p11 = state->p11;
    gain_yaw = old_p00 / innovation_variance;
    gain_bias = old_p10 / innovation_variance;

    state->yaw_rad += gain_yaw * innovation;
    state->yaw_rad = imu_wrap_pi(state->yaw_rad);
    state->gyro_bias_rad_s += gain_bias * innovation;

    state->p00 = (1.0f - gain_yaw) * old_p00;
    state->p01 = (1.0f - gain_yaw) * old_p01;
    state->p10 = old_p10 - gain_bias * old_p00;
    state->p11 = old_p11 - gain_bias * old_p01;
    if (state->p00 < 0.0f)
        state->p00 = 0.0f;
    if (state->p11 < 0.0f)
        state->p11 = 0.0f;
}

/*
 * 功能：利用静止时的重力方向初始化横滚角和俯仰角。
 * 说明：加速度计不能提供绝对航向，因此 yaw 仍从零开始。
 */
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

    /* 静止时加速度主要来自重力，可用它初始化横滚角和俯仰角；航向角无法由加速度确定。 */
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

/*
 * 功能：采集静止样本，计算陀螺仪三轴零偏和平均重力方向。
 * 参数：gyro_bias 返回 deg/s 零偏，accel_average 返回 mg 平均值。
 * 返回：0 表示有效样本足够，-1 表示校准期间读取失败过多。
 */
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

    /* 启动时要求设备保持静止，陀螺仪平均值就是当前温度下的零偏。 */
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

/*
 * 功能：执行一帧六轴 Mahony 姿态更新。
 * 输入：gx/gy/gz 为 rad/s，ax/ay/az 为 mg，dt 为本帧时间间隔（秒）。
 * 作用：陀螺仪负责短时姿态积分，加速度计只约束横滚和俯仰。
 */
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

    /* 这是六轴 Mahony 更新：陀螺仪负责短时积分，加速度只校正横滚/俯仰。 */
    accel_norm = (float)sqrt(ax * ax + ay * ay + az * az);
    q0 = state->q0;
    q1 = state->q1;
    q2 = state->q2;
    q3 = state->q3;

    /* 加速度偏离 1 g 时通常包含运动加速度，暂时关闭重力方向校正。 */
    if ((accel_norm > IMU_ACCEL_MIN_MG) &&
        (accel_norm < IMU_ACCEL_MAX_MG))
    {
        ax /= accel_norm;
        ay /= accel_norm;
        az /= accel_norm;

        vx = 2.0f * (q1 * q3 - q0 * q2);
        vy = 2.0f * (q0 * q1 + q2 * q3);
        vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;

        /* 叉乘得到实测重力方向与四元数预测方向之间的误差。 */
        ex = ay * vz - az * vy;
        ey = az * vx - ax * vz;
        ez = ax * vy - ay * vx;

        /* 积分项可慢慢吸收陀螺零偏，同时限制积分避免 wind-up。 */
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

    /* 将校正后的角速度积分到四元数，并归一化防止数值误差累积。 */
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

/*
 * 功能：把当前四元数转换为 roll、pitch、yaw 角度，输出单位为度。
 * 说明：没有磁力计约束时，yaw 只是陀螺仪积分结果，会随时间漂移。
 */
static void imu_get_angles(const imu_ahrs_state_t *state,
                           float *roll, float *pitch, float *yaw)
{
    float sin_pitch;

    /* 四元数转欧拉角；yaw 目前没有磁力计约束，会随陀螺零偏慢慢漂移。 */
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

    /* yaw 不再直接使用四元数积分结果，而是使用磁力计约束后的 EKF 状态。 */
    *yaw = imu_wrap_2pi(imu_yaw_ekf.yaw_rad - imu_yaw_reference_rad) *
           IMU_RAD_TO_DEG;
}

/* Apply hard-iron offset and soft-iron matrix to one MMC5603 sample. */
static void imu_apply_mag_calibration(const mmc5603_mag_data_t *raw,
                                      float *mx,
                                      float *my,
                                      float *mz)
{
    float x;
    float y;
    float z;

    x = raw->x_uT - imu_mag_calibration.hard_iron[0];
    y = raw->y_uT - imu_mag_calibration.hard_iron[1];
    z = raw->z_uT - imu_mag_calibration.hard_iron[2];

    *mx = imu_mag_calibration.soft_iron[0][0] * x +
          imu_mag_calibration.soft_iron[0][1] * y +
          imu_mag_calibration.soft_iron[0][2] * z;
    *my = imu_mag_calibration.soft_iron[1][0] * x +
          imu_mag_calibration.soft_iron[1][1] * y +
          imu_mag_calibration.soft_iron[1][2] * z;
    *mz = imu_mag_calibration.soft_iron[2][0] * x +
          imu_mag_calibration.soft_iron[2][1] * y +
          imu_mag_calibration.soft_iron[2][2] * z;
}

/* Check magnetic-field validity and calculate a tilt-compensated heading. */
static uint8_t imu_compute_mag_heading(const mmc5603_mag_data_t *raw,
                                        float *heading_rad)
{
    float mx;
    float my;
    float mz;
    float field_norm;
    float roll;
    float pitch;
    float unused_yaw;
    float cr;
    float sr;
    float cp;
    float sp;
    float horizontal_x;
    float horizontal_y;
    float horizontal_norm;

    imu_apply_mag_calibration(raw, &mx, &my, &mz);
    imu_mag_last[0] = mx;
    imu_mag_last[1] = my;
    imu_mag_last[2] = mz;

    field_norm = (float)sqrt(mx * mx + my * my + mz * mz);
    if ((field_norm < IMU_MAG_MIN_FIELD_UT) ||
        (field_norm > IMU_MAG_MAX_FIELD_UT))
        return 0;

    /* Reject only obvious field changes until a full ellipsoid calibration is supplied. */
    if (imu_mag_reference_valid == 0)
    {
        imu_mag_field_reference = field_norm;
        imu_mag_reference_valid = 1;
    }
    else if ((field_norm < imu_mag_field_reference * IMU_MAG_FIELD_RATIO_MIN) ||
             (field_norm > imu_mag_field_reference * IMU_MAG_FIELD_RATIO_MAX))
    {
        return 0;
    }
    else
    {
        /* Slowly follow temperature drift without absorbing short magnetic disturbances. */
        imu_mag_field_reference += 0.01f *
                                   (field_norm - imu_mag_field_reference);
    }

    imu_get_angles(&imu_ahrs, &roll, &pitch, &unused_yaw);
    roll *= IMU_DEG_TO_RAD;
    pitch *= IMU_DEG_TO_RAD;
    cr = (float)cos(roll);
    sr = (float)sin(roll);
    cp = (float)cos(pitch);
    sp = (float)sin(pitch);

    /* Project the body-frame magnetic vector onto the horizontal plane. */
    horizontal_x = mx * cp + my * sr * sp + mz * cr * sp;
    horizontal_y = my * cr - mz * sr;
    horizontal_norm = (float)sqrt(horizontal_x * horizontal_x +
                                   horizontal_y * horizontal_y);
    if (horizontal_norm < IMU_MAG_MIN_HORIZONTAL_UT)
        return 0;

    *heading_rad = (float)atan2(IMU_MAG_HEADING_SIGN * horizontal_y,
                                horizontal_x);
    return 1;
}

/* Use the first valid magnetic heading as startup reference, then update the yaw EKF. */
static void imu_process_mag(const mmc5603_mag_data_t *mag)
{
    float heading_rad;

    if (imu_compute_mag_heading(mag, &heading_rad) == 0)
    {
        imu_mag_valid = 0;
        return;
    }

    imu_mag_valid = 1;
    if (imu_mag_initialized == 0)
    {
        imu_yaw_ekf.yaw_rad = heading_rad;
        imu_yaw_ekf.gyro_bias_rad_s = 0.0f;
        imu_yaw_reference_rad = heading_rad;
        imu_mag_initialized = 1;
        return;
    }

    imu_yaw_ekf_update(&imu_yaw_ekf, heading_rad);
}

/* 功能：开启 Cortex-M4 的 DWT 周期计数器，为姿态算法测量真实 dt。 */
static void imu_timer_init(void)
{
    /* 使用 Cortex-M4 的 DWT 周期计数器测量真实 dt，减少主循环抖动的影响。 */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    imu_last_cycle = 0;
    imu_time_initialized = 0;
}

/*
 * 功能：读取相邻两次 IMU_Update 的时间间隔。
 * 返回：单位为秒，并限制在 1 ms~50 ms，避免异常间隔造成姿态跳变。
 */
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
    /* 对 dt 做限幅，防止调试暂停或一次总线异常导致姿态跳变。 */
    if (dt < 0.001f)
        dt = 0.001f;
    if (dt > 0.05f)
        dt = 0.05f;
    return dt;
}

/* 功能：把浮点角度转换成带符号的百分之一度整数，便于无 printf 浮点支持时输出。 */
static long imu_angle_to_centidegree(float angle)
{
    if (angle >= 0.0f)
        return (long)(angle * 100.0f + 0.5f);
    return (long)(angle * 100.0f - 0.5f);
}

/* 功能：按“整数.两位小数”格式输出一个角度。 */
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

/*
 * 功能：初始化 ICM42688、校准启动时陀螺仪零偏并建立初始姿态。
 * 使用要求：校准期间传感器必须保持静止，否则零偏和初始横滚/俯仰会有误差。
 * 返回：IMU_OK 表示初始化完成。
 */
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
    imu_yaw_ekf_init(&imu_yaw_ekf);
    imu_yaw_reference_rad = 0.0f;
    imu_mag_enabled = 0;
    imu_mag_initialized = 0;
    imu_mag_reference_valid = 0;
    imu_mag_sample_divider = 0;
    imu_mag_valid = 0;
    imu_mag_last[0] = 0.0f;
    imu_mag_last[1] = 0.0f;
    imu_mag_last[2] = 0.0f;

    /* 先初始化 ICM42688，再采集静止样本建立零偏和初始横滚/俯仰。 */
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

/*
 * 功能：读取一帧 ICM42688 数据并更新内部姿态状态。
 * 使用方式：在主循环或定时任务中周期调用，之后可调用 IMU_GetAngles/IMU_PrintAngles。
 * 返回：IMU_OK 表示本帧更新成功。
 */
int8_t IMU_Update(void)
{
    int8_t status;
    icm42688RealData_t accel;
    icm42688RealData_t gyro;
    mmc5603_mag_data_t mag;
    float dt;
    float gyro_z_rad_s;

    if (imu_ready == 0)
        return IMU_ERR_NOT_READY;

    /* 每次调用只处理一帧数据；调用周期由 main 循环决定，dt 单独测量。 */
    status = bsp_IcmGetRawData(&accel, &gyro);
    if (status != ICM42688_OK)
        return status;

    /* 先减去启动时测得的静止零偏，再把 deg/s 转成 rad/s。 */
    dt = imu_get_dt();
    gyro_z_rad_s = (gyro.z - imu_gyro_bias[2]) * IMU_DEG_TO_RAD;
    imu_update_6dof(&imu_ahrs,
                    (gyro.x - imu_gyro_bias[0]) * IMU_DEG_TO_RAD,
                    (gyro.y - imu_gyro_bias[1]) * IMU_DEG_TO_RAD,
                    gyro_z_rad_s,
                    accel.x, accel.y, accel.z, dt);

    /* Predict yaw with the gyro and correct it when a valid magnetic sample arrives. */
    imu_yaw_ekf_predict(&imu_yaw_ekf, gyro_z_rad_s, dt);
    if (imu_mag_enabled != 0)
    {
        imu_mag_sample_divider++;
        if (imu_mag_sample_divider >= IMU_MAG_UPDATE_DIVIDER)
        {
            imu_mag_sample_divider = 0;
            if (MMC5603_ReadMag(&mag) == MMC5603_OK)
                imu_process_mag(&mag);
            else
                imu_mag_valid = 0;
        }
    }

    imu_angle_print_divider++;
    if (imu_angle_print_divider >= IMU_PRINT_DIVIDER)
    {
        imu_angle_print_divider = 0;
        imu_angle_print_pending = 1;
    }

    return IMU_OK;
}

/*
 * 功能：读取当前姿态角。
 * 输出：roll、pitch、yaw 的单位均为度，yaw 范围被整理到 0~360 度。
 */
void IMU_GetAngles(float *roll, float *pitch, float *yaw)
{
    if ((roll == 0) || (pitch == 0) || (yaw == 0))
        return;

    /* 保持输出接口与内部四元数解耦，调用者只拿到角度结果。 */
    imu_get_angles(&imu_ahrs, roll, pitch, yaw);
}

/*
 * 功能：按照模块内部的输出分频设置，通过串口打印当前姿态角。
 * 说明：必须先调用 IMU_Update，函数只在达到打印周期时输出一次。
 */
void IMU_PrintAngles(void)
{
    float roll;
    float pitch;
    float yaw;

    /* IMU_Update 只置位打印请求，真正 printf 放在这里，避免算法函数被串口阻塞。 */
    if (imu_angle_print_pending == 0)
        return;

    imu_angle_print_pending = 0;
    IMU_GetAngles(&roll, &pitch, &yaw);
    printf(" ROLL=");
    imu_print_angle(roll);
    printf(" PITCH=");
    imu_print_angle(pitch);
    printf(" YAW=");
    imu_print_angle(yaw);
    printf("\r\n");
}

/* Enable or disable MMC5603 measurements used by the yaw EKF. */
void IMU_SetMagnetometerEnabled(uint8_t enable)
{
    imu_mag_enabled = (enable != 0) ? 1 : 0;
    imu_mag_sample_divider = 0;
    imu_mag_valid = 0;
    imu_mag_reference_valid = 0;

    if (imu_mag_enabled != 0)
    {
        /* Re-establish the startup reference when the magnetometer is enabled. */
        imu_mag_initialized = 0;
        imu_yaw_ekf_init(&imu_yaw_ekf);
        imu_yaw_reference_rad = 0.0f;
    }
}

/* Set the magnetic calibration matrix used before tilt compensation. */
void IMU_SetMagCalibration(const imu_mag_calibration_t *calibration)
{
    if (calibration == 0)
        return;

    imu_mag_calibration = *calibration;
    imu_mag_reference_valid = 0;
}

/* Return the latest calibrated magnetic vector for calibration/debug output. */
void IMU_GetMagneticField(float *x_uT, float *y_uT, float *z_uT)
{
    if ((x_uT != 0) && (y_uT != 0) && (z_uT != 0))
    {
        *x_uT = imu_mag_last[0];
        *y_uT = imu_mag_last[1];
        *z_uT = imu_mag_last[2];
    }
}

/* Return whether the latest MMC5603 sample passed the field validity gate. */
uint8_t IMU_IsMagnetometerValid(void)
{
    return imu_mag_valid;
}
