#include "imu_attitude.h"
#include <math.h>
#include <string.h>

#if defined(IMU_ATTITUDE_USE_CMSIS_DSP)
#include "arm_math.h"
#endif

#define IMU_ATTITUDE_DEG_TO_RAD 0.01745329251994329577f
#define IMU_ATTITUDE_RAD_TO_DEG 57.295779513082320876f
#define IMU_ATTITUDE_DEFAULT_KP 3.0f
#define IMU_ATTITUDE_DEFAULT_KI 0.03f
#define IMU_ATTITUDE_DEFAULT_INTEGRAL_LIMIT 0.2f
#define IMU_ATTITUDE_DEFAULT_GYRO_DEADBAND_DPS 0.08f
#define IMU_ATTITUDE_DEFAULT_GYRO_NOISE 0.035f
#define IMU_ATTITUDE_DEFAULT_BIAS_NOISE 0.0008f
#define IMU_ATTITUDE_DEFAULT_ACC_R 0.018f
#define IMU_ATTITUDE_DEFAULT_MAG_R 0.030f
#define IMU_ATTITUDE_GYRO_BIAS_INIT_TIME_S 1.00f
#define IMU_ATTITUDE_GYRO_BIAS_INIT_MAX_DPS 5.0f
#define IMU_ATTITUDE_STATIC_GYRO_DPS 0.50f
#define IMU_ATTITUDE_STATIC_CORRECTED_GYRO_DPS 1.50f
#define IMU_ATTITUDE_STATIC_RAW_GYRO_MAX_DPS 5.0f
#define IMU_ATTITUDE_STATIC_HOLD_TIME_S 0.20f
#define IMU_ATTITUDE_STATIC_BIAS_TIME_CONSTANT_S 1.5f
#define IMU_ATTITUDE_STATIC_YAW_BIAS_TIME_CONSTANT_S 0.45f
#define IMU_ATTITUDE_GYRO_SPIKE_REJECT_DPS 800.0f
#define IMU_ATTITUDE_GYRO_SATURATION_DPS 2000.0f
#define IMU_ATTITUDE_TILT_RECOVERY_GYRO_DPS 2.0f
#define IMU_ATTITUDE_TILT_RECOVERY_ACC_DEV_RATIO 0.05f
#define IMU_ATTITUDE_TILT_RECOVERY_HOLD_TIME_S 0.35f
#define IMU_ATTITUDE_MIN_DT 0.0005f
#define IMU_ATTITUDE_MAX_DT 0.05f
#define IMU_ATTITUDE_DEFAULT_DT 0.005f
#define IMU_ATTITUDE_ACC_DEV_FULL_TRUST 0.04f
#define IMU_ATTITUDE_ACC_DEV_ZERO_TRUST 0.35f
#define IMU_ATTITUDE_ACC_JERK_FULL_TRUST 0.50f
#define IMU_ATTITUDE_ACC_JERK_ZERO_TRUST 10.0f
#define IMU_ATTITUDE_ACC_ANGLE_FULL_TRUST_DEG 5.0f
#define IMU_ATTITUDE_ACC_ANGLE_ZERO_TRUST_DEG 12.0f
#define IMU_ATTITUDE_TRUST_DROP_ALPHA 0.50f
#define IMU_ATTITUDE_TRUST_RECOVER_ALPHA 0.15f
#define IMU_ATTITUDE_ACC_REFERENCE_ALPHA 0.002f
#define IMU_ATTITUDE_MAG_CORRECTION_GAIN 0.01f
#define IMU_ATTITUDE_MAG_CORRECTION_MIN_TRUST 0.90f
#define IMU_ATTITUDE_MAG_NORM_DEV_ZERO_TRUST 0.18f
#define IMU_ATTITUDE_MAG_HORIZONTAL_MIN 0.05f
#define IMU_ATTITUDE_R_FLOOR 1.0e-4f
#define IMU_ATTITUDE_EPS 1.0e-8f

#define P_AT(att, r, c) ((att)->covariance[(r) * 6 + (c)])

volatile float imu_dbg_dt_us = 0.0f;
volatile float imu_dbg_gx_dps = 0.0f;
volatile float imu_dbg_gy_dps = 0.0f;
volatile float imu_dbg_gz_dps = 0.0f;
volatile float imu_dbg_acc_x = 0.0f;
volatile float imu_dbg_acc_y = 0.0f;
volatile float imu_dbg_acc_z = 0.0f;
volatile float imu_dbg_acc_trust = 0.0f;
volatile float imu_dbg_corr_x = 0.0f;
volatile float imu_dbg_corr_y = 0.0f;
volatile float imu_dbg_corr_z = 0.0f;
volatile float imu_dbg_corr_dot_g = 0.0f;
volatile float imu_dbg_final_gx_dps = 0.0f;
volatile float imu_dbg_final_gy_dps = 0.0f;
volatile float imu_dbg_final_gz_dps = 0.0f;
volatile float imu_dbg_rate_hz = 0.0f;

static float clampf(float value, float min_value, float max_value)
{
    if (value < min_value) {
        return min_value;
    }
    if (value > max_value) {
        return max_value;
    }
    return value;
}

static float wrap_180(float angle)
{
    while (angle > 180.0f) {
        angle -= 360.0f;
    }
    while (angle < -180.0f) {
        angle += 360.0f;
    }
    return angle;
}

static float apply_soft_deadband(float value, float deadband)
{
    if (value > deadband) {
        return value - deadband;
    }
    if (value < -deadband) {
        return value + deadband;
    }
    return 0.0f;
}

static float smoothstep01(float value)
{
    value = clampf(value, 0.0f, 1.0f);
    return value * value * (3.0f - 2.0f * value);
}

static float reject_curve(float value, float full_trust, float zero_trust)
{
    if (value <= full_trust) {
        return 1.0f;
    }
    if (value >= zero_trust) {
        return 0.0f;
    }
    return 1.0f - smoothstep01((value - full_trust) / (zero_trust - full_trust));
}

static float smooth_trust(float previous, float target)
{
    const float alpha = (target < previous) ? IMU_ATTITUDE_TRUST_DROP_ALPHA :
                                              IMU_ATTITUDE_TRUST_RECOVER_ALPHA;
    return clampf(previous + alpha * (target - previous), 0.0f, 1.0f);
}

static float alpha_from_dt(float dt, float time_constant)
{
    if (time_constant <= IMU_ATTITUDE_EPS) {
        return 1.0f;
    }
    return clampf(dt / time_constant, 0.0f, 1.0f);
}

static void normalize_quat(IMU_Attitude_t *att)
{
    float norm = att->q0 * att->q0 + att->q1 * att->q1 +
                 att->q2 * att->q2 + att->q3 * att->q3;

    if (norm > 1.0e-12f) {
        norm = 1.0f / sqrtf(norm);
        att->q0 *= norm;
        att->q1 *= norm;
        att->q2 *= norm;
        att->q3 *= norm;
    } else {
        att->q0 = 1.0f;
        att->q1 = 0.0f;
        att->q2 = 0.0f;
        att->q3 = 0.0f;
    }
}

static void normalize_gyro_yaw_quat(IMU_Attitude_t *att)
{
    float norm = att->gyro_yaw_q0 * att->gyro_yaw_q0 +
                 att->gyro_yaw_q1 * att->gyro_yaw_q1 +
                 att->gyro_yaw_q2 * att->gyro_yaw_q2 +
                 att->gyro_yaw_q3 * att->gyro_yaw_q3;

    if (norm > 1.0e-12f) {
        norm = 1.0f / sqrtf(norm);
        att->gyro_yaw_q0 *= norm;
        att->gyro_yaw_q1 *= norm;
        att->gyro_yaw_q2 *= norm;
        att->gyro_yaw_q3 *= norm;
    } else {
        att->gyro_yaw_q0 = att->q0;
        att->gyro_yaw_q1 = att->q1;
        att->gyro_yaw_q2 = att->q2;
        att->gyro_yaw_q3 = att->q3;
    }
}

static void reset_gyro_yaw_quat(IMU_Attitude_t *att)
{
    att->gyro_yaw_q0 = att->q0;
    att->gyro_yaw_q1 = att->q1;
    att->gyro_yaw_q2 = att->q2;
    att->gyro_yaw_q3 = att->q3;
    normalize_gyro_yaw_quat(att);
    att->gyro_yaw_initialized = true;
}

static void integrate_gyro_yaw_quat(IMU_Attitude_t *att,
                                    float wx, float wy, float wz,
                                    float dt)
{
    const float norm = sqrtf(wx * wx + wy * wy + wz * wz);
    const float angle = norm * dt;
    float dq0;
    float dq1;
    float dq2;
    float dq3;
    const float q0 = att->gyro_yaw_q0;
    const float q1 = att->gyro_yaw_q1;
    const float q2 = att->gyro_yaw_q2;
    const float q3 = att->gyro_yaw_q3;

    if (!att->gyro_yaw_initialized) {
        reset_gyro_yaw_quat(att);
    }

    if (angle < 1.0e-12f || norm < 1.0e-12f) {
        dq0 = 1.0f;
        dq1 = 0.5f * wx * dt;
        dq2 = 0.5f * wy * dt;
        dq3 = 0.5f * wz * dt;
    } else {
        const float half_sin_over_norm = sinf(0.5f * angle) / norm;
        dq0 = cosf(0.5f * angle);
        dq1 = wx * half_sin_over_norm;
        dq2 = wy * half_sin_over_norm;
        dq3 = wz * half_sin_over_norm;
    }

    att->gyro_yaw_q0 = q0 * dq0 - q1 * dq1 - q2 * dq2 - q3 * dq3;
    att->gyro_yaw_q1 = q0 * dq1 + q1 * dq0 + q2 * dq3 - q3 * dq2;
    att->gyro_yaw_q2 = q0 * dq2 - q1 * dq3 + q2 * dq0 + q3 * dq1;
    att->gyro_yaw_q3 = q0 * dq3 + q1 * dq2 - q2 * dq1 + q3 * dq0;
    normalize_gyro_yaw_quat(att);
}

static float output_yaw_base(const IMU_Attitude_t *att)
{
    return att->yaw_raw;
}

static void gravity_from_quat(float q0, float q1, float q2, float q3,
                              float g[3])
{
    g[0] = 2.0f * (q1 * q3 - q0 * q2);
    g[1] = 2.0f * (q0 * q1 + q2 * q3);
    g[2] = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;
}

static void euler_from_quat(float q0, float q1, float q2, float q3,
                            float *roll, float *pitch, float *yaw)
{
    const float sin_pitch = clampf(2.0f * (q0 * q2 - q3 * q1), -1.0f, 1.0f);

    *roll = atan2f(2.0f * (q0 * q1 + q2 * q3),
                   1.0f - 2.0f * (q1 * q1 + q2 * q2)) * IMU_ATTITUDE_RAD_TO_DEG;
    *pitch = asinf(sin_pitch) * IMU_ATTITUDE_RAD_TO_DEG;
    *yaw = atan2f(2.0f * (q0 * q3 + q1 * q2),
                  1.0f - 2.0f * (q2 * q2 + q3 * q3)) * IMU_ATTITUDE_RAD_TO_DEG;
}

static void normalize_output_quat(IMU_Attitude_t *att)
{
    float norm = att->output_q0 * att->output_q0 +
                 att->output_q1 * att->output_q1 +
                 att->output_q2 * att->output_q2 +
                 att->output_q3 * att->output_q3;

    if (norm <= IMU_ATTITUDE_EPS) {
        att->output_q0 = att->q0;
        att->output_q1 = att->q1;
        att->output_q2 = att->q2;
        att->output_q3 = att->q3;
        return;
    }
    norm = 1.0f / sqrtf(norm);
    att->output_q0 *= norm;
    att->output_q1 *= norm;
    att->output_q2 *= norm;
    att->output_q3 *= norm;
}

static void build_no_twist_tilt_output(IMU_Attitude_t *att)
{
    float target_g[3];
    float gyro_g[3];
    float rw;
    float rx;
    float ry;
    float rz;
    float norm;
    float dot;
    const float q0 = att->gyro_yaw_q0;
    const float q1 = att->gyro_yaw_q1;
    const float q2 = att->gyro_yaw_q2;
    const float q3 = att->gyro_yaw_q3;

    gravity_from_quat(att->q0, att->q1, att->q2, att->q3, target_g);
    gravity_from_quat(q0, q1, q2, q3, gyro_g);
    dot = clampf(target_g[0] * gyro_g[0] +
                 target_g[1] * gyro_g[1] +
                 target_g[2] * gyro_g[2], -1.0f, 1.0f);
    rw = 1.0f + dot;
    rx = target_g[1] * gyro_g[2] - target_g[2] * gyro_g[1];
    ry = target_g[2] * gyro_g[0] - target_g[0] * gyro_g[2];
    rz = target_g[0] * gyro_g[1] - target_g[1] * gyro_g[0];
    if (rw <= 1.0e-6f) {
        rw = 0.0f;
        if (fabsf(target_g[0]) < fabsf(target_g[1])) {
            rx = 0.0f;
            ry = -target_g[2];
            rz = target_g[1];
        } else {
            rx = -target_g[2];
            ry = 0.0f;
            rz = target_g[0];
        }
    }
    norm = 1.0f / sqrtf(rw * rw + rx * rx + ry * ry + rz * rz);
    rw *= norm;
    rx *= norm;
    ry *= norm;
    rz *= norm;

    att->output_q0 = q0 * rw - q1 * rx - q2 * ry - q3 * rz;
    att->output_q1 = q0 * rx + q1 * rw + q2 * rz - q3 * ry;
    att->output_q2 = q0 * ry - q1 * rz + q2 * rw + q3 * rx;
    att->output_q3 = q0 * rz + q1 * ry - q2 * rx + q3 * rw;
    normalize_output_quat(att);
}

static void update_euler(IMU_Attitude_t *att)
{
    const float q0 = att->q0;
    const float q1 = att->q1;
    const float q2 = att->q2;
    const float q3 = att->q3;

    euler_from_quat(q0, q1, q2, q3,
                    &att->roll_raw, &att->pitch_raw, &att->yaw_raw);
    if (att->gyro_yaw_initialized) {
        const float gy0 = att->gyro_yaw_q0;
        const float gy1 = att->gyro_yaw_q1;
        const float gy2 = att->gyro_yaw_q2;
        const float gy3 = att->gyro_yaw_q3;
        att->gyro_yaw_raw = atan2f(2.0f * (gy0 * gy3 + gy1 * gy2),
                                   1.0f - 2.0f * (gy2 * gy2 + gy3 * gy3)) *
                            IMU_ATTITUDE_RAD_TO_DEG;
    } else {
        att->gyro_yaw_raw = att->yaw_raw;
    }

    if (!att->euler_aligned && !att->yaw_aligned) {
        if (att->output_mode == IMU_ATTITUDE_OUTPUT_GYRO_NO_TWIST_TILT &&
            att->gyro_yaw_initialized) {
            build_no_twist_tilt_output(att);
        } else {
            att->output_q0 = att->q0;
            att->output_q1 = att->q1;
            att->output_q2 = att->q2;
            att->output_q3 = att->q3;
        }
        euler_from_quat(att->output_q0, att->output_q1,
                        att->output_q2, att->output_q3,
                        &att->roll, &att->pitch, &att->yaw);
    } else {
        att->roll = att->euler_aligned ? wrap_180(att->roll_raw + att->roll_offset) : att->roll_raw;
        att->pitch = att->euler_aligned ? wrap_180(att->pitch_raw + att->pitch_offset) : att->pitch_raw;
        att->yaw = att->yaw_aligned ? wrap_180(output_yaw_base(att) + att->yaw_offset) :
                                      output_yaw_base(att);
        const float half_roll = 0.5f * att->roll * IMU_ATTITUDE_DEG_TO_RAD;
        const float half_pitch = 0.5f * att->pitch * IMU_ATTITUDE_DEG_TO_RAD;
        const float half_yaw = 0.5f * att->yaw * IMU_ATTITUDE_DEG_TO_RAD;
        const float cr = cosf(half_roll);
        const float sr = sinf(half_roll);
        const float cp = cosf(half_pitch);
        const float sp = sinf(half_pitch);
        const float cy = cosf(half_yaw);
        const float sy = sinf(half_yaw);

        att->output_q0 = cr * cp * cy + sr * sp * sy;
        att->output_q1 = sr * cp * cy - cr * sp * sy;
        att->output_q2 = cr * sp * cy + sr * cp * sy;
        att->output_q3 = cr * cp * sy - sr * sp * cy;
    }
}

static void reset_covariance(IMU_Attitude_t *att)
{
    uint8_t i;

    memset(att->covariance, 0, sizeof(att->covariance));
    for (i = 0; i < 3U; i++) {
        P_AT(att, i, i) = 0.05f;
        P_AT(att, i + 3U, i + 3U) = 0.002f;
    }
}

static void reset_gyro_bias_init(IMU_Attitude_t *att)
{
    att->gyro_bias_init_sum[0] = 0.0f;
    att->gyro_bias_init_sum[1] = 0.0f;
    att->gyro_bias_init_sum[2] = 0.0f;
    att->gyro_bias_init_time_s = 0.0f;
    att->gyro_bias_init_samples = 0U;
}

static bool collect_initial_gyro_bias(IMU_Attitude_t *att,
                                      float wx, float wy, float wz,
                                      float acc_trust,
                                      float gyro_norm_dps,
                                      float dt)
{
    if (att->gyro_bias_initialized) {
        return false;
    }

    if (acc_trust <= 0.95f || gyro_norm_dps >= IMU_ATTITUDE_GYRO_BIAS_INIT_MAX_DPS) {
        reset_gyro_bias_init(att);
        return false;
    }

    att->gyro_bias_init_sum[0] += wx;
    att->gyro_bias_init_sum[1] += wy;
    att->gyro_bias_init_sum[2] += wz;
    att->gyro_bias_init_samples++;
    att->gyro_bias_init_time_s += dt;

    if (att->gyro_bias_init_time_s >= IMU_ATTITUDE_GYRO_BIAS_INIT_TIME_S &&
        att->gyro_bias_init_samples > 0U) {
        const float inv_samples = 1.0f / (float)att->gyro_bias_init_samples;

        att->gyro_bias[0] = att->gyro_bias_init_sum[0] * inv_samples;
        att->gyro_bias[1] = att->gyro_bias_init_sum[1] * inv_samples;
        att->gyro_bias[2] = att->gyro_bias_init_sum[2] * inv_samples;
        att->gyro_bias_initialized = true;
        att->integral[0] = 0.0f;
        att->integral[1] = 0.0f;
        att->integral[2] = 0.0f;
        att->static_time_s = 0.0f;
        att->gyro_history_valid = false;
        reset_gyro_yaw_quat(att);
        reset_gyro_bias_init(att);
        return false;
    }

    return true;
}

static void init_from_accel(IMU_Attitude_t *att, float ax, float ay, float az)
{
    const float roll = atan2f(ay, az);
    const float pitch = atan2f(-ax, sqrtf(ay * ay + az * az));
    const float cr = cosf(roll * 0.5f);
    const float sr = sinf(roll * 0.5f);
    const float cp = cosf(pitch * 0.5f);
    const float sp = sinf(pitch * 0.5f);

    att->q0 = cr * cp;
    att->q1 = sr * cp;
    att->q2 = cr * sp;
    att->q3 = -sr * sp;
    normalize_quat(att);
    reset_gyro_yaw_quat(att);
    update_euler(att);
}

static void set_tilt_from_accel_preserve_yaw(IMU_Attitude_t *att,
                                             float ax, float ay, float az)
{
    const float roll = atan2f(ay, az);
    const float pitch = atan2f(-ax, sqrtf(ay * ay + az * az));
    const float yaw = output_yaw_base(att) * IMU_ATTITUDE_DEG_TO_RAD;
    const float cr = cosf(roll * 0.5f);
    const float sr = sinf(roll * 0.5f);
    const float cp = cosf(pitch * 0.5f);
    const float sp = sinf(pitch * 0.5f);
    const float cy = cosf(yaw * 0.5f);
    const float sy = sinf(yaw * 0.5f);

    att->q0 = cr * cp * cy + sr * sp * sy;
    att->q1 = sr * cp * cy - cr * sp * sy;
    att->q2 = cr * sp * cy + sr * cp * sy;
    att->q3 = cr * cp * sy - sr * sp * cy;
    normalize_quat(att);

    att->integral[0] = 0.0f;
    att->integral[1] = 0.0f;
    att->integral[2] = 0.0f;
    att->gyro_history_valid = false;
    reset_covariance(att);
    update_euler(att);
}

static void init_from_accel_mag(IMU_Attitude_t *att,
                                float ax, float ay, float az,
                                float mx, float my, float mz)
{
    const float roll = atan2f(ay, az);
    const float pitch = atan2f(-ax, sqrtf(ay * ay + az * az));
    const float sr = sinf(roll);
    const float cr = cosf(roll);
    const float sp = sinf(pitch);
    const float cp = cosf(pitch);
    const float mx_h = mx * cp + mz * sp;
    const float my_h = mx * sr * sp + my * cr - mz * sr * cp;
    float yaw = 0.0f;

    if ((mx_h * mx_h + my_h * my_h) > IMU_ATTITUDE_EPS) {
        yaw = atan2f(-my_h, mx_h);
    }

    {
        const float cy = cosf(yaw * 0.5f);
        const float sy = sinf(yaw * 0.5f);
        const float cp2 = cosf(pitch * 0.5f);
        const float sp2 = sinf(pitch * 0.5f);
        const float cr2 = cosf(roll * 0.5f);
        const float sr2 = sinf(roll * 0.5f);

        att->q0 = cr2 * cp2 * cy + sr2 * sp2 * sy;
        att->q1 = sr2 * cp2 * cy - cr2 * sp2 * sy;
        att->q2 = cr2 * sp2 * cy + sr2 * cp2 * sy;
        att->q3 = cr2 * cp2 * sy - sr2 * sp2 * cy;
    }

    normalize_quat(att);
    reset_gyro_yaw_quat(att);
    update_euler(att);
}

static void gravity_body(const IMU_Attitude_t *att, float v[3])
{
    const float q0 = att->q0;
    const float q1 = att->q1;
    const float q2 = att->q2;
    const float q3 = att->q3;

    v[0] = 2.0f * (q1 * q3 - q0 * q2);
    v[1] = 2.0f * (q0 * q1 + q2 * q3);
    v[2] = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;
}

static bool mag_reference_body(const IMU_Attitude_t *att, float mx, float my, float mz, float w[3])
{
    const float q0 = att->q0;
    const float q1 = att->q1;
    const float q2 = att->q2;
    const float q3 = att->q3;
    const float hx = 2.0f * mx * (0.5f - q2 * q2 - q3 * q3) +
                     2.0f * my * (q1 * q2 - q0 * q3) +
                     2.0f * mz * (q1 * q3 + q0 * q2);
    const float hy = 2.0f * mx * (q1 * q2 + q0 * q3) +
                     2.0f * my * (0.5f - q1 * q1 - q3 * q3) +
                     2.0f * mz * (q2 * q3 - q0 * q1);
    const float bx = sqrtf(hx * hx + hy * hy);

    if (bx <= IMU_ATTITUDE_MAG_HORIZONTAL_MIN) {
        return false;
    }

    {
        const float bz = 2.0f * mx * (q1 * q3 - q0 * q2) +
                         2.0f * my * (q2 * q3 + q0 * q1) +
                         2.0f * mz * (0.5f - q1 * q1 - q2 * q2);

        w[0] = 2.0f * bx * (0.5f - q2 * q2 - q3 * q3) +
               2.0f * bz * (q1 * q3 - q0 * q2);
        w[1] = 2.0f * bx * (q1 * q2 - q0 * q3) +
               2.0f * bz * (q0 * q1 + q2 * q3);
        w[2] = 2.0f * bx * (q0 * q2 + q1 * q3) +
               2.0f * bz * (0.5f - q1 * q1 - q2 * q2);
    }

    return true;
}

static float update_acc_trust(IMU_Attitude_t *att,
                              float acc_norm,
                              float dt)
{
    float acc_jerk;
    float acc_norm_dev = 0.0f;
    float trust;

    if (att->acc_reference_norm <= IMU_ATTITUDE_EPS) {
        att->acc_reference_norm = acc_norm;
    }

    if (att->last_acc_norm <= 0.0f) {
        att->last_acc_norm = acc_norm;
    }

    acc_jerk = fabsf(acc_norm - att->last_acc_norm) /
               (dt * att->acc_reference_norm);
    att->last_acc_norm = acc_norm;

    acc_norm_dev = fabsf(acc_norm - att->acc_reference_norm) /
                   att->acc_reference_norm;

    trust = reject_curve(acc_norm_dev,
                         IMU_ATTITUDE_ACC_DEV_FULL_TRUST,
                         IMU_ATTITUDE_ACC_DEV_ZERO_TRUST);
    trust *= reject_curve(acc_jerk,
                          IMU_ATTITUDE_ACC_JERK_FULL_TRUST,
                          IMU_ATTITUDE_ACC_JERK_ZERO_TRUST);

    if (trust > 0.50f) {
        att->acc_reference_norm += IMU_ATTITUDE_ACC_REFERENCE_ALPHA *
                                   (acc_norm - att->acc_reference_norm);
    }

    att->acc_trust = smooth_trust(att->acc_trust, trust);
    return att->acc_trust;
}

static bool normalize_mag_and_update_trust(IMU_Attitude_t *att,
                                           float *mx, float *my, float *mz,
                                           bool mag_valid)
{
    float mag_norm;
    float trust = 0.0f;
    bool first_reference = false;

    if (!mag_valid) {
        att->mag_trust = smooth_trust(att->mag_trust, 0.0f);
        att->mag_disturbed = true;
        return false;
    }

    mag_norm = sqrtf((*mx) * (*mx) + (*my) * (*my) + (*mz) * (*mz));
    if (mag_norm < IMU_ATTITUDE_EPS) {
        att->mag_trust = smooth_trust(att->mag_trust, 0.0f);
        att->mag_disturbed = true;
        return false;
    }

    if (!att->mag_reference_valid) {
        att->mag_reference_norm = mag_norm;
        att->mag_reference_valid = true;
        first_reference = true;
        trust = 1.0f;
    } else {
        float norm_dev;

        norm_dev = fabsf(mag_norm - att->mag_reference_norm) / att->mag_reference_norm;
        trust = reject_curve(norm_dev, 0.0f, IMU_ATTITUDE_MAG_NORM_DEV_ZERO_TRUST);

        if (trust > 0.2f) {
            att->mag_reference_norm += 0.005f * (mag_norm - att->mag_reference_norm);
        }
    }

    *mx /= mag_norm;
    *my /= mag_norm;
    *mz /= mag_norm;

    att->last_mag[0] = *mx;
    att->last_mag[1] = *my;
    att->last_mag[2] = *mz;
    att->mag_trust = first_reference ? 1.0f : smooth_trust(att->mag_trust, trust);
    att->mag_disturbed = (att->mag_trust < 0.80f);

    return att->mag_trust > 0.02f;
}

static float acc_angle_trust(float error[3])
{
    float sin_error;
    float angle_error_deg;

    sin_error = sqrtf(error[0] * error[0] +
                      error[1] * error[1] +
                      error[2] * error[2]);
    sin_error = clampf(sin_error, 0.0f, 1.0f);
    angle_error_deg = asinf(sin_error) * IMU_ATTITUDE_RAD_TO_DEG;

    return reject_curve(angle_error_deg,
                        IMU_ATTITUDE_ACC_ANGLE_FULL_TRUST_DEG,
                        IMU_ATTITUDE_ACC_ANGLE_ZERO_TRUST_DEG);
}

void IMU_Attitude_Init(IMU_Attitude_t *att, const IMU_Attitude_Config_t *config)
{
    if (att == 0) {
        return;
    }

    memset(att, 0, sizeof(*att));
    att->q0 = 1.0f;
    att->gyro_yaw_q0 = 1.0f;
    att->output_q0 = 1.0f;
    att->acc_trust = 1.0f;
    reset_covariance(att);

    if (config != 0) {
        att->config = *config;
    } else {
        att->config.kp = IMU_ATTITUDE_DEFAULT_KP;
        att->config.ki = IMU_ATTITUDE_DEFAULT_KI;
        att->config.integral_limit = IMU_ATTITUDE_DEFAULT_INTEGRAL_LIMIT;
        att->config.gyro_deadband_dps = IMU_ATTITUDE_DEFAULT_GYRO_DEADBAND_DPS;
        att->config.gyro_noise = IMU_ATTITUDE_DEFAULT_GYRO_NOISE;
        att->config.gyro_bias_noise = IMU_ATTITUDE_DEFAULT_BIAS_NOISE;
        att->config.acc_measure_noise = IMU_ATTITUDE_DEFAULT_ACC_R;
        att->config.mag_measure_noise = IMU_ATTITUDE_DEFAULT_MAG_R;
    }

    if (att->config.gyro_noise <= 0.0f) {
        att->config.gyro_noise = IMU_ATTITUDE_DEFAULT_GYRO_NOISE;
    }
    if (att->config.gyro_bias_noise <= 0.0f) {
        att->config.gyro_bias_noise = IMU_ATTITUDE_DEFAULT_BIAS_NOISE;
    }
    if (att->config.acc_measure_noise <= 0.0f) {
        att->config.acc_measure_noise = IMU_ATTITUDE_DEFAULT_ACC_R;
    }
    if (att->config.mag_measure_noise <= 0.0f) {
        att->config.mag_measure_noise = IMU_ATTITUDE_DEFAULT_MAG_R;
    }
    if (att->config.gyro_deadband_dps < 0.0f) {
        att->config.gyro_deadband_dps = IMU_ATTITUDE_DEFAULT_GYRO_DEADBAND_DPS;
    }
}

void IMU_Attitude_SetOutputMode(IMU_Attitude_t *att,
                                IMU_Attitude_OutputMode_t mode)
{
    if (att == 0) {
        return;
    }
    if (mode != IMU_ATTITUDE_OUTPUT_GYRO_NO_TWIST_TILT) {
        mode = IMU_ATTITUDE_OUTPUT_FUSED;
    }
    att->output_mode = mode;
    update_euler(att);
}

void IMU_Attitude_SeedGyroBiasDps(IMU_Attitude_t *att,
                                  float gx_dps, float gy_dps, float gz_dps)
{
    if (att == 0) {
        return;
    }
    att->gyro_bias[0] = gx_dps * IMU_ATTITUDE_DEG_TO_RAD;
    att->gyro_bias[1] = gy_dps * IMU_ATTITUDE_DEG_TO_RAD;
    att->gyro_bias[2] = gz_dps * IMU_ATTITUDE_DEG_TO_RAD;
    att->gyro_bias_initialized = true;
    att->integral[0] = 0.0f;
    att->integral[1] = 0.0f;
    att->integral[2] = 0.0f;
    att->static_time_s = 0.0f;
    att->gyro_history_valid = false;
    reset_gyro_yaw_quat(att);
    reset_gyro_bias_init(att);
    update_euler(att);
}

bool IMU_Attitude_InitFromAccel(IMU_Attitude_t *att,
                                float ax, float ay, float az,
                                uint32_t timestamp_us)
{
    float acc_norm;

    if (att == 0) {
        return false;
    }

    acc_norm = sqrtf(ax * ax + ay * ay + az * az);
    if (acc_norm < IMU_ATTITUDE_EPS) {
        return false;
    }

    ax /= acc_norm;
    ay /= acc_norm;
    az /= acc_norm;

    init_from_accel(att, ax, ay, az);
    att->last_timestamp_us = timestamp_us;
    att->acc_reference_norm = acc_norm;
    att->last_acc_norm = acc_norm;
    att->initialized = true;
    att->gyro_history_valid = false;
    att->gyro_bias_initialized = false;
    att->static_time_s = 0.0f;
    reset_gyro_bias_init(att);
    reset_covariance(att);
    return true;
}

void IMU_Attitude_AlignYaw(IMU_Attitude_t *att, float reference_yaw_deg)
{
    if (att == 0 || !att->initialized) {
        return;
    }

    att->yaw_offset = wrap_180(reference_yaw_deg - output_yaw_base(att));
    att->yaw_aligned = true;
    att->yaw = wrap_180(att->yaw_raw + att->yaw_offset);
    update_euler(att);
}

void IMU_Attitude_ResetYaw(IMU_Attitude_t *att)
{
    if (att == 0 || !att->initialized) {
        return;
    }

    att->yaw_offset = -output_yaw_base(att);
    att->yaw_aligned = true;
    att->yaw = 0.0f;
    update_euler(att);
}

void IMU_Attitude_AlignEuler(IMU_Attitude_t *att,
                             float reference_roll_deg,
                             float reference_pitch_deg,
                             float reference_yaw_deg)
{
    if (att == 0 || !att->initialized) {
        return;
    }

    att->roll_offset = wrap_180(reference_roll_deg - att->roll_raw);
    att->pitch_offset = wrap_180(reference_pitch_deg - att->pitch_raw);
    att->yaw_offset = wrap_180(reference_yaw_deg - output_yaw_base(att));
    att->euler_aligned = true;
    att->yaw_aligned = true;
    att->roll = wrap_180(att->roll_raw + att->roll_offset);
    att->pitch = wrap_180(att->pitch_raw + att->pitch_offset);
    att->yaw = wrap_180(att->yaw_raw + att->yaw_offset);
    update_euler(att);
}

void IMU_Attitude_AlignPitch(IMU_Attitude_t *att, float reference_pitch_deg)
{
    if (att == 0 || !att->initialized) {
        return;
    }

    att->roll_offset = 0.0f;
    att->pitch_offset = wrap_180(reference_pitch_deg - att->pitch_raw);
    att->euler_aligned = true;
    att->pitch = wrap_180(att->pitch_raw + att->pitch_offset);
    update_euler(att);
}

void IMU_Attitude_SetPitchOffset(IMU_Attitude_t *att, float pitch_offset_deg)
{
    if (att == 0 || !att->initialized) {
        return;
    }

    att->roll_offset = 0.0f;
    att->pitch_offset = wrap_180(pitch_offset_deg);
    att->euler_aligned = true;
    att->pitch = wrap_180(att->pitch_raw + att->pitch_offset);
    update_euler(att);
}

bool IMU_Attitude_Update(IMU_Attitude_t *att,
                         float ax, float ay, float az,
                         float gx_dps, float gy_dps, float gz_dps,
                         uint32_t timestamp_us)
{
    return IMU_Attitude_Update9Axis(att,
                                    ax, ay, az,
                                    gx_dps, gy_dps, gz_dps,
                                    0.0f, 0.0f, 0.0f,
                                    false,
                                    timestamp_us);
}

bool IMU_Attitude_Update9Axis(IMU_Attitude_t *att,
                              float ax, float ay, float az,
                              float gx_dps, float gy_dps, float gz_dps,
                              float mx, float my, float mz,
                              bool mag_valid,
                              uint32_t timestamp_us)
{
    float acc_norm;
    float dt;
    float wx;
    float wy;
    float wz;
    float raw_gx_dps;
    float raw_gy_dps;
    float raw_gz_dps;
    float raw_wx;
    float raw_wy;
    float raw_wz;
    float raw_gyro_norm_dps;
    float corrected_gyro_norm_dps;
    float acc_trust;
    bool gyro_saturated;
    bool mag_usable;

    if (att == 0) {
        return false;
    }

    acc_norm = sqrtf(ax * ax + ay * ay + az * az);
    if (acc_norm < IMU_ATTITUDE_EPS) {
        return false;
    }

    ax /= acc_norm;
    ay /= acc_norm;
    az /= acc_norm;
    mag_usable = normalize_mag_and_update_trust(att, &mx, &my, &mz, mag_valid);

    if (!att->initialized) {
        if (mag_usable) {
            init_from_accel_mag(att, ax, ay, az, mx, my, mz);
        } else {
            init_from_accel(att, ax, ay, az);
        }
        att->last_timestamp_us = timestamp_us;
        att->acc_reference_norm = acc_norm;
        att->last_acc_norm = acc_norm;
        att->initialized = true;
        att->gyro_history_valid = false;
        att->gyro_bias_initialized = false;
        att->static_time_s = 0.0f;
        reset_gyro_bias_init(att);
        reset_covariance(att);
        return true;
    }

    dt = (float)(timestamp_us - att->last_timestamp_us) * 0.000001f;
    imu_dbg_dt_us = dt * 1000000.0f;
    if (dt < IMU_ATTITUDE_MIN_DT) {
        return false;
    }
    att->last_timestamp_us = timestamp_us;
    if (dt > IMU_ATTITUDE_MAX_DT) {
        dt = IMU_ATTITUDE_DEFAULT_DT;
        att->gyro_history_valid = false;
    }
    att->update_dt_s = dt;
    att->update_rate_hz = 1.0f / dt;
    imu_dbg_rate_hz = att->update_rate_hz;

    raw_gx_dps = gx_dps;
    raw_gy_dps = gy_dps;
    raw_gz_dps = gz_dps;
    raw_gyro_norm_dps = sqrtf(raw_gx_dps * raw_gx_dps +
                              raw_gy_dps * raw_gy_dps +
                              raw_gz_dps * raw_gz_dps);
    gyro_saturated = fabsf(raw_gx_dps) >= IMU_ATTITUDE_GYRO_SATURATION_DPS ||
                     fabsf(raw_gy_dps) >= IMU_ATTITUDE_GYRO_SATURATION_DPS ||
                     fabsf(raw_gz_dps) >= IMU_ATTITUDE_GYRO_SATURATION_DPS;
    if (gyro_saturated) {
        att->attitude_unreliable = true;
        att->tilt_recovery_static_time_s = 0.0f;
    }
    raw_wx = raw_gx_dps * IMU_ATTITUDE_DEG_TO_RAD;
    raw_wy = raw_gy_dps * IMU_ATTITUDE_DEG_TO_RAD;
    raw_wz = raw_gz_dps * IMU_ATTITUDE_DEG_TO_RAD;
    integrate_gyro_yaw_quat(att,
                            raw_wx - att->gyro_bias[0],
                            raw_wy - att->gyro_bias[1],
                            raw_wz - att->gyro_bias[2],
                            dt);

    {
        float pred_g[3];
        float correction[3] = {0.0f, 0.0f, 0.0f};
        float acc_error[3];
        float corr_dot_g = 0.0f;
        acc_trust = update_acc_trust(att, acc_norm, dt);

        gravity_body(att, pred_g);
        acc_error[0] = ay * pred_g[2] - az * pred_g[1];
        acc_error[1] = az * pred_g[0] - ax * pred_g[2];
        acc_error[2] = ax * pred_g[1] - ay * pred_g[0];
        acc_trust *= acc_angle_trust(acc_error);
        att->acc_trust = acc_trust;
        imu_dbg_acc_x = acc_error[0];
        imu_dbg_acc_y = acc_error[1];
        imu_dbg_acc_z = acc_error[2];
        imu_dbg_acc_trust = acc_trust;
        correction[0] += acc_trust * acc_error[0];
        correction[1] += acc_trust * acc_error[1];
        correction[2] += acc_trust * acc_error[2];

        if (!mag_usable) {
            corr_dot_g = correction[0] * ax +
                         correction[1] * ay +
                         correction[2] * az;
            correction[0] -= corr_dot_g * ax;
            correction[1] -= corr_dot_g * ay;
            correction[2] -= corr_dot_g * az;
        }

        if (mag_usable && att->mag_trust > IMU_ATTITUDE_MAG_CORRECTION_MIN_TRUST) {
            float pred_m[3];
            if (mag_reference_body(att, mx, my, mz, pred_m)) {
                float mag_error[3];
                mag_error[0] = my * pred_m[2] - mz * pred_m[1];
                mag_error[1] = mz * pred_m[0] - mx * pred_m[2];
                mag_error[2] = mx * pred_m[1] - my * pred_m[0];
                correction[0] += IMU_ATTITUDE_MAG_CORRECTION_GAIN *
                                 att->mag_trust * mag_error[0];
                correction[1] += IMU_ATTITUDE_MAG_CORRECTION_GAIN *
                                 att->mag_trust * mag_error[1];
                correction[2] += IMU_ATTITUDE_MAG_CORRECTION_GAIN *
                                 att->mag_trust * mag_error[2];
            }
        }

        imu_dbg_corr_x = correction[0];
        imu_dbg_corr_y = correction[1];
        imu_dbg_corr_z = correction[2];
        imu_dbg_corr_dot_g = corr_dot_g;

        if (collect_initial_gyro_bias(att, raw_wx, raw_wy, raw_wz,
                                      acc_trust, raw_gyro_norm_dps, dt)) {
            update_euler(att);
            return true;
        }

        corrected_gyro_norm_dps =
            sqrtf((raw_wx - att->gyro_bias[0]) * (raw_wx - att->gyro_bias[0]) +
                  (raw_wy - att->gyro_bias[1]) * (raw_wy - att->gyro_bias[1]) +
                  (raw_wz - att->gyro_bias[2]) * (raw_wz - att->gyro_bias[2])) *
            IMU_ATTITUDE_RAD_TO_DEG;

        if (att->attitude_unreliable) {
            const float acc_ref = (att->acc_reference_norm > IMU_ATTITUDE_EPS) ?
                                  att->acc_reference_norm : acc_norm;
            const float acc_dev_limit = IMU_ATTITUDE_TILT_RECOVERY_ACC_DEV_RATIO * acc_ref;
            const bool acc_norm_stable = fabsf(acc_norm - acc_ref) <= acc_dev_limit;
            const bool gyro_stable = corrected_gyro_norm_dps < IMU_ATTITUDE_TILT_RECOVERY_GYRO_DPS &&
                                     raw_gyro_norm_dps < IMU_ATTITUDE_TILT_RECOVERY_GYRO_DPS;

            if (acc_norm_stable && gyro_stable && !gyro_saturated) {
                att->tilt_recovery_static_time_s += dt;
            } else {
                att->tilt_recovery_static_time_s = 0.0f;
            }

            if (att->tilt_recovery_static_time_s >= IMU_ATTITUDE_TILT_RECOVERY_HOLD_TIME_S) {
                set_tilt_from_accel_preserve_yaw(att, ax, ay, az);
                att->attitude_unreliable = false;
                att->tilt_recovery_static_time_s = 0.0f;
                return true;
            }
        }

        if (raw_gyro_norm_dps > IMU_ATTITUDE_GYRO_SPIKE_REJECT_DPS) {
            att->static_time_s = 0.0f;
        } else if (acc_trust > 0.95f &&
            (raw_gyro_norm_dps < IMU_ATTITUDE_STATIC_GYRO_DPS ||
             (corrected_gyro_norm_dps < IMU_ATTITUDE_STATIC_CORRECTED_GYRO_DPS &&
              raw_gyro_norm_dps < IMU_ATTITUDE_STATIC_RAW_GYRO_MAX_DPS))) {
            att->static_time_s += dt;
        } else {
            att->static_time_s = 0.0f;
        }

        if (att->static_time_s >= IMU_ATTITUDE_STATIC_HOLD_TIME_S) {
            const float bias_alpha = alpha_from_dt(dt, IMU_ATTITUDE_STATIC_BIAS_TIME_CONSTANT_S);
            const float yaw_bias_alpha = alpha_from_dt(dt, IMU_ATTITUDE_STATIC_YAW_BIAS_TIME_CONSTANT_S);
            att->gyro_bias[0] += bias_alpha * (raw_wx - att->gyro_bias[0]);
            att->gyro_bias[1] += bias_alpha * (raw_wy - att->gyro_bias[1]);
            att->gyro_bias[2] += yaw_bias_alpha * (raw_wz - att->gyro_bias[2]);
        }
        if (att->config.ki > 0.0f && acc_trust > 0.70f) {
            att->integral[0] += att->config.ki * correction[0] * dt;
            att->integral[1] += att->config.ki * correction[1] * dt;
            if (mag_usable) {
                att->integral[2] += att->config.ki * correction[2] * dt;
            } else {
                att->integral[2] = 0.0f;
            }
            att->integral[0] = clampf(att->integral[0], -att->config.integral_limit, att->config.integral_limit);
            att->integral[1] = clampf(att->integral[1], -att->config.integral_limit, att->config.integral_limit);
            att->integral[2] = clampf(att->integral[2], -att->config.integral_limit, att->config.integral_limit);
        } else if (!mag_usable) {
            att->integral[0] = 0.0f;
            att->integral[1] = 0.0f;
            att->integral[2] = 0.0f;
        }

        {
            const float gyro_deadband_rad = att->config.gyro_deadband_dps * IMU_ATTITUDE_DEG_TO_RAD;

            wx = apply_soft_deadband(raw_wx - att->gyro_bias[0], gyro_deadband_rad);
            wy = apply_soft_deadband(raw_wy - att->gyro_bias[1], gyro_deadband_rad);
            wz = apply_soft_deadband(raw_wz - att->gyro_bias[2], gyro_deadband_rad);
        }

        imu_dbg_gx_dps = wx * IMU_ATTITUDE_RAD_TO_DEG;
        imu_dbg_gy_dps = wy * IMU_ATTITUDE_RAD_TO_DEG;
        imu_dbg_gz_dps = wz * IMU_ATTITUDE_RAD_TO_DEG;
        wx = wx + att->config.kp * correction[0] + att->integral[0];
        wy = wy + att->config.kp * correction[1] + att->integral[1];
        if (mag_usable) {
            wz = wz + att->config.kp * correction[2] + att->integral[2];
        }
        imu_dbg_final_gx_dps = wx * IMU_ATTITUDE_RAD_TO_DEG;
        imu_dbg_final_gy_dps = wy * IMU_ATTITUDE_RAD_TO_DEG;
        imu_dbg_final_gz_dps = wz * IMU_ATTITUDE_RAD_TO_DEG;
    }

    {
        const float q0 = att->q0;
        const float q1 = att->q1;
        const float q2 = att->q2;
        const float q3 = att->q3;
        const float iw0 = att->gyro_history_valid ? 0.5f * (att->last_w[0] + wx) : wx;
        const float iw1 = att->gyro_history_valid ? 0.5f * (att->last_w[1] + wy) : wy;
        const float iw2 = att->gyro_history_valid ? 0.5f * (att->last_w[2] + wz) : wz;

        att->q0 += 0.5f * (-q1 * iw0 - q2 * iw1 - q3 * iw2) * dt;
        att->q1 += 0.5f * ( q0 * iw0 + q2 * iw2 - q3 * iw1) * dt;
        att->q2 += 0.5f * ( q0 * iw1 - q1 * iw2 + q3 * iw0) * dt;
        att->q3 += 0.5f * ( q0 * iw2 + q1 * iw1 - q2 * iw0) * dt;
        att->last_w[0] = wx;
        att->last_w[1] = wy;
        att->last_w[2] = wz;
        att->gyro_history_valid = true;
        normalize_quat(att);
    }
    update_euler(att);
    return true;
}
