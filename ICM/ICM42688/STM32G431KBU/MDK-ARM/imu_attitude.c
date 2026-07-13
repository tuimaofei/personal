#include "imu_attitude.h"

#include <math.h>
#include <string.h>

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
#define IMU_ATTITUDE_EPS 1.0e-8f

#define P_AT(att, r, c) ((att)->covariance[(r) * 6 + (c)])

static IMU_Attitude_Config_t s_config;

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

static void update_euler(IMU_Attitude_t *att)
{
    const float q0 = att->q0;
    const float q1 = att->q1;
    const float q2 = att->q2;
    const float q3 = att->q3;
    const float sin_pitch = clampf(2.0f * (q0 * q2 - q3 * q1), -1.0f, 1.0f);

    att->roll_raw = atan2f(2.0f * (q0 * q1 + q2 * q3),
                           1.0f - 2.0f * (q1 * q1 + q2 * q2)) * IMU_ATTITUDE_RAD_TO_DEG;
    att->pitch_raw = asinf(sin_pitch) * IMU_ATTITUDE_RAD_TO_DEG;
    att->yaw_raw = atan2f(2.0f * (q0 * q3 + q1 * q2),
                          1.0f - 2.0f * (q2 * q2 + q3 * q3)) * IMU_ATTITUDE_RAD_TO_DEG;

    att->roll = att->euler_aligned ? wrap_180(att->roll_raw + att->roll_offset) : att->roll_raw;
    att->pitch = att->euler_aligned ? wrap_180(att->pitch_raw + att->pitch_offset) : att->pitch_raw;
    att->yaw = att->yaw_aligned ? wrap_180(att->yaw_raw + att->yaw_offset) : att->yaw_raw;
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
    att->acc_trust = 1.0f;
    reset_covariance(att);

    if (config != 0) {
        s_config = *config;
    } else {
        s_config.kp = IMU_ATTITUDE_DEFAULT_KP;
        s_config.ki = IMU_ATTITUDE_DEFAULT_KI;
        s_config.integral_limit = IMU_ATTITUDE_DEFAULT_INTEGRAL_LIMIT;
        s_config.gyro_deadband_dps = IMU_ATTITUDE_DEFAULT_GYRO_DEADBAND_DPS;
        s_config.gyro_noise = IMU_ATTITUDE_DEFAULT_GYRO_NOISE;
        s_config.gyro_bias_noise = IMU_ATTITUDE_DEFAULT_BIAS_NOISE;
        s_config.acc_measure_noise = IMU_ATTITUDE_DEFAULT_ACC_R;
        s_config.mag_measure_noise = IMU_ATTITUDE_DEFAULT_MAG_R;
    }

    if (s_config.gyro_noise <= 0.0f) {
        s_config.gyro_noise = IMU_ATTITUDE_DEFAULT_GYRO_NOISE;
    }
    if (s_config.gyro_bias_noise <= 0.0f) {
        s_config.gyro_bias_noise = IMU_ATTITUDE_DEFAULT_BIAS_NOISE;
    }
    if (s_config.acc_measure_noise <= 0.0f) {
        s_config.acc_measure_noise = IMU_ATTITUDE_DEFAULT_ACC_R;
    }
    if (s_config.mag_measure_noise <= 0.0f) {
        s_config.mag_measure_noise = IMU_ATTITUDE_DEFAULT_MAG_R;
    }
    if (s_config.gyro_deadband_dps < 0.0f) {
        s_config.gyro_deadband_dps = IMU_ATTITUDE_DEFAULT_GYRO_DEADBAND_DPS;
    }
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

    att->yaw_offset = wrap_180(reference_yaw_deg - att->yaw_raw);
    att->yaw_aligned = true;
    att->yaw = wrap_180(att->yaw_raw + att->yaw_offset);
}

void IMU_Attitude_ResetYaw(IMU_Attitude_t *att)
{
    if (att == 0 || !att->initialized) {
        return;
    }

    att->yaw_offset = -att->yaw_raw;
    att->yaw_aligned = true;
    att->yaw = 0.0f;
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
    att->yaw_offset = wrap_180(reference_yaw_deg - att->yaw_raw);
    att->euler_aligned = true;
    att->yaw_aligned = true;
    att->roll = wrap_180(att->roll_raw + att->roll_offset);
    att->pitch = wrap_180(att->pitch_raw + att->pitch_offset);
    att->yaw = wrap_180(att->yaw_raw + att->yaw_offset);
}

bool IMU_Attitude_Update(IMU_Attitude_t *att,
                         float ax, float ay, float az,
                         float gx_dps, float gy_dps, float gz_dps,
                         uint32_t timestamp_us)
{
    float acc_norm;
    float dt;
    float wx;
    float wy;
    float wz;
    float raw_wx;
    float raw_wy;
    float raw_wz;
    float raw_gyro_norm_dps;
    float corrected_gyro_norm_dps;
    float acc_trust;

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

    if (!att->initialized) {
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

    raw_gyro_norm_dps = sqrtf(gx_dps * gx_dps +
                              gy_dps * gy_dps +
                              gz_dps * gz_dps);
    raw_wx = gx_dps * IMU_ATTITUDE_DEG_TO_RAD;
    raw_wy = gy_dps * IMU_ATTITUDE_DEG_TO_RAD;
    raw_wz = gz_dps * IMU_ATTITUDE_DEG_TO_RAD;

    {
        float pred_g[3];
        float correction[3] = {0.0f, 0.0f, 0.0f};
        float acc_error[3];
        float corr_dot_g;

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

        correction[0] = acc_trust * acc_error[0];
        correction[1] = acc_trust * acc_error[1];
        correction[2] = acc_trust * acc_error[2];

        corr_dot_g = correction[0] * ax +
                     correction[1] * ay +
                     correction[2] * az;
        correction[0] -= corr_dot_g * ax;
        correction[1] -= corr_dot_g * ay;
        correction[2] -= corr_dot_g * az;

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

        if (s_config.ki > 0.0f && acc_trust > 0.70f) {
            att->integral[0] += s_config.ki * correction[0] * dt;
            att->integral[1] += s_config.ki * correction[1] * dt;
            att->integral[2] = 0.0f;
            att->integral[0] = clampf(att->integral[0], -s_config.integral_limit, s_config.integral_limit);
            att->integral[1] = clampf(att->integral[1], -s_config.integral_limit, s_config.integral_limit);
        } else {
            att->integral[0] = 0.0f;
            att->integral[1] = 0.0f;
            att->integral[2] = 0.0f;
        }

        {
            const float gyro_deadband_rad = s_config.gyro_deadband_dps * IMU_ATTITUDE_DEG_TO_RAD;

            wx = apply_soft_deadband(raw_wx - att->gyro_bias[0], gyro_deadband_rad);
            wy = apply_soft_deadband(raw_wy - att->gyro_bias[1], gyro_deadband_rad);
            wz = apply_soft_deadband(raw_wz - att->gyro_bias[2], gyro_deadband_rad);
        }

        imu_dbg_gx_dps = wx * IMU_ATTITUDE_RAD_TO_DEG;
        imu_dbg_gy_dps = wy * IMU_ATTITUDE_RAD_TO_DEG;
        imu_dbg_gz_dps = wz * IMU_ATTITUDE_RAD_TO_DEG;

        wx = wx + s_config.kp * correction[0] + att->integral[0];
        wy = wy + s_config.kp * correction[1] + att->integral[1];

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
