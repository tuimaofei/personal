#ifndef __IMU_ATTITUDE_H
#define __IMU_ATTITUDE_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float kp;
    float ki;
    float integral_limit;
    float gyro_deadband_dps;
    float gyro_noise;
    float gyro_bias_noise;
    float acc_measure_noise;
    float mag_measure_noise;
} IMU_Attitude_Config_t;

typedef enum {
    IMU_ATTITUDE_OUTPUT_FUSED = 0,
    IMU_ATTITUDE_OUTPUT_GYRO_NO_TWIST_TILT = 1
} IMU_Attitude_OutputMode_t;

typedef struct {
    IMU_Attitude_Config_t config;
    float q0;
    float q1;
    float q2;
    float q3;
    float gyro_yaw_q0;
    float gyro_yaw_q1;
    float gyro_yaw_q2;
    float gyro_yaw_q3;
    float output_q0;
    float output_q1;
    float output_q2;
    float output_q3;
    float gyro_yaw_raw;
    float roll;
    float pitch;
    float yaw;
    float roll_raw;
    float pitch_raw;
    float yaw_raw;
    float roll_offset;
    float pitch_offset;
    float yaw_offset;
    float gyro_bias[3];
    float integral[3];
    float covariance[36];
    float acc_trust;
    float mag_trust;
    float acc_reference_norm;
    float mag_reference_norm;
    float last_acc_norm;
    float last_mag[3];
    float update_dt_s;
    float update_rate_hz;
    float static_time_s;
    float tilt_recovery_static_time_s;
    float last_w[3];
    float gyro_bias_init_sum[3];
    float gyro_bias_init_time_s;
    uint32_t last_timestamp_us;
    uint16_t gyro_bias_init_samples;
    bool initialized;
    bool euler_aligned;
    bool yaw_aligned;
    bool mag_reference_valid;
    bool mag_disturbed;
    bool gyro_history_valid;
    bool gyro_bias_initialized;
    bool gyro_yaw_initialized;
    bool attitude_unreliable;
    IMU_Attitude_OutputMode_t output_mode;
} IMU_Attitude_t;

extern volatile float imu_dbg_dt_us;
extern volatile float imu_dbg_gx_dps;
extern volatile float imu_dbg_gy_dps;
extern volatile float imu_dbg_gz_dps;
extern volatile float imu_dbg_acc_x;
extern volatile float imu_dbg_acc_y;
extern volatile float imu_dbg_acc_z;
extern volatile float imu_dbg_acc_trust;
extern volatile float imu_dbg_corr_x;
extern volatile float imu_dbg_corr_y;
extern volatile float imu_dbg_corr_z;
extern volatile float imu_dbg_corr_dot_g;
extern volatile float imu_dbg_final_gx_dps;
extern volatile float imu_dbg_final_gy_dps;
extern volatile float imu_dbg_final_gz_dps;
extern volatile float imu_dbg_rate_hz;

void IMU_Attitude_Init(IMU_Attitude_t *att, const IMU_Attitude_Config_t *config);
bool IMU_Attitude_InitFromAccel(IMU_Attitude_t *att,
                                float ax, float ay, float az,
                                uint32_t timestamp_us);
void IMU_Attitude_AlignEuler(IMU_Attitude_t *att,
                             float reference_roll_deg,
                             float reference_pitch_deg,
                             float reference_yaw_deg);
void IMU_Attitude_AlignPitch(IMU_Attitude_t *att, float reference_pitch_deg);
void IMU_Attitude_SetPitchOffset(IMU_Attitude_t *att, float pitch_offset_deg);
void IMU_Attitude_AlignYaw(IMU_Attitude_t *att, float reference_yaw_deg);
void IMU_Attitude_ResetYaw(IMU_Attitude_t *att);
void IMU_Attitude_SetOutputMode(IMU_Attitude_t *att,
                                IMU_Attitude_OutputMode_t mode);
void IMU_Attitude_SeedGyroBiasDps(IMU_Attitude_t *att,
                                  float gx_dps, float gy_dps, float gz_dps);
bool IMU_Attitude_Update(IMU_Attitude_t *att,
                         float ax, float ay, float az,
                         float gx_dps, float gy_dps, float gz_dps,
                         uint32_t timestamp_us);
bool IMU_Attitude_Update9Axis(IMU_Attitude_t *att,
                              float ax, float ay, float az,
                              float gx_dps, float gy_dps, float gz_dps,
                              float mx, float my, float mz,
                              bool mag_valid,
                              uint32_t timestamp_us);

#ifdef __cplusplus
}
#endif

#endif
