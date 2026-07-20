#include "dual_imu_telemetry.h"
#include <string.h>

static void pack_attitude_debug(float *f, size_t first,
                                const IMU_Attitude_t *att)
{
    memcpy(&f[first], att->gyro_bias, 3U * sizeof(float));
    f[first + 3U] = att->acc_trust;
    f[first + 4U] = att->output_q0;
    f[first + 5U] = att->output_q1;
    f[first + 6U] = att->output_q2;
    f[first + 7U] = att->output_q3;
}

size_t DualImuTelemetry_Pack(const DualImuApp_t *a,float t,float *f,size_t cap)
{
    const RemoteImuDiagnostics_t *d456,*d426;
    if(!a||!f||cap<DUAL_IMU_TELEMETRY_COUNT)return 0U;
    memset(f,0,DUAL_IMU_TELEMETRY_COUNT*sizeof(float));
    d456=&a->icm45686_stream.diagnostics;d426=&a->icm42688_stream.diagnostics;
    f[TELEM_456_PITCH]=a->icm45686_attitude.pitch;f[TELEM_456_YAW]=a->icm45686_attitude.yaw;f[TELEM_456_ROLL]=a->icm45686_attitude.roll;
    f[TELEM_426_PITCH]=a->icm42688_attitude.pitch;f[TELEM_426_YAW]=a->icm42688_attitude.yaw;f[TELEM_426_ROLL]=a->icm42688_attitude.roll;
    f[TELEM_YIS_PITCH]=a->yis_attitude.pitch;f[TELEM_YIS_YAW]=a->yis_attitude.yaw;f[TELEM_YIS_ROLL]=a->yis_attitude.roll;
    f[TELEM_YIS_REF_PITCH]=a->yis_data.pitch;f[TELEM_YIS_REF_YAW]=a->yis_data.yaw;f[TELEM_YIS_REF_ROLL]=a->yis_data.roll;
    f[TELEM_MCU_TIME_S]=t;
    f[TELEM_456_SENDER_S]=(float)a->icm45686_data.sender_timestamp_us*1e-6f;f[TELEM_456_RECEIVE_S]=(float)a->icm45686_data.receive_timestamp_us*1e-6f;f[TELEM_456_SEQUENCE]=(float)a->icm45686_data.sequence;
    f[TELEM_426_SENDER_S]=(float)a->icm42688_data.sender_timestamp_us*1e-6f;f[TELEM_426_RECEIVE_S]=(float)a->icm42688_data.receive_timestamp_us*1e-6f;f[TELEM_426_SEQUENCE]=(float)a->icm42688_data.sequence;
    f[TELEM_YIS_SENDER_S]=(float)a->sample_timestamp_us[2]*1e-6f;f[TELEM_YIS_RECEIVE_S]=(float)a->receive_timestamp_us[2]*1e-6f;f[TELEM_YIS_SEQUENCE]=(float)a->sample_count[2];
    memcpy(&f[TELEM_456_AX],a->icm45686_data.accel_m_s2,3U*sizeof(float));memcpy(&f[TELEM_456_GX],a->icm45686_data.gyro_dps,3U*sizeof(float));
    memcpy(&f[TELEM_426_AX],a->icm42688_data.accel_m_s2,3U*sizeof(float));memcpy(&f[TELEM_426_GX],a->icm42688_data.gyro_dps,3U*sizeof(float));
    f[TELEM_YIS_AX]=a->yis_data.accel_x;f[TELEM_YIS_AY]=a->yis_data.accel_y;f[TELEM_YIS_AZ]=a->yis_data.accel_z;f[TELEM_YIS_GX]=a->yis_data.angle_x;f[TELEM_YIS_GY]=a->yis_data.angle_y;f[TELEM_YIS_GZ]=a->yis_data.angle_z;
    f[TELEM_456_INITIALIZED]=(float)a->initialized[0];f[TELEM_426_INITIALIZED]=(float)a->initialized[1];f[TELEM_YIS_INITIALIZED]=(float)a->initialized[2];
    f[TELEM_INSTALLATION_CALIBRATED]=(float)a->installation_calibration.ready;f[TELEM_456_INSTALL_TILT_DEG]=a->installation_calibration.tilt_angle_deg[0];f[TELEM_426_INSTALL_TILT_DEG]=a->installation_calibration.tilt_angle_deg[1];f[TELEM_456_INSTALL_RESIDUAL_DEG]=a->installation_calibration.residual_gravity_deg[0];f[TELEM_426_INSTALL_RESIDUAL_DEG]=a->installation_calibration.residual_gravity_deg[1];
    f[TELEM_456_SEQUENCE_GAPS]=(float)d456->sequence_gap_count;f[TELEM_426_SEQUENCE_GAPS]=(float)d426->sequence_gap_count;
    f[TELEM_456_TIMESTAMP_FALLBACKS]=(float)a->timestamp_fallback_count[0];f[TELEM_426_TIMESTAMP_FALLBACKS]=(float)a->timestamp_fallback_count[1];f[TELEM_YIS_TIMESTAMP_FALLBACKS]=(float)a->timestamp_fallback_count[2];
    f[TELEM_456_UNRELIABLE]=(float)a->icm45686_attitude.attitude_unreliable;f[TELEM_426_UNRELIABLE]=(float)a->icm42688_attitude.attitude_unreliable;f[TELEM_YIS_UNRELIABLE]=(float)a->yis_attitude.attitude_unreliable;
    pack_attitude_debug(f,TELEM_456_BIAS_X,&a->icm45686_attitude);
    pack_attitude_debug(f,TELEM_426_BIAS_X,&a->icm42688_attitude);
    pack_attitude_debug(f,TELEM_YIS_BIAS_X,&a->yis_attitude);
    f[TELEM_456_SHADOW_PITCH]=a->icm45686_shadow_attitude.pitch;
    f[TELEM_456_SHADOW_YAW]=a->icm45686_shadow_attitude.yaw;
    f[TELEM_456_SHADOW_ROLL]=a->icm45686_shadow_attitude.roll;
    return DUAL_IMU_TELEMETRY_COUNT;
}
void DualImuTelemetry_Init(DualImuTelemetry_t *t,DualImuApp_t *a,uint32_t p){if(!t)return;memset(t,0,sizeof(*t));t->app=a;t->period_us=p;}
void DualImuTelemetry_Task(DualImuTelemetry_t *t,uint32_t now){float f[DUAL_IMU_TELEMETRY_COUNT],s;if(!t||!t->app)return;if(t->period_us&&(uint32_t)(now-t->last_send_us)<t->period_us)return;if(!t->started){t->start_us=now;t->started=1U;}s=(float)(now-t->start_us)*1e-6f;if(DualImuTelemetry_Pack(t->app,s,f,DUAL_IMU_TELEMETRY_COUNT)==DUAL_IMU_TELEMETRY_COUNT&&VOFA_DataArray(f,DUAL_IMU_TELEMETRY_COUNT)==VOFA_STATUS_OK)t->last_send_us=now;}
