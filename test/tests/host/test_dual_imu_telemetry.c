#include "dual_imu_telemetry.h"
#include <assert.h>
#include <math.h>
#include <string.h>
VOFA_Status_t VOFA_DataArray(const float *v,uint32_t n){(void)v;(void)n;return VOFA_STATUS_OK;}
int main(void)
{
    DualImuApp_t app; float f[DUAL_IMU_TELEMETRY_COUNT];
    memset(&app,0,sizeof(app));
    app.icm45686_data.sender_timestamp_us=2000000U;
    app.icm45686_data.receive_timestamp_us=2100000U;
    app.icm45686_data.sequence=22U;
    app.icm45686_data.accel_m_s2[0]=3.0f;
    app.icm42688_data.sender_timestamp_us=4000000U;
    app.icm42688_data.gyro_dps[2]=8.0f;
    app.sample_timestamp_us[TRIPLE_IMU_YIS106]=5000000U;
    app.icm45686_attitude.pitch=1.0f; app.icm45686_attitude.yaw=2.0f; app.icm45686_attitude.roll=3.0f;
    app.icm42688_attitude.pitch=4.0f; app.icm42688_attitude.yaw=5.0f; app.icm42688_attitude.roll=6.0f;
    app.yis_attitude.pitch=7.0f; app.yis_attitude.yaw=8.0f; app.yis_attitude.roll=9.0f;
    app.sample_count[0]=10U; app.sample_count[1]=11U; app.sample_count[2]=12U;
    app.installation_calibration.ready=1U;
    app.installation_calibration.tilt_angle_deg[0]=3.2f;
    assert(DUAL_IMU_TELEMETRY_COUNT==56U);
    assert(DualImuTelemetry_Pack(&app,1.0f,f,DUAL_IMU_TELEMETRY_COUNT)==56U);
    assert(f[0]==1.0f && f[1]==2.0f && f[2]==3.0f);
    assert(f[3]==4.0f && f[4]==5.0f && f[5]==6.0f);
    assert(f[6]==7.0f && f[7]==8.0f && f[8]==9.0f);
    assert(f[TELEM_MCU_TIME_S]==1.0f);
    assert(f[TELEM_456_SENDER_S]==2.0f);
    assert(f[TELEM_456_SEQUENCE]==22.0f);
    assert(f[TELEM_456_AX]==3.0f);
    assert(f[TELEM_426_SENDER_S]==4.0f);
    assert(f[TELEM_426_GZ]==8.0f);
    assert(f[TELEM_YIS_SENDER_S]==5.0f);
    assert(f[TELEM_INSTALLATION_CALIBRATED]==1.0f);
    assert(fabsf(f[TELEM_456_INSTALL_TILT_DEG]-3.2f)<1e-6f);
    assert(DualImuTelemetry_Pack(&app,0.0f,f,55U)==0U);
    return 0;
}
