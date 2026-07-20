#include "dual_imu_app.h"
#include <assert.h>
#include <math.h>
#include <string.h>

static YIS106_Data_t pending_yis;
static int yis_pending;

HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *uart,
                                               uint8_t *data, uint16_t size)
{ (void)uart; (void)data; (void)size; return HAL_OK; }
YIS106_StatusTypeDef YIS106_Begin(YIS106_HandleTypeDef *h, UART_HandleTypeDef *u)
{ (void)h; (void)u; return YIS106_OK; }
void YIS106_Task(YIS106_HandleTypeDef *h) { (void)h; }
bool YIS106_GetData(YIS106_HandleTypeDef *h, YIS106_Data_t *out)
{ (void)h; if (!yis_pending) return false; *out = pending_yis; yis_pending = 0; return true; }
bool YIS106_GetDiagnostics(YIS106_HandleTypeDef *h, YIS106_Diagnostics_t *out)
{ (void)h; memset(out, 0, sizeof(*out)); return true; }
bool YIS106_IsRxUart(YIS106_HandleTypeDef *h, UART_HandleTypeDef *u)
{ (void)h; (void)u; return false; }
YIS106_StatusTypeDef YIS106_RxEventCallback(YIS106_HandleTypeDef *h,
    const uint8_t *d, uint16_t n, uint32_t t)
{ (void)h; (void)d; (void)n; (void)t; return YIS106_OK; }
const uint8_t *YIS106_GetRxBuffer(YIS106_HandleTypeDef *h)
{ (void)h; return 0; }

static void queue_remote(RemoteImuStream_t *stream, uint32_t sequence,
                         uint32_t timestamp_us, uint32_t receive_us, float gz)
{
    RemoteImuSample_t *sample = &stream->queue[0];
    memset(sample, 0, sizeof(*sample));
    sample->sequence = sequence;
    sample->sender_timestamp_us = timestamp_us;
    sample->receive_timestamp_us = receive_us;
    sample->accel_m_s2[2] = 9.80665f;
    sample->gyro_dps[2] = gz;
    sample->valid = 1U;
    stream->queue_head = 0U;
    stream->queue_count = 1U;
}

int main(void)
{
    DualImuApp_t app;
    UART_HandleTypeDef u1 = {0}, u2 = {0}, u4 = {0};
    uint32_t t;

    DualImuApp_Init(&app, &u2, &u4, &u1, 0U);
    assert(&app.icm45686_attitude != &app.icm42688_attitude);
    assert(&app.icm45686_shadow_attitude != &app.icm45686_attitude);
    assert(&app.icm42688_attitude != &app.yis_attitude);
    assert(app.icm45686_attitude.output_mode == IMU_ATTITUDE_OUTPUT_FUSED);
    assert(app.icm45686_shadow_attitude.output_mode ==
           IMU_ATTITUDE_OUTPUT_GYRO_NO_TWIST_TILT);
    assert(app.icm42688_attitude.output_mode ==
           IMU_ATTITUDE_OUTPUT_GYRO_NO_TWIST_TILT);
    assert(app.yis_attitude.output_mode == IMU_ATTITUDE_OUTPUT_FUSED);

    memset(&pending_yis, 0, sizeof(pending_yis));
    pending_yis.accel_z = 9.80665f;
    pending_yis.accel_valid = true;
    pending_yis.angle_valid = true;
    pending_yis.host_receive_timestamp_us = 5000U;
    for (t = 5000U; t <= 3100000U; t += 5000U) {
        queue_remote(&app.icm45686_stream, t / 5000U, t, t, 0.0f);
        queue_remote(&app.icm42688_stream, t / 5000U, t, t, 5.2f);
        pending_yis.host_receive_timestamp_us = t;
        yis_pending = 1;
        DualImuApp_Task(&app, t);
    }
    assert(app.initialized[TRIPLE_IMU_ICM45686]);
    assert(app.icm45686_shadow_initialized);
    assert(app.initialized[TRIPLE_IMU_ICM42688]);
    assert(app.initialized[TRIPLE_IMU_YIS106]);
    assert(app.icm42688_attitude.gyro_bias_initialized);
    assert(fabsf(app.icm42688_attitude.gyro_bias[2] * 57.2957795f - 5.2f) < 0.05f);
    assert(InstallationCalibration_IsReady(&app.installation_calibration));

    queue_remote(&app.icm45686_stream, 622U, 3110000U, 3110000U, 20.0f);
    DualImuApp_Task(&app, 3110000U);
    assert(app.sample_count[TRIPLE_IMU_ICM45686] >
           app.sample_count[TRIPLE_IMU_ICM42688]);
    assert(app.icm45686_attitude.yaw != app.icm42688_attitude.yaw);
    assert(app.icm45686_shadow_attitude.yaw != 0.0f);
    return 0;
}
