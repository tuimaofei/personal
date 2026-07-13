#include "dual_imu_app.h"
#include <assert.h>
#include <string.h>

void ICM45686_Bind(ICM45686_HandleTypeDef *h, SPI_HandleTypeDef *spi)
{
    memset(h, 0, sizeof(*h));
    h->spi = spi;
}

HAL_StatusTypeDef ICM45686_Init(ICM45686_HandleTypeDef *h)
{
    (void)h;
    return HAL_OK;
}

ICM45686_SampleResult_t ICM45686_ReadSample(ICM45686_HandleTypeDef *h,
                                             ICM45686_Data_t *data,
                                             uint32_t timestamp_us)
{
    (void)h;
    (void)data;
    (void)timestamp_us;
    return ICM45686_SAMPLE_NOT_READY;
}

const ICM45686_Diagnostics_t *ICM45686_GetDiagnostics(const ICM45686_HandleTypeDef *h)
{
    return &h->diagnostics;
}

YIS106_StatusTypeDef YIS106_Begin(YIS106_HandleTypeDef *hdev, UART_HandleTypeDef *uart)
{
    (void)hdev;
    (void)uart;
    return YIS106_OK;
}

void YIS106_Task(YIS106_HandleTypeDef *hdev) { (void)hdev; }
bool YIS106_GetData(YIS106_HandleTypeDef *hdev, YIS106_Data_t *output)
{
    (void)hdev;
    (void)output;
    return false;
}
bool YIS106_GetDiagnostics(YIS106_HandleTypeDef *hdev, YIS106_Diagnostics_t *output)
{
    (void)hdev;
    memset(output, 0, sizeof(*output));
    return true;
}
bool YIS106_IsRxUart(YIS106_HandleTypeDef *hdev, UART_HandleTypeDef *uart)
{
    (void)hdev;
    (void)uart;
    return true;
}
const uint8_t *YIS106_GetRxBuffer(YIS106_HandleTypeDef *hdev)
{
    return (const uint8_t *)hdev;
}
YIS106_StatusTypeDef YIS106_RxEventCallback(YIS106_HandleTypeDef *hdev,
                                             const uint8_t *data, uint16_t len,
                                             uint32_t receive_time_us)
{
    (void)hdev;
    (void)data;
    (void)len;
    (void)receive_time_us;
    return YIS106_OK;
}

static void feed_static_pair(DualImuApp_t *app, uint32_t t)
{
    ICM45686_Data_t icm = {0};
    YIS106_Data_t yis = {0};

    icm.accel_m_s2_z = 9.80665f;
    icm.valid = 1U;
    yis.accel_z = 9.80665f;
    yis.accel_valid = true;
    yis.angle_valid = true;
    yis.quaternion_valid = true;
    yis.sample_timestamp = t;
    yis.sample_timestamp_valid = true;

    DualImuApp_OnIcmSample(app, &icm, t);
    DualImuApp_OnYisSample(app, &yis, t);
}

static void feed_static_yis(DualImuApp_t *app, uint32_t t)
{
    YIS106_Data_t yis = {0};
    yis.accel_z = 9.80665f;
    yis.accel_valid = true;
    yis.angle_valid = true;
    yis.quaternion_valid = true;
    yis.sample_timestamp = t;
    yis.sample_timestamp_valid = true;
    DualImuApp_OnYisSample(app, &yis, t);
}

int main(void)
{
    DualImuApp_t app;
    DualImuApp_t dropout;
    DualImuApp_t no_drdy;
    SPI_HandleTypeDef spi = {0};
    UART_HandleTypeDef uart = {0};
    IMU_Attitude_t yis_before;
    ICM45686_Data_t moving = {0};
    uint32_t t;

    DualImuApp_Init(&app, &spi, &uart, 0U);
    assert(!app.initialized);
    assert(&app.icm_attitude != &app.yis_attitude);

    for (t = 0U; t <= 1100000U; t += 5000U) {
        feed_static_yis(&app, t);
    }
    assert(app.yis_initialized);
    assert(app.yis_attitude.initialized);
    assert(!app.icm_initialized);
    assert(!app.initialized);

    DualImuApp_Init(&app, &spi, &uart, 0U);

    for (t = 0U; t <= 1100000U; t += 5000U) {
        feed_static_pair(&app, t);
    }
    assert(app.initialized);
    assert(app.icm_initialized);
    assert(app.yis_initialized);
    assert(app.icm_attitude.initialized);
    assert(app.yis_attitude.initialized);

    yis_before = app.yis_attitude;
    moving.accel_m_s2_z = 9.80665f;
    moving.gyro_dps_z = 20.0f;
    moving.valid = 1U;
    DualImuApp_OnIcmSample(&app, &moving, 1110000U);
    assert(memcmp(&yis_before, &app.yis_attitude, sizeof(yis_before)) == 0);
    assert(app.icm_sample_count > app.yis_sample_count);

    app.yis_data.sample_timestamp = 123U;
    app.yis_data.sample_timestamp_valid = true;
    DualImuApp_OnYisSample(&app, &app.yis_data, 1200000U);
    DualImuApp_OnYisSample(&app, &app.yis_data, 1205000U);
    assert(app.yis_duplicate_count == 1U);

    DualImuApp_Init(&dropout, &spi, &uart, 0U);
    feed_static_pair(&dropout, 0U);
    moving.accel_m_s2_z = 9.80665f;
    moving.gyro_dps_z = 0.0f;
    for (t = 5000U; t <= 1100000U; t += 5000U) {
        DualImuApp_OnIcmSample(&dropout, &moving, t);
    }
    assert(!dropout.initialized);
    assert(dropout.icm_initialized);
    assert(!dropout.yis_initialized);
    for (t = 1200000U; t <= 2300000U; t += 5000U) {
        feed_static_pair(&dropout, t);
    }
    assert(dropout.initialized);

    DualImuApp_Init(&no_drdy, &spi, &uart, 0U);
    for (t = 0U; t <= 100000U; t += 5000U) {
        DualImuApp_Task(&no_drdy, t);
    }
    assert(!no_drdy.icm_online);

    t = app.yis_sample_timestamp_us;
    app.yis_data.sample_timestamp_valid = false;
    app.yis_data.data_ready_timestamp_valid = false;
    app.yis_data.host_receive_timestamp_us = 1300000U;
    DualImuApp_OnYisSample(&app, &app.yis_data, 1300000U);
    assert(app.yis_sample_timestamp_us > t);
    assert((uint32_t)(app.yis_sample_timestamp_us - t) <= 20000U);

    return 0;
}
