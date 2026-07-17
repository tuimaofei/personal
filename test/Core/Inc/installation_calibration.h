#ifndef INSTALLATION_CALIBRATION_H
#define INSTALLATION_CALIBRATION_H

#include <stdint.h>

enum {
    INSTALL_CAL_ICM45686 = 0,
    INSTALL_CAL_ICM42688 = 1,
    INSTALL_CAL_YIS106 = 2,
    INSTALL_CAL_SOURCE_COUNT = 3
};

typedef struct {
    float acc_sum[INSTALL_CAL_SOURCE_COUNT][3];
    float rotation[2][3][3];
    float tilt_angle_deg[2];
    float residual_gravity_deg[2];
    uint32_t sample_count[INSTALL_CAL_SOURCE_COUNT];
    uint32_t start_us[INSTALL_CAL_SOURCE_COUNT];
    uint8_t timing[INSTALL_CAL_SOURCE_COUNT];
    uint8_t ready;
} InstallationCalibration_t;

void InstallationCalibration_Init(InstallationCalibration_t *cal);
void InstallationCalibration_AddSample(InstallationCalibration_t *cal,
                                       uint8_t source,const float acc[3],
                                       const float gyro[3],uint32_t time_us);
uint8_t InstallationCalibration_IsReady(const InstallationCalibration_t *cal);
void InstallationCalibration_Apply(const InstallationCalibration_t *cal,
                                   uint8_t source,const float in[3],float out[3]);

#endif
