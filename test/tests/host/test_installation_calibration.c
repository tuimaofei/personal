#include "installation_calibration.h"
#include <assert.h>
#include <math.h>

static void nearf(float a,float b,float e){assert(fabsf(a-b)<e);}

int main(void)
{
    InstallationCalibration_t c;
    float out[3];
    const float yis_a[3]={0.0f,0.0f,9.80665f};
    const float yis_g[3]={0.0f,0.0f,0.0f};
    const float icm_a[3]={4.903325f,0.0f,8.49281f};
    const float icm_g[3]={0.0f,0.0f,0.0f};
    unsigned int i;
    InstallationCalibration_Init(&c);
    for(i=0;i<401U;i++) {
        uint32_t t=i*5000U;
        InstallationCalibration_AddSample(&c,INSTALL_CAL_ICM45686,icm_a,icm_g,t);
        InstallationCalibration_AddSample(&c,INSTALL_CAL_ICM42688,yis_a,yis_g,t);
        InstallationCalibration_AddSample(&c,INSTALL_CAL_YIS106,yis_a,yis_g,t);
    }
    assert(InstallationCalibration_IsReady(&c));
    InstallationCalibration_Apply(&c,INSTALL_CAL_ICM45686,icm_a,out);
    nearf(out[0],0.0f,0.02f); nearf(out[1],0.0f,0.02f); nearf(out[2],9.80665f,0.02f);
    nearf(c.tilt_angle_deg[0],30.0f,0.1f);
    InstallationCalibration_Apply(&c,INSTALL_CAL_ICM45686,(float[3]){1,2,3},out);
    nearf(sqrtf(out[0]*out[0]+out[1]*out[1]+out[2]*out[2]),sqrtf(14.0f),0.001f);

    InstallationCalibration_Init(&c);
    InstallationCalibration_AddSample(&c,INSTALL_CAL_ICM45686,yis_a,yis_g,0U);
    InstallationCalibration_AddSample(&c,INSTALL_CAL_ICM45686,yis_a,(float[3]){3,0,0},5000U);
    assert(c.sample_count[INSTALL_CAL_ICM45686]==0U);
    assert(!InstallationCalibration_IsReady(&c));
    return 0;
}
