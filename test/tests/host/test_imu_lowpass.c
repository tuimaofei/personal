#include "imu_lowpass.h"
#include <assert.h>

int main(void)
{
    IMU_LowPass_t f;
    float a[3]={1,2,3},g[3]={4,5,6};
    IMU_LowPass_Init(&f,200.0f,50.0f);
    IMU_LowPass_Update(&f,a,g);
    assert(a[0]==1.0f && g[2]==6.0f);
    a[0]=11.0f;g[2]=16.0f;
    IMU_LowPass_Update(&f,a,g);
    assert(a[0]>7.0f && a[0]<7.2f);
    assert(g[2]>12.0f && g[2]<12.2f);
    return 0;
}
