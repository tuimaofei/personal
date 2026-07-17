#include "imu_lowpass.h"
#include <string.h>
#define TWO_PI 6.2831853071795864769f
void IMU_LowPass_Init(IMU_LowPass_t *f,float sample_hz,float cutoff_hz)
{float r;if(!f)return;memset(f,0,sizeof(*f));if(sample_hz<=0||cutoff_hz<=0)return;r=TWO_PI*cutoff_hz/sample_hz;f->alpha=r/(1.0f+r);}
void IMU_LowPass_Update(IMU_LowPass_t *f,float a[3],float g[3])
{unsigned i;if(!f||!a||!g||f->alpha<=0)return;if(!f->initialized){memcpy(f->accel,a,sizeof(f->accel));memcpy(f->gyro,g,sizeof(f->gyro));f->initialized=1U;return;}for(i=0;i<3;i++){f->accel[i]+=f->alpha*(a[i]-f->accel[i]);f->gyro[i]+=f->alpha*(g[i]-f->gyro[i]);a[i]=f->accel[i];g[i]=f->gyro[i];}}
