#ifndef IMU_LOWPASS_H
#define IMU_LOWPASS_H
#include <stdint.h>
typedef struct { float accel[3],gyro[3],alpha; uint8_t initialized; } IMU_LowPass_t;
void IMU_LowPass_Init(IMU_LowPass_t *filter,float sample_hz,float cutoff_hz);
void IMU_LowPass_Update(IMU_LowPass_t *filter,float accel[3],float gyro[3]);
#endif
