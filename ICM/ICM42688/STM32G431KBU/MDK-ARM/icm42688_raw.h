#ifndef __ICM42688_RAW_H
#define __ICM42688_RAW_H

#include <stdint.h>

typedef struct
{
    int16_t accel_x;
    int16_t accel_y;
    int16_t accel_z;
    int16_t gyro_x;
    int16_t gyro_y;
    int16_t gyro_z;
} ICM42688_RawData_t;

static inline void ICM42688_DecodeRaw14(const uint8_t data[14], ICM42688_RawData_t *raw)
{
    raw->accel_x = (int16_t)(((uint16_t)data[2] << 8) | data[3]);
    raw->accel_y = (int16_t)(((uint16_t)data[4] << 8) | data[5]);
    raw->accel_z = (int16_t)(((uint16_t)data[6] << 8) | data[7]);
    raw->gyro_x = (int16_t)(((uint16_t)data[8] << 8) | data[9]);
    raw->gyro_y = (int16_t)(((uint16_t)data[10] << 8) | data[11]);
    raw->gyro_z = (int16_t)(((uint16_t)data[12] << 8) | data[13]);
}

#endif /* __ICM42688_RAW_H */
