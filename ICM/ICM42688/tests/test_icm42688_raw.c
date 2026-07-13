#include <assert.h>
#include <limits.h>
#include <stdint.h>

#include "icm42688_raw.h"

int main(void)
{
    static const uint8_t bytes[14] = {
        0x12U, 0x34U,
        0x7FU, 0xFFU,
        0x80U, 0x00U,
        0x00U, 0x01U,
        0xFFU, 0xFFU,
        0x12U, 0x34U,
        0xEDU, 0xCCU
    };
    ICM42688_RawData_t raw;

    ICM42688_DecodeRaw14(bytes, &raw);

    assert(raw.accel_x == INT16_MAX);
    assert(raw.accel_y == INT16_MIN);
    assert(raw.accel_z == 1);
    assert(raw.gyro_x == -1);
    assert(raw.gyro_y == 0x1234);
    assert(raw.gyro_z == -0x1234);

    return 0;
}
