#include "axis_map.h"
#include <assert.h>
#include <math.h>
#include <string.h>

int main(void)
{
    const float in[3] = {1.0f, 2.0f, 3.0f};
    float out[3];
    const AxisMap_t z90 = {{{0.0f, -1.0f, 0.0f},
                            {1.0f,  0.0f, 0.0f},
                            {0.0f,  0.0f, 1.0f}}};
    AxisMap_Apply(&AXIS_MAP_ICM42688, in, out);
    assert(memcmp(out, in, sizeof(out)) == 0);
    AxisMap_Apply(&AXIS_MAP_YIS106, in, out);
    assert(memcmp(out, in, sizeof(out)) == 0);
    AxisMap_Apply(&z90, in, out);
    assert(fabsf(out[0] + 2.0f) < 1.0e-6f);
    assert(fabsf(out[1] - 1.0f) < 1.0e-6f);
    assert(fabsf(out[2] - 3.0f) < 1.0e-6f);
    return 0;
}
