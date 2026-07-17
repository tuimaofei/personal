#include "axis_map.h"

#define IDENTITY_MAP {{{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}}}
const AxisMap_t AXIS_MAP_IDENTITY = IDENTITY_MAP;
const AxisMap_t AXIS_MAP_ICM42688 = IDENTITY_MAP;
const AxisMap_t AXIS_MAP_ICM45686 = IDENTITY_MAP;
const AxisMap_t AXIS_MAP_YIS106 = IDENTITY_MAP;

void AxisMap_Apply(const AxisMap_t *map, const float in[3], float out[3])
{
    float result[3];
    unsigned int row;
    for (row = 0U; row < 3U; ++row) {
        result[row] = map->m[row][0] * in[0]
                    + map->m[row][1] * in[1]
                    + map->m[row][2] * in[2];
    }
    out[0] = result[0];
    out[1] = result[1];
    out[2] = result[2];
}
