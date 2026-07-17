#ifndef AXIS_MAP_H
#define AXIS_MAP_H

typedef struct { float m[3][3]; } AxisMap_t;
extern const AxisMap_t AXIS_MAP_IDENTITY;
extern const AxisMap_t AXIS_MAP_ICM42688;
extern const AxisMap_t AXIS_MAP_ICM45686;
extern const AxisMap_t AXIS_MAP_YIS106;
void AxisMap_Apply(const AxisMap_t *map, const float in[3], float out[3]);

#endif
