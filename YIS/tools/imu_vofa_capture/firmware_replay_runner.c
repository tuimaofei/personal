#include "imu_attitude.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define VOFA_FIELD_COUNT 15
#define LINE_BUFFER_SIZE 1024
#define RAD_TO_DEG 57.295779513082320876f

static bool parse_vofa_values(char *line, float values[VOFA_FIELD_COUNT])
{
    char *cursor = line;

    for (int idx = 0; idx < VOFA_FIELD_COUNT; idx++) {
        char *end = cursor;
        values[idx] = strtof(cursor, &end);
        if (end == cursor) {
            return false;
        }
        cursor = end;
        if (idx + 1 < VOFA_FIELD_COUNT) {
            if (*cursor != ',') {
                return false;
            }
            cursor++;
        }
    }
    return true;
}

static uint32_t timestamp_us_from_seconds(float t_s)
{
    if (t_s <= 0.0f) {
        return 0U;
    }
    return (uint32_t)(t_s * 1000000.0f + 0.5f);
}

int main(int argc, char **argv)
{
    FILE *input;
    char line[LINE_BUFFER_SIZE];
    IMU_Attitude_t attitude;
    uint32_t index = 0U;

    if (argc != 2) {
        fprintf(stderr, "usage: %s <vofa_csv>\n", argv[0]);
        return 2;
    }

    input = fopen(argv[1], "r");
    if (input == NULL) {
        fprintf(stderr, "failed to open input csv: %s\n", argv[1]);
        return 2;
    }

    if (fgets(line, sizeof(line), input) == NULL) {
        fclose(input);
        fprintf(stderr, "empty input csv\n");
        return 2;
    }

    IMU_Attitude_Init(&attitude, 0);
    printf("index,t_s,q0,q1,q2,q3,roll,pitch,yaw,acc_trust,bias_x_dps,bias_y_dps,bias_z_dps,static_time_s,update_rate_hz\n");

    while (fgets(line, sizeof(line), input) != NULL) {
        float values[VOFA_FIELD_COUNT];
        uint32_t timestamp_us;
        bool updated;

        if (line[0] == '\0' || line[0] == '\r' || line[0] == '\n') {
            continue;
        }

        if (!parse_vofa_values(line, values)) {
            fclose(input);
            fprintf(stderr, "failed to parse VOFA row at index %lu\n", (unsigned long)index);
            return 2;
        }

        timestamp_us = timestamp_us_from_seconds(values[0]);
        updated = IMU_Attitude_Update(&attitude,
                                      values[1],
                                      values[2],
                                      values[3],
                                      values[4],
                                      values[5],
                                      values[6],
                                      timestamp_us);
        if (!updated && !attitude.initialized) {
            index++;
            continue;
        }

        printf("%lu,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f\n",
               (unsigned long)index,
               values[0],
               attitude.q0,
               attitude.q1,
               attitude.q2,
               attitude.q3,
               attitude.roll,
               attitude.pitch,
               attitude.yaw,
               attitude.acc_trust,
               attitude.gyro_bias[0] * RAD_TO_DEG,
               attitude.gyro_bias[1] * RAD_TO_DEG,
               attitude.gyro_bias[2] * RAD_TO_DEG,
               attitude.static_time_s,
               attitude.update_rate_hz);
        index++;
    }

    fclose(input);
    return 0;
}
