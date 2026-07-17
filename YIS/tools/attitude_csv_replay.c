#include "imu_attitude.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CSV_COLS 15
#define DEG_TO_RAD_F (3.14159265358979323846f / 180.0f)
#define RAD_TO_DEG_F (180.0f / 3.14159265358979323846f)

typedef struct {
    int line;
    float v[CSV_COLS];
} CsvRow;

typedef struct {
    float *q;
    float *roll;
    float *pitch;
    float *yaw;
    float *roll_signed;
    float *pitch_signed;
    float *yaw_signed;
    size_t count;
    size_t capacity;
} ErrorSeries;

typedef struct {
    float acc_trust_min;
    float acc_trust_sum;
    float acc_trust_max;
    float bias_z_min_dps;
    float bias_z_sum_dps;
    float bias_z_max_dps;
    float static_time_max;
    size_t count;
} DebugStats;

static float wrap_deg(float x)
{
    while (x >= 180.0f) x -= 360.0f;
    while (x < -180.0f) x += 360.0f;
    return x;
}

static void q_normalize(float q[4])
{
    float n = sqrtf(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    if (n <= 0.0f) {
        q[0] = 1.0f;
        q[1] = q[2] = q[3] = 0.0f;
        return;
    }
    q[0] /= n;
    q[1] /= n;
    q[2] /= n;
    q[3] /= n;
}

static void q_mul(const float a[4], const float b[4], float out[4])
{
    out[0] = a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3];
    out[1] = a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2];
    out[2] = a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1];
    out[3] = a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0];
}

static void q_to_euler(const float q_in[4], float *roll, float *pitch, float *yaw)
{
    float q[4] = {q_in[0], q_in[1], q_in[2], q_in[3]};
    float sinp;
    q_normalize(q);
    *roll = atan2f(2.0f * (q[0] * q[1] + q[2] * q[3]),
                   1.0f - 2.0f * (q[1] * q[1] + q[2] * q[2])) *
            RAD_TO_DEG_F;
    sinp = 2.0f * (q[0] * q[2] - q[3] * q[1]);
    if (fabsf(sinp) >= 1.0f) {
        *pitch = copysignf(90.0f, sinp);
    } else {
        *pitch = asinf(sinp) * RAD_TO_DEG_F;
    }
    *yaw = atan2f(2.0f * (q[0] * q[3] + q[1] * q[2]),
                  1.0f - 2.0f * (q[2] * q[2] + q[3] * q[3])) *
           RAD_TO_DEG_F;
}

static void euler_to_q(float roll_deg, float pitch_deg, float yaw_deg, float q[4])
{
    const float cr = cosf(0.5f * roll_deg * DEG_TO_RAD_F);
    const float sr = sinf(0.5f * roll_deg * DEG_TO_RAD_F);
    const float cp = cosf(0.5f * pitch_deg * DEG_TO_RAD_F);
    const float sp = sinf(0.5f * pitch_deg * DEG_TO_RAD_F);
    const float cy = cosf(0.5f * yaw_deg * DEG_TO_RAD_F);
    const float sy = sinf(0.5f * yaw_deg * DEG_TO_RAD_F);

    q[0] = cr * cp * cy + sr * sp * sy;
    q[1] = sr * cp * cy - cr * sp * sy;
    q[2] = cr * sp * cy + sr * cp * sy;
    q[3] = cr * cp * sy - sr * sp * cy;
    q_normalize(q);
}

static float q_angle_error_deg(const float ref_in[4], const float est_in[4])
{
    float ref[4] = {ref_in[0], ref_in[1], ref_in[2], ref_in[3]};
    float est[4] = {est_in[0], est_in[1], est_in[2], est_in[3]};
    float conj[4];
    float dq[4];
    float w;
    q_normalize(ref);
    q_normalize(est);
    conj[0] = ref[0];
    conj[1] = -ref[1];
    conj[2] = -ref[2];
    conj[3] = -ref[3];
    q_mul(conj, est, dq);
    w = fabsf(dq[0]);
    if (w > 1.0f) w = 1.0f;
    return 2.0f * acosf(w) * RAD_TO_DEG_F;
}

static int cmp_float(const void *a, const void *b)
{
    const float af = *(const float *)a;
    const float bf = *(const float *)b;
    return (af > bf) - (af < bf);
}

static bool reserve_errors(ErrorSeries *s, size_t n)
{
    s->q = (float *)calloc(n, sizeof(float));
    s->roll = (float *)calloc(n, sizeof(float));
    s->pitch = (float *)calloc(n, sizeof(float));
    s->yaw = (float *)calloc(n, sizeof(float));
    s->roll_signed = (float *)calloc(n, sizeof(float));
    s->pitch_signed = (float *)calloc(n, sizeof(float));
    s->yaw_signed = (float *)calloc(n, sizeof(float));
    s->capacity = n;
    return s->q != NULL &&
           s->roll != NULL &&
           s->pitch != NULL &&
           s->yaw != NULL &&
           s->roll_signed != NULL &&
           s->pitch_signed != NULL &&
           s->yaw_signed != NULL;
}

static void free_errors(ErrorSeries *s)
{
    free(s->q);
    free(s->roll);
    free(s->pitch);
    free(s->yaw);
    free(s->roll_signed);
    free(s->pitch_signed);
    free(s->yaw_signed);
    memset(s, 0, sizeof(*s));
}

static void add_error(ErrorSeries *s, const CsvRow *row, const float est_q[4])
{
    float ref_q[4] = {row->v[7], row->v[8], row->v[9], row->v[10]};
    float ref_r, ref_p, ref_y;
    float est_r, est_p, est_y;
    if (s->count >= s->capacity) return;
    q_to_euler(ref_q, &ref_r, &ref_p, &ref_y);
    q_to_euler(est_q, &est_r, &est_p, &est_y);
    s->q[s->count] = q_angle_error_deg(ref_q, est_q);
    s->roll_signed[s->count] = wrap_deg(est_r - ref_r);
    s->pitch_signed[s->count] = wrap_deg(est_p - ref_p);
    s->yaw_signed[s->count] = wrap_deg(est_y - ref_y);
    s->roll[s->count] = fabsf(s->roll_signed[s->count]);
    s->pitch[s->count] = fabsf(s->pitch_signed[s->count]);
    s->yaw[s->count] = fabsf(s->yaw_signed[s->count]);
    s->count++;
}

static void print_metric_line(const char *label, const float *src, size_t n)
{
    float *tmp;
    double sum = 0.0;
    size_t i;
    if (n == 0) {
        printf("  %-10s no data\n", label);
        return;
    }
    tmp = (float *)malloc(n * sizeof(float));
    if (tmp == NULL) return;
    memcpy(tmp, src, n * sizeof(float));
    qsort(tmp, n, sizeof(float), cmp_float);
    for (i = 0; i < n; i++) sum += src[i];
    printf("  %-10s mean=%7.3f p50=%7.3f p95=%7.3f max=%7.3f deg\n",
           label,
           (float)(sum / (double)n),
           tmp[n / 2],
           tmp[(size_t)(0.95f * (float)(n - 1U))],
           tmp[n - 1U]);
    free(tmp);
}

static float metric_mean(const float *src, size_t n)
{
    double sum = 0.0;
    size_t i;
    if (n == 0U) return 0.0f;
    for (i = 0; i < n; i++) sum += src[i];
    return (float)(sum / (double)n);
}

static float metric_p95(const float *src, size_t n)
{
    float *tmp;
    float value;
    if (n == 0U) return 0.0f;
    tmp = (float *)malloc(n * sizeof(float));
    if (tmp == NULL) return 0.0f;
    memcpy(tmp, src, n * sizeof(float));
    qsort(tmp, n, sizeof(float), cmp_float);
    value = tmp[(size_t)(0.95f * (float)(n - 1U))];
    free(tmp);
    return value;
}

static float metric_max(const float *src, size_t n)
{
    float value = 0.0f;
    size_t i;
    for (i = 0; i < n; i++) {
        if (src[i] > value) value = src[i];
    }
    return value;
}

static void print_errors(const char *name, const ErrorSeries *s)
{
    double roll_signed_sum = 0.0;
    double pitch_signed_sum = 0.0;
    double yaw_signed_sum = 0.0;
    size_t i;
    printf("\n%s n=%u\n", name, (unsigned)s->count);
    print_metric_line("quat", s->q, s->count);
    print_metric_line("roll", s->roll, s->count);
    print_metric_line("pitch", s->pitch, s->count);
    print_metric_line("yaw", s->yaw, s->count);
    if (s->count > 0U) {
        for (i = 0; i < s->count; i++) {
            roll_signed_sum += s->roll_signed[i];
            pitch_signed_sum += s->pitch_signed[i];
            yaw_signed_sum += s->yaw_signed[i];
        }
        printf("  signed_mean roll=%7.3f pitch=%7.3f yaw=%7.3f deg\n",
               (float)(roll_signed_sum / (double)s->count),
               (float)(pitch_signed_sum / (double)s->count),
               (float)(yaw_signed_sum / (double)s->count));
    }
}

static void print_subset_stats(const char *name,
                               const CsvRow *rows,
                               size_t n,
                               const ErrorSeries *s,
                               int mode)
{
    float *q;
    float *roll;
    float *pitch;
    float *yaw;
    double roll_signed_sum = 0.0;
    double pitch_signed_sum = 0.0;
    double yaw_signed_sum = 0.0;
    size_t count = 0;
    size_t i;

    q = (float *)malloc(n * sizeof(float));
    roll = (float *)malloc(n * sizeof(float));
    pitch = (float *)malloc(n * sizeof(float));
    yaw = (float *)malloc(n * sizeof(float));
    if (q == NULL || roll == NULL || pitch == NULL || yaw == NULL) {
        free(q);
        free(roll);
        free(pitch);
        free(yaw);
        return;
    }

    for (i = 0; i < n && i < s->count; i++) {
        const float ax = rows[i].v[1];
        const float ay = rows[i].v[2];
        const float az = rows[i].v[3];
        const float gx = rows[i].v[4];
        const float gy = rows[i].v[5];
        const float gz = rows[i].v[6];
        const float acc_norm = sqrtf(ax * ax + ay * ay + az * az);
        const float acc_dev = fabsf(acc_norm - 9.80665f);
        const float gyro_norm = sqrtf(gx * gx + gy * gy + gz * gz);
        bool keep = false;

        if (mode == 0) {
            keep = (gyro_norm < 1.0f && acc_dev < 0.4f);
        } else if (mode == 1) {
            keep = (gyro_norm > 100.0f || acc_dev > 2.0f);
        } else if (mode == 2) {
            keep = (acc_dev > 2.0f);
        } else if (mode == 3) {
            keep = (gyro_norm > 300.0f);
        }

        if (keep) {
            q[count] = s->q[i];
            roll[count] = s->roll[i];
            pitch[count] = s->pitch[i];
            yaw[count] = s->yaw[i];
            roll_signed_sum += s->roll_signed[i];
            pitch_signed_sum += s->pitch_signed[i];
            yaw_signed_sum += s->yaw_signed[i];
            count++;
        }
    }

    printf("\n%s n=%u\n", name, (unsigned)count);
    print_metric_line("quat", q, count);
    print_metric_line("roll", roll, count);
    print_metric_line("pitch", pitch, count);
    print_metric_line("yaw", yaw, count);
    if (count > 0U) {
        printf("  signed_mean roll=%7.3f pitch=%7.3f yaw=%7.3f deg\n",
               (float)(roll_signed_sum / (double)count),
               (float)(pitch_signed_sum / (double)count),
               (float)(yaw_signed_sum / (double)count));
    }

    free(q);
    free(roll);
    free(pitch);
    free(yaw);
}

static bool same_segment_window(const CsvRow *rows, size_t start, size_t end)
{
    size_t i;
    for (i = start + 1U; i <= end; i++) {
        float dt = rows[i].v[0] - rows[i - 1U].v[0];
        if (dt <= 0.0f || dt > 0.02f) {
            return false;
        }
    }
    return true;
}

static void replay_current_c(const CsvRow *rows,
                             size_t n,
                             const IMU_Attitude_Config_t *config,
                             float gx_scale,
                             float gy_scale,
                             float gz_scale,
                             float roll_offset_deg,
                             float pitch_offset_deg,
                             float yaw_offset_deg,
                             bool align_to_ref,
                             ErrorSeries *out,
                             DebugStats *debug);

static void print_worst_windows(const CsvRow *rows, size_t n, const ErrorSeries *s)
{
    float best_score[5] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
    size_t best_start[5] = {0U, 0U, 0U, 0U, 0U};
    size_t best_end[5] = {0U, 0U, 0U, 0U, 0U};
    size_t i;

    for (i = 0; i < n && i < s->count; i += 20U) {
        size_t end = i;
        float q_sum = 0.0f;
        float yaw_sum = 0.0f;
        size_t count = 0;
        size_t slot;

        while (end + 1U < n &&
               end + 1U < s->count &&
               rows[end + 1U].v[0] - rows[i].v[0] <= 1.0f) {
            end++;
        }
        if (end <= i + 20U || !same_segment_window(rows, i, end)) {
            continue;
        }
        for (slot = i; slot <= end; slot++) {
            q_sum += s->q[slot];
            yaw_sum += s->yaw[slot];
            count++;
        }
        if (count > 0U) {
            float score = q_sum / (float)count;
            for (slot = 0; slot < 5U; slot++) {
                if (score > best_score[slot]) {
                    size_t move;
                    for (move = 4U; move > slot; move--) {
                        best_score[move] = best_score[move - 1U];
                        best_start[move] = best_start[move - 1U];
                        best_end[move] = best_end[move - 1U];
                    }
                    best_score[slot] = score;
                    best_start[slot] = i;
                    best_end[slot] = end;
                    break;
                }
            }
            (void)yaw_sum;
        }
    }

    printf("\nworst_1s_windows_by_baseline_quat_mean\n");
    for (i = 0; i < 5U; i++) {
        float q_sum = 0.0f;
        float roll_sum = 0.0f;
        float pitch_sum = 0.0f;
        float yaw_sum = 0.0f;
        size_t count = 0;
        size_t j;
        if (best_score[i] <= 0.0f) continue;
        for (j = best_start[i]; j <= best_end[i]; j++) {
            q_sum += s->q[j];
            roll_sum += s->roll[j];
            pitch_sum += s->pitch[j];
            yaw_sum += s->yaw[j];
            count++;
        }
        printf("  rank=%u line=%d-%d t=%.3f..%.3f mean_quat=%.3f mean_roll=%.3f mean_pitch=%.3f mean_yaw=%.3f\n",
               (unsigned)(i + 1U),
               rows[best_start[i]].line,
               rows[best_end[i]].line,
               rows[best_start[i]].v[0],
               rows[best_end[i]].v[0],
               q_sum / (float)count,
               roll_sum / (float)count,
               pitch_sum / (float)count,
               yaw_sum / (float)count);
    }
}

static void print_pitch_offset_sweep(const CsvRow *rows,
                                     size_t n,
                                     const IMU_Attitude_Config_t *config)
{
    const float offsets[] = {0.50f, 0.60f, 0.697f, 0.75f, 0.80f,
                             0.85f, 0.90f, 0.955f, 1.00f, 1.05f,
                             1.10f, 1.20f};
    size_t i;

    printf("\npitch_offset_sweep\n");
    printf("  offset_deg mean_quat quat_p95 max_quat roll_p95 pitch_p95 yaw_p95\n");
    for (i = 0; i < sizeof(offsets) / sizeof(offsets[0]); i++) {
        ErrorSeries s = {0};
        if (!reserve_errors(&s, n)) {
            free_errors(&s);
            return;
        }
        replay_current_c(rows,
                         n,
                         config,
                         1.0f,
                         1.0f,
                         1.0f,
                         0.0f,
                         offsets[i],
                         0.0f,
                         true,
                         &s,
                         NULL);
        printf("  %9.3f %9.3f %8.3f %8.3f %8.3f %9.3f %7.3f\n",
               offsets[i],
               metric_mean(s.q, s.count),
               metric_p95(s.q, s.count),
               metric_max(s.q, s.count),
               metric_p95(s.roll, s.count),
               metric_p95(s.pitch, s.count),
               metric_p95(s.yaw, s.count));
        free_errors(&s);
    }
}

static bool parse_csv(const char *path, CsvRow **rows_out, size_t *count_out)
{
    FILE *fp = fopen(path, "r");
    CsvRow *rows = NULL;
    size_t count = 0;
    size_t cap = 0;
    char line[1024];
    int line_no = 0;

    if (fp == NULL) return false;
    (void)fgets(line, sizeof(line), fp);
    line_no++;
    while (fgets(line, sizeof(line), fp) != NULL) {
        char *tok;
        CsvRow row;
        int col = 0;
        line_no++;
        tok = strtok(line, ",\r\n");
        while (tok != NULL && col < CSV_COLS) {
            row.v[col++] = strtof(tok, NULL);
            tok = strtok(NULL, ",\r\n");
        }
        if (col != CSV_COLS) continue;
        row.line = line_no;
        if (count == cap) {
            size_t next_cap = (cap == 0U) ? 4096U : cap * 2U;
            CsvRow *next = (CsvRow *)realloc(rows, next_cap * sizeof(CsvRow));
            if (next == NULL) {
                free(rows);
                fclose(fp);
                return false;
            }
            rows = next;
            cap = next_cap;
        }
        rows[count++] = row;
    }
    fclose(fp);
    *rows_out = rows;
    *count_out = count;
    return true;
}

static void add_recorded_errors(const CsvRow *rows, size_t n, ErrorSeries *out)
{
    size_t i;
    for (i = 0; i < n; i++) {
        float q[4] = {rows[i].v[11], rows[i].v[12], rows[i].v[13], rows[i].v[14]};
        add_error(out, &rows[i], q);
    }
}

static void exp_delta_q(float wx, float wy, float wz, float dt, float dq[4])
{
    float norm = sqrtf(wx * wx + wy * wy + wz * wz);
    float angle = norm * dt;
    if (angle < 1.0e-12f || norm < 1.0e-12f) {
        dq[0] = 1.0f;
        dq[1] = 0.5f * wx * dt;
        dq[2] = 0.5f * wy * dt;
        dq[3] = 0.5f * wz * dt;
        return;
    }
    dq[0] = cosf(0.5f * angle);
    dq[1] = wx * sinf(0.5f * angle) / norm;
    dq[2] = wy * sinf(0.5f * angle) / norm;
    dq[3] = wz * sinf(0.5f * angle) / norm;
}

static void replay_gyro_only(const CsvRow *rows, size_t n, ErrorSeries *out)
{
    size_t i = 0;
    while (i < n) {
        size_t start = i;
        float q[4] = {rows[i].v[7], rows[i].v[8], rows[i].v[9], rows[i].v[10]};
        float last_t = rows[i].v[0];
        q_normalize(q);
        add_error(out, &rows[i], q);
        i++;
        while (i < n) {
            float dt = rows[i].v[0] - rows[i - 1U].v[0];
            if (dt <= 0.0f || dt > 0.02f) break;
            last_t = rows[i - 1U].v[0];
            (void)last_t;
            {
                float dq[4];
                float next[4];
                exp_delta_q(rows[i].v[4] * DEG_TO_RAD_F,
                            rows[i].v[5] * DEG_TO_RAD_F,
                            rows[i].v[6] * DEG_TO_RAD_F,
                            dt,
                            dq);
                q_mul(q, dq, next);
                memcpy(q, next, sizeof(q));
                q_normalize(q);
            }
            add_error(out, &rows[i], q);
            i++;
        }
        if (start == i) i++;
    }
}

static void replay_current_tilt_gyro_yaw_variant(const CsvRow *rows,
                                                 size_t n,
                                                 const IMU_Attitude_Config_t *config,
                                                 bool use_bias,
                                                 float gyro_norm_limit_dps,
                                                 ErrorSeries *out)
{
    size_t i = 0;
    while (i < n) {
        IMU_Attitude_t att;
        size_t start = i;
        float gyro_q[4] = {rows[i].v[7], rows[i].v[8], rows[i].v[9], rows[i].v[10]};

        IMU_Attitude_Init(&att, config);
        q_normalize(gyro_q);

        while (i < n) {
            float dt = 0.0f;
            uint32_t timestamp_us;
            bool ok;

            if (i > start) {
                dt = rows[i].v[0] - rows[i - 1U].v[0];
                if (dt <= 0.0f || dt > 0.02f) break;
                {
                    float dq[4];
                    float next[4];
                    float gx = rows[i].v[4];
                    float gy = rows[i].v[5];
                    float gz = rows[i].v[6];
                    if (use_bias) {
                        gx -= att.gyro_bias[0] * RAD_TO_DEG_F;
                        gy -= att.gyro_bias[1] * RAD_TO_DEG_F;
                        gz -= att.gyro_bias[2] * RAD_TO_DEG_F;
                    }
                    if (gyro_norm_limit_dps > 0.0f) {
                        const float norm = sqrtf(gx * gx + gy * gy + gz * gz);
                        if (norm > gyro_norm_limit_dps) {
                            const float scale = gyro_norm_limit_dps / norm;
                            gx *= scale;
                            gy *= scale;
                            gz *= scale;
                        }
                    }
                    exp_delta_q(gx * DEG_TO_RAD_F,
                                gy * DEG_TO_RAD_F,
                                gz * DEG_TO_RAD_F,
                                dt,
                                dq);
                    q_mul(gyro_q, dq, next);
                    memcpy(gyro_q, next, sizeof(gyro_q));
                    q_normalize(gyro_q);
                }
            }

            timestamp_us = (uint32_t)lrintf(rows[i].v[0] * 1000000.0f);
            ok = IMU_Attitude_Update(&att,
                                     rows[i].v[1],
                                     rows[i].v[2],
                                     rows[i].v[3],
                                     rows[i].v[4],
                                     rows[i].v[5],
                                     rows[i].v[6],
                                     timestamp_us);
            if (ok) {
                float att_q[4] = {att.q0, att.q1, att.q2, att.q3};
                float att_roll;
                float att_pitch;
                float att_yaw;
                float gyro_roll;
                float gyro_pitch;
                float gyro_yaw;
                float out_q[4];

                q_to_euler(att_q, &att_roll, &att_pitch, &att_yaw);
                q_to_euler(gyro_q, &gyro_roll, &gyro_pitch, &gyro_yaw);
                (void)att_yaw;
                (void)gyro_roll;
                (void)gyro_pitch;
                euler_to_q(att_roll, att_pitch, gyro_yaw, out_q);
                add_error(out, &rows[i], out_q);
            }
            i++;
        }
        if (start == i) i++;
    }
}

static void replay_current_tilt_gyro_yaw(const CsvRow *rows,
                                         size_t n,
                                         const IMU_Attitude_Config_t *config,
                                         ErrorSeries *out)
{
    replay_current_tilt_gyro_yaw_variant(rows, n, config, false, 0.0f, out);
}

static void replay_current_c(const CsvRow *rows,
                             size_t n,
                             const IMU_Attitude_Config_t *config,
                             float gx_scale,
                             float gy_scale,
                             float gz_scale,
                             float roll_offset_deg,
                             float pitch_offset_deg,
                             float yaw_offset_deg,
                             bool align_to_ref,
                             ErrorSeries *out,
                             DebugStats *debug)
{
    size_t i = 0;
    while (i < n) {
        IMU_Attitude_t att;
        size_t start = i;
        bool aligned = false;
        IMU_Attitude_Init(&att, config);

        while (i < n) {
            float dt;
            uint32_t timestamp_us;
            bool ok;
            if (i > start) {
                dt = rows[i].v[0] - rows[i - 1U].v[0];
                if (dt <= 0.0f || dt > 0.02f) break;
            }

            timestamp_us = (uint32_t)lrintf(rows[i].v[0] * 1000000.0f);
            ok = IMU_Attitude_Update(&att,
                                     rows[i].v[1],
                                     rows[i].v[2],
                                     rows[i].v[3],
                                     rows[i].v[4] * gx_scale,
                                     rows[i].v[5] * gy_scale,
                                     rows[i].v[6] * gz_scale,
                                     timestamp_us);
            if (ok) {
                float q[4];
                if (align_to_ref && !aligned) {
                    float ref_q[4] = {rows[i].v[7], rows[i].v[8], rows[i].v[9], rows[i].v[10]};
                    float rr, pp, yy;
                    q_to_euler(ref_q, &rr, &pp, &yy);
                    IMU_Attitude_AlignEuler(&att, rr, pp, yy);
                    aligned = true;
                }
                q[0] = att.output_q0;
                q[1] = att.output_q1;
                q[2] = att.output_q2;
                q[3] = att.output_q3;
                if (roll_offset_deg != 0.0f ||
                    pitch_offset_deg != 0.0f ||
                    yaw_offset_deg != 0.0f) {
                    float rr, pp, yy;
                    q_to_euler(q, &rr, &pp, &yy);
                    euler_to_q(rr + roll_offset_deg,
                               pp + pitch_offset_deg,
                               yy + yaw_offset_deg,
                               q);
                }
                add_error(out, &rows[i], q);
                if (debug != NULL) {
                    float bz = att.gyro_bias[2] * RAD_TO_DEG_F;
                    if (debug->count == 0U) {
                        debug->acc_trust_min = att.acc_trust;
                        debug->acc_trust_max = att.acc_trust;
                        debug->bias_z_min_dps = bz;
                        debug->bias_z_max_dps = bz;
                    }
                    if (att.acc_trust < debug->acc_trust_min) debug->acc_trust_min = att.acc_trust;
                    if (att.acc_trust > debug->acc_trust_max) debug->acc_trust_max = att.acc_trust;
                    if (bz < debug->bias_z_min_dps) debug->bias_z_min_dps = bz;
                    if (bz > debug->bias_z_max_dps) debug->bias_z_max_dps = bz;
                    if (att.static_time_s > debug->static_time_max) debug->static_time_max = att.static_time_s;
                    debug->acc_trust_sum += att.acc_trust;
                    debug->bias_z_sum_dps += bz;
                    debug->count++;
                }
            }
            i++;
        }
    }
}

static void print_segments(const CsvRow *rows, size_t n)
{
    size_t i = 0;
    unsigned seg = 0U;
    while (i < n) {
        size_t start = i;
        while (i + 1U < n) {
            float dt = rows[i + 1U].v[0] - rows[i].v[0];
            if (dt <= 0.0f || dt > 0.02f) break;
            i++;
        }
        printf("segment %u: line %d-%d rows=%u t=%.3f..%.3f duration=%.3f s\n",
               seg++,
               rows[start].line,
               rows[i].line,
               (unsigned)(i - start + 1U),
               rows[start].v[0],
               rows[i].v[0],
               rows[i].v[0] - rows[start].v[0]);
        i++;
    }
}

int main(int argc, char **argv)
{
    CsvRow *rows = NULL;
    size_t n = 0;
    ErrorSeries recorded = {0};
    ErrorSeries current = {0};
    ErrorSeries current_deadband0 = {0};
    ErrorSeries current_kp2 = {0};
    ErrorSeries current_kp4 = {0};
    ErrorSeries current_no_integral = {0};
    ErrorSeries current_gz_0p99 = {0};
    ErrorSeries current_gz_1p01 = {0};
    ErrorSeries current_gz_0p999 = {0};
    ErrorSeries current_gz_1p001 = {0};
    ErrorSeries current_gyro_0p99 = {0};
    ErrorSeries current_gyro_1p01 = {0};
    ErrorSeries current_offset_rp = {0};
    ErrorSeries current_offset_rpy = {0};
    ErrorSeries current_static_offset_rp = {0};
    ErrorSeries current_static_offset_rpy = {0};
    ErrorSeries current_static_pitch_only = {0};
    ErrorSeries current_global_pitch_only = {0};
    ErrorSeries current_kp2_static_pitch = {0};
    ErrorSeries current_kp2_global_pitch = {0};
    ErrorSeries gyro_only = {0};
    ErrorSeries current_tilt_gyro_yaw = {0};
    ErrorSeries current_tilt_gyro_yaw_bias = {0};
    ErrorSeries current_tilt_gyro_yaw_limit700 = {0};
    ErrorSeries current_tilt_gyro_yaw_bias_limit700 = {0};
    DebugStats debug = {0};
    const IMU_Attitude_Config_t default_config = {
        3.0f,
        0.03f,
        0.2f,
        0.08f,
        0.035f,
        0.0008f,
        0.018f,
        0.030f
    };
    IMU_Attitude_Config_t deadband0_config = default_config;
    IMU_Attitude_Config_t kp2_config = default_config;
    IMU_Attitude_Config_t kp4_config = default_config;
    IMU_Attitude_Config_t no_integral_config = default_config;

    deadband0_config.gyro_deadband_dps = 0.0f;
    kp2_config.kp = 2.0f;
    kp4_config.kp = 4.0f;
    no_integral_config.ki = 0.0f;

    if (argc != 2) {
        fprintf(stderr, "usage: %s <YIS106+attitude.csv>\n", argv[0]);
        return 2;
    }
    if (!parse_csv(argv[1], &rows, &n)) {
        fprintf(stderr, "failed to read CSV: %s\n", argv[1]);
        return 1;
    }
    if (!reserve_errors(&recorded, n) ||
        !reserve_errors(&current, n) ||
        !reserve_errors(&current_deadband0, n) ||
        !reserve_errors(&current_kp2, n) ||
        !reserve_errors(&current_kp4, n) ||
        !reserve_errors(&current_no_integral, n) ||
        !reserve_errors(&current_gz_0p99, n) ||
        !reserve_errors(&current_gz_1p01, n) ||
        !reserve_errors(&current_gz_0p999, n) ||
        !reserve_errors(&current_gz_1p001, n) ||
        !reserve_errors(&current_gyro_0p99, n) ||
        !reserve_errors(&current_gyro_1p01, n) ||
        !reserve_errors(&current_offset_rp, n) ||
        !reserve_errors(&current_offset_rpy, n) ||
        !reserve_errors(&current_static_offset_rp, n) ||
        !reserve_errors(&current_static_offset_rpy, n) ||
        !reserve_errors(&current_static_pitch_only, n) ||
        !reserve_errors(&current_global_pitch_only, n) ||
        !reserve_errors(&current_kp2_static_pitch, n) ||
        !reserve_errors(&current_kp2_global_pitch, n) ||
        !reserve_errors(&gyro_only, n) ||
        !reserve_errors(&current_tilt_gyro_yaw, n) ||
        !reserve_errors(&current_tilt_gyro_yaw_bias, n) ||
        !reserve_errors(&current_tilt_gyro_yaw_limit700, n) ||
        !reserve_errors(&current_tilt_gyro_yaw_bias_limit700, n)) {
        fprintf(stderr, "out of memory\n");
        free(rows);
        return 1;
    }

    printf("rows=%u\n", (unsigned)n);
    print_segments(rows, n);

    add_recorded_errors(rows, n, &recorded);
    replay_current_c(rows, n, &default_config, 1.0f, 1.0f, 1.0f, 0.0f, 0.0f, 0.0f, true, &current, &debug);
    replay_current_c(rows, n, &deadband0_config, 1.0f, 1.0f, 1.0f, 0.0f, 0.0f, 0.0f, true, &current_deadband0, NULL);
    replay_current_c(rows, n, &kp2_config, 1.0f, 1.0f, 1.0f, 0.0f, 0.0f, 0.0f, true, &current_kp2, NULL);
    replay_current_c(rows, n, &kp4_config, 1.0f, 1.0f, 1.0f, 0.0f, 0.0f, 0.0f, true, &current_kp4, NULL);
    replay_current_c(rows, n, &no_integral_config, 1.0f, 1.0f, 1.0f, 0.0f, 0.0f, 0.0f, true, &current_no_integral, NULL);
    replay_current_c(rows, n, &default_config, 1.0f, 1.0f, 0.99f, 0.0f, 0.0f, 0.0f, true, &current_gz_0p99, NULL);
    replay_current_c(rows, n, &default_config, 1.0f, 1.0f, 1.01f, 0.0f, 0.0f, 0.0f, true, &current_gz_1p01, NULL);
    replay_current_c(rows, n, &default_config, 1.0f, 1.0f, 0.999f, 0.0f, 0.0f, 0.0f, true, &current_gz_0p999, NULL);
    replay_current_c(rows, n, &default_config, 1.0f, 1.0f, 1.001f, 0.0f, 0.0f, 0.0f, true, &current_gz_1p001, NULL);
    replay_current_c(rows, n, &default_config, 0.99f, 0.99f, 0.99f, 0.0f, 0.0f, 0.0f, true, &current_gyro_0p99, NULL);
    replay_current_c(rows, n, &default_config, 1.01f, 1.01f, 1.01f, 0.0f, 0.0f, 0.0f, true, &current_gyro_1p01, NULL);
    replay_current_c(rows, n, &default_config, 1.0f, 1.0f, 1.0f, -0.315f, 0.955f, 0.0f, true, &current_offset_rp, NULL);
    replay_current_c(rows, n, &default_config, 1.0f, 1.0f, 1.0f, -0.315f, 0.955f, 0.514f, true, &current_offset_rpy, NULL);
    replay_current_c(rows, n, &default_config, 1.0f, 1.0f, 1.0f, 0.054f, 0.697f, 0.0f, true, &current_static_offset_rp, NULL);
    replay_current_c(rows, n, &default_config, 1.0f, 1.0f, 1.0f, 0.054f, 0.697f, 1.153f, true, &current_static_offset_rpy, NULL);
    replay_current_c(rows, n, &default_config, 1.0f, 1.0f, 1.0f, 0.0f, 0.697f, 0.0f, true, &current_static_pitch_only, NULL);
    replay_current_c(rows, n, &default_config, 1.0f, 1.0f, 1.0f, 0.0f, 0.955f, 0.0f, true, &current_global_pitch_only, NULL);
    replay_current_c(rows, n, &kp2_config, 1.0f, 1.0f, 1.0f, 0.0f, 0.697f, 0.0f, true, &current_kp2_static_pitch, NULL);
    replay_current_c(rows, n, &kp2_config, 1.0f, 1.0f, 1.0f, 0.0f, 0.955f, 0.0f, true, &current_kp2_global_pitch, NULL);
    replay_gyro_only(rows, n, &gyro_only);
    replay_current_tilt_gyro_yaw(rows, n, &default_config, &current_tilt_gyro_yaw);
    replay_current_tilt_gyro_yaw_variant(rows, n, &default_config, true, 0.0f, &current_tilt_gyro_yaw_bias);
    replay_current_tilt_gyro_yaw_variant(rows, n, &default_config, false, 700.0f, &current_tilt_gyro_yaw_limit700);
    replay_current_tilt_gyro_yaw_variant(rows, n, &default_config, true, 700.0f, &current_tilt_gyro_yaw_bias_limit700);

    print_errors("recorded_firmware_algo_vs_yis", &recorded);
    print_errors("replay_current_c_aligned_vs_yis", &current);
    print_errors("candidate_deadband0_vs_yis", &current_deadband0);
    print_errors("candidate_kp2_vs_yis", &current_kp2);
    print_errors("candidate_kp4_vs_yis", &current_kp4);
    print_errors("candidate_no_integral_vs_yis", &current_no_integral);
    print_errors("candidate_gz_scale_0p99_vs_yis", &current_gz_0p99);
    print_errors("candidate_gz_scale_1p01_vs_yis", &current_gz_1p01);
    print_errors("candidate_gz_scale_0p999_vs_yis", &current_gz_0p999);
    print_errors("candidate_gz_scale_1p001_vs_yis", &current_gz_1p001);
    print_errors("candidate_gyro_scale_0p99_vs_yis", &current_gyro_0p99);
    print_errors("candidate_gyro_scale_1p01_vs_yis", &current_gyro_1p01);
    print_errors("candidate_euler_offset_rp_vs_yis", &current_offset_rp);
    print_errors("candidate_euler_offset_rpy_vs_yis", &current_offset_rpy);
    print_errors("candidate_static_offset_rp_vs_yis", &current_static_offset_rp);
    print_errors("candidate_static_offset_rpy_vs_yis", &current_static_offset_rpy);
    print_errors("candidate_static_pitch_only_vs_yis", &current_static_pitch_only);
    print_errors("candidate_global_pitch_only_vs_yis", &current_global_pitch_only);
    print_errors("candidate_kp2_static_pitch_vs_yis", &current_kp2_static_pitch);
    print_errors("candidate_kp2_global_pitch_vs_yis", &current_kp2_global_pitch);
    print_errors("gyro_only_expmap_vs_yis", &gyro_only);
    print_errors("candidate_current_tilt_gyro_yaw_vs_yis", &current_tilt_gyro_yaw);
    print_errors("candidate_current_tilt_gyro_yaw_bias_vs_yis", &current_tilt_gyro_yaw_bias);
    print_errors("candidate_current_tilt_gyro_yaw_limit700_vs_yis", &current_tilt_gyro_yaw_limit700);
    print_errors("candidate_current_tilt_gyro_yaw_bias_limit700_vs_yis", &current_tilt_gyro_yaw_bias_limit700);
    print_subset_stats("baseline_static_like_vs_yis", rows, n, &current, 0);
    print_subset_stats("baseline_dynamic_like_vs_yis", rows, n, &current, 1);
    print_subset_stats("baseline_high_accel_vs_yis", rows, n, &current, 2);
    print_subset_stats("baseline_high_gyro_vs_yis", rows, n, &current, 3);
    print_worst_windows(rows, n, &current);
    print_pitch_offset_sweep(rows, n, &default_config);

    if (debug.count > 0U) {
        printf("\nreplay_current_c_debug n=%u\n", (unsigned)debug.count);
        printf("  acc_trust min=%.3f mean=%.3f max=%.3f\n",
               debug.acc_trust_min,
               debug.acc_trust_sum / (float)debug.count,
               debug.acc_trust_max);
        printf("  gyro_bias_z_dps min=%.4f mean=%.4f max=%.4f\n",
               debug.bias_z_min_dps,
               debug.bias_z_sum_dps / (float)debug.count,
               debug.bias_z_max_dps);
        printf("  static_time_s max=%.3f\n", debug.static_time_max);
    }

    free_errors(&recorded);
    free_errors(&current);
    free_errors(&current_deadband0);
    free_errors(&current_kp2);
    free_errors(&current_kp4);
    free_errors(&current_no_integral);
    free_errors(&current_gz_0p99);
    free_errors(&current_gz_1p01);
    free_errors(&current_gz_0p999);
    free_errors(&current_gz_1p001);
    free_errors(&current_gyro_0p99);
    free_errors(&current_gyro_1p01);
    free_errors(&current_offset_rp);
    free_errors(&current_offset_rpy);
    free_errors(&current_static_offset_rp);
    free_errors(&current_static_offset_rpy);
    free_errors(&current_static_pitch_only);
    free_errors(&current_global_pitch_only);
    free_errors(&current_kp2_static_pitch);
    free_errors(&current_kp2_global_pitch);
    free_errors(&gyro_only);
    free_errors(&current_tilt_gyro_yaw);
    free_errors(&current_tilt_gyro_yaw_bias);
    free_errors(&current_tilt_gyro_yaw_limit700);
    free_errors(&current_tilt_gyro_yaw_bias_limit700);
    free(rows);
    return 0;
}
