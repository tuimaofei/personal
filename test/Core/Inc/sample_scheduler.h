#ifndef SAMPLE_SCHEDULER_H
#define SAMPLE_SCHEDULER_H

#include <stdbool.h>
#include <stdint.h>

typedef struct { uint32_t next_due_us; uint32_t period_us; } SampleScheduler_t;
void SampleScheduler_Init(SampleScheduler_t *s, uint32_t now, uint32_t period);
bool SampleScheduler_TakeDue(SampleScheduler_t *s, uint32_t now);
bool SampleTimestamp_IsPlausible(uint32_t previous, uint32_t current,
                                 uint32_t min_dt_us, uint32_t max_dt_us);

#endif
