#include "sample_scheduler.h"

void SampleScheduler_Init(SampleScheduler_t *s, uint32_t now, uint32_t period)
{
    s->period_us = period;
    s->next_due_us = now + period;
}

bool SampleScheduler_TakeDue(SampleScheduler_t *s, uint32_t now)
{
    if ((int32_t)(now - s->next_due_us) < 0) {
        return false;
    }
    do {
        s->next_due_us += s->period_us;
    } while ((int32_t)(now - s->next_due_us) >= 0);
    return true;
}

bool SampleTimestamp_IsPlausible(uint32_t previous, uint32_t current,
                                 uint32_t min_dt_us, uint32_t max_dt_us)
{
    uint32_t delta = current - previous;
    return delta >= min_dt_us && delta <= max_dt_us;
}
