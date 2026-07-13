#include "sample_scheduler.h"
#include <assert.h>
#include <stdint.h>

int main(void)
{
    SampleScheduler_t s;
    SampleScheduler_Init(&s, 100U, 5000U);
    assert(!SampleScheduler_TakeDue(&s, 5099U));
    assert(SampleScheduler_TakeDue(&s, 5100U));
    assert(!SampleScheduler_TakeDue(&s, 5100U));
    assert(SampleScheduler_TakeDue(&s, 20100U));
    assert(!SampleScheduler_TakeDue(&s, 20100U));

    SampleScheduler_Init(&s, UINT32_MAX - 2000U, 5000U);
    assert(!SampleScheduler_TakeDue(&s, 1000U));
    assert(SampleScheduler_TakeDue(&s, 2999U));

    assert(SampleTimestamp_IsPlausible(UINT32_MAX - 100U, 99U, 100U, 300U));
    assert(!SampleTimestamp_IsPlausible(1000U, 1000U, 1U, 100U));
    assert(!SampleTimestamp_IsPlausible(1000U, 2000U, 10U, 500U));
    return 0;
}
