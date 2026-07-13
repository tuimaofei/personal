#include "time_us.h"

#include "stm32g4xx_hal.h"

static uint32_t time_us_last_cycle;
static uint32_t time_us_cycle_remainder;
static uint32_t time_us_value;
static uint32_t time_us_cycles_per_us = 1U;

void TimeUs_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    time_us_cycles_per_us = SystemCoreClock / 1000000U;
    if (time_us_cycles_per_us == 0U) {
        time_us_cycles_per_us = 1U;
    }

    time_us_last_cycle = DWT->CYCCNT;
    time_us_cycle_remainder = 0U;
    time_us_value = 0U;
}

uint32_t TimeUs_Get(void)
{
    uint32_t now_cycle = DWT->CYCCNT;
    uint32_t cycle_delta = now_cycle - time_us_last_cycle;
    uint32_t us_delta;

    time_us_last_cycle = now_cycle;
    time_us_cycle_remainder += cycle_delta;
    us_delta = time_us_cycle_remainder / time_us_cycles_per_us;
    time_us_cycle_remainder -= us_delta * time_us_cycles_per_us;
    time_us_value += us_delta;

    return time_us_value;
}
