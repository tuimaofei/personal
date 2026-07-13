#include "time_us.h"
#include "stm32f4xx_hal.h"

static uint32_t last_cycle;
static uint32_t cycle_remainder;
static uint32_t time_us_value;
static uint32_t cycles_per_us = 1U;

void TimeUs_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    cycles_per_us = SystemCoreClock / 1000000U;
    if (cycles_per_us == 0U) cycles_per_us = 1U;
    last_cycle = DWT->CYCCNT;
    cycle_remainder = 0U;
    time_us_value = 0U;
}

uint32_t TimeUs_Get(void)
{
    uint32_t primask = __get_PRIMASK();
    uint32_t now_cycle;
    uint32_t delta;
    uint32_t elapsed_us;

    __disable_irq();
    now_cycle = DWT->CYCCNT;
    delta = now_cycle - last_cycle;
    last_cycle = now_cycle;
    cycle_remainder += delta;
    elapsed_us = cycle_remainder / cycles_per_us;
    cycle_remainder -= elapsed_us * cycles_per_us;
    time_us_value += elapsed_us;
    __set_PRIMASK(primask);
    return time_us_value;
}
