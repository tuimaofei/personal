#include "time_us.h"
#include "core_cm4.h"

void TimeUs_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

uint32_t TimeUs_Get(void)
{
    return DWT->CYCCNT / (SystemCoreClock / 1000000U);
}
