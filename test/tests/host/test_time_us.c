#include "time_us.h"
#include "stm32f4xx_hal.h"
#include <assert.h>

CoreDebug_Type fake_core_debug;
DWT_Type fake_dwt;
uint32_t SystemCoreClock = 168000000U;
static uint32_t primask;
static unsigned int disable_count;
static unsigned int restore_count;

uint32_t __get_PRIMASK(void) { return primask; }
void __disable_irq(void) { primask = 1U; disable_count++; }
void __set_PRIMASK(uint32_t value) { primask = value; restore_count++; }

int main(void)
{
    TimeUs_Init();
    fake_dwt.CYCCNT = 168U;
    assert(TimeUs_Get() == 1U);
    assert(disable_count == 1U);
    assert(restore_count == 1U);
    assert(primask == 0U);

    primask = 1U;
    fake_dwt.CYCCNT = 336U;
    assert(TimeUs_Get() == 2U);
    assert(primask == 1U);
    return 0;
}
