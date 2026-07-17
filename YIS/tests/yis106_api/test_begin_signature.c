#include "YIS106.h"
#include "vofa.h"

int main(void)
{
    YIS106_HandleTypeDef handle;
    UART_HandleTypeDef imu_uart;
    UART_HandleTypeDef vofa_uart;

    if (YIS106_Begin(&handle, &imu_uart) != YIS106_OK) {
        return 1;
    }

    return VOFA_Init(&vofa_uart, 115200U) ? 0 : 1;
}
