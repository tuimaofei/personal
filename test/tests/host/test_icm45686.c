#include "icm45686.h"
#include <assert.h>
#include <math.h>
#include <string.h>

GPIO_TypeDef fake_cs_port;
static uint8_t status_value;
static uint8_t frame[14];
static uint8_t registers[128];
static uint8_t last_addr;
static uint8_t expect_addr;
static uint8_t mismatch_reg;
static uint8_t mismatch_armed;
static HAL_StatusTypeDef fail_next;
static unsigned cs_low;
static unsigned cs_high;
static unsigned ireg_write_count;
static unsigned soft_reset_count;

HAL_StatusTypeDef HAL_SPI_Transmit(SPI_HandleTypeDef *s, uint8_t *p, uint16_t n, uint32_t t)
{
    (void)s; (void)t;
    if (fail_next != HAL_OK) { HAL_StatusTypeDef r = fail_next; fail_next = HAL_OK; return r; }
    if (expect_addr != 0U) {
        last_addr = p[0];
        expect_addr = 0U;
    } else if ((last_addr & 0x80U) == 0U && n != 0U) {
        registers[last_addr & 0x7FU] = p[n - 1U];
        if ((last_addr & 0x7FU) == mismatch_reg) mismatch_armed = 1U;
        if ((last_addr & 0x7FU) == 0x7CU) ireg_write_count++;
        if ((last_addr & 0x7FU) == 0x7FU && (p[n - 1U] & 0x02U) != 0U) {
            soft_reset_count++;
            registers[0x1BU] = 0x06U;
            registers[0x1CU] = 0x06U;
            registers[0x10U] = 0x00U;
        }
    }
    return HAL_OK;
}
HAL_StatusTypeDef HAL_SPI_Receive(SPI_HandleTypeDef *s, uint8_t *p, uint16_t n, uint32_t t)
{
    (void)s; (void)t;
    if (fail_next != HAL_OK) { HAL_StatusTypeDef r = fail_next; fail_next = HAL_OK; return r; }
    if ((last_addr & 0x7FU) == ICM45686_REG_INT1_STATUS0) {
        p[0] = status_value;
    } else if ((last_addr & 0x7FU) == 0x00U) {
        memcpy(p, frame, n);
    } else {
        p[0] = registers[last_addr & 0x7FU];
        if ((last_addr & 0x7FU) == mismatch_reg && mismatch_armed) p[0] ^= 0x01U;
    }
    return HAL_OK;
}
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *u,uint8_t*p,uint16_t n,uint32_t t)
{ (void)u;(void)p;(void)n;(void)t;return HAL_OK; }
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef*u,uint8_t*p,uint16_t n)
{(void)u;(void)p;(void)n;return HAL_OK;}
uint32_t HAL_SPI_GetError(SPI_HandleTypeDef *s){return s->ErrorCode;}
void HAL_GPIO_WritePin(GPIO_TypeDef *p, uint16_t n, GPIO_PinState v)
{ (void)p;(void)n; if(v==GPIO_PIN_RESET){cs_low++;expect_addr=1U;}else cs_high++; }
void HAL_Delay(uint32_t t){(void)t;}
uint32_t HAL_GetTick(void){return 0U;}

int main(void)
{
    SPI_HandleTypeDef spi = {0};
    ICM45686_HandleTypeDef h;
    ICM45686_Data_t data;
    memset(&h, 0, sizeof(h));
    assert(ICM45686_REG_INT1_STATUS0 == 0x19U);
    assert(ICM45686_INT1_STATUS0_DRDY == 0x04U);
    ICM45686_Bind(&h, &spi);

    registers[0x72U] = ICM45686_WHO_AM_I_VALUE;
    registers[0x1BU] = 0x06U;
    registers[0x1CU] = 0x06U;
    registers[0x10U] = 0x00U;
    assert(ICM45686_Init(&h) == HAL_OK);
    assert(h.diagnostics.init_attempt_count == 1U);
    assert(h.diagnostics.init_failure_count == 0U);
    assert(h.diagnostics.whoami_first == ICM45686_WHO_AM_I_VALUE);
    assert(h.diagnostics.whoami_confirm == ICM45686_WHO_AM_I_VALUE);
    assert(h.diagnostics.accel_config_before == 0x06U);
    assert(ireg_write_count == 0U);
    assert(soft_reset_count == 0U);
    assert(registers[0x1BU] == 0x25U);
    assert(registers[0x1CU] == 0x15U);
    assert(registers[0x10U] == 0x0FU);

    registers[0x72U] = 0U;
    assert(ICM45686_Init(&h) == HAL_ERROR);
    assert(h.diagnostics.init_attempt_count == 2U);
    assert(h.diagnostics.init_failure_count == 1U);
    assert(h.diagnostics.failed_reg == 0x72U);
    assert(h.diagnostics.expected_value == ICM45686_WHO_AM_I_VALUE);
    assert(h.diagnostics.actual_value == 0U);
    registers[0x72U] = ICM45686_WHO_AM_I_VALUE;

    mismatch_reg = 0x1BU;
    assert(ICM45686_Init(&h) == HAL_ERROR);
    assert(h.diagnostics.retry_count >= 1U);
    assert(h.diagnostics.failed_reg == 0x1BU);
    mismatch_reg = 0U;
    mismatch_armed = 0U;

    fail_next = HAL_TIMEOUT;
    assert(ICM45686_ReadSample(&h, &data, 1U) == ICM45686_SAMPLE_SPI_ERROR);
    assert(h.diagnostics.spi_error_count == 1U);

    status_value = 0U;
    assert(ICM45686_ReadSample(&h, &data, 5000U) == ICM45686_SAMPLE_NOT_READY);
    status_value = ICM45686_INT1_STATUS0_DRDY;
    memset(frame, 0, sizeof(frame));
    assert(ICM45686_ReadSample(&h, &data, 10000U) == ICM45686_SAMPLE_ALL_ZERO);
    memset(frame, 0xFF, sizeof(frame));
    assert(ICM45686_ReadSample(&h, &data, 15000U) == ICM45686_SAMPLE_ALL_FF);
    memset(frame, 0, sizeof(frame));
    frame[5] = 0x10U; /* Default sensor register order is little endian. */
    assert(ICM45686_ReadSample(&h, &data, 20000U) == ICM45686_SAMPLE_OK);
    assert(fabsf(data.accel_m_s2_z - 9.80665f) < 1.0e-5f);
    assert(ICM45686_ReadSample(&h, &data, 25000U) == ICM45686_SAMPLE_SAME_FRAME);
    assert(data.valid == 1U);
    assert(h.diagnostics.not_ready_count == 1U);
    assert(h.diagnostics.all_zero_count == 1U);
    assert(h.diagnostics.all_ff_count == 1U);
    assert(h.diagnostics.same_frame_count == 1U);
    assert(cs_high >= cs_low); /* every transaction and error path deselected */
    return 0;
}
