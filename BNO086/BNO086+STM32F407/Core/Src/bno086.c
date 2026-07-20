#include "bno086.h"

#include "spi.h"

#define BNO086_CS_PORT                   GPIOA
#define BNO086_CS_PIN                    GPIO_PIN_4
#define BNO086_RESET_PORT                GPIOA
#define BNO086_RESET_PIN                 GPIO_PIN_1
#define BNO086_BOOTN_PORT                GPIOB
#define BNO086_BOOTN_PIN                 GPIO_PIN_0
#define BNO086_WAKE_PORT                 GPIOB
#define BNO086_WAKE_PIN                  GPIO_PIN_1
#define BNO086_INT_PORT                  GPIOB
#define BNO086_INT_PIN                   GPIO_PIN_2

#define BNO086_CHANNEL_COMMAND           0U
#define BNO086_CHANNEL_EXECUTABLE        1U
#define BNO086_CHANNEL_CONTROL           2U
#define BNO086_CHANNEL_REPORTS           3U
#define BNO086_CHANNEL_GYRO              5U

#define BNO086_REPORT_SET_FEATURE        0xFDU
#define BNO086_REPORT_GET_FEATURE_RESP   0xFCU
#define BNO086_REPORT_BASE_TIMESTAMP     0xFBU
#define BNO086_REPORT_ROTATION_VECTOR    0x05U

#define BNO086_RX_BUFFER_SIZE            512U
#define BNO086_ROTATION_INTERVAL_US      20000UL
#define BNO086_READ_ATTEMPTS             8U
#define BNO086_STARTUP_DRAIN_MS          300U
#define BNO086_CS_SETUP_US               120U
#define BNO086_FEATURE_RESPONSE_MS       1000U

#define BNO086_ERR_NONE                  0U
#define BNO086_ERR_WAIT_INT              1U
#define BNO086_ERR_BAD_HEADER            2U
#define BNO086_ERR_OVERFLOW              3U
#define BNO086_ERR_BAD_CHANNEL           4U
#define BNO086_ERR_PARSE                 5U
#define BNO086_ERR_SET_FEATURE           6U

#define BNO086_CS_LOW()                  HAL_GPIO_WritePin(BNO086_CS_PORT, BNO086_CS_PIN, GPIO_PIN_RESET)
#define BNO086_CS_HIGH()                 HAL_GPIO_WritePin(BNO086_CS_PORT, BNO086_CS_PIN, GPIO_PIN_SET)
#define BNO086_WAKE_LOW()                HAL_GPIO_WritePin(BNO086_WAKE_PORT, BNO086_WAKE_PIN, GPIO_PIN_RESET)
#define BNO086_WAKE_HIGH()               HAL_GPIO_WritePin(BNO086_WAKE_PORT, BNO086_WAKE_PIN, GPIO_PIN_SET)
#define BNO086_RESET_LOW()               HAL_GPIO_WritePin(BNO086_RESET_PORT, BNO086_RESET_PIN, GPIO_PIN_RESET)
#define BNO086_RESET_HIGH()              HAL_GPIO_WritePin(BNO086_RESET_PORT, BNO086_RESET_PIN, GPIO_PIN_SET)
#define BNO086_BOOTN_HIGH()              HAL_GPIO_WritePin(BNO086_BOOTN_PORT, BNO086_BOOTN_PIN, GPIO_PIN_SET)
#define BNO086_INT_ASSERTED()            (HAL_GPIO_ReadPin(BNO086_INT_PORT, BNO086_INT_PIN) == GPIO_PIN_RESET)
#define BNO086_I16(data)                 ((int16_t)((uint16_t)(data)[0] | ((uint16_t)(data)[1] << 8)))

static uint8_t shtp_sequence[6];
static uint8_t rx_buffer[BNO086_RX_BUFFER_SIZE];
volatile bno086_debug_t bno_debug;

static bno086_status_t bno086_set_status(bno086_status_t status)
{
  bno_debug.last_status = status;
  bno_debug.last_error = (uint8_t)status;
  return status;
}

static void bno086_delay_init(void)
{
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0U;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static void bno086_delay_us(uint32_t us)
{
  uint32_t ticks_per_us = SystemCoreClock / 1000000U;
  uint32_t start = DWT->CYCCNT;
  uint32_t ticks = ticks_per_us * us;

  if(ticks_per_us == 0U)
  {
    return;
  }

  while((DWT->CYCCNT - start) < ticks)
  {
  }
}

static uint8_t bno086_wait_int(uint32_t timeout_ms)
{
  while(timeout_ms--)
  {
    bno_debug.int_asserted = BNO086_INT_ASSERTED();
    if(BNO086_INT_ASSERTED())
    {
      return 1;
    }
    HAL_Delay(1U);
  }

  bno_debug.int_asserted = BNO086_INT_ASSERTED();
  if(!bno_debug.int_asserted)
  {
    bno_debug.last_error = BNO086_ERR_WAIT_INT;
    return 0;
  }

  return 1;
}

static uint8_t bno086_spi_transfer(uint8_t tx)
{
  uint8_t rx = 0xFFU;

  if(HAL_SPI_TransmitReceive(&hspi1, &tx, &rx, 1U, 20U) != HAL_OK)
  {
    return 0xFFU;
  }

  return rx;
}

static bno086_status_t bno086_read_packet(uint8_t *channel, uint8_t *payload, uint16_t *payload_len, uint16_t capacity, uint32_t timeout_ms)
{
  uint8_t header[4];
  uint16_t packet_len;
  uint16_t cargo_len;
  uint16_t i;

  if(channel == 0 || payload == 0 || payload_len == 0)
  {
    return bno086_set_status(BNO086_STATUS_INVALID_ARG);
  }

  *payload_len = 0U;

  if(timeout_ms > 0U && !bno086_wait_int(timeout_ms))
  {
    return bno086_set_status(BNO086_STATUS_READ_INT_TIMEOUT);
  }

  BNO086_CS_LOW();
  bno086_delay_us(BNO086_CS_SETUP_US);

  for(i = 0U; i < 4U; i++)
  {
    header[i] = bno086_spi_transfer(0x00U);
  }

  packet_len = (uint16_t)header[0] | ((uint16_t)(header[1] & 0x7FU) << 8);
  *channel = header[2];
  bno_debug.last_channel = *channel;
  bno_debug.last_packet_len = packet_len;
  bno_debug.read_packet_count++;

  if(packet_len <= 4U || packet_len == 0x7FFFU)
  {
    BNO086_CS_HIGH();
    return bno086_set_status(BNO086_STATUS_BAD_HEADER);
  }

  if(*channel > BNO086_CHANNEL_GYRO)
  {
    BNO086_CS_HIGH();
    return bno086_set_status(BNO086_STATUS_BAD_CHANNEL);
  }

  cargo_len = packet_len - 4U;
  *payload_len = cargo_len;

  for(i = 0U; i < cargo_len; i++)
  {
    uint8_t data = bno086_spi_transfer(0x00U);
    if(i < capacity)
    {
      payload[i] = data;
    }
  }

  BNO086_CS_HIGH();

  if(cargo_len > capacity)
  {
    return bno086_set_status(BNO086_STATUS_PACKET_OVERFLOW);
  }

  return BNO086_STATUS_OK;
}

static bno086_status_t bno086_write_packet(uint8_t channel, const uint8_t *payload, uint16_t payload_len)
{
  uint8_t header[4];
  uint16_t packet_len = payload_len + 4U;
  uint16_t i;

  if(channel >= sizeof(shtp_sequence) || payload == 0)
  {
    return bno086_set_status(BNO086_STATUS_INVALID_ARG);
  }

  BNO086_WAKE_LOW();
  if(!bno086_wait_int(20U))
  {
    BNO086_WAKE_HIGH();
    return bno086_set_status(BNO086_STATUS_WAKE_TIMEOUT);
  }
  HAL_Delay(1U);

  header[0] = (uint8_t)(packet_len & 0xFFU);
  header[1] = (uint8_t)(packet_len >> 8);
  header[2] = channel;
  header[3] = shtp_sequence[channel]++;

  BNO086_CS_LOW();
  bno086_delay_us(BNO086_CS_SETUP_US);

  for(i = 0U; i < 4U; i++)
  {
    (void)bno086_spi_transfer(header[i]);
  }

  for(i = 0U; i < payload_len; i++)
  {
    (void)bno086_spi_transfer(payload[i]);
  }

  BNO086_CS_HIGH();
  BNO086_WAKE_HIGH();

  return BNO086_STATUS_OK;
}

static void bno086_drain_startup_packets(void)
{
  uint8_t channel;
  uint16_t len;
  uint32_t start = HAL_GetTick();

  while((HAL_GetTick() - start) < BNO086_STARTUP_DRAIN_MS)
  {
    if(BNO086_INT_ASSERTED())
    {
      (void)bno086_read_packet(&channel, rx_buffer, &len, sizeof(rx_buffer), 0U);
    }
    HAL_Delay(1U);
  }

}

bno086_status_t bno086_set_feature(uint8_t report_id, uint32_t interval_us)
{
  uint8_t payload[17] = {0};

  payload[0] = BNO086_REPORT_SET_FEATURE;
  payload[1] = report_id;
  payload[5] = (uint8_t)(interval_us & 0xFFU);
  payload[6] = (uint8_t)((interval_us >> 8) & 0xFFU);
  payload[7] = (uint8_t)((interval_us >> 16) & 0xFFU);
  payload[8] = (uint8_t)((interval_us >> 24) & 0xFFU);

  return bno086_write_packet(BNO086_CHANNEL_CONTROL, payload, sizeof(payload));
}

static bno086_status_t bno086_wait_feature_response(uint8_t report_id)
{
  uint8_t channel;
  uint16_t len;
  uint32_t start = HAL_GetTick();
  bno086_status_t status;

  bno_debug.feature_wait_packet_count = 0U;
  bno_debug.feature_last_packet_len = 0U;
  bno_debug.feature_last_channel = 0U;
  bno_debug.feature_last_report_id = 0U;

  while((HAL_GetTick() - start) < BNO086_FEATURE_RESPONSE_MS)
  {
    if(!bno086_wait_int(20U))
    {
      continue;
    }

    status = bno086_read_packet(&channel, rx_buffer, &len, sizeof(rx_buffer), 0U);
    if(status != BNO086_STATUS_OK)
    {
      return status;
    }

    bno_debug.feature_wait_packet_count++;
    bno_debug.feature_last_packet_len = len + 4U;
    bno_debug.feature_last_channel = channel;

    if(len == 0U)
    {
      continue;
    }

    bno_debug.last_report_id = rx_buffer[0];
    bno_debug.feature_last_report_id = rx_buffer[0];

    if(channel != BNO086_CHANNEL_CONTROL)
    {
      continue;
    }

    if(rx_buffer[0] != BNO086_REPORT_GET_FEATURE_RESP)
    {
      continue;
    }

    if(len < 2U || rx_buffer[1] != report_id)
    {
      return bno086_set_status(BNO086_STATUS_FEATURE_RESPONSE_MISMATCH);
    }

    return BNO086_STATUS_OK;
  }

  return bno086_set_status(BNO086_STATUS_FEATURE_RESPONSE_TIMEOUT);
}

static bno086_status_t bno086_parse_rotation_payload(const uint8_t *payload, uint16_t len, bno086_rotation_vector_t *rotation)
{
  uint16_t offset = 0U;

  if(payload == 0 || rotation == 0)
  {
    return bno086_set_status(BNO086_STATUS_INVALID_ARG);
  }

  while(offset < len)
  {
    uint8_t report_id = payload[offset];
    bno_debug.last_report_id = report_id;

    if(report_id == BNO086_REPORT_BASE_TIMESTAMP)
    {
      if((len - offset) < 5U)
      {
        return bno086_set_status(BNO086_STATUS_PARSE_FAILED);
      }
      offset += 5U;
      continue;
    }

    if(report_id == BNO086_REPORT_ROTATION_VECTOR)
    {
      if((len - offset) < 14U)
      {
        return bno086_set_status(BNO086_STATUS_PARSE_FAILED);
      }

      rotation->sequence = payload[offset + 1U];
      rotation->status = payload[offset + 2U] & 0x03U;
      rotation->q1 = BNO086_I16(&payload[offset + 4U]);
      rotation->q2 = BNO086_I16(&payload[offset + 6U]);
      rotation->q3 = BNO086_I16(&payload[offset + 8U]);
      rotation->q0 = BNO086_I16(&payload[offset + 10U]);
      rotation->accuracy = BNO086_I16(&payload[offset + 12U]);
      return BNO086_STATUS_OK;
    }

    return bno086_set_status(BNO086_STATUS_PARSE_FAILED);
  }

  return bno086_set_status(BNO086_STATUS_PARSE_FAILED);
}

bno086_status_t bno086_init(void)
{
  uint8_t i;
  bno086_status_t status;

  bno086_delay_init();
  bno_debug.init_stage = 1U;

  for(i = 0U; i < sizeof(shtp_sequence); i++)
  {
    shtp_sequence[i] = 0U;
  }

  BNO086_CS_HIGH();
  BNO086_BOOTN_HIGH();
  BNO086_WAKE_HIGH();
  BNO086_RESET_HIGH();
  HAL_Delay(10U);

  BNO086_RESET_LOW();
  HAL_Delay(20U);
  BNO086_RESET_HIGH();
  bno_debug.init_stage = 2U;
  if(!bno086_wait_int(1000U))
  {
    return bno086_set_status(BNO086_STATUS_WAIT_BOOT_INT_TIMEOUT);
  }

  bno_debug.init_stage = 3U;
  bno086_drain_startup_packets();
  HAL_Delay(50U);
  bno_debug.init_stage = 4U;

  status = bno086_set_feature(BNO086_REPORT_ROTATION_VECTOR, BNO086_ROTATION_INTERVAL_US);
  if(status != BNO086_STATUS_OK)
  {
    if(status == BNO086_STATUS_WAKE_TIMEOUT)
    {
      return status;
    }
    return bno086_set_status(BNO086_STATUS_SET_FEATURE_FAILED);
  }

  bno_debug.init_stage = 5U;
  status = bno086_wait_feature_response(BNO086_REPORT_ROTATION_VECTOR);
  if(status != BNO086_STATUS_OK)
  {
    return status;
  }

  bno_debug.init_stage = 6U;
  return bno086_set_status(BNO086_STATUS_OK);
}

bno086_status_t bno086_read_rotation_vector(bno086_rotation_vector_t *rotation)
{
  uint8_t channel;
  uint16_t len;
  uint8_t attempt;
  bno086_status_t status;

  if(rotation == 0)
  {
    return bno086_set_status(BNO086_STATUS_INVALID_ARG);
  }

  for(attempt = 0U; attempt < BNO086_READ_ATTEMPTS; attempt++)
  {
    if(!bno086_wait_int(25U))
    {
      return bno086_set_status(BNO086_STATUS_READ_INT_TIMEOUT);
    }

    status = bno086_read_packet(&channel, rx_buffer, &len, sizeof(rx_buffer), 0U);
    if(status != BNO086_STATUS_OK)
    {
      HAL_Delay(2U);
      return status;
    }

    if(channel != BNO086_CHANNEL_REPORTS && channel != BNO086_CHANNEL_GYRO)
    {
      (void)bno086_set_status(BNO086_STATUS_BAD_CHANNEL);
      continue;
    }

    status = bno086_parse_rotation_payload(rx_buffer, len, rotation);
    if(status == BNO086_STATUS_OK)
    {
      bno_debug.rotation_count++;
      return bno086_set_status(BNO086_STATUS_OK);
    }

    (void)bno086_set_status(BNO086_STATUS_PARSE_FAILED);
  }

  return bno086_set_status(BNO086_STATUS_PARSE_FAILED);
}
