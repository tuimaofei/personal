#include "bno086.h"
#include "wk_system.h"

#define BNO086_CS_PORT                   GPIOA
#define BNO086_CS_PIN                    GPIO_PINS_4
#define BNO086_RESET_PORT                GPIOA
#define BNO086_RESET_PIN                 GPIO_PINS_1
#define BNO086_BOOTN_PORT                GPIOB
#define BNO086_BOOTN_PIN                 GPIO_PINS_0
#define BNO086_WAKE_PORT                 GPIOB
#define BNO086_WAKE_PIN                  GPIO_PINS_1
#define BNO086_INT_PORT                  GPIOB
#define BNO086_INT_PIN                   GPIO_PINS_2

#define BNO086_CHANNEL_COMMAND           0U
#define BNO086_CHANNEL_EXECUTABLE        1U
#define BNO086_CHANNEL_CONTROL           2U
#define BNO086_CHANNEL_REPORTS           3U
#define BNO086_CHANNEL_GYRO              5U

#define BNO086_REPORT_SET_FEATURE        0xFDU
#define BNO086_REPORT_BASE_TIMESTAMP     0xFBU
#define BNO086_REPORT_ROTATION_VECTOR    0x05U

#define BNO086_RX_BUFFER_SIZE            256U
#define BNO086_ROTATION_INTERVAL_US      20000UL

#define BNO086_CS_LOW()                  gpio_bits_reset(BNO086_CS_PORT, BNO086_CS_PIN)
#define BNO086_CS_HIGH()                 gpio_bits_set(BNO086_CS_PORT, BNO086_CS_PIN)
#define BNO086_WAKE_LOW()                gpio_bits_reset(BNO086_WAKE_PORT, BNO086_WAKE_PIN)
#define BNO086_WAKE_HIGH()               gpio_bits_set(BNO086_WAKE_PORT, BNO086_WAKE_PIN)
#define BNO086_INT_ASSERTED()            (gpio_input_data_bit_read(BNO086_INT_PORT, BNO086_INT_PIN) == RESET)
#define BNO086_I16(data)                 ((int16_t)((uint16_t)(data)[0] | ((uint16_t)(data)[1] << 8)))

static uint8_t shtp_sequence[6];
static uint8_t rx_buffer[BNO086_RX_BUFFER_SIZE];

static uint8_t bno086_wait_int(uint32_t timeout_ms)
{
  while(timeout_ms--)
  {
    if(BNO086_INT_ASSERTED())
    {
      return 1;
    }
    wk_delay_ms(1);
  }

  return BNO086_INT_ASSERTED();
}

static uint8_t bno086_spi_transfer(uint8_t tx)
{
  uint32_t timeout = 100000U;

  while(spi_i2s_flag_get(SPI1, SPI_I2S_TDBE_FLAG) == RESET)
  {
    if(timeout-- == 0U)
    {
      return 0xFFU;
    }
  }

  spi_i2s_data_transmit(SPI1, tx);
  timeout = 100000U;

  while(spi_i2s_flag_get(SPI1, SPI_I2S_RDBF_FLAG) == RESET)
  {
    if(timeout-- == 0U)
    {
      return 0xFFU;
    }
  }

  return (uint8_t)spi_i2s_data_receive(SPI1);
}

static uint8_t bno086_read_packet(uint8_t *channel, uint8_t *payload, uint16_t *payload_len, uint16_t capacity, uint32_t timeout_ms)
{
  uint8_t header[4];
  uint16_t packet_len;
  uint16_t cargo_len;
  uint16_t i;

  if(!bno086_wait_int(timeout_ms))
  {
    return 0;
  }

  BNO086_CS_LOW();
  wk_delay_us(2);

  for(i = 0U; i < 4U; i++)
  {
    header[i] = bno086_spi_transfer(0x00U);
  }

  packet_len = (uint16_t)header[0] | ((uint16_t)(header[1] & 0x7FU) << 8);
  *channel = header[2];

  if(packet_len <= 4U || packet_len == 0x7FFFU)
  {
    BNO086_CS_HIGH();
    return 0;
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

  return cargo_len <= capacity;
}

static uint8_t bno086_write_packet(uint8_t channel, const uint8_t *payload, uint16_t payload_len)
{
  uint8_t header[4];
  uint16_t packet_len = payload_len + 4U;
  uint16_t i;

  if(channel >= sizeof(shtp_sequence))
  {
    return 0;
  }

  BNO086_WAKE_LOW();
  if(!bno086_wait_int(200U))
  {
    BNO086_WAKE_HIGH();
    return 0;
  }

  header[0] = (uint8_t)(packet_len & 0xFFU);
  header[1] = (uint8_t)(packet_len >> 8);
  header[2] = channel;
  header[3] = shtp_sequence[channel]++;

  BNO086_CS_LOW();
  wk_delay_us(2);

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

  return 1;
}

static void bno086_drain_startup_packets(void)
{
  uint8_t channel;
  uint16_t len;
  uint8_t i;

  for(i = 0U; i < 5U; i++)
  {
    if(!bno086_read_packet(&channel, rx_buffer, &len, sizeof(rx_buffer), 80U))
    {
      break;
    }
  }
}

uint8_t bno086_set_feature(uint8_t report_id, uint32_t interval_us)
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

static uint8_t bno086_parse_rotation_payload(const uint8_t *payload, uint16_t len, bno086_rotation_vector_t *rotation)
{
  uint16_t offset = 0U;

  while(offset < len)
  {
    uint8_t report_id = payload[offset];

    if(report_id == BNO086_REPORT_BASE_TIMESTAMP)
    {
      if((len - offset) < 5U)
      {
        return 0;
      }
      offset += 5U;
      continue;
    }

    if(report_id == BNO086_REPORT_ROTATION_VECTOR)
    {
      if((len - offset) < 14U)
      {
        return 0;
      }

      rotation->sequence = payload[offset + 1U];
      rotation->status = payload[offset + 2U] & 0x03U;
      rotation->q1 = BNO086_I16(&payload[offset + 4U]);
      rotation->q2 = BNO086_I16(&payload[offset + 6U]);
      rotation->q3 = BNO086_I16(&payload[offset + 8U]);
      rotation->q0 = BNO086_I16(&payload[offset + 10U]);
      rotation->accuracy = BNO086_I16(&payload[offset + 12U]);
      return 1;
    }

    return 0;
  }

  return 0;
}

uint8_t bno086_init(void)
{
  uint8_t i;

  for(i = 0U; i < sizeof(shtp_sequence); i++)
  {
    shtp_sequence[i] = 0U;
  }

  BNO086_CS_HIGH();
  gpio_bits_set(BNO086_BOOTN_PORT, BNO086_BOOTN_PIN);
  BNO086_WAKE_HIGH();
  gpio_bits_set(BNO086_RESET_PORT, BNO086_RESET_PIN);
  wk_delay_ms(2);

  gpio_bits_reset(BNO086_RESET_PORT, BNO086_RESET_PIN);
  wk_delay_ms(2);
  gpio_bits_set(BNO086_RESET_PORT, BNO086_RESET_PIN);

  if(!bno086_wait_int(300U))
  {
    return 0;
  }

  bno086_drain_startup_packets();
  wk_delay_ms(10);

  return bno086_set_feature(BNO086_REPORT_ROTATION_VECTOR, BNO086_ROTATION_INTERVAL_US);
}

uint8_t bno086_read_rotation_vector(bno086_rotation_vector_t *rotation)
{
  uint8_t channel;
  uint16_t len;

  if(!bno086_wait_int(25U))
  {
    return 0;
  }

  if(!bno086_read_packet(&channel, rx_buffer, &len, sizeof(rx_buffer), 1U))
  {
    return 0;
  }

  if(channel != BNO086_CHANNEL_REPORTS && channel != BNO086_CHANNEL_GYRO)
  {
    return 0;
  }

  return bno086_parse_rotation_payload(rx_buffer, len, rotation);
}
