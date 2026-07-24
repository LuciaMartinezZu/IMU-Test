/**
 * bno08x.c - Minimal BNO08x (SH-2 / SHTP) driver for STM32 HAL.
 * Supports SPI (mode 3, 8-bit, <= 3 MHz) and I2C (addr 0x4A/0x4B) transports.
 *
 * SHTP packet: [len LSB][len MSB (bit15 = continuation)][channel][seq] + payload
 */
#include "bno08x.h"
#include <string.h>
#include <math.h>

#define BNO_RX_BUF_LEN   384u   /* SHTP advertisement is ~272 bytes */
#define BNO_TIMEOUT_MS   100u
#define RAD2DEG          57.2957795f

/* SHTP channels */
#define CH_COMMAND       0u
#define CH_EXECUTABLE    1u
#define CH_CONTROL       2u
#define CH_REPORTS       3u

/* SH-2 report IDs */
#define SH2_PRODUCT_ID_REQUEST    0xF9u
#define SH2_PRODUCT_ID_RESPONSE   0xF8u
#define SH2_SET_FEATURE_CMD       0xFDu
#define SENSOR_ROTATION_VECTOR        0x05u
#define SENSOR_GAME_ROTATION_VECTOR   0x08u

bno08x_data_t bno08x_data;

static SPI_HandleTypeDef *bno_spi;
static I2C_HandleTypeDef *bno_i2c;
static uint8_t bno_i2c_addr;          /* HAL 8-bit address (7-bit << 1) */
static bool use_i2c;

static uint8_t tx_zeros[BNO_RX_BUF_LEN];
static uint8_t rx_buf[BNO_RX_BUF_LEN];
static uint8_t seq_num[6];

#define CS_LOW()   HAL_GPIO_WritePin(BNO_CS_GPIO_Port, BNO_CS_Pin, GPIO_PIN_RESET)
#define CS_HIGH()  HAL_GPIO_WritePin(BNO_CS_GPIO_Port, BNO_CS_Pin, GPIO_PIN_SET)

/* HINT is active low: low = sensor has data / is awake */
static bool bno_hint_asserted(void)
{
  return HAL_GPIO_ReadPin(BNO_HINT_GPIO_Port, BNO_HINT_Pin) == GPIO_PIN_RESET;
}

static bool bno_wait_hint(uint32_t timeout_ms)
{
  uint32_t t0 = HAL_GetTick();
  while (!bno_hint_asserted())
  {
    if (HAL_GetTick() - t0 > timeout_ms)
      return false;
  }
  return true;
}

/* ---- SPI transport ------------------------------------------------------ */

static int spi_read_packet(void)
{
  uint8_t hdr[4];

  CS_LOW();
  if (HAL_SPI_TransmitReceive(bno_spi, tx_zeros, hdr, 4, BNO_TIMEOUT_MS) != HAL_OK)
  {
    CS_HIGH();
    return -1;
  }

  uint16_t len = ((uint16_t)hdr[0] | ((uint16_t)hdr[1] << 8)) & 0x7FFFu;
  if (len < 4u)
  {
    CS_HIGH();
    return 0;
  }

  uint16_t body = len - 4u;

  if (len > BNO_RX_BUF_LEN)
  {
    /* Too big for us: clock it out and discard */
    uint8_t scratch[32];
    while (body > 0u)
    {
      uint16_t chunk = (body > sizeof(scratch)) ? sizeof(scratch) : body;
      if (HAL_SPI_TransmitReceive(bno_spi, tx_zeros, scratch, chunk, BNO_TIMEOUT_MS) != HAL_OK)
      {
        CS_HIGH();
        return -1;
      }
      body -= chunk;
    }
    CS_HIGH();
    return 0;
  }

  memcpy(rx_buf, hdr, 4);
  if (body > 0u &&
      HAL_SPI_TransmitReceive(bno_spi, tx_zeros, &rx_buf[4], body, BNO_TIMEOUT_MS) != HAL_OK)
  {
    CS_HIGH();
    return -1;
  }
  CS_HIGH();
  return (int)len;
}

static bool spi_send_packet(const uint8_t *pkt, uint16_t total)
{
  uint8_t junk[64];
  CS_LOW();
  bool ok = (HAL_SPI_TransmitReceive(bno_spi, pkt, junk, total, BNO_TIMEOUT_MS) == HAL_OK);
  CS_HIGH();
  return ok;
}

/* ---- I2C transport ------------------------------------------------------ */

static int i2c_read_packet(void)
{
  uint8_t hdr[4];

  /* First read gets just the header to learn the length */
  if (HAL_I2C_Master_Receive(bno_i2c, bno_i2c_addr, hdr, 4, BNO_TIMEOUT_MS) != HAL_OK)
    return -1;

  uint16_t len = ((uint16_t)hdr[0] | ((uint16_t)hdr[1] << 8)) & 0x7FFFu;
  if (len < 4u || len == 0x7FFFu)   /* 0x7FFF = bus idle (0xFF fill), no data */
    return 0;

  /* Second read re-sends the packet from the start (header + payload).
   * The re-sent header has the continuation bit set - that is normal. */
  uint16_t rdlen = (len > BNO_RX_BUF_LEN) ? BNO_RX_BUF_LEN : len;
  if (HAL_I2C_Master_Receive(bno_i2c, bno_i2c_addr, rx_buf, rdlen, 2u * BNO_TIMEOUT_MS) != HAL_OK)
    return -1;

  rx_buf[1] &= 0x7Fu;   /* clear continuation bit */

  if (len > BNO_RX_BUF_LEN)   /* truncated: discard */
    return 0;

  return (int)rdlen;
}

static bool i2c_send_packet(const uint8_t *pkt, uint16_t total)
{
  return HAL_I2C_Master_Transmit(bno_i2c, bno_i2c_addr, (uint8_t *)pkt, total,
                                 BNO_TIMEOUT_MS) == HAL_OK;
}

/* ---- Transport-independent layer ---------------------------------------- */

static int bno_read_packet(void)
{
  return use_i2c ? i2c_read_packet() : spi_read_packet();
}

static bool bno_send_packet(uint8_t channel, const uint8_t *data, uint16_t len)
{
  uint8_t pkt[64];
  uint16_t total = len + 4u;

  if (total > sizeof(pkt))
    return false;

  pkt[0] = (uint8_t)(total & 0xFFu);
  pkt[1] = (uint8_t)((total >> 8) & 0xFFu);
  pkt[2] = channel;
  pkt[3] = seq_num[channel]++;
  memcpy(&pkt[4], data, len);

  return use_i2c ? i2c_send_packet(pkt, total) : spi_send_packet(pkt, total);
}

/* ---- Input report parsing ---------------------------------------------- */

static uint16_t report_len(uint8_t id)
{
  switch (id)
  {
    case 0xFB: return 5;   /* base timestamp reference */
    case 0xFA: return 5;   /* timestamp rebase */
    case 0x05: return 14;  /* rotation vector */
    case 0x09: return 14;  /* geomagnetic rotation vector */
    case 0x08: return 12;  /* game rotation vector */
    case 0x01:             /* accelerometer */
    case 0x02:             /* gyroscope */
    case 0x03:             /* magnetometer */
    case 0x04: return 10;  /* linear acceleration */
    default:   return 0;   /* unknown: stop parsing this packet */
  }
}

static void parse_input_reports(const uint8_t *p, uint16_t len)
{
  uint16_t i = 0;

  while (i < len)
  {
    uint8_t id = p[i];
    uint16_t rl = report_len(id);
    if (rl == 0u || (i + rl) > len)
      break;

    if (id == SENSOR_ROTATION_VECTOR || id == SENSOR_GAME_ROTATION_VECTOR)
    {
      const float scale = 1.0f / 16384.0f;  /* Q14 */
      int16_t qi = (int16_t)((uint16_t)p[i + 4] | ((uint16_t)p[i + 5] << 8));
      int16_t qj = (int16_t)((uint16_t)p[i + 6] | ((uint16_t)p[i + 7] << 8));
      int16_t qk = (int16_t)((uint16_t)p[i + 8] | ((uint16_t)p[i + 9] << 8));
      int16_t qr = (int16_t)((uint16_t)p[i + 10] | ((uint16_t)p[i + 11] << 8));

      float x = qi * scale;
      float y = qj * scale;
      float z = qk * scale;
      float w = qr * scale;

      bno08x_data.quat_i = x;
      bno08x_data.quat_j = y;
      bno08x_data.quat_k = z;
      bno08x_data.quat_real = w;
      bno08x_data.status = p[i + 2] & 0x03u;

      /* Quaternion -> Euler (Z-Y-X: yaw, pitch, roll) */
      bno08x_data.yaw = atan2f(2.0f * (w * z + x * y),
                               1.0f - 2.0f * (y * y + z * z)) * RAD2DEG;
      float sinp = 2.0f * (w * y - z * x);
      if (sinp > 1.0f)  sinp = 1.0f;
      if (sinp < -1.0f) sinp = -1.0f;
      bno08x_data.pitch = asinf(sinp) * RAD2DEG;
      bno08x_data.roll = atan2f(2.0f * (w * x + y * z),
                                1.0f - 2.0f * (x * x + y * y)) * RAD2DEG;

      if (id == SENSOR_ROTATION_VECTOR)
      {
        int16_t acc = (int16_t)((uint16_t)p[i + 12] | ((uint16_t)p[i + 13] << 8));
        bno08x_data.accuracy_rad = acc * (1.0f / 4096.0f);  /* Q12 */
      }
      bno08x_data.fresh = true;
    }
    i += rl;
  }
}

/* ---- Common init -------------------------------------------------------- */

static void bno_reset_pulse(void)
{
  HAL_GPIO_WritePin(BNO_RST_GPIO_Port, BNO_RST_Pin, GPIO_PIN_SET);
  HAL_Delay(10);
  HAL_GPIO_WritePin(BNO_RST_GPIO_Port, BNO_RST_Pin, GPIO_PIN_RESET);
}

static bool bno_common_init(void)
{
  memset(seq_num, 0, sizeof(seq_num));
  memset(&bno08x_data, 0, sizeof(bno08x_data));
  memset(tx_zeros, 0, sizeof(tx_zeros));

  //bno_reset_pulse();

  /* Drain startup traffic: SHTP advertisement, "reset complete", init response */
  if (use_i2c)
  {
    /* Polling mode: no INT pin needed, just read until the queue is empty */
    HAL_Delay(200);   /* boot time */
    int drained = 0;
    for (int i = 0; i < 32; i++)
    {
      if (bno_read_packet() > 0)
      {
        drained++;
      }
      else
      {
        HAL_Delay(20);
        if (bno_read_packet() <= 0)
          break;
        drained++;
      }
    }
    if (drained == 0)
    {
      /* Nothing queued (hardware reset not wired?): software reset via SHTP,
       * same as the SparkFun/Adafruit libraries do */
      uint8_t soft_rst = 1;
      bno_send_packet(CH_EXECUTABLE, &soft_rst, 1);
      HAL_Delay(300);
      for (int i = 0; i < 32; i++)
      {
        if (bno_read_packet() <= 0)
        {
          HAL_Delay(20);
          if (bno_read_packet() <= 0)
            break;
        }
      }
    }
  }
  else
  {
    bool got_any = false;
    uint32_t td = HAL_GetTick();
    uint32_t idle_since = HAL_GetTick();
    while (HAL_GetTick() - td < 1500u)
    {
      if (bno_hint_asserted())
      {
        if (bno_read_packet() > 0)
          got_any = true;
        idle_since = HAL_GetTick();
      }
      else if (got_any && (HAL_GetTick() - idle_since) > 100u)
      {
        break;
      }
    }
    if (!got_any)
      return false;
  }

  /* Verify communication: request Product ID */
  uint8_t cmd[2] = { SH2_PRODUCT_ID_REQUEST, 0 };
  if (!bno_send_packet(CH_CONTROL, cmd, 2))
    return false;

  uint32_t t0 = HAL_GetTick();
  while (HAL_GetTick() - t0 < 500u)
  {
    int n;
    if (use_i2c)
    {
      n = bno_read_packet();
      if (n <= 0)
      {
        HAL_Delay(5);
        continue;
      }
    }
    else
    {
      if (!bno_wait_hint(50))
        continue;
      n = bno_read_packet();
    }
    if (n > 4 && rx_buf[2] == CH_CONTROL && rx_buf[4] == SH2_PRODUCT_ID_RESPONSE)
      return true;
  }
  return false;
}

/* ---- Public API --------------------------------------------------------- */

bool bno08x_init(SPI_HandleTypeDef *hspi)
{
  bno_spi = hspi;
  use_i2c = false;
  CS_HIGH();
  return bno_common_init();
}

bool bno08x_init_i2c(I2C_HandleTypeDef *hi2c)
{
  bno_i2c = hi2c;
  use_i2c = true;

  /* Release reset (MX_GPIO_Init leaves RST low) and let the sensor boot */
  HAL_GPIO_WritePin(BNO_RST_GPIO_Port, BNO_RST_Pin, GPIO_PIN_SET);
  HAL_Delay(300);

  /* Probe both possible addresses: 0x4A (SA0 low/floating) or 0x4B (SA0 high) */
  bno_i2c_addr = (0x4Au << 1);
  if (HAL_I2C_IsDeviceReady(bno_i2c, bno_i2c_addr, 3, 100) != HAL_OK)
  {
    bno_i2c_addr = (0x4Bu << 1);
    if (HAL_I2C_IsDeviceReady(bno_i2c, bno_i2c_addr, 3, 100) != HAL_OK)
      return false;   /* nothing ACKs: wiring/pull-ups/mode problem */
  }

  return bno_common_init();
}

uint8_t bno08x_get_i2c_addr(void)
{
  return (uint8_t)(bno_i2c_addr >> 1);
}

void bno08x_service(void)
{
  for (int guard = 0; guard < 8; guard++)
  {
    /* SPI needs INT to know data is ready; I2C just polls the header */
    if (!use_i2c && !bno_hint_asserted())
      return;
    int n = bno_read_packet();
    if (n <= 0)
      return;
    if (rx_buf[2] == CH_REPORTS)
      parse_input_reports(&rx_buf[4], (uint16_t)n - 4u);
  }
}

static bool bno_set_feature(uint8_t sensor_id, uint32_t interval_us)
{
  uint8_t cmd[17] = {0};
  cmd[0] = SH2_SET_FEATURE_CMD;
  cmd[1] = sensor_id;
  cmd[5] = (uint8_t)(interval_us & 0xFFu);
  cmd[6] = (uint8_t)((interval_us >> 8) & 0xFFu);
  cmd[7] = (uint8_t)((interval_us >> 16) & 0xFFu);
  cmd[8] = (uint8_t)((interval_us >> 24) & 0xFFu);
  return bno_send_packet(CH_CONTROL, cmd, sizeof(cmd));
}

static bool bno_enable_and_confirm(uint8_t sensor_id, uint16_t interval_ms)
{
  if (!bno_set_feature(sensor_id, (uint32_t)interval_ms * 1000u))
    return false;

  /* Success = first sample arrives */
  uint32_t t0 = HAL_GetTick();
  while (HAL_GetTick() - t0 < 1000u)
  {
    bno08x_service();
    if (bno08x_data.fresh)
      return true;
  }
  return false;
}

bool bno08x_enable_rotation_vector(uint16_t interval_ms)
{
  return bno_enable_and_confirm(SENSOR_ROTATION_VECTOR, interval_ms);
}

bool bno08x_enable_game_rotation_vector(uint16_t interval_ms)
{
  return bno_enable_and_confirm(SENSOR_GAME_ROTATION_VECTOR, interval_ms);
}
