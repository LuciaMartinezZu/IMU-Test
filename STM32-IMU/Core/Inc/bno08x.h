/**
 * bno08x.h - Minimal BNO08x (SH-2 / SHTP) driver over SPI for STM32 HAL.
 *
 * Uses pins defined in main.h: BNO_CS, BNO_RST, BNO_HINT.
 * HINT is polled (active low = data ready), no WAKE pin required for
 * continuous streaming started right after reset.
 */
#ifndef BNO08X_H
#define BNO08X_H

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

typedef struct
{
  float roll;          /* degrees, rotation about X */
  float pitch;         /* degrees, rotation about Y */
  float yaw;           /* degrees, rotation about Z (heading) */
  float quat_i;
  float quat_j;
  float quat_k;
  float quat_real;
  float accuracy_rad;  /* estimated heading accuracy (rotation vector only) */
  uint8_t status;      /* calibration status 0..3 (3 = best) */
  bool fresh;          /* set true on every new sample; clear it after use */
} bno08x_data_t;

extern bno08x_data_t bno08x_data;

/* Reset the sensor and verify communication (Product ID). Blocking, ~1 s max. */
bool bno08x_init(SPI_HandleTypeDef *hspi);

/* Same, over I2C. Probes addresses 0x4A and 0x4B automatically.
 * Wiring: SCL/SDA to the I2C bus, PS0/PS1 low or floating (default I2C mode). */
bool bno08x_init_i2c(I2C_HandleTypeDef *hi2c);

/* 7-bit address found by bno08x_init_i2c (0x4A or 0x4B). */
uint8_t bno08x_get_i2c_addr(void);

/* Absolute orientation (accel+gyro+mag). Yaw referenced to magnetic north. */
bool bno08x_enable_rotation_vector(uint16_t interval_ms);

/* Accel+gyro only. Smooth, no mag jumps, but yaw is relative and drifts slowly. */
bool bno08x_enable_game_rotation_vector(uint16_t interval_ms);

/* Call continuously from the main loop: reads pending packets, updates bno08x_data. */
void bno08x_service(void);

#endif /* BNO08X_H */
