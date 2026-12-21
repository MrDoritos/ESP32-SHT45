#pragma once
#include "driver/gpio.h"
#include "esp_err.h"
#include <stdint.h>

#define SHT45_I2C_ADDR          0x44u
#define SHT45_I2C_SDA_GPIO      GPIO_NUM_6
#define SHT45_I2C_SCL_GPIO      GPIO_NUM_7
#define SHT45_I2C_FREQ_HZ       400000u

/* SHT4x commands */
#define SHT45_CMD_MEAS_HIGH_REP 0xFDu  /* ~8.3 ms high repeatability */
#define SHT45_CMD_HEATER_MED_1S 0x2Fu  /* medium power heater pulse, 1 s */
#define SHT45_CMD_READ_SERIAL   0x89u  /* 32-bit unique serial number */
#define SHT45_CMD_SOFT_RESET    0x94u  /* soft reset, ~1 ms max */

esp_err_t sht45_read(int16_t *out_temp_c_x100, uint16_t *out_rh_x100);
esp_err_t sht45_read_serial(uint32_t *out_serial);
esp_err_t sht45_heater_pulse(void);
void      sht45_pins_release_for_sleep(void);
