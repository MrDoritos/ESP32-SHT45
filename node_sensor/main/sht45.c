#include "sht45.h"

#include "driver/i2c_master.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "sht45";

static uint8_t sht45_crc8(const uint8_t *data, size_t len)
{
    uint8_t crc = 0xFFu;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++) {
            if (crc & 0x80u) {
                crc = (uint8_t)((crc << 1) ^ 0x31u);
            } else {
                crc = (uint8_t)(crc << 1);
            }
        }
    }
    return crc;
}

static esp_err_t sht45_bus_open(i2c_master_bus_handle_t *bus, i2c_master_dev_handle_t *dev)
{
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = SHT45_I2C_SDA_GPIO,
        .scl_io_num = SHT45_I2C_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    esp_err_t err = i2c_new_master_bus(&bus_cfg, bus);
    if (err != ESP_OK) {
        return err;
    }

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = SHT45_I2C_ADDR,
        .scl_speed_hz = SHT45_I2C_FREQ_HZ,
    };
    err = i2c_master_bus_add_device(*bus, &dev_cfg, dev);
    if (err != ESP_OK) {
        i2c_del_master_bus(*bus);
        *bus = NULL;
    }
    return err;
}

static void sht45_bus_close(i2c_master_bus_handle_t bus, i2c_master_dev_handle_t dev)
{
    if (dev) {
        i2c_master_bus_rm_device(dev);
    }
    if (bus) {
        i2c_del_master_bus(bus);
    }
}

static esp_err_t sht45_soft_reset(i2c_master_dev_handle_t dev)
{
    const uint8_t cmd = SHT45_CMD_SOFT_RESET;
    esp_err_t err = i2c_master_transmit(dev, &cmd, 1, 50);
    if (err == ESP_OK) {
        esp_rom_delay_us(2000); /* datasheet max soft-reset time is 1 ms */
    }
    return err;
}

static esp_err_t sht45_read_once(i2c_master_dev_handle_t dev, uint8_t rx[6])
{
    const uint8_t cmd = SHT45_CMD_MEAS_HIGH_REP;
    esp_err_t err = i2c_master_transmit(dev, &cmd, 1, 50);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "measure cmd failed: %s", esp_err_to_name(err));
        return err;
    }

    /* Exact microsecond wait: pdMS_TO_TICKS(10) at 100 Hz can return in <1 ms. */
    esp_rom_delay_us(12000);

    err = i2c_master_receive(dev, rx, 6, 50);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "measure read failed: %s", esp_err_to_name(err));
        return err;
    }

    if (sht45_crc8(&rx[0], 2) != rx[2] || sht45_crc8(&rx[3], 2) != rx[5]) {
        ESP_LOGE(TAG, "CRC-8 mismatch: rx=%02x %02x %02x %02x %02x %02x",
                 rx[0], rx[1], rx[2], rx[3], rx[4], rx[5]);
        return ESP_ERR_INVALID_CRC;
    }

    return ESP_OK;
}

esp_err_t sht45_read(int16_t *out_temp_c_x100, uint16_t *out_rh_x100)
{
    if (!out_temp_c_x100 || !out_rh_x100) {
        return ESP_ERR_INVALID_ARG;
    }

    i2c_master_bus_handle_t bus = NULL;
    i2c_master_dev_handle_t dev = NULL;
    esp_err_t err = sht45_bus_open(&bus, &dev);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "i2c bus init failed: %s", esp_err_to_name(err));
        return err;
    }

    uint8_t rx[6] = {0};
    err = sht45_read_once(dev, rx);
    if (err != ESP_OK || (rx[0] == 0x00 && rx[1] == 0x00 && rx[3] == 0x00 && rx[4] == 0x00)) {
        ESP_LOGW(TAG, "retrying SHT45 after soft reset (err=%s rx=%02x %02x %02x %02x %02x %02x)",
                 esp_err_to_name(err), rx[0], rx[1], rx[2], rx[3], rx[4], rx[5]);
        (void)sht45_soft_reset(dev);
        err = sht45_read_once(dev, rx);
    }

    sht45_bus_close(bus, dev);
    if (err != ESP_OK) {
        return err;
    }

    uint16_t raw_t = (uint16_t)(((uint16_t)rx[0] << 8) | rx[1]);
    uint16_t raw_rh = (uint16_t)(((uint16_t)rx[3] << 8) | rx[4]);
    if (raw_t == 0u && raw_rh == 0u) {
        ESP_LOGE(TAG, "SHT45 returned valid all-zero payload: rx=%02x %02x %02x %02x %02x %02x",
                 rx[0], rx[1], rx[2], rx[3], rx[4], rx[5]);
    }

    /* Sensirion SHT4x datasheet formulas (integer x100). */
    int32_t t_x100 = -4500 + (((int32_t)raw_t * 17500 + 32767) / 65535);
    int32_t rh_x100 = -600 + (((int32_t)raw_rh * 12500 + 32767) / 65535);
    if (rh_x100 < 0) {
        rh_x100 = 0;
    } else if (rh_x100 > 10000) {
        rh_x100 = 10000;
    }

    *out_temp_c_x100 = (int16_t)t_x100;
    *out_rh_x100 = (uint16_t)rh_x100;
    return ESP_OK;
}

esp_err_t sht45_read_serial(uint32_t *out_serial)
{
    if (!out_serial) {
        return ESP_ERR_INVALID_ARG;
    }

    i2c_master_bus_handle_t bus = NULL;
    i2c_master_dev_handle_t dev = NULL;
    esp_err_t err = sht45_bus_open(&bus, &dev);
    if (err != ESP_OK) {
        return err;
    }

    const uint8_t cmd = SHT45_CMD_READ_SERIAL;
    uint8_t rx[6] = {0};
    err = i2c_master_transmit(dev, &cmd, 1, 50);
    if (err == ESP_OK) {
        esp_rom_delay_us(2000);
        err = i2c_master_receive(dev, rx, sizeof(rx), 50);
    }
    sht45_bus_close(bus, dev);
    if (err != ESP_OK) {
        return err;
    }
    if (sht45_crc8(&rx[0], 2) != rx[2] || sht45_crc8(&rx[3], 2) != rx[5]) {
        ESP_LOGE(TAG, "serial CRC-8 mismatch: rx=%02x %02x %02x %02x %02x %02x",
                 rx[0], rx[1], rx[2], rx[3], rx[4], rx[5]);
        return ESP_ERR_INVALID_CRC;
    }

    *out_serial = ((uint32_t)rx[0] << 24) | ((uint32_t)rx[1] << 16)
                | ((uint32_t)rx[3] << 8)  | (uint32_t)rx[4];
    return ESP_OK;
}

esp_err_t sht45_heater_pulse(void)
{
    i2c_master_bus_handle_t bus = NULL;
    i2c_master_dev_handle_t dev = NULL;
    esp_err_t err = sht45_bus_open(&bus, &dev);
    if (err != ESP_OK) {
        return err;
    }

    const uint8_t cmd = SHT45_CMD_HEATER_MED_1S;
    err = i2c_master_transmit(dev, &cmd, 1, 50);
    if (err == ESP_OK) {
        vTaskDelay(pdMS_TO_TICKS(1100));
        uint8_t dummy[6] = {0};
        (void)i2c_master_receive(dev, dummy, sizeof(dummy), 50);
    }

    sht45_bus_close(bus, dev);
    return err;
}

void sht45_pins_release_for_sleep(void)
{
    /* Leave SDA/SCL high-Z with internal pulls disabled (breakout pull-ups hold high). */
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << SHT45_I2C_SDA_GPIO) | (1ULL << SHT45_I2C_SCL_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);
}
