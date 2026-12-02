#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c.h"
#include "esp_log.h"

static const char *TAG = "SCANNER_I2C";

#define I2C_PORT    I2C_NUM_1
#define I2C_SDA_PIN 33
#define I2C_SCL_PIN 32

void app_main(void) {
    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = I2C_SDA_PIN,
        .scl_io_num = I2C_SCL_PIN,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = 50000, // 50 kHz para funcionar usando o pull-up do BMP280
    };

    ESP_ERROR_CHECK(i2c_param_config(I2C_PORT, &conf));
    ESP_ERROR_CHECK(i2c_driver_install(I2C_PORT, conf.mode, 0, 0, 0));

    while (1) {
        ESP_LOGI(TAG, "--- Varrendo I2C (SDA=%d, SCL=%d) ---", I2C_SDA_PIN, I2C_SCL_PIN);
        int encontrados = 0;

        for (uint8_t addr = 1; addr < 127; addr++) {
            i2c_cmd_handle_t cmd = i2c_cmd_link_create();
            i2c_master_start(cmd);
            i2c_master_write_byte(cmd, (addr << 1) | I2C_MASTER_WRITE, true);
            i2c_master_stop(cmd);

            esp_err_t ret = i2c_master_cmd_begin(I2C_PORT, cmd, pdMS_TO_TICKS(50));
            i2c_cmd_link_delete(cmd);

            if (ret == ESP_OK) {
                ESP_LOGW(TAG, "DISPOSITIVO ENCONTRADO: 0x%02X", addr);
                encontrados++;
            }
        }

        if (encontrados == 0) {
            ESP_LOGE(TAG, "Nenhum dispositivo respondeu.");
        }

        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}