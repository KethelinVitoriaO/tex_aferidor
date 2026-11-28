#include <stdio.h>
#include <string.h>
#include <math.h>
#include "driver/i2c_master.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_http_client.h"
#include "esp_crt_bundle.h"
#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_vendor.h"
#include "esp_lvgl_port.h"
#include "lvgl.h"

static const char *TAG = "MEDIDOR_TEX";

// ============================================================================
// CONFIGURAÇÕES DE WI-FI, WHATSAPP E LIMITES DO PNEU
// ============================================================================
#define WIFI_SSID               "Aferidor_TEX"
#define WIFI_PASS               "12345678"

#define WHATSAPP_PHONE          "5511959721820"
#define WHATSAPP_API_KEY        "4876158"
#define WHATSAPP_URL            "https://api.callmebot.com/whatsapp.php"

#define PRESSURE_MIN_KPA        180.0f  // ~26 PSI (Abaixo = Pressão Baixa)
#define PRESSURE_MAX_KPA        250.0f  // ~36 PSI (Acima = Pressão Alta)
#define STABILIZATION_SAMPLES   15      // 15 amostras estáveis (~1.5s)
#define STABILIZATION_TOLERANCE 1.5f    // Variação máxima permitida (kPa)

// ============================================================================
// I2C0: DISPLAY OLED SSD1306 (Integrado na AM-032)
// ============================================================================
#define I2C_DISPLAY_BUS_PORT    0
#define I2C_DISPLAY_SDA         5
#define I2C_DISPLAY_SCL         4
#define LCD_H_RES               128
#define LCD_V_RES               64

// ============================================================================
// I2C1: BARRAMENTO PARTILHADO (SMP3011 + BMP280)
// Fios SMP3011 (Montagem TEX): Azul = SCL (32), Amarelo = SDA (33)
// ============================================================================
#define I2C_SENSOR_BUS_PORT     1
#define I2C_SENSOR_SDA          33
#define I2C_SENSOR_SCL          32

i2c_master_bus_handle_t i2c_display_bus = NULL;
i2c_master_bus_handle_t i2c_sensor_bus = NULL;    
i2c_master_dev_handle_t i2c_smp3011_handle = NULL;
i2c_master_dev_handle_t i2c_bmp280_handle = NULL;

// ============================================================================
// CALIBRAÇÃO E VARIÁVEIS DOS SENSORES
// ============================================================================
typedef struct {
    uint16_t dig_T1;
    int16_t  dig_T2;
    int16_t  dig_T3;
    uint16_t dig_P1;
    int16_t  dig_P2;
    int16_t  dig_P3;
    int16_t  dig_P4;
    int16_t  dig_P5;
    int16_t  dig_P6;
    int16_t  dig_P7;
    int16_t  dig_P8;
    int16_t  dig_P9;
} bmp280_calib_t;

bmp280_calib_t bmp_cal;
bool bmp280Available = false;

float pressureAbs_kPa = 0.0f;   // SMP3011 (Bruta/Absoluta)
float pressureAtm_kPa = 101.3f; // BMP280 (Atmosférica local)
float pressureRel_kPa = 0.0f;   // Pressão Relativa do Pneu
float tempSmp_C = 0.0f;
float tempAmb_C = 0.0f;

volatile bool wifiConnected = false;
bool whatsappSent = false;

// ============================================================================
// OBJETOS LVGL
// ============================================================================
lv_obj_t *scrNormal = NULL;
lv_obj_t *scrAlert = NULL;
lv_obj_t *lblPressure = NULL;
lv_obj_t *lblAtmTemp = NULL;
lv_obj_t *lblStatus = NULL;
lv_obj_t *lblAlertType = NULL;
lv_obj_t *lblAlertValue = NULL;

// ============================================================================
// PROTÓTIPOS
// ============================================================================
void displayInit(void);
void uiCreate(void);
void smp3011Init(void);
bool smp3011Poll(void);
void bmp280Init(void);
bool bmp280Poll(void);
void wifiInit(void);
void enviarWhatsApp(float pressao_psi, float pressao_bar, float pressao_atm_kpa, float temp_c);
void whatsappTask(void *pvParameters);

// ============================================================================
// FUNÇÃO PRINCIPAL
// ============================================================================
void app_main(void) {
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    wifiInit();

    i2c_master_bus_config_t sensor_bus_config = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
    .glitch_ignore_cnt = 7,
    .i2c_port = I2C_SENSOR_BUS_PORT,
    .sda_io_num = I2C_SENSOR_SDA,
    .scl_io_num = I2C_SENSOR_SCL,
    .flags.enable_internal_pullup = true,
};

    i2c_master_bus_config_t display_bus_config = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .i2c_port = I2C_DISPLAY_BUS_PORT,
        .sda_io_num = I2C_DISPLAY_SDA,
        .scl_io_num = I2C_DISPLAY_SCL,
        .flags.enable_internal_pullup = true,
    };

    ESP_ERROR_CHECK(i2c_new_master_bus(&sensor_bus_config, &i2c_sensor_bus));
    ESP_ERROR_CHECK(i2c_new_master_bus(&display_bus_config, &i2c_display_bus));
        
    smp3011Init();
    bmp280Init();
    displayInit();
    uiCreate();

    float lastPressure = 0.0f;
    int stableCount = 0;

    while (1) {
        if (bmp280Available) {
            bmp280Poll();
        }

        if (smp3011Poll()) {
            // Calcula pressão relativa compensada pela pressão atmosférica do BMP280
            // (Se o SMP3011 já for modelo manométrico/relativo 'G', aplica apenas ajuste fino de referência)
            if (bmp280Available && pressureAbs_kPa > pressureAtm_kPa) {
                pressureRel_kPa = pressureAbs_kPa - (pressureAtm_kPa - 101.325f);
            } else {
                pressureRel_kPa = pressureAbs_kPa;
            }
            if (pressureRel_kPa < 0.0f) pressureRel_kPa = 0.0f;

            // 1. Aguarda estabilizar antes de disparar o WhatsApp automaticamente
            if (!whatsappSent) {
                if (fabsf(pressureRel_kPa - lastPressure) <= STABILIZATION_TOLERANCE && pressureRel_kPa > 5.0f) {
                    stableCount++;
                } else {
                    stableCount = 0;
                }
                lastPressure = pressureRel_kPa;

                lvgl_port_lock(0);
                if (!wifiConnected) {
                    lv_label_set_text(lblStatus, "Conectando Wi-Fi...");
                } else {
                    lv_label_set_text_fmt(lblStatus, "Estabilizando %d/%d", stableCount, STABILIZATION_SAMPLES);
                }
                lvgl_port_unlock();

                if (stableCount >= STABILIZATION_SAMPLES && wifiConnected) {
                    whatsappSent = true;
                    xTaskCreate(whatsappTask, "whatsapp_task", 8192, NULL, 5, NULL);
                }
            }

            // 2. Atualiza Display (Tela Normal vs Triângulo de Alerta)
            lvgl_port_lock(0);
            if (whatsappSent && (pressureRel_kPa < PRESSURE_MIN_KPA || pressureRel_kPa > PRESSURE_MAX_KPA)) {
                if (lv_scr_act() != scrAlert) {
                    lv_scr_load(scrAlert);
                }
                lv_label_set_text(lblAlertType, (pressureRel_kPa > PRESSURE_MAX_KPA) ? "PRESSAO ALTA!" : "PRESSAO BAIXA!");
                lv_label_set_text_fmt(lblAlertValue, "%.1f kPa (%.1f PSI)", pressureRel_kPa, pressureRel_kPa * 0.145038f);
            } else {
                if (lv_scr_act() != scrNormal) {
                    lv_scr_load(scrNormal);
                }
                lv_label_set_text_fmt(lblPressure, "P: %.1f kPa (%.1f PSI)", pressureRel_kPa, pressureRel_kPa * 0.145038f);
                lv_label_set_text_fmt(lblAtmTemp, "Atm:%.0fhPa T:%.0foC", pressureAtm_kPa * 10.0f, bmp280Available ? tempAmb_C : tempSmp_C);
                if (whatsappSent) {
                    lv_label_set_text(lblStatus, "Status: OK / Enviado");
                }
            }
            lvgl_port_unlock();
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

// ============================================================================
// INTERFACE LVGL (TELA NORMAL + TRIÂNGULO COM EXCLAMAÇÃO)
// ============================================================================
void uiCreate(void) {
    lvgl_port_lock(0);

    scrNormal = lv_disp_get_scr_act(NULL);

    lblPressure = lv_label_create(scrNormal);
    lv_label_set_text(lblPressure, "P: 0.0 kPa (0.0 PSI)");
    lv_obj_align(lblPressure, LV_ALIGN_TOP_LEFT, 2, 2);

    lblAtmTemp = lv_label_create(scrNormal);
    lv_label_set_text(lblAtmTemp, "Atm:1013hPa T:0oC");
    lv_obj_align(lblAtmTemp, LV_ALIGN_TOP_LEFT, 2, 22);

    lblStatus = lv_label_create(scrNormal);
    lv_label_set_text(lblStatus, "Iniciando...");
    lv_obj_align(lblStatus, LV_ALIGN_BOTTOM_LEFT, 2, -2);

    scrAlert = lv_obj_create(NULL);

    static lv_point_t triangle_points[] = {
        {22, 4},
        {4, 42},
        {40, 42},
        {22, 4}
    };
    lv_obj_t *triLine = lv_line_create(scrAlert);
    lv_line_set_points(triLine, triangle_points, 4);
    lv_obj_set_style_line_width(triLine, 3, 0);
    lv_obj_align(triLine, LV_ALIGN_LEFT_MID, 4, -4);

    lv_obj_t *lblExcl = lv_label_create(scrAlert);
    lv_label_set_text(lblExcl, "!");
    lv_obj_align(lblExcl, LV_ALIGN_LEFT_MID, 22, 0);

    lblAlertType = lv_label_create(scrAlert);
    lv_label_set_text(lblAlertType, "PRESSAO ALTA!");
    lv_obj_align(lblAlertType, LV_ALIGN_TOP_LEFT, 50, 14);

    lblAlertValue = lv_label_create(scrAlert);
    lv_label_set_text(lblAlertValue, "0.0 kPa");
    lv_obj_align(lblAlertValue, LV_ALIGN_TOP_LEFT, 50, 34);

    lvgl_port_unlock();
}

// ============================================================================
// WI-FI E WHATSAPP (CALLMEBOT HTTPS)
// ============================================================================
static void wifi_event_handler(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data) {
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        wifiConnected = false;
        esp_wifi_connect();
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        wifiConnected = true;
        ESP_LOGI(TAG, "Wi-Fi conectado!");
    }
}

void wifiInit(void) {
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, NULL);
    esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL, NULL);

    wifi_config_t wifi_config = {
        .sta = {
            .ssid = WIFI_SSID,
            .password = WIFI_PASS,
        },
    };
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());
}

void enviarWhatsApp(float pressao_psi, float pressao_bar, float pressao_atm_kpa, float temp_c) {
    const char *status_str = "Afericao+OK";
    if (pressureRel_kPa > PRESSURE_MAX_KPA) status_str = "ALERTA:+PRESSAO+ALTA";
    else if (pressureRel_kPa < PRESSURE_MIN_KPA) status_str = "ALERTA:+PRESSAO+BAIXA";

    char mensagem[512];
    snprintf(mensagem, sizeof(mensagem),
             "Afericao+Pneu+Concluida!%%0A"
             "Pressao+Rel:+%.1f+PSI+(%.2f+BAR)%%0A"
             "Pressao+Atm:+%.1f+kPa%%0A"
             "Temperatura:+%.1f+C%%0A"
             "Status:+%s",
             pressao_psi, pressao_bar, pressao_atm_kpa, temp_c, status_str);

    char url[1024];
    snprintf(url, sizeof(url),
             "%s?phone=%s&text=%s&apikey=%s",
             WHATSAPP_URL, WHATSAPP_PHONE, mensagem, WHATSAPP_API_KEY);

    esp_http_client_config_t config = {
        .url = url,
        .method = HTTP_METHOD_GET,
        .timeout_ms = 15000,
        .crt_bundle_attach = esp_crt_bundle_attach,
    };

    esp_http_client_handle_t client = esp_http_client_init(&config);
    if (client == NULL) {
        ESP_LOGE(TAG, "Falha ao iniciar HTTP client");
        return;
    }

    esp_err_t err = esp_http_client_perform(client);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "WhatsApp Status HTTP: %d", esp_http_client_get_status_code(client));
    } else {
        ESP_LOGE(TAG, "Erro ao enviar WhatsApp: %s", esp_err_to_name(err));
    }
    esp_http_client_cleanup(client);
}

void whatsappTask(void *pvParameters) {
    float psi = pressureRel_kPa * 0.145038f;
    float bar = pressureRel_kPa / 100.0f;
    float temp = bmp280Available ? tempAmb_C : tempSmp_C;
    enviarWhatsApp(psi, bar, pressureAtm_kPa, temp);
    vTaskDelete(NULL);
}

// ============================================================================
// DRIVER BMP280 (BARRAMENTO I2C 1 - COMPARTILHADO)
// ============================================================================
void bmp280Init(void) {
    uint8_t addr = 0x76;
    if (i2c_master_probe(i2c_sensor_bus, 0x76, 50) != ESP_OK) {
        if (i2c_master_probe(i2c_sensor_bus, 0x77, 50) == ESP_OK) {
            addr = 0x77;
        } else {
            ESP_LOGW(TAG, "BMP280 nao encontrado no barramento I2C1 (usando 101.3 kPa padrao)");
            bmp280Available = false;
            return;
        }
    }

    i2c_device_config_t bmp_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr,
        .scl_speed_hz = 400000,
    };
    if (i2c_master_bus_add_device(i2c_sensor_bus, &bmp_cfg, &i2c_bmp280_handle) != ESP_OK) {
        return;
    }

    // Lê os 24 bytes de calibração (0x88..0x9F)
    uint8_t reg_cal = 0x88;
    uint8_t cal_buf[24] = {0};
    if (i2c_master_transmit_receive(i2c_bmp280_handle, &reg_cal, 1, cal_buf, 24, 50) != ESP_OK) {
        return;
    }

    bmp_cal.dig_T1 = (cal_buf[1] << 8) | cal_buf[0];
    bmp_cal.dig_T2 = (cal_buf[3] << 8) | cal_buf[2];
    bmp_cal.dig_T3 = (cal_buf[5] << 8) | cal_buf[4];
    bmp_cal.dig_P1 = (cal_buf[7] << 8) | cal_buf[6];
    bmp_cal.dig_P2 = (cal_buf[9] << 8) | cal_buf[8];
    bmp_cal.dig_P3 = (cal_buf[11] << 8) | cal_buf[10];
    bmp_cal.dig_P4 = (cal_buf[13] << 8) | cal_buf[12];
    bmp_cal.dig_P5 = (cal_buf[15] << 8) | cal_buf[14];
    bmp_cal.dig_P6 = (cal_buf[17] << 8) | cal_buf[16];
    bmp_cal.dig_P7 = (cal_buf[19] << 8) | cal_buf[18];
    bmp_cal.dig_P8 = (cal_buf[21] << 8) | cal_buf[20];
    bmp_cal.dig_P9 = (cal_buf[23] << 8) | cal_buf[22];

    // Configura modo normal, oversampling x1 (reg 0xF4 = 0x27)
    uint8_t ctrl_meas[2] = {0xF4, 0x27};
    i2c_master_transmit(i2c_bmp280_handle, ctrl_meas, 2, 50);

    bmp280Available = true;
    ESP_LOGI(TAG, "BMP280 inicializado com sucesso no endereco 0x%02X", addr);
}

bool bmp280Poll(void) {
    uint8_t reg_data = 0xF7;
    uint8_t data[6] = {0};
    if (i2c_master_transmit_receive(i2c_bmp280_handle, &reg_data, 1, data, 6, 50) != ESP_OK) {
        return false;
    }

    int32_t adc_P = ((uint32_t)data[0] << 12) | ((uint32_t)data[1] << 4) | (data[2] >> 4);
    int32_t adc_T = ((uint32_t)data[3] << 12) | ((uint32_t)data[4] << 4) | (data[5] >> 4);

    // Fórmula oficial Bosch Sensortec de compensação
    int32_t var1 = ((((adc_T >> 3) - ((int32_t)bmp_cal.dig_T1 << 1))) * ((int32_t)bmp_cal.dig_T2)) >> 11;
    int32_t var2 = (((((adc_T >> 4) - ((int32_t)bmp_cal.dig_T1)) * ((adc_T >> 4) - ((int32_t)bmp_cal.dig_T1))) >> 12) * ((int32_t)bmp_cal.dig_T3)) >> 14;
    int32_t t_fine = var1 + var2;
    tempAmb_C = ((t_fine * 5 + 128) >> 8) / 100.0f;

    int64_t p_var1 = ((int64_t)t_fine) - 128000;
    int64_t p_var2 = p_var1 * p_var1 * (int64_t)bmp_cal.dig_P6;
    p_var2 = p_var2 + ((p_var1 * (int64_t)bmp_cal.dig_P5) << 17);
    p_var2 = p_var2 + (((int64_t)bmp_cal.dig_P4) << 35);
    p_var1 = ((p_var1 * p_var1 * (int64_t)bmp_cal.dig_P3) >> 8) + ((p_var1 * (int64_t)bmp_cal.dig_P2) << 12);
    p_var1 = (((((int64_t)1) << 47) + p_var1)) * ((int64_t)bmp_cal.dig_P1) >> 33;

    if (p_var1 == 0) return false;

    int64_t p = 1048576 - adc_P;
    p = (((p << 31) - p_var2) * 3125) / p_var1;
    p_var1 = (((int64_t)bmp_cal.dig_P9) * (p >> 13) * (p >> 13)) >> 25;
    p_var2 = (((int64_t)bmp_cal.dig_P8) * p) >> 19;
    p = ((p + p_var1 + p_var2) >> 8) + (((int64_t)bmp_cal.dig_P7) << 4);

    float pa = (float)p / 256.0f;
    pressureAtm_kPa = pa / 1000.0f;
    return true;
}

// ============================================================================
// DRIVER SMP3011 E DISPLAY SSD1306
// ============================================================================
void smp3011Init(void) {
    i2c_device_config_t i2c_smp3011_config = {
        .dev_addr_length  = I2C_ADDR_BIT_LEN_7,
        .device_address   = 0x78,
        .scl_speed_hz     = 400000,
        .scl_wait_us      = 1000000,
        .flags.disable_ack_check = 0
    };
    i2c_master_bus_add_device(i2c_sensor_bus, &i2c_smp3011_config, &i2c_smp3011_handle);    
    uint8_t cmd = 0xAC;
    i2c_master_transmit(i2c_smp3011_handle, &cmd, 1, 20); 
}

bool smp3011Poll(void) {
    uint8_t buf[6] = {0};
    if (i2c_master_receive(i2c_smp3011_handle, buf, sizeof(buf), 20) != ESP_OK) {
        return false;
    }

    if ((buf[0] & 0x20) == 0) {              
        uint8_t cmd = 0xAC;
        i2c_master_transmit(i2c_smp3011_handle, &cmd, 1, 20);            

        float pPct = (float)(((uint32_t)buf[1] << 16) | ((uint32_t)buf[2] << 8) | buf[3]) / 16777215.0f;
        pPct = ((pPct - 0.15f) / 0.7f) * 500000.0f;

        float tPct = (float)(((uint32_t)buf[4] << 8) | buf[5]) / 65535.0f;
        tPct = ((150.0f - (-40.0f)) * tPct) - 40.0f;

        pressureAbs_kPa = pPct / 1000.0f;
        tempSmp_C = tPct;
        return true;
    }
    return false;
    }

void displayInit(void) {
    esp_lcd_panel_io_handle_t io_handle = NULL;
    esp_lcd_panel_io_i2c_config_t io_config = {
        .dev_addr            = 0x3C,
        .scl_speed_hz        = 400000,
        .control_phase_bytes = 1,
        .lcd_cmd_bits        = 8,
        .lcd_param_bits      = 8,
        .dc_bit_offset       = 6,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_i2c(i2c_display_bus, &io_config, &io_handle));
    
    esp_lcd_panel_handle_t panel_handle = NULL;
    esp_lcd_panel_dev_config_t panel_config = {
        .bits_per_pixel = 1,
        .reset_gpio_num = -1,
    };
    esp_lcd_panel_ssd1306_config_t ssd1306_config = {
        .height = LCD_V_RES,
    };
    panel_config.vendor_config = &ssd1306_config;
    ESP_ERROR_CHECK(esp_lcd_new_panel_ssd1306(io_handle, &panel_config, &panel_handle));
    ESP_ERROR_CHECK(esp_lcd_panel_reset(panel_handle));
    ESP_ERROR_CHECK(esp_lcd_panel_init(panel_handle));
    ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(panel_handle, true));
    
    const lvgl_port_cfg_t lvgl_cfg = ESP_LVGL_PORT_INIT_CONFIG();
    lvgl_port_init(&lvgl_cfg);

    const lvgl_port_display_cfg_t disp_cfg = {
        .io_handle = io_handle,
        .panel_handle = panel_handle,
        .buffer_size = LCD_H_RES * LCD_V_RES,
        .double_buffer = true,
        .hres = LCD_H_RES,
        .vres = LCD_V_RES,
        .monochrome = true,
        .rotation = {
            .swap_xy = false,
            .mirror_x = false,
            .mirror_y = false,
        }
    };
    lv_disp_t *disp = lvgl_port_add_disp(&disp_cfg);
    lv_disp_set_rotation(disp, LV_DISP_ROT_NONE);
}