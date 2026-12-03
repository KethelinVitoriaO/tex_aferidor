/*
 * Programa principal do Aferidor TEX (ESP32).
 * Lê a pressão do sensor SMP3011, mostra no display OLED e, quando a
 * leitura estabiliza, envia um laudo por WhatsApp (CallMeBot).
 * A página web (web_config.c) serve para ajustar o alvo e a tolerância.
 *
 * v4: o BMP280 é opcional (sem ele o SMP3011 continua funcionando), o log diz qual sensor falhou
 * e em quais pinos, e o LVGL não trava mais o processador se o envio de imagem ao OLED falhar.
 */
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>
#include <stdbool.h>
#include <stdint.h>
#include "esp_netif.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "driver/i2c.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_vendor.h"
#include "esp_lvgl_port.h"
#include "lvgl.h"
#include "esp_http_client.h"
#include "esp_crt_bundle.h"
#include "web_config.h"

static const char *TAG = "TEX_AFERIDOR";

// Constantes do programa: rede Wi-Fi, pinos I2C da placa AM-032 e
// limites de pressão (os valores atuais são de teste com bexiga).
// ================= CONFIGURAÇÕES DO USUÁRIO =================
#define WIFI_SSID "Aferidor_TEX"
#define WIFI_PASS "12345678"
#define WHATSAPP_PHONE "5511959721820" // DDI + DDD + Número
#define WHATSAPP_APIKEY "4876158"      // Chave gerada pelo CallMeBot

// ================= PINAGEM HARDWARE (AM-032) ================
// CONFIRA A FIAÇÃO REAL: os pinos abaixo têm que ser onde os fios estão ligados de verdade.
// (O README e o relatório citam GPIO 33/32 para os sensores; este código usa 21/22.)
// Na partida, o log mostra estes valores e se cada dispositivo respondeu.
// Barramento I2C 0 -> Display OLED SSD1306 Soldado na Placa
#define I2C_OLED_PORT I2C_NUM_0
#define I2C_OLED_SDA 5
#define I2C_OLED_SCL 4
#define OLED_ADDR 0x3C

// Barramento I2C 1 -> Sensores SMP3011 + BMP280 nos pinos externos
#define I2C_SENS_PORT I2C_NUM_1
#define I2C_SENS_SDA 21 // laranja
#define I2C_SENS_SCL 22 // roxo
#define SMP3011_ADDR 0x78
#define BMP280_ADDR 0x76

// ================= LIMITES DE CALIBRAGEM ====================
#define PRESSAO_GATILHO 0.1f        // Gatilho minimo para iniciar estabilidade/WhatsApp
#define PRESSAO_ALERTA_GATILHO 0.3f // Destrava alerta no OLED a partir de 0.3 kPa (ideal p/ bexiga)
#define PRESSAO_REARME_KPA 0.05f
#define AMOSTRAS_ESTAB 3
#define DELTA_MAX_KPA 1.5f

// Estado compartilhado: bit de "Wi-Fi com IP", telas do OLED, valor da tara
// e flags do WhatsApp (enviado, enviando, já tentou nesta rodada, falhou).
// ================= VARIÁVEIS GLOBAIS ========================
static EventGroupHandle_t s_wifi_event_group;
#define WIFI_CONNECTED_BIT BIT0

static lv_obj_t *scr_normal = NULL;
static lv_obj_t *scr_alerta = NULL;
static lv_obj_t *tela_atual = NULL;
static lv_obj_t *lbl_kpa = NULL;
static lv_obj_t *lbl_psi = NULL;
static lv_obj_t *lbl_atm = NULL;
static lv_obj_t *lbl_temp = NULL;
static lv_obj_t *lbl_status = NULL;
static lv_obj_t *lbl_alerta_tipo = NULL;
static lv_obj_t *lbl_alerta_val = NULL;

typedef struct
{
    uint16_t dig_T1;
    int16_t dig_T2, dig_T3;
    uint16_t dig_P1;
    int16_t dig_P2, dig_P3, dig_P4, dig_P5, dig_P6, dig_P7, dig_P8, dig_P9;
    int32_t t_fine;
} bmp280_calib_t;

static bmp280_calib_t bmp_cal;
static float smp3011_offset_kpa = 0.0f;
static volatile bool whatsapp_enviado = false;
static volatile bool whatsapp_enviando = false;
static volatile bool whatsapp_tentativa_feita = false;
static volatile bool whatsapp_falha = false;
// v4: true quando o BMP280 está respondendo. Sem ele o sistema segue só com o SMP3011.
static bool bmp280_ok = false;

// Coloca o ESP32 como cliente de uma rede já existente, para ter
// internet (envio do WhatsApp e página de configuração).
// ================= WI-FI STATION ============================
// Se a conexão cair, tenta reconectar na hora; quando ganha IP, marca o Wi-Fi como pronto.
static void wifi_event_handler(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data)
{
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START)
    {
        esp_wifi_connect();
    }
    else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED)
    {
        xEventGroupClearBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
        esp_wifi_connect();
    }
    else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP)
    {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
        xEventGroupSetBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
        ESP_LOGI(TAG, "Wi-Fi conectado! Acesse no navegador: http://" IPSTR, IP2STR(&event->ip_info.ip));
    }
}

static void wifi_init_sta(void)
{
    s_wifi_event_group = xEventGroupCreate();
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL, NULL));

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

// Configura os dois barramentos I2C: um para o OLED (400 kHz) e outro,
// mais lento (10 kHz), para os sensores SMP3011 e BMP280.
// ================= BARRAMENTOS I2C ==========================
static void i2c_init_all(void)
{
    // I2C 0 - OLED
    i2c_config_t conf0 = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = I2C_OLED_SDA,
        .scl_io_num = I2C_OLED_SCL,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = 400000,
    };
    ESP_ERROR_CHECK(i2c_param_config(I2C_OLED_PORT, &conf0));
    ESP_ERROR_CHECK(i2c_driver_install(I2C_OLED_PORT, conf0.mode, 0, 0, 0));

    // I2C 1 - Sensores nos pinos 21 e 22
    i2c_config_t conf1 = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = I2C_SENS_SDA,
        .scl_io_num = I2C_SENS_SCL,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = 10000,
    };
    ESP_ERROR_CHECK(i2c_param_config(I2C_SENS_PORT, &conf1));
    ESP_ERROR_CHECK(i2c_driver_install(I2C_SENS_PORT, conf1.mode, 0, 0, 0));
}

// Varre o barramento dos sensores e lista no log quem responde.
// Serve para confirmar se o SMP3011 (0x78) e o BMP280 (0x76) estão ligados.
static void i2c_scanner(void)
{
    ESP_LOGI(TAG, "--- INICIANDO SCANNER I2C (SDA=21, SCL=22) ---");
    int encontrados = 0;
    for (uint8_t addr = 1; addr < 127; addr++)
    {
        i2c_cmd_handle_t cmd = i2c_cmd_link_create();
        i2c_master_start(cmd);
        i2c_master_write_byte(cmd, (addr << 1) | I2C_MASTER_WRITE, true);
        i2c_master_stop(cmd);
        esp_err_t ret = i2c_master_cmd_begin(I2C_SENS_PORT, cmd, pdMS_TO_TICKS(50));
        i2c_cmd_link_delete(cmd);

        if (ret == ESP_OK)
        {
            ESP_LOGI(TAG, ">>> Dispositivo encontrado em: 0x%02X <<<", addr);
            encontrados++;
        }
    }
    if (encontrados == 0)
    {
        ESP_LOGE(TAG, "NENHUM dispositivo encontrado no I2C 1!");
    }
}

// v4: testa se um endereço responde (ACK) no barramento indicado.
static bool i2c_responde(i2c_port_t porta, uint8_t addr)
{
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (addr << 1) | I2C_MASTER_WRITE, true);
    i2c_master_stop(cmd);
    esp_err_t ret = i2c_master_cmd_begin(porta, cmd, pdMS_TO_TICKS(50));
    i2c_cmd_link_delete(cmd);
    return ret == ESP_OK;
}

// v4: resumo de partida no log: pinos configurados e se OLED, SMP3011 e BMP280 respondem.
// Se algum aparecer como "NAO RESPONDE", o problema é fiação, alimentação ou endereço.
static void i2c_diagnostico_boot(void)
{
    ESP_LOGI(TAG, "I2C0 (OLED): SDA=GPIO%d SCL=GPIO%d 400 kHz | I2C1 (sensores): SDA=GPIO%d SCL=GPIO%d 10 kHz",
             I2C_OLED_SDA, I2C_OLED_SCL, I2C_SENS_SDA, I2C_SENS_SCL);
    ESP_LOGI(TAG, "OLED    0x%02X: %s", OLED_ADDR, i2c_responde(I2C_OLED_PORT, OLED_ADDR) ? "OK" : "NAO RESPONDE");
    ESP_LOGI(TAG, "SMP3011 0x%02X: %s", SMP3011_ADDR, i2c_responde(I2C_SENS_PORT, SMP3011_ADDR) ? "OK" : "NAO RESPONDE");
    ESP_LOGI(TAG, "BMP280  0x%02X: %s", BMP280_ADDR, i2c_responde(I2C_SENS_PORT, BMP280_ADDR) ? "OK" : "NAO RESPONDE");
    // Alguns módulos BMP280 usam 0x77 em vez de 0x76 (depende do pino SDO).
    if (i2c_responde(I2C_SENS_PORT, 0x77))
        ESP_LOGW(TAG, "Algo respondeu em 0x77: se for o BMP280, ele usa o endereco alternativo (o codigo espera 0x%02X)", BMP280_ADDR);
}

// Driver do BMP280 (pressão atmosférica). A leitura em hPa só aparece
// no display; não entra no cálculo da pressão do pneu.
// ================= DRIVER BMP280 ============================
static esp_err_t bmp280_init(void)
{
    // Liga o modo normal do BMP280 (registrador 0xF4) e lê os coeficientes de fábrica (0x88).
    uint8_t ctrl[2] = {0xF4, 0x27};
    esp_err_t err = i2c_master_write_to_device(I2C_SENS_PORT, BMP280_ADDR, ctrl, 2, pdMS_TO_TICKS(200));
    if (err != ESP_OK)
        return err;

    uint8_t reg = 0x88;
    uint8_t cal[24];
    err = i2c_master_write_read_device(I2C_SENS_PORT, BMP280_ADDR, &reg, 1, cal, 24, pdMS_TO_TICKS(200));
    if (err != ESP_OK)
        return err;

    bmp_cal.dig_T1 = (cal[1] << 8) | cal[0];
    bmp_cal.dig_T2 = (cal[3] << 8) | cal[2];
    bmp_cal.dig_T3 = (cal[5] << 8) | cal[4];
    bmp_cal.dig_P1 = (cal[7] << 8) | cal[6];
    bmp_cal.dig_P2 = (cal[9] << 8) | cal[8];
    bmp_cal.dig_P3 = (cal[11] << 8) | cal[10];
    bmp_cal.dig_P4 = (cal[13] << 8) | cal[12];
    bmp_cal.dig_P5 = (cal[15] << 8) | cal[14];
    bmp_cal.dig_P6 = (cal[17] << 8) | cal[16];
    bmp_cal.dig_P7 = (cal[19] << 8) | cal[18];
    bmp_cal.dig_P8 = (cal[21] << 8) | cal[20];
    bmp_cal.dig_P9 = (cal[23] << 8) | cal[22];
    return ESP_OK;
}

// Lê a pressão atmosférica e aplica a fórmula de compensação do datasheet da Bosch.
static esp_err_t bmp280_read_hpa(float *p_hpa)
{
    uint8_t reg = 0xF7;
    uint8_t data[6];
    esp_err_t err = i2c_master_write_read_device(I2C_SENS_PORT, BMP280_ADDR, &reg, 1, data, 6, pdMS_TO_TICKS(200));
    if (err != ESP_OK)
        return err;

    int32_t adc_P = ((int32_t)data[0] << 12) | ((int32_t)data[1] << 4) | (data[2] >> 4);
    int32_t adc_T = ((int32_t)data[3] << 12) | ((int32_t)data[4] << 4) | (data[5] >> 4);

    int32_t var1 = ((((adc_T >> 3) - ((int32_t)bmp_cal.dig_T1 << 1))) * ((int32_t)bmp_cal.dig_T2)) >> 11;
    int32_t var2 = (((((adc_T >> 4) - ((int32_t)bmp_cal.dig_T1)) * ((adc_T >> 4) - ((int32_t)bmp_cal.dig_T1))) >> 12) * ((int32_t)bmp_cal.dig_T3)) >> 14;
    bmp_cal.t_fine = var1 + var2;

    int64_t p_var1 = ((int64_t)bmp_cal.t_fine) - 128000;
    int64_t p_var2 = p_var1 * p_var1 * (int64_t)bmp_cal.dig_P6;
    p_var2 = p_var2 + ((p_var1 * (int64_t)bmp_cal.dig_P5) << 17);
    p_var2 = p_var2 + (((int64_t)bmp_cal.dig_P4) << 35);
    p_var1 = ((p_var1 * p_var1 * (int64_t)bmp_cal.dig_P3) >> 8) + ((p_var1 * (int64_t)bmp_cal.dig_P2) << 12);
    p_var1 = (((((int64_t)1) << 47) + p_var1)) * ((int64_t)bmp_cal.dig_P1) >> 33;
    if (p_var1 == 0)
        return ESP_FAIL;

    int64_t p = 1048576 - adc_P;
    p = (((p << 31) - p_var2) * 3125) / p_var1;
    p_var1 = (((int64_t)bmp_cal.dig_P9) * (p >> 13) * (p >> 13)) >> 25;
    p_var2 = (((int64_t)bmp_cal.dig_P8) * p) >> 19;
    p = ((p + p_var1 + p_var2) >> 8) + (((int64_t)bmp_cal.dig_P7) << 4);

    *p_hpa = ((float)p / 256.0f) / 100.0f;
    return ESP_OK;
}

// Driver do SMP3011: envia o comando 0xAC, espera a conversão e lê
// pressão (24 bits) e temperatura (16 bits). Devolve a pressão absoluta, ainda sem a tara.
// ================= DRIVER SMP3011 ===========================
static bool smp3011_measurement_started = false;

static esp_err_t smp3011_read_raw_kpa(float *p_kpa, float *temp_c)
{
    uint8_t cmd = 0xAC;
    uint8_t buf[6] = {0};
    esp_err_t err = ESP_FAIL;

    // Se ainda não começou: envia o comando 0xAC (até 3 tentativas) e espera 30 ms.
    if (!smp3011_measurement_started)
    {
        for (int tentativa = 0; tentativa < 3; tentativa++)
        {
            err = i2c_master_write_to_device(I2C_SENS_PORT, SMP3011_ADDR, &cmd, 1, pdMS_TO_TICKS(200));
            if (err == ESP_OK)
                break;

            if (tentativa < 2)
                vTaskDelay(pdMS_TO_TICKS(20));
        }
        if (err != ESP_OK)
        {
            ESP_LOGW(TAG, "SMP3011 nao confirmou o comando de medicao: %s", esp_err_to_name(err));
            return err;
        }

        smp3011_measurement_started = true;
        vTaskDelay(pdMS_TO_TICKS(30));
    }

    err = i2c_master_read_from_device(I2C_SENS_PORT, SMP3011_ADDR, buf, sizeof(buf), pdMS_TO_TICKS(200));
    if (err != ESP_OK)
    {
        ESP_LOGW(TAG, "SMP3011 nao disponibilizou os dados: %s", esp_err_to_name(err));
        return err;
    }
    // Status 0xFF = resposta inválida (reinicia a medição). Bit 0x20 = sensor ainda ocupado.
    if (buf[0] == 0xFF)
    {
        smp3011_measurement_started = false;
        ESP_LOGW(TAG, "SMP3011 retornou status invalido: 0x%02X", buf[0]);
        return ESP_ERR_INVALID_STATE;
    }
    if (buf[0] & 0x20)
        return ESP_ERR_NOT_FINISHED;

    uint32_t raw_p = ((uint32_t)buf[1] << 16) | ((uint32_t)buf[2] << 8) | buf[3];
    uint16_t raw_t = ((uint16_t)buf[4] << 8) | buf[5];

    // Converte o valor bruto (0 a 2^24) para kPa na faixa 0–500 kPa (10% a 90% da escala).
    float p_pa = ((((float)raw_p / 16777216.0f) - 0.10f) / 0.80f) * 500000.0f;
    *p_kpa = p_pa / 1000.0f;
    // Temperatura em °C: (raw / 65536) × 165 − 40.
    *temp_c = (((float)raw_t / 65536.0f) * 165.0f) - 40.0f;
    smp3011_measurement_started = false;
    return ESP_OK;
}

// Task isolada: monta a mensagem do laudo, envia por HTTPS ao CallMeBot
// e depois se apaga, para não travar a leitura nem o display.
// ================= TASK WHATSAPP HTTPS ======================
typedef struct
{
    float kpa;
    float psi;
    float temp;
} laudo_t;

// Codifica o texto do laudo para caber na URL (espaço vira +, os outros sinais viram %XX).
static void url_encode(const char *src, char *dst, size_t max_len)
{
    const char *hex = "0123456789ABCDEF";
    size_t j = 0;
    for (size_t i = 0; src[i] != ' ' && j + 4 < max_len; i++)
    {
        char c = src[i];
        if ((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '-' || c == '_' || c == '.')
        {
            dst[j++] = c;
        }
        else if (c == ' ')
        {
            dst[j++] = '+';
        }
        else
        {
            dst[j++] = '%';
            uint8_t uc = (uint8_t)c;
            dst[j++] = hex[(uc >> 4) & 0x0F];
            dst[j++] = hex[uc & 0x0F];
        }
    }
    dst[j] = ' ';
}

static void whatsapp_task(void *pvParameters)
{
    laudo_t *dados = (laudo_t *)pvParameters;
    int status = verificar_status_pressao(dados->kpa);
    const char *diag = (status < 0) ? "PRESSAO BAIXA" :
                       (status > 0) ? "PRESSAO ALTA" :
                                      "CALIBRAGEM OK";

    char msg_raw[200];
    snprintf(msg_raw, sizeof(msg_raw),
             "LAUDO AFERIDOR: %.2f kPa (%.2f PSI) | Alvo: %.1f kPa | Temp: %.1f C | Status: %s",
             dados->kpa, dados->psi, g_pressao_alvo_kpa, dados->temp, diag);

    char msg_enc[400];
    url_encode(msg_raw, msg_enc, sizeof(msg_enc));

    char url[560];
    snprintf(url, sizeof(url),
             "https://api.callmebot.com/whatsapp.php?phone=%s&text=%s&apikey=%s",
             WHATSAPP_PHONE, msg_enc, WHATSAPP_APIKEY);

    // Envia um GET HTTPS ao CallMeBot (timeout de 10 s). Código HTTP 2xx conta como sucesso.
    esp_http_client_config_t config = {
        .url = url,
        .method = HTTP_METHOD_GET,
        .timeout_ms = 10000,
        .crt_bundle_attach = esp_crt_bundle_attach,
    };

    esp_http_client_handle_t client = esp_http_client_init(&config);
    if (client == NULL)
    {
        ESP_LOGE(TAG, "Falha ao iniciar HTTP client do WhatsApp");
        whatsapp_falha = true;
        whatsapp_enviando = false;
        free(dados);
        vTaskDelete(NULL);
        return;
    }

    esp_err_t err = esp_http_client_perform(client);
    int status_code = (err == ESP_OK) ? esp_http_client_get_status_code(client) : 0;

    if (err == ESP_OK && status_code >= 200 && status_code < 300)
    {
        ESP_LOGI(TAG, "WhatsApp enviado! HTTP Status = %d", status_code);
        whatsapp_enviado = true;
        whatsapp_falha = false;
        whatsapp_enviando = false;
    }
    else
    {
        ESP_LOGE(TAG, "Falha envio WhatsApp: %s | HTTP=%d", esp_err_to_name(err), status_code);
        whatsapp_enviado = false;
        whatsapp_falha = true;
        whatsapp_enviando = false;
    }

    esp_http_client_cleanup(client);
    free(dados);
    vTaskDelete(NULL);
}

// Cria as duas telas do OLED: a normal (valores) e a de alerta (pressão alta ou baixa).
// ================= INTERFACE GRÁFICA LVGL ===================
static void ui_init(void)
{
    scr_normal = lv_obj_create(NULL);
    lbl_kpa = lv_label_create(scr_normal);
    lv_label_set_text(lbl_kpa, "0.0 kPa");
    lv_obj_align(lbl_kpa, LV_ALIGN_TOP_LEFT, 2, 2);
    lbl_psi = lv_label_create(scr_normal);
    lv_label_set_text(lbl_psi, "0.0 PSI");
    lv_obj_align(lbl_psi, LV_ALIGN_TOP_RIGHT, -2, 2);
    lbl_temp = lv_label_create(scr_normal);
    lv_label_set_text(lbl_temp, "Temp: --.- C");
    lv_obj_align(lbl_temp, LV_ALIGN_LEFT_MID, 2, 0);
    lbl_atm = lv_label_create(scr_normal);
    lv_label_set_text(lbl_atm, "Atm: ---- hPa");
    lv_obj_align(lbl_atm, LV_ALIGN_BOTTOM_LEFT, 2, -14);
    lbl_status = lv_label_create(scr_normal);
    lv_label_set_text(lbl_status, "Zerando sensor...");
    lv_obj_align(lbl_status, LV_ALIGN_BOTTOM_LEFT, 2, 0);

    scr_alerta = lv_obj_create(NULL);
    static lv_point_t tri_pts[] = {{24, 4}, {4, 42}, {44, 42}, {24, 4}};
    lv_obj_t *tri = lv_line_create(scr_alerta);
    lv_line_set_points(tri, tri_pts, 4);
    lv_obj_set_style_line_width(tri, 2, 0);
    lv_obj_align(tri, LV_ALIGN_LEFT_MID, 4, 0);
    lv_obj_t *excl = lv_label_create(scr_alerta);
    lv_label_set_text(excl, "!");
    lv_obj_set_pos(excl, 25, 22);
    lbl_alerta_tipo = lv_label_create(scr_alerta);
    lv_label_set_text(lbl_alerta_tipo, "PRESSAO ALTA");
    lv_obj_set_pos(lbl_alerta_tipo, 54, 14);
    lbl_alerta_val = lv_label_create(scr_alerta);
    lv_label_set_text(lbl_alerta_val, "0.0 kPa");
    lv_obj_set_pos(lbl_alerta_val, 54, 34);
    lv_scr_load(scr_normal);
    tela_atual = scr_normal;
}

// Troca a tela do OLED só quando for diferente da atual.
static void trocar_tela_se_necessario(lv_obj_t *nova_tela)
{
    if (tela_atual != nova_tela)
    {
        lv_scr_load(nova_tela);
        tela_atual = nova_tela;
    }
}

// v4: proteção contra o travamento do watchdog. O LVGL chama esta função quando fica ESPERANDO o fim do envio
// da imagem ao OLED. Em funcionamento normal isso nunca acontece (o envio por I2C termina dentro do próprio flush).
// Se acontecer, o envio FALHOU (o OLED não respondeu) e o aviso de "pronto" nunca chegaria: o LVGL ficava num laço
// sem pausa, ocupando o núcleo até o watchdog disparar. Aqui cedemos a CPU, liberamos o LVGL e registramos no log.
static void lvgl_wait_cb(lv_disp_drv_t *drv)
{
    static TickType_t ultimo_aviso = 0;
    TickType_t agora = xTaskGetTickCount();
    if (ultimo_aviso == 0 || (agora - ultimo_aviso) > pdMS_TO_TICKS(2000))
    {
        ESP_LOGE(TAG, "OLED nao concluiu o envio da tela (I2C0 SDA=GPIO%d SCL=GPIO%d, addr 0x%02X) - liberando o LVGL",
                 I2C_OLED_SDA, I2C_OLED_SCL, OLED_ADDR);
        ultimo_aviso = agora;
    }
    lv_disp_flush_ready(drv);
    vTaskDelay(pdMS_TO_TICKS(20));
}

// Ponto de entrada: inicia memória, I2C, Wi-Fi, página web e display,
// faz a tara do sensor e entra no laço de medição.
// ================= APLICAÇÃO PRINCIPAL ======================
void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    i2c_init_all();
    i2c_scanner();
    i2c_diagnostico_boot();
    wifi_init_sta();
    web_config_init();

    // Liga o display SSD1306 (128×64) e o LVGL. O lock protege o acesso à tela entre tasks.
    esp_lcd_panel_io_handle_t io_handle = NULL;
    esp_lcd_panel_io_i2c_config_t io_config = {
        .dev_addr = OLED_ADDR,
        .control_phase_bytes = 1,
        .lcd_cmd_bits = 8,
        .lcd_param_bits = 8,
        .dc_bit_offset = 6,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_i2c((esp_lcd_i2c_bus_handle_t)I2C_OLED_PORT, &io_config, &io_handle));
    esp_lcd_panel_handle_t panel_handle = NULL;
    esp_lcd_panel_dev_config_t panel_config = {
        .bits_per_pixel = 1,
        .reset_gpio_num = -1,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_ssd1306(io_handle, &panel_config, &panel_handle));
    ESP_ERROR_CHECK(esp_lcd_panel_reset(panel_handle));
    ESP_ERROR_CHECK(esp_lcd_panel_init(panel_handle));
    ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(panel_handle, true));
    lvgl_port_cfg_t lvgl_cfg = ESP_LVGL_PORT_INIT_CONFIG();
    lvgl_cfg.task_max_sleep_ms = 50;
    ESP_ERROR_CHECK(lvgl_port_init(&lvgl_cfg));
    const lvgl_port_display_cfg_t disp_cfg = {
        .io_handle = io_handle,
        .panel_handle = panel_handle,
        .buffer_size = 128 * 64,
        .double_buffer = false,
        .hres = 128,
        .vres = 64,
        .monochrome = true,
        .rotation = {
            .swap_xy = false,
            .mirror_x = false,
            .mirror_y = false,
        }};
    lv_disp_t *disp = lvgl_port_add_disp(&disp_cfg);
    lv_disp_set_rotation(disp, LV_DISP_ROT_NONE);
    // v4: registra a proteção acima (com o mutex, pois a task do LVGL já está rodando).
    if (lvgl_port_lock(0))
    {
        disp->driver->wait_cb = lvgl_wait_cb;
        lvgl_port_unlock();
    }
    if (lvgl_port_lock(0))
    {
        ui_init();
        lvgl_port_unlock();
    }
    // v4: o BMP280 é opcional; só registramos se ele respondeu.
    if (bmp280_init() == ESP_OK)
    {
        bmp280_ok = true;
    }
    else
    {
        ESP_LOGW(TAG, "BMP280 (0x%02X) nao respondeu na partida - o sistema segue so com o SMP3011", BMP280_ADDR);
    }

    // Com o sistema sem pressão, tira a média de até 10 leituras e usa esse
    // valor como zero. A pressão mostrada daqui pra frente é a relativa.
    // Tara Automática do SMP3011 na inicialização (10 amostras)
    float soma_offset = 0.0f;
    int amostras_ok = 0;
    for (int tentativa = 0; tentativa < 100 && amostras_ok < 10; tentativa++)
    {
        float pt = 0.0f, tt = 0.0f;
        if (smp3011_read_raw_kpa(&pt, &tt) == ESP_OK)
        {
            soma_offset += pt;
            amostras_ok++;
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    if (amostras_ok > 0)
    {
        smp3011_offset_kpa = soma_offset / amostras_ok;
        ESP_LOGI(TAG, "Tara SMP3011 concluida: %.2f kPa", smp3011_offset_kpa);
        if (amostras_ok < 10)
        {
            ESP_LOGW(TAG, "Tara parcial: %d de 10 amostras", amostras_ok);
        }
    }
    else
    {
        ESP_LOGW(TAG, "Aviso: SMP3011 nao respondeu durante a tara!");
    }

    float p_smp_bruta = 0.0f, temp = 0.0f, p_atm_hpa = 925.0f;
    float ref_kpa = 0.0f;
    int cont_estavel = 0;
    int cont_sem_pressao = 0;
    int cont_bmp_erro = 0; // v4: conta falhas seguidas do BMP280 (para limitar o log e as tentativas de religar)
    int cont_smp_erro = 0; // v4: idem para o SMP3011
    if (lvgl_port_lock(0))
    {
        lv_label_set_text(lbl_status, "Aguarde...");
        lvgl_port_unlock();
    }

    // Laço principal (a cada ~150 ms): lê os sensores, calcula a pressão relativa,
    // atualiza a página web e o display, e dispara o WhatsApp se a leitura estiver estável.
    while (1)
    {
        esp_err_t err_smp = smp3011_read_raw_kpa(&p_smp_bruta, &temp);
        esp_err_t err_bmp = bmp280_read_hpa(&p_atm_hpa);
        // v4: BMP280 OPCIONAL. Se falhar, só registra e tenta religar de tempos em tempos; a medição de pressão
        // (SMP3011) continua normalmente. O log diz qual sensor falhou, o erro e os pinos usados.
        if (err_bmp == ESP_OK)
        {
            if (!bmp280_ok)
                ESP_LOGI(TAG, "BMP280 (0x%02X) respondendo", BMP280_ADDR);
            bmp280_ok = true;
            cont_bmp_erro = 0;
        }
        else
        {
            bmp280_ok = false;
            if (cont_bmp_erro % 50 == 0) // ~1 aviso a cada 8 s
                ESP_LOGW(TAG, "BMP280 (0x%02X) falhou: %s (I2C1 SDA=GPIO%d SCL=GPIO%d) - seguindo so com o SMP3011",
                         BMP280_ADDR, esp_err_to_name(err_bmp), I2C_SENS_SDA, I2C_SENS_SCL);
            if (cont_bmp_erro % 20 == 0) // tenta religar a cada ~3 s
                bmp280_init();
            cont_bmp_erro++;
        }

        // Sensor ainda medindo: espera e tenta de novo, sem tratar como erro.
        if (err_smp == ESP_ERR_NOT_FINISHED)
        {
            vTaskDelay(pdMS_TO_TICKS(150));
            continue;
        }
        // v4: falha do SMP3011 (sensor de pressão): mostra "Erro SMP3011!" no display e tenta de novo.
        if (err_smp != ESP_OK)
        {
            if (cont_smp_erro % 10 == 0)
                ESP_LOGW(TAG, "SMP3011 (0x%02X) falhou: %s (I2C1 SDA=GPIO%d SCL=GPIO%d)",
                         SMP3011_ADDR, esp_err_to_name(err_smp), I2C_SENS_SDA, I2C_SENS_SCL);
            cont_smp_erro++;
            if (lvgl_port_lock(0))
            {
                trocar_tela_se_necessario(scr_normal);
                lv_label_set_text(lbl_status, "Erro SMP3011!");
                lvgl_port_unlock();
            }
            vTaskDelay(pdMS_TO_TICKS(250));
            continue;
        }
        cont_smp_erro = 0;

        // Pressão relativa = leitura menos a tara (nunca negativa). PSI = kPa × 0,145038.
        float p_rel_kpa = p_smp_bruta - smp3011_offset_kpa;
        if (p_rel_kpa < 0.0f)
            p_rel_kpa = 0.0f;
        float p_psi = p_rel_kpa * 0.145038f;

        // Atualiza os valores para o servidor Web em tempo real
        g_pressao_atual_kpa = p_rel_kpa;
        g_pressao_atual_psi = p_psi;

        // Se a pressão voltar a praticamente zero, libera um novo envio de laudo.
        if (p_rel_kpa < PRESSAO_REARME_KPA)
        {
            cont_sem_pressao++;
            cont_estavel = 0;
            if (cont_sem_pressao >= 3 && !whatsapp_enviando)
            {
                whatsapp_enviado = false;
                whatsapp_tentativa_feita = false;
                whatsapp_falha = false;
            }
        }
        else
        {
            cont_sem_pressao = 0;
        }

        // Abaixo do gatilho, a contagem de estabilidade recomeça.
        if (p_rel_kpa < PRESSAO_GATILHO)
        {
            cont_estavel = 0;
        }

        // Quando a pressão fica estável (3 leituras seguidas) e há Wi-Fi,
        // cria a task que envia o laudo uma única vez.
        if (!whatsapp_enviado && !whatsapp_tentativa_feita && !whatsapp_enviando && p_rel_kpa >= PRESSAO_GATILHO)
        {
            // A primeira amostra vira referência; as seguintes só contam se variarem no máximo 1,5 kPa.
            if (cont_estavel == 0 || fabsf(p_rel_kpa - ref_kpa) <= DELTA_MAX_KPA)
            {
                if (cont_estavel == 0)
                    ref_kpa = p_rel_kpa;
                cont_estavel++;
            }
            else
            {
                cont_estavel = 0;
            }
            EventBits_t bits = xEventGroupGetBits(s_wifi_event_group);
            if (cont_estavel >= AMOSTRAS_ESTAB && (bits & WIFI_CONNECTED_BIT))
            {
                whatsapp_enviando = true;
                whatsapp_tentativa_feita = true;
                whatsapp_falha = false;
                laudo_t *dados = malloc(sizeof(laudo_t));
                if (dados)
                {
                    dados->kpa = p_rel_kpa;
                    dados->psi = p_psi;
                    dados->temp = temp;
                    if (xTaskCreate(whatsapp_task, "whatsapp_task", 8192, dados, 5, NULL) != pdPASS)
                    {
                        free(dados);
                        whatsapp_enviando = false;
                        whatsapp_falha = true;
                        ESP_LOGE(TAG, "Nao foi possivel criar task WhatsApp");
                    }
                }
                else
                {
                    whatsapp_enviando = false;
                    whatsapp_falha = true;
                    ESP_LOGE(TAG, "Falha ao alocar memoria para laudo");
                }
            }
        }

        // Atualiza o OLED: tela de alerta se estiver fora do alvo, senão a tela normal.
        int status_pressao = verificar_status_pressao(p_rel_kpa);

        // Toma o mutex do LVGL (0 = espera até conseguir) antes de alterar qualquer texto da tela.
        if (lvgl_port_lock(0))
        {
            char texto_valor[32];
            // Alerta só aparece acima de 0,3 kPa e fora da faixa (pressão ideal ± margem da página web).
            if (p_rel_kpa >= PRESSAO_ALERTA_GATILHO && status_pressao != 0)
            {
                trocar_tela_se_necessario(scr_alerta);
                lv_label_set_text(lbl_alerta_tipo, (status_pressao < 0) ? "PRESSAO BAIXA" : "PRESSAO ALTA");
                snprintf(texto_valor, sizeof(texto_valor), "%.2f kPa", p_rel_kpa);
                lv_label_set_text(lbl_alerta_val, texto_valor);
            }
            else
            {
                trocar_tela_se_necessario(scr_normal);
                snprintf(texto_valor, sizeof(texto_valor), "%.2f kPa", p_rel_kpa);
                lv_label_set_text(lbl_kpa, texto_valor);
                snprintf(texto_valor, sizeof(texto_valor), "%.2f PSI", p_psi);
                lv_label_set_text(lbl_psi, texto_valor);
                snprintf(texto_valor, sizeof(texto_valor), "Temp: %.1f C", temp);
                lv_label_set_text(lbl_temp, texto_valor);
                // v4: sem BMP280 mostra o placeholder em vez de um valor desatualizado.
                if (bmp280_ok)
                    snprintf(texto_valor, sizeof(texto_valor), "Atm: %.0f hPa", p_atm_hpa);
                else
                    snprintf(texto_valor, sizeof(texto_valor), "Atm: ---- hPa");
                lv_label_set_text(lbl_atm, texto_valor);
                EventBits_t bits = xEventGroupGetBits(s_wifi_event_group);
                // Status no display, nesta ordem: enviado, enviando, falha, sem Wi-Fi, pronto ou OK.
                if (whatsapp_enviado)
                {
                    lv_label_set_text(lbl_status, "Laudo Enviado!");
                }
                else if (whatsapp_enviando)
                {
                    lv_label_set_text(lbl_status, "Enviando...");
                }
                else if (whatsapp_falha)
                {
                    lv_label_set_text(lbl_status, "Falha WhatsApp!");
                }
                else if (!(bits & WIFI_CONNECTED_BIT))
                {
                    lv_label_set_text(lbl_status, "Sem Wi-Fi");
                }
                else if (p_rel_kpa < PRESSAO_GATILHO)
                {
                    lv_label_set_text(lbl_status, "Pronto p/ Aferir");
                }
                else
                {
                    lv_label_set_text(lbl_status, "Pressao OK!");
                }
            }
            lvgl_port_unlock();
        }
        vTaskDelay(pdMS_TO_TICKS(150));
    }
}
