#include "web_config.h"
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include "esp_http_server.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "nvs.h"

static const char *TAG = "WEB_CFG";

// Inicia calibrado para teste com bexiga (Alvo: 4.5 kPa +/- 1.5 kPa)
float g_pressao_alvo_kpa = 4.5f;
float g_margem_kpa = 1.5f;
float g_pressao_atual_kpa = 0.0f;
float g_pressao_atual_psi = 0.0f;

int verificar_status_pressao(float pressao_kpa)
{
    if (pressao_kpa < (g_pressao_alvo_kpa - g_margem_kpa)) return -1; // BAIXA
    if (pressao_kpa > (g_pressao_alvo_kpa + g_margem_kpa)) return 1;  // ALTA
    return 0; // OK
}

static esp_err_t salvar_nvs(float alvo, float margem)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open("aferidor", NVS_READWRITE, &h);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Falha ao abrir NVS para escrita: %s", esp_err_to_name(err));
        return err;
    }

    err = nvs_set_blob(h, "alvo", &alvo, sizeof(alvo));
    if (err == ESP_OK)
        err = nvs_set_blob(h, "margem", &margem, sizeof(margem));
    if (err == ESP_OK)
        err = nvs_commit(h);
    nvs_close(h);
    if (err != ESP_OK)
        ESP_LOGE(TAG, "Falha ao salvar configuracao na NVS: %s", esp_err_to_name(err));
    return err;
}

static void carregar_nvs(void)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open("aferidor", NVS_READONLY, &h);
    if (err == ESP_ERR_NVS_NOT_FOUND)
        return;
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Falha ao abrir NVS para leitura: %s", esp_err_to_name(err));
        return;
    }

    float valor;
    size_t sz = sizeof(valor);
    err = nvs_get_blob(h, "alvo", &valor, &sz);
    if (err == ESP_OK && sz == sizeof(valor) && isfinite(valor))
        g_pressao_alvo_kpa = valor;
    else if (err != ESP_ERR_NVS_NOT_FOUND)
    {
        if (err == ESP_OK)
            ESP_LOGW(TAG, "Alvo salvo invalido");
        else
            ESP_LOGW(TAG, "Falha ao carregar alvo: %s", esp_err_to_name(err));
    }

    sz = sizeof(valor);
    err = nvs_get_blob(h, "margem", &valor, &sz);
    if (err == ESP_OK && sz == sizeof(valor) && isfinite(valor))
        g_margem_kpa = valor;
    else if (err != ESP_ERR_NVS_NOT_FOUND)
    {
        if (err == ESP_OK)
            ESP_LOGW(TAG, "Margem salva invalida");
        else
            ESP_LOGW(TAG, "Falha ao carregar margem: %s", esp_err_to_name(err));
    }
    nvs_close(h);
}

static esp_err_t status_get_handler(httpd_req_t *req)
{
    char resp[192];
    int st = verificar_status_pressao(g_pressao_atual_kpa);
    const char *txt = (st < 0) ? "BAIXA" : (st > 0 ? "ALTA" : "OK");
    snprintf(resp, sizeof(resp),
             "{\"kpa\":%.2f,\"psi\":%.2f,\"alvo\":%.2f,\"margem\":%.2f,\"status\":\"%s\"}",
             g_pressao_atual_kpa, g_pressao_atual_psi, g_pressao_alvo_kpa, g_margem_kpa, txt);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, resp, HTTPD_RESP_USE_STRLEN);
}

static bool query_float(const char *query, const char *key, float *value)
{
    char param[24];
    if (httpd_query_key_value(query, key, param, sizeof(param)) != ESP_OK)
        return false;

    char *end;
    float parsed = strtof(param, &end);
    if (end == param || *end != '\0' || !isfinite(parsed))
        return false;

    *value = parsed;
    return true;
}

static esp_err_t set_get_handler(httpd_req_t *req)
{
    char query[100];
    float alvo, margem;
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK ||
        !query_float(query, "alvo", &alvo) ||
        !query_float(query, "margem", &margem))
    {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Parametros alvo/margem invalidos");
    }

    esp_err_t err = salvar_nvs(alvo, margem);
    if (err != ESP_OK)
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Falha ao salvar configuracao");

    g_pressao_alvo_kpa = alvo;
    g_margem_kpa = margem;
    ESP_LOGI(TAG, "Novo alvo salvo: %.2f kPa (+/- %.2f)", alvo, margem);
    httpd_resp_set_status(req, "303 See Other");
    httpd_resp_set_hdr(req, "Location", "/");
    return httpd_resp_send(req, NULL, 0);
}

static const char HTML_PAGE[] =
"<!DOCTYPE html><html lang='pt-BR'><head><meta charset='UTF-8'>"
"<meta name='viewport' content='width=device-width,initial-scale=1'>"
"<title>Aferidor TEX</title><style>"
"body{font-family:sans-serif;background:#f0f9ff;color:#1e293b;text-align:center;padding:16px;margin:0}"
".card{background:#fff;max-width:380px;margin:14px auto;padding:20px;border-radius:16px;box-shadow:0 4px 12px rgba(0,0,0,.08)}"
".val{font-size:40px;font-weight:bold;color:#0284c7;margin:6px 0}"
".sub{font-size:18px;color:#64748b;margin-bottom:12px}"
".badge{display:inline-block;padding:8px 24px;border-radius:20px;font-weight:bold;font-size:20px;color:#fff}"
".OK{background:#10b981}.BAIXA{background:#f59e0b}.ALTA{background:#ef4444}"
"input{width:85%;padding:10px;margin:6px 0 14px;border:1px solid #cbd5e1;border-radius:8px;font-size:16px;text-align:center}"
"button{background:#0ea5e9;color:#fff;border:none;padding:12px 28px;border-radius:10px;font-size:16px;font-weight:bold;cursor:pointer;width:92%}"
"</style></head><body>"
"<div class='card'><h3>Leitura em Tempo Real</h3>"
"<div class='val'><span id='kpa'>--</span> kPa</div>"
"<div class='sub'><span id='psi'>--</span> PSI</div>"
"<div id='st' class='badge OK'>AGUARDANDO</div>"
"<p style='color:#64748b;font-size:14px;margin-top:14px'>Alvo: <b id='a'>--</b> ± <b id='m'>--</b> kPa</p></div>"
"<div class='card'><h3>Definir Pressão Ideal</h3>"
"<form action='/set' method='get'>"
"<label>Pressão Alvo (kPa):</label><br><input type='number' step='0.1' name='alvo' id='in_a' required><br>"
"<label>Tolerância (± kPa):</label><br><input type='number' step='0.1' name='margem' id='in_m' required><br>"
"<button type='submit'>Salvar no ESP32</button></form></div>"
"<script>"
"let init=false;"
"setInterval(()=>fetch('/status').then(r=>r.json()).then(d=>{"
"document.getElementById('kpa').innerText=d.kpa.toFixed(2);"
"document.getElementById('psi').innerText=d.psi.toFixed(2);"
"document.getElementById('a').innerText=d.alvo.toFixed(1);"
"document.getElementById('m').innerText=d.margem.toFixed(1);"
"let b=document.getElementById('st');b.innerText=d.status;b.className='badge '+d.status;"
"if(!init){document.getElementById('in_a').value=d.alvo;document.getElementById('in_m').value=d.margem;init=true;}"
"}),600);"
"</script></body></html>";

static esp_err_t root_get_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, HTML_PAGE, HTTPD_RESP_USE_STRLEN);
}

void web_config_init(void)
{
    carregar_nvs();
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    httpd_handle_t server = NULL;
    esp_err_t err = httpd_start(&server, &config);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Falha ao iniciar servidor Web: %s", esp_err_to_name(err));
        return;
    }

    httpd_uri_t uri_root = {.uri = "/", .method = HTTP_GET, .handler = root_get_handler};
    httpd_uri_t uri_status = {.uri = "/status", .method = HTTP_GET, .handler = status_get_handler};
    httpd_uri_t uri_set = {.uri = "/set", .method = HTTP_GET, .handler = set_get_handler};
    err = httpd_register_uri_handler(server, &uri_root);
    if (err == ESP_OK)
        err = httpd_register_uri_handler(server, &uri_status);
    if (err == ESP_OK)
        err = httpd_register_uri_handler(server, &uri_set);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Falha ao registrar rota Web: %s", esp_err_to_name(err));
        httpd_stop(server);
        return;
    }
    ESP_LOGI(TAG, "Servidor Web iniciado na porta 80!");
}
