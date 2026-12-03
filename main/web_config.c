#include "web_config.h"
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_system.h"
#include "nvs_flash.h"
#include "nvs.h"

static const char *TAG = "WEB_CFG";

/* Faixa aceita na página e no servidor: pressão ideal de 0 a 500 kPa; margem > 0 e no máximo 500 kPa. */
#define PRESSAO_IDEAL_MIN_KPA 0.0f
#define PRESSAO_IDEAL_MAX_KPA 500.0f
#define MARGEM_MIN_KPA        0.1f
#define MARGEM_MAX_KPA        500.0f

/* Valores iniciais (teste com bexiga). São trocados pelos salvos na NVS, se existirem. */
float g_pressao_alvo_kpa = 4.5f;
float g_margem_kpa = 1.5f;
float g_pressao_atual_kpa = 0.0f;
float g_pressao_atual_psi = 0.0f;

/* A pressão é OK se estiver entre (ideal − margem) e (ideal + margem). Fora disso: BAIXA ou ALTA. */
int verificar_status_pressao(float pressao_kpa)
{
    if (pressao_kpa < (g_pressao_alvo_kpa - g_margem_kpa)) return -1; /* BAIXA */
    if (pressao_kpa > (g_pressao_alvo_kpa + g_margem_kpa)) return 1;  /* ALTA */
    return 0; /* OK */
}

static bool faixa_valida(float alvo, float margem)
{
    if (!isfinite(alvo) || !isfinite(margem))
        return false;
    if (alvo < PRESSAO_IDEAL_MIN_KPA || alvo > PRESSAO_IDEAL_MAX_KPA)
        return false;
    if (margem < MARGEM_MIN_KPA || margem > MARGEM_MAX_KPA)
        return false;
    return true;
}

/* Grava a pressão ideal e a margem na memória flash (NVS), para sobreviver a um reinício. */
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

/* Lê da NVS a pressão ideal e a margem. Ignora valores fora da faixa ou inválidos. */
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
    if (err == ESP_OK && sz == sizeof(valor) && isfinite(valor) &&
        valor >= PRESSAO_IDEAL_MIN_KPA && valor <= PRESSAO_IDEAL_MAX_KPA)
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
    if (err == ESP_OK && sz == sizeof(valor) && isfinite(valor) &&
        valor >= MARGEM_MIN_KPA && valor <= MARGEM_MAX_KPA)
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

/* Lê alvo e margem da query (GET) ou do corpo x-www-form-urlencoded (POST). */
static bool parse_alvo_margem(httpd_req_t *req, float *alvo, float *margem)
{
    char buf[96]; /* o corpo real tem ~30 caracteres ("alvo=500&margem=500") */

    if (req->method == HTTP_GET)
    {
        if (httpd_req_get_url_query_str(req, buf, sizeof(buf)) != ESP_OK)
            return false;
    }
    else
    {
        int total = req->content_len;
        if (total <= 0 || total >= (int)sizeof(buf))
            return false;
        int lido = 0;
        while (lido < total) /* o corpo pode chegar em pedaços */
        {
            int r = httpd_req_recv(req, buf + lido, total - lido);
            if (r <= 0)
                return false;
            lido += r;
        }
        buf[lido] = '\0';
    }

    return query_float(buf, "alvo", alvo) && query_float(buf, "margem", margem);
}

/* Salva a pressão ideal. POST devolve JSON (página web); GET redireciona com ?salvo=1 (formulário simples). */
static esp_err_t set_handler(httpd_req_t *req)
{
    float alvo, margem;
    if (!parse_alvo_margem(req, &alvo, &margem) || !faixa_valida(alvo, margem))
    {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST,
                                   "Pressao ideal deve estar entre 0 e 500 kPa e a margem deve ser maior que 0.");
    }

    esp_err_t err = salvar_nvs(alvo, margem);
    if (err != ESP_OK)
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Falha ao salvar configuracao");

    g_pressao_alvo_kpa = alvo;
    g_margem_kpa = margem;
    ESP_LOGI(TAG, "Nova pressao ideal salva: %.2f kPa (+/- %.2f)", alvo, margem);

    if (req->method == HTTP_GET)
    {
        httpd_resp_set_status(req, "303 See Other");
        httpd_resp_set_hdr(req, "Location", "/?salvo=1");
        return httpd_resp_send(req, NULL, 0);
    }

    char resp[96];
    snprintf(resp, sizeof(resp), "{\"ok\":true,\"alvo\":%.2f,\"margem\":%.2f}", alvo, margem);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, resp, HTTPD_RESP_USE_STRLEN);
}


static const char HTML_PAGE[] =
"<!DOCTYPE html><html lang='pt-BR'><head><meta charset='UTF-8'>\n"
"<meta name='viewport' content='width=device-width,initial-scale=1'>\n"
"<title>Aferidor TEX</title><style>\n"
"body{font-family:sans-serif;background:#f0f9ff;color:#1e293b;text-align:center;padding:16px;margin:0}\n"
".card{background:#fff;max-width:380px;margin:14px auto;padding:20px;border-radius:16px;box-shadow:0 4px 12px rgba(0,0,0,.08)}\n"
".val{font-size:40px;font-weight:bold;color:#0284c7;margin:6px 0}\n"
".sub{font-size:18px;color:#64748b;margin-bottom:12px}\n"
".badge{display:inline-block;padding:8px 24px;border-radius:20px;font-weight:bold;font-size:20px;color:#fff}\n"
".OK{background:#10b981}.BAIXA{background:#f59e0b}.ALTA{background:#ef4444}\n"
"label{display:block;font-weight:bold;margin:10px 0 4px;text-align:left}\n"
".hint{font-size:13px;color:#64748b;text-align:left;margin:0 0 8px}\n"
"input{width:85%;padding:10px;margin:0 0 4px;border:1px solid #cbd5e1;border-radius:8px;font-size:16px;text-align:center}\n"
"button{background:#0ea5e9;color:#fff;border:none;padding:12px 28px;border-radius:10px;font-size:16px;font-weight:bold;cursor:pointer;width:92%;margin-top:12px}\n"
".msg{margin-top:12px;padding:10px;border-radius:8px;font-size:14px;display:none}\n"
".msg.ok{display:block;background:#d1fae5;color:#065f46}\n"
".msg.err{display:block;background:#fee2e2;color:#991b1b}\n"
"</style></head><body>\n"
"<div class='card'><h3>Leitura em tempo real</h3>\n"
"<div class='val'><span id='kpa'>--</span> kPa</div>\n"
"<div class='sub'><span id='psi'>--</span> PSI</div>\n"
"<div id='st' class='badge OK'>AGUARDANDO</div>\n"
"<p style='color:#64748b;font-size:14px;margin-top:14px'>\n"
"Pressão ideal: <b id='a'>--</b> kPa <span id='a_psi'></span> ± <b id='m'>--</b> kPa\n"
"</p></div>\n"
"<div class='card'><h3>Definir pressão ideal</h3>\n"
"<p class='hint'>Informe o valor que o pneu deve ter. A faixa aceita é de 0 a 500 kPa. Ex.: 220 kPa para pneu, ou 4,5 kPa no teste com bexiga.</p>\n"
"<form id='frm' action='/set' method='post'>\n"
"<label for='in_a'>Pressão ideal (kPa)</label>\n"
"<input type='number' step='0.1' min='0' max='500' name='alvo' id='in_a' required inputmode='decimal'>\n"
"<p class='hint'>Equivalente: <b id='ideal_psi'>--</b> PSI</p>\n"
"<label for='in_m'>Margem / tolerância (± kPa)</label>\n"
"<input type='number' step='0.1' min='0.1' max='500' name='margem' id='in_m' required inputmode='decimal'>\n"
"<p class='hint'>A leitura é considerada OK entre (ideal − margem) e (ideal + margem).</p>\n"
"<button type='submit'>Salvar</button>\n"
"</form>\n"
"<div id='msg' class='msg'></div>\n"
"</div>\n"
"<script>\n"
"const KPA_PSI=0.145038;\n"
"function mostraMsg(texto, ok){\n"
"  const el=document.getElementById('msg');\n"
"  el.textContent=texto;\n"
"  el.className='msg '+(ok?'ok':'err');\n"
"}\n"
"function atualizaPsi(){\n"
"  const v=parseFloat(document.getElementById('in_a').value);\n"
"  document.getElementById('ideal_psi').textContent=isFinite(v)?(v*KPA_PSI).toFixed(2):'--';\n"
"}\n"
"function validar(){\n"
"  const alvo=parseFloat(document.getElementById('in_a').value);\n"
"  const margem=parseFloat(document.getElementById('in_m').value);\n"
"  if(!isFinite(alvo)||alvo<0||alvo>500){\n"
"    mostraMsg('Informe a pressão ideal entre 0 e 500 kPa.', false);\n"
"    return false;\n"
"  }\n"
"  if(!isFinite(margem)||margem<=0||margem>500){\n"
"    mostraMsg('A margem deve ser maior que 0 e no máximo 500 kPa.', false);\n"
"    return false;\n"
"  }\n"
"  return true;\n"
"}\n"
"document.getElementById('in_a').addEventListener('input', atualizaPsi);\n"
"document.getElementById('frm').addEventListener('submit', function(ev){\n"
"  ev.preventDefault();\n"
"  if(!validar()) return;\n"
"  const alvo=parseFloat(document.getElementById('in_a').value);\n"
"  const margem=parseFloat(document.getElementById('in_m').value);\n"
"  fetch('/set',{\n"
"    method:'POST',\n"
"    headers:{'Content-Type':'application/x-www-form-urlencoded'},\n"
"    body:'alvo='+encodeURIComponent(alvo)+'&margem='+encodeURIComponent(margem)\n"
"  }).then(function(r){\n"
"    if(!r.ok) return r.text().then(function(t){ throw new Error(t||'erro'); });\n"
"    return r.json();\n"
"  }).then(function(d){\n"
"    mostraMsg('Pressão ideal salva: '+Number(d.alvo).toFixed(1)+' kPa ± '+Number(d.margem).toFixed(1)+' kPa. O valor permanece depois de reiniciar o ESP32.', true);\n"
"    document.getElementById('a').innerText=Number(d.alvo).toFixed(1);\n"
"    document.getElementById('m').innerText=Number(d.margem).toFixed(1);\n"
"    document.getElementById('a_psi').innerText='('+ (Number(d.alvo)*KPA_PSI).toFixed(2)+' PSI)';\n"
"  }).catch(function(){\n"
"    mostraMsg('Não foi possível salvar. Confira os valores (0 a 500 kPa, margem maior que 0) e tente de novo.', false);\n"
"  });\n"
"});\n"
"if(new URLSearchParams(location.search).get('salvo')==='1'){\n"
"  mostraMsg('Pressão ideal salva no ESP32.', true);\n"
"}\n"
"let init=false;\n"
"setInterval(function(){\n"
"  fetch('/status').then(function(r){return r.json();}).then(function(d){\n"
"    document.getElementById('kpa').innerText=d.kpa.toFixed(2);\n"
"    document.getElementById('psi').innerText=d.psi.toFixed(2);\n"
"    document.getElementById('a').innerText=d.alvo.toFixed(1);\n"
"    document.getElementById('m').innerText=d.margem.toFixed(1);\n"
"    document.getElementById('a_psi').innerText='('+(d.alvo*KPA_PSI).toFixed(2)+' PSI)';\n"
"    let b=document.getElementById('st');b.innerText=d.status;b.className='badge '+d.status;\n"
"    if(!init){\n"
"      document.getElementById('in_a').value=d.alvo;\n"
"      document.getElementById('in_m').value=d.margem;\n"
"      atualizaPsi();\n"
"      init=true;\n"
"    }\n"
"  }).catch(function(){});\n"
"},600);\n"
"</script></body></html>";

static esp_err_t root_get_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, HTML_PAGE, HTTPD_RESP_USE_STRLEN);
}

/* Inicia o servidor na porta 80, carrega a pressão ideal da NVS e registra /, /status e /set.
 * IMPORTANTE: nada aqui aborta o programa. Se o servidor falhar, só registra o erro no log e
 * retorna, para o resto do firmware (sensores, OLED, WhatsApp) continuar funcionando. */
void web_config_init(void)
{
    carregar_nvs();
    ESP_LOGI(TAG, "Pressao ideal em uso: %.2f kPa (+/- %.2f) | heap livre: %u bytes",
             g_pressao_alvo_kpa, g_margem_kpa, (unsigned)esp_get_free_heap_size());

    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.stack_size = 6144;       /* padrão é 4096; folga para snprintf com float e o corpo do POST */
    config.max_uri_handlers = 8;    /* usamos 4 rotas: /, /status, POST /set e GET /set */
    config.lru_purge_enable = true; /* se faltar socket, descarta a conexão mais antiga em vez de recusar */
    httpd_handle_t server = NULL;
    esp_err_t err = httpd_start(&server, &config);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Falha ao iniciar servidor Web: %s (o resto do sistema continua)", esp_err_to_name(err));
        return;
    }

    httpd_uri_t uri_root = {.uri = "/", .method = HTTP_GET, .handler = root_get_handler};
    httpd_uri_t uri_status = {.uri = "/status", .method = HTTP_GET, .handler = status_get_handler};
    httpd_uri_t uri_set_post = {.uri = "/set", .method = HTTP_POST, .handler = set_handler};
    httpd_uri_t uri_set_get = {.uri = "/set", .method = HTTP_GET, .handler = set_handler};
    /* Cada rota é registrada separadamente: se uma falhar, as outras continuam no ar. */
    const httpd_uri_t *rotas[] = {&uri_root, &uri_status, &uri_set_post, &uri_set_get};
    for (size_t i = 0; i < sizeof(rotas) / sizeof(rotas[0]); i++)
    {
        err = httpd_register_uri_handler(server, rotas[i]);
        if (err != ESP_OK)
            ESP_LOGE(TAG, "Falha ao registrar rota %s: %s", rotas[i]->uri, esp_err_to_name(err));
    }
    ESP_LOGI(TAG, "Servidor Web iniciado na porta 80! | heap livre: %u bytes", (unsigned)esp_get_free_heap_size());
}
