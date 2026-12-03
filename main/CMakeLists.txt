# v4: compila o APLICATIVO COMPLETO (sensores + OLED + WhatsApp + pagina web).
# (A configuracao antiga, so com o teste da pagina web, esta em CMakeLists_TESTE_WEB.txt.)
idf_component_register(
    SRCS "main.c" "web_config.c"
    INCLUDE_DIRS "."
    REQUIRES driver esp_lcd esp_http_client esp_http_server esp_wifi esp_event nvs_flash mbedtls
)
