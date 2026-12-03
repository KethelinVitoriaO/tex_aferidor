idf_component_register(
    SRCS "main_web_teste.c" "web_config.c"
    INCLUDE_DIRS "."
    REQUIRES driver esp_lcd esp_http_client esp_http_server esp_wifi esp_event nvs_flash mbedtls
)
