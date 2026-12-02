idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES driver esp_lcd esp_http_client esp_wifi esp_event nvs_flash mbedtls
)