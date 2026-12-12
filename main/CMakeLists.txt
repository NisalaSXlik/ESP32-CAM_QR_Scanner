idf_component_register(
    SRCS "main-direct.c"
    INCLUDE_DIRS "."
    REQUIRES
        esp_driver_i2c
        esp32-camera
        esp_wifi
        esp_event
        esp_netif
        esp_http_server
        nvs_flash
        esp_jpeg
        quirc
)