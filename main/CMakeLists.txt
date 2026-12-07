# PATCH_C3_FULL_DEPS_V2
# Полный список зависимостей для main.c датчика
# Сгенерировано автоматически на основе анализа #include

idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES
        nvs_flash
        esp_wifi
        esp_event
        esp_netif
        esp_hw_support
        esp_driver_i2c
        esp_driver_gpio
        esp_adc
        freertos
        log
)