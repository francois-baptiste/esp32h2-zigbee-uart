idf_component_register(
    SRCS "app_main.c" "uart_link.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES esp_driver_uart esp_driver_gpio nvs_flash
)
