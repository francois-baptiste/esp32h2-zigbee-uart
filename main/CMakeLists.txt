idf_component_register(
    SRCS "app_main.c" "uart_link.c" "dev_table.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES esp_driver_uart esp_driver_gpio esp_driver_usb_serial_jtag nvs_flash
)
