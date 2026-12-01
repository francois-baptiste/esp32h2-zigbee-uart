/*
 * UART link to the Heltec WiFi LoRa 32 V3 (OpenFrisquetVisio).
 * Line-oriented JSON, one object per line, terminated by '\n'.
 */
#pragma once

#include <stdint.h>
#include "esp_err.h"

/* Callback invoked (from the UART RX task) for each complete received line. */
typedef void (*uart_link_line_cb_t)(const char *line);

esp_err_t uart_link_init(uart_link_line_cb_t on_line);

/* Write one raw line ('\n' is appended). Thread-safe. */
void uart_link_send_line(const char *line);

/*
 * Emit a temperature measurement.
 * raw_centi: ZCL MeasuredValue (int16, 0.01 degC).
 * src_short / src_ep are only printed when CONFIG_APP_JSON_INCLUDE_SOURCE=y.
 */
void uart_link_send_temperature(int16_t raw_centi, uint16_t src_short, uint8_t src_ep);
