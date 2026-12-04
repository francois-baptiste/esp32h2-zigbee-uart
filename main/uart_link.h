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

/* Write one raw line ('\n' is appended; lines are capped at 254 chars so
 * that a 255-byte receive buffer on the Heltec always fits). Thread-safe. */
void uart_link_send_line(const char *line);
