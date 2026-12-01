#include "uart_link.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "driver/uart.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#define LINK_UART        ((uart_port_t)CONFIG_APP_UART_PORT)
#define LINK_BUF_SIZE    1024
#define LINK_LINE_MAX    128

static const char *TAG = "uart_link";
static uart_link_line_cb_t s_on_line;

void uart_link_send_line(const char *line)
{
    /* uart_write_bytes() serialises concurrent writers internally. */
    uart_write_bytes(LINK_UART, line, strlen(line));
    uart_write_bytes(LINK_UART, "\n", 1);
    ESP_LOGI(TAG, "TX %s", line);
}

/* Format a centi-degree value as a decimal number without float printf:
 * 2050 -> "20.5", 2000 -> "20.0", -55 -> "-0.55", 2134 -> "21.34". */
static void format_centi(int16_t v, char *out, size_t len)
{
    int32_t a = v;
    const char *sign = "";
    if (a < 0) {
        sign = "-";
        a = -a;
    }
    int32_t ip = a / 100, fp = a % 100;
    if (fp % 10 == 0) {
        snprintf(out, len, "%s%ld.%ld", sign, (long)ip, (long)(fp / 10));
    } else {
        snprintf(out, len, "%s%ld.%02ld", sign, (long)ip, (long)fp);
    }
}

void uart_link_send_temperature(int16_t raw_centi, uint16_t src_short, uint8_t src_ep)
{
    char num[16];
    char line[LINK_LINE_MAX];
    format_centi(raw_centi, num, sizeof(num));
#if CONFIG_APP_JSON_INCLUDE_SOURCE
    snprintf(line, sizeof(line), "{\"temp\":%s,\"unit\":\"C\",\"src\":\"0x%04X\",\"ep\":%u}",
             num, src_short, src_ep);
#else
    (void)src_short;
    (void)src_ep;
    snprintf(line, sizeof(line), "{\"temp\":%s,\"unit\":\"C\"}", num);
#endif
    uart_link_send_line(line);
}

static void uart_rx_task(void *arg)
{
    char line[LINK_LINE_MAX];
    size_t n = 0;
    bool overflow = false;
    uint8_t c;

    for (;;) {
        if (uart_read_bytes(LINK_UART, &c, 1, portMAX_DELAY) != 1) {
            continue;
        }
        if (c == '\r') {
            continue;
        }
        if (c == '\n') {
            if (!overflow && n > 0) {
                line[n] = '\0';
                ESP_LOGI(TAG, "RX %s", line);
                if (s_on_line) {
                    s_on_line(line);
                }
            }
            n = 0;
            overflow = false;
            continue;
        }
        if (n < sizeof(line) - 1) {
            line[n++] = (char)c;
        } else {
            overflow = true; /* drop the whole over-long line */
        }
    }
}

esp_err_t uart_link_init(uart_link_line_cb_t on_line)
{
    const uart_config_t cfg = {
        .baud_rate = CONFIG_APP_UART_BAUDRATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    s_on_line = on_line;
    esp_err_t err = uart_driver_install(LINK_UART, LINK_BUF_SIZE, LINK_BUF_SIZE, 0, NULL, 0);
    if (err != ESP_OK) {
        return err;
    }
    err = uart_param_config(LINK_UART, &cfg);
    if (err != ESP_OK) {
        return err;
    }
    err = uart_set_pin(LINK_UART, CONFIG_APP_UART_TX_GPIO, CONFIG_APP_UART_RX_GPIO,
                       UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err != ESP_OK) {
        return err;
    }
    ESP_LOGI(TAG, "UART%d ready: TX=GPIO%d RX=GPIO%d %d 8N1", CONFIG_APP_UART_PORT,
             CONFIG_APP_UART_TX_GPIO, CONFIG_APP_UART_RX_GPIO, CONFIG_APP_UART_BAUDRATE);

    if (xTaskCreate(uart_rx_task, "uart_rx", 3072, NULL, 5, NULL) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}
