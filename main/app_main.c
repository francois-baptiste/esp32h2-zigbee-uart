/*
 * ESP32-H2 SuperMini — Zigbee temperature receiver -> UART JSON bridge
 *
 * - Zigbee 3.0 role (menuconfig / sdkconfig.defaults*):
 *     * Coordinator (default): forms and manages its own standalone network
 *       with a random network key, permit-join at boot / UART / BOOT button;
 *     * Router: joins an existing network (sdkconfig.defaults.router);
 *     * End Device: CONFIG_ZB_ZED (sdkconfig.defaults.zed).
 * - Endpoint 1 exposes Temperature Measurement (0x0402):
 *     * client role : receives attribute reports from bound sensors;
 *     * server role : mirrors the last received value (readable/reportable).
 * - Optionally auto-discovers 0x0402 sensors (Match_Desc), binds them to
 *   our endpoint and configures their reporting.
 * - Every received MeasuredValue is written to UART1 as one JSON line:
 *       {"temp":20.5,"unit":"C"}\n
 */

#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "driver/gpio.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_zigbee_core.h"
#include "esp_zigbee_secur.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "sdkconfig.h"

#include "uart_link.h"

#if !defined(CONFIG_ZB_ENABLED)
#error "Zigbee must be enabled (CONFIG_ZB_ENABLED), see sdkconfig.defaults"
#endif

static const char *TAG = "h2_zb_uart";

#define APP_ENDPOINT          1
#define TEMP_CLUSTER          ESP_ZB_ZCL_CLUSTER_ID_TEMP_MEASUREMENT /* 0x0402 */
#define TEMP_ATTR_MEASURED    ESP_ZB_ZCL_ATTR_TEMP_MEASUREMENT_VALUE_ID
#define TEMP_INVALID          ((int16_t)0x8000)

#if CONFIG_ZB_ZED
#define APP_ROLE_STR          "end_device"
#define APP_IS_COORDINATOR    0
#elif CONFIG_APP_ZB_ROLE_COORDINATOR
#define APP_ROLE_STR          "coordinator"
#define APP_IS_COORDINATOR    1
#else
#define APP_ROLE_STR          "router"
#define APP_IS_COORDINATOR    0
#endif

#ifdef CONFIG_APP_PERMIT_JOIN_SECONDS
#define APP_PJ_DEFAULT_S CONFIG_APP_PERMIT_JOIN_SECONDS
#else
#define APP_PJ_DEFAULT_S 180
#endif

#if CONFIG_APP_ZB_CHANNEL
#define APP_CHANNEL_MASK      (1UL << CONFIG_APP_ZB_CHANNEL)
#else
#define APP_CHANNEL_MASK      ESP_ZB_TRANSCEIVER_ALL_CHANNELS_MASK
#endif

#define MANUFACTURER_NAME     "\x03" "DIY"
#define MODEL_IDENTIFIER      "\x0C" "H2-TEMP-UART"

/* Pack / unpack a (short address, endpoint) pair into a callback user_ctx. */
#define CTX_PACK(addr, ep)    ((void *)(uintptr_t)(((uint32_t)(addr) << 8) | (uint8_t)(ep)))
#define CTX_ADDR(ctx)         ((uint16_t)(((uintptr_t)(ctx)) >> 8))
#define CTX_EP(ctx)           ((uint8_t)(((uintptr_t)(ctx)) & 0xFF))

/* ------------------------------------------------------------------------ */
/* Temperature handling                                                     */
/* ------------------------------------------------------------------------ */

static void handle_temperature(int16_t raw, uint16_t src_short, uint8_t src_ep)
{
    if (raw == TEMP_INVALID) {
        ESP_LOGW(TAG, "0x%04x/%u reported an invalid temperature", src_short, src_ep);
        return;
    }
    ESP_LOGI(TAG, "Temperature from 0x%04x/%u: %d.%02d C", src_short, src_ep, raw / 100,
             (raw < 0 ? -raw : raw) % 100);

    /* Mirror into our own server attribute. */
    esp_zb_zcl_set_attribute_val(APP_ENDPOINT, TEMP_CLUSTER, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
                                 TEMP_ATTR_MEASURED, &raw, false);

    uart_link_send_temperature(raw, src_short, src_ep);
}

static bool attr_is_temperature(uint16_t cluster, const esp_zb_zcl_attribute_t *attr)
{
    return cluster == TEMP_CLUSTER && attr->id == TEMP_ATTR_MEASURED &&
           attr->data.type == ESP_ZB_ZCL_ATTR_TYPE_S16 && attr->data.value != NULL;
}

static esp_err_t zb_action_handler(esp_zb_core_action_callback_id_t callback_id, const void *message)
{
    switch (callback_id) {
    case ESP_ZB_CORE_REPORT_ATTR_CB_ID: {
        const esp_zb_zcl_report_attr_message_t *msg = message;
        if (msg && msg->status == ESP_ZB_ZCL_STATUS_SUCCESS &&
            attr_is_temperature(msg->cluster, &msg->attribute)) {
            handle_temperature(*(const int16_t *)msg->attribute.data.value,
                               msg->src_address.u.short_addr, msg->src_endpoint);
        }
        break;
    }
    case ESP_ZB_CORE_CMD_READ_ATTR_RESP_CB_ID: {
        const esp_zb_zcl_cmd_read_attr_resp_message_t *msg = message;
        if (!msg || msg->info.status != ESP_ZB_ZCL_STATUS_SUCCESS) {
            break;
        }
        for (esp_zb_zcl_read_attr_resp_variable_t *v = msg->variables; v; v = v->next) {
            if (v->status == ESP_ZB_ZCL_STATUS_SUCCESS &&
                attr_is_temperature(msg->info.cluster, &v->attribute)) {
                handle_temperature(*(const int16_t *)v->attribute.data.value,
                                   msg->info.src_address.u.short_addr, msg->info.src_endpoint);
            }
        }
        break;
    }
    case ESP_ZB_CORE_CMD_REPORT_CONFIG_RESP_CB_ID: {
        const esp_zb_zcl_cmd_config_report_resp_message_t *msg = message;
        ESP_LOGI(TAG, "Configure-reporting response from 0x%04x: status 0x%02x",
                 msg->info.src_address.u.short_addr, msg->info.status);
        break;
    }
    default:
        ESP_LOGD(TAG, "Unhandled Zigbee action 0x%x", callback_id);
        break;
    }
    return ESP_OK;
}

/* ------------------------------------------------------------------------ */
/* Sensor discovery + binding (Match_Desc -> IEEE_addr -> Bind -> Reporting) */
/* ------------------------------------------------------------------------ */

#if CONFIG_APP_AUTO_BIND

static void configure_reporting_and_read(uint16_t addr, uint8_t ep)
{
    static int16_t change = CONFIG_APP_REPORT_CHANGE;

    esp_zb_zcl_config_report_record_t rec = {
        .direction = ESP_ZB_ZCL_REPORT_DIRECTION_SEND,
        .attributeID = TEMP_ATTR_MEASURED,
        .attrType = ESP_ZB_ZCL_ATTR_TYPE_S16,
        .min_interval = CONFIG_APP_REPORT_MIN_INTERVAL,
        .max_interval = CONFIG_APP_REPORT_MAX_INTERVAL,
        .reportable_change = &change,
    };
    esp_zb_zcl_config_report_cmd_t rep = {
        .zcl_basic_cmd = {
            .dst_addr_u.addr_short = addr,
            .dst_endpoint = ep,
            .src_endpoint = APP_ENDPOINT,
        },
        .address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT,
        .clusterID = TEMP_CLUSTER,
        .direction = ESP_ZB_ZCL_CMD_DIRECTION_TO_SRV,
        .record_number = 1,
        .record_field = &rec,
    };
    esp_zb_zcl_config_report_cmd_req(&rep);

    uint16_t attr = TEMP_ATTR_MEASURED;
    esp_zb_zcl_read_attr_cmd_t rd = {
        .zcl_basic_cmd = {
            .dst_addr_u.addr_short = addr,
            .dst_endpoint = ep,
            .src_endpoint = APP_ENDPOINT,
        },
        .address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT,
        .clusterID = TEMP_CLUSTER,
        .direction = ESP_ZB_ZCL_CMD_DIRECTION_TO_SRV,
        .attr_number = 1,
        .attr_field = &attr,
    };
    esp_zb_zcl_read_attr_cmd_req(&rd);
}

static void bind_cb(esp_zb_zdp_status_t status, void *ctx)
{
    uint16_t addr = CTX_ADDR(ctx);
    uint8_t ep = CTX_EP(ctx);
    if (status != ESP_ZB_ZDP_STATUS_SUCCESS) {
        ESP_LOGW(TAG, "Bind 0x%04x/%u -> us failed (ZDP 0x%02x)", addr, ep, status);
        return;
    }
    ESP_LOGI(TAG, "Bound sensor 0x%04x/%u (0x0402) to endpoint %u", addr, ep, APP_ENDPOINT);
    configure_reporting_and_read(addr, ep);
}

static void ieee_cb(esp_zb_zdp_status_t status, esp_zb_zdo_ieee_addr_rsp_t *rsp, void *ctx)
{
    uint16_t addr = CTX_ADDR(ctx);
    uint8_t ep = CTX_EP(ctx);
    if (status != ESP_ZB_ZDP_STATUS_SUCCESS || !rsp) {
        ESP_LOGW(TAG, "IEEE_addr_req to 0x%04x failed (ZDP 0x%02x)", addr, status);
        return;
    }

    esp_zb_zdo_bind_req_param_t req = {0};
    memcpy(req.src_address, rsp->ieee_addr, sizeof(esp_zb_ieee_addr_t));
    req.src_endp = ep;
    req.cluster_id = TEMP_CLUSTER;
    req.dst_addr_mode = ESP_ZB_ZDO_BIND_DST_ADDR_MODE_64_BIT_EXTENDED;
    esp_zb_get_long_address(req.dst_address_u.addr_long);
    req.dst_endp = APP_ENDPOINT;
    req.req_dst_addr = addr; /* the bind table lives on the sensor */
    esp_zb_zdo_device_bind_req(&req, bind_cb, ctx);
}

static void match_cb(esp_zb_zdp_status_t status, uint16_t addr, uint8_t ep, void *ctx)
{
    (void)ctx;
    if (status != ESP_ZB_ZDP_STATUS_SUCCESS || addr == esp_zb_get_short_address()) {
        return;
    }
    ESP_LOGI(TAG, "Found 0x0402 server at 0x%04x/%u, binding...", addr, ep);
    esp_zb_zdo_ieee_addr_req_param_t req = {
        .dst_nwk_addr = addr,
        .addr_of_interest = addr,
        .request_type = 0,
        .start_index = 0,
    };
    esp_zb_zdo_ieee_addr_req(&req, ieee_cb, CTX_PACK(addr, ep));
}

static void find_temperature_sensors(uint16_t target)
{
    static uint16_t clusters[] = {TEMP_CLUSTER};
    esp_zb_zdo_match_desc_req_param_t req = {
        .dst_nwk_addr = target,
        .addr_of_interest = target,
        .profile_id = ESP_ZB_AF_HA_PROFILE_ID,
        .num_in_clusters = 1, /* server side of 0x0402 */
        .num_out_clusters = 0,
        .cluster_list = clusters,
    };
    ESP_LOGI(TAG, "Match_Desc for 0x0402 -> 0x%04x", target);
    esp_zb_zdo_match_cluster(&req, match_cb, NULL);
}

static void find_all_sensors_cb(uint8_t param)
{
    (void)param;
    find_temperature_sensors(0xFFFD); /* broadcast to rx-on-when-idle devices */
}

#endif /* CONFIG_APP_AUTO_BIND */

/* ------------------------------------------------------------------------ */
/* Commissioning / signals                                                  */
/* ------------------------------------------------------------------------ */

static volatile bool s_network_up;         /* formed (ZC) or joined (ZR/ZED) */
static volatile TickType_t s_pj_until;     /* tick at which permit-join closes */

static void bdb_start_cb(uint8_t mode_mask)
{
    ESP_RETURN_VOID_ON_ERROR(esp_zb_bdb_start_top_level_commissioning(mode_mask), TAG,
                             "Failed to start commissioning");
}

#if CONFIG_ZB_ZCZR
/* Open (seconds > 0) or close (0) the network for joining.
 * Must run in the Zigbee task or with the Zigbee lock held. */
static esp_err_t app_permit_join(uint8_t seconds)
{
    esp_err_t err = seconds ? esp_zb_bdb_open_network(seconds) : esp_zb_bdb_close_network();
    ESP_LOGI(TAG, "Permit-join %s (%u s): %s", seconds ? "open" : "close", seconds,
             esp_err_to_name(err));
    return err;
}

#if CONFIG_APP_PERMIT_JOIN_ON_BOOT
static void permit_join_cb(uint8_t seconds)
{
    app_permit_join(seconds);
}
#endif
#endif

static uint32_t permit_join_remaining_s(void)
{
    TickType_t now = xTaskGetTickCount();
    TickType_t until = s_pj_until;
    return ((int32_t)(until - now) > 0) ? (until - now) / configTICK_RATE_HZ : 0;
}

#if APP_IS_COORDINATOR
/* Never form a network with a predictable key: draw a fresh 128-bit key. */
static void set_random_network_key(void)
{
    uint8_t key[16];
    esp_fill_random(key, sizeof(key));
    esp_err_t err = esp_zb_secur_network_key_set(key);
    memset(key, 0, sizeof(key));
    ESP_LOGI(TAG, "Random network key %s", err == ESP_OK ? "installed" : esp_err_to_name(err));
}
#endif

static void on_network_ready(void)
{
    s_network_up = true;
    ESP_LOGI(TAG, "Network up (%s): PAN 0x%04x, channel %d, short 0x%04x", APP_ROLE_STR,
             esp_zb_get_pan_id(), esp_zb_get_current_channel(), esp_zb_get_short_address());
#if CONFIG_APP_PERMIT_JOIN_ON_BOOT
    esp_zb_scheduler_alarm(permit_join_cb, CONFIG_APP_PERMIT_JOIN_SECONDS, 100);
#endif
#if CONFIG_APP_AUTO_BIND
    esp_zb_scheduler_alarm(find_all_sensors_cb, 0, 5000);
#endif
}

void esp_zb_app_signal_handler(esp_zb_app_signal_t *signal_struct)
{
    uint32_t *p_sg_p = signal_struct->p_app_signal;
    esp_err_t err = signal_struct->esp_err_status;
    esp_zb_app_signal_type_t sig = *p_sg_p;

    switch (sig) {
    case ESP_ZB_ZDO_SIGNAL_SKIP_STARTUP:
        ESP_LOGI(TAG, "Initialising Zigbee stack");
        esp_zb_bdb_start_top_level_commissioning(ESP_ZB_BDB_MODE_INITIALIZATION);
        break;

    case ESP_ZB_BDB_SIGNAL_DEVICE_FIRST_START:
    case ESP_ZB_BDB_SIGNAL_DEVICE_REBOOT:
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "Stack init failed (%s), retrying", esp_err_to_name(err));
            esp_zb_scheduler_alarm(bdb_start_cb, ESP_ZB_BDB_MODE_INITIALIZATION, 1000);
        } else if (esp_zb_bdb_is_factory_new()) {
#if APP_IS_COORDINATOR
            ESP_LOGI(TAG, "Factory new: forming a new standalone network");
            set_random_network_key();
            esp_zb_bdb_start_top_level_commissioning(ESP_ZB_BDB_MODE_NETWORK_FORMATION);
#else
            ESP_LOGI(TAG, "Factory new: network steering (open permit-join on the coordinator)");
            esp_zb_bdb_start_top_level_commissioning(ESP_ZB_BDB_MODE_NETWORK_STEERING);
#endif
        } else {
            ESP_LOGI(TAG, "Rebooted on the stored network");
            on_network_ready();
        }
        break;

    case ESP_ZB_BDB_SIGNAL_FORMATION:
        if (err == ESP_OK) {
            esp_zb_ieee_addr_t ext;
            esp_zb_get_extended_pan_id(ext);
            ESP_LOGI(TAG, "Network formed: ext PAN %02x%02x%02x%02x%02x%02x%02x%02x", ext[7],
                     ext[6], ext[5], ext[4], ext[3], ext[2], ext[1], ext[0]);
            on_network_ready();
        } else {
            ESP_LOGW(TAG, "Formation failed (%s), retrying in 1 s", esp_err_to_name(err));
            esp_zb_scheduler_alarm(bdb_start_cb, ESP_ZB_BDB_MODE_NETWORK_FORMATION, 1000);
        }
        break;

    case ESP_ZB_BDB_SIGNAL_STEERING:
#if APP_IS_COORDINATOR
        ESP_LOGI(TAG, "Steering finished (%s)", esp_err_to_name(err));
#else
        if (err == ESP_OK) {
            ESP_LOGI(TAG, "Joined network");
            on_network_ready();
        } else {
            ESP_LOGI(TAG, "Steering failed (%s), retrying in 5 s", esp_err_to_name(err));
            esp_zb_scheduler_alarm(bdb_start_cb, ESP_ZB_BDB_MODE_NETWORK_STEERING, 5000);
        }
#endif
        break;

    case ESP_ZB_NWK_SIGNAL_PERMIT_JOIN_STATUS:
        if (err == ESP_OK) {
            uint8_t secs = *(uint8_t *)esp_zb_app_signal_get_params(p_sg_p);
            s_pj_until = xTaskGetTickCount() + pdMS_TO_TICKS((uint32_t)secs * 1000);
            if (secs) {
                ESP_LOGI(TAG, "Network 0x%04x OPEN for joining (%u s)", esp_zb_get_pan_id(), secs);
            } else {
                ESP_LOGI(TAG, "Network 0x%04x closed for joining", esp_zb_get_pan_id());
            }
        }
        break;

    case ESP_ZB_ZDO_SIGNAL_DEVICE_ANNCE: {
        esp_zb_zdo_signal_device_annce_params_t *p = esp_zb_app_signal_get_params(p_sg_p);
        ESP_LOGI(TAG, "Device announce 0x%04x", p->device_short_addr);
#if CONFIG_APP_AUTO_BIND
        find_temperature_sensors(p->device_short_addr);
#endif
        break;
    }

    case ESP_ZB_ZDO_SIGNAL_DEVICE_AUTHORIZED: {
        esp_zb_zdo_signal_device_authorized_params_t *p = esp_zb_app_signal_get_params(p_sg_p);
        ESP_LOGI(TAG, "Device 0x%04x authorized (type %u, status %u)", p->short_addr,
                 p->authorization_type, p->authorization_status);
        break;
    }

    case ESP_ZB_ZDO_SIGNAL_LEAVE_INDICATION: {
        esp_zb_zdo_signal_leave_indication_params_t *p = esp_zb_app_signal_get_params(p_sg_p);
        ESP_LOGI(TAG, "Device 0x%04x left the network (rejoin=%u)", p->short_addr, p->rejoin);
        break;
    }

    case ESP_ZB_ZDO_SIGNAL_LEAVE:
#if APP_IS_COORDINATOR
        ESP_LOGW(TAG, "Leave signal received by the coordinator");
#else
        s_network_up = false;
        ESP_LOGW(TAG, "Left network, restarting steering");
        esp_zb_scheduler_alarm(bdb_start_cb, ESP_ZB_BDB_MODE_NETWORK_STEERING, 1000);
#endif
        break;

    default:
        ESP_LOGI(TAG, "ZDO signal %s (0x%x), status %s", esp_zb_zdo_signal_to_string(sig), sig,
                 esp_err_to_name(err));
        break;
    }
}

/* ------------------------------------------------------------------------ */
/* Local actions (shared by UART commands and the BOOT button)              */
/* ------------------------------------------------------------------------ */

static void do_factory_reset(void)
{
    ESP_LOGW(TAG, "Factory reset: leaving network and erasing Zigbee storage");
    esp_zb_lock_acquire(portMAX_DELAY);
    esp_zb_factory_reset(); /* erases zb_storage and reboots */
    esp_zb_lock_release();
}

/* Returns ESP_OK, ESP_ERR_INVALID_STATE (no network) or ESP_ERR_NOT_SUPPORTED (ZED). */
static esp_err_t do_permit_join(uint8_t seconds)
{
#if CONFIG_ZB_ZCZR
    if (!s_network_up) {
        return ESP_ERR_INVALID_STATE;
    }
    esp_zb_lock_acquire(portMAX_DELAY);
    esp_err_t err = app_permit_join(seconds);
    esp_zb_lock_release();
    return err;
#else
    (void)seconds;
    return ESP_ERR_NOT_SUPPORTED;
#endif
}

/* ------------------------------------------------------------------------ */
/* UART commands (Heltec -> H2)                                             */
/* ------------------------------------------------------------------------ */

static const char *skip_ws(const char *p)
{
    while (*p == ' ' || *p == '\t') {
        p++;
    }
    return p;
}

/* Find "key" : and return a pointer to the value (whitespace skipped). */
static const char *json_value(const char *line, const char *key)
{
    char pat[24];
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    const char *p = strstr(line, pat);
    if (!p) {
        return NULL;
    }
    p = skip_ws(p + strlen(pat));
    return (*p == ':') ? skip_ws(p + 1) : NULL;
}

static bool json_cmd_is(const char *line, const char *cmd)
{
    const char *v = json_value(line, "cmd");
    size_t n = strlen(cmd);
    return v && v[0] == '"' && strncmp(v + 1, cmd, n) == 0 && v[n + 1] == '"';
}

static void on_uart_line(const char *line)
{
    char out[160];

    line = skip_ws(line);
    if (line[0] != '{') {
        /* Not JSON (boot banner of the peer, noise...): ignore silently. */
        ESP_LOGD(TAG, "Ignoring non-JSON line");
        return;
    }

    if (json_cmd_is(line, "status")) {
        esp_zb_lock_acquire(portMAX_DELAY);
        bool up = s_network_up || esp_zb_bdb_dev_joined();
        uint16_t pan = esp_zb_get_pan_id();
        uint8_t ch = esp_zb_get_current_channel();
        uint16_t sa = esp_zb_get_short_address();
        esp_zb_lock_release();
        if (up) {
            snprintf(out, sizeof(out),
                     "{\"status\":\"joined\",\"role\":\"%s\",\"pan\":\"0x%04X\",\"ch\":%u,"
                     "\"addr\":\"0x%04X\",\"permit_join\":%lu}",
                     APP_ROLE_STR, pan, ch, sa, (unsigned long)permit_join_remaining_s());
        } else {
            snprintf(out, sizeof(out), "{\"status\":\"%s\",\"role\":\"%s\"}",
                     APP_IS_COORDINATOR ? "forming" : "searching", APP_ROLE_STR);
        }
        uart_link_send_line(out);
    } else if (json_cmd_is(line, "permit_join")) {
        long secs = APP_PJ_DEFAULT_S;
        const char *d = json_value(line, "duration");
        if (d) {
            secs = strtol(d, NULL, 10);
        }
        secs = secs < 0 ? 0 : (secs > 254 ? 254 : secs);
        esp_err_t err = do_permit_join((uint8_t)secs);
        if (err == ESP_OK) {
            snprintf(out, sizeof(out), "{\"status\":\"permit_join\",\"duration\":%ld}", secs);
        } else if (err == ESP_ERR_INVALID_STATE) {
            snprintf(out, sizeof(out), "{\"error\":\"not_on_network\"}");
        } else if (err == ESP_ERR_NOT_SUPPORTED) {
            snprintf(out, sizeof(out), "{\"error\":\"unsupported_role\"}");
        } else {
            snprintf(out, sizeof(out), "{\"error\":\"permit_join_failed\"}");
        }
        uart_link_send_line(out);
    } else if (json_cmd_is(line, "factory_reset")) {
        uart_link_send_line("{\"status\":\"factory_reset\"}");
        vTaskDelay(pdMS_TO_TICKS(50)); /* let the line leave the FIFO */
        do_factory_reset();
    } else {
        uart_link_send_line("{\"error\":\"unknown_cmd\"}");
    }
}

/* ------------------------------------------------------------------------ */
/* BOOT button: short press = permit-join, hold 10 s = factory reset         */
/* ------------------------------------------------------------------------ */

#if CONFIG_APP_BUTTON_ENABLE
#define BTN_POLL_MS        50
#define BTN_SHORT_MIN_MS   100
#define BTN_LONG_MS        10000

static void button_task(void *arg)
{
    const gpio_config_t io = {
        .pin_bit_mask = 1ULL << CONFIG_APP_BUTTON_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io));

    uint32_t held = 0;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(BTN_POLL_MS));
        if (gpio_get_level(CONFIG_APP_BUTTON_GPIO) == 0) {
            held += BTN_POLL_MS;
            if (held == 3000) {
                ESP_LOGW(TAG, "BOOT held: keep holding 7 s more for factory reset");
            } else if (held == BTN_LONG_MS) {
                do_factory_reset();
            }
            continue;
        }
        if (held >= BTN_SHORT_MIN_MS && held < BTN_LONG_MS) {
            esp_err_t err = do_permit_join(APP_PJ_DEFAULT_S);
            ESP_LOGI(TAG, "BOOT short press -> permit-join: %s", esp_err_to_name(err));
        }
        held = 0;
    }
}
#endif

/* ------------------------------------------------------------------------ */
/* Device model + startup                                                   */
/* ------------------------------------------------------------------------ */

static esp_zb_ep_list_t *create_endpoints(void)
{
    esp_zb_cluster_list_t *clusters = esp_zb_zcl_cluster_list_create();

    esp_zb_basic_cluster_cfg_t basic_cfg = {
        .zcl_version = ESP_ZB_ZCL_BASIC_ZCL_VERSION_DEFAULT_VALUE,
        .power_source = 0x01, /* mains (single phase): USB powered */
    };
    esp_zb_attribute_list_t *basic = esp_zb_basic_cluster_create(&basic_cfg);
    esp_zb_basic_cluster_add_attr(basic, ESP_ZB_ZCL_ATTR_BASIC_MANUFACTURER_NAME_ID, MANUFACTURER_NAME);
    esp_zb_basic_cluster_add_attr(basic, ESP_ZB_ZCL_ATTR_BASIC_MODEL_IDENTIFIER_ID, MODEL_IDENTIFIER);
    ESP_ERROR_CHECK(esp_zb_cluster_list_add_basic_cluster(clusters, basic, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE));

    esp_zb_identify_cluster_cfg_t identify_cfg = {
        .identify_time = ESP_ZB_ZCL_IDENTIFY_IDENTIFY_TIME_DEFAULT_VALUE,
    };
    ESP_ERROR_CHECK(esp_zb_cluster_list_add_identify_cluster(
        clusters, esp_zb_identify_cluster_create(&identify_cfg), ESP_ZB_ZCL_CLUSTER_SERVER_ROLE));

    /* 0x0402 server: mirror of the last received value. */
    esp_zb_temperature_meas_cluster_cfg_t temp_cfg = {
        .measured_value = TEMP_INVALID,
        .min_value = -4000,  /* -40.00 C */
        .max_value = 12500,  /* 125.00 C */
    };
    ESP_ERROR_CHECK(esp_zb_cluster_list_add_temperature_meas_cluster(
        clusters, esp_zb_temperature_meas_cluster_create(&temp_cfg), ESP_ZB_ZCL_CLUSTER_SERVER_ROLE));

    /* 0x0402 client: target of sensor bindings / attribute reports. */
    ESP_ERROR_CHECK(esp_zb_cluster_list_add_temperature_meas_cluster(
        clusters, esp_zb_zcl_attr_list_create(TEMP_CLUSTER), ESP_ZB_ZCL_CLUSTER_CLIENT_ROLE));

    esp_zb_ep_list_t *eps = esp_zb_ep_list_create();
    esp_zb_endpoint_config_t ep_cfg = {
        .endpoint = APP_ENDPOINT,
        .app_profile_id = ESP_ZB_AF_HA_PROFILE_ID,
        .app_device_id = ESP_ZB_HA_TEMPERATURE_SENSOR_DEVICE_ID,
        .app_device_version = 0,
    };
    ESP_ERROR_CHECK(esp_zb_ep_list_add_ep(eps, clusters, ep_cfg));
    return eps;
}

static void zigbee_task(void *arg)
{
#if CONFIG_ZB_ZED
    esp_zb_cfg_t cfg = {
        .esp_zb_role = ESP_ZB_DEVICE_TYPE_ED,
        .install_code_policy = false,
        .nwk_cfg.zed_cfg = {
            .ed_timeout = ESP_ZB_ED_AGING_TIMEOUT_64MIN,
            .keep_alive = 3000,
        },
    };
#else
    esp_zb_cfg_t cfg = {
        .esp_zb_role = APP_IS_COORDINATOR ? ESP_ZB_DEVICE_TYPE_COORDINATOR : ESP_ZB_DEVICE_TYPE_ROUTER,
        .install_code_policy = false,
        .nwk_cfg.zczr_cfg = {
            .max_children = CONFIG_APP_MAX_CHILDREN,
        },
    };
#endif
    esp_zb_init(&cfg);
    ESP_ERROR_CHECK(esp_zb_device_register(create_endpoints()));
    esp_zb_core_action_handler_register(zb_action_handler);
    ESP_ERROR_CHECK(esp_zb_set_primary_network_channel_set(APP_CHANNEL_MASK));
    ESP_ERROR_CHECK(esp_zb_start(false));
    esp_zb_stack_main_loop();
    vTaskDelete(NULL);
}

void app_main(void)
{
    ESP_LOGI(TAG, "ESP32-H2 Zigbee -> UART bridge (role: %s)", APP_ROLE_STR);

    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    ESP_ERROR_CHECK(uart_link_init(on_uart_line));

    esp_zb_platform_config_t platform = {
        .radio_config = {.radio_mode = ZB_RADIO_MODE_NATIVE},
        .host_config = {.host_connection_mode = ZB_HOST_CONNECTION_MODE_NONE},
    };
    ESP_ERROR_CHECK(esp_zb_platform_config(&platform));

    xTaskCreate(zigbee_task, "zigbee_main", 4096, NULL, 5, NULL);
#if CONFIG_APP_BUTTON_ENABLE
    xTaskCreate(button_task, "boot_btn", 2560, NULL, 4, NULL);
#endif
}
