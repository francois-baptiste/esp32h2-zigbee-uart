/*
 * ESP32-H2 SuperMini — multi-sensor Zigbee coordinator -> UART JSON bridge
 *
 * - Zigbee 3.0 role (menuconfig / sdkconfig.defaults*):
 *     * Coordinator (default): forms and manages its own standalone network
 *       with a random network key, permit-join at boot / UART / BOOT button;
 *     * Router: joins an existing network (sdkconfig.defaults.router);
 *     * End Device: CONFIG_ZB_ZED (sdkconfig.defaults.zed).
 * - Every device that joins is "interviewed" (Active_EP -> Simple_Desc ->
 *   Basic manufacturer/model -> Bind + Configure Reporting) for the clusters
 *   0x0402 temperature, 0x0405 humidity, 0x0403 pressure, 0x0001 battery.
 * - Devices are tracked by their permanent IEEE address (table in NVS).
 * - Each received value goes to UART1 as one JSON line, e.g.
 *       {"ieee":"00158d0001234567","src":"0xF5CE","ep":1,"temp":21.6,"unit":"C"}
 */

#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "driver/gpio.h"
#if CONFIG_APP_CONSOLE_COMMANDS
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#endif
#include "esp_check.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_zigbee_core.h"
#include "esp_zigbee_secur.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "sdkconfig.h"

#include "dev_table.h"
#include "uart_link.h"

#if !defined(CONFIG_ZB_ENABLED)
#error "Zigbee must be enabled (CONFIG_ZB_ENABLED), see sdkconfig.defaults"
#endif
#if DEV_MAX > 32
#error "CONFIG_APP_MAX_DEVICES must be <= 32"
#endif

static const char *TAG = "h2_zb_uart";

#define APP_ENDPOINT          1
#define CL_BASIC              ESP_ZB_ZCL_CLUSTER_ID_BASIC              /* 0x0000 */
#define CL_POWER              ESP_ZB_ZCL_CLUSTER_ID_POWER_CONFIG       /* 0x0001 */
#define CL_TEMP               ESP_ZB_ZCL_CLUSTER_ID_TEMP_MEASUREMENT   /* 0x0402 */
#define CL_PRESS              ESP_ZB_ZCL_CLUSTER_ID_PRESSURE_MEASUREMENT /* 0x0403 */
#define CL_HUM                ESP_ZB_ZCL_CLUSTER_ID_REL_HUMIDITY_MEASUREMENT /* 0x0405 */

#define ATTR_MEASURED         0x0000 /* MeasuredValue of 0x0402 / 0x0403 / 0x0405 */
#define ATTR_BATT_VOLTAGE     0x0020 /* uint8, 100 mV */
#define ATTR_BATT_PERCENT     0x0021 /* uint8, 0.5 % */
#define ATTR_MANUFACTURER     0x0004 /* char string */
#define ATTR_MODEL            0x0005 /* char string */

#define S16_INVALID           ((int16_t)0x8000)

#define NOW_MS()              ((uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS))
#define IV_STEP_TIMEOUT_MS    20000   /* abort an interview step after this */
#define IV_RETRY_MS           600000  /* retry an incomplete interview at most every 10 min */
#define IEEE_LOOKUP_RETRY_MS  30000
#define SAVE_DELAY_MS         2000
#define BATT_COALESCE_MS      300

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

static const uint16_t k_cluster_of_kind[CK_COUNT] = {
    [CK_TEMP] = CL_TEMP, [CK_HUM] = CL_HUM, [CK_PRESS] = CL_PRESS,
    [CK_POWER] = CL_POWER, [CK_BASIC] = CL_BASIC,
};

static int kind_of_cluster(uint16_t cluster)
{
    for (int k = 0; k < CK_COUNT; k++) {
        if (k_cluster_of_kind[k] == cluster) {
            return k;
        }
    }
    return -1;
}

static bool ieee_is_valid(const uint8_t ieee[8])
{
    static const uint8_t zero[8] = {0};
    static const uint8_t ff[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    return memcmp(ieee, zero, 8) != 0 && memcmp(ieee, ff, 8) != 0;
}

/* ------------------------------------------------------------------------ */
/* Deferred NVS save                                                        */
/* ------------------------------------------------------------------------ */

static bool s_save_pending;

static void save_cb(uint8_t param)
{
    (void)param;
    s_save_pending = false;
    dev_table_save();
}

static void schedule_save(void)
{
    if (!s_save_pending) {
        s_save_pending = true;
        esp_zb_scheduler_alarm(save_cb, 0, SAVE_DELAY_MS);
    }
}

/* ------------------------------------------------------------------------ */
/* JSON output (H2 -> Heltec)                                               */
/* ------------------------------------------------------------------------ */

/* {"ieee":...,"src":...,"ep":N,<payload>} */
static void emit_measure(int idx, uint16_t src, uint8_t ep, const char *payload)
{
    char line[192];
    int n = dev_format_prefix(idx >= 0 ? g_devs[idx].rec.ieee : NULL, src, ep, line, sizeof(line));
    snprintf(line + n, sizeof(line) - n, "%s}", payload);
    uart_link_send_line(line);
}

static void emit_event(const char *event, const uint8_t ieee[8], uint16_t src)
{
    char line[128], s[17];
    dev_ieee_str(ieee, s);
    snprintf(line, sizeof(line), "{\"event\":\"%s\",\"ieee\":\"%s\",\"src\":\"0x%04X\"}", event, s,
             src);
    uart_link_send_line(line);
}

static void emit_battery(int idx, uint16_t src, uint8_t ep, bool b_ok, uint8_t b_raw, bool v_ok,
                         uint8_t v_raw)
{
    char p[48];
    int n = 0;
    if (b_ok) {
        n += snprintf(p + n, sizeof(p) - n, "\"batt\":%u", (b_raw > 200 ? 200 : b_raw) / 2);
    }
    if (v_ok) {
        n += snprintf(p + n, sizeof(p) - n, "%s\"volt\":%u", n ? "," : "", (unsigned)v_raw * 100);
    }
    if (n) {
        emit_measure(idx, src, ep, p);
    }
}

/* Battery percentage and voltage often arrive as two separate reports:
 * coalesce them into a single {"batt":..,"volt":..} line. */
static void batt_flush_cb(uint8_t idx)
{
    dev_entry_t *d = &g_devs[idx];
    if (!d->rec.used || !d->rt.batt_pending) {
        return;
    }
    d->rt.batt_pending = false;
    emit_battery(idx, d->rec.short_addr, d->rt.power_ep, d->rt.batt_valid, d->rt.batt_raw,
                 d->rt.volt_valid, d->rt.volt_raw);
}

/* ------------------------------------------------------------------------ */
/* Device resolution (short address -> table entry with IEEE)               */
/* ------------------------------------------------------------------------ */

static void iv_request(int idx, bool force);

static void ieee_lookup_cb(esp_zb_zdp_status_t status, esp_zb_zdo_ieee_addr_rsp_t *rsp, void *ctx)
{
    uint16_t addr = (uint16_t)(uintptr_t)ctx;
    if (status != ESP_ZB_ZDP_STATUS_SUCCESS || !rsp || !ieee_is_valid(rsp->ieee_addr)) {
        ESP_LOGW(TAG, "IEEE_addr_req to 0x%04x failed (ZDP 0x%02x)", addr, status);
        return;
    }
    bool created, changed;
    int idx = dev_upsert(rsp->ieee_addr, addr, NOW_MS(), &created, &changed);
    if (changed) {
        schedule_save();
    }
    char s[17];
    dev_ieee_str(rsp->ieee_addr, s);
    ESP_LOGI(TAG, "0x%04x is %s%s", addr, s, created ? " (new)" : "");
    iv_request(idx, false);
}

/* Find the table entry for a short address. Unknown -> ask the stack's
 * address map, then the device itself (IEEE_addr_req, asynchronous). */
static int dev_resolve(uint16_t addr)
{
    int idx = dev_find_short(addr);
    if (idx >= 0) {
        return idx;
    }
    uint8_t ieee[8];
    if (esp_zb_ieee_address_by_short(addr, ieee) == ESP_OK && ieee_is_valid(ieee)) {
        bool changed;
        idx = dev_upsert(ieee, addr, NOW_MS(), NULL, &changed);
        if (changed) {
            schedule_save();
        }
        return idx;
    }

    static uint16_t last_addr = 0xFFFF;
    static uint32_t last_ms;
    uint32_t now = NOW_MS();
    if (addr != last_addr || now - last_ms > IEEE_LOOKUP_RETRY_MS) {
        last_addr = addr;
        last_ms = now;
        esp_zb_zdo_ieee_addr_req_param_t req = {
            .dst_nwk_addr = addr,
            .addr_of_interest = addr,
            .request_type = 0,
            .start_index = 0,
        };
        esp_zb_zdo_ieee_addr_req(&req, ieee_lookup_cb, (void *)(uintptr_t)addr);
    }
    return -1;
}

/* Record known devices from the neighbor table (children / routers), so that
 * {"cmd":"devices"} lists them right after a reboot or a firmware update. */
static void import_neighbors(void)
{
    esp_zb_nwk_info_iterator_t it = ESP_ZB_NWK_INFO_ITERATOR_INIT;
    esp_zb_nwk_neighbor_info_t nb;
    bool any = false;
    while (esp_zb_nwk_get_next_neighbor(&it, &nb) == ESP_OK) {
        if (!ieee_is_valid(nb.ieee_addr) || nb.relationship == ESP_ZB_NWK_RELATIONSHIP_PREVIOUS_CHILD) {
            continue;
        }
        bool created, changed;
        dev_upsert(nb.ieee_addr, nb.short_addr, NOW_MS(), &created, &changed);
        any |= changed;
        if (created) {
            char s[17];
            dev_ieee_str(nb.ieee_addr, s);
            ESP_LOGI(TAG, "Imported neighbor %s (0x%04x)", s, nb.short_addr);
        }
    }
    if (any) {
        schedule_save();
    }
}

/* ------------------------------------------------------------------------ */
/* Received attributes (reports and read responses)                         */
/* ------------------------------------------------------------------------ */

static void handle_attr(uint16_t src, uint8_t ep, uint16_t cluster, const esp_zb_zcl_attribute_t *a)
{
    if (!a->data.value) {
        return;
    }
    int idx = dev_resolve(src);
    dev_entry_t *d = idx >= 0 ? &g_devs[idx] : NULL;
    if (d) {
        d->rt.seen = true;
        d->rt.last_seen_ms = NOW_MS();
        int k = kind_of_cluster(cluster);
        if (k >= 0 && !d->rec.ep[k]) {
            d->rec.ep[k] = ep; /* learn the endpoint from unsolicited traffic */
            schedule_save();
        }
    }

    const void *v = a->data.value;
    uint8_t type = a->data.type;
    char p[48];

    if (cluster == CL_TEMP && a->id == ATTR_MEASURED && type == ESP_ZB_ZCL_ATTR_TYPE_S16) {
        int16_t raw = *(const int16_t *)v;
        if (raw == S16_INVALID) {
            return;
        }
        if (d) {
            d->rt.temp = raw;
            d->rt.temp_valid = true;
        }
        /* Mirror into our own 0x0402 server attribute. */
        esp_zb_zcl_set_attribute_val(APP_ENDPOINT, CL_TEMP, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
                                     ATTR_MEASURED, &raw, false);
        char num[16];
        fmt_centi(raw, num, sizeof(num));
        snprintf(p, sizeof(p), "\"temp\":%s,\"unit\":\"C\"", num);
        emit_measure(idx, src, ep, p);
    } else if (cluster == CL_HUM && a->id == ATTR_MEASURED && type == ESP_ZB_ZCL_ATTR_TYPE_U16) {
        uint16_t raw = *(const uint16_t *)v;
        if (raw > 10000) { /* 0xFFFF = invalid */
            return;
        }
        if (d) {
            d->rt.hum = raw;
            d->rt.hum_valid = true;
        }
        char num[16];
        fmt_centi(raw, num, sizeof(num));
        snprintf(p, sizeof(p), "\"hum\":%s", num);
        emit_measure(idx, src, ep, p);
    } else if (cluster == CL_PRESS && a->id == ATTR_MEASURED && type == ESP_ZB_ZCL_ATTR_TYPE_S16) {
        int16_t raw = *(const int16_t *)v; /* 0.1 kPa = 1 hPa */
        if (raw == S16_INVALID) {
            return;
        }
        if (d) {
            d->rt.press = raw;
            d->rt.press_valid = true;
        }
        snprintf(p, sizeof(p), "\"press\":%d", raw);
        emit_measure(idx, src, ep, p);
    } else if (cluster == CL_POWER && type == ESP_ZB_ZCL_ATTR_TYPE_U8 &&
               (a->id == ATTR_BATT_PERCENT || a->id == ATTR_BATT_VOLTAGE)) {
        uint8_t raw = *(const uint8_t *)v;
        bool is_pct = a->id == ATTR_BATT_PERCENT;
        if (raw == 0xFF || (!is_pct && raw == 0)) {
            return;
        }
        if (!d) { /* unknown IEEE: no coalescing slot, emit as is */
            emit_battery(-1, src, ep, is_pct, raw, !is_pct, raw);
            return;
        }
        if (is_pct) {
            d->rt.batt_raw = raw;
            d->rt.batt_valid = true;
        } else {
            d->rt.volt_raw = raw;
            d->rt.volt_valid = true;
        }
        d->rt.power_ep = ep;
        if (!d->rt.batt_pending) {
            d->rt.batt_pending = true;
            esp_zb_scheduler_alarm(batt_flush_cb, (uint8_t)idx, BATT_COALESCE_MS);
        }
    } else if (cluster == CL_BASIC && d && type == ESP_ZB_ZCL_ATTR_TYPE_CHAR_STRING &&
               (a->id == ATTR_MANUFACTURER || a->id == ATTR_MODEL)) {
        bool is_model = a->id == ATTR_MODEL;
        if (dev_set_zcl_str(is_model ? d->rec.model : d->rec.manuf, v)) {
            schedule_save();
        }
        if (is_model && d->rec.model[0]) {
            d->rec.flags |= DEV_F_BASIC;
        }
        ESP_LOGI(TAG, "0x%04x: %s = \"%s\"", src, is_model ? "model" : "manufacturer",
                 is_model ? d->rec.model : d->rec.manuf);
        return;
    } else {
        return;
    }

    /* A device we hear from but never fully set up: (re)try the interview,
     * now that it is awake. Rate-limited inside iv_request(). */
    if (idx >= 0) {
        iv_request(idx, false);
    }
}

/* ------------------------------------------------------------------------ */
/* Interview: Active_EP -> Simple_Desc -> Basic -> Bind + Configure Reporting */
/* ------------------------------------------------------------------------ */

#if CONFIG_APP_AUTO_BIND

typedef struct {
    uint8_t kind;
    uint16_t attr;
    uint8_t type;
    uint16_t min, max;
    uint16_t change;
} rep_spec_t;

static const rep_spec_t k_rep[] = {
    {CK_TEMP, ATTR_MEASURED, ESP_ZB_ZCL_ATTR_TYPE_S16, CONFIG_APP_REPORT_MIN_INTERVAL,
     CONFIG_APP_REPORT_MAX_INTERVAL, CONFIG_APP_REPORT_CHANGE},
    {CK_HUM, ATTR_MEASURED, ESP_ZB_ZCL_ATTR_TYPE_U16, CONFIG_APP_REPORT_MIN_INTERVAL,
     CONFIG_APP_REPORT_MAX_INTERVAL, CONFIG_APP_REPORT_HUM_CHANGE},
    {CK_PRESS, ATTR_MEASURED, ESP_ZB_ZCL_ATTR_TYPE_S16, CONFIG_APP_REPORT_MIN_INTERVAL,
     CONFIG_APP_REPORT_MAX_INTERVAL, CONFIG_APP_REPORT_PRESS_CHANGE},
    {CK_POWER, ATTR_BATT_PERCENT, ESP_ZB_ZCL_ATTR_TYPE_U8, CONFIG_APP_REPORT_BATT_MIN_INTERVAL,
     CONFIG_APP_REPORT_BATT_MAX_INTERVAL, 2 /* 1 % */},
    {CK_POWER, ATTR_BATT_VOLTAGE, ESP_ZB_ZCL_ATTR_TYPE_U8, CONFIG_APP_REPORT_BATT_MIN_INTERVAL,
     CONFIG_APP_REPORT_BATT_MAX_INTERVAL, 1 /* 100 mV */},
};
#define REP_COUNT (sizeof(k_rep) / sizeof(k_rep[0]))

static void zcl_read(uint16_t addr, uint8_t ep, uint16_t cluster, uint16_t *attrs, uint8_t n)
{
    esp_zb_zcl_read_attr_cmd_t rd = {
        .zcl_basic_cmd = {
            .dst_addr_u.addr_short = addr,
            .dst_endpoint = ep,
            .src_endpoint = APP_ENDPOINT,
        },
        .address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT,
        .clusterID = cluster,
        .direction = ESP_ZB_ZCL_CMD_DIRECTION_TO_SRV,
        .attr_number = n,
        .attr_field = attrs,
    };
    esp_zb_zcl_read_attr_cmd_req(&rd);
}

static void read_basic(uint16_t addr, uint8_t ep)
{
    static uint16_t attrs[] = {ATTR_MANUFACTURER, ATTR_MODEL};
    zcl_read(addr, ep, CL_BASIC, attrs, 2);
}

/* Configure reporting of every attribute of this kind, then read them once. */
static void configure_reporting_and_read(uint16_t addr, uint8_t ep, int kind)
{
    static union {
        uint16_t u16;
        uint8_t u8;
    } change[REP_COUNT];
    esp_zb_zcl_config_report_record_t rec[2];
    uint16_t attrs[2];
    uint8_t n = 0;

    for (size_t i = 0; i < REP_COUNT && n < 2; i++) {
        const rep_spec_t *s = &k_rep[i];
        if (s->kind != kind) {
            continue;
        }
        void *chg;
        if (s->type == ESP_ZB_ZCL_ATTR_TYPE_U8) {
            change[i].u8 = (uint8_t)s->change;
            chg = &change[i].u8;
        } else {
            change[i].u16 = s->change; /* same bits for S16 */
            chg = &change[i].u16;
        }
        rec[n] = (esp_zb_zcl_config_report_record_t){
            .direction = ESP_ZB_ZCL_REPORT_DIRECTION_SEND,
            .attributeID = s->attr,
            .attrType = s->type,
            .min_interval = s->min,
            .max_interval = s->max,
            .reportable_change = chg,
        };
        attrs[n++] = s->attr;
    }
    if (!n) {
        return;
    }
    esp_zb_zcl_config_report_cmd_t rep = {
        .zcl_basic_cmd = {
            .dst_addr_u.addr_short = addr,
            .dst_endpoint = ep,
            .src_endpoint = APP_ENDPOINT,
        },
        .address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT,
        .clusterID = k_cluster_of_kind[kind],
        .direction = ESP_ZB_ZCL_CMD_DIRECTION_TO_SRV,
        .record_number = n,
        .record_field = rec,
    };
    esp_zb_zcl_config_report_cmd_req(&rep);
    zcl_read(addr, ep, k_cluster_of_kind[kind], attrs, n);
}

static struct {
    int8_t dev;               /* -1 = idle */
    uint8_t gen;              /* invalidates late callbacks of an aborted interview */
    uint8_t eps[8];
    uint8_t n_eps, ep_i;
    uint8_t found[CK_COUNT];
    uint8_t bind_k;
    bool all_ok;
    uint32_t deadline_ms;
} s_iv = {.dev = -1};

static uint32_t s_iv_pending; /* bit i = device i waits for an interview */

#define IV_CTX()              ((void *)(uintptr_t)s_iv.gen)
#define IV_STALE(ctx)         (s_iv.dev < 0 || (uint8_t)(uintptr_t)(ctx) != s_iv.gen)

static void iv_kick_cb(uint8_t param);
static void iv_next_simple_desc(void);
static void iv_next_bind(void);

static uint16_t iv_addr(void)
{
    return g_devs[s_iv.dev].rec.short_addr;
}

static void iv_touch(void)
{
    s_iv.deadline_ms = NOW_MS() + IV_STEP_TIMEOUT_MS;
}

static void iv_finish(bool ok)
{
    if (s_iv.dev < 0) {
        return;
    }
    dev_entry_t *d = &g_devs[s_iv.dev];
    if (d->rec.used) {
        char s[17];
        dev_ieee_str(d->rec.ieee, s);
        if (ok) {
            d->rec.flags |= DEV_F_BOUND;
            ESP_LOGI(TAG, "Interview of %s (0x%04x) complete", s, d->rec.short_addr);
            char line[160];
            snprintf(line, sizeof(line),
                     "{\"event\":\"device_ready\",\"ieee\":\"%s\",\"src\":\"0x%04X\",\"model\":\"%s\"}",
                     s, d->rec.short_addr, d->rec.model);
            uart_link_send_line(line);
        } else {
            ESP_LOGW(TAG, "Interview of %s (0x%04x) incomplete, will retry when it is heard again",
                     s, d->rec.short_addr);
        }
        schedule_save();
    }
    s_iv.dev = -1;
    s_iv.gen++;
    esp_zb_scheduler_alarm(iv_kick_cb, 0, 200);
}

static void iv_watchdog_cb(uint8_t gen)
{
    if (s_iv.dev < 0 || gen != s_iv.gen) {
        return;
    }
    if ((int32_t)(NOW_MS() - s_iv.deadline_ms) > 0) {
        ESP_LOGW(TAG, "Interview step timed out (device asleep?)");
        iv_finish(false);
    } else {
        esp_zb_scheduler_alarm(iv_watchdog_cb, gen, 2000);
    }
}

static void bind_cb(esp_zb_zdp_status_t status, void *ctx)
{
    if (IV_STALE(ctx)) {
        return;
    }
    int k = s_iv.bind_k;
    uint8_t ep = g_devs[s_iv.dev].rec.ep[k];
    if (status == ESP_ZB_ZDP_STATUS_SUCCESS) {
        ESP_LOGI(TAG, "Bound 0x%04x/%u cluster 0x%04x -> endpoint %u", iv_addr(), ep,
                 k_cluster_of_kind[k], APP_ENDPOINT);
        configure_reporting_and_read(iv_addr(), ep, k);
    } else {
        ESP_LOGW(TAG, "Bind 0x%04x/%u cluster 0x%04x failed (ZDP 0x%02x)", iv_addr(), ep,
                 k_cluster_of_kind[k], status);
        s_iv.all_ok = false;
    }
    s_iv.bind_k++;
    iv_next_bind();
}

static void iv_next_bind(void)
{
    dev_entry_t *d = &g_devs[s_iv.dev];
    while (s_iv.bind_k <= CK_POWER && !d->rec.ep[s_iv.bind_k]) {
        s_iv.bind_k++;
    }
    if (s_iv.bind_k > CK_POWER) {
        iv_finish(s_iv.all_ok);
        return;
    }
    iv_touch();
    esp_zb_zdo_bind_req_param_t req = {0};
    memcpy(req.src_address, d->rec.ieee, sizeof(esp_zb_ieee_addr_t));
    req.src_endp = d->rec.ep[s_iv.bind_k];
    req.cluster_id = k_cluster_of_kind[s_iv.bind_k];
    req.dst_addr_mode = ESP_ZB_ZDO_BIND_DST_ADDR_MODE_64_BIT_EXTENDED;
    esp_zb_get_long_address(req.dst_address_u.addr_long);
    req.dst_endp = APP_ENDPOINT;
    req.req_dst_addr = d->rec.short_addr; /* the binding table lives on the sensor */
    esp_zb_zdo_device_bind_req(&req, bind_cb, IV_CTX());
}

static void iv_after_describe(void)
{
    dev_entry_t *d = &g_devs[s_iv.dev];
    if (!(d->rec.flags & DEV_F_BASIC)) {
        uint8_t ep = d->rec.ep[CK_BASIC] ? d->rec.ep[CK_BASIC] : s_iv.eps[0];
        if (ep) {
            read_basic(d->rec.short_addr, ep);
        }
    }
    s_iv.bind_k = CK_TEMP;
    s_iv.all_ok = true;
    iv_next_bind();
}

static void simple_desc_cb(esp_zb_zdp_status_t status, esp_zb_af_simple_desc_1_1_t *desc, void *ctx)
{
    if (IV_STALE(ctx)) {
        return;
    }
    if (status != ESP_ZB_ZDP_STATUS_SUCCESS || !desc) {
        ESP_LOGW(TAG, "Simple_Desc 0x%04x/%u failed (ZDP 0x%02x)", iv_addr(),
                 s_iv.eps[s_iv.ep_i], status);
        iv_finish(false);
        return;
    }
    /* Input (server) clusters come first in app_cluster_list. */
    for (int i = 0; i < desc->app_input_cluster_count; i++) {
        int k = kind_of_cluster(desc->app_cluster_list[i]);
        if (k >= 0 && !s_iv.found[k]) {
            s_iv.found[k] = desc->endpoint;
        }
    }
    s_iv.ep_i++;
    iv_next_simple_desc();
}

static void iv_next_simple_desc(void)
{
    if (s_iv.ep_i < s_iv.n_eps) {
        iv_touch();
        esp_zb_zdo_simple_desc_req_param_t req = {
            .addr_of_interest = iv_addr(),
            .endpoint = s_iv.eps[s_iv.ep_i],
        };
        esp_zb_zdo_simple_desc_req(&req, simple_desc_cb, IV_CTX());
        return;
    }
    dev_entry_t *d = &g_devs[s_iv.dev];
    memcpy(d->rec.ep, s_iv.found, sizeof(d->rec.ep));
    d->rec.flags |= DEV_F_DESCRIBED;
    ESP_LOGI(TAG, "0x%04x endpoints: temp=%u hum=%u press=%u power=%u basic=%u", iv_addr(),
             d->rec.ep[CK_TEMP], d->rec.ep[CK_HUM], d->rec.ep[CK_PRESS], d->rec.ep[CK_POWER],
             d->rec.ep[CK_BASIC]);
    schedule_save();
    iv_after_describe();
}

static void active_ep_cb(esp_zb_zdp_status_t status, uint8_t count, uint8_t *list, void *ctx)
{
    if (IV_STALE(ctx)) {
        return;
    }
    if (status != ESP_ZB_ZDP_STATUS_SUCCESS || !count || !list) {
        ESP_LOGW(TAG, "Active_EP 0x%04x failed (ZDP 0x%02x)", iv_addr(), status);
        iv_finish(false);
        return;
    }
    s_iv.n_eps = 0;
    for (uint8_t i = 0; i < count && s_iv.n_eps < sizeof(s_iv.eps); i++) {
        if (list[i] != 0 && list[i] != 242) { /* skip ZDO and Green Power endpoints */
            s_iv.eps[s_iv.n_eps++] = list[i];
        }
    }
    s_iv.ep_i = 0;
    memset(s_iv.found, 0, sizeof(s_iv.found));
    iv_next_simple_desc();
}

static void iv_start(int idx)
{
    dev_entry_t *d = &g_devs[idx];
    s_iv.dev = (int8_t)idx;
    s_iv.gen++;
    iv_touch();
    esp_zb_scheduler_alarm(iv_watchdog_cb, s_iv.gen, 2000);

    char s[17];
    dev_ieee_str(d->rec.ieee, s);
    ESP_LOGI(TAG, "Interviewing %s (0x%04x)", s, d->rec.short_addr);

    if (d->rec.flags & DEV_F_DESCRIBED) {
        s_iv.n_eps = 0;
        for (int k = 0; k < CK_COUNT; k++) {
            if (d->rec.ep[k] && !s_iv.n_eps) {
                s_iv.eps[s_iv.n_eps++] = d->rec.ep[k];
            }
        }
        iv_after_describe();
        return;
    }
    esp_zb_zdo_active_ep_req_param_t req = {.addr_of_interest = d->rec.short_addr};
    esp_zb_zdo_active_ep_req(&req, active_ep_cb, IV_CTX());
}

static void iv_kick_cb(uint8_t param)
{
    (void)param;
    if (s_iv.dev >= 0) {
        return;
    }
    for (int i = 0; i < DEV_MAX; i++) {
        if (s_iv_pending & (1UL << i)) {
            s_iv_pending &= ~(1UL << i);
            if (g_devs[i].rec.used && g_devs[i].rec.short_addr != 0xFFFF) {
                iv_start(i);
                return;
            }
        }
    }
}

/* Queue an interview. force: device just (re)joined, redo everything now. */
static void iv_request(int idx, bool force)
{
    dev_entry_t *d = &g_devs[idx];
    uint32_t now = NOW_MS();
    if (!force) {
        if ((d->rec.flags & DEV_F_BOUND) || (s_iv_pending & (1UL << idx)) || s_iv.dev == idx) {
            return;
        }
        if (d->rt.tried && now - d->rt.last_try_ms < IV_RETRY_MS) {
            return;
        }
    } else if (s_iv.dev == idx) {
        iv_finish(false); /* restart from scratch below */
    }
    d->rt.tried = true;
    d->rt.last_try_ms = now;
    s_iv_pending |= 1UL << idx;
    iv_kick_cb(0);
}

static void iv_forget(int idx)
{
    s_iv_pending &= ~(1UL << idx);
    if (s_iv.dev == idx) {
        s_iv.dev = -1;
        s_iv.gen++;
        esp_zb_scheduler_alarm(iv_kick_cb, 0, 200);
    }
}

/* Boot-time discovery of always-on devices (routers / mains sensors). */
static void match_cb(esp_zb_zdp_status_t status, uint16_t addr, uint8_t ep, void *ctx)
{
    (void)ctx;
    if (status != ESP_ZB_ZDP_STATUS_SUCCESS || addr == esp_zb_get_short_address()) {
        return;
    }
    ESP_LOGI(TAG, "Match_Desc: sensor cluster on 0x%04x/%u", addr, ep);
    int idx = dev_resolve(addr); /* unknown IEEE -> ieee_lookup_cb() queues it */
    if (idx >= 0) {
        iv_request(idx, false);
    }
}

static void find_all_sensors_cb(uint8_t param)
{
    (void)param;
    static uint16_t clusters[] = {CL_TEMP, CL_HUM, CL_PRESS};
    esp_zb_zdo_match_desc_req_param_t req = {
        .dst_nwk_addr = 0xFFFD, /* rx-on-when-idle devices */
        .addr_of_interest = 0xFFFD,
        .profile_id = ESP_ZB_AF_HA_PROFILE_ID,
        .num_in_clusters = sizeof(clusters) / sizeof(clusters[0]),
        .num_out_clusters = 0,
        .cluster_list = clusters,
    };
    esp_zb_zdo_match_cluster(&req, match_cb, NULL);
}

#else /* !CONFIG_APP_AUTO_BIND */

static void iv_request(int idx, bool force)
{
    (void)idx;
    (void)force;
}

static void iv_forget(int idx)
{
    (void)idx;
}

#endif /* CONFIG_APP_AUTO_BIND */

/* ------------------------------------------------------------------------ */
/* ZCL action callbacks                                                     */
/* ------------------------------------------------------------------------ */

static esp_err_t zb_action_handler(esp_zb_core_action_callback_id_t callback_id, const void *message)
{
    switch (callback_id) {
    case ESP_ZB_CORE_REPORT_ATTR_CB_ID: {
        const esp_zb_zcl_report_attr_message_t *msg = message;
        if (msg && msg->status == ESP_ZB_ZCL_STATUS_SUCCESS) {
            handle_attr(msg->src_address.u.short_addr, msg->src_endpoint, msg->cluster,
                        &msg->attribute);
        }
        break;
    }
    case ESP_ZB_CORE_CMD_READ_ATTR_RESP_CB_ID: {
        const esp_zb_zcl_cmd_read_attr_resp_message_t *msg = message;
        if (!msg || msg->info.status != ESP_ZB_ZCL_STATUS_SUCCESS) {
            break;
        }
        for (esp_zb_zcl_read_attr_resp_variable_t *v = msg->variables; v; v = v->next) {
            if (v->status == ESP_ZB_ZCL_STATUS_SUCCESS) {
                handle_attr(msg->info.src_address.u.short_addr, msg->info.src_endpoint,
                            msg->info.cluster, &v->attribute);
            }
        }
        break;
    }
    case ESP_ZB_CORE_CMD_REPORT_CONFIG_RESP_CB_ID: {
        const esp_zb_zcl_cmd_config_report_resp_message_t *msg = message;
        if (!msg) {
            break;
        }
        uint8_t st = msg->info.status;
        for (esp_zb_zcl_config_report_resp_variable_t *v = msg->variables; v; v = v->next) {
            if (v->status != ESP_ZB_ZCL_STATUS_SUCCESS) {
                st = v->status;
            }
        }
        ESP_LOGI(TAG, "Configure-reporting 0x%04x cluster 0x%04x: status 0x%02x",
                 msg->info.src_address.u.short_addr, msg->info.cluster, st);
        break;
    }
    default:
        ESP_LOGD(TAG, "Unhandled Zigbee action 0x%x", callback_id);
        break;
    }
    return ESP_OK;
}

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
    import_neighbors();
#if CONFIG_APP_PERMIT_JOIN_ON_BOOT
    esp_zb_scheduler_alarm(permit_join_cb, CONFIG_APP_PERMIT_JOIN_SECONDS, 100);
#endif
#if CONFIG_APP_AUTO_BIND
    esp_zb_scheduler_alarm(find_all_sensors_cb, 0, 5000);
#endif
}

static void on_device_announce(uint16_t addr, const uint8_t ieee[8])
{
    if (!ieee_is_valid(ieee) || addr == esp_zb_get_short_address()) {
        return;
    }
    bool created, changed;
    int idx = dev_upsert(ieee, addr, NOW_MS(), &created, &changed);
    dev_entry_t *d = &g_devs[idx];
    d->rt.seen = true;
    d->rt.last_seen_ms = NOW_MS();
    /* (Re)joined: its bindings may be gone (reset / re-pair), redo the setup. */
    d->rec.flags &= ~(DEV_F_DESCRIBED | DEV_F_BOUND);
    schedule_save();

    char s[17];
    dev_ieee_str(ieee, s);
    ESP_LOGI(TAG, "Device announce %s (0x%04x)%s", s, addr, created ? " - new device" : "");
    emit_event("device_joined", ieee, addr);

#if CONFIG_APP_AUTO_BIND
    /* Battery sensors stay awake only briefly after joining: ask for
     * manufacturer/model right away (most expose Basic on endpoint 1),
     * in parallel with the interview. */
    if (!(d->rec.flags & DEV_F_BASIC)) {
        read_basic(addr, d->rec.ep[CK_BASIC] ? d->rec.ep[CK_BASIC] : 1);
    }
#endif
    iv_request(idx, true);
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
        on_device_announce(p->device_short_addr, p->ieee_addr);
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
        if (!p->rejoin) {
            int idx = dev_find_ieee(p->device_addr);
            if (idx >= 0) {
                emit_event("device_left", p->device_addr, p->short_addr);
                iv_forget(idx);
                dev_remove(idx);
                schedule_save();
            }
        }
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
    ESP_LOGW(TAG, "Factory reset: leaving network, erasing Zigbee storage and device table");
    esp_zb_lock_acquire(portMAX_DELAY);
    dev_table_clear();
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

/* One {"device":{...}} line per known device, then {"status":"devices_end"}.
 * Lines are formatted under the Zigbee lock and sent after releasing it, so
 * a slow UART never stalls the stack. */
static void cmd_devices(void)
{
    static char lines[DEV_MAX][256];
    int n = 0;

    esp_zb_lock_acquire(portMAX_DELAY);
    uint32_t now = NOW_MS();
    for (int i = 0; i < DEV_MAX; i++) {
        if (g_devs[i].rec.used) {
            dev_format_line(i, now, lines[n++], sizeof(lines[0]));
        }
    }
    esp_zb_lock_release();

    for (int i = 0; i < n; i++) {
        uart_link_send_line(lines[i]);
    }
    char end[48];
    snprintf(end, sizeof(end), "{\"status\":\"devices_end\",\"count\":%d}", n);
    uart_link_send_line(end);
}

static void on_uart_line(const char *line)
{
    char out[200];

    line = skip_ws(line);
    if (line[0] != '{') {
        /* Not JSON (boot banner of the peer, noise...): ignore silently. */
        ESP_LOGD(TAG, "Ignoring non-JSON line");
        return;
    }
    if (!json_value(line, "cmd")) {
        /* JSON without "cmd" (e.g. our own lines echoed back by the peer or a
         * TX/RX loop): never answer, or an echo would start an endless loop. */
        ESP_LOGD(TAG, "Ignoring JSON line without \"cmd\"");
        return;
    }

    if (json_cmd_is(line, "status")) {
        esp_zb_lock_acquire(portMAX_DELAY);
        bool up = s_network_up || esp_zb_bdb_dev_joined();
        uint16_t pan = esp_zb_get_pan_id();
        uint8_t ch = esp_zb_get_current_channel();
        uint16_t sa = esp_zb_get_short_address();
        int ndev = dev_count();
        esp_zb_lock_release();
        if (up) {
            snprintf(out, sizeof(out),
                     "{\"status\":\"joined\",\"role\":\"%s\",\"pan\":\"0x%04X\",\"ch\":%u,"
                     "\"addr\":\"0x%04X\",\"permit_join\":%lu,\"devices\":%d}",
                     APP_ROLE_STR, pan, ch, sa, (unsigned long)permit_join_remaining_s(), ndev);
        } else {
            snprintf(out, sizeof(out), "{\"status\":\"%s\",\"role\":\"%s\"}",
                     APP_IS_COORDINATOR ? "forming" : "searching", APP_ROLE_STR);
        }
        uart_link_send_line(out);
    } else if (json_cmd_is(line, "devices")) {
        cmd_devices();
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
/* Same commands on the USB console (bench testing without the Heltec):     */
/* replies still go to UART1 and appear in the log as "TX ...".             */
/* ------------------------------------------------------------------------ */

#if CONFIG_APP_CONSOLE_COMMANDS
static void console_cmd_task(void *arg)
{
    usb_serial_jtag_driver_config_t cfg = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    if (usb_serial_jtag_driver_install(&cfg) != ESP_OK) {
        vTaskDelete(NULL);
        return;
    }
    usb_serial_jtag_vfs_use_driver(); /* logs keep working through the driver */

    char line[128];
    size_t n = 0;
    bool overflow = false;
    uint8_t c;
    for (;;) {
        if (usb_serial_jtag_read_bytes(&c, 1, portMAX_DELAY) != 1) {
            continue;
        }
        if (c == '\r' || c == '\n') {
            if (!overflow && n > 0) {
                line[n] = '\0';
                ESP_LOGI(TAG, "Console command: %s", line);
                on_uart_line(line);
            }
            n = 0;
            overflow = false;
        } else if (n < sizeof(line) - 1) {
            line[n++] = (char)c;
        } else {
            overflow = true;
        }
    }
}
#endif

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
        .measured_value = S16_INVALID,
        .min_value = -4000,  /* -40.00 C */
        .max_value = 12500,  /* 125.00 C */
    };
    ESP_ERROR_CHECK(esp_zb_cluster_list_add_temperature_meas_cluster(
        clusters, esp_zb_temperature_meas_cluster_create(&temp_cfg), ESP_ZB_ZCL_CLUSTER_SERVER_ROLE));

    /* Client roles: targets of sensor bindings, reports and read responses. */
    ESP_ERROR_CHECK(esp_zb_cluster_list_add_basic_cluster(
        clusters, esp_zb_zcl_attr_list_create(CL_BASIC), ESP_ZB_ZCL_CLUSTER_CLIENT_ROLE));
    ESP_ERROR_CHECK(esp_zb_cluster_list_add_power_config_cluster(
        clusters, esp_zb_zcl_attr_list_create(CL_POWER), ESP_ZB_ZCL_CLUSTER_CLIENT_ROLE));
    ESP_ERROR_CHECK(esp_zb_cluster_list_add_temperature_meas_cluster(
        clusters, esp_zb_zcl_attr_list_create(CL_TEMP), ESP_ZB_ZCL_CLUSTER_CLIENT_ROLE));
    ESP_ERROR_CHECK(esp_zb_cluster_list_add_pressure_meas_cluster(
        clusters, esp_zb_zcl_attr_list_create(CL_PRESS), ESP_ZB_ZCL_CLUSTER_CLIENT_ROLE));
    ESP_ERROR_CHECK(esp_zb_cluster_list_add_humidity_meas_cluster(
        clusters, esp_zb_zcl_attr_list_create(CL_HUM), ESP_ZB_ZCL_CLUSTER_CLIENT_ROLE));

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
    dev_table_load();

    ESP_ERROR_CHECK(uart_link_init(on_uart_line));

    esp_zb_platform_config_t platform = {
        .radio_config = {.radio_mode = ZB_RADIO_MODE_NATIVE},
        .host_config = {.host_connection_mode = ZB_HOST_CONNECTION_MODE_NONE},
    };
    ESP_ERROR_CHECK(esp_zb_platform_config(&platform));

    xTaskCreate(zigbee_task, "zigbee_main", 6144, NULL, 5, NULL);
#if CONFIG_APP_BUTTON_ENABLE
    xTaskCreate(button_task, "boot_btn", 2560, NULL, 4, NULL);
#endif
#if CONFIG_APP_CONSOLE_COMMANDS
    xTaskCreate(console_cmd_task, "console_cmd", 4096, NULL, 3, NULL);
#endif
}
