#include "dev_table.h"

#include <stdio.h>
#include <string.h>

#ifndef HOST_TEST
#include "esp_log.h"
#include "nvs.h"
#include "sdkconfig.h"
static const char *TAG = "dev_table";
#else
#define ESP_LOGI(tag, ...) ((void)0)
#define ESP_LOGW(tag, ...) ((void)0)
#endif

#define NVS_NS      "h2zb"
#define NVS_KEY     "devs"
#define NVS_KEY_VER "devs_ver"
#define TABLE_VER   1

dev_entry_t g_devs[DEV_MAX];

/* ------------------------------------------------------------------------ */
/* Persistence                                                              */
/* ------------------------------------------------------------------------ */

#ifndef HOST_TEST
void dev_table_load(void)
{
    static dev_rec_t recs[DEV_MAX];
    memset(g_devs, 0, sizeof(g_devs));

    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) {
        ESP_LOGI(TAG, "No stored device table");
        return;
    }
    uint8_t ver = 0;
    size_t len = sizeof(recs);
    if (nvs_get_u8(h, NVS_KEY_VER, &ver) == ESP_OK && ver == TABLE_VER &&
        nvs_get_blob(h, NVS_KEY, recs, &len) == ESP_OK && len == sizeof(recs)) {
        for (int i = 0; i < DEV_MAX; i++) {
            g_devs[i].rec = recs[i];
            g_devs[i].rec.manuf[DEV_STR_MAX] = '\0';
            g_devs[i].rec.model[DEV_STR_MAX] = '\0';
        }
        ESP_LOGI(TAG, "Loaded %d known device(s)", dev_count());
    } else {
        ESP_LOGW(TAG, "Stored device table absent or incompatible, starting empty");
    }
    nvs_close(h);
}

int dev_table_save(void)
{
    static dev_rec_t recs[DEV_MAX];
    for (int i = 0; i < DEV_MAX; i++) {
        recs[i] = g_devs[i].rec;
    }
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NS, NVS_READWRITE, &h);
    if (err == ESP_OK) {
        err = nvs_set_u8(h, NVS_KEY_VER, TABLE_VER);
        if (err == ESP_OK) {
            err = nvs_set_blob(h, NVS_KEY, recs, sizeof(recs));
        }
        if (err == ESP_OK) {
            err = nvs_commit(h);
        }
        nvs_close(h);
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Saving device table failed: %s", esp_err_to_name(err));
        return -1;
    }
    ESP_LOGI(TAG, "Device table saved (%d device(s))", dev_count());
    return 0;
}

void dev_table_clear(void)
{
    memset(g_devs, 0, sizeof(g_devs));
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) == ESP_OK) {
        nvs_erase_all(h);
        nvs_commit(h);
        nvs_close(h);
    }
}
#endif

/* ------------------------------------------------------------------------ */
/* Lookup / update                                                          */
/* ------------------------------------------------------------------------ */

int dev_count(void)
{
    int n = 0;
    for (int i = 0; i < DEV_MAX; i++) {
        n += g_devs[i].rec.used ? 1 : 0;
    }
    return n;
}

int dev_find_ieee(const uint8_t ieee[8])
{
    for (int i = 0; i < DEV_MAX; i++) {
        if (g_devs[i].rec.used && memcmp(g_devs[i].rec.ieee, ieee, 8) == 0) {
            return i;
        }
    }
    return -1;
}

int dev_find_short(uint16_t short_addr)
{
    for (int i = 0; i < DEV_MAX; i++) {
        if (g_devs[i].rec.used && g_devs[i].rec.short_addr == short_addr) {
            return i;
        }
    }
    return -1;
}

static int pick_slot(uint32_t now_ms)
{
    int victim = -1;
    uint32_t oldest_age = 0;
    for (int i = 0; i < DEV_MAX; i++) {
        if (!g_devs[i].rec.used) {
            return i;
        }
        /* Never heard since boot = oldest possible. */
        uint32_t age = g_devs[i].rt.seen ? now_ms - g_devs[i].rt.last_seen_ms : UINT32_MAX;
        if (victim < 0 || age > oldest_age) {
            victim = i;
            oldest_age = age;
        }
    }
    char s[17];
    dev_ieee_str(g_devs[victim].rec.ieee, s);
    ESP_LOGW(TAG, "Device table full (%d), forgetting %s", DEV_MAX, s);
    return victim;
}

int dev_upsert(const uint8_t ieee[8], uint16_t short_addr, uint32_t now_ms, bool *created,
               bool *changed)
{
    bool cr = false, ch = false;
    int idx = dev_find_ieee(ieee);
    if (idx < 0) {
        idx = pick_slot(now_ms);
        memset(&g_devs[idx], 0, sizeof(g_devs[idx]));
        g_devs[idx].rec.used = 1;
        memcpy(g_devs[idx].rec.ieee, ieee, 8);
        g_devs[idx].rec.short_addr = short_addr;
        cr = ch = true;
    } else if (g_devs[idx].rec.short_addr != short_addr) {
        g_devs[idx].rec.short_addr = short_addr;
        ch = true;
    }
    /* A short address belongs to one device only. */
    for (int i = 0; i < DEV_MAX; i++) {
        if (i != idx && g_devs[i].rec.used && g_devs[i].rec.short_addr == short_addr) {
            g_devs[i].rec.short_addr = 0xFFFF;
            ch = true;
        }
    }
    if (created) {
        *created = cr;
    }
    if (changed) {
        *changed = ch;
    }
    return idx;
}

void dev_remove(int idx)
{
    if (idx >= 0 && idx < DEV_MAX) {
        memset(&g_devs[idx], 0, sizeof(g_devs[idx]));
    }
}

/* ------------------------------------------------------------------------ */
/* Formatting                                                               */
/* ------------------------------------------------------------------------ */

void dev_ieee_str(const uint8_t ieee[8], char out[17])
{
    static const char hex[] = "0123456789abcdef";
    for (int i = 0; i < 8; i++) {
        out[2 * i] = hex[ieee[7 - i] >> 4];
        out[2 * i + 1] = hex[ieee[7 - i] & 0x0F];
    }
    out[16] = '\0';
}

bool dev_set_zcl_str(char dst[DEV_STR_MAX + 1], const uint8_t *zcl_str)
{
    char tmp[DEV_STR_MAX + 1];
    size_t n = 0;
    if (zcl_str) {
        n = zcl_str[0] == 0xFF ? 0 : zcl_str[0]; /* 0xFF = invalid string */
        if (n > DEV_STR_MAX) {
            n = DEV_STR_MAX;
        }
        for (size_t i = 0; i < n; i++) {
            char c = (char)zcl_str[1 + i];
            if (c == '\0') {
                n = i;
                break;
            }
            /* Keep it printable ASCII and JSON-safe. */
            tmp[i] = (c < 0x20 || c > 0x7E || c == '"' || c == '\\') ? '_' : c;
        }
    }
    while (n > 0 && tmp[n - 1] == ' ') {
        n--;
    }
    tmp[n] = '\0';
    if (strcmp(dst, tmp) == 0) {
        return false;
    }
    memcpy(dst, tmp, n + 1);
    return true;
}

void fmt_centi(int32_t v, char *out, size_t len)
{
    const char *sign = "";
    if (v < 0) {
        sign = "-";
        v = -v;
    }
    int32_t ip = v / 100, fp = v % 100;
    if (fp % 10 == 0) {
        snprintf(out, len, "%s%ld.%ld", sign, (long)ip, (long)(fp / 10));
    } else {
        snprintf(out, len, "%s%ld.%02ld", sign, (long)ip, (long)fp);
    }
}

int dev_format_prefix(const uint8_t *ieee_or_null, uint16_t src, uint8_t ep, char *out,
                      size_t cap)
{
    if (ieee_or_null) {
        char s[17];
        dev_ieee_str(ieee_or_null, s);
        return snprintf(out, cap, "{\"ieee\":\"%s\",\"src\":\"0x%04X\",\"ep\":%u,", s, src, ep);
    }
    return snprintf(out, cap, "{\"ieee\":null,\"src\":\"0x%04X\",\"ep\":%u,", src, ep);
}

static size_t clamp_len(int n, size_t cap)
{
    return n < 0 ? 0 : ((size_t)n >= cap ? cap - 1 : (size_t)n);
}

int dev_format_line(int idx, uint32_t now_ms, char *out, size_t cap)
{
    static const char *const names[] = {"temp", "hum", "press", "batt"};
    const dev_entry_t *d = &g_devs[idx];
    char ieee[17];
    dev_ieee_str(d->rec.ieee, ieee);

    uint8_t ep = 0;
    for (int k = 0; k < CK_COUNT && !ep; k++) {
        ep = d->rec.ep[k];
    }

    size_t n = clamp_len(snprintf(out, cap,
                                  "{\"device\":{\"ieee\":\"%s\",\"src\":\"0x%04X\",\"ep\":%u,"
                                  "\"manuf\":\"%s\",\"model\":\"%s\",\"clusters\":[",
                                  ieee, d->rec.short_addr, ep, d->rec.manuf, d->rec.model),
                         cap);
    bool first = true;
    for (int k = CK_TEMP; k <= CK_POWER; k++) {
        if (d->rec.ep[k]) {
            n += clamp_len(snprintf(out + n, cap - n, "%s\"%s\"", first ? "" : ",", names[k]),
                           cap - n);
            first = false;
        }
    }
    n += clamp_len(snprintf(out + n, cap - n, "],\"ready\":%s,\"last_seen\":",
                            (d->rec.flags & DEV_F_BOUND) ? "true" : "false"),
                   cap - n);
    if (d->rt.seen) {
        n += clamp_len(snprintf(out + n, cap - n, "%lu",
                                (unsigned long)((now_ms - d->rt.last_seen_ms) / 1000)),
                       cap - n);
    } else {
        n += clamp_len(snprintf(out + n, cap - n, "null"), cap - n);
    }
    if (d->rt.temp_valid) {
        char t[16];
        fmt_centi(d->rt.temp, t, sizeof(t));
        n += clamp_len(snprintf(out + n, cap - n, ",\"temp\":%s", t), cap - n);
    }
    n += clamp_len(snprintf(out + n, cap - n, "}}"), cap - n);
    return (int)n;
}
