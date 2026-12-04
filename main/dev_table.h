/*
 * Table of known Zigbee devices (sensors), keyed by their permanent IEEE
 * address. The persistent part (IEEE, current short address, endpoints of
 * the supported clusters, manufacturer / model) is stored in NVS; the last
 * measured values are kept in RAM only.
 *
 * Not thread-safe: call from the Zigbee task, or with the Zigbee lock held.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifndef HOST_TEST
#include "sdkconfig.h"
#endif

#ifdef CONFIG_APP_MAX_DEVICES
#define DEV_MAX CONFIG_APP_MAX_DEVICES
#else
#define DEV_MAX 16
#endif

#define DEV_STR_MAX 32 /* manufacturer / model, as in the ZCL Basic cluster */

/* Cluster "kinds" we care about; ep[kind] = endpoint hosting it (0 = none). */
enum {
    CK_TEMP,  /* 0x0402 Temperature Measurement */
    CK_HUM,   /* 0x0405 Relative Humidity Measurement */
    CK_PRESS, /* 0x0403 Pressure Measurement */
    CK_POWER, /* 0x0001 Power Configuration */
    CK_BASIC, /* 0x0000 Basic */
    CK_COUNT
};

#define DEV_F_DESCRIBED 0x01 /* active endpoints + simple descriptors known */
#define DEV_F_BOUND     0x02 /* interview done: bindings + reporting configured */
#define DEV_F_BASIC     0x04 /* manufacturer / model read */

typedef struct {
    uint8_t used;
    uint8_t flags;
    uint8_t ieee[8]; /* little-endian, as the Zigbee stack stores it */
    uint16_t short_addr;
    uint8_t ep[CK_COUNT];
    char manuf[DEV_STR_MAX + 1];
    char model[DEV_STR_MAX + 1];
} dev_rec_t;

typedef struct {
    uint32_t last_seen_ms; /* valid when seen */
    uint32_t last_try_ms;  /* last interview / IEEE lookup attempt */
    bool seen;             /* heard from since boot */
    bool tried;
    bool temp_valid, hum_valid, press_valid, batt_valid, volt_valid;
    bool batt_pending;     /* a battery line is scheduled */
    int16_t temp;          /* 0.01 degC */
    uint16_t hum;          /* 0.01 %RH */
    int16_t press;         /* hPa (ZCL MeasuredValue, 0.1 kPa) */
    uint8_t batt_raw;      /* 0.5 % units */
    uint8_t volt_raw;      /* 100 mV units */
    uint8_t power_ep;
} dev_rt_t;

typedef struct {
    dev_rec_t rec;
    dev_rt_t rt;
} dev_entry_t;

extern dev_entry_t g_devs[DEV_MAX];

/* NVS persistence. load() starts empty on any mismatch. */
void dev_table_load(void);
int dev_table_save(void); /* returns 0 on success */
void dev_table_clear(void);

int dev_count(void);
int dev_find_ieee(const uint8_t ieee[8]);
int dev_find_short(uint16_t short_addr);

/*
 * Insert or update (ieee, short_addr). The short address is removed from any
 * other entry (addresses can be reused). When the table is full, the least
 * recently seen entry is evicted. Returns the index; *created / *changed
 * (optional) tell whether persistent data changed.
 */
int dev_upsert(const uint8_t ieee[8], uint16_t short_addr, uint32_t now_ms, bool *created,
               bool *changed);
void dev_remove(int idx);

/* "00158d0001234567": MSB first, lowercase, 16 chars + NUL. */
void dev_ieee_str(const uint8_t ieee[8], char out[17]);

/* Copy a ZCL character string ([len][chars...]) into dst, sanitised so it
 * can be embedded in JSON without escaping. Returns true if dst changed. */
bool dev_set_zcl_str(char dst[DEV_STR_MAX + 1], const uint8_t *zcl_str);

/* Decimal from hundredths without float printf: 2050 -> "20.5", -55 -> "-0.55". */
void fmt_centi(int32_t v, char *out, size_t len);

/* One {"device":{...}} line (no '\n'). Returns its length (< cap). */
int dev_format_line(int idx, uint32_t now_ms, char *out, size_t cap);

/* Measurement line prefix: {"ieee":"...","src":"0xF5CE","ep":1,
 * (ieee is null when unknown). Returns its length. */
int dev_format_prefix(const uint8_t *ieee_or_null, uint16_t src, uint8_t ep, char *out,
                      size_t cap);
