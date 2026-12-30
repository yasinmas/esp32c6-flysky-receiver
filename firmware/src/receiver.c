/*
 * FlySky AFHDS 2A receiver for the ESP32-C6, without an external radio chip.
 *
 * Modified in December 2026 from main/families/c5_c6_c61/receiver.c of ESP-SDR
 * (https://github.com/ESPARGOS/esp-sdr, GPL-3.0-or-later).
 * The use of the PHY tone generator follows
 * https://github.com/RomanLut/esp32-s3-elrs-receiver (GPL-3.0-or-later).
 * Protocol reference: https://github.com/pascallanger/DIY-Multiprotocol-TX-Module
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
/* Shared ESP32-C5/C6/C61 burst receiver. Chip differences: target-selected chip.h. */
#include <inttypes.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include "driver/usb_serial_jtag.h"
#include "esp_cpu.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_phy_cert_test.h"
#include "esp_rom_crc.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "heap_memory_layout.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/uart.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_attr.h"
#include "esp_cpu.h"
#include "esp_mac.h"
#include "soc/soc.h"
#include "riscv/rv_utils.h"
#include "hal/usb_serial_jtag_ll.h"

#ifndef CONFIG_IDF_TARGET_ESP32C6
#define CONFIG_IDF_TARGET_ESP32C6 0
#endif
#include "chip.h"
#include "burst_serial.h"
#include "burst_gpio.h"
#include "burst_version.h"
#include "spectrum.h"
#if CONFIG_IDF_TARGET_ESP32C61 || CONFIG_IDF_TARGET_ESP32C6
#include "ring_capture.h"
#endif
#include "rx_tuning.h"
#include "rx_recalibration.h"
#if CONFIG_IDF_TARGET_ESP32C5 || CONFIG_IDF_TARGET_ESP32C61
#include "esp_private/esp_modem_clock.h"
#endif
extern void phy_stop_tx_tone(unsigned);
extern void phy_pbus_workmode(void);
extern void phy_pbus_xpd_rx_on(unsigned);
extern void phy_pbus_xpd_tx_off(void);
extern void phy_set_rxclk_en(unsigned);
extern void phy_chip_set_chan(unsigned, unsigned);
extern void phy_rx_filter_mode(unsigned);
static unsigned frequency_mhz = 2412;
static bool rx_ready;
#if CONFIG_IDF_TARGET_ESP32C5
static unsigned rx_channel_mode;
#endif
#if !CONFIG_IDF_TARGET_ESP32C6
static int rx_filter = -1; /* -1 restores the PHY-calibrated automatic mode. */
#endif
static int rx_analog_filter = -1;
#if CONFIG_IDF_TARGET_ESP32C61 || CONFIG_IDF_TARGET_ESP32C6
#define RX_FILTER_REG 4u
#else
#define RX_FILTER_REG 6u
#endif
extern unsigned phy_chip_i2c_readReg(unsigned, unsigned, unsigned);
extern void phy_i2c_writeReg(unsigned, unsigned, unsigned, unsigned);
/* RX-only analog capacitance. Preserve PHY calibration between snapshots,
 * across retunes; zero is the widest tested code, not bypass. */
static void rx_analog_apply(unsigned saved[2]) {
    for (unsigned j = 0; j < 2; j++) {
        saved[j] = phy_chip_i2c_readReg(0x67, 1, RX_FILTER_REG + j);
        if (rx_analog_filter >= 0)
            phy_i2c_writeReg(0x67, 1, RX_FILTER_REG + j, (saved[j] & ~63u) | (unsigned)rx_analog_filter);
    }
}
static void rx_analog_restore(const unsigned saved[2]) {
    if (rx_analog_filter >= 0)
        for (unsigned j = 0; j < 2; j++) phy_i2c_writeReg(0x67, 1, RX_FILTER_REG + j, saved[j]);
}

/* Required by the stock RF test archive; no shell is exposed. */
int cmd_parse(char *cmd, char *name, int *argc, char **argv) {
    (void)cmd;
    (void)name;
    (void)argc;
    (void)argv;
    return -1;
}
#define send_bytes burst_serial_send
static void reply(const char *s) {
    (void)send_bytes(s, strlen(s));
}
#include "burst_gain.h"
#include "burst_limits.h"

static void prepare_rx(void) {
    static unsigned calibrated_mhz;
    if (rx_ready && !rx_recalibration_stale()) return;
#if CONFIG_IDF_TARGET_ESP32C61
    burst_gain_mirror(-1);
    if (gain_defaults_saved) {
        REG_WRITE(0x600a7094u, gain_init_saved);
        REG_WRITE(0x600a713cu, gain_threshold_saved);
        gain_defaults_saved = false;
    }
#endif
    if (calibrated_mhz != frequency_mhz || rx_recalibration_stale()) {
        rx_recalibrate(frequency_mhz);
        calibrated_mhz = frequency_mhz;
    }
#if CONFIG_IDF_TARGET_ESP32C5
    phy_chip_set_chan(frequency_mhz, rx_channel_mode);
#else
    phy_chip_set_chan(frequency_mhz, 0);
#endif
    phy_stop_tx_tone(1);
    phy_pbus_workmode();
    phy_pbus_xpd_tx_off();
    phy_pbus_xpd_rx_on(1);
    phy_set_rxclk_en(1);
#if !CONFIG_IDF_TARGET_ESP32C6
    if (rx_filter >= 0) phy_rx_filter_mode((unsigned)rx_filter);
#endif
    gain_apply();
#if CONFIG_IDF_TARGET_ESP32C6
    rx_lo_select(rx_lo_plan(frequency_mhz).alternate);
    esp_rom_delay_us(3000);
#endif
    rx_ready = true;
}
#include "filter_probe.h"

#include "burst_capture.h"
#if defined(SAMPLE_RATE_PROBE) && CONFIG_IDF_TARGET_ESP32C5
/* Volatile, bounded dump-clock/source investigation; excluded from releases. */
static unsigned probe_source, probe_clock, probe_adc = 4;
extern void phy_adc_rate_set(unsigned);
extern unsigned phy_chip_i2c_readReg(unsigned, unsigned, unsigned);
extern void phy_i2c_writeReg(unsigned, unsigned, unsigned, unsigned);
static bool probe_capture;
#endif
/* The CAPPHASE wait and the trigger run from IRAM (stock_capture() is inlined
 * here): after a retune or other commands this code is not in the flash
 * cache, and loading it would delay the trigger by several microseconds. */
static bool IRAM_ATTR __attribute__((noinline)) stock_capture_aligned(unsigned n, unsigned divider,
                                                                      int64_t *start) {
    if (!burst_phase_begin()) return false;
    *start = esp_timer_get_time();
    bool done = stock_capture(n, divider);
    burst_phase_end(); /* normally already ended at the trigger */
    return done;
}

static int64_t fs_capture_start; /* when the last capture began, us */

static bool acquire_iq(unsigned n, unsigned divider, unsigned *capture_us) {
#if CONFIG_IDF_TARGET_ESP32C6
    if (divider != 0 && divider != 1 && divider != 6) {
        reply("ERR rate\n");
        return false;
    }
#endif
    prepare_rx();

    for (unsigned j = 0; j < n; j++) IQ_BUFFER[j] = 0xa5a0055au;
    for (unsigned j = 0; j < 4; j++) IQ_BUFFER[n + j] = 0x5a5aa5a5u ^ j;
    unsigned analog_saved[2];
    rx_analog_apply(analog_saved);
    uint32_t owner = REG_READ(SRAM_OWNER_REG);
#if defined(SAMPLE_RATE_PROBE) && CONFIG_IDF_TARGET_ESP32C5
    unsigned adc_saved = phy_chip_i2c_readReg(0x66, 0, 4);
    uint32_t adc_digital_saved = REG_READ(0x600a0448);
    if (probe_adc < 2) phy_adc_rate_set(probe_adc);
#endif
    bool done = true;
    int64_t start = 0;
#if CONFIG_IDF_TARGET_ESP32C5
    if (burst_phase.armed) {
        /* Run adctrig() once so that it is in the flash cache: after a
         * restart, a retune or a gain change it is not, and the aligned
         * capture would start late. */
        stock_capture(256, divider);
        for (unsigned j = 0; j < 256; j++) IQ_BUFFER[j] = 0xa5a0055au;
    }
#endif
    /* Vendor selector 0 maps to raw source 15 and pulses the software trigger.
     * In particular, do NOT set CTRL bit 17 as in the C61 continuous backend:
     * on this C5 it produced only a short, incomplete snapshot. */
#if defined(SAMPLE_RATE_PROBE) && CONFIG_IDF_TARGET_ESP32C5
    if (probe_capture && probe_source > 0) {
        start = esp_timer_get_time();
        /* Seed stock packing/clock setup, then bounded raw-source capture. */
        adctrig(255, 0, 0, probe_clock * 2u, 0, 0, 0, 0, 0);
        for (unsigned j = 0; j < n; j++) IQ_BUFFER[j] = 0xa5a0055au;
        uint32_t mode = REG_READ(0x600a9008);
        REG_WRITE(0x600a9008, (mode & ~0x001e0000u) | ((probe_source - 1) << 17));
        REG_WRITE(SRAM_OWNER_REG, (owner & ~0xf00u) | 0x10200u);
        uint32_t ctrl = 0x80000000u | n;
        REG_WRITE(0x600a9004, ctrl);
        REG_WRITE(0x600a9004, ctrl | (1u << 19));
        REG_WRITE(0x600a9004, ctrl);
        int64_t wait_start = esp_timer_get_time();
        while (!(REG_READ(0x600a9004) & (1u << 22)) && esp_timer_get_time() - wait_start < 20000) {}
        REG_WRITE(0x600a9004, 0);
        REG_WRITE(0x600a9008, mode);
    } else
        done = stock_capture_aligned(n, probe_capture ? probe_clock : divider, &start);
#else
    done = stock_capture_aligned(n, divider, &start);
#endif
    uint32_t elapsed = (uint32_t)(esp_timer_get_time() - start);
#if defined(SAMPLE_RATE_PROBE) && CONFIG_IDF_TARGET_ESP32C5
    if (probe_adc < 2) {
        phy_i2c_writeReg(0x66, 0, 4, adc_saved);
        REG_WRITE(0x600a0448, adc_digital_saved);
    }
#endif
    REG_WRITE(SRAM_OWNER_REG, owner);
    rx_analog_restore(analog_saved);
    if (!done) {
        reply("ERR capture_timeout\n");
        return false;
    }
    for (unsigned j = 0; j < n; j++) {
        if (IQ_BUFFER[j] == 0xa5a0055au) {
            reply("ERR capture_timeout\n");
            return false;
        }
    }
    for (unsigned j = 0; j < 4; j++) {
        if (IQ_BUFFER[n + j] != (0x5a5aa5a5u ^ j)) {
            reply("ERR capture_overrun\n");
            return false;
        }
    }
    fs_capture_start = start;
    *capture_us = elapsed;
    return true;
}

static bool spectrum_acquire(unsigned n, unsigned rate, const uint32_t **data, unsigned *elapsed) {
    bool ok = acquire_iq(n, rate, elapsed);
    *data = IQ_BUFFER;
    return ok;
}

#include "ring_probe.h"

static bool capture(unsigned n, unsigned divider, unsigned format) {
    unsigned elapsed;
    if (!acquire_iq(n, divider, &elapsed)) return false;
    return burst_send_capture(n, format, elapsed);
}

#if CONFIG_IDF_TARGET_ESP32C61 || CONFIG_IDF_TARGET_ESP32C6
static bool ring_test(const char *line) {
    unsigned ms, rate, stride = 1, upf = 1, det = 0, n = 256, stats = 0;
    char extra;
    int fields =
        sscanf(line, "SPEC %u %u %u %u %u %u %u %c", &ms, &stride, &upf, &det, &rate, &n, &stats, &extra);
    bool spec = fields == 6 || fields == 7;
    if (spec && (n != 256 || burst_serial_port() == BURST_SERIAL_UART)) return false;
#ifdef RING_PROBE
    if (!spec)
        spec =
            sscanf(line, "RINGSPEC %u %u %u %u %u %u %c", &ms, &stride, &upf, &det, &rate, &n, &extra) == 6;
    if (!spec && sscanf(line, "RINGTEST %u %u %c", &ms, &rate, &extra) != 2) return false;
#else
    if (!spec) return false;
#endif
    if (ms > 86400000u || !ring_capture_rate_hz(rate) || !stride || !upf || det > 1 || stats > 1 ||
        stride > 64 || upf > 1000 || n != 256) {
        reply("ERR spec_args\n");
        return true;
    }
    if (spec) {
        ring_capture_init();
        char h[80];
        snprintf(h, sizeof(h), "SPEC %u %u %u %u\n", n, ring_capture_rate_hz(rate), RING_THRESHOLD,
                 frequency_mhz);
        reply(h);
    }
    prepare_rx();
    unsigned saved[2];
    rx_analog_apply(saved);
    ring_config_t cfg = {.mode = spec ? RING_MODE_SPEC : RING_MODE_STATS,
                         .rate = rate,
                         .duration_ms = ms,
                         .nfft = n,
                         .stride = stride,
                         .units_per_frame = upf,
                         .max_hold = det == 1,
                         .stats = stats != 0};
    ring_result_t r;
    ring_capture_run(&cfg, &r);
    rx_analog_restore(saved);
    char h[200];
    snprintf(h, sizeof(h), "%s %u %u %u %llu %llu %u %u %u %u %u %u %u\n", spec ? "SPECEND" : "RINGTEST",
             (unsigned)r.status, (unsigned)r.detail, (unsigned)r.units, (unsigned long long)r.pairs,
             (unsigned long long)r.elapsed_us, (unsigned)r.late_max, (unsigned)r.work_max, (unsigned)r.frames,
             (unsigned)r.drops, (unsigned)r.abandoned, (unsigned)r.ffts, r.stopped_by_host);
    reply(h);
    return true;
}
#endif

static void handle_command(char *line);

/* ---------------- FlySky AFHDS 2A decoder (integer only) ---------------- */
#pragma GCC push_options
#pragma GCC optimize("O3")
#define FS_N      16380          /* samples at 16 MS/s */
#define FS_M      (FS_N / 4)     /* after decimation: 4 MS/s, 8 samples/bit */
#define FS_CENTRE 2418           /* MHz, until the scan picks a better one */
#define FS_SHORT  14400          /* samples needed when the packet time is known */

static int16_t fs_sin[1024];
static const uint32_t *fs_raw;   /* captured words: I in bits 0-9, Q in 10-19 */
static int32_t fs_dci, fs_dcq;
static int16_t fs_d[FS_M];
static uint8_t fs_ham[128];      /* 7-bit word -> nibble | corrected << 4 */

static int fs_pos;               /* sync position in the last decode, 0.25 us units */

static int fs_inv;               /* discriminator polarity of the last sync */

static void fs_init(void) {
    /* quarter-wave symmetric sine from a rotating integer phasor */
    int64_t c = 1 << 30, s = 0;
    const int64_t cd = 1073721611, sd = 6588356; /* cos, sin of 2*pi/1024, Q30 */
    for (int k = 0; k < 1024; k++) {
        fs_sin[k] = (int16_t)(s >> 16);          /* amplitude 16384 */
        int64_t nc = (c * cd - s * sd) >> 30;
        s = (s * cd + c * sd) >> 30;
        c = nc;
    }
    for (int w = 0; w < 128; w++) {
        for (int v = 0; v < 16; v++) {
            int d0 = v >> 3 & 1, d1 = v >> 2 & 1, d2 = v >> 1 & 1, d3 = v & 1;
            int code = v << 3 | (d0 ^ d1 ^ d2) << 2 | (d1 ^ d2 ^ d3) << 1 | (d0 ^ d1 ^ d3);
            int dist = __builtin_popcount(w ^ code);
            if (dist <= 1) fs_ham[w] = v | dist << 4;
        }
    }
}

static void fs_fft256(int32_t *re, int32_t *im) {
    for (int i = 1, j = 0; i < 256; i++) {
        int bit = 128;
        for (; j & bit; bit >>= 1) j ^= bit;
        j |= bit;
        if (i < j) {
            int32_t t = re[i]; re[i] = re[j]; re[j] = t;
            t = im[i]; im[i] = im[j]; im[j] = t;
        }
    }
    for (int len = 2; len <= 256; len <<= 1)
        for (int k = 0; k < len / 2; k++) {
            int a = k * (1024 / len);
            int32_t wr = fs_sin[(a + 256) & 1023], wi = -fs_sin[a];
            for (int i = k; i < 256; i += len) {
                int j = i + len / 2;
                int32_t tr = (re[j] * wr - im[j] * wi) >> 14, ti = (re[j] * wi + im[j] * wr) >> 14;
                re[j] = re[i] - tr; im[j] = im[i] - ti;
                re[i] += tr; im[i] += ti;
            }
        }
}

static inline void fs_sample(int n, int32_t *i, int32_t *q) {
    uint32_t w = fs_raw[n];
    *i = ((int32_t)(w << 22) >> 22) - fs_dci;
    *q = ((int32_t)(w << 12) >> 22) - fs_dcq;
}

/* Two strongest carriers, as NCO steps (bin * 4 of a 1024 table). */
static void fs_carriers(int step[2]) {
    static uint32_t peak[256];
    static int32_t re[256], im[256];
    memset(peak, 0, sizeof(peak));
    for (int at = 0; at + 256 <= FS_N; at += 768) {
        for (int k = 0; k < 256; k++) { fs_sample(at + k, &re[k], &im[k]); re[k] >>= 1; im[k] >>= 1; }
        fs_fft256(re, im);
        for (int k = 0; k < 256; k++) {
            uint32_t p = (uint32_t)(((int64_t)re[k] * re[k] + (int64_t)im[k] * im[k]) >> 8);
            if (p > peak[k]) peak[k] = p;
        }
    }
    for (int n = 0; n < 2; n++) {
        uint64_t best = 0;
        int where = 0;
        for (int f = -112; f <= 112; f++) {      /* +-7 MHz */
            uint64_t sum = 0;
            for (int k = -4; k <= 4; k++) sum += peak[(f + k) & 255];
            if (sum > best) { best = sum; where = f; }
        }
        step[n] = where * 4;
        for (int k = -16; k <= 16; k++) peak[(where + k) & 255] = 0;
    }
}

static int32_t fs_atan2(int32_t y, int32_t x) {  /* pi = 32768 */
    int32_t ay = y < 0 ? -y : y, ax = x < 0 ? -x : x;
    if (!(ax | ay)) return 0;
    if ((ax | ay) >= (1 << 23)) { ax >>= 12; ay >>= 12; }
    if ((ax | ay) >= (1 << 17)) { ax >>= 6; ay >>= 6; }
    int32_t a = ax >= ay ? ay * 8192 / ax : 16384 - ax * 8192 / ay;
    if (x < 0) a = 32768 - a;
    return y < 0 ? -a : a;
}

/* Mix to 0 Hz, low-pass, decimate, FM demodulate into fs_d. Returns length. */
static IRAM_ATTR int fs_demod(int step, int count) {
    int32_t mi[16] = {0}, mq[16] = {0}, di[4] = {0}, dq[4] = {0};
    int32_t si = 0, sq = 0, pi = 0, pq = 0;
    unsigned ph = 0;
    int m = 0, out = 0;
    for (int n = 0; n < count; n++, ph += (unsigned)step) {
        int32_t i, q, c = fs_sin[(ph + 256) & 1023], s = fs_sin[ph & 1023];
        fs_sample(n, &i, &q);
        int32_t x = (i * c + q * s) >> 14, y = (q * c - i * s) >> 14;
        si += x - mi[n & 15]; sq += y - mq[n & 15];  /* 16-sample boxcar */
        mi[n & 15] = x; mq[n & 15] = y;
        if (n < 15 || (n & 3) != 3) continue;        /* keep every 4th */
        di[m & 3] = si; dq[m & 3] = sq;
        if (++m < 4) continue;
        int32_t zi = di[0] + di[1] + di[2] + di[3];  /* second boxcar */
        int32_t zq = dq[0] + dq[1] + dq[2] + dq[3];
        zi >>= 1; zq >>= 1;                          /* products now fit 32 bits */
        int32_t cr = zi * pi + zq * pq, ci = zq * pi - zi * pq;
        int32_t a = fs_atan2(ci, cr);
        fs_d[out++] = a > 32767 ? 32767 : a;
        pi = zi; pq = zq;
    }
    for (int k = 0; k + 4 < out; k++)                /* smooth */
        fs_d[k] = (fs_d[k] + fs_d[k + 1] + fs_d[k + 2] + fs_d[k + 3] + fs_d[k + 4]) / 5;
    return out - 4;
}

/* Find preamble + ID 0x5475C52A; write the following coded bits. */
static IRAM_ATTR int fs_sync(int len, uint8_t *bits, int max) {
    const uint64_t sync = 0x55555475C52AULL; /* preamble tail + ID */
    int best = -1, best_inv = 0, best_end = 0;
    int32_t best_score = 0, best_dc = 0;
    int32_t sum = 0;
    for (int k = 0; k < 128; k++) sum += fs_d[k];    /* 16 preamble bits */
    for (int s = 0; s + 48 * 8 < len; sum += fs_d[s + 128] - fs_d[s], s++) {
        int32_t dc = sum / 128;
        int wrong = 0;
        int32_t score = 0;
        for (int b = 0; b < 48; b++) {
            int want = (int)(sync >> (47 - b) & 1);
            int32_t v = fs_d[s + b * 8 + 4] - dc;
            score += want ? v : -v;
            wrong += (v > 0) != want;
            if (wrong > 2 && b + 1 - wrong > 2) break;   /* neither polarity */
        }
        int inv = score < 0;
        if (inv) { wrong = 48 - wrong; score = -score; }
        if (wrong <= 2 && score > best_score) {
            if (best < 0) best_end = s + 8;
            best = s; best_score = score; best_dc = dc; best_inv = inv;
        }
        if (best >= 0 && s >= best_end) break;
    }
    if (best < 0) return 0;
    fs_pos = best;
    fs_inv = best_inv;
    int n = 0;
    for (int p = best + 48 * 8 + 4; p < len && n < max; p += 8) bits[n++] = (fs_d[p] > best_dc) ^ best_inv;
    return n;
}

static uint8_t fs_id[8];
static int fs_hits;              /* clean matches of fs_id; locked at 3 */
static uint8_t fs_seen[9];       /* last clean packet header from any radio */
static bool fs_seen_new;
static unsigned fs_ch[6];
static bool fs_binding;          /* learn a new transmitter only while true */

static bool fs_feed(const uint8_t *bits, int nbits) {
    uint8_t p[40], err[40];
    int len = nbits / 14;
    if (len > 40) len = 40;
    for (int i = 0; i < len; i++) {
        int a = 0, b = 0;
        for (int k = 0; k < 7; k++) { a = a << 1 | bits[i * 14 + k]; b = b << 1 | bits[i * 14 + 7 + k]; }
        p[i] = (fs_ham[a] & 15) << 4 | (fs_ham[b] & 15);
        err[i] = (fs_ham[a] >> 4) + (fs_ham[b] >> 4);
    }
    if (len >= 9) {
        int bad = 0;
        for (int i = 0; i < 9; i++) bad += err[i];
        if (!bad) { memcpy(fs_seen, p, 9); fs_seen_new = true; }
    }
    if (len < 15 || p[0] != 0x58) return false;
    if (fs_hits < 3) {
        if (!fs_binding) return false;
        for (int i = 1; i <= 8; i++) if (err[i]) return false;
        if (memcmp(fs_id, p + 1, 8)) { memcpy(fs_id, p + 1, 8); fs_hits = 0; }
        fs_hits++;
        return false;
    }
    int differ = 0;
    for (int i = 0; i < 8; i++) differ += p[1 + i] != fs_id[i];
    if (differ > 1) return false;
    bool updated = false;
    for (int c = 0; c < 6; c++) {
        int i = 9 + 2 * c;
        if (i + 2 > len || err[i] + err[i + 1] > 1) continue;
        unsigned v = p[i] | p[i + 1] << 8;
        if (v >= 900 && v <= 2100) { fs_ch[c] = v; updated = true; }
    }
    return updated;
}

/* Process FS_N captured words. */
/* step: the known carrier of this hop slot, or NULL to search for it. */
static bool fs_process(const uint32_t *raw, int count, const int *known, int *used) {
    static uint8_t bits[560];
    fs_raw = raw;
    fs_dci = fs_dcq = 0;
    int32_t mi = 0, mq = 0, i, q;
    for (int n = 0; n < count; n += 8) { fs_sample(n, &i, &q); mi += i; mq += q; }
    fs_dci = mi / (count / 8); fs_dcq = mq / (count / 8);
    int step[2];
    int tries = 2;
    if (known) { step[0] = *known; tries = 1; }
    else fs_carriers(step);
    for (int c = 0; c < tries; c++) {
        *used = step[c];
        int n = fs_sync(fs_demod(step[c], count), bits, sizeof(bits));
        if (n >= 210 && fs_feed(bits, n)) return true;
    }
    return false;
}

/* ---------------- main loop: capture, decode, print ---------------- */
static void say(const char *s) {
    (void)usb_serial_jtag_write_bytes(s, strlen(s), 0);
    size_t space = 0, len = strlen(s);
    if (uart_get_tx_buffer_free_size(UART_NUM_0, &space) == ESP_OK && space >= len)
        uart_write_bytes(UART_NUM_0, s, len);
}

/* ---- CRC: read the END of a packet (bytes 6..39) ----
 * CRC-16, polynomial 0x1021, sent high byte first (found on real packets).
 * Bytes 0..5 are not in this capture. They never change for one bound model,
 * so their CRC state is learned once and reused. */
#define FS_TAIL_DELAY 228        /* us after the expected sync pattern */
#define FS_TAIL_BITS  (34 * 14)

static bool fs_crc_known;
static uint16_t fs_crc_state;    /* CRC state after packet byte 5 */

static uint16_t fs_crc(uint16_t r, const uint8_t *p, int n) {
    while (n--) {
        r ^= (uint16_t)(*p++ << 8);
        for (int k = 0; k < 8; k++) r = r & 0x8000 ? (uint16_t)(r << 1 ^ 0x1021) : (uint16_t)(r << 1);
    }
    return r;
}

/* The state from which the 32 body bytes lead to `end` (the CRC run backwards). */
static uint16_t fs_crc_back(const uint8_t *body, uint16_t end) {
    uint16_t x = end ^ fs_crc(0, body, 32);
    for (int k = 0; k < 32 * 8; k++) x = x & 1 ? (uint16_t)((x ^ 0x1021) >> 1 | 0x8000) : (uint16_t)(x >> 1);
    return x;
}

/* Looks for a packet tail in the capture. With the state known, only a tail
 * with a correct CRC is accepted. While learning, its channels must match the
 * ones just decoded from packet starts. *at gets the position of byte 6. */
static bool fs_tail_any;         /* measuring the original receiver */

static IRAM_ATTR bool fs_tail(const uint32_t *raw, int step, uint8_t *t, int *at) {
    int32_t mi = 0, mq = 0, i, q;
    fs_raw = raw;
    fs_dci = fs_dcq = 0;
    for (int n = 0; n < FS_N; n += 8) { fs_sample(n, &i, &q); mi += i; mq += q; }
    fs_dci = mi / (FS_N / 8); fs_dcq = mq / (FS_N / 8);
    int len = fs_demod(step, FS_N);

    /* slicing level: half way between the two FSK tones */
    int32_t mean = 0, high = 0, low = 0;
    int nh = 0, nl = 0;
    for (int k = 100; k < 3500; k++) mean += fs_d[k];
    mean /= 3400;
    for (int k = 100; k < 3500; k++) {
        if (fs_d[k] > mean) { high += fs_d[k]; nh++; }
        else { low += fs_d[k]; nl++; }
    }
    if (!nh || !nl) return false;
    int32_t dc = (high / nh + low / nl) / 2;

    uint8_t want[42];            /* coded receiver ID, packet bytes 6..8 */
    for (int b = 0; b < 3; b++)
        for (int n = 0; n < 2; n++) {
            int v = n ? fs_id[5 + b] & 15 : fs_id[5 + b] >> 4;
            int d0 = v >> 3 & 1, d1 = v >> 2 & 1, d2 = v >> 1 & 1, d3 = v & 1;
            int code = v << 3 | (d0 ^ d1 ^ d2) << 2 | (d1 ^ d2 ^ d3) << 1 | (d0 ^ d1 ^ d3);
            for (int k = 0; k < 7; k++) want[b * 14 + n * 7 + k] = code >> (6 - k) & 1;
        }
    for (int s = 0; s < 800 && s + (FS_TAIL_BITS - 1) * 8 + 4 < len; s++) {
        int wrong = 0;
        for (int b = 0; b < 42 && wrong <= 2; b++) wrong += ((fs_d[s + b * 8 + 4] > dc) ^ fs_inv) != want[b];
        if (wrong > 2) continue;
        int fixed = 0;
        const int16_t *d = &fs_d[s + 4];
        for (int b = 0; b < 34 && fixed <= 6; b++) {
            int w[2] = {0, 0};
            for (int n = 0; n < 2; n++)
                for (int k = 0; k < 7; k++, d += 8) w[n] = w[n] << 1 | ((*d > dc) ^ fs_inv);
            t[b] = (fs_ham[w[0]] & 15) << 4 | (fs_ham[w[1]] & 15);
            fixed += (fs_ham[w[0]] >> 4) + (fs_ham[w[1]] >> 4);
        }
        if (fixed > 6 || memcmp(t, fs_id + 5, 3)) continue;
        if (fs_tail_any) {
            if (fixed > 1) continue;
            *at = s;
            return true;
        }
        if (t[31] != 0) continue;
        if (fs_crc_known) {
            if (fs_crc(fs_crc_state, t, 32) != (uint16_t)(t[32] << 8 | t[33])) continue;
        } else {
            if (fixed > 1) continue;
            bool same = true;
            for (int c = 0; c < 6; c++) {
                int diff = (int)(t[3 + 2 * c] | t[4 + 2 * c] << 8) - (int)fs_ch[c];
                same = same && diff > -20 && diff < 20;
            }
            if (!same) continue;
        }
        *at = s;
        return true;
    }
    return false;
}
#pragma GCC pop_options

/* ---------------- packet timing: AFHDS 2A sends every 3850 us, 16-channel hop ---------------- */
#define FS_PERIOD 3850.0
#define FS_LEAD   100            /* us of capture before the expected sync pattern */

static struct { int step; bool good; uint8_t misses; } fs_slot[16];
static bool fs_synced;
static double fs_anchor, fs_period = FS_PERIOD;  /* time and number of one reference packet */
static int64_t fs_anchor_n, fs_last_hit, fs_retry;
static int fs_outliers;

static void fs_unsync(void) {
    memset(fs_slot, 0, sizeof(fs_slot));
    fs_synced = false;
    fs_period = FS_PERIOD;
    fs_outliers = 0;
}

/* Next packet worth capturing whose sync pattern is at or after `earliest`. */
static int64_t fs_plan(int64_t earliest, double *when) {
    if (earliest - fs_retry > 3000000) {         /* give skipped slots another chance */
        for (int s = 0; s < 16; s++) if (!fs_slot[s].good) fs_slot[s].misses = 0;
        fs_retry = earliest;
    }
    int64_t k = (int64_t)((earliest - fs_anchor) / fs_period) + 1;
    for (int i = 0; i < 16; i++) {
        int s = (int)((fs_anchor_n + k + i) & 15);
        if (fs_slot[s].good || fs_slot[s].misses < 4) { k += i; break; }
    }
    *when = fs_anchor + k * fs_period;
    return fs_anchor_n + k;
}

static void fs_hit(double t, int step) {
    fs_last_hit = (int64_t)t;
    if (!fs_synced) {
        fs_anchor = t; fs_anchor_n = 0; fs_synced = true;
    } else {
        int64_t k = (int64_t)((t - fs_anchor) / fs_period + 0.5);
        double e = t - (fs_anchor + k * fs_period);
        if (e > 400 || e < -400) {               /* does not fit the timing */
            if (++fs_outliers >= 3) fs_unsync();
            return;
        }
        fs_outliers = 0;
        fs_anchor += k * fs_period + 0.5 * e;
        fs_anchor_n += k;
        if (k > 0) fs_period += 0.1 * e / k;
        if (fs_period > FS_PERIOD + 5) fs_period = FS_PERIOD + 5;
        if (fs_period < FS_PERIOD - 5) fs_period = FS_PERIOD - 5;
    }
    int s = (int)(fs_anchor_n & 15);
    fs_slot[s].good = true; fs_slot[s].misses = 0; fs_slot[s].step = step;
}

static void fs_miss(int64_t n) {
    int s = (int)(n & 15);
    if (fs_slot[s].misses < 255) fs_slot[s].misses++;
    if (fs_slot[s].good && fs_slot[s].misses >= 25) fs_slot[s].good = false;
}

#define FS_BIND_PIN GPIO_NUM_9   /* BOOT button: press while running to bind */

static void fs_bind_load(void) {
    nvs_handle_t h;
    size_t size = sizeof(fs_id);
    if (nvs_open("flysky", NVS_READONLY, &h) != ESP_OK) return;
    if (nvs_get_blob(h, "id", fs_id, &size) == ESP_OK && size == sizeof(fs_id)) fs_hits = 3;
    nvs_close(h);
}

static bool fs_bind_save(void) {
    nvs_handle_t h;
    if (nvs_open("flysky", NVS_READWRITE, &h) != ESP_OK) return false;
    bool ok = nvs_set_blob(h, "id", fs_id, sizeof(fs_id)) == ESP_OK && nvs_commit(h) == ESP_OK;
    nvs_close(h);
    return ok;
}

#define FS_SCAN_FIRST 2409
#define FS_SCAN_STEP  6
#define FS_SCAN_COUNT 12
#define FS_SCAN_DWELL 600000     /* us per centre */

static int fs_channels(void) {
    int n = 0;
    for (int s = 0; s < 16; s++) n += fs_slot[s].good;
    return n;
}

/* Retune but keep the packet timing, which does not depend on the centre. */
static void fs_tune(int mhz) {
    frequency_mhz = mhz;
    rx_ready = false;
    prepare_rx();                /* this chip only retunes here */
    memset(fs_slot, 0, sizeof(fs_slot));
    fs_last_hit = esp_timer_get_time();
}

/* ---------------- servo outputs: CH1..CH6 ---------------- */
#define FS_SERVO_HZ    50
#define FS_FAILSAFE_US 500000

static const int fs_pin[6] = {18, 19, 20, 21, 22, 2};
static unsigned fs_hist[6][3], fs_out[6]; /* 0 = no pulse */

static uint8_t fs_bus;           /* send o: 0 PWM, 1 i-BUS, 2 S.BUS */

static void fs_pwm_duty(int c) {
    unsigned us = fs_bus == 0 ? fs_out[c] : 0;
    uint32_t duty = (uint32_t)((uint64_t)us * FS_SERVO_HZ * 65536 / 1000000);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)c, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)c);
}

static void fs_pwm(int c, unsigned us) {
    if (fs_out[c] == us) return;
    fs_out[c] = us;
    fs_pwm_duty(c);
}

static void fs_pwm_apply(void) {
    for (int c = 0; c < 6; c++) fs_pwm_duty(c);
}

static void fs_pwm_init(void) {
    ledc_timer_config_t timer = {.speed_mode = LEDC_LOW_SPEED_MODE, .duty_resolution = LEDC_TIMER_16_BIT,
                                 .timer_num = LEDC_TIMER_0, .freq_hz = FS_SERVO_HZ, .clk_cfg = LEDC_AUTO_CLK};
    ESP_ERROR_CHECK(ledc_timer_config(&timer));
    for (int c = 0; c < 6; c++) {
        ledc_channel_config_t ch = {.gpio_num = fs_pin[c], .speed_mode = LEDC_LOW_SPEED_MODE,
                                    .channel = (ledc_channel_t)c, .timer_sel = LEDC_TIMER_0, .duty = 0};
        ESP_ERROR_CHECK(ledc_channel_config(&ch));
    }
}

/* Normal stick movement goes out at once. A big jump must be seen twice,
 * which stops a single wrong number without delaying the sticks. */
#define FS_JUMP_US 350

static void fs_outputs_update(void) {
    for (int c = 0; c < 6; c++) {
        unsigned v = fs_ch[c], last = fs_hist[c][0];
        if (!v) continue;
        fs_hist[c][0] = v;
        unsigned from_out = v > fs_out[c] ? v - fs_out[c] : fs_out[c] - v;
        unsigned from_last = v > last ? v - last : last - v;
        if (from_out <= FS_JUMP_US || from_last <= FS_JUMP_US) fs_pwm(c, v);
    }
}

/* Signal lost: sticks centred, throttle low, switches stay. */
static void fs_failsafe(void) {
    static const unsigned safe[6] = {1500, 1500, 1000, 1500, 0, 0};
    for (int c = 0; c < 6; c++) {
        if (safe[c] && fs_out[c]) fs_pwm(c, safe[c]);
        memset(fs_hist[c], 0, sizeof(fs_hist[c]));
    }
}

static void fs_outputs_off(void) {
    for (int c = 0; c < 6; c++) fs_pwm(c, 0);
    memset(fs_hist, 0, sizeof(fs_hist));
}

/* Send 'd' in the serial monitor to switch the status lines on or off. */
/* ---------------- telemetry reply (experimental, off until 't' is sent) ----------------
 * GFSK from the PHY tone generator. Register use taken from turnaround.h of
 * github.com/RomanLut/esp32-s3-elrs-receiver (GPL-3.0-or-later). */
#define FS_TONE1 0x600a0420u   /* bit 29 12-bit mode, bit 18 on, 17:10 -attenuation, 9:0 freq/156.25 kHz */
#define FS_TFRAC 0x600a042cu   /* 1:0 quarter steps of the tone frequency */
#define FS_TGATE 0x600a0414u   /* 1:0 cleared while the tone plays */
#define FS_TONE_ATT 98         /* about 20 dB below full power */
#define FS_REPLY_BYTES 38
#define FS_REPLY_BITS  (64 + (FS_REPLY_BYTES + 2) * 14)
#define FS_DEV_KHZ     180

extern void ram_txcal_debuge_mode(unsigned), set_txclk_en(unsigned);

static bool fs_tm_on = true;    /* send t */
static int fs_tm_shift = -117;  /* original receiver: reply 1885 us after the radio */
static int fs_tm_mirror = -1;  /* send m: flips the sign of the channel offset */
static unsigned fs_tm_sent;
static bool fs_sweep;            /* send s: try reply times until the radio reacts */
static int64_t fs_sweep_step;

/* 1 = high tone, decided from the radio itself: this receiver's spectrum is
 * mirrored, so fs_inv == 1 means the radio sends a 1 as the higher frequency. */
static bool fs_tm_flip;          /* the other polarity, tried by the sweep */

static void fs_tm_store(void) {
    nvs_handle_t h;
    if (nvs_open("flysky", NVS_READWRITE, &h) != ESP_OK) return;
    (void)nvs_set_i16(h, "shift", (int16_t)fs_tm_shift);
    (void)nvs_set_u8(h, "tm", fs_tm_on);
    (void)nvs_set_u8(h, "flip", fs_tm_flip);
    (void)nvs_commit(h);
    nvs_close(h);
}

static void fs_tm_load(void) {
    nvs_handle_t h;
    int16_t shift = 0;
    uint8_t on = 0;
    if (nvs_open("flysky", NVS_READONLY, &h) != ESP_OK) return;
    if (nvs_get_i16(h, "shift", &shift) == ESP_OK) fs_tm_shift = shift;
    if (nvs_get_u8(h, "tm", &on) == ESP_OK) fs_tm_on = on != 0;
    if (nvs_get_u8(h, "flip", &on) == ESP_OK) fs_tm_flip = on != 0;
    nvs_close(h);
}
static bool fs_tx_test;         /* send x: repeat the reply at 2442 MHz */

#define FS_CRC_INIT 0x1D0F       /* confirmed on the original receiver's replies */

/* The bits on air: preamble, ID, then Hamming-coded payload and CRC. */
static uint8_t fs_my_id[4], fs_tx_id[4];
static bool fs_bind_tx;           /* send the bind answer instead of telemetry */
static uint8_t fs_bind_state = 1; /* byte 9 of the bind answer: 1, then 2 */
static unsigned fs_errors;        /* lost packets, percent */
static int fs_test_tag;          /* TX test: requested offset, sent in bytes 17..18 */

static unsigned fs_volt_value(void);

static void fs_reply_bits(uint8_t *bits) {
    uint8_t p[FS_REPLY_BYTES + 2];

    memset(p, 0xff, sizeof(p));
    p[0] = 0xaa;                                   /* telemetry packet */
    memcpy(p + 1, fs_id, 8);
    unsigned volt = fs_volt_value();
    const uint8_t sensors[] = {0x00, 0, (uint8_t)volt, (uint8_t)(volt >> 8),   /* IntV */
                               0xfe, 0, (uint8_t)fs_errors, 0};                /* Err, percent */
    memcpy(p + 9, sensors, sizeof(sensors));
    if (fs_bind_tx) {
        p[0] = 0xbc;
        memcpy(p + 1, fs_tx_id, 4);
        memcpy(p + 5, fs_my_id, 4);
        memset(p + 9, 0xff, FS_REPLY_BYTES - 9);
        p[9] = fs_bind_state;
        p[10] = 0x00;
    }
    if (fs_test_tag) { p[17] = fs_test_tag & 255; p[18] = fs_test_tag >> 8 & 255; }
    p[37] = 0x00;                                  /* as the original receiver sends it */
    uint16_t crc = fs_crc(FS_CRC_INIT, p, FS_REPLY_BYTES);
    p[FS_REPLY_BYTES] = crc >> 8;
    p[FS_REPLY_BYTES + 1] = crc & 255;

    int n = 0;
    for (int k = 0; k < 32; k++) bits[n++] = k & 1;
    for (int k = 31; k >= 0; k--) bits[n++] = 0x5475C52Au >> k & 1;
    for (int b = 0; b < FS_REPLY_BYTES + 2; b++)
        for (int h = 4; h >= 0; h -= 4) {
            int v = p[b] >> h & 15;
            int d0 = v >> 3 & 1, d1 = v >> 2 & 1, d2 = v >> 1 & 1, d3 = v & 1;
            int code = v << 3 | (d0 ^ d1 ^ d2) << 2 | (d1 ^ d2 ^ d3) << 1 | (d0 ^ d1 ^ d3);
            for (int k = 6; k >= 0; k--) bits[n++] = code >> k & 1;
        }
}

/* Frequency in kHz from the receive LO, as quarter steps of 156.25 kHz. */
static int fs_quarters(int khz) {
    int x = khz * 16;                              /* 156.25 kHz / 4 = 625/16 kHz */
    return (x >= 0 ? x + 312 : x - 312) / 625;
}

static uint8_t fs_hop[16];       /* the radio's hop channels: MHz = 2400 + n / 2 */
static bool fs_hop_ok;

static void fs_hop_store(void) {
    nvs_handle_t h;
    if (nvs_open("flysky", NVS_READWRITE, &h) != ESP_OK) return;
    if (nvs_set_blob(h, "hop", fs_hop, 16) == ESP_OK) (void)nvs_commit(h);
    nvs_close(h);
}

static void fs_hop_load(void) {
    nvs_handle_t h;
    size_t size = 16;
    fs_hop_ok = false;
    if (nvs_open("flysky", NVS_READONLY, &h) != ESP_OK) return;
    fs_hop_ok = nvs_get_blob(h, "hop", fs_hop, &size) == ESP_OK && size == 16;
    nvs_close(h);
}

/* The hop channel, from the carrier step measured while receiving (500 kHz grid). */
static int fs_channel_khz(int step, int centre_mhz) {
    int rf = centre_mhz * 1000 + fs_tm_mirror * (step * 125 / 8);
    if (fs_hop_ok) {
        /* a channel outside +-8 MHz folds into the capture, 16 MHz away from where it is */
        int measured = rf - centre_mhz * 1000;
        for (int k = 0; k < 16; k++) {
            int off = fs_hop[k] * 500 - (centre_mhz - 2400) * 1000;
            int diff = ((off - measured) % 16000 + 24000) % 16000 - 8000;
            if (diff > -400 && diff < 400) return off;
        }
    }
    rf = (rf + 250) / 500 * 500;
    return rf - centre_mhz * 1000;
}
/* Sends one reply that starts at `launch` (us). Four frequency updates per bit
 * round off the edges. */
static uint8_t fs_tm_bits[FS_REPLY_BITS], fs_tm_wave[FS_REPLY_BITS * 4];

static void IRAM_ATTR fs_tone_play(const uint32_t *tone, const uint32_t *frac, uint32_t deadline) {
    for (int n = 0; n < FS_REPLY_BITS * 4; n++, deadline += 80) { /* 0.5 us at 160 MHz */
        int w = fs_tm_wave[n];
        while ((int32_t)(esp_cpu_get_cycle_count() - deadline) < 0) {}
        *(volatile uint32_t *)FS_TFRAC = frac[w];
        *(volatile uint32_t *)FS_TONE1 = tone[w];
    }
}

/* offset_khz: from the receive frequency */
static bool fs_transmit(int centre, int64_t launch) {
    fs_reply_bits(fs_tm_bits);
    for (int n = 0; n < FS_REPLY_BITS * 4; n++) {
        int bit = n / 4, sub = n & 3;
        int now = fs_tm_bits[bit] * 4, level = now;
        if (sub == 0 && bit) level = (fs_tm_bits[bit - 1] * 4 + now) / 2;
        if (sub == 3 && bit + 1 < FS_REPLY_BITS) level = (fs_tm_bits[bit + 1] * 4 + 3 * now) / 4;
        fs_tm_wave[n] = (!fs_inv != fs_tm_flip) ? 4 - level : level;                     /* 0 = low tone ... 4 = high tone */
    }
    const uint32_t tone0 = REG_READ(FS_TONE1) & ~BIT(18), frac0 = REG_READ(FS_TFRAC);
    const uint32_t gate0 = REG_READ(FS_TGATE);
    int att = FS_TONE_ATT;
    uint32_t tone[5], frac[5];
    for (int w = 0; w < 5; w++) {
        int q = fs_quarters(centre - FS_DEV_KHZ + w * FS_DEV_KHZ / 2);
        tone[w] = (tone0 & 0xf0000000u) | BIT(18) | (((unsigned)-att & 255) << 10) | ((q >> 2) & 1023);
        frac[w] = (frac0 & ~3u) | (q & 3);
    }
    ram_txcal_debuge_mode(0);
    bool sent = false;
    while (esp_timer_get_time() < launch - 200) {}
    portDISABLE_INTERRUPTS();
    int64_t left = launch - esp_timer_get_time();
    if (left > 0 && left < 400) {
        REG_WRITE(FS_TGATE, gate0 & ~3u);
        fs_tone_play(tone, frac, esp_cpu_get_cycle_count() + (uint32_t)left * 160);
        sent = true;
    }
    REG_WRITE(FS_TONE1, tone0);                    /* tone off */
    REG_WRITE(FS_TFRAC, frac0);
    portENABLE_INTERRUPTS();
    REG_WRITE(FS_TGATE, gate0);
    set_txclk_en(0);
    rx_ready = false;                              /* full receive set-up again */
    prepare_rx();
    return sent;
}

static bool fs_debug = true;

/* ---- measure the original receiver (send r) ---- */
#define FS_REF_COUNT 20
static int fs_ref;               /* 0 off, 1 measuring its delay, 2 checking its CRC */
static int fs_ref_n, fs_ref_tails, fs_ref_delay[FS_REF_COUNT], fs_ref_us;
static unsigned fs_ref_tries;

static int fs_compare_int(const void *a, const void *b) { return *(const int *)a - *(const int *)b; }

/* One capture aimed at the reply that follows the radio packet at `when`. */
static void fs_ref_capture(int step, int64_t when, int64_t latency) {
    static const int probe[4] = {1500, 1800, 2100, 2400};
    int offset = fs_ref == 2 ? fs_ref_us + 228 : fs_ref_n ? fs_ref_delay[fs_ref_n - 1] - 200 : probe[fs_ref_tries / 8 % 4];
    int64_t start_at = when + offset;
    while (esp_timer_get_time() < start_at - latency) {}
    unsigned elapsed;
    fs_ref_tries++;
    if (!acquire_iq(FS_N, 6 /* 16 MS/s */, &elapsed)) return;
    char text[200];
    if (fs_ref == 1) {
        static uint8_t bits[560];
        uint8_t p[9];
        fs_raw = IQ_BUFFER;
        fs_dci = fs_dcq = 0;
        int n = fs_sync(fs_demod(step, FS_N), bits, sizeof(bits));
        if (n < 9 * 14) return;
        for (int i = 0; i < 9; i++) {
            int a = 0, b = 0;
            for (int k = 0; k < 7; k++) { a = a << 1 | bits[i * 14 + k]; b = b << 1 | bits[i * 14 + 7 + k]; }
            p[i] = (fs_ham[a] & 15) << 4 | (fs_ham[b] & 15);
        }
        if (p[0] != 0xaa || memcmp(p + 1, fs_id, 8)) return;
        int delay = (int)((double)fs_capture_start + fs_pos * 0.25 - (double)when);
        fs_ref_delay[fs_ref_n++] = delay;
        snprintf(text, sizeof(text), "original reply %d us after the radio (%d/%d)\r\n", delay, fs_ref_n, FS_REF_COUNT);
        say(text);
        if (fs_ref_n == FS_REF_COUNT) {
            qsort(fs_ref_delay, FS_REF_COUNT, sizeof(int), fs_compare_int);
            fs_ref_us = fs_ref_delay[FS_REF_COUNT / 2];
            fs_tm_shift = fs_ref_us - 32 - 1970;   /* our launch is the start of the preamble */
            fs_tm_flip = false;
            fs_tm_store();
            fs_ref = 2;
            fs_ref_tries = 0;
            snprintf(text, sizeof(text), "REPLY DELAY %d us, saved shift %d. Checking its CRC...\r\n", fs_ref_us, fs_tm_shift);
            say(text);
        }
    } else {
        uint8_t t[34], head[9];
        int at;
        fs_tail_any = true;
        bool got = fs_tail(IQ_BUFFER, step, t, &at);
        fs_tail_any = false;
        if (got) {
            memcpy(head + 1, fs_id, 8);
            head[0] = 0xaa;
            uint16_t crc = fs_crc(fs_crc(FS_CRC_INIT, head, 6), t, 32);
            int len = snprintf(text, sizeof(text), "R ");
            for (int b = 0; b < 34; b++) len += snprintf(text + len, sizeof(text) - len, "%02x", t[b]);
            snprintf(text + len, sizeof(text) - len, " crc %s\r\n", crc == (t[32] << 8 | t[33]) ? "OK" : "BAD");
            say(text);
            fs_ref_tails++;
        }
        if (fs_ref_tails >= 8 || fs_ref_tries > 600) {
            fs_ref = 0;
            say("MEASURE DONE. Switch the original receiver off, then send t.\r\n");
        }
    }
}
static bool fs_crc_on = true;    /* send k to switch the CRC check off and on */

static void fs_crc_store(void) {
    nvs_handle_t h;
    if (nvs_open("flysky", NVS_READWRITE, &h) != ESP_OK) return;
    if (fs_crc_known) (void)nvs_set_u16(h, "crc", fs_crc_state);
    else (void)nvs_erase_key(h, "crc");
    (void)nvs_commit(h);
    nvs_close(h);
}

/* The scan result belongs to the binding too. 0 erases it. */
static void fs_freq_store(unsigned mhz) {
    nvs_handle_t h;
    if (nvs_open("flysky", NVS_READWRITE, &h) != ESP_OK) return;
    if (mhz) (void)nvs_set_u16(h, "freq", (uint16_t)mhz);
    else (void)nvs_erase_key(h, "freq");
    (void)nvs_commit(h);
    nvs_close(h);
}

static unsigned fs_freq_load(void) {
    nvs_handle_t h;
    uint16_t mhz = 0;
    if (fs_hits < 3 || nvs_open("flysky", NVS_READONLY, &h) != ESP_OK) return 0;
    if (nvs_get_u16(h, "freq", &mhz) != ESP_OK || mhz < 2400 || mhz > 2484) mhz = 0;
    nvs_close(h);
    return mhz;
}

static void fs_crc_load(void) {
    nvs_handle_t h;
    if (fs_hits < 3 || nvs_open("flysky", NVS_READONLY, &h) != ESP_OK) return;
    fs_crc_known = nvs_get_u16(h, "crc", &fs_crc_state) == ESP_OK;
    nvs_close(h);
}

/* Three tails in a row must give the same state before it is trusted. */
static bool fs_crc_learn(const uint8_t *t) {
    static uint16_t last;
    static int count;
    uint16_t s = fs_crc_back(t, (uint16_t)(t[32] << 8 | t[33]));
    count = s == last ? count + 1 : 1;
    last = s;
    if (count < 3) return false;
    fs_crc_state = s;
    fs_crc_known = true;
    count = 0;
    return true;
}

static void say(const char *s);

static void fs_debug_load(void) {
    nvs_handle_t h;
    uint8_t v = 1;
    if (nvs_open("flysky", NVS_READONLY, &h) != ESP_OK) return;
    if (nvs_get_u8(h, "debug", &v) == ESP_OK) fs_debug = v != 0;
    nvs_close(h);
}

static void fs_debug_save(void) {
    nvs_handle_t h;
    if (nvs_open("flysky", NVS_READWRITE, &h) != ESP_OK) return;
    if (nvs_set_u8(h, "debug", fs_debug) == ESP_OK) (void)nvs_commit(h);
    nvs_close(h);
}

#define FS_ADC_CHANNEL ADC_CHANNEL_0 /* GPIO0 */
#define FS_BUS_PIN 1
/* ---------------- battery voltage and i-BUS / S.BUS output ---------------- */
#define FS_DIVIDER 11            /* 100k from battery to the pin, 10k from the pin to GND */

static void say(const char *s);
static bool fs_vpin;             /* send v: false = report a fixed 5.00 V, true = read the pin */
static unsigned fs_volt = 500;   /* 0.01 V */
static bool fs_copy_request;     /* send j: copy the ID of an already bound receiver */
static volatile bool fs_link;    /* fresh data from the radio */
static adc_oneshot_unit_handle_t fs_adc;
static adc_cali_handle_t fs_cali;
static esp_timer_handle_t fs_bus_timer;

static void fs_setting(const char *key, uint8_t *value, bool save) {
    nvs_handle_t h;
    if (nvs_open("flysky", save ? NVS_READWRITE : NVS_READONLY, &h) != ESP_OK) return;
    if (!save) (void)nvs_get_u8(h, key, value);
    else if (nvs_set_u8(h, key, *value) == ESP_OK) (void)nvs_commit(h);
    nvs_close(h);
}

static void fs_volt_read(void) {
    if (!fs_vpin) { fs_volt = 500; return; }
    int sum = 0, raw, mv = 0;
    for (int k = 0; k < 16; k++) {
        if (adc_oneshot_read(fs_adc, FS_ADC_CHANNEL, &raw) != ESP_OK) return;
        sum += raw;
    }
    if (adc_cali_raw_to_voltage(fs_cali, sum / 16, &mv) == ESP_OK) fs_volt = (unsigned)mv * FS_DIVIDER / 10;
}

static void fs_bus_send(void *unused) {
    static unsigned tick;
    uint8_t f[32];
    if (fs_bus == 0 || !fs_out[2]) return;            /* nothing before the first signal */
    if (fs_bus == 1) {                               /* i-BUS: silence means signal lost */
        if (!fs_link) return;
        uint16_t sum = 0xffff;
        f[0] = 0x20; f[1] = 0x40;
        for (int c = 0; c < 14; c++) {
            unsigned v = c < 6 && fs_out[c] ? fs_out[c] : 1500;
            f[2 + 2 * c] = v & 255;
            f[3 + 2 * c] = v >> 8;
        }
        for (int k = 0; k < 30; k++) sum -= f[k];
        f[30] = sum & 255; f[31] = sum >> 8;
        uart_write_bytes(UART_NUM_1, f, 32);
    } else {                                         /* S.BUS: 16 x 11 bit, every 14 ms */
        if (tick++ & 1) return;
        memset(f, 0, 25);
        f[0] = 0x0f;
        for (int c = 0; c < 16; c++) {
            int us = c < 6 && fs_out[c] ? (int)fs_out[c] : 1500;
            unsigned v = (unsigned)(992 + (us - 1500) * 8 / 5);
            for (int b = 0; b < 11; b++)
                if (v >> b & 1) f[1 + (c * 11 + b) / 8] |= 1 << ((c * 11 + b) % 8);
        }
        f[23] = fs_link ? 0 : 0x0c;                  /* frame lost + failsafe */
        uart_write_bytes(UART_NUM_1, f, 25);
    }
}

static void fs_bus_setup(void) {
    uart_config_t cfg = {.baud_rate = fs_bus == 2 ? 100000 : 115200, .data_bits = UART_DATA_8_BITS,
                         .parity = fs_bus == 2 ? UART_PARITY_EVEN : UART_PARITY_DISABLE,
                         .stop_bits = fs_bus == 2 ? UART_STOP_BITS_2 : UART_STOP_BITS_1,
                         .source_clk = UART_SCLK_DEFAULT};
    ESP_ERROR_CHECK(uart_param_config(UART_NUM_1, &cfg));
    ESP_ERROR_CHECK(uart_set_line_inverse(UART_NUM_1, fs_bus == 2 ? UART_SIGNAL_TXD_INV : 0));
}

static void fs_extras_init(void) {
    uint8_t v = 0;
    fs_setting("vpin", &v, false);
    fs_vpin = v != 0;
    fs_setting("mode", &fs_bus, false);
    adc_oneshot_unit_init_cfg_t unit = {.unit_id = ADC_UNIT_1};
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit, &fs_adc));
    adc_oneshot_chan_cfg_t ch = {.atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_DEFAULT};
    ESP_ERROR_CHECK(adc_oneshot_config_channel(fs_adc, FS_ADC_CHANNEL, &ch));
#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    adc_cali_curve_fitting_config_t cal = {.unit_id = ADC_UNIT_1, .atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_DEFAULT};
    ESP_ERROR_CHECK(adc_cali_create_scheme_curve_fitting(&cal, &fs_cali));
#else
    adc_cali_line_fitting_config_t cal = {.unit_id = ADC_UNIT_1, .atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_DEFAULT,
                                          .default_vref = 1100};
    ESP_ERROR_CHECK(adc_cali_create_scheme_line_fitting(&cal, &fs_cali));
#endif
    ESP_ERROR_CHECK(uart_driver_install(UART_NUM_1, 256, 256, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_set_pin(UART_NUM_1, FS_BUS_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    fs_bus_setup();
    const esp_timer_create_args_t timer = {.callback = fs_bus_send, .name = "rcbus"};
    ESP_ERROR_CHECK(esp_timer_create(&timer, &fs_bus_timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(fs_bus_timer, 7000));
}

static bool fs_extra_key(char key) {
    char text[96];
    if (key == 'v') {
        fs_vpin = !fs_vpin;
        uint8_t v = fs_vpin;
        fs_setting("vpin", &v, true);
        fs_volt_read();
        snprintf(text, sizeof(text), "voltage: %s, now %u.%02u V\r\n", fs_vpin ? "from pin" : "fixed", fs_volt / 100,
                 fs_volt % 100);
    } else if (key == 'o') {
        esp_timer_stop(fs_bus_timer);
        fs_bus = (fs_bus + 1) % 3;
        fs_setting("mode", &fs_bus, true);
        fs_pwm_apply();
        fs_bus_setup();
        esp_timer_start_periodic(fs_bus_timer, 7000);
        snprintf(text, sizeof(text), "output: %s\r\n", fs_bus == 0 ? "PWM" : fs_bus == 1 ? "i-BUS" : "S.BUS");
    } else if (key == 'j') {
        fs_copy_request = true;
        return true;
    } else {
        return false;
    }
    say(text);
    return true;
}

static unsigned fs_volt_value(void) { return fs_volt; }

/* The CRC state after packet bytes 0..5 follows from the IDs. */
static void fs_crc_from_id(void) {
    uint8_t head[6] = {0x58, fs_id[0], fs_id[1], fs_id[2], fs_id[3], fs_id[4]};
    fs_crc_state = fs_crc(0x1D0F, head, 6);
    fs_crc_known = fs_hits >= 3;
}

static void fs_serial_input(void) {
    char in[16];
    int n = uart_read_bytes(UART_NUM_0, in, sizeof(in), 0);
    if (n <= 0) n = usb_serial_jtag_read_bytes(in, sizeof(in), 0);
    for (int i = 0; i < n; i++)
        if (fs_extra_key(in[i])) continue;
        else if (in[i] == 'h') {          /* hop channels as the receiver measured them */
            char text[256];
            int at = snprintf(text, sizeof(text), "HOP centre %u kHz offsets:", (unsigned)frequency_mhz);
            for (int s = 0; s < 16; s++)
                if (fs_slot[s].good) at += snprintf(text + at, sizeof(text) - at, " %d", fs_slot[s].step * 125 / 8);
            snprintf(text + at, sizeof(text) - at, "\r\n");
            say(text);
        } else if (in[i] == 'x') {
            fs_tx_test = !fs_tx_test;
            rx_ready = false;        /* really retune to the receiver's own centre */
            prepare_rx();
            fs_unsync();
            char text[64];
            snprintf(text, sizeof(text), "TX TEST %s, centre %u\r\n", fs_tx_test ? "ON" : "OFF",
                     (unsigned)frequency_mhz);
            say(text);
        } else if (in[i] == 'r') {
            fs_ref = fs_ref ? 0 : 1;
            fs_ref_n = fs_ref_tails = 0;
            fs_ref_tries = 0;
            fs_tm_on = false;
            fs_sweep = false;
            say(fs_ref ? "MEASURE ON: switch the original receiver on\r\n" : "MEASURE OFF\r\n");
        } else if (in[i] == 's') {
            fs_sweep = !fs_sweep;
            char text[96];
            if (fs_sweep) {
                fs_tm_on = true;
                fs_tm_shift = -400;
                fs_tm_flip = false;
                fs_sweep_step = esp_timer_get_time();
                snprintf(text, sizeof(text), "SWEEP ON, watch the radio. Send s when it reacts.\r\n");
            } else {
                fs_tm_store();
                snprintf(text, sizeof(text), "SWEEP stopped, saved shift %d us flip %d\r\n", fs_tm_shift, fs_tm_flip);
            }
            say(text);
        } else if (in[i] == 't' || in[i] == '+' || in[i] == '-' || in[i] == 'm') {
            if (in[i] == 't') fs_tm_on = !fs_tm_on;
            else if (in[i] == 'm') fs_tm_mirror = -fs_tm_mirror;
            else fs_tm_shift += in[i] == '+' ? 100 : -100;
            fs_tm_store();
            char text[80];
            snprintf(text, sizeof(text), "telemetry %s, shift %d us, sign %d\r\n", fs_tm_on ? "ON" : "OFF",
                     fs_tm_shift, fs_tm_mirror);
            say(text);
        } else if (in[i] == 'k' || in[i] == 'K') {
            fs_crc_on = !fs_crc_on;
            say(fs_crc_on ? "CRC check ON\r\n" : "CRC check OFF\r\n");
        } else if (in[i] == 'd' || in[i] == 'D') {
            fs_debug = !fs_debug;
            fs_debug_save();
            say(fs_debug ? "debug ON\r\n" : "debug OFF (send d to turn on)\r\n");
        }
}

/* ---- bind with the radio's own bind mode ---- */
#define FS_BIND_CENTRE 2409      /* bind channel 2406.5 MHz, well away from our own carrier */
#define FS_BIND_STEP   160       /* that is -2500 kHz; the received spectrum is mirrored */

/* The receive frequency that sees most of them. */
static int fs_best_centre(int *seen) {
    int best = 2439, most = -1, margin = 0;
    for (int mhz = 2409; mhz <= 2475; mhz++) {
        int n = 0, room = 0;
        for (int k = 0; k < 16; k++) {
            int off = fs_hop[k] * 500 - (mhz - 2400) * 1000;
            off = off < 0 ? -off : off;
            if (off <= 6500) { n++; room += 6500 - off; }
        }
        if (n > most || (n == most && room > margin)) { most = n; margin = room; best = mhz; }
    }
    *seen = most;
    return best;
}

static int64_t fs_listen_latency = 300; /* from asking for a capture until it starts, us */

/* One capture; true for an error-free packet of the wanted kind. */
static bool fs_bind_listen(int step, uint8_t *p, double *start) {
    static uint8_t bits[560];
    unsigned elapsed;
    int64_t called = esp_timer_get_time();
    if (!acquire_iq(FS_N, 6 /* 16 MS/s */, &elapsed)) return false;
    int64_t took = fs_capture_start - called;
    if (took > 0 && took < 3000) fs_listen_latency = took;
    fs_raw = IQ_BUFFER;
    fs_dci = fs_dcq = 0;
    int n = fs_sync(fs_demod(step, FS_N), bits, sizeof(bits));
    if (n < 11 * 14) return false;
    for (int i = 0; i < 11; i++) {
        int a = 0, b = 0;
        for (int k = 0; k < 7; k++) { a = a << 1 | bits[i * 14 + k]; b = b << 1 | bits[i * 14 + 7 + k]; }
        p[i] = (fs_ham[a] & 15) << 4 | (fs_ham[b] & 15);
        if ((fs_ham[a] | fs_ham[b]) >> 4) return false;
    }
    *start = (double)fs_capture_start + fs_pos * 0.25;
    if (!fs_hop_ok && n >= 27 * 14 && (p[0] == 0xbb || p[0] == 0xbc) && p[5] == 0xff) {
        uint8_t hop[16];
        bool good = true;
        for (int i = 0; i < 16; i++) {
            int a = 0, b = 0;
            for (int k = 0; k < 7; k++) { a = a << 1 | bits[(11 + i) * 14 + k]; b = b << 1 | bits[(11 + i) * 14 + 7 + k]; }
            hop[i] = (fs_ham[a] & 15) << 4 | (fs_ham[b] & 15);
            good = good && !((fs_ham[a] | fs_ham[b]) >> 4) && hop[i] >= 1 && hop[i] <= 170;
        }
        if (good) { memcpy(fs_hop, hop, 16); fs_hop_ok = true; say("got the radio's hop channels\r\n"); }
    }
    return true;
}

static void fs_bind_tune(int mhz) {
    frequency_mhz = mhz;
    rx_ready = false;
    prepare_rx();
}

static bool fs_bind_radio(void) {
    static const int delays[] = {1885, 1750, 2050, 2250, 1650};
    uint8_t p[11], mac[6];
    char text[160];
    double start, seen[24], last = 0, period = 0;
    int hits = 0;
    fs_hop_ok = false;
    ESP_ERROR_CHECK(esp_efuse_mac_get_default(mac));
    memcpy(fs_my_id, mac + 2, 4);        /* unique to this board */
    fs_bind_tune(FS_BIND_CENTRE);
    say("BIND: put the radio in bind mode (60 s)...\r\n");
    int64_t begin = esp_timer_get_time(), idle = begin;

    /* 1. measure when the radio's bind packets arrive on this channel */
    while (hits < 24 && esp_timer_get_time() - begin < 40000000) {
        if (esp_timer_get_time() - idle > 100000) { idle = esp_timer_get_time(); vTaskDelay(1); }
        if (hits && esp_timer_get_time() - seen[0] > 6000000) break;
        if (!fs_bind_listen(FS_BIND_STEP, p, &start) || (p[0] != 0xbb && p[0] != 0xbc) || p[5] != 0xff) continue;
        memcpy(fs_tx_id, p + 1, 4);
        seen[hits++] = start;
        snprintf(text, sizeof(text), "bind packet %02x/%02x, %d us after the last\r\n", p[0], p[9],
                 hits > 1 ? (int)(start - seen[hits - 2]) : 0);
        say(text);
    }
    if (hits < 4) { say("bind: too few bind packets heard\r\n"); return false; }
    for (int base = 7700; base >= 3850 && period == 0; base -= 3850) {
        double P = base, prev = seen[0];
        int fit = 0;
        for (int i = 1; i < hits; i++) {
            int k = (int)((seen[i] - prev) / P + 0.5);
            double e = seen[i] - prev - k * P;
            if (k > 0 && e < 300 && e > -300) { fit++; P += 0.3 * e / k; }
            prev = seen[i];
        }
        if (fit * 10 >= (hits - 1) * 8) { period = P; last = seen[hits - 1]; }
    }
    if (period == 0) { say("bind: no regular timing, send me the lines above\r\n"); return false; }
    snprintf(text, sizeof(text), "period %d us, answering...\r\n", (int)period);
    say(text);

    /* 2. answer every second one, listen to the others, try several delays */
    int64_t phase = esp_timer_get_time(), report = phase, heard = phase;
    unsigned turn = 0, answers = 0, got = 0, tried = 0;
    int d = 0;
    bool accepted = false;
    int64_t accept_time = 0;
    fs_bind_state = 1;
    while (esp_timer_get_time() - begin < 60000000) {
        int64_t now = esp_timer_get_time();
        if (now - idle > 200000) { idle = now; vTaskDelay(1); continue; }
        if (accepted && now - accept_time > 1200000) break;
        if (!accepted && now - phase > 4000000) { phase = now; d = (d + 1) % 5; }
        if (now - report > 2000000) {
            report = now;
            snprintf(text, sizeof(text), "bind: delay %d, answers %u, radio heard %u/%u, capture lag %d us\r\n", delays[d],
                     answers, got, tried, (int)fs_listen_latency);
            say(text);
        }
        double when = last + period;
        while (when < (double)now + 900) when += period;
        if (++turn % 3) {
            fs_bind_tx = true;
            if (fs_transmit(-2500, (int64_t)when + delays[d] - 32)) answers++;
            fs_bind_tx = false;
        } else {
            /* the capture itself must start about 120 us before the packet */
            while (esp_timer_get_time() < (int64_t)when - 120 - fs_listen_latency) {}
            tried++;
            if (fs_bind_listen(FS_BIND_STEP, p, &start) && !memcmp(p + 1, fs_tx_id, 4)) {
                if (!accepted && !memcmp(p + 5, fs_my_id, 4)) {       /* radio repeats our ID */
                    accepted = true;
                    accept_time = now;
                    fs_bind_state = 2;                               /* second half of the bind */
                    say("radio took our ID, finishing the bind...\r\n");
                }
                int k = (int)((start - last) / period + 0.5);
                if (k > 0 && k < 200) period += 0.2 * (start - last - k * period) / k;
                last = start;
                heard = now;
                got++;
            }
        }
        if (!accepted && answers && esp_timer_get_time() - heard > 1500000) {
            say("bind packets gone, listening again\r\n");
            fs_bind_tune(FS_BIND_CENTRE);
            int64_t stop = esp_timer_get_time() + 5000000;
            while (esp_timer_get_time() < stop) {
                if (fs_bind_listen(FS_BIND_STEP, p, &start) && (p[0] == 0xbb || p[0] == 0xbc)) {
                    last = start;
                    if (!accepted && !memcmp(p + 1, fs_tx_id, 4) && !memcmp(p + 5, fs_my_id, 4)) {
                        accepted = true;
                        accept_time = esp_timer_get_time();
                        fs_bind_state = 2;
                        say("radio took our ID, finishing the bind...\r\n");
                    }
                    break;
                }
                vTaskDelay(1);
            }
            heard = esp_timer_get_time();
        }
    }
    return accepted;
}

static void flysky_run(void) {
    gpio_config_t button = {.pin_bit_mask = 1ULL << FS_BIND_PIN, .mode = GPIO_MODE_INPUT,
                            .pull_up_en = GPIO_PULLUP_ENABLE};
    ESP_ERROR_CHECK(gpio_config(&button));
    fs_bind_load();
    fs_pwm_init();
    fs_debug_load();
    fs_crc_from_id();            /* no learning needed */
    fs_hop_load();
    fs_extras_init();
    fs_tm_load();
    fs_init();
    frequency_mhz = FS_CENTRE;
    rx_ready = false;
    unsigned updates = 0, captures = 0, expected = 0, arrived = 0;
    int64_t report = esp_timer_get_time(), shown = 0, last_good = 0, yielded = 0, latency = 100;
    float rate = 0, hit = 0, work = 0, caps = 0;
    int64_t busy = 0, scan_start = 0;
    int scan = -1, best_centre = FS_CENTRE, best_count = 0; /* -1: not started */
    unsigned saved = fs_freq_load();
    bool scanned = saved != 0;   /* a saved scan is not repeated */
    if (scanned) frequency_mhz = saved;
    prepare_rx();
    char line[192];
    for (;;) {
        int64_t now = esp_timer_get_time();
        fs_serial_input();
        fs_link = scanned && last_good && now - last_good < FS_FAILSAFE_US;
        static int64_t volt_time;
        if (now - volt_time >= 200000) { volt_time = now; fs_volt_read(); }
        if (fs_sweep && now - fs_sweep_step >= 4000000) {
            fs_sweep_step = now;
            fs_tm_shift += 100;
            if (fs_tm_shift > 700) {             /* later replies would not fit */
                fs_tm_shift = -300;
                fs_tm_flip = !fs_tm_flip;
            }
            char text[64];
            snprintf(text, sizeof(text), "SWEEP shift %d us flip %d (radio inv %d)\r\n", fs_tm_shift, fs_tm_flip, fs_inv);
            say(text);
        }
        if (fs_tx_test) {
            static unsigned count, failed;
            static int64_t told;
            int64_t begin = esp_timer_get_time();
            static bool second;
            second = !second;
            fs_test_tag = second ? -3000 : 2000;     /* two offsets tell sign and error apart */
            bool ok = fs_transmit(fs_test_tag, begin + 1000);
            fs_test_tag = 0;
            int took = (int)(esp_timer_get_time() - begin);
            ok ? count++ : failed++;
            if (begin - told >= 1000000) {
                told = begin;
                snprintf(line, sizeof(line), "tx test: sent %u failed %u, %d us each, TONE1 %08x TPWR %d\r\n", count,
                         failed, took, (unsigned)REG_READ(FS_TONE1), FS_TONE_ATT);
                say(line);
            }
            vTaskDelay(pdMS_TO_TICKS(3));
            continue;
        }
        if (scanned && last_good && now - last_good > FS_FAILSAFE_US) fs_failsafe();
        if (!gpio_get_level(FS_BIND_PIN)) {
            fs_binding = false;
            fs_outputs_off();
            fs_link = false;
            unsigned before = frequency_mhz;
            if (fs_bind_radio()) {
                memcpy(fs_id, fs_tx_id, 4);
                memcpy(fs_id + 4, fs_my_id, 4);
                fs_hits = 3;
                fs_crc_from_id();
                fs_freq_store(0);
                snprintf(line, sizeof(line), "BOUND to radio %02x%02x%02x%02x as %02x%02x%02x%02x %s\r\n", fs_id[0],
                         fs_id[1], fs_id[2], fs_id[3], fs_id[4], fs_id[5], fs_id[6], fs_id[7],
                         fs_bind_save() ? "(saved)" : "(NOT saved)");
                say(line);
                scanned = false;
                frequency_mhz = 2439;
                if (fs_hop_ok) {             /* no scan needed */
                    int seen;
                    frequency_mhz = fs_best_centre(&seen);
                    scanned = true;
                    fs_freq_store(frequency_mhz);
                    fs_hop_store();
                    snprintf(line, sizeof(line), "%u MHz sees %d of 16 hop channels\r\n", (unsigned)frequency_mhz, seen);
                    say(line);
                }
            } else {
                say("BIND FAILED, nothing changed. Send j to copy a bound model instead.\r\n");
                fs_hop_load();
                frequency_mhz = before;
            }
            scan = -1;
            memset(fs_ch, 0, sizeof(fs_ch));
            last_good = shown = 0;
            rx_ready = false;
            prepare_rx();
            fs_unsync();
            while (!gpio_get_level(FS_BIND_PIN)) vTaskDelay(1);
            updates = captures = 0;
            busy = 0;
            report = esp_timer_get_time();
            caps = 0;
        }
        if (fs_copy_request) {
            fs_copy_request = false;
            fs_binding = true;
            fs_outputs_off();
            fs_crc_known = false;
            fs_crc_store();
            fs_freq_store(0);
            fs_hits = 0;
            memset(fs_id, 0, sizeof(fs_id));
            memset(fs_ch, 0, sizeof(fs_ch));
            last_good = shown = 0;
            fs_unsync();
            scanned = false;
            scan = -1;
            say("BINDING... keep the transmitter on (normal mode)\r\n");
        }

        /* Wait for the next expected packet, if the timing is known. */
        double when = 0;
        int64_t packet = 0;
        const int *known = NULL;
        if (fs_synced && now - fs_last_hit > 1000000) fs_unsync();
        bool planned = fs_synced, tail = false;
        bool checked = fs_crc_on && fs_crc_known && scanned; /* only CRC-good data counts */
        if (planned) {
            packet = fs_plan(now + latency + 30 + FS_LEAD, &when);
            if (fs_slot[packet & 15].good) known = &fs_slot[packet & 15].step;
            static bool ref_turn;          /* every second packet keeps our timing */
            if (fs_ref && known && scanned && fs_crc_known && (ref_turn = !ref_turn)) {
                fs_ref_capture(*known, (int64_t)when, latency);
                continue;
            }
            /* every 6th known packet: answer it instead of receiving. The radio
             * listens from about 1.7 ms after the start of its packet. */
            static int64_t fs_tm_last;
            if (fs_tm_on && fs_crc_on && fs_crc_known && scanned && known &&
                abs(fs_channel_khz(*known, frequency_mhz)) <= 8000 && now - fs_tm_last >= (fs_sweep ? 12000 : 25000)) {
                if (fs_transmit(fs_channel_khz(*known, frequency_mhz), (int64_t)when + 1970 + fs_tm_shift)) fs_tm_sent++;
                fs_tm_last = now;
                continue;
            }
            /* read packet tails for the CRC; while learning, only every second time */
            static bool odd;
            tail = fs_crc_on && known && scanned && (fs_crc_known || (odd = !odd));
            int64_t start_at = (int64_t)when + (tail ? FS_TAIL_DELAY : -FS_LEAD);
            while (esp_timer_get_time() < start_at - latency) {}
        }

        /* Once per boot or bind, after the first packet: try every centre. */
        if (!scanned && scan < 0 && fs_synced && fs_hits >= 3) {
            scan = 0;
            best_count = 0;
            scan_start = now;
            fs_tune(FS_SCAN_FIRST);
            say("SCANNING for the best centre, about 8 s...\r\n");
            continue;
        }
        if (scan >= 0 && now - scan_start >= FS_SCAN_DWELL) {
            int count = fs_channels();
            if (count > best_count) { best_count = count; best_centre = frequency_mhz; }
            if (++scan < FS_SCAN_COUNT) {
                scan_start = now;
                fs_tune(FS_SCAN_FIRST + scan * FS_SCAN_STEP);
            } else {
                scan = -1;
                scanned = best_count > 0;
                fs_tune(scanned ? best_centre : FS_CENTRE);
                if (scanned) fs_freq_store(best_centre);
                snprintf(line, sizeof(line), "SCAN done: %d MHz sees %d of 16 hop channels\r\n",
                         (int)frequency_mhz, best_count);
                say(line);
            }
            continue;
        }

        unsigned elapsed;
        int64_t called = esp_timer_get_time();
        int count = known && !tail ? FS_SHORT : FS_N;
        if (acquire_iq(count, 6 /* 16 MS/s */, &elapsed)) {
            captures++;
            int64_t took = fs_capture_start - called;
            if (took > 0 && took < 2000) latency += (took - latency) / 4;
            int step = 0;
            int64_t begin = esp_timer_get_time();
            bool good = false;
            double pattern = 0;
            if (tail) {
                uint8_t t[34];
                int at;
                if (fs_tail(IQ_BUFFER, *known, t, &at)) {
                    step = *known;
                    pattern = (double)fs_capture_start + at * 0.25 - 264;
                    good = true;
                    if (fs_crc_known) {
                        for (int c = 0; c < 6; c++) {
                            unsigned v = t[3 + 2 * c] | t[4 + 2 * c] << 8;
                            if (v >= 900 && v <= 2100) fs_ch[c] = v;
                        }
                    } else if (fs_crc_learn(t)) {
                        fs_crc_store();
                        say("CRC learned, checking is ON\r\n");
                    }
                }
            } else {
                unsigned kept[6];
                memcpy(kept, fs_ch, sizeof(kept));
                good = fs_process(IQ_BUFFER, count, known, &step);
                pattern = (double)fs_capture_start + fs_pos * 0.25;
                if (checked) memcpy(fs_ch, kept, sizeof(kept)); /* no CRC here: timing only */
            }
            busy += esp_timer_get_time() - begin;
            if (planned && known) { expected++; arrived += good; }
            if (good) {
                fs_hit(pattern, step);
                if (!checked || tail) {
                    updates++;
                    last_good = esp_timer_get_time();
                    /* no pulses before the scan is done */
                    if (checked) for (int c = 0; c < 6; c++) { if (fs_ch[c]) fs_pwm(c, fs_ch[c]); }
                    else if (scanned) fs_outputs_update();
                }
            } else if (planned) {
                fs_miss(packet);
            }
        }
        if (fs_binding && fs_hits >= 3) {
            fs_binding = false;
            snprintf(line, sizeof(line), "BOUND to %02x%02x%02x%02x / %02x%02x%02x%02x %s\r\n", fs_id[0], fs_id[1],
                     fs_id[2], fs_id[3], fs_id[4], fs_id[5], fs_id[6], fs_id[7],
                     fs_bind_save() ? "(saved)" : "(NOT saved)");
            fs_crc_from_id();
            say(line);
        }

        now = esp_timer_get_time();
        if (now - report >= 1000000) {
            rate = updates * 1e6f / (now - report);
            caps = captures * 1e6f / (now - report);
            hit = captures ? 100.0f * updates / captures : 0;
            /* lost packets among those we expected on channels we can hear */
            if (expected) fs_errors = (fs_errors + 100 * (expected - arrived) / expected + 1) / 2;
            expected = arrived = 0;
            work = captures ? busy / 1000.0f / captures : 0;
            updates = captures = 0;
            busy = 0;
            report = now;
        }
        if (fs_debug && !fs_ref && now - shown >= (fs_sweep ? 2000000 : 200000)) {
            shown = now;
            if (last_good && now - last_good < 500000)
                snprintf(line, sizeof(line), "CH1:%u CH2:%u CH3:%u CH4:%u CH5:%u CH6:%u upd/s:%.0f hit:%.0f%% ms:%.1f ch:%d/16 f:%d %s tm:%u V:%u.%02u err:%u\r\n",
                         fs_ch[0], fs_ch[1], fs_ch[2], fs_ch[3], fs_ch[4], fs_ch[5], rate, hit, work, fs_channels(), (int)frequency_mhz, checked ? "CRC" : "nocrc", fs_tm_sent, fs_volt / 100, fs_volt % 100, fs_errors);
            else
                snprintf(line, sizeof(line), "%s\r\n",
                         fs_binding ? "binding" : fs_hits >= 3 ? "no signal" : "NOT BOUND, press BOOT");
            if (!(last_good && now - last_good < 500000))
                snprintf(line + strlen(line) - 2, sizeof(line) - strlen(line), "  (captures/s %.0f)\r\n", caps);
            say(line);
            static int64_t told;
            if (fs_seen_new && !(last_good && now - last_good < 500000) && now - told > 2000000) {
                told = now;
                fs_seen_new = false;
                snprintf(line, sizeof(line), "  heard type %02x radio %02x%02x%02x%02x receiver %02x%02x%02x%02x\r\n",
                         fs_seen[0], fs_seen[1], fs_seen[2], fs_seen[3], fs_seen[4], fs_seen[5], fs_seen[6], fs_seen[7],
                         fs_seen[8]);
                say(line);
            }
        }
        if (now - yielded >= 500000) { /* let idle tasks run now and then */
            yielded = now;
            vTaskDelay(1);
        }
    }
}

void app_main(void) {

    esp_log_level_set("*", ESP_LOG_NONE);
    esp_err_t e = nvs_flash_init();
    if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        e = nvs_flash_init();
    }
    ESP_ERROR_CHECK(e);
    usb_serial_jtag_driver_config_t usb = {.tx_buffer_size = 512, .rx_buffer_size = 512};
    ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&usb));
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
#if CONFIG_IDF_TARGET_ESP32C61 || CONFIG_IDF_TARGET_ESP32C6
    cfg.static_rx_buf_num = 4;
#endif
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_NULL));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    ESP_ERROR_CHECK(esp_wifi_set_promiscuous(true));
    ESP_ERROR_CHECK(esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE));
#if CONFIG_IDF_TARGET_ESP32C5 || CONFIG_IDF_TARGET_ESP32C61
    /* C5 adctrig() and C61 dump setup access 0x600a20b4 in the BT block.
     * Without the BT modem clock, each read/write waits about 0.8 ms for a
     * bus timeout. Hold the clock to avoid ~1.6 ms of capture setup overhead. */
    modem_clock_module_enable(PERIPH_BT_MODULE);
#endif
    prepare_rx();
    esp_log_level_set("*", ESP_LOG_NONE);
    ESP_ERROR_CHECK(uart_driver_install(UART_NUM_0, 256, 2048, 0, NULL, 0));
    say("\r\nFlySky receiver for ESP32-C6: radio ready\r\n");
    flysky_run();
    if (0) burst_serial_serve(handle_command); /* keeps the stock command code referenced */
}

#define BURST_MAX_RATE (CONFIG_IDF_TARGET_ESP32C6 ? 6 : 5)
#include "burst_commands.h"

static void handle_command(char *line) {
    if (burst_version_command(line)) return;
    if (burst_gpio_command(line)) return;
#ifdef RING_PROBE
    if (ring_probe_command(line)) return;
#endif
#if CONFIG_IDF_TARGET_ESP32C61 || CONFIG_IDF_TARGET_ESP32C6
    if (ring_test(line)) return;
#endif
    if (spectrum_command(line, frequency_mhz, spectrum_acquire)) return;
#ifdef FILTER_REGISTER_PROBE
    if (filter_probe_command(line)) return;
#endif
    if (limits_command(line)) return;
    if (gain_command(line)) return;
    if (burst_common_command(line)) return;
    unsigned n;
    unsigned rate __attribute__((unused)); /* only the diagnostic probes use it */
    char extra;
    if (!strcmp(line, "CAPS")) {
        reply(
            "CAPS VERSION GPIO SPEC SPECN SPECCAPS SPECSTAT DCT UARTBAUD RXLIMITS GAIN HWAGC IQ8 SERIALLEASE"
            " TUNEEXT"
#if CONFIG_IDF_TARGET_ESP32C6
            " RX40 RX16"
#else
            " LPF LPF12"
#endif
            " ALPF CAPPHASE"
#if CONFIG_ESP_SDR_UART_ENABLED
            " DUALSERIAL"
#endif
            "\n");
    }
#if CONFIG_IDF_TARGET_ESP32C5 || CONFIG_IDF_TARGET_ESP32C61 || CONFIG_IDF_TARGET_ESP32C6
    else if (sscanf(line, "BANDWIDTH %u %c", &n, &extra) == 1 &&
             (!n || (n >= RX_BANDWIDTH_MIN && n <= RX_BANDWIDTH_MAX))) {
        rx_analog_filter = rx_bandwidth_dcap(n);
#if CONFIG_IDF_TARGET_ESP32C5
        unsigned mode = rx_bandwidth_phy_mode(n);
        if (mode != rx_channel_mode) {
            rx_channel_mode = mode;
            rx_ready = false;
            prepare_rx();
        }
#endif
        reply("OK\n");
    }
#endif
    else if (!strcmp(line, "ALPF AUTO")) {
        rx_analog_filter = -1;
        reply("OK\n");
    } else if (sscanf(line, "ALPF %u %c", &n, &extra) == 1 && n <= 63) {
        rx_analog_filter = (int)n;
        reply("OK\n");
    } else if (!strcmp(line, "ALPF?")) {
        prepare_rx();
        char answer[64];
        snprintf(answer, sizeof(answer), "ALPF %d %u %u\n", rx_analog_filter,
                 phy_chip_i2c_readReg(0x67, 1, RX_FILTER_REG),
                 phy_chip_i2c_readReg(0x67, 1, RX_FILTER_REG + 1));
        reply(answer);
    }
#if !CONFIG_IDF_TARGET_ESP32C6
    else if (!strcmp(line, "LPF AUTO")) {
        rx_filter = -1;
        rx_ready = false;
        prepare_rx();
        reply("OK\n");
    } else if (sscanf(line, "LPF %u %c", &n, &extra) == 1 && (n == 0 || n == 4 || n == 8 || n == 12)) {
        rx_filter = (int)n;
        rx_ready = false;
        prepare_rx();
        reply("OK\n");
    } else if (!strcmp(line, "LPF?")) {
        char answer[64];
        snprintf(answer, sizeof(answer), "LPF %d %u\n", rx_filter,
                 (unsigned)((REG_READ(0x600a0430) >> 18) & 15));
        reply(answer);
    }
#endif
#if defined(C5_TUNE_PROBE) && CONFIG_IDF_TARGET_ESP32C5
    else if (sscanf(line, "FREQEX %u %c", &n, &extra) == 1 && n >= 100 && n <= 7500) {
        frequency_mhz = n;
        rx_ready = false;
        prepare_rx();
        reply("OK\n");
    }
#endif
#if defined(SAMPLE_RATE_PROBE) && CONFIG_IDF_TARGET_ESP32C5
    else if (sscanf(line, "RXPROBE %u %u %c", &n, &rate, &extra) == 2 && n < 17 && rate < 8) {
        probe_source = n;
        probe_clock = rate;
        probe_capture = true;
        capture(16380, 0, 20);
        probe_capture = false;
    } else if (sscanf(line, "ADCCLOCK %u %c", &n, &extra) == 1 && (n < 2 || n == 4)) {
        probe_adc = n;
        reply("OK\n");
    }
#endif
    else
        reply("ERR command\n");
}
