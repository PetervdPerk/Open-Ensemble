// SPDX-License-Identifier: GPL-3.0-only
/* Host check of acq_rules.c and acq.c: the header-constant decode against symbol listings built by
 * the test encoder (listings()), the AGC and pair rules, the channel walks of the acquisition task
 * (scan, partner sweep, alias check, stored partner), the hop schedule and the slot grid (hop_cb on
 * the simulated esp_timer, hop_track, acq_on_grid while hopping and on one channel), and the lock
 * loop's on-air sequences (LOST and relock, REPAIR and its cap, re-plans, the side check, the
 * deferred NVS store) on a simulated radio, gate, clock and NVS, on Unity (ESP-IDF's copy). The
 * whole file is built, so the ESP-IDF headers it includes must exist (empty) on the include path;
 * test_host.py does this. By hand (in tests/):
 *   mkdir -p /tmp/inc/freertos /tmp/inc/driver && touch /tmp/inc/{esp_heap_caps,esp_timer,nvs}.h \
 *     /tmp/inc/freertos/{FreeRTOS,queue,task}.h /tmp/inc/driver/usb_serial_jtag.h
 *   U=${IDF_PATH:-$HOME/esp/esp-idf}/components/unity/unity/src
 *   cc -O2 -Wall -DUNITY_INCLUDE_DOUBLE -I$U -I/tmp/inc -o /tmp/acq_test acq_test.c $U/unity.c -lm
 * && /tmp/acq_test */
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../firmware/main/acq.h"

/* ESP-IDF and FreeRTOS as acq.c uses them: one task, a 1 ms tick, the queue and clock simulated
 * below */
typedef int esp_err_t;
typedef uint32_t nvs_handle_t;
typedef void *TaskHandle_t, *QueueHandle_t, *esp_timer_handle_t;
typedef struct {
    void (*callback)(void *);
    void *arg;
    const char *name;
} esp_timer_create_args_t;
#define pdTRUE 1
#define portMAX_DELAY 0xffffffffu
#define pdMS_TO_TICKS(ms) (ms)
#define NVS_READONLY 0
#define NVS_READWRITE 1
#define ESP_ERR_NVS_NOT_FOUND 0x1102
#define MALLOC_CAP_RTCRAM 0
int64_t esp_timer_get_time(void);
int xQueueReceive(QueueHandle_t q, void *e, uint32_t ticks);
static void sim_q(const void *e); /* acq_symbols' events (sim_sym) into the simulated queue */
int xQueueSend(QueueHandle_t q, const void *e, uint32_t ticks) { return sim_q(e), pdTRUE; }
void xQueueReset(QueueHandle_t q);
QueueHandle_t xQueueCreate(unsigned n, unsigned size) { return NULL; }
void vTaskDelay(uint32_t ticks);
int xTaskCreate(void (*f)(void *), const char *name, unsigned stack, void *arg, unsigned prio,
                TaskHandle_t *t)
{ return 1; }
void xTaskNotifyGive(TaskHandle_t t) {}
uint32_t ulTaskNotifyTake(int clear, uint32_t ticks) { return 0; }
/* the console: note() lines are kept with their time while sim_log is set (sim_line) */
static bool sim_log;
int usb_serial_jtag_is_connected(void) { return sim_log; }
void *heap_caps_calloc(size_t n, size_t size, unsigned caps) { return calloc(n, size); }
/* the hop timer: one esp_timer, fired by the simulated clock at its time (sim_run) */
static int64_t now_us = 1000000, hop_at = -1; /* T0 */
int64_t esp_timer_get_time(void) { return now_us; }
esp_err_t esp_timer_create(const esp_timer_create_args_t *a, esp_timer_handle_t *t) { return 0; }
esp_err_t esp_timer_start_once(esp_timer_handle_t t, uint64_t us)
{
    hop_at = now_us + (int64_t)us;
    return 0;
}
esp_err_t esp_timer_stop(esp_timer_handle_t t)
{
    hop_at = -1;
    return 0;
}
/* NVS: one blob (acq) in memory; every read-write open is a flash access (sim_flash checks when it
 * happens) */
static void sim_flash(void);
static uint8_t nvs_acq[64];
static size_t nvs_n;
esp_err_t nvs_open(const char *ns, int mode, nvs_handle_t *h)
{
    if (mode == NVS_READWRITE) sim_flash();
    return 0;
}
esp_err_t nvs_get_u8(nvs_handle_t h, const char *k, uint8_t *v) { return 1; }
esp_err_t nvs_set_u8(nvs_handle_t h, const char *k, uint8_t v) { return 0; }
static esp_err_t
    nvs_get_fail;           /* nvs_get_blob's result when set (a read error with a blob on flash) */
static unsigned nvs_writes; /* blobs written */
esp_err_t nvs_get_blob(nvs_handle_t h, const char *k, void *v, size_t *n)
{
    if (nvs_get_fail) return nvs_get_fail;
    if (!nvs_n) return ESP_ERR_NVS_NOT_FOUND;
    if (*n < nvs_n) return 1;
    memcpy(v, nvs_acq, *n = nvs_n);
    return 0;
}
static esp_err_t nvs_fail; /* nvs_set_blob's result (0: written) */
esp_err_t nvs_set_blob(nvs_handle_t h, const char *k, const void *v, size_t n)
{
    if (nvs_fail) return nvs_fail;
    memcpy(nvs_acq, v, nvs_n = n), ++nvs_writes;
    return 0;
}
esp_err_t nvs_erase_key(nvs_handle_t h, const char *k)
{
    nvs_n = 0;
    return 0;
}
esp_err_t nvs_commit(nvs_handle_t h) { return 0; }
void nvs_close(nvs_handle_t h) {}

/* radio.c and i2s_out.c: the radio is one tuned channel; gain and AGC fixed (rx_agc 0: the software
 * AGC off) */
static unsigned sim_tune(unsigned mhz);
static void sim_line(const char *s);
static char say_last[256]; /* the last line whole (lines[] keeps 119 characters) */
void say(const char *fmt, ...)
{
    char *b = say_last;
    va_list ap;
    va_start(ap, fmt), vsnprintf(b, sizeof(say_last), fmt, ap), va_end(ap);
    sim_line(b);
}
int64_t rx_tune(unsigned mhz, int cen_khz) { return sim_tune(mhz); }
static unsigned dc_checks; /* rx_dc_check calls: once a second while hopping */
void rx_dc_check(unsigned *run) { ++dc_checks; }
volatile unsigned rx_settle_us = 300;
/* gain: the setting in use (sim_g); A's from rx_gain, B's from rx_hop_seed at a hop to the seeded
 * channel */
static unsigned sim_g = 60, sim_ga = 60, seed_mhz, seed_g, sim_agc;
static unsigned hop_g[2][256], hop_n[2]; /* the setting at each hop, per hop channel */
static void sim_to(int64_t t);
int64_t rx_hop(unsigned mhz, unsigned idx,
               unsigned blank_us) /* the air up to the hop at the old setting first */
{
    sim_to(now_us), sim_g = idx && mhz == seed_mhz ? seed_g : sim_ga;
    if (hop_n[idx & 1] < 256) hop_g[idx & 1][hop_n[idx & 1]++] = sim_g;
    return sim_tune(mhz);
}
static unsigned seed_last; /* the setting of the last rx_hop_seed */
void rx_hop_seed(unsigned mhz, unsigned g) { seed_mhz = mhz, seed_g = seed_last = g; }
unsigned rx_agc(void) { return sim_agc; }
static bool
    agc_held; /* the lock loop holds the AGC in every acquisition dwell and releases it to play */
void rx_agc_hold(bool on) { agc_held = on; }
static int lost_g;      /* -1 from a # LOST line until the next rx_gain: then that setting (the gain
                           search's first) */
static unsigned scan_g; /* the setting at the last # SCAN done */
void rx_gain(unsigned setting)
{ sim_g = sim_ga = setting, lost_g = lost_g < 0 ? (int)setting : lost_g; }
unsigned rx_gain_now(void) { return sim_g; }
unsigned rx_gain_of(unsigned idx) { return idx && seed_mhz ? seed_g : sim_ga; }
unsigned gain_max(void) { return 82; }
void rx_ramp(unsigned idx, unsigned g) /* as radio.c: only with the AGC on and released */
{
    if (sim_agc && !agc_held)
        *(idx && seed_mhz ? &seed_g : &sim_ga) = g % GAIN_LANE > 82 ? g - g % GAIN_LANE + 82 : g;
}
unsigned rx_nf(void) { return 16; }
bool rx_trace(void) { return false; }
unsigned rx_agc_t = 54;
bool i2s_command(const char *line) { return true; }
bool pcm_hq;     /* pcm.c: the full-layer mode, stored with the pair */
int i2s_gain_db; /* i2s_out.c: the output gain, stored with the pair */

#include "../firmware/main/acq_rules.c"
#include "../firmware/main/acq.c"
#define DEMOD_HOST
#undef LEAD
#include "../firmware/main/demod.c"
#include "../firmware/main/pcm.c"
#include "unity.h"
#include <math.h>
#include "enc.h"

/* The bar on the simulated air: in frame f (4519.95 us at ppm 0, half the period per channel, from
 * T0) group g sends a 2.5 ms burst with audio (q 5 deg) on bar[2g + (f & 1)], grp_us[g] after the
 * frame start; the bar's clock runs sim_ppm off nominal. A burst is heard when the radio sat on its
 * channel from 0.5 ms (PLL) before its start to its end. Every heard burst goes through the gate as
 * in gate.c (acq_burst, then acq_on_grid: off the grid it is not dumped); a dumped burst of the
 * bar's reaches the queue 0.5 ms after its end (demodulation), on any channel then. Options:
 * speaker replies (68 us: the rear speaker 460 us and, group 0 only, the subwoofer 560 us before
 * each audio burst, on the other channel of the group's pair), header-only bursts of group 0 on
 * bar[0] in the frames between (5773), one foreign burst (1.5 ms, not the bar's header constants)
 * at a pseudo-random time in every frame on the tuned channel, and sim_hook: moves a burst, changes
 * it (channel, audio, q) or drops it (false: the group's whole frame). sim_at_fn runs once at
 * sim_at; s_gen moves on at stop_at (the lock loop ends). dwell_us: time tuned per grid channel
 * (from one tune to the next). sim_alias: each burst of the bar is also heard on the channels 8 MHz
 * away (the 8 MS/s images), 13 dB weaker at q 14 deg. sim_sym: the bursts go through acq_symbols as
 * symbols on the two carriers (sym_air), heard also with the LO 2 MHz off their channel, with the
 * group bits gb_fn gives each burst. Group 2 (bar[4], bar[5]) is the bar's third group: the rear
 * reply slot only, no subwoofer replies. */
#define T0 1000000LL
enum { B_BAR, B_BETWEEN, B_REPLY, B_FOREIGN, B_ALIAS };
static bool sim_req; /* the run ended (a new request, as a console command makes) */
static int64_t tune_us, gen_us = T0, dwell_us[GRID_N], sim_at = INT64_MAX, stop_at = INT64_MAX;
static unsigned cur, bar[6],
    ntune; /* bar[4], bar[5]: the bar's third group (group bits 01, L1 and U1 only) */
static int sim_ppm, grp_us[3];
static unsigned (*gb_fn)(
    unsigned g,
    int64_t f);         /* sim_sym: group bits (header bits 36-37) of group g's burst in frame f */
static unsigned sym_gb; /* the burst on the air's group bits, 0 as listed */
static unsigned weak_mhz,
    weak_g; /* bursts on weak_mhz heard only at a gain setting of weak_g or more */
static unsigned short_mhz,
    short_us; /* bursts on short_mhz last short_us (header-only 500, a gate fragment 200) */
static unsigned alias_pk = 16; /* an image burst's peak level (x16; the bar's own 320) */
static bool sim_hdr; /* sim_sym: each carrier's header verified (pipeline.c: hdr_check passed) */
static bool sim_between, sim_replies, sim_foreign, sim_dup, sim_alias,
    sim_sym; /* dup: each event queued twice (car 3: both carriers) */
static bool (*sim_hook)(unsigned g, int64_t f, int64_t *s, ev_t *e);
static void (*sim_at_fn)(void);
/* the gate's verdicts per kind (0 off the grid, 1 dumped); the bar's bursts sent and heard per
 * frame parity; audio frames put (dumped bar bursts with audio); foreign bursts judged against
 * their distance to the closed grid */
static unsigned gate[5][2], sent[2], heard[2], put, foreign_bad;
static int64_t last_aud_us; /* an audio burst last taken from the queue */
uint32_t i2s_audio_us(void)
{ return (uint32_t)last_aud_us; } /* audio into the ring when its burst is taken */
static int16_t
    errs[1 << 18]; /* hopping: each heard burst's start against its slot (tune + lead), us */
static unsigned nerr;
static ev_t pend[64];
static unsigned npend;

static int64_t sim_per(void) { return PER100 + (int64_t)PER100 * sim_ppm / 1000000; }
static unsigned hash(uint64_t x)
{
    x ^= x >> 33, x *= 0xff51afd7ed558ccdull, x ^= x >> 33;
    return (unsigned)x;
}

static void sim_q(const void *e)
{
    if (npend < 64) pend[npend++] = *(const ev_t *)e;
}

/* sim_sym: the bar's carriers, from the symbol listings (sym_init): lower (L header; with audio a U
 * stream in segment 0, as with the side test tone, else header only) and upper (U header, header
 * only), each after a LEAD-symbol lead */
static uint8_t sym_lo[1024], sym_lo_h[1024], sym_hi[1024], sym_hi_a[1024];
static int n_lo, n_lo_h, n_hi, n_hi_a;
static bool sim_car1, sim_up; /* sim_sym: car 1 (the lower carrier, the upper one only as pipeline.c
                                 takes both: acq_learn); the audio on the upper carrier (U header
                                 and its stream in segment 0), the lower one's header only */
static void sym_group(unsigned g);
static void sym_air(const ev_t *e) /* both carriers demodulated (car 3), lower first; mhz the LO */
{
    if (sym_gb) sym_group(sym_gb);
    for (unsigned c = 0; c < (sim_car1 && !acq_learn(0) ? 1u : 2u); ++c) {
        int d = (int)cur + (c ? 1 : -1) -
                (int)e->mhz; /* the demodulated carrier against the burst's channel, MHz */
        bool lo_a = e->audio && !sim_up, hi_a = e->audio && sim_up;
        const uint8_t *y = d == -1  ? lo_a ? sym_lo : sym_lo_h
                           : d == 1 ? hi_a ? sym_hi_a : sym_hi
                                    : NULL;
        int n = d == -1 ? lo_a ? n_lo : n_lo_h : hi_a ? n_hi_a : n_hi;
        if (!y) continue;
        uint64_t h;
        uint8_t v[9] = {0}; /* sim_hdr: the header as verified, its bits as sent */
        int p = acq_sync(y, n);
        for (int i = 0; sim_hdr && i < 5 && pcm_head(y, n, p, &h) >= 0; ++i)
            v[i] = h >> (32 - 8 * i);
        acq_symbols(cur, c, e->t_us - LEAD * 2 / 3, y, n, p, 0, 350, e->q, 54, 60,
                    sim_hdr ? v : NULL);
    }
}

static bool gate_burst(unsigned kind, int64_t s, unsigned len, const ev_t *e)
{
    acq_burst(s, cur, len, kind == B_REPLY ? 160 : kind == B_ALIAS ? alias_pk : 320, 54);
    if (acq_agc_in(s, len)) acq_empty[seed_mhz && cur == seed_mhz] = 0; /* gate.c agc_burst */
    bool on = acq_on_grid(s);
    ++gate[kind][on];
    if (on && e && sim_sym) sym_air(e), put += e->audio;
    else if (on && e && npend < 64) pend[npend++] = *e, put += e->audio;
    if (on && e && sim_dup && npend < 64)
        pend[npend] = *e, pend[npend++].t_us += 3; /* the other carrier's sync */
    return on;
}

static void sim_to(int64_t t) /* the bursts that end in (gen_us, t] */
{
    int64_t per = sim_per(), o = T0 * 100,
            f = (gen_us - 5000) * 100 > o ? ((gen_us - 5000) * 100 - o) * 2 / per : 0;
    bool closed = s_hop_run || (s_lock && !agc_held && s_solo &&
                                (uint32_t)(now_us / 1000) - s_solo_ms <= 500); /* playing */
#define IN(ch, s, len)                                                                             \
    ((ch) == cur && (s) + (len) > gen_us && (s) + (len) <= t && (s) >= tune_us + 500)
    for (;; ++f) {
        int64_t s0 = (o + f * per / 2) / 100, fr = per / 200;
        if (s0 - 3000 > t) break;
        for (unsigned g = 0; g < 3; ++g) {
            ev_t e = {.t_us = s0 + grp_us[g],
                      .mhz = bar[2 * g + (f & 1)],
                      .audio = true,
                      .q = 20,
                      .rms = 54,
                      .gl = sim_g};
            int64_t s = e.t_us;
            if (!bar[2 * g] || (sim_hook && !sim_hook(g, f, &s, &e))) continue;
            e.t_us = s;
            unsigned o =
                bar[2 * g + !(f & 1)]; /* replies go out on the other channel of the pair */
            if (sim_replies && e.audio && e.mhz && o) {
                if (IN(o, s - 460, 68)) gate_burst(B_REPLY, s - 460, 68, NULL);
                if (!g && IN(o, s - 560, 68)) gate_burst(B_REPLY, s - 560, 68, NULL);
            }
            if (e.mhz && s + 2500 > gen_us && s + 2500 <= t) ++sent[f & 1];
            unsigned len = e.mhz && e.mhz == short_mhz ? short_us : 2500;
            if (e.mhz && (e.mhz != weak_mhz || sim_g >= weak_g) &&
                (IN(e.mhz, s, len) ||
                 (sim_sym && (IN(e.mhz - 2, s, len) || IN(e.mhz + 2, s, len))))) {
                ++heard[f & 1];
                if (s_hop_run && nerr < sizeof(errs) / sizeof(errs[0]))
                    errs[nerr++] = s - tune_us - s_hl;
                sym_gb = gb_fn ? gb_fn(g, f) : 0;
                gate_burst(B_BAR, s, len, &e);
            }
            if (sim_alias && e.mhz && (IN(e.mhz - 8, s, 2500) || IN(e.mhz + 8, s, 2500))) {
                ev_t a = e;
                a.mhz = cur, a.q = 56;
                gate_burst(B_ALIAS, s, 2500, &a);
            }
            ev_t b = e;
            b.mhz = bar[0], b.audio = false;
            if (!g && sim_between && (f & 1) && IN(b.mhz, s, 2500))
                gate_burst(B_BETWEEN, s, 2500, &b);
        }
        int64_t fs = s0 + hash(f) % 4520,
                d = fs - s0 < s0 + fr - fs ? fs - s0 : s0 + fr - fs; /* to the next frame */
        if (!s_hop_run)
            d = f & 1 ? fs - s0 + fr < s0 + fr - fs ? fs - s0 + fr
                                                    : s0 + fr - fs /* to the even frames */
                : fs - s0 < s0 + 2 * fr - fs ? fs - s0
                                             : s0 + 2 * fr - fs;
        if (sim_foreign && cur && IN(cur, fs, 1500)) {
            bool on = gate_burst(B_FOREIGN, fs, 1500, NULL);
            foreign_bad += closed && (on ? d > 310 : d < 290);
        }
    }
#undef IN
    gen_us = t;
}

static unsigned sim_tune(unsigned mhz)
{
    sim_to(now_us);
    if (cur >= GRID0) dwell_us[(cur - GRID0) / 2] += now_us - tune_us;
    cur = mhz, tune_us = now_us, ++ntune;
    return 460;
}

static int64_t mute_first, mute_last; /* acq_mute() seen set: first and last time (0 never) */
static void sim_run(int64_t t) /* the clock to t: the hop timer fires on time, then the air */
{
    if (acq_mute()) mute_last = now_us, mute_first = mute_first ? mute_first : now_us;
    for (; hop_at >= 0 && hop_at <= t;) now_us = hop_at, hop_at = -1, hop_cb(NULL);
    if (sim_at <= t) now_us = sim_at, sim_at = INT64_MAX, sim_to(now_us), sim_at_fn();
    now_us = t, sim_to(t);
    if (t >= stop_at) stop_at = INT64_MAX, ++s_gen, sim_req = true;
}

int xQueueReceive(QueueHandle_t q, void *e, uint32_t ticks)
{
    for (int64_t t = now_us, end = now_us + ticks * 1000LL; t <= end; t += 100) {
        sim_run(t);
        unsigned b = 0;
        for (unsigned i = 1; i < npend; ++i) b = pend[i].t_us < pend[b].t_us ? i : b;
        if (npend && pend[b].t_us + 3000 <= t) {
            if (pend[b].audio) last_aud_us = t;
            memcpy(e, &pend[b], sizeof(ev_t)), pend[b] = pend[--npend];
            return pdTRUE;
        }
    }
    return 0;
}

void xQueueReset(QueueHandle_t q) { npend = 0; }
void vTaskDelay(uint32_t ticks) { sim_run(now_us + ticks * 1000LL); }

/* note() lines with their time (ACQ_LOG set: also printed); # HOP lines are not kept */
static struct {
    int64_t t;
    char s[120];
} lines[2048];
static unsigned nlines;
static int64_t pair_t; /* the first # PAIR line */
static void sim_line(const char *s)
{
    if (getenv("ACQ_LOG")) printf("%9.3f %s", now_us / 1e6, s);
    if (!pair_t && !strncmp(s, "# PAIR", 6)) pair_t = now_us;
    if (!strncmp(s, "# LOST", 6)) lost_g = -1;
    if (!strncmp(s, "# SCAN done", 11)) scan_g = sim_g;
    if (nlines < 2048 && strncmp(s, "# HOP", 5))
        lines[nlines].t = now_us, snprintf(lines[nlines++].s, 120, "%.119s", s);
}

/* index of the first line from `from` on that starts with p, -1 none; line_at: its time */
static int line_i(const char *p, int64_t from)
{
    for (unsigned i = 0; i < nlines; ++i)
        if (lines[i].t >= from && !strncmp(lines[i].s, p, strlen(p))) return i;
    return -1;
}
static int64_t line_at(const char *p, int64_t from)
{
    int i = line_i(p, from);
    return i < 0 ? -1 : lines[i].t;
}

/* NVS opened for writing: when, and how often while audio played (the pair locked, the AGC released
 * to play, an audio burst taken within the last 50 ms; at the end of a run, a request, within 92
 * ms: the ring still plays) */
static unsigned flash_n, flash_play,
    flash_req; /* flash_req: at the run's end (the request), not in flash_n */
static int64_t flash_t;
static void sim_flash(void)
{
    if (sim_req) { /* the loop ended on a request: the I2S ring (up to 92 ms) still plays the last
                      audio pushed */
        ++flash_req;
        if (now_us - last_aud_us < 92000) {
            ++flash_play;
            if (getenv("ACQ_LOG"))
                printf("%9.3f NVS write at a request while the ring plays\n", now_us / 1e6);
        }
        return;
    }
    ++flash_n, flash_t = now_us;
    if (s_lock && !agc_held && now_us - last_aud_us < 50000) {
        ++flash_play;
        if (getenv("ACQ_LOG")) printf("%9.3f NVS write while playing\n", now_us / 1e6);
    }
}

static void
sim_reset(unsigned a,
          unsigned p) /* the bar on a (and p, one frame later); radio idle, no stored pair */
{
    sim_tune(0);
    memset(bar, 0, sizeof(bar)), bar[0] = a, bar[1] = p, npend = ntune = 0, cur = 0,
                                 gen_us = tune_us = now_us;
    sim_ppm = grp_us[0] = grp_us[1] = grp_us[2] = 0, gb_fn = NULL,
    sim_between = sim_replies = sim_foreign = sim_dup = sim_alias = sim_sym = sim_hdr = sim_car1 =
        sim_up = false,
    sim_hook = NULL;
    sim_at = stop_at = INT64_MAX, hop_at = -1, s_hop_run = s_solo = false, nlines = nerr = 0;
    alias_pk = 16, sim_g = sim_ga = 60,
    seed_mhz = weak_mhz = sim_agc = short_mhz = hop_n[0] = hop_n[1] = 0;
    memset(gate, 0, sizeof(gate)), memset(sent, 0, sizeof(sent)), memset(heard, 0, sizeof(heard)),
        put = foreign_bad = 0;
    memset(dwell_us, 0, sizeof(dwell_us)), memset(s_pg, 0, sizeof(s_pg)),
        memset(s_own, 0, sizeof(s_own)), clear();
    memset(s_third, 0, sizeof(s_third)), s_demod = false;
}

static int64_t dwell(unsigned mhz)
{
    sim_tune(cur);
    return mhz >= GRID0 && mhz < GRID0 + 2 * GRID_N ? dwell_us[(mhz - GRID0) / 2] : 0;
}

/* |x| rms (0.1 LSB) the gate reads for a complex Gaussian burst of true |x| rms A on a folding
 * 4-bit lane */
static int wrap_rms(double A)
{
    static struct {
        double a;
        int r;
    } memo[1 << 16]; /* the same levels recur at every burst: computed once each */
    uint64_t k;
    memcpy(&k, &A, sizeof(k));
    unsigned h = (unsigned)(k ^ k >> 29) * 2654435761u >> 16;
    for (; memo[h].r && memo[h].a != A; h = (h + 1) & 0xffff) {}
    if (memo[h].r) return memo[h].r - 1;
    memo[h].a = A, memo[h].r = 1;
    unsigned s = 12345;
    double p = 0, sd = A / 10 / sqrt(2);
    for (int i = 0; i < 4000; ++i) {
        double x[2];
        s = s * 1103515245 + 12345;
        double u1 = ((s >> 8) + 1.0) / 16777217;
        s = s * 1103515245 + 12345;
        double u2 = (s >> 8) / 16777216.0;
        x[0] = sd * sqrt(-2 * log(u1)) * cos(2 * M_PI * u2),
        x[1] = sd * sqrt(-2 * log(u1)) * sin(2 * M_PI * u2);
        for (int c = 0; c < 2; ++c) {
            int f = (int)floor(x[c]);
            double v = (f >= 0 ? (f & 7) : (f & 7) - 8) +
                       0.5; /* sign + 3 low bits: beyond 8 LSB the magnitude folds */
            p += v * v;
        }
    }
    return (memo[h].r = 1 + (int)lround(10 * sqrt(p / 4000))) - 1;
}

/* the reading of a burst at index g on lane l, lane-0 amplitude a82 at index 82 (1 dB per index) */
static int lane_rms(double a82, int g, unsigned l)
{
    double a = a82 * pow(10, (g - 82) / 20.0);
    return l ? wrap_rms(a * (1 << l)) : (int)lround(100 * tanh(a / 100));
}

static bool lane_in_band(double a82, int g, unsigned l)
{
    int r = lane_rms(a82, g, l);
    return r + 8 >= (int)agc_t(l, 54) && r <= (int)agc_t(l, 54) + 8;
}

/* in the band, or held on the coarse lane at the top under its band but where it still decodes (rms
 * 25 and up): the fine lane is entered only under its own target (26) */
static bool lane_ok(double a82, int g, unsigned l)
{ return lane_in_band(a82, g, l) || (!l && g == 82 && lane_rms(a82, g, l) >= 25); }

static bool
    lane_lost; /* every burst fails to decode: the decode's fold feedback (gate.c agc_done) */
static unsigned lane_pr, lane_pgl; /* its previous burst: reading, setting */

/* one burst through the AGC (+-2 rms noise); the next lane, *g its index (clamped as the firmware
 * does) */
static unsigned lane_burst(double a82, int *g, unsigned l, unsigned *seed)
{
    *seed = *seed * 1103515245 + 12345;
    int r = lane_rms(a82, *g, l) + (int)(*seed >> 16) % 5 - 2;
    if (r < 0) r = 0;
    unsigned l0 = l, g0 = *g, mem = 0; /* fold memory: not modelled here */
    l = agc_move(r, 54, l, g, 82, NULL);
    if (agc_decoded(r, g0 + l0 * GAIN_LANE, 2000, lane_lost, &lane_pr, &lane_pgl, 54, &mem) && l)
        *g = 82, l = 0;
    *g = *g < 20 ? 20 : *g > 82 ? 82 : *g;
    return l;
}

static const unsigned QT0[2] = {Q_SUSPECT, Q_SUSPECT};
/* The symbol listings: two bursts (5801 and 5809 MHz) in the console's format, per carrier the
 * symbols from the preamble on as digits 0-3, built by the test encoder (enc.h): both carriers with
 * the constant header bits (the lower one's group bits 01) and N = 9 segments of random bodies,
 * segment 0 of the lower carrier an L stream (ID bit 3 clear), of the upper a U stream (set), all
 * passing their checks */
static char s_lst[2][8192];
static void listings(void)
{
    static uint8_t p[2][ENC_BYTES], sym[2][ENC_SYM(0, ENC_BYTES) / 4 + 2];
    uint32_t r = 0x2545F491u;
    for (int b = 0; b < 2; ++b) {
        uint8_t h[2][9] = {{0x00, 0x02, 0x03, 0xd9, 0xb4}, {0x80, 0x40, 0x03, 0xc0, 0x30}};
        char *w = s_lst[b] + sprintf(s_lst[b], "burst  %u us  channel %u MHz\n",
                                     10000000u + 40680u * b, 5801u + 8 * b);
        enc_hdr(h, 9);
        for (int c = 0; c < 2; ++c) {
            memcpy(p[c], h[c], 9);
            for (int i = 0; i < 9; ++i) {
                enc_seg_t g = {.id = (c ? 0x08 : 0) | (i >= 4 ? 0x10 : 0) | (i & 3), .e = 9};
                for (int j = 0; j < 48; ++j) r ^= r << 13, r ^= r >> 17, r ^= r << 5, g.body[j] = r;
                enc_seg(p[c] + 9 + ENC_SEG * i, &g);
            }
            int n = enc_carrier(sym[c], 0, p[c], 9 + ENC_SEG * 9);
            w += sprintf(w, "  %c rms dphase error  5.0 deg  ", c ? 'U' : 'L');
            for (int k = 0; k < n; ++k) *w++ = '0' + (sym[c][k >> 2] >> (6 - 2 * (k & 3)) & 3);
            *w++ = '\n';
        }
    }
}
static char msg[160];

void setUp(void) {}
void tearDown(void) {}

static void test_hdr_const_decode(void)
{
    static const uint64_t id[2] = {0x000203d9b0ull,
                                   0x804003c030ull}; /* the bar's constant header bits */
    char line[8192];
    int bursts = 0;
    for (int a = 0; a < 2; ++a) {
        FILE *f = fmemopen(s_lst[a], strlen(s_lst[a]), "r");
        TEST_ASSERT_NOT_NULL(f);
        while (fgets(line, sizeof(line), f)) {
            char *k = strrchr(line, ' ');
            if (!strstr(line, " rms ") || !k) continue;
            int stream = strstr(line, "U rms") != NULL, n = LEAD;
            static uint8_t s[4096];
            memset(s, 0, sizeof(s));
            for (int i = 0; i < LEAD; ++i)
                s[i >> 2] |= (3 * i & 3) << (6 - 2 * (i & 3)); /* chip layout: noise lead */
            for (++k; *k >= '0' && *k <= '3'; ++k, ++n)
                s[n >> 2] |= (*k - '0') << (6 - 2 * (n & 3));
            uint64_t h;
            int at;
            TEST_ASSERT_EQUAL_INT(1 + stream, acq_decode(s, n, &h, &at));
            TEST_ASSERT_EQUAL_INT(LEAD, at);
            TEST_ASSERT_EQUAL_INT(stream, acq_match(id, 3, h));
            TEST_ASSERT_EQUAL_INT(-1, acq_match(id, 1 << !stream, h));
            int p = LEAD + 28 + 25;
            s[(p + 3) >> 2] ^=
                1 << (6 - 2 * ((p + 3) & 3)); /* header bits 6-7: header-constant mismatch */
            TEST_ASSERT_EQUAL_INT(1 + stream, acq_decode(s, n, &h, &at));
            TEST_ASSERT_EQUAL_INT(-1, acq_match(id, 3, h));
            s[(p + 3) >> 2] ^= 1 << (6 - 2 * ((p + 3) & 3));
            s[(p + 100) >> 2] ^=
                1 << (6 - 2 * ((p + 100) & 3)); /* segment 0: checks fail, header still matches */
            TEST_ASSERT_EQUAL_INT(0, acq_decode(s, n, &h, &at));
            TEST_ASSERT_EQUAL_INT(stream, acq_match(id, 3, h));
            TEST_ASSERT_EQUAL_INT(0, acq_decode(s, p + 40, &h, &at)); /* header-only burst */
            TEST_ASSERT_EQUAL_INT(stream, acq_match(id, 3, h));
            ++bursts;
        }
        fclose(f);
    }
    TEST_ASSERT_EQUAL_INT(4, bursts);
    printf("header-constant decode: %d carriers\n", bursts);
}

/* The mask of the constant header bits leaves out bits 16-21 of both carriers and lower bits 14-15
 * of the status word: a header message (bits 16-21 set, lower bit 15 set) and an announcement
 * (upper status byte db) match; a cleared type-byte bit (a speaker's copying head), a fixed-byte
 * bit or a sender bit does not */
static void test_hdr_const_status(void)
{
    static const uint64_t id[2] = {0x000203d9b0ull, 0x804003c030ull};
#define B(k) (1ull << (39 - (k)))
    const uint64_t st = B(16) | B(17) | B(18) | B(19) | B(20) | B(21);
    TEST_ASSERT_EQUAL_INT(0, acq_match(id, 3, (id[0] | st | B(15)) & ~B(14)));
    TEST_ASSERT_EQUAL_INT(1, acq_match(id, 2, id[1] | st));
    TEST_ASSERT_EQUAL_INT(1, acq_match(id, 2, (id[1] & ~st) | (0xdbull << 16 & st)));
    for (int i = 0; i < 2; ++i) {
        TEST_ASSERT_EQUAL_INT(-1, acq_match(id, 1 << i, (id[i] | st) & ~B(25)));
        TEST_ASSERT_EQUAL_INT(-1, acq_match(id, 1 << i, id[i] ^ B(29)));
        TEST_ASSERT_EQUAL_INT(-1, acq_match(id, 1 << i, id[i] & ~B(34)));
    }
#undef B
}

/* A header verified by the checks over both carriers (pipeline.c: hdr_check) as acq_symbols takes
 * it: the lower listing with a constant header bit and a group bit wrong neither matches the header
 * constants nor votes its side; with the corrected header bits given it is accepted (queued as the
 * lower half) and votes the group bits it was sent with (01, THIRD_N times in a row: the third
 * group) */
static int listing(const char *tag, uint8_t *y);
static void test_hdr_const_corrected(void)
{
    static const uint64_t id = 0x000203d9b0ull;
    static uint8_t y[1024];
    int n = listing("L rms", y), at, p = LEAD + 28 + 25;
    uint64_t h;
    TEST_ASSERT_TRUE(n > p + 36);
    acq_decode(y, n, &h, &at);
    int side = acq_hdr_side(h);
    uint8_t hdr[9] = {0};
    for (int i = 0; i < 5; ++i) hdr[i] = h >> (32 - 8 * i);
    y[(p + 3) >> 2] ^= 1 << (6 - 2 * ((p + 3) & 3));   /* header bit 7: a constant one */
    y[(p + 18) >> 2] ^= 1 << (6 - 2 * ((p + 18) & 3)); /* bit 37: group bits */
    TEST_ASSERT_TRUE(side > 0 && acq_hdr_side(h ^ 4) != side);
    s_st.have = 3, s_id[0] = id & s_mask[0], s_id[1] = 0x804003c030ull, s_demod = true,
    s_vmhz = 5773;
    for (int v = 0; v < 2; ++v) {
        npend = 0, s_hv = 0;
        for (int k = 0; k < THIRD_N; ++k) /* the listing's 01: THIRD_N votes decide */
            acq_symbols(5773, 0, T0 + 4520 * k, y, n, acq_sync(y, n), 0, 350, 20, 54, 60,
                        v ? hdr : NULL);
        TEST_ASSERT_EQUAL_UINT_MESSAGE(v ? THIRD_N : 0, npend,
                                       v ? "corrected header: not accepted"
                                         : "wrong header constants accepted");
        if (v) TEST_ASSERT_EQUAL_INT(0, pend[0].half);
        unsigned st = s_hv;
        TEST_ASSERT_EQUAL_UINT_MESSAGE(v ? 3 : acq_hdr_side(h ^ 4), acq_vote(&st, 0),
                                       "side vote"); /* h bit 2: bit 37;
                                                      * the listing's 01 alone: the third group */
    }
    /* both carriers while the side check counts votes (s_vmhz), also with the header constants
     * whole; not without the acquisition demodulating, nor once the side is decided and c's half
     * known */
    TEST_ASSERT_TRUE(acq_learn(0) && acq_learn(1));
    s_vmhz = 0;
    TEST_ASSERT_FALSE(acq_learn(0) || acq_learn(1));
    s_st.have = 1;
    TEST_ASSERT_TRUE(!acq_learn(0) && acq_learn(1));
    s_demod = false, s_vmhz = 5773;
    TEST_ASSERT_FALSE(acq_learn(0) || acq_learn(1));
    s_demod = false, s_vmhz = 0, s_st.have = 0, npend = 0;
}

/* AGC, per burst on the index the burst was received at: a burst of amplitude 10^((g + L) / 20) / k
 * (about 1 dB per index, L the level in dB), clipped to rms = 100 tanh(a / 100) as the 4-bit
 * samples do (4.9 rms per index at 54, as measured 4.5-5), plus burst noise of +-2 rms. Checks:
 * settles from any start; after +-6 dB in the band within 4 bursts; follows a 1 dB per 50 bursts
 * ramp; on a constant level with noise at most one step (no hunting) */
static void test_agc(void)
{
    TEST_ASSERT_EQUAL_INT(0, agc_step(54, 54));
    TEST_ASSERT_EQUAL_INT(0, agc_step(46, 54));
    TEST_ASSERT_EQUAL_INT(0, agc_step(62, 54));
    TEST_ASSERT_EQUAL_INT(-2, agc_step(63, 54)); /* just outside: 2, the smallest step */
    TEST_ASSERT_EQUAL_INT(2, agc_step(45, 54));
    TEST_ASSERT_EQUAL_INT(3, agc_step(38, 54)); /* under the band by the error, 1 dB per index */
    TEST_ASSERT_EQUAL_INT(5, agc_step(30, 54));
    TEST_ASSERT_EQUAL_INT(6, agc_step(0, 54)); /* at most 6 */
    TEST_ASSERT_EQUAL_INT(
        -3, agc_step(66, 54)); /* over it (clipped): (rms - 52) / 4, 3-4.5 a clipped index */
    TEST_ASSERT_EQUAL_INT(-4, agc_step(70, 54));
    TEST_ASSERT_EQUAL_INT(-6, agc_step(80, 54));
    TEST_ASSERT_EQUAL_INT(-6, agc_step(100, 54));
    int settled = 0;
    for (double k = 10; k < 1e4; k *= 1.07)
        for (int g0 = 20; g0 <= 82; g0 += 7) {
            int g = g0, n = 0, nmax = 0, steps = 0, last = 0, rev = 0, out = 0;
            unsigned seed = g0 * 7919 + (unsigned)k;
            double L = 0;
            for (int i = 0; i < 4000; ++i) {
                if (i == 1000) L = 6, n = 0;                      /* +6 dB */
                if (i == 1500) L = 0, n = 0;                      /* -6 dB */
                if (i >= 2000 && i < 2300 && i % 50 == 0) L += 1; /* ramp: 6 dB over 300 bursts */
                if (i == 2500) steps = rev = 0;                   /* from here a constant level */
                seed = seed * 1103515245 + 12345;
                int r = 100 * tanh(pow(1.122, g + L) / k) + (int)(seed >> 16) % 5 - 2;
                if (r < 0) r = 0;
                int d = agc_step(r, 54), g1 = g + d < 20 ? 20 : g + d > 82 ? 82 : g + d;
                bool in = r >= 46 && r <= 62;
                if ((i == 1000 + n || i == 1500 + n) && !in && ++n > nmax)
                    nmax = n; /* out of band after a level step */
                if (i >= 2000 && i < 2400) out += !in;
                if (g1 != g) rev += last && (g1 > g) != (last > 0), last = g1 - g, ++steps;
                g = g1;
            }
            if (g == 20 || g == 82) continue; /* level outside the table: pinned at a limit */
            snprintf(msg, sizeof(msg), "k %.1f, start index %d", k, g0);
            TEST_ASSERT_LESS_OR_EQUAL_INT_MESSAGE(
                3, nmax, msg); /* in band from the 4th burst after +-6 dB */
            TEST_ASSERT_LESS_OR_EQUAL_INT_MESSAGE(8, out,
                                                  msg); /* ramp: one burst out per 2-index step */
            TEST_ASSERT_LESS_OR_EQUAL_INT_MESSAGE(1, steps, msg); /* constant level: no hunting */
            TEST_ASSERT_EQUAL_INT_MESSAGE(0, rev, msg);
            ++settled;
        }
    TEST_ASSERT_GREATER_THAN_INT(300, settled);
    printf("AGC settled from %d starts\n", settled);
}

/* A steady level. The gate's taps (gate_rules.h, 0, 9, 18, 27) read a steady burst 0.6 dB apart
 * p5-p95 (gate_test test_tap_symbol_phase); an index moves the reading 0.93-0.99 dB. Model: 0.96 dB
 * an index, a residual of +-0.3 dB at 9 Hz (13.3 bursts of a channel), readings +-1: from any index
 * 64-72 the AGC is in the band after one step and then holds, no step after burst 20. The old taps'
 * swing (+-1.35 dB, recorded traces) on the same steps: the AGC steps at its crests and troughs (2
 * indices, where one-index steps near the band once kept it smaller) but stays within 66-70, 2
 * indices of the level's own */
static void test_agc_dither(void)
{
    for (int sw = 0; sw < 2; ++sw)
        for (int g0 = 64; g0 <= 72; ++g0) {
            int g = g0, steps = 0, lo = 99, hi = 0;
            for (int i = 0; i < 2000; ++i) {
                double lv = 0.96 * (g - 68) + (sw ? 1.35 : 0.3) * sin(2 * M_PI * i / 13.3);
                int d = agc_step((unsigned)lround(54 * pow(10, lv / 20)) + (i & 1 ? 1 : -1), 54);
                if (i >= 20) steps += d != 0, lo = g < lo ? g : lo, hi = g > hi ? g : hi;
                g += d;
            }
            snprintf(msg, sizeof(msg), "%s from %d: %d steps, indices %d-%d",
                     sw ? "old swing" : "taps", g0, steps, lo, hi);
            TEST_ASSERT_TRUE_MESSAGE(sw ? lo >= 66 && hi <= 70 : !steps && lo >= 67 && hi <= 70,
                                     msg);
        }
}

/* Lanes: a burst of lane-0 amplitude a reads 100 tanh(a / 100) on the coarse lane; on lane l the
 * amplitude is a 2^l and the magnitudes fold beyond 8 LSB (wrap_rms: a complex Gaussian burst
 * quantised as the gate does, its |x| rms read back; the lane keeps the sign bit and drops the bit
 * above its three). The reading rises with the level but flattens to 52-63 once folding sets in.
 * Guard: a reading up to 40 means hardly any folding (true rms up to 44); the fine lanes' band is
 * 18-34; measured at fixed indices on the fine lane: rms 26, 32, 40, 50 at 64-70 decode 100 %, at
 * 72 the reading stays at 52-54 and 0-70 % decode */
static void test_lanes(void)
{
    for (int A = 20; A <= 300; A += 2) {
        int w = wrap_rms(A);
        TEST_ASSERT_GREATER_OR_EQUAL_INT(wrap_rms(A - 2) - 1, w);
        TEST_ASSERT_TRUE(w > 40 || A <= 44);
        TEST_ASSERT_LESS_OR_EQUAL_INT(66, w);
    }
    TEST_ASSERT_EQUAL_UINT(54, agc_t(0, 54));
    /* headroom: a burst at the fine target raised by the level swing's crest (1.35 dB of the 2.7 dB
     * at 8-9 Hz) and 2 dB more still reads at most 40, where folding sets in (recorded walk: fine
     * readings 30-39 failed 2 of 30, 40-49 12 of 22) */
    double A = 10;
    while (wrap_rms(A) < (int)agc_t(1, 54)) A *= 1.01;
    TEST_ASSERT_LESS_OR_EQUAL_INT(40, wrap_rms(A * pow(10, 3.35 / 20)));
    TEST_ASSERT_EQUAL_UINT(26, agc_t(1, 54));
    TEST_ASSERT_EQUAL_UINT(24, agc_t(2, 24));
    int lanes_ok = 0;
    for (double a82 = 4; a82 < 2000; a82 *= 1.05) /* lane-0 amplitude at index 82 */
        for (int g0 = 20; g0 <= 82; g0 += 31)
            for (unsigned l0 = 0; l0 < 3; ++l0) {
                int g = g0, flips = 0, out = 0;
                unsigned l = l0, seed = g0 * 31 + l0 + (unsigned)a82;
                for (int i = 0; i < 300; ++i) {
                    unsigned l1 = lane_burst(a82, &g, l, &seed);
                    if (i >= 100) flips += l1 != l, out += !lane_ok(a82, g, l1);
                    l = l1;
                }
                if (out && ((l == 2 && g == 82) || (!l && g == 20)))
                    continue; /* level beyond the table and lanes */
                snprintf(msg, sizeof(msg), "a82 %.1f, start index %d lane %u", a82, g0, l0);
                TEST_ASSERT_EQUAL_INT_MESSAGE(
                    0, flips, msg); /* constant level: settled in the band from any start, */
                TEST_ASSERT_EQUAL_INT_MESSAGE(0, out, msg); /* no lane changes */
                ++lanes_ok;
            }
    TEST_ASSERT_GREATER_THAN_INT(300, lanes_ok);
}

/* 9 dB below the band at the top index: the lane moves the bar into the band; back on the coarse
 * lane when the level returns to where that lane has headroom (its band 4 indices under the top).
 * At exactly the band's level at the top the fine lane stays (both in the band: the hysteresis) */
static void test_lane_hysteresis(void)
{
    double a = 54 * pow(10, -9 / 20.0);
    int g = 82, n = 0, flips = 0;
    unsigned l = 0, seed = 1;
    for (; n < 10 && !(l && lane_in_band(a, g, l)); ++n) l = lane_burst(a, &g, l, &seed);
    TEST_ASSERT_EQUAL_UINT(1, l);
    TEST_ASSERT_LESS_OR_EQUAL_INT(3, n);
    for (int i = 0; i < 1000; ++i) {
        unsigned l1 = lane_burst(a, &g, l, &seed);
        flips += l1 != l, l = l1;
    }
    TEST_ASSERT_EQUAL_UINT(1, l);
    TEST_ASSERT_EQUAL_INT(0, flips);
    TEST_ASSERT_TRUE(lane_in_band(a, g, l));
    a = 54 * pow(10, 4 / 20.0);
    for (n = 0; n < 10 && !(!l && lane_in_band(a, g, l)); ++n) l = lane_burst(a, &g, l, &seed);
    TEST_ASSERT_EQUAL_UINT(0, l);
    TEST_ASSERT_LESS_OR_EQUAL_INT(
        6, n); /* +13 dB: the folded bursts read 55-63, the index walks down 2 a burst first */
    for (int i = 0; i < 1000; ++i) {
        unsigned l1 = lane_burst(a, &g, l, &seed);
        flips += l1 != l, l = l1;
    }
    TEST_ASSERT_EQUAL_UINT(0, l);
    TEST_ASSERT_EQUAL_INT(0, flips);
}

/* a slow fade by 21 dB and back (1 dB per 50 bursts) from 3 dB above the band at the top: each lane
 * boundary crossed once each way */
static void test_lane_slow_fade(void)
{
    int g = 79, flips = 0, out = 0;
    unsigned l = 0, seed = 7;
    for (int i = 0; i < 2100; ++i) {
        double a = 54 * pow(10, (3 - (i < 1050 ? i : 2100 - i) / 50) / 20.0);
        unsigned l1 = lane_burst(a, &g, l, &seed);
        flips += l1 != l, out += !lane_ok(a, g, l1), l = l1;
    }
    TEST_ASSERT_EQUAL_INT(4, flips);
    TEST_ASSERT_EQUAL_UINT(0, l);
    TEST_ASSERT_LESS_OR_EQUAL_INT(8, out);
}

/* Gain search on the bar alone (a foreign burst carries other header constants and never enters
 * gain_next): the bar seen from rms 15, or from 30 (the coarse lane's decode floor measured: 19-24
 * 2-24 %, 30 95-99 %); from any level it ends in the band of its lane, or pinned at the end of the
 * range, within 9 dwells from 40 (6 indices a dwell while nothing is seen; 3 a dwell took up to 16)
 */
static void test_gain_search(void)
{
    for (int thr = 15; thr <= 30; thr += 15)
        for (double a82 = 3; a82 < 3000; a82 *= 1.1) {
            int g = 40, k = 0; /* GAIN_LO */
            unsigned l = 0, seen = 0;
            for (bool done = false; !done && k < 24; ++k) {
                int r = lane_rms(a82, g, l);
                unsigned n = r >= thr ? 2 : 0;
                seen += n, done = gain_next(n, r, 54, &g, &l, 82);
            }
            snprintf(msg, sizeof(msg), "a82 %.1f: index %d lane %u", a82, g, l);
            TEST_ASSERT_LESS_THAN_INT_MESSAGE(24, k, msg);
            snprintf(msg, sizeof(msg), "seen from %d: a82 %.1f: index %d lane %u after %d dwells",
                     thr, a82, g, l, k);
            TEST_ASSERT_LESS_OR_EQUAL_INT_MESSAGE(
                9, k, msg); /* 8 dwells from 40 to the top, one more for a lane */
            if (!seen) {    /* nothing of the bar: the caller's fallback */
                TEST_ASSERT_LESS_THAN_DOUBLE(thr, a82);
                TEST_ASSERT_EQUAL_UINT(0, l);
                TEST_ASSERT_EQUAL_INT(82, g);
                continue;
            }
            bool in = lane_in_band(a82, g, l), above = lane_rms(a82, g, l) > (int)agc_t(l, 54) + 8;
            TEST_ASSERT_TRUE_MESSAGE(in || (above && g < 82 && !l) || (l == 2 && g == 82) ||
                                         lane_ok(a82, g, l),
                                     msg); /* first index above the band: the AGC steps it */
            if (fabs(a82 - 54 * pow(10, -9 / 20.0)) < 2) { /* 9 dB under the band at the top */
                TEST_ASSERT_EQUAL_UINT_MESSAGE(1, l, msg);
                TEST_ASSERT_TRUE_MESSAGE(in, msg);
            }
        }
}

/* Measured: at index 73 the bar (rms 25 there) was not in the band; the old rule stopped on a
 * foreign 53 */
static void test_gain_next(void)
{
    int g = 73;
    unsigned l = 0;
    TEST_ASSERT_FALSE(gain_next(2, 25, 54, &g, &l, 82)); /* 6.7 dB under the target: up 6 */
    TEST_ASSERT_EQUAL_INT(79, g);
    TEST_ASSERT_EQUAL_UINT(0, l);
    TEST_ASSERT_FALSE(
        gain_next(0, 0, 54, &g, &l, 82)); /* nothing of the bar seen: on up, 6, to the top */
    TEST_ASSERT_EQUAL_INT(82, g);
    g = 82;
    TEST_ASSERT_TRUE(gain_next(2, 34, 54, &g, &l, 82)); /* top, under the band, decodable: stop */
    TEST_ASSERT_EQUAL_UINT(0, l);
    TEST_ASSERT_EQUAL_INT(82, g);
    TEST_ASSERT_TRUE(
        gain_next(2, 28, 54, &g, &l, 82)); /* top, 28: over the fine target, the coarse lane */
    TEST_ASSERT_EQUAL_UINT(0, l);
    TEST_ASSERT_FALSE(gain_next(2, 24, 54, &g, &l, 82)); /* top, under the fine target: fine lane */
    TEST_ASSERT_EQUAL_UINT(1, l);
    TEST_ASSERT_EQUAL_INT(77, g);
    TEST_ASSERT_TRUE(gain_next(2, 32, 54, &g, &l, 82)); /* in its band: stop */
    TEST_ASSERT_EQUAL_UINT(1, l);
    TEST_ASSERT_EQUAL_INT(77, g);
}

/* 5777: one burst dipped 6 dB (rms 28 at 78), the AGC stepped to 80 and 82 (now to the top at
 * once), where the recovered level read 43: no lane change (the old rule entered the fine lane, the
 * next burst folded). A sustained reading under 26 at the top still enters the fine lane */
static void test_agc_dip_5777(void)
{
    int g = 78;
    unsigned l = agc_move(28, 54, 0, &g, 82, NULL);
    g = g > 82 ? 82 : g;
    TEST_ASSERT_EQUAL_UINT(0, l);
    TEST_ASSERT_EQUAL_INT(82, g);
    l = agc_move(40, 54, l, &g, 82, NULL), g = g > 82 ? 82 : g;
    TEST_ASSERT_EQUAL_UINT(0, l);
    TEST_ASSERT_EQUAL_INT(82, g);
    l = agc_move(43, 54, l, &g, 82, NULL), g = g > 82 ? 82 : g;
    TEST_ASSERT_EQUAL_UINT(0, l);
    TEST_ASSERT_EQUAL_INT(82, g);
    l = agc_move(45, 54, l, &g, 82, NULL), g = g > 82 ? 82 : g;
    TEST_ASSERT_EQUAL_UINT(0, l);
    TEST_ASSERT_EQUAL_INT(82, g);
    l = agc_move(31, 54, l, &g, 82, NULL),
    g = g > 82 ? 82 : g; /* in the coarse decode range: kept */
    TEST_ASSERT_EQUAL_UINT(0, l);
    TEST_ASSERT_EQUAL_INT(82, g);
    l = agc_move(25, 54, l, &g, 82, NULL);
    TEST_ASSERT_EQUAL_UINT(1, l);
    TEST_ASSERT_EQUAL_INT(76, g);
    /* a level that reads 43 at the top on the coarse lane, with noise: kept there; one at 23: the
     * fine lane */
    unsigned seed = 3, flips = 0;
    double a = 100 * atanh(0.43);
    for (int i = 0; i < 1000; ++i) {
        unsigned l1 = lane_burst(a, &g, l = 0, &seed);
        flips += l1 != 0;
        g = 82;
    }
    TEST_ASSERT_EQUAL_UINT(0, flips);
    a = 100 * atanh(0.23), g = 82, l = 0;
    for (int i = 0; i < 3; ++i) l = lane_burst(a, &g, l, &seed);
    TEST_ASSERT_EQUAL_UINT(1, l);
    TEST_ASSERT_TRUE(lane_in_band(a, g, l));
    for (int i = 0; i < 1000; ++i) {
        unsigned l1 = lane_burst(a, &g, l, &seed);
        flips += l1 != l, l = l1;
    }
    TEST_ASSERT_EQUAL_UINT(1, l);
    TEST_ASSERT_EQUAL_UINT(0, flips);
}

/* 5801: a fast fade (coarse 44, 33, 22 at 82) enters the fine lane at 22; the level returns within
 * 2 bursts and the fine lane folds (53, 54). The first folded reading goes back to the coarse lane
 * at the top (before: down the fine lane 2 indices a burst, 3 bursts folded and lost). Measured
 * with the fine target at 32 (entered at 79, then 21, 23 and 40 at 82 before the fold); the
 * readings on the fine lane are those of that index */
static void test_fast_fade_5801(void)
{
    int g = 82;
    unsigned l = 0;
    l = agc_move(44, 54, l, &g, 82, NULL), g = g > 82 ? 82 : g;
    TEST_ASSERT_EQUAL_UINT(0, l);
    TEST_ASSERT_EQUAL_INT(82, g);
    l = agc_move(33, 54, l, &g, 82, NULL), g = g > 82 ? 82 : g;
    TEST_ASSERT_EQUAL_UINT(0, l);
    TEST_ASSERT_EQUAL_INT(82, g);
    l = agc_move(22, 54, l, &g, 82, NULL);
    TEST_ASSERT_EQUAL_UINT(1, l);
    TEST_ASSERT_EQUAL_INT(77, g);
    l = agc_move(16, 54, l, &g, 82, NULL),
    g = g > 82 ? 82 : g; /* 21 at 79: under the fine band at 77 */
    TEST_ASSERT_EQUAL_UINT(1, l);
    TEST_ASSERT_EQUAL_INT(81, g);
    l = agc_move(26, 54, l, &g, 82, NULL);
    TEST_ASSERT_EQUAL_UINT(1, l);
    TEST_ASSERT_EQUAL_INT(81, g);
    l = agc_move(53, 54, l, &g, 82, NULL); /* folded: coarse lane, top index */
    TEST_ASSERT_EQUAL_UINT(0, l);
    TEST_ASSERT_EQUAL_INT(82, g);
    l = agc_move(66, 54, l, &g, 82,
                 NULL); /* clipped on the coarse lane: down 3 (centre: 66.5 at 72, 54 at 69.4) */
    TEST_ASSERT_EQUAL_UINT(0, l);
    TEST_ASSERT_EQUAL_INT(79, g);
    /* the model: a level that reads 60 on the coarse lane at 82, met on the fine lane at the top:
     * one folded burst, then the coarse lane, in its band within 3 bursts, no lane change after */
    double a = 100 * atanh(0.60);
    unsigned seed = 5, flips = 0, n = 0;
    g = 82, l = lane_burst(a, &g, 1, &seed);
    TEST_ASSERT_EQUAL_UINT(0, l);
    TEST_ASSERT_EQUAL_INT(82, g);
    for (; n < 5 && !lane_in_band(a, g, l); ++n) l = lane_burst(a, &g, l, &seed);
    TEST_ASSERT_EQUAL_UINT(0, l);
    TEST_ASSERT_LESS_OR_EQUAL_UINT(3, n);
    for (int i = 0; i < 1000; ++i) {
        unsigned l1 = lane_burst(a, &g, l, &seed);
        flips += l1 != l, l = l1;
    }
    TEST_ASSERT_EQUAL_UINT(0, l);
    TEST_ASSERT_EQUAL_UINT(0, flips);
}

/* Recorded walk: after a shadow lifts the first fine-lane burst reads 40-49 and is lost (a fold
 * reading inside the band's reach, under the fold rule past the band + 8; at index 80 the exit on a
 * rise cannot fire: the coarse lane at the top would read about 25 for an unfolded 40, under its
 * 30). The decode's failure takes the channel to the coarse lane at the top for its next burst,
 * which reads 41-45 there and stays (lane 0, top). A failure at or under the fine band (deep
 * shadow, 25) or on the coarse lane (45, or clipped at 70) moves nothing; a steady weak level whose
 * every burst fails keeps its lane */
static void test_agc_fold_on_failure(void)
{
    int g = 80;
    unsigned mem = 0;
    unsigned l = agc_move(40, 54, 1, &g, 82, NULL);
    TEST_ASSERT_EQUAL_UINT(
        1, l); /* the gate's decision at the burst's close, before the decode: the fine lane */
    if (l && agc_fold(40, 80 + GAIN_LANE, 0, 0, 54, &mem))
        g = 82, l = 0; /* the decode failed (gate.c agc_done) */
    TEST_ASSERT_EQUAL_UINT(0, l);
    TEST_ASSERT_EQUAL_INT(82, g);
    for (unsigned r = 41; r <= 45;
         r += 2) { /* decoded on the coarse lane: no further lane change */
        l = agc_move(r, 54, l, &g, 82, NULL), g = g > 82 ? 82 : g;
        TEST_ASSERT_EQUAL_UINT(0, l);
        TEST_ASSERT_EQUAL_INT(82, g);
    }
    TEST_ASSERT_FALSE(agc_fold(25, 82 + GAIN_LANE, 0, 0, 54, &mem)); /* deep shadow: a real loss */
    TEST_ASSERT_FALSE(agc_fold(34, 82 + 2 * GAIN_LANE, 0, 0, 54, &mem));
    TEST_ASSERT_TRUE(agc_fold(35, 82 + 2 * GAIN_LANE, 0, 0, 54, &mem));
    TEST_ASSERT_FALSE(
        agc_fold(45, 80, 0, 0, 54, &mem)); /* the coarse lane clips, it does not fold */
    TEST_ASSERT_FALSE(agc_fold(70, 76, 50, 76, 54, &mem));
    /* a jump: fine 20 decoded, then 33 at the same setting lost (a fold reading in the band, 1.65
     * x): a fold; 28 after 20 (1.4 x) is none; 33 after 20 read 4 indices lower is the AGC's own
     * step (none); under the target none */
    TEST_ASSERT_TRUE(agc_fold(33, 80 + GAIN_LANE, 20, 80 + GAIN_LANE, 54, &mem));
    TEST_ASSERT_FALSE(agc_fold(28, 80 + GAIN_LANE, 20, 80 + GAIN_LANE, 54, &mem));
    TEST_ASSERT_FALSE(agc_fold(33, 80 + GAIN_LANE, 20, 76 + GAIN_LANE, 54, &mem));
    TEST_ASSERT_FALSE(agc_fold(33, 80 + 2 * GAIN_LANE, 20, 80 + GAIN_LANE, 54, &mem));
    TEST_ASSERT_FALSE(agc_fold(20, 82 + GAIN_LANE, 12, 82 + GAIN_LANE, 54, &mem));
    TEST_ASSERT_FALSE(agc_fold(33, 82 + GAIN_LANE, 20, 82, 54,
                               &mem)); /* first fine burst after the coarse lane */
    /* steady levels from 18 dB under the coarse band at the top to the fine lane's top: every burst
     * lost, no lane change once settled */
    lane_lost = true, lane_pr = lane_pgl = 0;
    for (double a = 54 * pow(10, -18 / 20.0); a < 54 * pow(10, -4 / 20.0); a *= 1.05) {
        unsigned seed = 11, flips = 0;
        g = 82, l = 0;
        for (int i = 0; i < 300; ++i) {
            unsigned l1 = lane_burst(a, &g, l, &seed);
            flips += i >= 20 && l1 != l, l = l1;
        }
        snprintf(msg, sizeof(msg), "a82 %.1f", a);
        TEST_ASSERT_EQUAL_UINT_MESSAGE(0, flips, msg);
    }
    lane_lost = false;
}

/* Fold memory: a fold (fine 53) takes the channel to the coarse lane at the top; a second dip
 * within the crossing (coarse 22 at the top, decoded) keeps the coarse lane for FOLD_MEM bursts
 * (300 ms) before the fine lane is entered; a failed coarse burst ends the memory at once; a fold
 * told by a failed decode starts it too. Without the memory the first dip enters the fine lane */
static void test_agc_fold_memory(void)
{
    unsigned mem = 0, l;
    int g = 80, n;
    l = agc_move(53, 54, 1, &g, 82, &mem);
    TEST_ASSERT_EQUAL_UINT(0, l);
    TEST_ASSERT_EQUAL_INT(82, g);
    for (n = 0; n < 50; ++n)
        if (g = 82, agc_move(22, 54, 0, &g, 82, &mem)) break;
    TEST_ASSERT_EQUAL_INT(FOLD_MEM - 1, n); /* the 33rd burst enters */
    g = 80, agc_move(53, 54, 1, &g, 82, &mem);
    TEST_ASSERT_FALSE(
        agc_fold(22, 82, 0, 0, 54, &mem)); /* a coarse burst lost: no fold, the memory ends */
    g = 82;
    TEST_ASSERT_EQUAL_UINT(1, agc_move(22, 54, 0, &g, 82, &mem));
    TEST_ASSERT_TRUE(agc_fold(40, 80 + GAIN_LANE, 0, 0, 54, &mem));
    g = 82;
    TEST_ASSERT_EQUAL_UINT(0, agc_move(22, 54, 0, &g, 82, &mem));
    g = 82;
    TEST_ASSERT_EQUAL_UINT(1, agc_move(22, 54, 0, &g, 82, NULL));
}

/* Recorded walk, 5773 out of a shadow: coarse 82/24, fine 334/26, 334/43, then 332/50 folded
 * (lost), coarse 82/63 (fine target 32 then; with 26 the entry is at 77). A fine reading above its
 * band (35-42) where the coarse lane at the top reads 30 or more (4 over the coarse lane's
 * fine-lane entry, 26) goes back to the coarse lane at once, so the next burst of the rising level
 * is read on the lane that cannot fold (before: down the fine lane 2, the next burst folded). Where
 * the coarse lane would read under 26 the fine lane stays (a steady level there would come straight
 * back) */
/* Decode results of bursts of 300 us or less (a 64 us silence frame, which car 3 reports as failed;
 * a reply; a fragment of a shadowed burst) are not the bar's audio bursts the fold rule is about,
 * as for the AGC's step: such a failed burst neither folds a fine lane (by its reading, or by a
 * jump over the channel's previous burst), nor clears the fold memory on the coarse lane, nor
 * becomes the previous burst of the jump rule */
static void test_agc_done_short(void)
{
    unsigned prev = 0, pgl = 0, mem = 0;
    TEST_ASSERT_FALSE(
        agc_decoded(20, 80 + GAIN_LANE, 2000, false, &prev, &pgl, 54, &mem)); /* fine 20 at 80 */
    TEST_ASSERT_FALSE(
        agc_decoded(40, 80 + GAIN_LANE, 64, true, &prev, &pgl, 54, &mem)); /* over 34, short */
    TEST_ASSERT_FALSE(
        agc_decoded(33, 80 + GAIN_LANE, 64, true, &prev, &pgl, 54, &mem)); /* 4.3 dB jump, short */
    TEST_ASSERT_TRUE(prev == 20 && pgl == 80 + GAIN_LANE && !mem);
    TEST_ASSERT_TRUE(agc_decoded(33, 80 + GAIN_LANE, 2000, true, &prev, &pgl, 54,
                                 &mem)); /* an audio burst: a fold */
    TEST_ASSERT_EQUAL_UINT(FOLD_MEM, mem);
    TEST_ASSERT_FALSE(
        agc_decoded(22, 82, 200, true, &prev, &pgl, 54, &mem)); /* failed fragment, coarse: kept */
    TEST_ASSERT_TRUE(mem == FOLD_MEM && prev == 33);
    TEST_ASSERT_FALSE(agc_decoded(22, 82, 2000, true, &prev, &pgl, 54,
                                  &mem)); /* a failed audio burst there ends it */
    TEST_ASSERT_EQUAL_UINT(0, mem);
}

static void test_agc_lane_exit_rise(void)
{
    int g = 82;
    unsigned l = agc_move(24, 54, 0, &g, 82, NULL);
    TEST_ASSERT_EQUAL_UINT(1, l);
    TEST_ASSERT_EQUAL_INT(77, g);
    l = agc_move(26, 54, l, &g, 82, NULL);
    TEST_ASSERT_EQUAL_UINT(1, l);
    TEST_ASSERT_EQUAL_INT(77, g);
    l = agc_move(43, 54, l, &g, 82, NULL), g = g > 82 ? 82 : g;
    TEST_ASSERT_EQUAL_UINT(0, l);
    TEST_ASSERT_EQUAL_INT(82, g);
    unsigned n[2] = {0}, seed = 9;
    for (double a = 20; a < 80; a *= 1.01)
        for (int g0 = 74; g0 <= 82; g0 += 2) {
            int r = lane_rms(a, g0, 1), c = lane_rms(a, 82, 0);
            int ft = agc_t(1, 54);
            if (r <= ft + 8 || r > ft + 16 || (c >= ft && c < ft + 4)) continue;
            g = g0, l = agc_move(r, 54, 1, &g, 82, NULL), g = g > 82 ? 82 : g;
            snprintf(msg, sizeof(msg),
                     "fine reading %d at %d (coarse %d at the top): lane %u index %d", r, g0, c, l,
                     g);
            if (c < ft) { /* no change of lane, and none after on this level */
                TEST_ASSERT_EQUAL_UINT_MESSAGE(1, l, msg);
                unsigned flips = 0;
                for (int i = 0; i < 300; ++i) {
                    unsigned l1 = lane_burst(a, &g, l, &seed);
                    flips += l1 != l, l = l1;
                }
                TEST_ASSERT_EQUAL_UINT_MESSAGE(0, flips, msg);
                ++n[1];
                continue;
            }
            TEST_ASSERT_EQUAL_UINT_MESSAGE(0, l, msg);
            int r3 = lane_rms(a * 1.413, g,
                              l); /* the next burst 3 dB up: decodable (coarse 30-72), not folded */
            TEST_ASSERT_TRUE_MESSAGE(r3 >= 30 && r3 <= 72, msg);
            ++n[0];
        }
    TEST_ASSERT_GREATER_THAN_UINT(10, n[0]);
    TEST_ASSERT_GREATER_THAN_UINT(10, n[1]);
}

/* Recorded walk: 5829 under the shadow read 12-17 on the fine lane and climbed 2 a burst, then the
 * gate saw only 112-780 us bursts and the gain stood still. The step follows the error (2 to 6
 * indices) and on-grid bursts from 300 us drive it; off the grid (a reply, an image, another
 * sender) none does. From any coarse reading the step lands a constant level in or under the band
 * going up (never into clipping, decode fails from about 72) and in or over it going down (a
 * clipped reading is compressed, never an undershoot) */
static void test_agc_shadow(void)
{
    bool run = s_hop_run;
    uint32_t n10 = s_next10;
    s_hop_run = true, s_next10 = 0;
    int64_t t = 1000LL * SLOT10 / 10; /* a slot */
    TEST_ASSERT_TRUE(
        acq_agc_in(t + 50, 400)); /* header-only, or the first part of a fragmented burst */
    TEST_ASSERT_FALSE(acq_agc_in(t + 50, 144)); /* a fragment */
    TEST_ASSERT_FALSE(
        acq_agc_in(t + 500, 2000)); /* a strong burst 500 us off the slot: not the bar's */
    TEST_ASSERT_FALSE(acq_agc_in(t - 2260, 2000)); /* half a slot off: the partner's image */
    s_hop_run = run, s_next10 = n10;
    for (double a = 1; a < 2000; a *= 1.02)
        for (int g = 40; g <= 76; g += 6) {
            int r = lane_rms(a, g, 0), d = agc_step(r, 54), r1 = lane_rms(a, g + d, 0);
            snprintf(msg, sizeof(msg), "reading %d at %d: step %d, then %d", r, g, d, r1);
            if (r < 46) TEST_ASSERT_TRUE_MESSAGE(d >= 1 && r1 <= 62 && (r >= 38 || d >= 3), msg);
            if (r > 62) TEST_ASSERT_TRUE_MESSAGE(d <= -1 && r1 >= 46, msg);
        }
    /* a 15 dB shadow and back on the coarse lane at 66: in the band after at most 3 bursts each way
     * (by 2 a burst: 7) */
    double a = 54 * pow(10, (82 - 66) / 20.0) / 1.05;
    int g = 66;
    for (int k = 0; k < 2; ++k) {
        a = k ? a * pow(10, 15 / 20.0) : a / pow(10, 15 / 20.0);
        unsigned n = 0, seed = 11, l = 0;
        for (; n < 10 && !lane_in_band(a, g, 0); ++n) l = lane_burst(a, &g, l, &seed);
        snprintf(msg, sizeof(msg), "shadow %s: %u bursts out of the band, index %d",
                 k ? "ends" : "starts", n, g);
        TEST_ASSERT_EQUAL_UINT_MESSAGE(0, l, msg);
        TEST_ASSERT_LESS_OR_EQUAL_UINT_MESSAGE(3, n, msg);
    }
}

/* side retry: every 60 s while the side is not the wanted one (unknown or the other), at once when
 * audio comes after a check without it, never with chan any */
static void test_side_retry(void)
{
    TEST_ASSERT_TRUE(acq_side_due(1, 0, false, 60000000));
    TEST_ASSERT_TRUE(acq_side_due(1, 2, false, 61000000));
    TEST_ASSERT_TRUE(acq_side_due(2, 1, false, 60000000));
    TEST_ASSERT_FALSE(acq_side_due(1, 0, false, 59999999));
    TEST_ASSERT_TRUE(acq_side_due(2, 0, true, 1000000));
    TEST_ASSERT_FALSE(acq_side_due(1, 1, true, 600000000));
    TEST_ASSERT_FALSE(acq_side_due(0, 2, true, 600000000));
}

/* beacon images take no header-only bursts; the pair verdict per second */
static void test_pair_health(void)
{
    TEST_ASSERT_TRUE(acq_beacon(5847));
    TEST_ASSERT_TRUE(acq_beacon(5855));
    TEST_ASSERT_TRUE(acq_beacon(5857));
    TEST_ASSERT_TRUE(acq_beacon(5873));
    TEST_ASSERT_FALSE(acq_beacon(5773));
    TEST_ASSERT_FALSE(acq_beacon(5777));
    TEST_ASSERT_EQUAL_INT(1, acq_health((unsigned[]){110, 110}, (unsigned[]){110, 108}, 30));
    TEST_ASSERT_EQUAL_INT(0, acq_health((unsigned[]){110, 110}, (unsigned[]){110, 0},
                                        30)); /* header only: not stored */
    TEST_ASSERT_EQUAL_INT(0, acq_health((unsigned[]){110, 70}, (unsigned[]){110, 60},
                                        30)); /* partner below 60 %: not stored */
    TEST_ASSERT_EQUAL_INT(-1, acq_health((unsigned[]){110, 5}, (unsigned[]){110, 5},
                                         30)); /* a wrong partner seen on air */
    TEST_ASSERT_EQUAL_INT(-1, acq_health((unsigned[]){5, 110}, (unsigned[]){5, 110}, 30));
    TEST_ASSERT_EQUAL_INT(
        -1, acq_health((unsigned[]){110, 0}, (unsigned[]){110, 0}, 30)); /* partnerless */
    TEST_ASSERT_EQUAL_INT(0, acq_health((unsigned[]){10, 0}, (unsigned[]){0, 0},
                                        30)); /* nothing healthy: no repair */
    TEST_ASSERT_EQUAL_INT(0, acq_health((unsigned[]){0, 0}, (unsigned[]){0, 0}, 30));
    TEST_ASSERT_EQUAL_INT(
        1, acq_health((unsigned[]){110, 111}, (unsigned[]){0, 0}, 30)); /* silent, full rate */
    TEST_ASSERT_EQUAL_INT(
        0, acq_health((unsigned[]){110, 90}, (unsigned[]){0, 0}, 30)); /* silent, partner short */
    TEST_ASSERT_EQUAL_INT(
        0, acq_health((unsigned[]){110, 110}, (unsigned[]){30, 0}, 30)); /* audio on one only */
    TEST_ASSERT_EQUAL_INT(-1, acq_health((unsigned[]){50, 88}, (unsigned[]){50, 88},
                                         60)); /* suspect lock on an alias */
    TEST_ASSERT_EQUAL_INT(0, acq_health((unsigned[]){50, 88}, (unsigned[]){50, 88}, 30));
}

/* alias by phase error: 5797 (alias of 5805) at 72 hits/s q 13 deg against 5773 at 110 q 6 deg */
static void test_alias_by_q(void)
{
    TEST_ASSERT_NOT_EQUAL_INT(-1, acq_health((unsigned[]){72, 110}, (unsigned[]){72, 110},
                                             60)); /* the rate rule let it pass */
    TEST_ASSERT_EQUAL_INT(
        0, acq_alias_ch((unsigned[]){72, 110}, (unsigned[]){72 * 52, 110 * 25}, QT0));
    TEST_ASSERT_EQUAL_INT(
        1, acq_alias_ch((unsigned[]){110, 72}, (unsigned[]){110 * 25, 72 * 52}, QT0));
    TEST_ASSERT_EQUAL_INT(-1, acq_alias_ch((unsigned[]){110, 110}, (unsigned[]){110 * 28, 110 * 30},
                                           QT0)); /* both true */
    TEST_ASSERT_EQUAL_INT(-1, acq_alias_ch((unsigned[]){110, 110}, (unsigned[]){110 * 56, 110 * 54},
                                           QT0)); /* both clipped: the AGC */
    TEST_ASSERT_EQUAL_INT(-1, acq_alias_ch((unsigned[]){30, 20}, (unsigned[]){30 * 25, 20 * 60},
                                           QT0)); /* nothing healthy */
}

/* repairs over 10 min of a hopping pair, the lock loop's rule (BAD_S seconds in a row, acq_confirm
 * when the sweep finds the dropped channel again); partner per second: hits of 110, mean q (deg) */
static void test_repairs(void)
{
    struct {
        const char *name;
        int hit_lo, hit_hi;
        double q_lo, q_hi;
        bool sweep_finds_it;
        int want_lo, want_hi;
    } cs[] = {
        /* a weak true channel, normal phase error, 80-95 % of the bursts: never */
        {"weak, normal q", 88, 105, 5.0, 8.0, true, 0, 0},
        /* 5801 on the fine lane (REPAIR lines): 64-94 % hits, 12-15 deg every second; the sweep
         * found it every time: one search, then confirmed (before: one every 30 s, 2 a minute at
         * the cap) */
        {"5801 weak, fine lane", 70, 103, 12.1, 15.0, true, 1, 1},
        /* an alias (5797: 65 % hits, 13 deg): repaired; the sweep moves to its true channel */
        {"alias", 66, 78, 12.5, 14.0, false, 1, 20},
        /* a confirmed channel turning into an alias (the bar moved 8 MHz away): its q rises past
           the margin */
        {"alias after confirm", 66, 78, 18.0, 22.0, true, 2, 20},
    };
    for (unsigned c = 0; c < sizeof(cs) / sizeof(cs[0]); ++c) {
        unsigned seed = 7, bad = 0, n = 0, cq = Q_SUSPECT, cf = 0, conf = 0;
        int64_t rep[REP_MAX] = {0};
        for (int t = 1; t <= 600; ++t) {
            seed = seed * 1103515245 + 12345;
            unsigned h1 = cs[c].hit_lo + (seed >> 16) % (cs[c].hit_hi - cs[c].hit_lo + 1);
            double q1 = cs[c].q_lo + (seed >> 8 & 255) / 255.0 * (cs[c].q_hi - cs[c].q_lo);
            if (c == 3 && !conf) q1 = 13.0; /* first confirmed at 13 deg, then the alias */
            unsigned hit[2] = {110, h1}, aud[2] = {110, h1},
                     qs[2] = {110 * 22, (unsigned)(h1 * q1 * 4)};
            unsigned qt[2] = {Q_SUSPECT, cf ? cq : Q_SUSPECT};
            bool sus;
            int h, al = acq_second(hit, aud, qs, qt, true, &h, &sus);
            TEST_ASSERT_NOT_EQUAL_INT_MESSAGE(
                0, al, cs[c].name); /* the healthy lock channel is never the alias */
            bad = h < 0 || al >= 0 ? bad + 1 : 0;
            if (bad < BAD_S) continue;
            bad = 0;
            if (!acq_repair_ok(rep, t * 1000000LL)) continue;
            ++n;
            if (cs[c].sweep_finds_it) cq = acq_confirm(qs[1] / hit[1], cf ? cq : 0), cf = 1, ++conf;
        }
        printf("pair health %-22s repairs in 600 s: %u\n", cs[c].name, n);
        TEST_ASSERT_GREATER_OR_EQUAL_UINT_MESSAGE(cs[c].want_lo, n, cs[c].name);
        TEST_ASSERT_LESS_OR_EQUAL_UINT_MESSAGE(cs[c].want_hi, n, cs[c].name);
    }
    TEST_ASSERT_EQUAL_UINT(Q_SUSPECT, acq_confirm(30, 0));
    TEST_ASSERT_EQUAL_UINT(68, acq_confirm(52, 0));
    TEST_ASSERT_EQUAL_UINT(80, acq_confirm(50, 80));
}

/* partner timing: a bar 70 ppm slow, partner bursts one frame off, 1 s after the reference. The
 * nominal period misses them (70 us), the period measured from bursts 200 ms apart (1 us
 * timestamps) keeps them within 10 us; the other group 100 us later stays out */
static void test_partner_timing(void)
{
    int64_t per = PER100 + PER100 * 70 / 1000000, dt = 22 * per / 100 + 1, half = per / 200;
    int64_t m = acq_period(dt), t = 110 * per / 100 + half;
    TEST_ASSERT_LESS_THAN_INT64(10, llabs(m - per) * 1000000 / per);
    TEST_ASSERT_FALSE(acq_one_off(t, PER100));
    TEST_ASSERT_TRUE(acq_one_off(t, m));
    TEST_ASSERT_TRUE(acq_one_off(t + 40, m));
    TEST_ASSERT_FALSE(acq_one_off(t + 100, m));
    TEST_ASSERT_FALSE(acq_one_off(t - half, m));
    TEST_ASSERT_EQUAL_INT64(PER100, acq_period(dt + per / 200)); /* half a period off: nominal */
    TEST_ASSERT_EQUAL_INT64(PER100, acq_period(0));
}

/* group order: the other group 55 us (5-60 us in one recording), 80 us or 660 us (two others) after
 * ours, about 1 s on, either sign of dt, at the measured period of a bar 70 ppm slow; our own grid
 * and half a frame give no order. Learning names the side that leads, and from the other group the
 * same lead names the other side */
static void test_group_order(void)
{
    int64_t per = PER100 + PER100 * 70 / 1000000, fr = per / 2;
    for (int k = -221; k <= 221; k += 17)
        for (int j = 0, o; j < 3 && (o = (int[]){55, 80, 660}[j], 1); ++j)
            for (unsigned side = 1; side <= 2; ++side) {
                int64_t dt = k * fr / 100 + o;
                unsigned lead = acq_side(dt, per, side);
                snprintf(msg, sizeof(msg), "k %d, group %d us after, side %u", k, o, side);
                TEST_ASSERT_EQUAL_UINT_MESSAGE(side, lead, msg); /* we lead: lead is our side */
                TEST_ASSERT_EQUAL_INT_MESSAGE(side, acq_side(dt, per, lead), msg);
                TEST_ASSERT_EQUAL_INT_MESSAGE(3 - side, acq_side(k * fr / 100 - o, per, lead),
                                              msg); /* seen from behind: the other side */
                TEST_ASSERT_EQUAL_INT_MESSAGE(side, acq_side(k * fr / 100 - o, per, 3 - side),
                                              msg); /* learnt there: we lead */
                TEST_ASSERT_EQUAL_INT_MESSAGE(0, acq_side(k * fr / 100 + 20, per, 1),
                                              msg); /* own grid */
                TEST_ASSERT_EQUAL_INT_MESSAGE(0, acq_side(k * fr / 100 - 20, per, 1), msg);
                TEST_ASSERT_EQUAL_INT_MESSAGE(0, acq_side(k * fr / 100 + fr / 200 - 100, per, 1),
                                              msg);
                TEST_ASSERT_EQUAL_INT_MESSAGE(0, acq_side(k * fr / 100 + fr / 200 + 100, per, 1),
                                              msg);
            }
}

/* repair cap: two a minute, the third held until the oldest is a minute old */
static void test_repair_cap(void)
{
    int64_t rep[REP_MAX] = {0};
    TEST_ASSERT_TRUE(acq_repair_ok(rep, 10000000));
    TEST_ASSERT_TRUE(acq_repair_ok(rep, 20000000));
    TEST_ASSERT_FALSE(acq_repair_ok(rep, 69999999));
    TEST_ASSERT_TRUE(acq_repair_ok(rep, 70000000));
    TEST_ASSERT_FALSE(acq_repair_ok(rep, 75000000));
    TEST_ASSERT_TRUE(acq_repair_ok(rep, 80000000));
    TEST_ASSERT_EQUAL_INT64(70000000, rep[0]);
    TEST_ASSERT_EQUAL_INT64(80000000, rep[1]);
    TEST_ASSERT_FALSE(acq_repair_ok(rep, 129999999));
    TEST_ASSERT_TRUE(acq_repair_ok(rep, 130000000));
}

/* the side rules: group bits and their votes */
static void test_group_bits(void)
{
    /* group bits (lower header byte 4 mask 0x0c): b8/b9/b4/b5 left, bc/bd right, ba/be with count
     * bit 4 (N = 16); gate on bytes 0, 3, 4 */
    static const uint8_t b4[] = {0xb8, 0xb9, 0xb4, 0xb5, 0xbc, 0xbd, 0xb0, 0xbe, 0xa8, 0xf8, 0xba};
    static const int side[] = {1, 1, 1, 1, 2, 2, 0, 2, 0, 0, 1};
    for (unsigned i = 0; i < 11; ++i)
        TEST_ASSERT_EQUAL_INT(side[i], acq_hdr_side(0x000203d900ull | b4[i]));
    TEST_ASSERT_EQUAL_INT(0, acq_hdr_side(0x010203d9bcull)); /* byte 0 */
    TEST_ASSERT_EQUAL_INT(0, acq_hdr_side(0x000203d8bcull)); /* byte 3 */
    unsigned st = 0;
    const int v1[] = {1, 1, 2, 0, 1, 1, 1, 1},
              v2[] = {1, 2, 2, 2, 2, 1, 1}; /* a lone wrong vote starts again */
    for (unsigned i = 0; i < 8; ++i) TEST_ASSERT_EQUAL_UINT(i < 7 ? 0 : 1, acq_vote(&st, v1[i]));
    TEST_ASSERT_EQUAL_UINT(1, acq_vote(&st, 2)); /* decided: kept */
    st = 0;
    for (unsigned i = 0; i < 7; ++i) TEST_ASSERT_EQUAL_UINT(i < 4 ? 0 : 2, acq_vote(&st, v2[i]));
}

/* Channel walks over the grid GRID0..LAST (5727-5875), end points included */
#define LAST (GRID0 + 2 * (GRID_N - 1))

/* Regression: the partner sweep used its last channel (5849) as the end marker and never dwelt on
 * it. Partner sweep: the bar's partner on each end of the grid and a mid channel is found, every
 * channel but the lock channel and the beacons and their images is dwelt on for at least 10 ms */
static void test_walk_partner_sweep(void)
{
    const unsigned a = 5773;
    for (unsigned j = 0; j < 4; ++j) {
        unsigned p = (unsigned[]){5729, 5777, 5849, LAST}[j];
        int64_t ta = 0;
        ev_t e;
        sim_reset(a, p);
        unsigned got = partner(0, a, &ta, &e, false);
        snprintf(msg, sizeof(msg), "partner sweep: partner on %u not found", p);
        TEST_ASSERT_EQUAL_UINT_MESSAGE(p, got, msg);
        for (unsigned m = GRID0 + 2; m <= LAST; m += 2) {
            int64_t d = dwell(m); /* a: the period measurement before the sweep */
            if (m != a && (acq_beacon(m) != (d == 0) || (d && d < 10000))) {
                snprintf(msg, sizeof(msg), "partner sweep: %u dwelt %lld us", m, (long long)d);
                TEST_FAIL_MESSAGE(msg);
            }
        }
        if (dwell(GRID0))
            TEST_FAIL_MESSAGE("partner sweep now covers GRID0: drop the known failure below");
    }
    TEST_MESSAGE(
        "KNOWN FAILURE partner sweep: GRID0 (5727) is never dwelt on (sweep from 5729, scan covers 5727)");
}

static bool q52_hook(unsigned g, int64_t f, int64_t *s, ev_t *e)
{ return e->q = f & 1 ? 52 : e->q, true; }
/* The partner's 8 MS/s image at a higher level than its true channel (5777 over 5785, from 5789):
 * the image's dwell also holds another channel's bursts 4 MHz off (on the band edge, they raise the
 * peak without decoding), so its peak reads 60 against the true channel's 20, and twice the level
 * no longer tells them apart. Both decode one frame off 5789; the image at q 14 deg, the true
 * channel at 5: the one under Q_SUSPECT 8 MHz from one above it is the true channel. Measured: the
 * sweep took 5777 (q 55, pk 209) and, after its alias repair, again (q 62, pk 182); the pair played
 * an hour at 45-95 % of the partner's bursts until 5785 was found */
static void test_walk_partner_image(void)
{
    int64_t ta = 0;
    ev_t e;
    sim_reset(5789, 5785);
    sim_alias = true, alias_pk = 960;
    unsigned got = partner(s_gen, 5789, &ta, &e, false);
    snprintf(msg, sizeof(msg),
             "partner sweep with the image 13 dB weaker but louder: took %u, expected 5785", got);
    TEST_ASSERT_EQUAL_UINT_MESSAGE(5785, got, msg);
    /* a weak true partner (13 deg, above Q_SUSPECT) against its image (14 deg): no decision by q,
     * the level decides */
    sim_reset(5809, 5801);
    sim_alias = true, sim_hook = q52_hook;
    got = partner(s_gen, 5809, &ta, &e, false);
    snprintf(msg, sizeof(msg),
             "weak true partner at 13 deg and its image at 14 deg: took %u, expected 5801", got);
    TEST_ASSERT_EQUAL_UINT_MESSAGE(5801, got, msg);
}

/* stored partner on either end of the grid: checked first, found without a sweep */
static void test_walk_stored_partner(void)
{
    const unsigned a = 5773;
    for (unsigned j = 0; j < 2; ++j) {
        unsigned p = j ? LAST : GRID0;
        int64_t ta = 0;
        ev_t e;
        sim_reset(a, p);
        s_st.mhz[0] = a, s_st.mhz[1] = p;
        unsigned got = partner(0, a, &ta, &e, false);
        snprintf(msg, sizeof(msg), "stored partner %u", p);
        TEST_ASSERT_EQUAL_UINT_MESSAGE(p, got, msg);
        TEST_ASSERT_EQUAL_UINT_MESSAGE(2, ntune, msg); /* a, the stored partner */
    }
}

/* scan: every grid channel, end points included, for at least DWELL_MS; with e it stops on the
 * bar's channel */
static void test_walk_scan(void)
{
    sim_reset(0, 0);
    scan(0, NULL);
    for (unsigned m = GRID0; m <= LAST; m += 2)
        TEST_ASSERT_GREATER_OR_EQUAL_INT64(DWELL_MS * 1000, dwell(m));
    TEST_ASSERT_EQUAL_INT64(0, dwell(GRID0 - 2));
    TEST_ASSERT_EQUAL_INT64(0, dwell(LAST + 2));
    for (unsigned j = 0; j < 2; ++j) {
        ev_t e;
        sim_reset(j ? LAST : GRID0, 0);
        TEST_ASSERT_TRUE(scan(0, &e));
        TEST_ASSERT_EQUAL_UINT(j ? LAST : GRID0, e.mhz);
    }
}

/* alias check on each end: the lock channel and its +-4/+-8 MHz neighbours inside the grid only */
static void test_walk_alias_check(void)
{
    for (unsigned j = 0; j < 2; ++j) {
        unsigned m = j ? LAST : GRID0;
        ev_t e = {.t_us = T0};
        sim_reset(m, 0);
        TEST_ASSERT_EQUAL_UINT(m, dealias(0, m, &e, false));
        for (int d = -8; d <= 8; d += 4) {
            bool in = m + d >= GRID0 && m + d <= LAST;
            snprintf(msg, sizeof(msg), "lock %u, neighbour %+d MHz", m, d);
            TEST_ASSERT_EQUAL_INT_MESSAGE(!in, !dwell(m + d), msg);
        }
    }
}

/* The bar's header-only bursts in the frames between on 5773 (hop off: 110.6/s, `offgrid`), if they
 * carry its header constants, pass accept() once the offset is known. The partner search takes the
 * period and its reference only from bursts with audio (or 8 segments), so the bursts between
 * neither move the partner's slots onto a's own frames nor spoil the period (regression: *ta from
 * any accepted burst found 5849 in 13 of 20). 20 searches from 5773 at different times, the bar 70
 * ppm slow: 5849 found each time, the period measured within 10 ppm */
static void test_walk_partner_between(void)
{
    unsigned found = 0;
    for (unsigned i = 0; i < 20; ++i) {
        int64_t ta = 0;
        ev_t e;
        sim_reset(5773, 5849);
        sim_between = true, sim_ppm = -70, s_st.off_hz = 0, s_per = PER100,
        vTaskDelay(1 + hash(i) % 9);
        found += partner(0, 5773, &ta, &e, false) == 5849;
        snprintf(msg, sizeof(msg), "search %u: period %lld, expected %lld (10 ppm)", i,
                 (long long)s_per, (long long)sim_per());
        TEST_ASSERT_TRUE_MESSAGE(llabs(s_per - sim_per()) * 100000 < sim_per(), msg);
    }
    printf("partner search with the bar's bursts between on 5773: 5849 found %u of 20\n", found);
    TEST_ASSERT_EQUAL_UINT(20, found);
}

/* ---- Hopping and the slot grid (hop_cb on the simulated esp_timer, hop_track, acq_on_grid) ----
 */

static int64_t frame_at(int64_t t)
{ return (t - T0) * 100 * 2 / sim_per(); } /* the bar's frame at t */

/* the lock loop's play phase on a hopping pair a, b for us: a burst on a, hop_start from it, then
 * every accepted burst tracked; got: accepted bursts per channel. sent and heard count from the
 * first hop (the slots before it pass) */
static void hop_play(unsigned a, unsigned b, int64_t us, unsigned got[2])
{
    ev_t e;
    tune_to(a);
    TEST_ASSERT_TRUE_MESSAGE(wait_ev(s_gen, LOST_MS, &e, a, 0), "hop: no burst on A to start from");
    hop_start(a, b, e.t_us);
    sim_run(hop_at - 100), npend = 0;
    memset(sent, 0, sizeof(sent)), memset(heard, 0, sizeof(heard)), nerr = 0, got[0] = got[1] = 0;
    for (int64_t end = now_us + us; now_us < end;)
        if (wait_ev(s_gen, (end - now_us) / 1000 + 1, &e, 0, 0)) hop_track(&e), ++got[e.mhz == b];
    hop_stop();
}

/* largest |slot error| (us) of the heard bursts i0..i1 */
static int err_max(unsigned i0, unsigned i1)
{
    int m = 0;
    for (unsigned i = i0; i < i1 && i < nerr; ++i) m = abs(errs[i]) > m ? abs(errs[i]) : m;
    return m;
}

/* every burst sent on the pair was heard (the LO sat on its channel from lead before its start to
 * its end), accepted and counted on its own channel; the slots within tol us of the heard bursts
 * i0..i1 */
static void hop_expect(const char *what, const unsigned got[2], unsigned lost, int tol, unsigned i0,
                       unsigned i1)
{
    snprintf(msg, sizeof(msg), "%s: bursts heard of the %u sent (expected all but %u)", what,
             sent[0] + sent[1], lost);
    TEST_ASSERT_EQUAL_UINT_MESSAGE(sent[0] + sent[1] - lost, heard[0] + heard[1], msg);
    for (unsigned k = 0; k < 2; ++k) {
        snprintf(msg, sizeof(msg), "%s: hits on %u MHz %u, accepted there %u", what, bar[k],
                 s_hit[k], got[k]);
        TEST_ASSERT_EQUAL_UINT_MESSAGE(got[k], s_hit[k], msg);
    }
    snprintf(msg, sizeof(msg), "%s: hits %u + %u still queued, heard %u, %u of them off the grid",
             what, got[0] + got[1], npend, heard[0] + heard[1], gate[B_BAR][0]);
    TEST_ASSERT_EQUAL_UINT_MESSAGE(heard[0] + heard[1] - gate[B_BAR][0], got[0] + got[1] + npend,
                                   msg);
    snprintf(msg, sizeof(msg),
             "%s: slot error up to %d us (lead %u us before each burst, within %d)", what,
             err_max(i0, i1), s_hl, tol);
    TEST_ASSERT_LESS_OR_EQUAL_INT_MESSAGE(tol, err_max(i0, i1), msg);
}

/* 20 s on 5773/5849, the bar 50 ppm fast, foreign bursts on the air: the LO moves 600 us before
 * each burst and stays through its end, every burst lands as a hit on its channel (110.6/s each);
 * foreign bursts more than 300 us off the slots are not dumped, those within are (the gate cannot
 * tell them). Speaker replies are not heard while hopping (the LO arrives 140 us after the rear
 * speaker's, docs/PROTOCOL.md) */
static void test_hop_slots(void)
{
    unsigned got[2];
    sim_reset(5773, 5849);
    sim_ppm = 50, sim_foreign = true;
    hop_play(5773, 5849, 20000000, got);
    hop_expect("hop 50 ppm", got, 0, 3, 20, nerr);
    for (unsigned k = 0; k < 2; ++k) {
        snprintf(msg, sizeof(msg), "hits on %u MHz in 20 s: %u, expected 110.6/s", bar[k], got[k]);
        TEST_ASSERT_TRUE_MESSAGE(got[k] >= 2210 && got[k] <= 2213, msg);
    }
    snprintf(msg, sizeof(msg), "foreign bursts judged against the 300 us window wrongly: %u of %u",
             foreign_bad, gate[B_FOREIGN][0] + gate[B_FOREIGN][1]);
    TEST_ASSERT_EQUAL_UINT_MESSAGE(0, foreign_bad, msg);
    TEST_ASSERT_GREATER_THAN_UINT_MESSAGE(1000, gate[B_FOREIGN][0],
                                          "foreign bursts heard off the slots");
}

/* both carriers demodulated (car 3): every burst queues two events, one per carrier, 3 us apart;
 * one hit per burst (it counted two, and `# HOP` miss went negative) */
static void test_hop_both_carriers(void)
{
    unsigned got[2];
    sim_reset(5773, 5849);
    sim_dup = true;
    hop_play(5773, 5849, 5000000, got);
    for (unsigned k = 0; k < 2; ++k) {
        snprintf(msg, sizeof(msg), "both carriers: hits on %u MHz in 5 s: %lu, expected 110.6/s",
                 bar[k], (unsigned long)s_hit[k]);
        TEST_ASSERT_TRUE_MESSAGE(s_hit[k] >= 551 && s_hit[k] <= 554, msg);
    }
    snprintf(msg, sizeof(msg), "both carriers: hops %lu, hits %lu", (unsigned long)s_hops,
             (unsigned long)(s_hit[0] + s_hit[1]));
    TEST_ASSERT_TRUE_MESSAGE(s_hops >= s_hit[0] + s_hit[1] && s_hops - s_hit[0] - s_hit[1] <= 2,
                             msg);
}

/* single bursts off their slot (from frame 3000 of the run, 13.6 s in): 80 us early and 250 us late
 * are hits and pull the grid by a quarter, 350 us late is not dumped (gate) and a 350 us offset is
 * not tracked (hop_track); 150 us early is lost: the LO moves 600 us before the slot and the PLL
 * needs 500, so the window opens only 100 us early */
static int64_t win_f;
static unsigned win_i[2]; /* errs index at the window, 40 frames after it */
static bool win_hook(unsigned g, int64_t f, int64_t *s, ev_t *e)
{
    static const int sh[] = {-80, 0, 250, 0, 0, 350, 0, -150};
    if (f >= win_f && f < win_f + 8) *s += sh[f - win_f];
    if ((f == win_f || f == win_f + 48) && !win_i[f > win_f])
        win_i[f > win_f] = nerr; /* before its burst */
    return true;
}

static void test_hop_window(void)
{
    unsigned got[2];
    sim_reset(5773, 5849);
    sim_hook = win_hook, win_f = frame_at(now_us) + 3000, win_i[0] = win_i[1] = 0;
    hop_play(5773, 5849, 20000000, got);
    snprintf(msg, sizeof(msg), "bar bursts not dumped (off the grid): %u, expected 1 (350 us late)",
             gate[B_BAR][0]);
    TEST_ASSERT_EQUAL_UINT_MESSAGE(1, gate[B_BAR][0], msg);
    /* 150 us early: heard (the LO moves 1350 us ahead on a pair 76 MHz apart; at 600 us it was not)
     */
    hop_expect("hop, before the bursts off their slots", got, 0, 3, 20, win_i[0]);
    hop_expect("hop, from 40 frames after them", got, 0, 3, win_i[1], nerr);
    unsigned h = s_hit[0] + s_hit[1];
    int32_t c = s_corr10;
    int64_t n10 = now_us * 10, t10 = n10 + (int32_t)(s_next10 + s_corr10 + 3500 -
                                                     (uint32_t)n10); /* 350 us after a slot */
    ev_t e = {.t_us = t10 / 10, .mhz = 5773, .audio = true};
    int64_t d = 350;
    hop_track(&e);
    snprintf(msg, sizeof(msg), "a burst %lld us off the slot grid was tracked", (long long)d);
    TEST_ASSERT_TRUE_MESSAGE(s_hit[0] + s_hit[1] == h && s_corr10 == c, msg);
    e.t_us -= 100; /* 250 us off: tracked by a quarter */
    hop_track(&e);
    TEST_ASSERT_EQUAL_UINT_MESSAGE(h + 1, s_hit[0] + s_hit[1],
                                   "a burst 250 us after its slot: not a hit");
    TEST_ASSERT_INT_WITHIN_MESSAGE(5, c + 625, s_corr10,
                                   "a burst 250 us after its slot: grid not pulled by 62.5 us");
}

/* `hop lead` while hopping: the hop after the change is armed at the new lead, the 600 us of a pair
 * more than 16 MHz apart kept (it took effect only at the next hop_start) */
static void test_hop_lead(void)
{
    ev_t e;
    sim_reset(5773, 5849);
    tune_to(5773);
    TEST_ASSERT_TRUE_MESSAGE(wait_ev(s_gen, LOST_MS, &e, 5773, 0),
                             "hop lead: no burst on A to start from");
    hop_start(5773, 5849, e.t_us);
    TEST_ASSERT_EQUAL_UINT_MESSAGE(1350, s_hl,
                                   "hop lead: default 750 us plus 600 on a pair 76 MHz apart");
    acq_command("hop lead 900");
    sim_run(hop_at); /* the hop armed before the change; it arms the next */
    snprintf(msg, sizeof(msg), "hop lead 900: next hop %ld (0.1 us) off 1500 us before its slot",
             (long)(int32_t)((uint32_t)(hop_at * 10) - (s_next10 - 15000)));
    TEST_ASSERT_INT_WITHIN_MESSAGE(10, 0, (int32_t)((uint32_t)(hop_at * 10) - (s_next10 - 15000)),
                                   msg);
    acq_command("hop lead 750"), hop_stop();
}

/* lost bursts at 70 ppm (the slot grid 4520.0 us against the bar's 4520.27): one burst, then 48
 * frames (217 ms, under LOST_MS) from frame 2000 of the run on. The hops go on (free-running, the
 * channels alternating), the first burst after the gap lands inside the window and the grid
 * re-anchors on it */
static int64_t gap_f;
static unsigned gap_i; /* errs index of the first burst after the gap */
static bool gap_hook(unsigned g, int64_t f, int64_t *s, ev_t *e)
{
    if (f == gap_f + 48 && !gap_i) gap_i = nerr;
    return f != gap_f - 100 && (f < gap_f || f >= gap_f + 48);
}

static void test_hop_free_run(void)
{
    unsigned got[2];
    sim_reset(5809, 5801);
    sim_ppm = 70, sim_hook = gap_hook, gap_f = frame_at(now_us) + 2000, gap_i = 0;
    hop_play(5809, 5801, 15000000, got);
    hop_expect("hop 70 ppm, 1 + 48 bursts lost", got, 0, 3, 20, gap_i);
    snprintf(msg, sizeof(msg), "hops %u in 15 s, expected one per frame (3318) through the gap",
             s_hops);
    TEST_ASSERT_UINT_WITHIN_MESSAGE(2, 3318, s_hops, msg);
    snprintf(
        msg, sizeof(msg),
        "first burst after 48 frames lost: %d us off its slot, expected the drift 48 x 0.27 us",
        errs[gap_i]);
    TEST_ASSERT_INT_WITHIN_MESSAGE(4, 13, errs[gap_i], msg);
    hop_expect("hop 70 ppm, 10 bursts after the gap", got, 0, 3, gap_i + 10, nerr);
}

/* 10 min at each of +-30 and +-70 ppm (the bar's clock against the receiver's): the grid never
 * leaves 3 us of the bursts, every burst is heard; the slot time wraps (0.1 us in 32 bits) every
 * 429.5 s */
static void test_hop_drift_10min(void)
{
    for (int i = 0; i < 4; ++i) {
        unsigned got[2];
        sim_reset(5773, 5849);
        sim_ppm = (int[]){70, -70, 30, -30}[i];
        hop_play(5773, 5849, 600000000, got);
        char what[40];
        snprintf(what, sizeof(what), "hop 10 min at %+d ppm", sim_ppm);
        hop_expect(what, got, 0, 3, 20, nerr);
        unsigned n = 600000000LL * 200 / sim_per(); /* frames */
        snprintf(msg, sizeof(msg), "%s: hits %u, expected one per frame (%u)", what,
                 got[0] + got[1], n);
        TEST_ASSERT_UINT_WITHIN_MESSAGE(2, n, got[0] + got[1], msg);
    }
}

/* the lock loop (lock_loop, as `lock`) on the simulated air from a cold start: nothing stored but
 * the bar's header constants (the sim's events carry it), hopping on; lines logged */
static void loop_reset(unsigned a, unsigned p)
{
    sim_reset(a, p);
    s_st.have = 3, s_side = s_learn = s_chan = 0, s_gs[0] = s_gs[1] = 0, s_other = false,
    s_per = PER100;
    s_hop_on = sim_log = true, s_pend_on = s_unread = false, s_req = 2, mute_first = mute_last = 0,
    nvs_n = flash_n = flash_play = flash_req = 0, flash_t = last_aud_us = pair_t = 0;
    acq_alias_n = acq_repair_n = acq_save_n = 0;
}

static int64_t stop_t; /* the last run's end (its request) */
static void loop_run(int64_t us)
{
    stop_t = stop_at = now_us + us, sim_req = false, lock_loop(s_gen), sim_log = false,
    stop_at = INT64_MAX;
}

/* One channel without hopping (`hop off`, on 5773): the gate dumps the channel's own bursts every
 * other frame and rejects the bar's header-only bursts in the frames between (110.6/s, `offgrid`),
 * the speaker replies and foreign bursts more than 300 us off its grid; the bar 70 ppm fast, so the
 * grid follows its audio bursts. On air: 111 frames put per second, 221.2 played (the I2S runs at
 * the air rate): the half the partner carries is concealed, by design */
static unsigned snap_put, snap_gate[5][2];
static void snap(void) { snap_put = put, memcpy(snap_gate, gate, sizeof(gate)); }
static void between_on(void)
{ sim_between = true, sim_at = now_us + 7000000, sim_at_fn = snap; } /* 10 s: snapshot */

static void test_solo_grid(void)
{
    loop_reset(5773, 5849);
    s_hop_on = false, sim_ppm = 70, sim_replies = sim_foreign = true;
    sim_at = now_us + 3000000,
    sim_at_fn = between_on; /* after the pair: see test_walk_partner_between */
    int64_t t0 = now_us;
    loop_run(30000000);
    int64_t pair = line_at("# PAIR 5773.35 5849.35", t0);
    snprintf(msg, sizeof(msg), "PAIR 5773/5849 at %lld us, expected within 3 s",
             (long long)(pair - t0));
    TEST_ASSERT_TRUE_MESSAGE(pair > 0 && pair - t0 < 3000000, msg);
    TEST_ASSERT_EQUAL_INT64_MESSAGE(-1, line_at("# LOST", t0), "one channel: LOST");
    double n = put - snap_put, off = gate[B_BETWEEN][0] - snap_gate[B_BETWEEN][0];
    snprintf(msg, sizeof(msg),
             "frames put %.1f/s, expected 110.6 (played 221.2/s: %.1f/s concealed)", n / 20,
             221.2 - n / 20);
    TEST_ASSERT_DOUBLE_WITHIN_MESSAGE(0.3, 110.6, n / 20, msg);
    snprintf(
        msg, sizeof(msg),
        "header-only bursts in the frames between: %.1f/s off the grid, %u dumped; expected 110.6/s, 0",
        off / 20, gate[B_BETWEEN][1] - snap_gate[B_BETWEEN][1]);
    TEST_ASSERT_DOUBLE_WITHIN_MESSAGE(0.3, 110.6, off / 20, msg);
    TEST_ASSERT_EQUAL_UINT_MESSAGE(0, gate[B_BETWEEN][1] - snap_gate[B_BETWEEN][1], msg);
    snprintf(msg, sizeof(msg), "speaker replies dumped %u of %u",
             gate[B_REPLY][1] - snap_gate[B_REPLY][1],
             gate[B_REPLY][0] + gate[B_REPLY][1] - snap_gate[B_REPLY][0] - snap_gate[B_REPLY][1]);
    TEST_ASSERT_EQUAL_UINT_MESSAGE(0, gate[B_REPLY][1] - snap_gate[B_REPLY][1], msg);
    TEST_ASSERT_GREATER_THAN_UINT_MESSAGE(4000, gate[B_REPLY][0] - snap_gate[B_REPLY][0],
                                          "speaker replies heard");
    snprintf(msg, sizeof(msg), "foreign bursts judged against the 300 us window wrongly: %u",
             foreign_bad);
    TEST_ASSERT_EQUAL_UINT_MESSAGE(0, foreign_bad, msg);
}

/* The solo grid re-anchors: 10 s in the bar pauses for 1 s (header-only bursts on its grid; the
 * loop keeps them) and resumes 1000 us later in the frame. 0.5 s into the pause the grid opens (the
 * bursts between are dumped), the first audio burst after the resume anchors it again, and from
 * then the own bursts are dumped and the ones between not */
static int64_t pause_f;
static bool pause_hook(unsigned g, int64_t f, int64_t *s, ev_t *e)
{
    if (f >= pause_f && f < pause_f + 221) e->audio = false;
    if (f >= pause_f + 221) *s += 1000;
    return true;
}

static unsigned
    pause_dumped; /* bursts between dumped from 0.1 s into the pause to 0.3 s after the resume */
static void pause_b(void) { pause_dumped = gate[B_BETWEEN][1] - snap_gate[B_BETWEEN][1], snap(); }
static void pause_a(void) { snap(), sim_at = now_us + 1200000, sim_at_fn = pause_b; }
static int64_t pause_t;
static void pause_between(void)
{ sim_between = true, sim_at = pause_t + 100000, sim_at_fn = pause_a; }

static void test_solo_reanchor(void)
{
    loop_reset(5773, 5849);
    s_hop_on = false, sim_ppm = 30;
    int64_t t0 = now_us, tp = T0 + (pause_f = frame_at(now_us + 10000000)) * sim_per() / 200;
    sim_hook = pause_hook, sim_at = now_us + 3000000, sim_at_fn = pause_between, pause_t = tp;
    loop_run(tp + 1800000 - now_us); /* to the resume (tp + 1.0 s) + 0.8 s */
    TEST_ASSERT_EQUAL_INT64_MESSAGE(-1, line_at("# LOST", t0),
                                    "pause and resume 1000 us later: LOST");
    snprintf(
        msg, sizeof(msg),
        "bursts between dumped from 0.1 s into the pause to 0.3 s after the resume: %u, expected"
        " those from 0.5 s on (grid open), 44-90",
        pause_dumped);
    TEST_ASSERT_TRUE_MESSAGE(pause_dumped >= 44 && pause_dumped <= 90, msg);
    snprintf(
        msg, sizeof(msg),
        "from 0.3 s after the resume (1000 us later in the frame), 0.5 s: %u frames put, expected 55",
        put - snap_put);
    TEST_ASSERT_UINT_WITHIN_MESSAGE(1, 55, put - snap_put, msg);
    snprintf(
        msg, sizeof(msg),
        "from 0.3 s after the resume, 0.5 s: bursts between %u dumped, %u off the grid; expected 0, 55",
        gate[B_BETWEEN][1] - snap_gate[B_BETWEEN][1], gate[B_BETWEEN][0] - snap_gate[B_BETWEEN][0]);
    TEST_ASSERT_EQUAL_UINT_MESSAGE(0, gate[B_BETWEEN][1] - snap_gate[B_BETWEEN][1], msg);
    TEST_ASSERT_UINT_WITHIN_MESSAGE(1, 55, gate[B_BETWEEN][0] - snap_gate[B_BETWEEN][0], msg);
}

/* ---- The lock loop: LOST and relock, REPAIR and its cap, the side check, the deferred NVS store
 * ---- */

static unsigned line_n(const char *p, int64_t from, int64_t to)
{
    unsigned n = 0;
    for (unsigned i = 0; i < nlines; ++i)
        n += lines[i].t >= from && lines[i].t < to && !strncmp(lines[i].s, p, strlen(p));
    return n;
}
/* not held, and not the retry of a sweep that found no partner (why=nopartner: one burst per
 * channel decides, so a partner that drops bursts is missed now and then; its retry runs on its own
 * rule, not the cap) */
static unsigned repairs(void)
{
    unsigned n = 0;
    for (unsigned i = 0; i < nlines; ++i)
        n += !strncmp(lines[i].s, "# REPAIR ", 9) && strncmp(lines[i].s, "# REPAIR held", 13) &&
             !strstr(lines[i].s, "why=nopartner");
    return n;
}

/* The air of a scenario, times from the first # PAIR line (us; nothing before it): the partner (odd
 * frames) keeps keep_n of every keep_m bursts in [fade0, fade1) while hopping (the sweeps, one
 * partner slot per channel, see all: the fade rules under test are the hop's, and a sweep's hit or
 * miss of a sparse partner hung on the frame timing); nothing is sent in [gone0, gone1); header
 * only (a pause) in [pause0, pause1); from move on the bar sends on moved[k] instead of bar[k] (a
 * re-plan; 0 unchanged); weak: the partner's bursts at 12-15 deg, 80 % of them received (5801) */
static struct {
    int64_t fade0, fade1, gone0, gone1, pause0, pause1, move;
    unsigned keep_n, keep_m, moved[2];
    bool weak;
} sc;
static bool sc_hook(unsigned g, int64_t f, int64_t *s, ev_t *e)
{
    int64_t t = *s - pair_t;
    if (sc.weak && (f & 1) && (e->q = 48 + hash(f) % 13, hash(f ^ 0x5bd1e995) % 100 >= 80))
        return false;
    if (!pair_t) return true;
    if ((f & 1) && s_hop_run && t >= sc.fade0 && t < sc.fade1 && (f / 2) % sc.keep_m >= sc.keep_n)
        return false;
    if (t >= sc.gone0 && t < sc.gone1) return false;
    if (t >= sc.pause0 && t < sc.pause1) e->audio = false;
    if (sc.move && t >= sc.move && sc.moved[f & 1]) e->mhz = sc.moved[f & 1];
    return true;
}

static void sc_reset(unsigned a,
                     unsigned p) /* the pair a, p stored (not auto): the lock starts on a */
{
    loop_reset(a, p);
    s_st.mhz[0] = a, s_st.mhz[1] = p, s_st.cen[0] = s_st.cen[1] = 350, s_st.off_hz = 0;
    memset(&sc, 0, sizeof(sc)), sc.keep_m = 1, sim_hook = sc_hook;
}

/* the NVS policy over a whole run: no flash access while audio plays (the pair locked, the AGC
 * released to play, an audio burst taken within 50 ms; a store mid-play stalled the I2S callback
 * and the decode) */
static void no_store_in_play(const char *what)
{
    snprintf(msg, sizeof(msg), "%s: %u NVS writes, %u of them while audio played", what, flash_n,
             flash_play);
    TEST_ASSERT_EQUAL_UINT_MESSAGE(0, flash_play, msg);
}

/* the stored blob's pair */
static void stored_pair(const char *what, unsigned a, unsigned b)
{
    store_t st = {0};
    memcpy(&st, nvs_acq, nvs_n < sizeof(st) ? nvs_n : sizeof(st));
    snprintf(msg, sizeof(msg), "%s: NVS pair %u/%u (blob %u bytes), expected %u/%u", what,
             st.mhz[0], st.mhz[1], (unsigned)nvs_n, a, b);
    TEST_ASSERT_TRUE_MESSAGE(nvs_n == sizeof(st) && st.mhz[0] == a && st.mhz[1] == b, msg);
}

/* first line p in [from, to] (us), else fail with what */
static int64_t expect_line(const char *p, int64_t from, int64_t to, const char *what)
{
    int64_t t = line_at(p, from);
    snprintf(msg, sizeof(msg), "%s: '%s' at %+lld us, expected %+lld..%+lld", what, p,
             t < 0 ? -1LL : (long long)(t - from), 0LL, (long long)(to - from));
    TEST_ASSERT_TRUE_MESSAGE(t >= from && t <= to, msg);
    return t;
}

/* LOST and relock (auto): 5809/5801 hopping and verified (stored at the next moment without audio),
 * the bar off the air for 2 s 15 s after the pair: LOST FADE_MS after the last burst, the verified
 * pair stored then (not before, while it played), relock on the stored pair within 1.6 s of the
 * bar's return (at worst the rest of a scan of the 75 channels, 1.1 s, then the stored channel 40
 * ms, the period 200 ms and the stored partner 80 ms) */
static void test_loop_lost_relock(void)
{
    sc_reset(5809, 5801);
    s_st.autom = 1, sc.gone0 = 15000000, sc.gone1 = 17000000, dc_checks = 0;
    loop_run(25000000);
    no_store_in_play("lost and relock");
    /* the DC check once a second while hopping: about 15 s before the loss, a few after the relock
     */
    TEST_ASSERT_UINT_WITHIN(5, 18, dc_checks);
    int64_t gone = pair_t + sc.gone0, back = pair_t + sc.gone1;
    int64_t lost = expect_line("# LOST 5809.35", gone + FADE_MS * 1000LL,
                               gone + FADE_MS * 1000LL + 10000, "bar off the air");
    snprintf(msg, sizeof(msg),
             "verified pair stored at %lld us after the LOST, expected at it (and only there)",
             (long long)(flash_t - lost));
    TEST_ASSERT_TRUE_MESSAGE(flash_n == 1 && flash_t >= lost - 1000 && flash_t <= lost + 1000, msg);
    stored_pair("lost and relock", 5809, 5801);
    expect_line("# PAIR 5809.35 5801.35", back, back + 1600000, "bar back on the air");
    TEST_ASSERT_EQUAL_UINT_MESSAGE(0, repairs(), "lost and relock: REPAIR");
    TEST_ASSERT_TRUE_MESSAGE(!mute_first || mute_first >= stop_t,
                             "chan any: muted before the run's end");
}

/* A walk through the path: both channels of the hopping pair 5809/5801 silent for 0.6 s (bar clock
 * 70 ppm off), 10 s after the pair. The pair keeps hopping on its grid (no LOST, no new GAIN or
 * PAIR); the first burst after the fade lands within 300 us of its slot (the drift, about 40 us)
 * and is accepted (hop_track counts it) */
static int64_t walk_back;
static unsigned walk_i,
    walk_h[2]; /* errs index of the first burst after the fade; hits then and 50 ms later */
static bool walk_hook(unsigned g, int64_t f, int64_t *s, ev_t *e)
{
    if (pair_t && *s - pair_t >= walk_back && !walk_i)
        walk_i = nerr, walk_h[0] = s_hit[0] + s_hit[1];
    if (pair_t && *s - pair_t >= walk_back + 50000 && !walk_h[1]) walk_h[1] = s_hit[0] + s_hit[1];
    return sc_hook(g, f, s, e);
}
static void test_loop_fade_walk(void)
{
    sc_reset(5809, 5801);
    sim_ppm = 70, sim_hook = walk_hook, walk_i = walk_h[0] = walk_h[1] = 0;
    sc.gone0 = 10000000, sc.gone1 = walk_back = 10600000;
    loop_run(15000000);
    int64_t gone = pair_t + sc.gone0;
    snprintf(msg, sizeof(msg),
             "walk 0.6 s: %u LOST, %u GAIN, %u PAIR, %u REPAIR after the fade began; expected none",
             line_n("# LOST", gone, now_us), line_n("# GAIN", gone, now_us),
             line_n("# PAIR", gone, now_us), repairs());
    TEST_ASSERT_TRUE_MESSAGE(!line_n("# LOST", gone, now_us) && !line_n("# GAIN", gone, now_us) &&
                                 !line_n("# PAIR", gone, now_us) && !repairs(),
                             msg);
    snprintf(msg, sizeof(msg),
             "walk 0.6 s: first burst after the fade %d us off its slot (index %u of %u)",
             walk_i < nerr ? errs[walk_i] : 9999, walk_i, nerr);
    TEST_ASSERT_TRUE_MESSAGE(walk_i && walk_i < nerr && abs(errs[walk_i]) < 300, msg);
    snprintf(msg, sizeof(msg), "walk 0.6 s: hits %u at the bar's return, %u 50 ms later", walk_h[0],
             walk_h[1]);
    TEST_ASSERT_TRUE_MESSAGE(walk_h[1] >= walk_h[0] + 8, msg);
}

/* A fade longer than FADE_MS (both channels gone 3 s, 5809 decoding from index 70 up): LOST FADE_MS
 * after the last burst, and the gain search after it starts at the setting of 5809's last burst
 * (70), not GAIN_LO */
static void test_loop_fade_lost(void)
{
    sc_reset(5809, 5801);
    sim_agc = 54, weak_mhz = 5809, weak_g = GAIN_LO + 30, lost_g = 0;
    sc.gone0 = 10000000, sc.gone1 = 13000000;
    loop_run(15000000);
    int64_t gone = pair_t + sc.gone0;
    expect_line("# LOST 5809.35", gone + FADE_MS * 1000LL, gone + FADE_MS * 1000LL + 10000,
                "fade 3 s");
    snprintf(msg, sizeof(msg),
             "fade 3 s: gain search after the LOST from %d, expected %d (5809's last burst)",
             lost_g, GAIN_LO + 30);
    TEST_ASSERT_EQUAL_INT_MESSAGE(GAIN_LO + 30, lost_g, msg);
}

/* Empty-slot ramp (agc_ramp from hop_cb): 5773/5849 hopping at index 60, the AGC on, 5849's bursts
 * only gate fragments (200 us, too short to drive the AGC). From its third slot without a burst
 * 5849 rises 6 indices a hop to the top; 5773 keeps 60. A ramped channel that then reads high steps
 * down on the coarse lane (agc_move), it does not fold */
static void ramp_hops(unsigned ms) /* hop 5773/5849 from a 5773 burst, A and B at 60, for ms */
{
    ev_t e;
    sim_agc = 54, agc_held = false, tune_to(5773);
    TEST_ASSERT_TRUE_MESSAGE(wait_ev(s_gen, LOST_MS, &e, 5773, 0),
                             "ramp: no burst on 5773 to start from");
    rx_hop_seed(5849, 60), hop_start(5773, 5849, e.t_us), hop_n[0] = hop_n[1] = 0;
    for (unsigned i = 0; i < ms; ++i) vTaskDelay(1); /* 1 ms steps: sim_at falls between the hops */
    hop_stop(), npend = 0;
}
static void test_ramp_empty_slots(void)
{
    sim_reset(5773, 5849);
    short_mhz = 5849, short_us = 200;
    ramp_hops(150);
    for (unsigned i = 0; i < hop_n[1]; ++i) {
        unsigned w = i < 2 ? 60 : 60 + 6 * (i - 1) > 82 ? 82 : 60 + 6 * (i - 1);
        snprintf(msg, sizeof(msg), "5849 fragments only: hop %u at %u, expected %u", i + 1,
                 hop_g[1][i], w);
        TEST_ASSERT_EQUAL_UINT_MESSAGE(w, hop_g[1][i], msg);
    }
    for (unsigned i = 0; i < hop_n[0]; ++i)
        TEST_ASSERT_EQUAL_UINT_MESSAGE(60, hop_g[0][i], "5773 decoding: index moved");
    TEST_ASSERT_TRUE_MESSAGE(hop_n[1] >= 8 && hop_n[0] >= 8, "ramp: too few hops");
    int g = 82;
    unsigned mem = 0,
             l = agc_move(90, 54, 0, &g, 82, &mem); /* the level back, 6 dB over the band */
    TEST_ASSERT_TRUE_MESSAGE(l == 0 && g < 82 && g >= 76 && !mem,
                             "ramped channel reading high: not a coarse step down");
}

/* The bar's silence as measured: header-only bursts of 64 us (N = 0), too short to drive the AGC.
 * Told by the missing segments, not by header bit 39 (N bit 3; this listing's comes from an audio
 * burst, set). They are the bar's frames, not empty slots: 5849 sending only those keeps its index
 * (the ramp took both channels to 82 in every pause, 38-50 % of the samples clipped) */
static void sym_init(void);
static bool silent_hook(unsigned g, int64_t f, int64_t *s, ev_t *e)
{
    e->audio = e->mhz != 5849;
    return true;
}
static void test_ramp_silence_short(void)
{
    sym_init();
    sim_reset(5773, 5849);
    s_st.have = 3, s_id[0] = 0x000203d9b0ull & s_mask[0], s_id[1] = 0x804003c030ull,
    s_st.off_hz = 0;
    sim_sym = true, s_demod = true, sim_hook = silent_hook, short_mhz = 5849, short_us = 64;
    ramp_hops(150);
    s_demod = false;
    TEST_ASSERT_TRUE_MESSAGE(hop_n[1] >= 8, "silence: too few hops");
    for (unsigned i = 0; i < hop_n[1]; ++i) {
        snprintf(msg, sizeof(msg),
                 "5849 in silence (64 us header-only bursts): hop %u at %u, expected 60", i + 1,
                 hop_g[1][i]);
        TEST_ASSERT_EQUAL_UINT_MESSAGE(60, hop_g[1][i], msg);
    }
}

/* The ramp on a fine lane (a channel that faded on lane 1 never ramped and was lost): lane 1 at
 * index 60, empty slots from the third hop on raise the index 6 a hop to 82, on lane 1 */
static void test_ramp_fine_lane(void)
{
    unsigned empty = 0, gl = GAIN_LANE + 60;
    for (unsigned i = 0; i < 8; ++i) {
        int r = agc_ramp(&empty, gl, 82);
        unsigned w = i < 2 ? 60 : 60 + 6 * (i - 1) > 82 ? 82 : 60 + 6 * (i - 1);
        gl = r >= 0 ? (unsigned)r : gl;
        snprintf(msg, sizeof(msg),
                 "lane 1 ramp: hop %u at lane %u index %u, expected lane 1 index %u (index left 60 "
                 "if the ramp skips fine lanes)",
                 i + 1, gl / GAIN_LANE, gl % GAIN_LANE, w);
        TEST_ASSERT_EQUAL_UINT_MESSAGE(GAIN_LANE + w, gl, msg);
    }
}

/* The bar's silence: header-only bursts (500 us) drive the AGC, so 5849 sending only those for 300
 * ms keeps its index; then nothing comes on 5849 and it ramps from its third empty slot */
static void silence_off(void) { weak_mhz = 5849, weak_g = 1000; }
static void test_ramp_silence(void)
{
    sim_reset(5773, 5849);
    short_mhz = 5849, short_us = 500, sim_at = now_us + 300000, sim_at_fn = silence_off;
    ramp_hops(400);
    unsigned i = 0;
    for (; i < hop_n[1] && hop_g[1][i] == 60; ++i) {}
    snprintf(
        msg, sizeof(msg),
        "5849 header-only for 300 ms: index left 60 at hop %u of %u (%u), expected about 33 + 3",
        i + 1, hop_n[1], i < hop_n[1] ? hop_g[1][i] : 0);
    TEST_ASSERT_TRUE_MESSAGE(i >= 33 && i <= 37 && i < hop_n[1] && hop_g[1][i] == 66, msg);
}

/* A deep fade of both channels: 5809/5801 hopping at index 68 (AGC on), then from 10 s after the
 * pair the bursts reach the gate only at index 80 or more (both channels about 12 dB down). Each
 * channel ramps 68, 74, 80 from its third empty slot: both are heard again within 120 ms and the
 * pair holds (no LOST). Without the ramp only the gate's idle ramp (2 indices per 100 ms, not
 * simulated here) raises the gain: about 600 ms per channel, LOST after FADE_MS */
static int64_t deep_t;
static unsigned deep_h[2];
static bool deep_hook(unsigned g, int64_t f, int64_t *s, ev_t *e)
{ return (!deep_t || *s < deep_t || e->mhz != cur || sim_g >= 80) && sc_hook(g, f, s, e); }
static void deep_check(void) { deep_h[0] = heard[0], deep_h[1] = heard[1]; }
static void deep_fade(void)
{
    sim_ga = seed_g = 68, deep_t = now_us, memset(heard, 0, sizeof(heard));
    sim_at = now_us + 120000, sim_at_fn = deep_check;
}
static void test_ramp_deep_fade(void)
{
    sc_reset(5809, 5801);
    sim_agc = 54, sim_hook = deep_hook, deep_t = 0, deep_h[0] = deep_h[1] = 0;
    sim_at = now_us + 10000000, sim_at_fn = deep_fade;
    loop_run(14000000);
    TEST_ASSERT_TRUE_MESSAGE(deep_t > 0 && pair_t > 0 && pair_t < deep_t,
                             "deep fade: no pair before the fade");
    snprintf(msg, sizeof(msg),
             "deep fade to index 80: heard %u, %u in the 120 ms after it, %u LOST", deep_h[0],
             deep_h[1], line_n("# LOST", deep_t, now_us));
    TEST_ASSERT_TRUE_MESSAGE(deep_h[0] && deep_h[1] && !line_n("# LOST", deep_t, now_us), msg);
}

/* LOST during a manual low gain (`gain 20`, the AGC off, 5 s after the pair; the bar still decodes
 * there), both channels gone for 3 s from 8 s: the scan after the LOST runs at the lock channel's
 * last setting, at least 60, not at the held 20 (it found nothing at 20 for 3.75 s). Then the same
 * with the AGC turned on at the fade: the gain search starts at 60 too, not at 20 */
static bool low_agc, low_set;
static bool low_hook(unsigned g, int64_t f, int64_t *s, ev_t *e)
{
    if (pair_t && *s - pair_t >= 5000000 && !low_set) low_set = true, rx_gain(20), seed_g = 20;
    if (pair_t && *s - pair_t >= 8000000 && low_agc) sim_agc = 54;
    return sc_hook(g, f, s, e);
}
static void test_loop_lost_low_gain(void)
{
    for (int k = 0; k < 2; ++k) {
        sc_reset(5809, 5801);
        sim_hook = low_hook, low_agc = k, low_set = false, lost_g = 0, scan_g = 0;
        sc.gone0 = 8000000, sc.gone1 = 11000000;
        loop_run(12000000);
        int64_t gone = pair_t + sc.gone0;
        expect_line("# LOST 5809.35", gone + FADE_MS * 1000LL, gone + FADE_MS * 1000LL + 10000,
                    "LOST at gain 20");
        snprintf(
            msg, sizeof(msg),
            "LOST at gain 20, AGC %s at the fade: first setting after it %d, scan at %u; expected"
            " 60, 60",
            k ? "on" : "off", lost_g, scan_g);
        TEST_ASSERT_TRUE_MESSAGE(lost_g == 60 && scan_g == 60, msg);
    }
}
/* The partner found again after a LOST starts at its own last setting: 5809/5801 hopping, 5801's
 * AGC at 71 from 3 s (5809 at 60), the bar gone for 2 s from 8 s. The relock's partner search runs
 * at the lock channel's setting (60); the hop (and a probe) seeds 5801 at 71, where it left off.
 * Measured before: a partner probed at the lock channel's index 82 clipped and was rejected (5829,
 * normally 71) */
static bool seed_hook(unsigned g, int64_t f, int64_t *s, ev_t *e)
{
    if (pair_t && *s - pair_t >= 3000000 && *s - pair_t < 8000000 && s_hop_run) seed_g = 71;
    return sc_hook(g, f, s, e);
}
static void test_loop_partner_own_gain(void)
{
    sc_reset(5809, 5801);
    sim_hook = seed_hook, sc.gone0 = 8000000, sc.gone1 = 10000000;
    loop_run(13000000);
    int64_t back = pair_t + sc.gone1;
    expect_line("# PAIR 5809.35 5801.35", back, back + 1600000, "partner's own gain: relock");
    snprintf(msg, sizeof(msg),
             "partner found again after a LOST: seeded at %u, expected 71 (its last)", seed_last);
    TEST_ASSERT_EQUAL_UINT_MESSAGE(71, seed_last, msg);
}

/* Our own partner is no other group: 5773/5829 stored, `chan right`, the left group alone on the
 * air (no other group), 5829 header-only and 35 % of its bursts arriving while hopping, so the
 * probe rejects it and the pair is 5773 alone. The side check's other-group search must not take
 * 5829 (stored as 5773's partner) for the other group and lock on it. Measured before: OSEARCH
 * found 5829, SIDE L want R, LOCK 5829 and a wrong partner 5781 (5 s lost) */
static bool own_hook(unsigned g, int64_t f, int64_t *s, ev_t *e)
{
    if (!(f & 1)) return true;
    e->audio = false;
    return !s_hop_run || hash(f) % 100 < 35;
}
static void test_loop_own_not_other(void)
{
    loop_reset(5773, 5829);
    s_st.off_hz = 0, s_st.mhz[0] = 5773, s_st.mhz[1] = 5829, s_st.cen[0] = s_st.cen[1] = 350,
    sim_hook = own_hook;
    s_chan = 2;
    int64_t t0 = now_us;
    loop_run(12000000);
    int i = line_i("# PROBE 5829.35", t0);
    TEST_ASSERT_TRUE_MESSAGE(i >= 0 && strstr(lines[i].s, "rejected"),
                             "own partner header-only: not probed and rejected");
    i = line_i("# OSEARCH", t0);
    snprintf(msg, sizeof(msg),
             "other-group search with the own partner rejected: '%s', expected none found",
             i < 0 ? "none" : lines[i].s);
    TEST_ASSERT_TRUE_MESSAGE(i < 0 || strstr(lines[i].s, "OSEARCH 0 "), msg);
    TEST_ASSERT_EQUAL_INT_MESSAGE(-1, line_at("# LOCK 5829", t0),
                                  "own partner locked as the other group");
}

/* Partner fades (5801 on the fine lane): 30 of 110 bursts a second (27 %, under the 30 % rule) for
 * 3 s from 5.5 s after the pair: two of the loop's seconds are bad, the ones at either end are not,
 * so no repair (the rule needs 3 in a row). For 4 s: one REPAIR (why=rate), the sweep finds 5801
 * again after the fade and the pair hops on */
static void test_loop_partner_fade(void)
{
    sc_reset(5809, 5801);
    sc.fade0 = 5500000, sc.fade1 = 8500000, sc.keep_n = 3, sc.keep_m = 11;
    loop_run(15000000);
    no_store_in_play("partner fade 3 s");
    snprintf(msg, sizeof(msg), "partner fade to 30/s for 3 s: %u REPAIR, %u LOST, expected none",
             repairs(), line_n("# LOST", 0, now_us));
    TEST_ASSERT_TRUE_MESSAGE(!repairs() && !line_n("# LOST", 0, now_us), msg);
    TEST_ASSERT_TRUE_MESSAGE(s_st.mhz[0] == 5809 && s_st.mhz[1] == 5801,
                             "partner fade 3 s: pair changed");

    sc_reset(5809, 5801);
    sc.fade0 = 5500000, sc.fade1 = 9500000, sc.keep_n = 3, sc.keep_m = 11;
    loop_run(20000000);
    no_store_in_play("partner fade 4 s");
    int64_t f0 = pair_t + sc.fade0, r = expect_line("# REPAIR 5801.35", f0 + 3000000,
                                                    f0 + 4000000 + 10000, "partner fade 4 s");
    expect_line("# PAIR 5809.35 5801.35", r, r + 1500000, "partner fade 4 s, after the REPAIR");
    snprintf(msg, sizeof(msg), "partner fade 4 s: %u REPAIR in all, %u LOST; expected 1, 0",
             repairs(), line_n("# LOST", 0, now_us));
    TEST_ASSERT_TRUE_MESSAGE(repairs() == 1 && !line_n("# LOST", 0, now_us), msg);
}

/* REPAIR cap: from 5 s after the pair the partner keeps 1 burst in 5 (20 %, rate rule) for good.
 * Repairs: never more than 2 within 60 s (besides one a minute past the cap, why=gone, when a sweep
 * found no partner); in between `# REPAIR held` every 3 s; the third one 60 s after the first */
static void test_loop_repair_cap(void)
{
    sc_reset(5773, 5849);
    sc.fade0 = 5000000, sc.fade1 = INT64_MAX / 2, sc.keep_n = 1, sc.keep_m = 5;
    loop_run(130000000);
    no_store_in_play("repair cap");
    int64_t t[8];
    unsigned n = 0;
    for (unsigned i = 0; i < nlines && n < 8; ++i)
        if (!strncmp(lines[i].s, "# REPAIR ", 9) && strncmp(lines[i].s, "# REPAIR held", 13) &&
            !strstr(lines[i].s, "why=gone") && !strstr(lines[i].s, "why=nopartner"))
            t[n++] = lines[i].t;
    unsigned gone = line_n("# REPAIR", 0, now_us) - line_n("# REPAIR held", 0, now_us) - n;
    snprintf(
        msg, sizeof(msg),
        "repair cap: %u past the cap (why=gone: partnerless after a sweep found nothing), expected"
        " at most one a minute",
        gone);
    TEST_ASSERT_TRUE_MESSAGE(gone <= 3, msg);
    snprintf(msg, sizeof(msg), "repair cap: %u repairs in 125 s, expected 3-6 (2 a minute)", n);
    TEST_ASSERT_TRUE_MESSAGE(n >= 3 && n <= 6, msg);
    for (unsigned i = 0; i + 2 < n; ++i) {
        snprintf(msg, sizeof(msg),
                 "repair cap: repairs %u and %u %lld us apart, expected 60 s or more", i + 1, i + 3,
                 (long long)(t[i + 2] - t[i]));
        TEST_ASSERT_TRUE_MESSAGE(t[i + 2] - t[i] >= 60000000, msg);
    }
    unsigned held = line_n("# REPAIR held", t[1], t[2]);
    snprintf(
        msg, sizeof(msg),
        "repair cap: %u REPAIR held lines between the 2nd and 3rd repair (%lld us), expected one per 3 s (2 s while"
        " the partner a sweep found is not verified)",
        held, (long long)(t[2] - t[1]));
    TEST_ASSERT_TRUE_MESSAGE(
        held + 2 >= (t[2] - t[1]) / 3000000 && held <= (t[2] - t[1]) / 2000000 + 2, msg);
}

/* Bar re-plan, partner only (5849 became 5773's partner): 5773/5801 hopping, 8 s after the pair
 * 5801 moves to 5849. The lock channel stays (no LOST); REPAIR (rate) 3-4 s after the move, the
 * sweep finds 5849 and the pair hops on within 1.5 s (period 0.2 s, sweep about 1.0 s) */
static void test_loop_replan_partner(void)
{
    sc_reset(5773, 5801);
    sc.move = 8000000, sc.moved[1] = 5849;
    loop_run(20000000);
    no_store_in_play("re-plan, partner");
    int64_t m = pair_t + sc.move, r = expect_line("# REPAIR 5801.35", m + 3000000,
                                                  m + 4000000 + 10000, "re-plan 5801 -> 5849");
    expect_line("# PSEARCH 5849.35", r, r + 1500000, "re-plan 5801 -> 5849, after the REPAIR");
    expect_line("# PAIR 5773.35 5849.35", r, r + 1500000, "re-plan 5801 -> 5849, after the REPAIR");
    snprintf(msg, sizeof(msg), "re-plan, partner: %u LOST, %u REPAIR; expected 0, 1",
             line_n("# LOST", 0, now_us), repairs());
    TEST_ASSERT_TRUE_MESSAGE(!line_n("# LOST", 0, now_us) && repairs() == 1, msg);
    snprintf(msg, sizeof(msg),
             "re-plan, partner: hits since the last hop start %u on 5773, %u on 5849", s_hit[0],
             s_hit[1]);
    TEST_ASSERT_TRUE_MESSAGE(s_hch[1] == 5849 && s_hit[1] > 100, msg);
}

/* Bar re-plan of both channels (5809/5801 to 5773/5849, auto): 8 s after the pair. LOST after
 * FADE_MS, the verified 5809/5801 stored at it, the stale stored pair tried (40 ms each), the scan
 * locks 5773 and the sweep finds 5849 within 3 s; the new pair is stored only in the pause 25 s
 * after the first pair (header only for 1.5 s) */
static void test_loop_replan_both(void)
{
    sc_reset(5809, 5801);
    s_st.autom = 1, sc.move = 8000000, sc.moved[0] = 5773, sc.moved[1] = 5849, sc.pause0 = 25000000,
    sc.pause1 = 26500000;
    loop_run(30000000);
    no_store_in_play("re-plan, both");
    int64_t m = pair_t + sc.move,
            lost = expect_line("# LOST 5809.35", m, m + FADE_MS * 1000LL + 10000,
                               "re-plan of both channels");
    expect_line("# PAIR 5773.35 5849.35", lost, lost + 3000000,
                "re-plan of both channels, after the LOST");
    snprintf(
        msg, sizeof(msg),
        "re-plan, both: %u NVS writes, the last at %lld us from the pause, expected 2 (at the LOST, in the pause)",
        flash_n, (long long)(flash_t - pair_t - sc.pause0));
    TEST_ASSERT_TRUE_MESSAGE(
        flash_n == 2 && flash_t >= pair_t + sc.pause0 && flash_t < pair_t + sc.pause1, msg);
    stored_pair("re-plan, both", 5773, 5849);
}

/* Cold start (auto boot) with a stored pair the bar has left (5809/5801; on air 5773/5849): stored
 * channels tried, the scan and the alias check lock 5773, the stale stored partner 5809 is tried
 * (80 ms), the sweep finds 5849: PAIR within 3 s. The verified pair plays 20 s without a store; the
 * bar pauses (header only, 2 s): stored then */
static void test_loop_cold_stale(void)
{
    sc_reset(5773, 5849);
    s_st.autom = 1, s_st.mhz[0] = 5809, s_st.mhz[1] = 5801;
    sc.pause0 = 20000000, sc.pause1 = 22000000;
    int64_t t0 = now_us;
    loop_run(25000000);
    no_store_in_play("cold start, stale pair");
    expect_line("# PAIR 5773.35 5849.35", t0, t0 + 3000000,
                "cold start with 5809/5801 stored, bar on 5773/5849");
    snprintf(
        msg, sizeof(msg),
        "cold start, stale pair: %u NVS writes, the last %lld us after the pause began, expected 1 in it",
        flash_n, (long long)(flash_t - pair_t - sc.pause0));
    TEST_ASSERT_TRUE_MESSAGE(
        flash_n == 1 && flash_t >= pair_t + sc.pause0 && flash_t < pair_t + sc.pause1, msg);
    stored_pair("cold start, stale pair", 5773, 5849);
}

/* Alias repair and its confirmation (5801 weak on the fine lane, 12-15 deg every second at 64-94 %
 * of the bursts): the stored pair 5809/5801 is locked, 5801's q (above 12 deg) repairs it once
 * (why=alias), the sweep finds 5801 again, CONFIRM raises its trigger to its q then + 4 deg, and in
 * 5 min it is not repaired again */
static void test_loop_alias_confirm(void)
{
    sc_reset(5809, 5801);
    sc.weak = true;
    loop_run(310000000);
    no_store_in_play("alias confirm");
    int64_t r = expect_line("# REPAIR 5801.35", pair_t, pair_t + 4010000, "weak 5801 at 12-15 deg");
    r = expect_line("# PSEARCH 5801.35", r, r + 6000000,
                    "weak 5801, found again after its REPAIR"); /* 80 %: a sweep
                                                                 * may miss it */
    /* after the partner's group-bit check (gvote: 4 bursts without a header vote here, 50 ms at
     * most) */
    expect_line("# CONFIRM 5801.35", r, r + 50000, "weak 5801, after its REPAIR");
    expect_line("# PAIR 5809.35 5801.35", r, r + 50000, "weak 5801, after its REPAIR");
    snprintf(msg, sizeof(msg), "weak 5801 at 12-15 deg: %u REPAIR in 5 min (%u held), expected 1",
             repairs(), line_n("# REPAIR held", 0, now_us));
    TEST_ASSERT_EQUAL_UINT_MESSAGE(1, repairs(), msg);
    TEST_ASSERT_EQUAL_UINT_MESSAGE(0, line_n("# LOST", 0, now_us), "weak 5801: LOST");
}

/* The episode of test_walk_partner_image in the lock loop: the lock 5789 stored, its partner 5785
 * swept for, 5785's image 5777 louder in its dwell. Before, the sweep took 5777, the alias rule
 * repaired it 3 s later, the sweep took it again and its confirmation lifted its trigger to q + 4
 * deg: no rule fired for an hour. Now 5785 at once, no repair */
static void test_loop_partner_image(void)
{
    loop_reset(5789, 5785);
    s_st.mhz[0] = 5789, s_st.cen[0] = 350, s_st.off_hz = 0, sim_alias = true, alias_pk = 960;
    int64_t t0 = now_us;
    loop_run(60000000);
    expect_line("# PAIR 5789.35 5785.35", t0, t0 + 4000000, "partner with a louder image");
    snprintf(msg, sizeof(msg),
             "partner with a louder image: %u REPAIR, %s, expected none and never 5777", repairs(),
             line_i("# PAIR 5789.35 5777.35", t0) < 0 ? "5777 never paired" : "5777 paired");
    TEST_ASSERT_TRUE_MESSAGE(!repairs() && line_i("# PAIR 5789.35 5777.35", t0) < 0, msg);
    snprintf(msg, sizeof(msg), "partner with a louder image: hopping %u/%u, expected 5789/5785",
             s_hch[0], s_hch[1]);
    TEST_ASSERT_TRUE_MESSAGE(s_hch[0] == 5789 && s_hch[1] == 5785, msg);
}

/* the side tests' air, after a reset: the bursts as symbols on both carriers (sym_air), the header
 * constants known, the group bits of gb_cycle (the left group 0 with its subwoofer cycle, the right
 * group 1 11, the third group 2 01) */
static void sym_lr(void);

/* Side check and the other-group sweep (`chan right`): the left group 5773/5777 and the right group
 * 5801/5805 55 us later in the same frames. A cold lock takes 5773 (the scan's first): its group
 * bits say left, the other-group sweep finds the right group, the receiver switches, the group bits
 * there say right: it hops on 5801/5805 within 9 s */
static void test_loop_side_switch(void)
{
    sc_reset(5773, 5777), sym_lr();
    s_st.mhz[0] = s_st.mhz[1] = 0, bar[2] = 5801, bar[3] = 5805, grp_us[1] = 55, s_chan = 2;
    int64_t t0 = now_us;
    loop_run(15000000);
    no_store_in_play("side switch");
    int64_t l =
        expect_line("# SIDE 5773.35", t0, t0 + 4000000, "chan right, locked on the left group");
    const char *x = lines[line_i("# SIDE 5773.35", t0)].s;
    snprintf(msg, sizeof(msg),
             "side check on 5773: '%s', expected side=L and the other group found", x);
    TEST_ASSERT_TRUE_MESSAGE(strstr(x, "side=L") && strstr(x, "other=58") && strstr(x, "by=header"),
                             msg);
    int r = line_i("# SIDE 580", l);
    snprintf(msg, sizeof(msg),
             "side check on the right group at %+lld us: '%s', expected side=R within 9 s",
             r < 0 ? -1LL : (long long)(lines[r].t - t0), r < 0 ? "none" : lines[r].s);
    TEST_ASSERT_TRUE_MESSAGE(r >= 0 && lines[r].t - t0 <= 9000000 && strstr(lines[r].s, "side=R") &&
                                 strstr(lines[r].s, "by=header"),
                             msg);
    snprintf(msg, sizeof(msg), "chan right: hopping on %u/%u, expected 5801/5805 (either order)",
             s_hch[0], s_hch[1]);
    TEST_ASSERT_TRUE_MESSAGE(s_hch[0] + s_hch[1] == 5801 + 5805 && s_side == 2, msg);
    snprintf(
        msg, sizeof(msg),
        "chan right: muted %+lld..%+lld us, expected from the start to the side check on the right"
        " group (%+lld us)",
        (long long)(mute_first - t0), (long long)(mute_last - t0), (long long)(lines[r].t - t0));
    TEST_ASSERT_TRUE_MESSAGE(mute_first && mute_first - t0 < 1000 && mute_last <= lines[r].t &&
                                 lines[r].t - mute_last < 1000 && !acq_mute(),
                             msg);
}

/* Gain search right after a tune (a feed switch): a burst that began before the first dwell's
 * change arrives labelled with the new setting (40) but read at the old gain (rms 64, in the band);
 * the search must not stop there. 5797 is heard from index 70 on */
static void test_gain_search_stale(void)
{
    sim_reset(5797, 5801);
    s_st.have = 3, sim_agc = 54, weak_mhz = 5797, weak_g = 70;
    pend[npend++] = (ev_t){
        .t_us = now_us - 500, .mhz = 5797, .half = 0, .audio = true, .q = 20, .rms = 64, .gl = 40};
    gain_search(s_gen, 5797, 40);
    snprintf(msg, sizeof(msg),
             "stale burst at the first dwell: search ended at %u, expected 70 or more",
             rx_gain_now());
    TEST_ASSERT_TRUE_MESSAGE(rx_gain_now() >= 70 && rx_gain_now() < 82, msg);
}

/* A feed switch back to a side seen before (4.4-7.9 s a switch). After test_loop_side_switch's
 * switch to the right group, `chan left` starts on the left group's last pair 5773/5777, not on the
 * right group's stored pair: its side check says left, no other-group sweep, hopping 5773/5777
 * within 3 s */
static void test_loop_side_back(void)
{
    sc_reset(5773, 5777), sym_lr();
    s_st.mhz[0] = s_st.mhz[1] = 0, bar[2] = 5801, bar[3] = 5805, grp_us[1] = 55, s_chan = 2;
    loop_run(15000000);
    TEST_ASSERT_TRUE_MESSAGE(s_side == 2 && s_hch[0] + s_hch[1] == 5801 + 5805,
                             "switch to the right group failed");
    s_chan = 1, sim_log = true, nlines = 0;
    int64_t t0 = now_us;
    loop_run(6000000);
    int r = line_i("# SIDE 5773.35", t0);
    snprintf(
        msg, sizeof(msg),
        "chan left again: '%s' at %+lld us, OSEARCH %s, hopping %u/%u; expected side=L on 5773 "
        "within 3 s, no other-group sweep, 5773/5777",
        r < 0 ? "none" : lines[r].s, r < 0 ? -1LL : (long long)(lines[r].t - t0),
        line_i("# OSEARCH", t0) < 0 ? "none" : "ran", s_hch[0], s_hch[1]);
    TEST_ASSERT_TRUE_MESSAGE(r >= 0 && lines[r].t - t0 <= 3000000 && strstr(lines[r].s, "side=L") &&
                                 line_i("# OSEARCH", t0) < 0 &&
                                 s_hch[0] + s_hch[1] == 5773 + 5777 && s_side == 1,
                             msg);
}

/* Side check on a pair 8 MHz apart (`chan left`, 5801/5809, the left group with the subwoofer):
 * each channel's bursts are also heard on the other one as its 8 MS/s image (audio decoded, q 14
 * deg, 13 dB weaker). The side check, the partner search and the hop grid take only the tuned
 * channel's own bursts as their reference (the images give no vote): the side is decided by the
 * group bits, and the pair hops on its own frames, no repair. Anchored on an image the pair hopped
 * each channel in the other's frames. Then `forget` clears the side: the next lock checks it again
 */
static void count_from(void) { memset(sent, 0, sizeof(sent)), memset(heard, 0, sizeof(heard)); }
static void test_loop_side_image(void)
{
    sc_reset(5801, 5809), sym_lr();
    sim_alias = true, s_chan = 1;
    int64_t t0 = now_us;
    sim_at = t0 + 5000000, sim_at_fn = count_from;
    loop_run(8000000);
    int i = line_i("# SIDE 5801.35", t0);
    snprintf(msg, sizeof(msg),
             "side check on 5801/5809 with images: '%s', expected side=L by=header",
             i < 0 ? "none" : lines[i].s);
    TEST_ASSERT_TRUE_MESSAGE(
        i >= 0 && strstr(lines[i].s, "side=L") && strstr(lines[i].s, "by=header"), msg);
    i = line_i("# REPAIR", t0);
    snprintf(msg, sizeof(msg), "pair 8 MHz apart: '%s', expected no repair",
             i < 0 ? "none" : lines[i].s);
    TEST_ASSERT_EQUAL_INT_MESSAGE(-1, i, msg);
    snprintf(msg, sizeof(msg),
             "pair 8 MHz apart: %u of the bar's %u bursts heard from 5 s, expected all but 2",
             heard[0] + heard[1], sent[0] + sent[1]);
    TEST_ASSERT_TRUE_MESSAGE(heard[0] + heard[1] + 2 >= sent[0] + sent[1], msg);
    s_req = 2, acq_command("release"),
    TEST_ASSERT_EQUAL_UINT_MESSAGE(0, s_req, "release"); /* stops following */
    acq_command("forget");
    snprintf(msg, sizeof(msg), "forget: side=%c by=%u, expected cleared", "-LR"[s_side], s_by);
    TEST_ASSERT_TRUE_MESSAGE(!s_side && !s_by, msg);
    s_st.have = 3, s_st.mhz[0] = 5801, s_st.mhz[1] = 5809, s_st.cen[0] = s_st.cen[1] = 350,
    s_st.off_hz = 0, s_req = 2;
    sym_lr(), t0 = now_us, sim_log = true, loop_run(5000000);
    expect_line("# SIDE 5801.35", t0, t0 + 4000000, "lock after forget: the side checked again");
}

/* Side check without a header decision and without audio (`chan right`, the pair 5773/5777 of the
 * left group stored, the right group 5801/5805 55 us later; the bursts carry no symbols, so no
 * group bits are read): the bar sends header-only bursts for the first 8 s. The side stays unknown
 * (by=none), the receiver hops the stored (left) pair, muted, and the frame order decides nothing,
 * even when learned wrong (order=R would name 5773 right). Audio from 8 s: the check runs again
 * within 2.5 s and counts it; with the group bits read from then on (the bursts as symbols) it says
 * left by the header and the receiver switches to the right group (side=R by=header) */
static int64_t quiet_until;
static bool quiet_hook(unsigned g, int64_t f, int64_t *s, ev_t *e)
{
    e->audio = *s >= quiet_until;
    return true;
}

static void test_loop_side_quiet(void)
{
    sc_reset(5773, 5777);
    bar[2] = 5801, bar[3] = 5805, grp_us[1] = 55, s_chan = 2 | 2 << 2; /* order R: wrong */
    int64_t t0 = now_us;
    quiet_until = t0 + 8000000, sim_hook = quiet_hook, sim_at = quiet_until, sim_at_fn = sym_lr;
    loop_run(20000000);
    no_store_in_play("side check without audio");
    int i = line_i("# SIDE 5773.35", t0);
    snprintf(msg, sizeof(msg), "first side check: '%s', expected side=- by=none",
             i < 0 ? "none" : lines[i].s);
    TEST_ASSERT_TRUE_MESSAGE(i >= 0 && lines[i].t < quiet_until && strstr(lines[i].s, "side=- ") &&
                                 strstr(lines[i].s, "by=none"),
                             msg);
    snprintf(msg, sizeof(msg), "without audio: %u side checks on the right group, expected none",
             line_n("# SIDE 580", t0, quiet_until));
    TEST_ASSERT_EQUAL_UINT_MESSAGE(0, line_n("# SIDE 580", t0, quiet_until), msg);
    TEST_ASSERT_EQUAL_INT_MESSAGE(-1, line_at("# LOST", t0), "side check without audio: LOST");
    int64_t rt = expect_line("# SIDE retry 5773.35", quiet_until, quiet_until + 2500000,
                             "audio after the quiet");
    i = line_i("# SIDE 5773.35", rt + 1);
    snprintf(msg, sizeof(msg), "side check with audio: '%s', expected side=L by=header",
             i < 0 ? "none" : lines[i].s);
    TEST_ASSERT_TRUE_MESSAGE(
        i >= 0 && strstr(lines[i].s, "side=L") && strstr(lines[i].s, "by=header"), msg);
    i = line_i("# SIDE 580", quiet_until);
    snprintf(msg, sizeof(msg), "right group: '%s', expected side=R by=header",
             i < 0 ? "none" : lines[i].s);
    TEST_ASSERT_TRUE_MESSAGE(
        i >= 0 && strstr(lines[i].s, "side=R") && strstr(lines[i].s, "by=header"), msg);
    snprintf(msg, sizeof(msg), "hopping on %u/%u, expected 5801/5805", s_hch[0], s_hch[1]);
    TEST_ASSERT_TRUE_MESSAGE(s_hch[0] + s_hch[1] == 5801 + 5805 && s_side == 2 && s_by == 1, msg);
    snprintf(
        msg, sizeof(msg),
        "side check without audio: muted until %+lld us, expected to the right group's check (%+lld)",
        (long long)(mute_last - t0), (long long)(lines[i].t - t0));
    TEST_ASSERT_TRUE_MESSAGE(
        mute_first - t0 < 1000 && mute_last <= lines[i].t && lines[i].t - mute_last < 1000, msg);
}

/* `chan learn left` on the left group 5773/5777 (the bar 70 ppm off nominal, its header-only bursts
 * in the frames between on 5773, the right group 5801/5805 55 us after or before ours): the learned
 * order names the side whose group leads, L when ours leads, R when the other one does. Regression:
 * the period fell back to nominal when the partner search's reference bursts mixed the bursts
 * between with 5773's own, 70 ppm over the 1.2 s between our burst and the other group's (85 us)
 * turned the 55 us order around */
static void test_loop_learn_order(void)
{
    for (unsigned k = 0; k < 4; ++k) {
        sc_reset(5773, 5777);
        bar[2] = 5801, bar[3] = 5805, grp_us[1] = k & 1 ? -55 : 55, sim_ppm = k & 2 ? -70 : 70,
        sim_between = true;
        s_chan = 1, s_learn = 1;
        loop_run(6000000);
        int i = line_i("# SIDE 5773.35", 0);
        snprintf(msg, sizeof(msg),
                 "chan learn left, other group %+d us, bar %+d ppm: '%s', expected order=%c",
                 grp_us[1], sim_ppm, i < 0 ? "none" : lines[i].s, k & 1 ? 'R' : 'L');
        TEST_ASSERT_TRUE_MESSAGE(
            i >= 0 && (s_chan >> 2) == (k & 1 ? 2u : 1u) && s_side == 1 && s_by == 3, msg);
    }
}

/* Partner acceptance (cold start on 5773, side unknown). A: 5849 sends header-only bursts and only
 * 35 % of them arrive (the A/B anomaly: PSEARCH audio=0, 70-80 misses a second; here the stored
 * partner, so the search takes it every time): the 1 s probe rejects it, the board never hops it. B
 * (no stored pair): 5849 carries audio but only 40 % of its bursts arrive from the start (over the
 * 30 % repair rule, never verified): REPAIR within 2 s plus a second of the PAIR */
static unsigned weak_pct;
static bool weak_hook(unsigned g, int64_t f, int64_t *s, ev_t *e)
{
    if (!(f & 1)) return true;
    e->audio = weak_pct == 40;
    return !s_hop_run || hash(f) % 100 < weak_pct;
}

static void test_loop_partner_probe(void)
{
    loop_reset(5773, 5849);
    s_st.off_hz = 0, weak_pct = 35, sim_hook = weak_hook, s_st.mhz[0] = 5773,
    s_st.mhz[1] = 5849; /* checked first */
    int64_t t0 = now_us;
    loop_run(20000000);
    no_store_in_play("partner probe");
    int i = line_i("# PROBE 5849.35", t0);
    snprintf(msg, sizeof(msg), "header-only partner at 35 %%: '%s', expected rejected",
             i < 0 ? "none" : lines[i].s);
    TEST_ASSERT_TRUE_MESSAGE(i >= 0 && strstr(lines[i].s, "rejected"), msg);
    TEST_ASSERT_EQUAL_INT_MESSAGE(-1, line_at("# PAIR 5773.35 5849.35", t0),
                                  "header-only partner at 35 %: PAIR");

    loop_reset(5773, 5849);
    s_st.off_hz = 0, weak_pct = 40, sim_hook = weak_hook, t0 = now_us;
    loop_run(20000000);
    int64_t p = line_at("# PAIR 5773.35 5849.35", t0);
    TEST_ASSERT_TRUE_MESSAGE(p > 0, "partner with audio at 40 %: never paired");
    expect_line("# REPAIR 5849.35", p, p + 3100000, "unverified partner at 40 %");
    TEST_ASSERT_EQUAL_INT_MESSAGE(-1, line_at("# PROBE", t0), "partner with audio: probed");
}

/* Partner gone with the repair cap full (5773/5801): two fades of 5801 (3 of 11 bursts, 4 s each,
 * from 5.5 s and 15.5 s after the pair) take the two repairs a minute allows, then 25 s after the
 * pair 5801 moves to 5849 (a re-plan). The partner sends nothing for 3 s: the sweep runs past the
 * cap and the pair hops on 5773/5849 within 5 s of the move (held, it waited for the first repair
 * to age a minute, about 40 s) */
static bool gone_hook(unsigned g, int64_t f, int64_t *s, ev_t *e)
{
    int64_t t = *s - pair_t;
    if (!pair_t || !(f & 1)) return true;
    if (((t >= 5500000 && t < 9500000) || (t >= 15500000 && t < 19500000)) && (f / 2) % 11 >= 3)
        return false;
    if (t >= 25000000) e->mhz = 5849;
    return true;
}

static void test_loop_partner_gone(void)
{
    sc_reset(5773, 5801);
    sim_hook = gone_hook;
    loop_run(40000000);
    no_store_in_play("partner gone, cap full");
    snprintf(msg, sizeof(msg), "partner gone: %u repairs before the move, expected 2 (the cap)",
             line_n("# REPAIR 5801", 0, pair_t + 25000000) -
                 line_n("# REPAIR held", 0, pair_t + 25000000));
    TEST_ASSERT_EQUAL_UINT_MESSAGE(2,
                                   line_n("# REPAIR 5801", 0, pair_t + 25000000) -
                                       line_n("# REPAIR held", 0, pair_t + 25000000),
                                   msg);
    int64_t m = pair_t + 25000000;
    expect_line("# PAIR 5773.35 5849.35", m, m + 5000000,
                "partner moved 5801 -> 5849 with the repair cap full");
    int i = line_i("# REPAIR 5801.35", m);
    snprintf(msg, sizeof(msg), "partner gone: '%s', expected why=gone",
             i < 0 ? "none" : lines[i].s);
    TEST_ASSERT_TRUE_MESSAGE(i >= 0 && strstr(lines[i].s, "why=gone"), msg);
}

/* A group on one channel (5773 every other frame, nothing in
 * the partner's slots anywhere): the partner search finds nothing, runs once more 3 s later and
 * then once a minute; between the sweeps the lock channel plays all its bursts. Before: sweeps at
 * 3, 7 and 12 s (the repair cap, then the gone rule), 1.2 s of the lock channel's frames lost each
 */
static void test_loop_partner_none(void)
{
    sc_reset(5773, 0);
    s_st.mhz[1] = 0;
    int64_t t0 = now_us;
    sim_at = t0 + 20000000, sim_at_fn = count_from;
    loop_run(70000000);
    unsigned n = line_n("# PSEARCH", t0, now_us);
    int64_t l = line_at("# PSEARCH", t0 + 20000000);
    snprintf(
        msg, sizeof(msg),
        "one channel only: %u partner searches in 70 s (next after 20 s at %+lld us), expected 3, "
        "the third about a minute after the second",
        n, l < 0 ? -1LL : (long long)(l - t0));
    TEST_ASSERT_TRUE_MESSAGE(n == 3 && l > t0 + 60000000, msg);
    snprintf(
        msg, sizeof(msg),
        "one channel only: %u of 5773's %u bursts heard from 20 s, expected all but 1.2 s of them",
        heard[0], sent[0]);
    TEST_ASSERT_TRUE_MESSAGE(heard[0] + 140 >= sent[0], msg);
}

/* A partner 18 dB under the lock channel (the right group at one receiver: 5773 at index 64, 5849
 * needed 82): at the lock channel's gain the sweep hears nothing of it, so the grid is swept again
 * 12 indices higher, where it decodes; the hop then starts channel B at the sweep's setting, not
 * A's, and plays both channels. Before: no partner, half the frames */
static void test_loop_partner_weak(void)
{
    loop_reset(5773, 5849);
    s_st.mhz[0] = 5773, s_st.cen[0] = 350, s_st.off_hz = 0, sim_agc = 54, weak_mhz = 5849,
    weak_g = GAIN_LO + 10;
    int64_t t0 = now_us;
    sim_at = t0 + 6000000, sim_at_fn = count_from;
    loop_run(12000000);
    expect_line("# PAIR 5773.35 5849.35", t0, t0 + 4000000,
                "weak partner found by the second sweep");
    int i = line_i("# PSEARCH 5849.35", t0);
    char want[16];
    snprintf(want, sizeof(want), "gain=%d ", GAIN_LO + 12);
    snprintf(msg, sizeof(msg), "weak partner: '%s', expected %s", i < 0 ? "none" : lines[i].s,
             want);
    TEST_ASSERT_TRUE_MESSAGE(i >= 0 && strstr(lines[i].s, want), msg);
    snprintf(msg, sizeof(msg), "weak partner: heard %u of %u, %u of %u from 6 s, expected all",
             heard[0], sent[0], heard[1], sent[1]);
    TEST_ASSERT_TRUE_MESSAGE(heard[0] + 2 >= sent[0] && heard[1] + 2 >= sent[1] && sent[1] > 600,
                             msg);
    TEST_ASSERT_EQUAL_INT64_MESSAGE(-1, line_at("# REPAIR", t0), "weak partner: REPAIR");
}

/* NVS across a restart: `store` on a fresh namespace, then a pair change stored again (count 2),
 * then acq_init as at boot: the pair, centres, offset and count come back, and the boot line
 * reports the load. A failing write leaves the count (stores done) unchanged; it used to count the
 * attempt */
static void test_store_restart(void)
{
    loop_reset(5773, 5849);
    s_id[0] = 0x000203d9b0ull, s_st.have = 1, s_st.mhz[0] = 5773, s_st.mhz[1] = 5849,
    s_st.cen[0] = 380, s_st.off_hz = 30000;
    acq_command("store");
    s_st.mhz[1] = 5801, acq_command("store");
    TEST_ASSERT_EQUAL_UINT32(2, s_st.count);
    nvs_fail = 0x1105, s_st.mhz[1] = 5809, acq_command("store"), nvs_fail = 0;
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(2, s_st.count, "a failed store counted");
    memset(&s_st, 0x5a, sizeof(s_st)), memset(s_id, 0, sizeof(s_id)), nlines = 0; /* restart */
    acq_init();
    snprintf(msg, sizeof(msg), "after the restart: pair %u,%u count %lu id %010llx", s_st.mhz[0],
             s_st.mhz[1], (unsigned long)s_st.count, (unsigned long long)s_id[0]);
    TEST_ASSERT_TRUE_MESSAGE(s_st.mhz[0] == 5773 && s_st.mhz[1] == 5801 && s_st.cen[0] == 380 &&
                                 s_st.off_hz == 30000 && s_st.count == 2 &&
                                 s_id[0] == 0x000203d9b0ull,
                             msg);
    int i = line_i("# NVS acq=0,0 n=52 count=2 pair=5773,5801", 0);
    TEST_ASSERT_TRUE_MESSAGE(i >= 0, "boot line # NVS");
    nvs_n = 32, memset(&s_st, 0x5a, sizeof(s_st)), memset(s_id, 0, sizeof(s_id)),
    nlines = 0; /* a blob of the */
    acq_init(); /* firmware before the gains */
    snprintf(msg, sizeof(msg), "32-byte blob: pair %u,%u gains %u,%u, expected 5773,5801 and none",
             s_st.mhz[0], s_st.mhz[1], s_st.gl[0], s_st.gl[1]);
    TEST_ASSERT_TRUE_MESSAGE(s_st.mhz[0] == 5773 && s_st.mhz[1] == 5801 && s_st.count == 2 &&
                                 !s_st.gl[0] && !s_st.gl[1] &&
                                 line_i("# NVS acq=0,0 n=32 count=2 pair=5773,5801", 0) >= 0,
                             msg);
    s_req = 0, ++s_gen; /* acq_init asked for nothing (auto off) */
}

/* A failed load at boot (a read error, or the blob reported missing, with a pair on flash), then
 * autoplay's `auto`: the cleared state is not written over the stored pair, and the `chan` reply
 * says how the load went. The first store with the header constants and a pair writes as before */
static void test_store_unread(void)
{
    static const esp_err_t fail[2] = {0x1109, ESP_ERR_NVS_NOT_FOUND};
    static const char *const how[2] = {"nvs=bad", "nvs=empty"};
    for (int k = 0; k < 2; ++k) {
        loop_reset(5773, 5849);
        s_id[0] = 0x000203d9b0ull, s_st.have = 1, s_st.mhz[0] = 5773, s_st.mhz[1] = 5849;
        acq_command("store");
        unsigned w = nvs_writes;
        memset(&s_st, 0x5a, sizeof(s_st)), memset(s_id, 0, sizeof(s_id)),
            nlines = 0; /* restart, the load fails */
        nvs_get_fail = fail[k], acq_init(), nvs_get_fail = 0;
        TEST_ASSERT_TRUE_MESSAGE(!s_st.mhz[0] && !s_st.have, "failed load: state cleared");
        acq_command("auto");
        snprintf(msg, sizeof(msg), "%s: %u blob writes after the failed load", how[k],
                 nvs_writes - w);
        TEST_ASSERT_EQUAL_UINT_MESSAGE(w, nvs_writes, msg);
        stored_pair("after auto", 5773, 5849);
        TEST_ASSERT_NOT_NULL_MESSAGE(strstr(say_last, how[k]), say_last);
        s_id[0] = 0x000203d9b0ull, s_st.have = 1, s_st.mhz[0] = 5773, s_st.mhz[1] = 5801,
        acq_command("store");
        stored_pair("a lock's pair", 5773, 5801);
        acq_command("chan");
        TEST_ASSERT_NOT_NULL_MESSAGE(strstr(say_last, how[k]),
                                     "the load result stays until the next boot");
        s_req = 0, ++s_gen;
    }
}

/* Cold start on a stored pair whose partner needs its own gain (measured: 5829 at index 82, its
 * lock channel 5773 at 73): 5829 heard only from 82, stored with that setting. The stored check
 * runs at it, no sweep; the lock channel's setting is back after it, and the hop seeds 5829 at 82
 */
static void test_loop_stored_gain(void)
{
    loop_reset(5773, 5829);
    s_st.off_hz = 0, s_st.mhz[0] = 5773, s_st.mhz[1] = 5829, s_st.cen[0] = s_st.cen[1] = 350,
    s_st.gl[1] = 82;
    weak_mhz = 5829, weak_g = 82;
    int64_t t0 = now_us;
    loop_run(3000000);
    int i = line_i("# PSEARCH", t0);
    snprintf(msg, sizeof(msg), "stored partner at its own gain: '%s', expected no sweep",
             i < 0 ? "none" : lines[i].s);
    TEST_ASSERT_EQUAL_INT_MESSAGE(-1, i, msg);
    expect_line("# PAIR 5773.35 5829.35", t0, t0 + 1000000, "stored partner at its own gain");
    unsigned n =
        hop_n[0] < 256 ? hop_n[0] : 256; /* hop channel A's settings: the check, then 5773's hops */
    snprintf(msg, sizeof(msg),
             "check at %u, then 5773 hopping at %u, partner seeded at %u; expected 82, 60, 82",
             n ? hop_g[0][0] : 0, n ? hop_g[0][n - 1] : 0, seed_last);
    TEST_ASSERT_TRUE_MESSAGE(n > 1 && hop_g[0][0] == 82 && hop_g[0][n - 1] == 60 && seed_last == 82,
                             msg);
}

/* `chan right` while the right group is silent (5801/5805 send header-only bursts, as in a test
 * tone slot without the centre channel; the left group 5773/5777 plays): the left group's bits say
 * left and the board switches to the right group on the header constants alone (header-only
 * evidence on the switch, the partner through # PROBE), checks it there (its header-only bursts'
 * bits: side=R) and hops 5801/5805 within 10 s; a lock that needs audio fails each switch and
 * leaves the board on the left group, muted */
static bool right_quiet(unsigned g, int64_t f, int64_t *s, ev_t *e)
{
    e->audio = !g;
    return true;
}

static void test_loop_side_header_only(void)
{
    sc_reset(5773, 5777), sym_lr();
    bar[2] = 5801, bar[3] = 5805, grp_us[1] = 55, s_chan = 2, sim_hook = right_quiet;
    int64_t t0 = now_us;
    loop_run(15000000);
    int i = line_i("# SIDE 580", t0);
    snprintf(msg, sizeof(msg),
             "silent right group: '%s' at %+lld us, expected side=R by=header within 10 s",
             i < 0 ? "none" : lines[i].s, i < 0 ? -1LL : (long long)(lines[i].t - t0));
    TEST_ASSERT_TRUE_MESSAGE(i >= 0 && lines[i].t - t0 < 10000000 && strstr(lines[i].s, "side=R") &&
                                 strstr(lines[i].s, "by=header"),
                             msg);
    snprintf(msg, sizeof(msg), "silent right group: hopping %u/%u, expected 5801/5805", s_hch[0],
             s_hch[1]);
    TEST_ASSERT_TRUE_MESSAGE(s_hch[0] + s_hch[1] == 5801 + 5805 && !acq_mute(), msg);
    TEST_ASSERT_EQUAL_UINT_MESSAGE(1, line_n("# SIDE 5773.35", t0, now_us),
                                   "silent right group: switched more than once");
}

/* The alias check on the switch to the other group takes header-only evidence, and still refuses an
 * 8 MHz image: the bar silent on 5805, its image 5797 13 dB weaker; locked on 5797 the check moves
 * to 5805 (twice the level), on 5805 it stays. Without the switch (stored pair elsewhere)
 * header-only bursts off the stored pair are no evidence */
static bool hush_hook(unsigned g, int64_t f, int64_t *s, ev_t *e);
static void test_alias_header_only(void)
{
    ev_t e;
    sim_reset(5805, 0);
    s_st.have = 3, s_st.off_hz = 0, sim_alias = true, sim_hook = hush_hook;
    tune_to(5805);
    TEST_ASSERT_TRUE_MESSAGE(wait_ev(s_gen, LOST_MS, &e, 5805, 0),
                             "header-only 5805: no burst"); /* the grid */
    TEST_ASSERT_EQUAL_UINT_MESSAGE(5805, dealias(s_gen, 5797, &e, true),
                                   "header-only image 5797: not moved to 5805");
    TEST_ASSERT_EQUAL_UINT_MESSAGE(5805, dealias(s_gen, 5805, &e, true),
                                   "header-only 5805: not kept");
    TEST_ASSERT_EQUAL_UINT_MESSAGE(0, dealias(s_gen, 5797, &e, false),
                                   "header-only image off the switch: locked");
}

/* Fresh header constants (`forget`), the bar sending one stream, U1 on the lower carrier of 5773
 * (the side test tone), the upper carrier header-only; partner 5785. The scan reaches 5771 first,
 * where the demodulated upper carrier is 5773's lower one: no header constants are learned there
 * (its lower carrier is empty) and nothing locks; at 5773 both carriers carry the burst, L is
 * learned from the lower header and the board locks 5773 (it used to learn that lower header as U
 * at 5771 and lock there) */
static int listing(const char *tag,
                   uint8_t *y) /* the first carrier of the listings marked tag, after the lead */
{
    char line[8192];
    int n = 0;
    for (int a = 0; a < 2 && !n; ++a) {
        FILE *f = fmemopen(s_lst[a], strlen(s_lst[a]), "r");
        while (f && !n && fgets(line, sizeof(line), f)) {
            char *k = strrchr(line, ' ');
            if (!strstr(line, tag) || !k) continue;
            memset(y, 0, 1024);
            for (n = 0; n < LEAD; ++n) y[n >> 2] |= (3 * n & 3) << (6 - 2 * (n & 3));
            for (++k; *k >= '0' && *k <= '3' && n < 4096; ++k, ++n)
                y[n >> 2] |= (*k - '0') << (6 - 2 * (n & 3));
        }
        if (f) fclose(f);
    }
    return n;
}

static void sym_init(void)
{
    static uint8_t u[1024];
    int h = LEAD + 28 + 25 + 36, nu = listing("U rms", u); /* h: segment 0's first symbol */
    n_lo = listing("L rms", sym_lo);
    TEST_ASSERT_TRUE(n_lo > h && nu > h + 264);
    memcpy(sym_lo_h, sym_lo, sizeof(sym_lo)), n_lo_h = h - 36 + 40; /* header only */
    memcpy(sym_hi, u, sizeof(u)), n_hi = n_lo_h;
    memcpy(sym_hi_a, u, sizeof(u)), n_hi_a = nu;
    for (n_lo = h; n_lo < nu; ++n_lo) /* L header, the U line's segments */
        sym_lo[n_lo >> 2] = (sym_lo[n_lo >> 2] & ~(3 << (6 - 2 * (n_lo & 3)))) |
                            (symk(u, n_lo) << (6 - 2 * (n_lo & 3)));
    sym_group(2); /* the listing's 01 would read as the third group: 10 */
}

/* group bits g (header bits 36-37) into the lower carrier's listings: symbol 18 of the header
 * carries bits 36 and 37 */
static void sym_group(unsigned g)
{
    int p = LEAD + 28 + 25 + 18, at;
    uint64_t h;
    for (unsigned x = 0; x < 4; ++x) {
        for (int k = 0; k < 2; ++k) {
            uint8_t *y = k ? sym_lo_h : sym_lo;
            y[p >> 2] ^= x << (6 - 2 * (p & 3));
        }
        acq_decode(sym_lo, n_lo, &h, &at);
        if ((h >> 2 & 3) == g) return;
        for (int k = 0; k < 2; ++k) {
            uint8_t *y = k ? sym_lo_h : sym_lo;
            y[p >> 2] ^= x << (6 - 2 * (p & 3));
        }
    }
    TEST_FAIL_MESSAGE("group bits not settable");
}

/* The group bits of the lower header decide the side within the side check (by=header), with
 * header-only bursts too: right bits (11) on the bar's only group, `chan right`: side=R by=header,
 * no switch; left bits (10) with `chan left`: side=L */
static void test_loop_side_header(void)
{
    static const struct {
        unsigned g, chan;
        bool audio;
        char side;
    } k[] = {{3, 2, true, 'R'}, {2, 1, true, 'L'}, {2, 1, false, 'L'}};
    for (unsigned i = 0; i < 3; ++i) {
        sym_init(), sym_group(k[i].g);
        loop_reset(5773, 5777);
        s_st.have = 0, s_id[0] = s_id[1] = 0, sim_sym = true, s_demod = true, s_chan = k[i].chan;
        if (!k[i].audio) /* header only: nothing to learn the header constants from, they are known
                          */
            s_st.have = 3, s_id[0] = 0x000203d9b0ull & s_mask[0], s_id[1] = 0x804003c030ull,
            s_st.off_hz = 0, s_st.mhz[0] = 5773, s_st.mhz[1] = 5777,
            s_st.cen[0] = s_st.cen[1] = 350; /* and the pair */
        quiet_until = k[i].audio ? 0 : INT64_MAX, sim_hook = quiet_hook;
        int64_t t0 = now_us;
        loop_run(6000000);
        s_demod = false;
        int j = line_i("# SIDE 5773.35", t0);
        snprintf(msg, sizeof(msg), "group bits %u%s: '%s', expected side=%c by=header", k[i].g,
                 k[i].audio ? "" : ", header only", j < 0 ? "none" : lines[j].s, k[i].side);
        TEST_ASSERT_TRUE_MESSAGE(
            j >= 0 && lines[j].s[strlen("# SIDE 5773.35 other=0 dt=0 side=")] == k[i].side &&
                strstr(lines[j].s, "by=header") && !strstr(lines[j].s, "other=58"),
            msg);
        TEST_ASSERT_EQUAL_INT_MESSAGE(-1, line_at("# LOCK 5801", t0), "group bits: switched group");
    }
}

/* Relock after a loss (`chan right`, the right group alone on the air, its bits 11 in every frame):
 * the first check says right by the header; the bar re-plans both channels at once (5773/5777 to
 * 5801/5809), the pair is lost, the relock lands on a group not checked yet and its group bits
 * decide again: side=R by=header, hopping 5801/5809, playing */
static void test_loop_side_relock(void)
{
    sym_init(), sym_group(3);
    sc_reset(5773, 5777);
    s_id[0] = 0x000203d9b0ull & s_mask[0], s_id[1] = 0x804003c030ull, sim_sym = s_demod = true,
    s_chan = 2;
    sc.move = 4000000, sc.moved[0] = 5801, sc.moved[1] = 5809;
    int64_t t0 = now_us;
    loop_run(15000000);
    int i = line_i("# SIDE 5773.35", t0);
    TEST_ASSERT_TRUE_MESSAGE(i >= 0 && strstr(lines[i].s, "side=R") &&
                                 strstr(lines[i].s, "by=header"),
                             "right group: first check not side=R by=header");
    int64_t m = pair_t + sc.move,
            lost = expect_line("# LOST", m, m + FADE_MS * 1000LL + 10000, "re-plan of both");
    i = line_i("# SIDE 580", lost);
    snprintf(msg, sizeof(msg),
             "relock after the re-plan: '%s' at %+lld us from the LOST, expected side=R by=header",
             i < 0 ? "none" : lines[i].s, i < 0 ? -1LL : (long long)(lines[i].t - lost));
    TEST_ASSERT_TRUE_MESSAGE(
        i >= 0 && strstr(lines[i].s, "side=R") && strstr(lines[i].s, "by=header"), msg);
    snprintf(msg, sizeof(msg), "relock: hopping %u/%u, mute %d, expected 5801/5809 playing",
             s_hch[0], s_hch[1], acq_mute());
    TEST_ASSERT_TRUE_MESSAGE(s_hch[0] + s_hch[1] == 5801 + 5809 && s_side == 2 && !acq_mute(), msg);
}

/* ---- The bar's third group (5865/5871, group bits 01 only, L1 and U1): never a feed, never a
 * partner ---- */

/* group bits per burst: group 0 the left group with the subwoofer (the nine-frame cycle: 10 on the
 * start step and the last two steps, 01 on the first two), group 1 the right group (11), group 2
 * the third group (01) */
static unsigned gb_cycle(unsigned g, int64_t f)
{ return g == 1 ? 3 : g == 2 || (f % 9 >= 1 && f % 9 <= 4) ? 1 : 2; }

static void sym_lr(void)
{
    sym_init();
    s_id[0] = 0x000203d9b0ull & s_mask[0], s_id[1] = 0x804003c030ull, sim_sym = s_demod = true,
    gb_fn = gb_cycle;
}

static void third_reset(void) /* header constants known, both carriers as symbols, `chan left`;
                                 three groups on the air */
{
    loop_reset(5801, 5809), sym_lr();
    s_st.off_hz = 0, bar[4] = 5865, bar[5] = 5871, grp_us[2] = 900, s_chan = 1;
}

/* no side check on a third-group channel says left, and the board ends on the wanted pair, playing
 */
static void third_expect(const char *what, int64_t t0, unsigned a, unsigned b)
{
    for (unsigned i = 0; i < nlines; ++i) {
        snprintf(msg, sizeof(msg), "%s: '%s'", what, lines[i].s);
        TEST_ASSERT_FALSE_MESSAGE(lines[i].t >= t0 &&
                                      (!strncmp(lines[i].s, "# SIDE 5865", 11) ||
                                       !strncmp(lines[i].s, "# SIDE 5871", 11)) &&
                                      strstr(lines[i].s, "side=L"),
                                  msg);
    }
    if (!a) return;
    snprintf(msg, sizeof(msg), "%s: hopping %u/%u, mute %d, expected %u/%u playing", what, s_hch[0],
             s_hch[1], acq_mute(), a, b);
    TEST_ASSERT_TRUE_MESSAGE(s_hch[0] + s_hch[1] == a + b && s_side == 1 && !acq_mute(), msg);
}

/* The pair stored is the third group's (a relock or a boot lands there first, the bursts strong,
 * with audio), the left group 5801/5809 and the right group 5773/5777 on the air, `chan left`: the
 * side check on 5865 must not say left (its group bits read 01 in every frame); the third group is
 * rejected and the board plays the left pair */
static void test_loop_third_stored(void)
{
    third_reset();
    bar[2] = 5773, bar[3] = 5777, grp_us[1] = 55, s_st.mhz[0] = 5865, s_st.mhz[1] = 5871;
    s_st.cen[0] = s_st.cen[1] = 350;
    int64_t t0 = now_us;
    loop_run(25000000);
    s_demod = false;
    third_expect("third group stored", t0, 5801, 5809);
    TEST_ASSERT_TRUE_MESSAGE(line_at("# THIRD 5865.35", t0) > 0,
                             "third group stored: no # THIRD 5865.35 line");
}

/* Only the third group in range (the stored pair 5871/5865, the main groups out of reach), `chan
 * left`: its feed has no L0 and would be silent. The board must never report side L there: it keeps
 * searching, muted */
static void test_loop_third_alone(void)
{
    third_reset();
    bar[0] = bar[1] = 0, s_st.mhz[0] = 5871, s_st.mhz[1] = 5865, s_st.cen[0] = s_st.cen[1] = 350;
    int64_t t0 = now_us;
    loop_run(15000000);
    s_demod = false;
    third_expect("third group alone", t0, 0, 0);
    TEST_ASSERT_TRUE_MESSAGE(line_at("# THIRD 5871.35", t0) > 0,
                             "third group alone: no # THIRD 5871.35 line");
    TEST_ASSERT_TRUE_MESSAGE(acq_mute() && mute_last >= stop_t - 1000000,
                             "third group alone: not muted");
}

/* The partner sweep from the left group's 5801 (cold start, no stored pair): the third group sits
 * 20 us after the left group in the frame, so its 5871 passes one frame off 5801 too, with audio
 * and a lower phase error than the true partner 5809. 5871 must not become the partner (its group
 * bits read 01 only) */
static bool third_clean(unsigned g, int64_t f, int64_t *s, ev_t *e)
{ return e->q = g == 2 ? 8 : e->q, true; }

static void test_loop_third_partner(void)
{
    third_reset();
    grp_us[2] = 20, sim_hook = third_clean;
    int64_t t0 = now_us;
    loop_run(12000000);
    s_demod = false;
    int i = line_i("# PAIR 5801.35", t0);
    snprintf(
        msg, sizeof(msg),
        "partner sweep with the third group 20 us later: '%s', expected # PAIR 5801.35 5809.35",
        i < 0 ? "none" : lines[i].s);
    TEST_ASSERT_TRUE_MESSAGE(i >= 0 && !strncmp(lines[i].s, "# PAIR 5801.35 5809.35", 22), msg);
    third_expect("third group as partner", t0, 5801, 5809);
}

/* The left group's group bits over the subwoofer's nine-frame cycle: one channel sees 10 and 01 in
 * turn (01 in runs of up to 2, up to 8 in the recordings where bursts were lost), the third group
 * 01 only. The vote: 4 of 10 (a 01 between them breaks nothing) say left; THIRD_N 01 in a row
 * without a 10 or 11 say the third group. And the left group alone on the air, `chan left`: its
 * first side check says left by the header, no # THIRD */
static void test_loop_left_cycle(void)
{
    unsigned st = 0, d = 0, k = 0;
    for (int64_t f = 0; !d && f < 200; f += 2, ++k) d = acq_vote(&st, gb_cycle(0, f) == 1 ? 3 : 1);
    snprintf(msg, sizeof(msg),
             "left cycle on one channel: decided %u after %u votes, expected 1 within 9", d, k);
    TEST_ASSERT_TRUE_MESSAGE(d == 1 && k <= 9, msg);
    static const int run8[] = {1, 3, 1, 3, 3, 1, 3, 3, 3,
                               3, 3, 3, 3, 3, 1, 3, 1, 1}; /* 05_volume_1, 5801: 8 of 01 */
    st = 0, d = 0;
    for (unsigned i = 0; i < sizeof(run8) / sizeof(run8[0]); ++i) d = acq_vote(&st, run8[i]);
    TEST_ASSERT_EQUAL_UINT_MESSAGE(1, d, "left group with 8 of 01 in a row: not left");
    st = 0;
    for (k = 1; k <= THIRD_N; ++k)
        d = acq_vote(&st, 3), TEST_ASSERT_EQUAL_UINT(k < THIRD_N ? 0 : 3, d);
    TEST_ASSERT_EQUAL_UINT_MESSAGE(3, acq_vote(&st, 1), "third group: decided, kept");
    third_reset();
    bar[4] = bar[5] = 0;
    int64_t t0 = now_us;
    loop_run(8000000);
    s_demod = false;
    int i = line_i("# SIDE 580", t0);
    snprintf(msg, sizeof(msg), "left group alone: '%s', expected side=L by=header",
             i < 0 ? "none" : lines[i].s);
    TEST_ASSERT_TRUE_MESSAGE(
        i >= 0 && strstr(lines[i].s, "side=L") && strstr(lines[i].s, "by=header"), msg);
    TEST_ASSERT_EQUAL_INT_MESSAGE(-1, line_at("# THIRD", t0),
                                  "left group alone: rejected as the third group");
    third_expect("left group alone", t0, 5801, 5809);
}

static void test_loop_learn_centre(void)
{
    sym_init();
    loop_reset(5773, 5785);
    s_st.have = 0, s_id[0] = s_id[1] = 0, sim_sym = true, s_demod = true;
    int64_t t0 = now_us;
    loop_run(6000000);
    s_demod = false;
    TEST_ASSERT_EQUAL_INT64_MESSAGE(-1, line_at("# LOCK 5771", t0),
                                    "U on the lower carrier: locked 2 MHz under 5773");
    expect_line("# LOCK 5773.35", t0, t0 + 3000000,
                "U on the lower carrier, fresh header constants");
    snprintf(msg, sizeof(msg), "learned have=%u L=%010llx, expected L only, %010llx", s_st.have,
             (unsigned long long)s_id[0], 0x000203d9b0ull & s_mask[0]);
    TEST_ASSERT_TRUE_MESSAGE(s_st.have == 1 && s_id[0] == (0x000203d9b0ull & s_mask[0]), msg);
}

/* `chan left` while stored on the right group, audio only on the left group (the test tones' top
 * rear L slot): the header-only bursts of its own group say right, the check finds the other group
 * and switches: the board hops 5773/5777 with side=L within 10 s */
static void test_loop_side_other_audio(void)
{
    sc_reset(5773, 5777), sym_lr();
    bar[2] = 5801, bar[3] = 5805, grp_us[1] = 55, s_chan = 1, sim_hook = right_quiet;
    s_st.mhz[0] = 5801, s_st.mhz[1] = 5805;
    int64_t t0 = now_us;
    loop_run(15000000);
    int i = line_i("# SIDE 580", t0);
    snprintf(msg, sizeof(msg), "quiet right group: '%s', expected side=R by=header",
             i < 0 ? "none" : lines[i].s);
    TEST_ASSERT_TRUE_MESSAGE(
        i >= 0 && strstr(lines[i].s, "side=R") && strstr(lines[i].s, "by=header"), msg);
    i = line_i("# SIDE 577", t0);
    snprintf(msg, sizeof(msg), "left group: '%s' at %+lld us, expected side=L within 10 s",
             i < 0 ? "none" : lines[i].s, i < 0 ? -1LL : (long long)(lines[i].t - t0));
    TEST_ASSERT_TRUE_MESSAGE(i >= 0 && lines[i].t - t0 < 10000000 && strstr(lines[i].s, "side=L"),
                             msg);
    TEST_ASSERT_TRUE_MESSAGE(s_hch[0] + s_hch[1] == 5773 + 5777 && !acq_mute(),
                             "not playing the left pair");
}

/* `forget` (console task) while a verified pair waits for its deferred store (auto, playing since
 * the pair, 10 s): the pair is erased from NVS and stays erased; the lock loop ends on the request
 * and must not store the pending copy */
static void forget_now(void) { acq_command("forget"); }

static void test_loop_forget_pending(void)
{
    sc_reset(5809, 5801);
    s_st.autom = 1, sim_at = now_us + 12000000,
    sim_at_fn = forget_now; /* the pair at about 0.2 s: 5 s verified, pending */
    loop_run(15000000);
    TEST_ASSERT_TRUE_MESSAGE(line_at("# OK acq", 0) > 0, "forget: no reply");
    store_t st = {0};
    memcpy(&st, nvs_acq, nvs_n < sizeof(st) ? nvs_n : sizeof(st));
    snprintf(msg, sizeof(msg),
             "forget while a verified pair waited for its store: NVS holds %u/%u (auto %u) again",
             st.mhz[0], st.mhz[1], st.autom);
    TEST_ASSERT_EQUAL_UINT_MESSAGE(0, nvs_n, msg);
}

/* The hop grid's anchor (hop_anchor, the lock loop and the probe) with the bar's header-only bursts
 * on 5773 in the partner's frames (sim_between), taken right after one of 5773's own bursts, so the
 * next burst there is one between: the anchor must be the own (audio) burst after it, and the pair
 * then hops with every burst a hit; anchored on the one between, the slots sat on the wrong frames.
 * In a pause (no audio anywhere) the header-only burst is taken */
static bool hush_hook(unsigned g, int64_t f, int64_t *s, ev_t *e) { return e->audio = false, true; }

static void test_hop_anchor(void)
{
    ev_t e;
    unsigned got[2];
    sim_reset(5773, 5849);
    sim_between = true, s_st.off_hz = 0;
    tune_to(5773);
    while (wait_ev(s_gen, LOST_MS, &e, 5773, 0) && !e.audio) {}
    int64_t t = e.t_us;
    TEST_ASSERT_TRUE_MESSAGE(hop_anchor(s_gen, 5773, &e), "hop anchor: no burst");
    snprintf(msg, sizeof(msg),
             "hop anchor %lld us after an own burst, audio=%d: expected the next own one (9040 us)",
             (long long)(e.t_us - t), e.audio);
    TEST_ASSERT_TRUE_MESSAGE(e.audio && e.t_us - t > 9000 && e.t_us - t < 9100, msg);
    hop_start(5773, 5849, e.t_us);
    memset(sent, 0, sizeof(sent)), memset(heard, 0, sizeof(heard)), nerr = 0, got[0] = got[1] = 0;
    for (int64_t end = now_us + 2000000; now_us < end;)
        if (wait_ev(s_gen, (end - now_us) / 1000 + 1, &e, 0, 0))
            hop_track(&e), ++got[e.mhz == 5849];
    hop_stop();
    snprintf(msg, sizeof(msg), "hopping from the anchor, 2 s: hits %u,%u, expected 221 each",
             got[0], got[1]);
    TEST_ASSERT_TRUE_MESSAGE(got[0] >= 219 && got[1] >= 219, msg);

    sim_reset(5773, 5849);
    sim_between = true, s_st.off_hz = 0, sim_hook = hush_hook;
    tune_to(5773);
    int64_t t0 = now_us;
    TEST_ASSERT_TRUE_MESSAGE(hop_anchor(s_gen, 5773, &e) && !e.audio,
                             "hop anchor in a pause: no header-only burst");
    snprintf(msg, sizeof(msg), "hop anchor in a pause after %lld us, expected 0.5 s",
             (long long)(now_us - t0));
    TEST_ASSERT_INT64_WITHIN_MESSAGE(20000, 500000, now_us - t0, msg);
}

/* The bar silent from the pair on (header-only bursts, both channels at the full rate, auto): the
 * pair is verified on the hit rate and stored 5 s after the pair, in a second without audio; it
 * waited for 5 s of audio on both channels */
static void test_loop_store_silent(void)
{
    sc_reset(5809, 5801);
    s_st.autom = 1, sc.pause0 = 0, sc.pause1 = INT64_MAX / 2;
    loop_run(12000000);
    no_store_in_play("silent bar");
    snprintf(msg, sizeof(msg),
             "silent bar: %u stores, the first %+lld us after the pair, expected one at 5-7 s",
             flash_n, (long long)(flash_t - pair_t));
    TEST_ASSERT_TRUE_MESSAGE(
        flash_n == 1 && flash_t - pair_t >= 5000000 && flash_t - pair_t <= 7000000, msg);
    stored_pair("silent bar", 5809, 5801);
}

/* Continuous music with a 0.3 s gap 40 s after the pair (Spotify's repeat): the verified pair is
 * stored in the gap, once no audio came for 100 ms, and never while audio plays; it waited for a
 * whole second without audio, which continuous music never left */
static void test_loop_store_gap(void)
{
    sc_reset(5809, 5801);
    s_st.autom = 1, sc.pause0 = 40000000, sc.pause1 = 40300000;
    loop_run(45000000);
    no_store_in_play("music with a gap");
    snprintf(
        msg, sizeof(msg),
        "music with a 0.3 s gap: %u stores, the first %+lld us after the gap's start, expected "
        "one at 100-150 ms",
        flash_n, (long long)(flash_t - pair_t - sc.pause0));
    TEST_ASSERT_TRUE_MESSAGE(flash_n == 1 && flash_t - pair_t - sc.pause0 >= 100000 &&
                                 flash_t - pair_t - sc.pause0 <= 150000,
                             msg);
    stored_pair("music with a gap", 5809, 5801);
}

/* Carrier follow (car 4): the stream on the lower carrier, then moved to the upper (one burst with
 * both demodulated, one move), a burst without it anywhere (both demodulated, no move), a burst too
 * late for the second carrier (only the first), then back on the lower */
static void test_carrier_follow(void)
{
    unsigned car = 0;
    uint32_t sw = 0;
    TEST_ASSERT_FALSE_MESSAGE(cf_step(&car, &sw, 0, true, true),
                              "stream on the followed carrier: the other demodulated");
    TEST_ASSERT_TRUE_MESSAGE(cf_step(&car, &sw, 0, false, true),
                             "stream missing: the other carrier not demodulated");
    TEST_ASSERT_FALSE(cf_step(&car, &sw, 1, true, true));
    TEST_ASSERT_TRUE_MESSAGE(car == 1 && sw == 1,
                             "stream found on the upper carrier: not followed");
    TEST_ASSERT_FALSE(cf_step(&car, &sw, 1, true, true));
    TEST_ASSERT_TRUE(cf_step(&car, &sw, 1, false, true));
    TEST_ASSERT_FALSE(cf_step(&car, &sw, 0, false, true));
    TEST_ASSERT_TRUE_MESSAGE(car == 1 && sw == 1, "stream on neither carrier: moved");
    TEST_ASSERT_FALSE_MESSAGE(cf_step(&car, &sw, 1, false, false),
                              "no time left: the other carrier demodulated");
    TEST_ASSERT_TRUE(cf_step(&car, &sw, 1, false, true));
    TEST_ASSERT_FALSE(cf_step(&car, &sw, 0, true, true));
    TEST_ASSERT_TRUE_MESSAGE(car == 0 && sw == 2, "stream back on the lower carrier: not followed");
}

/* Other-group search with images (`chan right`, the left group 5773/5777 stored, the right group
 * 5801/5805 55 us later): each burst is also heard 8 MHz away as its image (audio, q 14 deg) at
 * twice the level of the true channel's (as measured on air: OSEARCH took 5793, 5797, 5803 and 5805
 * at q 50-60). The search must take the right group's own channel. (The partner sweep there keeps
 * its rule and may take an image this bright; the repair catches it) */
static void test_loop_other_image(void)
{
    sc_reset(5773, 5777);
    bar[2] = 5801, bar[3] = 5805, grp_us[1] = 55, sim_alias = true, s_chan = 2, alias_pk = 640;
    int64_t t0 = now_us;
    loop_run(4000000);
    int i = line_i("# OSEARCH", t0);
    snprintf(msg, sizeof(msg),
             "other-group search with brighter images: '%s', expected 5801 or 5805",
             i < 0 ? "none" : lines[i].s);
    TEST_ASSERT_TRUE_MESSAGE(i >= 0 && (!strncmp(lines[i].s, "# OSEARCH 5801.35", 17) ||
                                        !strncmp(lines[i].s, "# OSEARCH 5805.35", 17)),
                             msg);
}

/* Each side's last pair over a reboot (auto, `chan right`): the left group 5773/5777 stored, the
 * switch to the right group 5801/5805 is verified and stored (deferred, not while audio plays) with
 * both sides' pairs. After a restart with `chan left` the board starts on the left pair, as
 * test_loop_side_back without the reboot: side=L within 3 s, no other-group sweep (from the right
 * group's stored pair it took about 4 s, OSEARCH and PSEARCH) */
static void test_loop_side_boot(void)
{
    sc_reset(5773, 5777), sym_lr();
    bar[2] = 5801, bar[3] = 5805, grp_us[1] = 55, s_chan = 2, s_st.autom = 1;
    loop_run(20000000);
    no_store_in_play("side pairs stored");
    store_t st = {0};
    memcpy(&st, nvs_acq, nvs_n < sizeof(st) ? nvs_n : sizeof(st));
    snprintf(msg, sizeof(msg),
             "stored side pairs L %d/%d R %d/%d (blob %u bytes), expected 5773/5777, 5801/5805",
             st.gp[0][0], st.gp[0][1], st.gp[1][0], st.gp[1][1], (unsigned)nvs_n);
    TEST_ASSERT_TRUE_MESSAGE(nvs_n == sizeof(st) && st.gp[0][0] + st.gp[0][1] == 5773 + 5777 &&
                                 st.gp[1][0] + st.gp[1][1] == 5801 + 5805,
                             msg);
    memset(&s_st, 0x5a, sizeof(s_st)), memset(s_id, 0, sizeof(s_id)),
        memset(s_pg, 0, sizeof(s_pg)); /* restart */
    memset(s_own, 0, sizeof(s_own)), s_side = s_by = s_gs[0] = s_gs[1] = 0;
    acq_init();
    TEST_ASSERT_EQUAL_MEMORY_MESSAGE(st.gp, s_st.gp, sizeof(st.gp), "side pairs after the restart");
    s_chan = 1, sim_log = true, nlines = 0;
    int64_t t0 = now_us;
    loop_run(6000000);
    int r = line_i("# SIDE 5773.35", t0);
    snprintf(
        msg, sizeof(msg),
        "chan left after a reboot: '%s' at %+lld us, OSEARCH %s, hopping %u/%u; expected side=L "
        "on 5773 within 3 s, no other-group sweep, 5773/5777",
        r < 0 ? "none" : lines[r].s, r < 0 ? -1LL : (long long)(lines[r].t - t0),
        line_i("# OSEARCH", t0) < 0 ? "none" : "ran", s_hch[0], s_hch[1]);
    TEST_ASSERT_TRUE_MESSAGE(r >= 0 && lines[r].t - t0 <= 3000000 && strstr(lines[r].s, "side=L") &&
                                 line_i("# OSEARCH", t0) < 0 &&
                                 s_hch[0] + s_hch[1] == 5773 + 5777 && s_side == 1,
                             msg);
}

/* AGC replays of recorded traces (each case notes its recording conditions). A burst of one hop
 * channel is coded lane * 10000 + index * 100 + reading (0.1 LSB in-burst rms, capped at 99),
 * negative when its decode failed (q 255).
 *
 * Gain response (measured hopping with the AGC off on the coarse lane, the median
 * reading per index, every 2 indices): centre 5797/5801 from 60, left 5829 from 68 and 5773
 * from 76. Unclipped an index moves the reading 0.93-0.99 dB; from about 58 clipping compresses it.
 * Lane 1 read as +6 indices, lane 2 as +10.4 to +12.3 (measured on the fine lanes); agc_move
 * assumes 6 dB a lane, +12 indices for lane 2 */
static const struct {
    unsigned mhz;
    int i0, n;
    double r[9];
} gain_resp[3] = {
    {5797, 60, 9, {19, 23.5, 30, 37.5, 47, 57.5, 66.5, 73.5, 79.5}},
    {5829, 68, 6, {21, 26, 33, 41, 52, 61}},
    {5773, 76, 4, {28, 35, 43, 53}},
};
#define GR_81 89 /* centre at 81 (`gain 81` before the AGC took over: 87-92) */

/* The replays' level model, from the centre's response: the reading at index x of a level read 19
 * at index 60 (below 60 unclipped, 0.96 dB an index; above 81 the last segment's slope), and back
 */
static double gr_pt(int k, double *x)
{ return *x = k < 9 ? 60 + 2 * k : 81, k < 9 ? gain_resp[0].r[k] : GR_81; }
static double gr_read(double x)
{
    double x0, x1, r0 = gr_pt(0, &x0), r1;
    if (x <= x0) return r0 * pow(10, (x - x0) * 0.048);
    for (int k = 1; k < 10; ++k, x0 = x1, r0 = r1)
        if (r1 = gr_pt(k, &x1), x <= x1 || k == 9) return r0 + (r1 - r0) * (x - x0) / (x1 - x0);
    return 0;
}
static double gr_index(double r)
{
    double x0, x1, r0 = gr_pt(0, &x0), r1;
    if (r <= r0) return x0 + log10((r < 1 ? 1 : r) / r0) / 0.048;
    for (int k = 1; k < 10; ++k, x0 = x1, r0 = r1)
        if (r1 = gr_pt(k, &x1), r <= r1 || k == 9) return x0 + (x1 - x0) * (r - r0) / (r1 - r0);
    return 0;
}

/* Replay of a recorded burst sequence through agc_move and agc_fold as gate.c runs them (agc_burst,
 * agc_done), from index g on lane l: set[i] the setting burst i is read at (index + lane *
 * GAIN_LANE), rd[i] its reading. Where the replay's setting is the recorded one the burst is taken
 * as recorded; elsewhere its level (the recorded reading at the recorded setting, through the
 * response above, a lane 6 indices) is read at the replay's setting: the coarse lane clips as
 * measured, a fine lane is unclipped up to 50 and folds above (read 55, failed) */
static void agc_replay(const int *b, int n, int g, unsigned l, int *set, int *rd)
{
    unsigned mem = 0, prev = 0, pgl = 0;
    for (int i = 0; i < n; ++i) {
        int v = abs(b[i]), rl = v / 10000, rg = v / 100 % 100, r = v % 100;
        bool failed = b[i] < 0;
        if (g != rg || (int)l != rl) {
            double x =
                (rl ? 60 + log10(r / 19.0) / 0.048 : gr_index(r)) - rg - 6 * rl + g + 6 * (int)l;
            double u = l ? 19 * pow(10, (x - 60) * 0.048) : gr_read(x);
            failed = (failed && (int)l == rl) || (l && u > 50),
            r = l && u > 50 ? 55 : (int)lround(u);
        }
        set[i] = g + l * GAIN_LANE, rd[i] = r;
        int g1 = g;
        unsigned l1 = agc_move(r, 54, l, &g1, 82, &mem);
        g1 = g1 > 82 ? 82 : g1 < 20 ? 20 : g1; /* gain_clamp, AGC_MIN 20 */
        if (agc_decoded(r, set[i], 2000, failed, &prev, &pgl, 54, &mem) && l1) l1 = 0, g1 = 82;
        g = g1, l = l1;
    }
}

/* A steady hop channel, AGC on: every setting change 2 indices (agc_step's smallest), after a
 * reading outside the band (46-62), the index within 2 of its median and on the coarse lane; the
 * number of steps */
static int agc_steady(const int *b, int n, const char *name)
{
    int set[300], rd[300], g0 = abs(b[0]) / 100 % 100, steps = 0, c[100] = {0}, med = 0, k = 0;
    agc_replay(b, n, g0, 0, set, rd);
    for (int i = 0; i < n; ++i) ++c[set[i] % GAIN_LANE];
    for (; k + c[med] <= n / 2; k += c[med++]) {}
    for (int i = 1; i < n; ++i) {
        int d = set[i] - set[i - 1];
        snprintf(msg, sizeof(msg), "%s burst %d: reading %d at %d, then %d (median %d)", name,
                 i - 1, rd[i - 1], set[i - 1], set[i], med);
        TEST_ASSERT_TRUE_MESSAGE(
            (!d || abs(d) == 2) && abs(set[i] - med) <= 2 && set[i] < GAIN_LANE, msg);
        TEST_ASSERT_TRUE_MESSAGE(!d || rd[i - 1] < 46 || rd[i - 1] > 62, msg);
        steps += d != 0;
    }
    printf("%s: %d bursts, %d steps, median index %d\n", name, n, steps, med);
    return steps;
}

/* Left 5829 (coarse lane, 77), AGC on, steady, 300 bursts, read with the gate's old
 * power taps (before gate_rules.h's taps 0, 9, 18, 27): readings 47-62, no step */
static const int steady_5829[300] = {
    7749, 7747, 7749, 7752, 7755, 7759, 7761, 7761, 7761, 7760, 7757, 7753, 7749, 7747, 7749, 7751,
    7755, 7759, 7761, 7762, 7762, 7760, 7757, 7754, 7748, 7749, 7748, 7751, 7754, 7757, 7760, 7762,
    7761, 7760, 7758, 7755, 7752, 7748, 7747, 7750, 7754, 7756, 7759, 7761, 7762, 7761, 7759, 7755,
    7751, 7748, 7747, 7749, 7752, 7757, 7759, 7761, 7762, 7761, 7759, 7756, 7752, 7750, 7747, 7749,
    7751, 7755, 7759, 7762, 7761, 7761, 7760, 7758, 7754, 7750, 7748, 7748, 7752, 7755, 7759, 7760,
    7762, 7762, 7761, 7758, 7754, 7751, 7749, 7748, 7751, 7753, 7757, 7760, 7762, 7762, 7760, 7758,
    7755, 7751, 7749, 7748, 7750, 7753, 7756, 7759, 7762, 7762, 7761, 7758, 7756, 7752, 7748, 7748,
    7749, 7753, 7755, 7759, 7761, 7762, 7761, 7759, 7756, 7753, 7749, 7747, 7749, 7752, 7756, 7759,
    7762, 7761, 7762, 7761, 7757, 7754, 7749, 7748, 7749, 7751, 7753, 7759, 7760, 7761, 7762, 7761,
    7757, 7754, 7751, 7748, 7747, 7750, 7753, 7757, 7760, 7761, 7761, 7761, 7759, 7756, 7751, 7749,
    7748, 7750, 7753, 7756, 7760, 7761, 7762, 7760, 7758, 7756, 7753, 7748, 7749, 7748, 7752, 7756,
    7758, 7762, 7762, 7761, 7760, 7757, 7753, 7750, 7748, 7748, 7751, 7754, 7759, 7761, 7761, 7762,
    7760, 7757, 7753, 7750, 7748, 7747, 7751, 7753, 7757, 7761, 7761, 7762, 7761, 7759, 7754, 7751,
    7749, 7748, 7750, 7753, 7757, 7759, 7762, 7761, 7762, 7759, 7756, 7752, 7749, 7747, 7748, 7752,
    7755, 7759, 7760, 7761, 7761, 7759, 7757, 7752, 7749, 7747, 7749, 7751, 7755, 7757, 7761, 7761,
    7760, 7759, 7757, 7754, 7750, 7747, 7748, 7751, 7755, 7758, 7761, 7762, 7761, 7761, 7758, 7756,
    7751, 7748, 7747, 7750, 7753, 7757, 7760, 7761, 7761, 7760, 7759, 7756, 7751, 7747, 7749, 7749,
    7752, 7756, 7760, 7761, 7762, 7760, 7759, 7756, 7752, 7749, 7747, 7749, 7752, 7757, 7758, 7762,
    7762, 7761, 7760, 7757, 7752, 7749, 7747, 7748, 7750, 7754, 7759, 7760,
};

static void test_agc_replay_steady(void)
{ TEST_ASSERT_EQUAL_INT(0, agc_steady(steady_5829, 300, "5829 steady")); }

/* The old taps' swing: centre 5797 at 69-70, AGC on. The taps sat on 2 of a symbol's 8
 * phases while the bar's clock walked through them (fixed in gate_rules.h, taps 0, 9, 18, 27), so
 * the reading swung at about 9.5 Hz while the received level stood still: 49-63 (p5-p95, 2.2 dB)
 * at 70. On it the AGC of then dithered 69-70, 44 one-index steps in 300 bursts, one every 7 (the
 * swing's period 12). Without the one-index rule each step is 2 (68-72, within 2 of the median);
 * their number is set by the swing, one at each crest and trough, so it stays
 * 44. The swing went with the taps (test_agc_dither: no step at a steady level) */
static const int swing_5797[300] = {
    7060, 7063, 6958, 6957, 6955, 6951, 6948, 6945, 7049, 7051, 7054, 7058, 7061, 7063, 6957, 6956,
    6954, 6950, 6946, 6945, 7049, 7052, 7057, 7060, 7062, 7063, 6957, 6955, 6952, 6948, 6946, 6944,
    7050, 7054, 7058, 7061, 7062, 7063, 6956, 6954, 6950, 6946, 6944, 7049, 7052, 7057, 7060, 7061,
    7063, 6958, 6956, 6953, 6949, 6946, 6945, 7051, 7053, 7058, 7060, 7062, 7063, 6957, 6955, 6952,
    6947, 6945, 7049, 7050, 7055, 7058, 7062, 7062, 7062, 7061, 7058, 7055, 7052, 7048, 7049, 7052,
    7056, 7060, 7063, 6958, 6959, 6955, 6952, 6948, 6945, 7049, 7050, 7055, 7058, 7061, 7062, 7063,
    6957, 6953, 6951, 6947, 6944, 7049, 7053, 7056, 7059, 7062, 7063, 6958, 6955, 6953, 6949, 6945,
    7050, 7051, 7053, 7057, 7061, 7062, 7063, 6957, 6954, 6951, 6948, 6945, 7049, 7052, 7054, 7059,
    7062, 7062, 7062, 7061, 7058, 7055, 7050, 7049, 7050, 7053, 7057, 7061, 7062, 7062, 7062, 7060,
    7057, 7052, 7049, 7049, 7052, 7055, 7058, 7061, 7063, 6957, 6956, 6954, 6949, 6946, 6944, 7050,
    7053, 7057, 7060, 7062, 7063, 6957, 6955, 6952, 6948, 6945, 7049, 7051, 7055, 7059, 7061, 7063,
    6957, 6956, 6954, 6951, 6946, 6944, 7049, 7052, 7056, 7060, 7062, 7063, 6957, 6956, 6952, 6949,
    6945, 7048, 7050, 7053, 7058, 7061, 7062, 7063, 6957, 6953, 6951, 6948, 6945, 7049, 7052, 7056,
    7059, 7061, 7063, 6956, 6956, 6953, 6949, 6946, 6944, 7050, 7053, 7058, 7060, 7062, 7063, 6957,
    6955, 6952, 6949, 6945, 7049, 7051, 7054, 7058, 7061, 7062, 7063, 6955, 6953, 6949, 6946, 6944,
    7051, 7053, 7057, 7060, 7062, 7063, 6957, 6955, 6953, 6948, 6945, 7048, 7051, 7054, 7058, 7061,
    7062, 7063, 6956, 6954, 6951, 6946, 6945, 7049, 7052, 7056, 7059, 7061, 7063, 6957, 6955, 6953,
    6949, 6946, 6945, 7051, 7054, 7058, 7060, 7063, 6958, 6956, 6955, 6952, 6947, 6945, 7048, 7052,
    7056, 7059, 7061, 7062, 7061, 7061, 7057, 7054, 7051, 7049, 7050, 7053,
};

static void test_agc_replay_swing(void)
{
    int c[100] = {0}, h[100] = {0}, m = 0, n = 0, k = 0, lo = 0, hi = 0;
    for (int i = 0; i < 300; ++i) ++c[abs(swing_5797[i]) / 100 % 100];
    for (int g = 0; g < 100; ++g) m = c[g] > c[m] ? g : m;
    for (int i = 0; i < 300; ++i) /* the readings at the index most bursts were read at */
        if (abs(swing_5797[i]) / 100 % 100 == m) ++h[abs(swing_5797[i]) % 100], ++n;
    for (int v = 0; v < 100; ++v)
        lo = k <= n / 20 ? v : lo, k += h[v], hi = k < n * 19 / 20 ? v + 1 : hi;
    double sw = 20 * log10((double)hi / lo);
    printf("5797, old taps: readings %d-%d (p5-p95) at index %d, %.1f dB\n", lo, hi, m, sw);
    TEST_ASSERT_TRUE(sw > 1.8 && sw < 3.2);
    TEST_ASSERT_EQUAL_INT(44, agc_steady(swing_5797, 300, "5797 swing"));
}

/* A music pause, centre 5797, per hop: agc_ramp, then the slot's burst (a reading: audio, agc_move;
 * -1: a silence frame, 64 us, header only, N = 0; 0: empty). reset: a silence frame clears the
 * empty count (acq.c, since f2bb2ee); set[i] the index of slot i. A reading recorded at index
 * rec(i) is read at the replay's index through the centre's response (gr_read). After that change:
 * 18 audio bursts, 55 silence frames, audio again; recorded 71 at slots 0 and 7-11, else 70
 * (one-index steps). Before it: 11 audio bursts and 55 silence frames, recorded 69, 69, 70 x 6, 69
 * x 5, then the ramp from the third silence frame: 75, 81, 82 to the end; the first audio bursts
 * after it read 83-90 at 82 and failed. Its silence frames read 45-47 at 68-69 and decoded (the
 * later ones at 82 clipped); the replay takes all as decoded. The audio parts now step 2 and more
 * (agc_step), so their indices differ from the recorded ones by up to 2; the ramp and its reset do
 * not depend on that */
static void pause_run(const int *s, int n, int g, bool reset, int *set, int (*rec)(int))
{
    unsigned empty = 0, mem = 0;
    for (int i = 0; i < n; ++i) {
        int r = agc_ramp(&empty, g, 82);
        set[i] = g = r >= 0 ? r : g;
        if (s[i] > 0) {
            int v = g == rec(i) ? s[i] : (int)lround(gr_read(gr_index(s[i]) - rec(i) + g));
            empty = 0, agc_move(v, 54, 0, &g, 82, &mem), g = g > 82 ? 82 : g;
        } else if (s[i] < 0 && reset) empty = 0;
    }
}
static int rec_after(int i) { return i == 0 || (i >= 7 && i <= 11) ? 71 : 70; }
static int rec_before(int i)
{ return i < 2 || (i >= 8 && i <= 12) ? 69 : i < 8 ? 70 : i == 13 ? 75 : i == 14 ? 81 : 82; }
static const int pause_after[89] = {
    64, 58, 57, 55, 53, 48, 45, 50, 52, 56, 59, 63, 58, 58, 58, 56, 53, 49, -1, -1, -1, -1, -1,
    -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,
    -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,
    -1, -1, -1, -1, 60, 59, 59, 58, 54, 51, 48, 47, 48, 51, 55, 57, 60, 60, 60, 58,
};
static const int pause_before[66] = {
    48, 45, 50, 49, 54, 56, 59, 63, 57, 58, 55, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,
    -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,
    -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,
};
static void test_agc_replay_pause(void)
{
    int set[89];
    pause_run(pause_after, 89, 71, true, set, rec_after);
    for (int i = 0; i < 89; ++i) {
        snprintf(msg, sizeof(msg), "after: slot %d (%d) at %d", i, pause_after[i], set[i]);
        TEST_ASSERT_INT_WITHIN_MESSAGE(2, rec_after(i), set[i],
                                       msg); /* the music: within 2 of the recorded */
        if (i > 18 && i <= 73)
            TEST_ASSERT_EQUAL_INT_MESSAGE(set[18], set[i], msg); /* the pause: held */
    }
    pause_run(pause_after, 89, 71, false, set,
              rec_after); /* the old rule: from the third silence frame up 6 a hop */
    TEST_ASSERT_TRUE(set[20] == set[19] + 6 && set[21] == (set[19] + 12 > 82 ? 82 : set[19] + 12) &&
                     set[72] == 82);
    pause_run(pause_before, 66, 69, false, set, rec_before);
    for (int i = 0; i < 66; ++i) {
        int w = i < 13                                  ? rec_before(i)
                : i < 15 && set[12] + 6 * (i - 12) < 82 ? set[12] + 6 * (i - 12)
                                                        : 82;
        snprintf(msg, sizeof(msg), "before, old rule: slot %d (%d) at %d, recorded %d", i,
                 pause_before[i], set[i], rec_before(i));
        TEST_ASSERT_INT_WITHIN_MESSAGE(i < 13 ? 2 : 0, w, set[i], msg);
    }
    pause_run(pause_before, 66, 69, true, set,
              rec_before); /* the same pause now: held where the music left it */
    for (int i = 11; i < 66; ++i) TEST_ASSERT_EQUAL_INT(set[11], set[i]);
}

/* A fade on the fine lanes and back: left 5829 (AGC on, an earlier firmware: its
 * decisions differ from the replay's from burst 130). Lane 1 at 77 sinks from 28 to 16, the top,
 * lane 2 at 80, where every burst failed (all 302 of the recording's lane-2 bursts at 18-34 failed;
 * another recording's lane 2 lost 20 %), and the coarse lane at the top read 8-14, failed too. The
 * replay's lane changes as decided now, (burst, lane): each lane-2 exit at a failed 35 (band top +
 * 1, the swing's crest at the old taps) is taken as a fold, to the coarse lane at the top, whose
 * failed burst there ends the fold memory, and the fine lane is entered again 2 bursts later */
static const int fade_5829[340] = {
    -17723, 17723,  -17723, 17724,  17724,  -17725, 17724,  17724,  -17724, 17724,  17724,  -17723,
    17722,  17722,  17722,  17722,  17723,  17724,  17725,  17726,  17728,  17728,  17728,  -17727,
    17725,  17724,  -17722, 17721,  -17720, 17719,  17719,  -17719, 17719,  17719,  -17720, 17720,
    17720,  -17719, 17716,  -18122, 18119,  18117,  -18217, -28027, -28028, -28030, -28032, -28033,
    -28033, -28032, -28031, -28030, -28030, -28029, -28028, -28027, -28027, -28028, -28029, -28030,
    -28031, -28031, -28031, -28030, -28030, -28028, -28026, -28026, -28025, -28024, -28024, -28025,
    -28025, -28027, -28028, -28027, -28026, -28026, -28026, -28025, -28024, -28024, -28023, -28024,
    -28024, -28026, -28028, -28029, -28029, -28029, -28027, -28026, -28024, -28024, -28024, -28024,
    -28024, -28024, -28024, -28025, -28026, -28026, -28026, -28026, -28026, -28026, -28027, -28026,
    -28025, -28024, -28023, -28024, -28025, -28026, -28027, -28030, -28032, -28032, -28031, -28030,
    -28029, -28029, -28028, -28028, -28029, -28031, -28033, -28035, -8213,  -8212,  -8211,  -8211,
    -8212,  -8210,  -8214,  18125,  18124,  -18123, 18121,  -18119, 18118,  18117,  -18219, -18219,
    18221,  -18223, 18223,  18224,  -18223, 18224,  -18224, 18223,  18222,  -18222, 18221,  18221,
    18221,  18222,  18223,  18223,  18223,  18222,  -18221, -18219, -18218, -18217, -28027, -28026,
    -28027, -28028, -28028, -28028, -28027, -28028, -28029, -28029, -28029, -28028, -28028, -28028,
    -28028, -28027, -28026, -28025, -28024, -28025, -28025, -28026, -28027, -28026, -28026, -28028,
    -28028, -28027, -28026, -28025, -28025, -28026, -28026, -28027, -28027, -28029, -28030, -28030,
    -28030, -28030, -28028, -28025, -28024, -28024, -28024, -28025, -28026, -28028, -28029, -28029,
    -28029, -28027, -28026, -28026, -28025, -28025, -28024, -28025, -28027, -28028, -28028, -28029,
    -28029, -28009, -28028, -8209,  -8209,  -8211,  -8212,  -8214,  18125,  18125,  -18124, 18123,
    18122,  18121,  18120,  18119,  18120,  18121,  18121,  18123,  18123,  -18123, 18124,  18125,
    -18125, 18124,  -18123, 18123,  -18123, 18122,  18122,  -18122, 18122,  18122,  -18122, -18121,
    -18121, -18121, 18121,  18121,  8216,   -8214,  -8213,  18116,  -18117, -18117, -18116, -18115,
    -18115, -18115, -18114, -18115, -18115, -18115, -18116, -18118, -18119, -18120, -18120, -18120,
    -18107, -18119, -18119, -18118, -18118, -18118, -18120, -18122, -18124, -18126, -18126, -18126,
    -18124, -18123, -18121, -18121, -18119, -18118, -18117, -18117, -18118, -18118, -18118, -18118,
    -18118, -18118, -18118, -18118, -18118, -18118, -18118, -18117, -18117, -18117, -18117, -18117,
    -18118, -18120, -18120, -18120, -18120, -18121, -18121, -18121, -18121, -18121, -18120, -18121,
    -18123, -18125, -18128, -18130,
};

static void test_agc_replay_fade(void)
{
    static const int w[10][2] = {{43, 2},  {128, 0}, {130, 1}, {166, 2}, {231, 0},
                                 {233, 1}, {276, 2}, {286, 1}, {289, 2}, {298, 1}};
    int set[340], rd[340], k = 0;
    agc_replay(fade_5829, 340, 77, 1, set, rd);
    for (int i = 1; i < 340; ++i) {
        int l = set[i] / GAIN_LANE;
        if (l == set[i - 1] / GAIN_LANE) continue;
        snprintf(msg, sizeof(msg), "lane change %d at burst %d: %d/%d -> lane %d at %d", k, i,
                 set[i - 1], rd[i - 1], l, set[i] % GAIN_LANE);
        TEST_ASSERT_TRUE_MESSAGE(k < 10 && w[k][0] == i && w[k][1] == l, msg);
        TEST_ASSERT_TRUE_MESSAGE(l || (set[i] == 82 && fade_5829[i - 1] < 0 && rd[i - 1] > 34),
                                 msg); /* a fold */
        ++k;
    }
    TEST_ASSERT_EQUAL_INT(10, k);
    for (int i = 0; i < 340; ++i)
        TEST_ASSERT_GREATER_OR_EQUAL_INT(76, set[i] % GAIN_LANE); /* at the top's end */
}

/* A fold: left 5829, AGC on. The replay decides as recorded at every burst: fine 39
 * at 76 rising, the coarse lane at the top (burst 21); coarse 19 at the top, lane 1 at 79 (29);
 * fine 47 failed there, a fold, the coarse lane at the top (32), kept by the fold memory at 15 and
 * 13 (38, 43); coarse 68 (47), recorded down 2 to 80 (66) and 1 to 79 (61, in the band): now down 3
 * at once (agc_step's clipped rule), to 79 (burst 48); the bursts after it are read at the replay's
 * index */
static const int fold_5829[60] = {
    17931,  17933, -17934, -17934, 17936, -17628, 17627,  17625,  17624,  17624, 17622, 17621,
    -17621, 17623, 17624,  17624,  17624, -17624, 17625,  -17627, 17632,  17639, -8246, 8250,
    8251,   8247,  8240,   8232,   8226,  8219,   -17919, 17931,  -17947, 8252,  8257,  8255,
    8247,   8233,  8215,   8225,   8232,  8230,   8220,   8213,   8217,   8232,  8253,  8268,
    8066,   7961,  7955,   7950,   7948,  7944,   8040,   8236,   8219,   -8215, 8231,  8250,
};

static void test_agc_replay_fold(void)
{
    int set[60], rd[60];
    agc_replay(fold_5829, 60, 79, 1, set, rd);
    for (int i = 0; i < 48; ++i) {
        int v = abs(fold_5829[i]);
        snprintf(msg, sizeof(msg), "burst %d: replay at %d lane %d", i, set[i] % GAIN_LANE,
                 set[i] / GAIN_LANE);
        TEST_ASSERT_EQUAL_INT_MESSAGE(v / 10000 * GAIN_LANE + v / 100 % 100, set[i], msg);
    }
    TEST_ASSERT_TRUE(set[22] == 82 && set[30] == GAIN_LANE + 79 && set[33] == 82 && set[38] == 82 &&
                     set[43] == 82);
    TEST_ASSERT_EQUAL_INT(79, set[48]);
}

/* Speed. The AGC on after manual steps away from where it held (centre 5797/5801 at 69-70, left
 * 5773 at 82 and 5829 at 77): the recorded bursts from the last one at the manual index, each
 * decision the next burst's index. Bursts out of the band (46-62) before the first in it: -6 dB
 * (63, 298 s) 1, -12 (57, 306 s) 2, from 61 after -20 (49, 314 s: the bursts sank under the gate,
 * the gate's idle ramp raised it) 2, +6 (75, 322 s) 2, +12 (81, 330 s) 6 on 5797 and 5 on 5801,
 * left from 72 (5773, 578 s) 2, from 60 (5829, 594 s) 3. Up 6 indices a burst; down from clipping 1
 * index a burst at readings 63-67 (the one-index rule of then: under 2 dB off as read, 2-3 indices
 * on the response above). Now, each centre decision on the centre's response: a reading out of the
 * band steps into the band, or by 6 toward it without passing it (a reading over the band never
 * lands under it); the left ones (all rising, by the dB error or to the top) as recorded. From +12
 * dB (81) now 2 bursts out of the band, 81 and 75, then 69 */
static const int resp_rec[10][8] = {
    {6326, 6956},
    {5713, 6322, 6946},
    {5713, 6324, 6945, 7051},
    {-6122, 6741, 6948},
    {7577, 7270, 7062},
    {-8188, -7778, 7467, 7365, 7264, 7163, 7061},
    {8189, 7779, 7469, 7264, 7163, 7061},
    {7218, 7833, 8248},
    {-6011, 6617, 7232, 7752},
    {7016, 7630, 8148, 8144, 8248},
};
/* The settled runs the offsets are replayed on, 42 bursts each: 5797, 5773 and 5829 */
static const int gain2_5797[42] = {
    6948, 6945, 7048, 7051, 7054, 7057, 7060, 7062, 7063, 6957, 6956, 6953, 6950, 6947,
    6944, 7049, 7052, 7056, 7058, 7062, 7062, 7063, 6957, 6954, 6952, 6949, 6945, 7049,
    7049, 7054, 7057, 7059, 7062, 7063, 6958, 6957, 6954, 6951, 6948, 6945, 7049, 7051,
};
static const int gain2_5773[42] = {
    8255, 8257, 8259, 8261, 8259, 8256, 8254, 8252, 8248, 8246, 8246, 8249, 8252, 8256,
    8257, 8260, 8259, 8258, 8255, 8253, 8251, 8247, 8246, 8248, 8252, 8254, 8257, 8258,
    8259, 8261, 8258, 8255, 8252, 8249, 8245, 8246, 8248, 8252, 8256, 8258, 8259, 8260,
};
static const int gain2_5829[42] = {
    7755, 7751, 7749, 7749, 7751, 7753, 7756, 7760, 7762, 7762, 7762, 7760, 7757, 7753,
    7749, 7747, 7748, 7751, 7754, 7757, 7761, 7761, 7762, 7762, 7759, 7755, 7753, 7749,
    7748, 7749, 7751, 7756, 7758, 7761, 7762, 7762, 7761, 7759, 7755, 7752, 7749, 7749,
};
static int agc_settle(const int *b, int g0, int *set)
{
    int rd[42], k = 0;
    agc_replay(b, 42, g0, 0, set, rd);
    for (; k < 42 && (rd[k] < 46 || rd[k] > 62); ++k) {}
    return k;
}
static void test_agc_replay_speed(void)
{
    for (int j = 0; j < 10; ++j)
        for (int i = 0; i < 7 && resp_rec[j][i + 1]; ++i) {
            int v = abs(resp_rec[j][i]), g0 = v / 100 % 100, r = v % 100, g = g0;
            agc_move(r, 54, 0, &g, 82, NULL);
            g = g > 82 ? 82 : g;
            double x = gr_read(gr_index(r) + g - g0);
            snprintf(msg, sizeof(msg),
                     "response %d, burst %d: reading %d at %d, then %d (reads %.1f)", j, i, r, g0,
                     g, x);
            if (j >= 7) TEST_ASSERT_EQUAL_INT_MESSAGE(abs(resp_rec[j][i + 1]) / 100 % 100, g, msg);
            else if (r >= 46 && r <= 62) TEST_ASSERT_EQUAL_INT_MESSAGE(g0, g, msg);
            else
                TEST_ASSERT_TRUE_MESSAGE(
                    (x >= 46 && x <= 62) || (abs(g - g0) == 6 && (r > 62 ? x > 62 : x < 46)), msg);
        }
    /* from the manual offsets on the settled runs: bursts out of the band, the index of each */
    static const struct {
        const int *b;
        int g0, n, set[7];
    } w[9] = {
        {gain2_5797, 63, 2, {63, 69}},         {gain2_5797, 57, 3, {57, 63, 69}},
        {gain2_5797, 49, 4, {49, 55, 61, 67}}, {gain2_5797, 75, 1, {75}},
        {gain2_5797, 81, 2, {81, 75}},         {gain2_5773, 72, 2, {72, 78}},
        {gain2_5773, 58, 4, {58, 64, 70, 76}}, {gain2_5829, 72, 1, {72}},
        {gain2_5829, 58, 4, {58, 64, 70, 76}},
    };
    for (int j = 0; j < 9; ++j) {
        int set[42], n = agc_settle(w[j].b, w[j].g0, set);
        snprintf(msg, sizeof(msg), "from %d: %d bursts out of the band, then at %d", w[j].g0, n,
                 set[n]);
        TEST_ASSERT_EQUAL_INT_MESSAGE(w[j].n, n, msg);
        for (int i = 0; i < n; ++i) TEST_ASSERT_EQUAL_INT_MESSAGE(w[j].set[i], set[i], msg);
    }
}

/* agc_step against the measured response: unclipped (both readings up to 55) 0.85-1.1 dB an index;
 * a step from a reading under the band lands at or under its top (62) and above the reading, from
 * one over the band (clipped, centre 72-81) at or over its bottom (46) and, unless it is the
 * largest (6), at or under its top, on each channel's own table; from 89 at 81 (+12 dB) two steps
 * reach the band. The lanes: agc_move enters lane 1 at the top from a coarse 18-25 and lane 2 from
 * a fine 13-17 at the index that puts the reading on the fine target, assuming 6 dB a lane; lane 1
 * measured +6 indices, lane 2 +10.4 to +12.3 over the coarse lane, so the lane-2 entry reads 0-1.6
 * dB under the target, still in the fine band (18-34) */
static void test_agc_gain_response(void)
{
    for (int t = 0; t < 3; ++t) {
        int i0 = gain_resp[t].i0, n = gain_resp[t].n;
        const double *r = gain_resp[t].r;
        for (int j = 0; j < n; ++j) {
            snprintf(msg, sizeof(msg), "%u: reading %.1f at %d", gain_resp[t].mhz, r[j],
                     i0 + 2 * j);
            if (j + 1 < n && r[j + 1] <= 55) {
                double d = 20 * log10(r[j + 1] / r[j]) / 2;
                TEST_ASSERT_TRUE_MESSAGE(d > 0.85 && d < 1.1, msg);
            }
            int s = agc_step((unsigned)lround(r[j]), 54), x = 2 * j + s;
            if (!s || x < 0 || x > 2 * (n - 1)) continue; /* in the band, or off the table */
            double r1 = r[x / 2] + (x & 1 ? (r[x / 2 + 1] - r[x / 2]) / 2 : 0);
            TEST_ASSERT_TRUE_MESSAGE(
                s > 0 ? r1 <= 62 && r1 > r[j] : r1 >= 46 && (r1 <= 62 || s == -6), msg);
        }
    }
    int s = agc_step(GR_81, 54), s2 = agc_step((unsigned)lround(gr_read(81 + s)), 54);
    double r2 = gr_read(81 + s + s2);
    TEST_ASSERT_TRUE(s == -6 && r2 >= 46 && r2 <= 62);
    for (unsigned r = 18; r <= 25; ++r) {
        int g = 82;
        TEST_ASSERT_EQUAL_UINT(1, agc_move(r, 54, 0, &g, 82, NULL));
        TEST_ASSERT_INT_WITHIN(1, 26, (int)lround(r * pow(10, (g - 82 + 6) * 0.048)));
    }
    for (unsigned r = 13; r <= 17; ++r)
        for (double l2 = 10.4; l2 <= 12.4; l2 += 1.9) {
            int g = 82;
            TEST_ASSERT_EQUAL_UINT(2, agc_move(r, 54, 1, &g, 82, NULL));
            double r2 = r * pow(10, ((g > 82 ? 82 : g) - 82 + l2 - 6) * 0.048);
            snprintf(msg, sizeof(msg),
                     "fine %u at the top: lane 2 at %d reads %.1f (lane 2 at +%.1f)", r, g, r2, l2);
            TEST_ASSERT_TRUE_MESSAGE(r2 >= 18 && r2 <= 34, msg);
        }
}

/* The sync search (acq_sync, a byte scan) finds the first sync word as the symbol-by-symbol search
 * does, and without one the first position with one wrong symbol (acq_sync_err): random symbols
 * with 0-2 sync words (and broken ones, one or two symbols changed) planted anywhere around the
 * search's end, any length. On a recorded burst one wrong symbol anywhere in the sync word keeps
 * its position (and the header), two lose it */
static int sync_ref(const uint8_t *s, int n,
                    int tol) /* the first p with at most tol wrong symbols */
{
    int lim = (n < LEAD + 120 ? n : LEAD + 120) - 20;
    for (int p = 0; p <= lim; ++p) {
        int e = 0;
        for (int i = 0; i < 20; ++i) e += symk(s, p + i) != (i & 3);
        if (e <= tol) return p;
    }
    return -1;
}
static void flip(uint8_t *s, int q, int x) { s[q >> 2] ^= x << (6 - 2 * (q & 3)); }
static void test_sync_search(void)
{
    static uint8_t s[80];
    unsigned found = 0, one = 0;
    for (unsigned k = 0; k < 200000; ++k) {
        int n = (int)(hash(3 * k) % 320);
        for (unsigned i = 0; i < sizeof(s); ++i) s[i] = (uint8_t)hash((uint64_t)k << 8 | i);
        for (unsigned w = hash(k) % 3; w; --w) {
            int p = (int)(hash(k * 7 + w) % 240);
            for (int i = 0; i < 20 && p + i < 320; ++i)
                s[(p + i) >> 2] = (s[(p + i) >> 2] & ~(3 << (6 - 2 * ((p + i) & 3)))) |
                                  (i & 3) << (6 - 2 * ((p + i) & 3));
            for (unsigned b = hash(k * 5 + w) % 3; b; --b) /* broken: one or two symbols changed */
                if (p + 20 <= 320)
                    flip(s, p + (int)(hash(k * 11 + w * 3 + b) % 20),
                         1 + (int)(hash(k * 13 + b) % 3));
        }
        int r0 = sync_ref(s, n, 0), r = r0 >= 0 ? r0 : sync_ref(s, n, 1), p = acq_sync(s, n);
        found += r0 >= 0, one += r0 < 0 && r >= 0;
        snprintf(msg, sizeof(msg), "case %u n %d: sync at %d err %d, expected %d err %d", k, n, p,
                 acq_sync_err, r, r0 < 0 && r >= 0);
        TEST_ASSERT_TRUE_MESSAGE(p == r && acq_sync_err == (r0 < 0 && r >= 0), msg);
    }
    TEST_ASSERT_GREATER_THAN_UINT(30000, found);
    TEST_ASSERT_GREATER_THAN_UINT(10000, one);
    uint8_t y[1024];
    uint64_t h0, h;
    sym_init();
    int p0 = acq_sync(sym_hi_a, n_hi_a);
    TEST_ASSERT_TRUE(p0 >= 0 && !acq_sync_err && pcm_head(sym_hi_a, n_hi_a, p0, &h0) > 0);
    for (int i = 0; i < 20; ++i)
        for (int x = 1; x < 4; ++x) {
            memcpy(y, sym_hi_a, sizeof(y)), flip(y, p0 + i, x);
            int p = acq_sync(y, n_hi_a), e = acq_sync_err,
                a = p >= 0 ? pcm_head(y, n_hi_a, p, &h) : -1;
            snprintf(msg, sizeof(msg),
                     "sync symbol %d ^ %d: sync at %d err %d head %d, expected %d err 1", i, x, p,
                     e, a, p0);
            TEST_ASSERT_TRUE_MESSAGE(p == p0 && e == 1 && a > 0 && h == h0, msg);
            flip(y, p0 + (i + 7) % 20, 1 + (x + i) % 3);
            snprintf(msg, sizeof(msg), "sync symbols %d, %d changed: sync at %d", i, (i + 7) % 20,
                     acq_sync(y, n_hi_a));
            TEST_ASSERT_EQUAL_INT_MESSAGE(-1, acq_sync(y, n_hi_a), msg);
        }
    for (unsigned i = 0; i < sizeof(s); ++i)
        s[i] = (uint8_t)hash(0x5eedull << 8 | i); /* no sync word */
    TEST_ASSERT_TRUE(sync_ref(s, 320, 1) < 0);
    TEST_ASSERT_EQUAL_INT(-1, acq_sync(s, 320));
}

/* Verified headers (pipeline.c: hdr_check passed, acq_symbols given their bits; the sync from the
 * pipeline's search): the lock loop takes the same decisions at the same times as on the bits as
 * demodulated. Fresh header constants, both carriers, the right group's bits with `chan right` and
 * the left group's with `chan left`: learning, lock, side vote and pair lines equal. Each run
 * starts at a multiple of 10 burst periods from T0, so the bar's frames sit alike */
/* Cold start on car 1 (the lower carrier alone once its half is known) where the bar's audio came
 * on the upper carrier first: the U half of the header constants learned alone (on air: NOLOCK
 * every 3.7 s for 10 minutes, have=2). The acquisition must still lock (on the upper carrier's
 * audio bursts) and learn the L half there once the lower one carries audio */
static void up_off(void) { sim_up = false; }
static void test_loop_upper_first(void)
{
    sym_init(), sym_group(2);
    loop_reset(5773, 5777);
    uint64_t h;
    TEST_ASSERT_TRUE(pcm_head(sym_hi_a, n_hi_a, acq_sync(sym_hi_a, n_hi_a), &h) >
                     0); /* the upper carrier's audio */
    s_st.have = 2, s_id[0] = 0, s_id[1] = h & s_mask[1], sim_sym = sim_car1 = sim_up = true,
    s_demod = true, s_chan = 1;
    int64_t t0 = now_us;
    sim_at = t0 + 3000000, sim_at_fn = up_off;
    loop_run(6000000);
    s_demod = false;
    int i = line_i("# LOCK", t0);
    snprintf(msg, sizeof(msg),
             "U half alone on car 1: '%s', expected a LOCK and the L half learned",
             i < 0 ? "no LOCK" : lines[i].s);
    TEST_ASSERT_TRUE_MESSAGE(i >= 0 && line_i("# LEARN L", t0) >= 0 && s_st.have == 3, msg);
}

static void test_loop_verified(void)
{
    static const unsigned g[2] = {3, 2}, chan[2] = {2, 1};
    static char ref[256][120];
    static int64_t rt[256];
    unsigned nr = 0;
    for (unsigned i = 0; i < 4; ++i) {
        now_us = T0 + ((now_us - T0) / 90399 + 1) * 90399;
        sym_init(), sym_group(g[i >> 1]);
        loop_reset(5773, 5777);
        s_st.have = 0, s_id[0] = s_id[1] = 0, sim_sym = true, sim_hdr = i & 1, s_demod = true,
        s_chan = chan[i >> 1];
        quiet_until = 0, sim_hook = quiet_hook;
        int64_t t0 = now_us;
        loop_run(6000000);
        s_demod = false;
        TEST_ASSERT_TRUE_MESSAGE(nlines > 3 && nlines < 256 && line_i("# SIDE 5773.35", t0) >= 0,
                                 "no side check");
        if (!(i & 1)) {
            for (nr = 0; nr < nlines; ++nr)
                rt[nr] = lines[nr].t - t0, memcpy(ref[nr], lines[nr].s, 120);
            continue;
        }
        TEST_ASSERT_EQUAL_UINT_MESSAGE(nr, nlines, "verified headers: another number of lines");
        for (unsigned k = 0; k < nr; ++k) {
            snprintf(msg, sizeof(msg),
                     "verified headers, line %u at %+lld us: '%.40s', expected '%.40s' at %+lld us",
                     k, (long long)(lines[k].t - t0), lines[k].s, ref[k], (long long)rt[k]);
            TEST_ASSERT_TRUE_MESSAGE(lines[k].t - t0 == rt[k] && !strcmp(lines[k].s, ref[k]), msg);
        }
    }
}

int main(void)
{
    listings();
    static uint16_t mem[PCM_MEM / 2];
    pcm_init(mem);
    UNITY_BEGIN();
    RUN_TEST(test_hdr_const_decode);
    RUN_TEST(test_hdr_const_corrected);
    RUN_TEST(test_hdr_const_status);
    RUN_TEST(test_agc);
    RUN_TEST(test_agc_dither);
    RUN_TEST(test_lanes);
    RUN_TEST(test_lane_hysteresis);
    RUN_TEST(test_lane_slow_fade);
    RUN_TEST(test_gain_search);
    RUN_TEST(test_gain_next);
    RUN_TEST(test_agc_lane_exit_rise);
    RUN_TEST(test_agc_fold_on_failure);
    RUN_TEST(test_agc_fold_memory);
    RUN_TEST(test_agc_done_short);
    RUN_TEST(test_agc_shadow);
    RUN_TEST(test_agc_dip_5777);
    RUN_TEST(test_fast_fade_5801);
    RUN_TEST(test_side_retry);
    RUN_TEST(test_pair_health);
    RUN_TEST(test_alias_by_q);
    RUN_TEST(test_repairs);
    RUN_TEST(test_partner_timing);
    RUN_TEST(test_group_order);
    RUN_TEST(test_repair_cap);
    RUN_TEST(test_group_bits);
    RUN_TEST(test_walk_partner_sweep);
    RUN_TEST(test_walk_stored_partner);
    RUN_TEST(test_walk_scan);
    RUN_TEST(test_walk_alias_check);
    RUN_TEST(test_walk_partner_between);
    RUN_TEST(test_hop_slots);
    RUN_TEST(test_hop_window);
    RUN_TEST(test_hop_free_run);
    RUN_TEST(test_hop_drift_10min);
    RUN_TEST(test_solo_grid);
    RUN_TEST(test_solo_reanchor);
    RUN_TEST(test_loop_lost_relock);
    RUN_TEST(test_loop_fade_walk);
    RUN_TEST(test_loop_fade_lost);
    RUN_TEST(test_ramp_empty_slots);
    RUN_TEST(test_ramp_fine_lane);
    RUN_TEST(test_ramp_silence);
    RUN_TEST(test_ramp_deep_fade);
    RUN_TEST(test_loop_lost_low_gain);
    RUN_TEST(test_loop_partner_own_gain);
    RUN_TEST(test_loop_own_not_other);
    RUN_TEST(test_loop_partner_fade);
    RUN_TEST(test_loop_repair_cap);
    RUN_TEST(test_loop_replan_partner);
    RUN_TEST(test_loop_replan_both);
    RUN_TEST(test_loop_cold_stale);
    RUN_TEST(test_loop_alias_confirm);
    RUN_TEST(test_loop_side_switch);
    RUN_TEST(test_loop_side_image);
    RUN_TEST(test_loop_forget_pending);
    RUN_TEST(test_loop_side_quiet);
    RUN_TEST(test_loop_learn_order);
    RUN_TEST(test_loop_partner_probe);
    RUN_TEST(test_loop_partner_gone);
    RUN_TEST(test_loop_partner_none);
    RUN_TEST(test_loop_partner_weak);
    RUN_TEST(test_store_restart);
    RUN_TEST(test_store_unread);
    RUN_TEST(test_loop_side_header_only);
    RUN_TEST(test_alias_header_only);
    RUN_TEST(test_loop_learn_centre);
    RUN_TEST(test_loop_side_header);
    RUN_TEST(test_loop_side_relock);
    RUN_TEST(test_loop_third_stored);
    RUN_TEST(test_loop_third_alone);
    RUN_TEST(test_loop_third_partner);
    RUN_TEST(test_loop_left_cycle);
    RUN_TEST(test_loop_side_other_audio);
    RUN_TEST(test_hop_both_carriers);
    RUN_TEST(test_hop_anchor);
    RUN_TEST(test_loop_store_silent);
    RUN_TEST(test_loop_store_gap);
    RUN_TEST(test_carrier_follow);
    RUN_TEST(test_loop_side_back);
    RUN_TEST(test_gain_search_stale);
    RUN_TEST(test_ramp_silence_short); /* last: the sim clock it advances shifts the phase of the
                                          tests after it */
    RUN_TEST(test_loop_stored_gain);
    RUN_TEST(test_loop_other_image);
    RUN_TEST(test_loop_side_boot);
    RUN_TEST(test_agc_replay_steady);
    RUN_TEST(test_agc_replay_swing);
    RUN_TEST(test_agc_replay_pause);
    RUN_TEST(test_agc_replay_fade);
    RUN_TEST(test_agc_replay_fold);
    RUN_TEST(test_agc_replay_speed);
    RUN_TEST(test_agc_gain_response);
    RUN_TEST(test_walk_partner_image);
    RUN_TEST(test_loop_partner_image);
    RUN_TEST(test_sync_search);
    RUN_TEST(test_loop_verified);
    RUN_TEST(test_loop_upper_first);
    RUN_TEST(test_hop_lead); /* last: it moves the clock, and test_loop_alias_confirm's sweep
                                depends on it */
    return UNITY_END();
}
