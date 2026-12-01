// SPDX-License-Identifier: GPL-3.0-only
/* Channel acquisition task: scan, gain search, partner sweep, alias check, side check, the hop
 * schedule and the lock loop, the NVS store of the pair (namespace Open-Ensemble), and the
 * acquisition console commands. The rules it applies are in acq_rules.c. Owns the stored pair, the
 * lock state, the hop timer and the event queue. Callers: gate.c (acq_burst, acq_on_grid,
 * acq_busy), pipeline.c (acq_symbols), console.c (acq_command), main.c (acq_init). */
#include <stdlib.h>
#include <string.h>
#include "acq.h"
#include <limits.h>
#include <stddef.h>
#include <math.h>
#include "esp_heap_caps.h"
#include <stdio.h>
#include "driver/usb_serial_jtag.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "nvs.h"
#include "i2s_out.h"
#include "pcm.h"

#define GRID0 5727             /* LO of 5727.35 MHz; channels at LO + 0.35 */
#define GRID_N 75              /* to 5875.35 MHz, 2 MHz steps */
#define PERIOD10 (PER100 / 10) /* bursts on one channel, 0.1 us */
#define DWELL_MS 12            /* one burst period plus margin */
#define HOLD_MS 40             /* stored channel: about four bursts */
#define GAIN_LO 40             /* gain search: first index */
#define LOST_MS 226            /* 50 frames without an accepted burst */
/* hopping: a walk through the path; free grid drift <= 30 us (SLOT10 against the measured frame: 10
 * ppm long to 18 ppm short) */
#define FADE_MS 1500
#define SAVE_S 5      /* auto: pair verified this long before it is stored */
#define OFF_TOL 15000 /* Fixed window; another bar of the same model inside it passes too */
#define OFF_NONE INT32_MIN
#define NOW() esp_timer_get_time()
#define note(...)                                                                                  \
    do {                                                                                           \
        if (usb_serial_jtag_is_connected()) say(__VA_ARGS__);                                      \
    } while (0)

typedef struct {
    uint8_t id[10];       /* header constants: L header bits 0-39, U bits 0-39, MSB first */
    uint8_t have, autom;  /* have: 1 L known, 2 U known; autom: acquire at boot */
    uint16_t mhz[2];      /* channel pair (LO MHz), 0 none */
    int16_t cen[2];       /* centre per channel, kHz above the LO */
    int32_t off_hz;       /* bar carrier offset against the grid */
    uint32_t count, up_s; /* stores so far, uptime at the last one */
    uint16_t gl[2]; /* gain setting per channel of the pair (0 none): the stored partner's check at
                       a cold start */
    int16_t gp[2][4]; /* per side (L, R): the last pair the side check placed there, and its
                       * centres: a feed switch to that side starts there, not on the other group's
                       * pair (after a reboot too) */
} store_t;

typedef struct {
    int64_t t_us;
    int32_t off_hz; /* t_us: burst start (from the sync word) */
    uint16_t mhz;
    int8_t half;
    bool audio;
    uint8_t q;
    uint8_t rms;
    uint16_t gl;
    uint8_t nseg; /* whole segments demodulated (89 + 228 n symbols from the burst start) */
} ev_t;           /* the gate's in-burst rms; gain setting it was received at */

static store_t s_st = {.off_hz = OFF_NONE};
static uint64_t s_id[2];
static QueueHandle_t s_q;
static TaskHandle_t s_task;
static volatile unsigned s_req, s_gen, s_dwell, s_lock; /* req: 0 idle, 1 scan, 2 lock */
static volatile bool s_demod;
volatile uint32_t acq_alias_n, acq_repair_n, acq_save_n;
static volatile uint32_t s_n, s_long, s_pk, s_rms;
static int64_t s_per =
    PER100; /* bar's burst period on one channel, 0.01 us (measured by the partner search) */
/* Burst grid without hopping (acq_on_grid): one channel (no partner, hop off), its own bursts every
 * other frame from the last audio burst, open while none came for 0.5 s (bar pauses, start); the
 * partner sweep, the partner's slots */
static volatile bool s_solo;
static volatile uint32_t s_solo10, s_solo_ms;   /* grid anchor (0.1 us), when set (ms) */
static int64_t s_tune_sum, s_tune_max, s_tunes; /* rx_tune call time since the last scan */
/* Speaker channel (NVS Open-Ensemble/chan): bits 0-1 the choice (0 any group, 1 left, 2 right, 3
 * bass: L1 of the left group, the subwoofer's LFE-only feed), bits 2-3 the side whose group leads
 * in the frame (0 not learned). Nothing stored: right, the group of the default feed (centre) */
static uint8_t s_chan = 2;
static unsigned s_side, s_gs[2]; /* side of the group of s_gs (0 not measured) */
static unsigned
    s_pg[2]; /* the partner hopped last (MHz) and its AGC setting when that hop stopped */
static unsigned s_own[2]; /* a lock channel and its partner (the last found, else the stored one):
                             never the other group */
static unsigned s_by;     /* how s_side was decided: 0 not checked, 1 header (group bits), 2 frame
                           * order, 3 chan learn, 4 none (no header decision, no audio), 5 undecided
                           * (audio, no header decision on either group, no learned order) */
static volatile unsigned s_hv,
    s_vmhz; /* header side votes (acq_vote) on channel s_vmhz (0: not counting) */
static volatile unsigned
    s_learn;         /* `chan learn`: the side the user named for the group playing now */
static bool s_other; /* partner(): sweep for the other group, not the partner */
static unsigned
    s_tries; /* side measurements without the wanted side (other group gone: stop at 3) */
static volatile bool s_hush; /* a store at a request: the ring plays out as silence first */

/* I2S plays silence (i2s_out.c) while a board with `chan left|right|bass` has not passed its side
 * check: before the first check of a group, while the check had neither a header decision nor audio
 * (by=none), through the switch to the other group, and on the other side's group when the switch
 * failed; after 3 undecided checks (no header decision, no learned order) it plays the group it
 * has. Measured: a boot without the side took 10-11 s of checks, sweeps and the switch, played as
 * concealment */
bool acq_mute(void)
{
    unsigned want = (s_chan & 3) == 3 ? 1 : s_chan & 3;
    return s_hush ||
           (s_req == 2 && want && s_side != want && (s_side || !s_by || s_by == 4 || s_tries < 3));
}

bool acq_busy(void) { return s_demod; }

static volatile bool s_hop_on, s_hop_run; /* hopping: set, running (hop_start) */
static unsigned s_hch[2], s_k;            /* pair; parity of the next slot (0 A) */

/* Loss report while hopping (`trace on`): a slot without an accepted burst prints `# MISS` with
 * what the gate saw around it. Kept in LP SRAM, allocated at the first hop (DRAM has about 0.3 KB
 * left after boot). */
#define GB_N 16
typedef struct {
    uint32_t t, pk;
    uint16_t len;
    uint8_t rms;
} gb_t; /* a gate burst: start us, peak / floor x16 */
typedef struct {
    uint32_t t;
    uint16_t mhz, gl, lo_us, nf;
    uint8_t late, ng, wrap;
    gb_t g[3];
} miss_t;
static struct {
    gb_t gb[GB_N];
    uint32_t gbi;
    uint32_t ht[8];
    uint32_t hti;
    miss_t sl[4];
    miss_t q[8];
    uint32_t qw, qr;
    uint32_t lost;
    uint32_t loh[64]; /* hop call times: 10 us bins from 100 us, the last one open */
} *s_dg;
static volatile bool s_dg_on;

void acq_burst(int64_t t_us, unsigned mhz, uint32_t len_us, uint32_t pk_x16, unsigned rms)
{
    if (s_dg_on)
        s_dg->gb[s_dg->gbi++ % GB_N] =
            (gb_t){(uint32_t)t_us, pk_x16, len_us, rms > 255 ? 255 : rms};
    if (mhz && mhz == s_dwell && acq_on_grid(t_us)) /* partner sweep: only its slots */
        ++s_n, s_long += len_us > 1000, s_pk = pk_x16 > s_pk ? pk_x16 : s_pk,
                                        s_rms = rms > s_rms ? rms : s_rms;
}

/* No header constants known: the pipeline demodulates both carriers of each burst (acq_symbols
 * learns from a burst on both) */
/* c: the carrier the pipeline demodulates alone. Both while its half of the header constants is
 * unknown: a cold learn that took the other half first (the bar's audio in segment 0 of that
 * carrier only) left the header constants unseen on c, and the scan found no burst until a restart
 * (measured: car 1, U learned alone, NOLOCK every 3.7 s for 10 min); and while the side check
 * counts header votes */
bool acq_learn(unsigned c) { return s_demod && (!(s_st.have >> c & 1) || s_vmhz); }

static void learn(unsigned c, uint64_t h)
{
    s_id[c] = h & s_mask[c], s_st.have |= 1 << c;
    note("# LEARN %c %010llx\n", "LU"[c], s_id[c]);
}

/* t_us: first symbol (1.5 Msym/s). Header constants: the header belongs to the carrier (L header on
 * the lower, U on the upper), the stream in segment 0 does not (the bar moves its streams between
 * the carriers). A carrier with audio teaches its half: the first one only when the other carrier
 * of the same burst (demodulated just before, sync within 20 us) has a sync too, which holds at the
 * channel's centre only: 2 MHz off it one demodulated carrier lies 3 MHz from the centre and is
 * empty, while the other one shows the neighbouring carrier's header (measured: with U1 alone on
 * 5773's lower carrier the stream rule learned that lower header as U at the LO 5771 and locked
 * there); the second half on the locked channel. An accepted burst carries its carrier's half: else
 * the LO is 2 MHz off a channel. A header verified by the checks over both carriers (hdr) is used
 * as corrected for the header constants, the learning and the group bits. p: the sync word's symbol
 * as the pipeline found it (acq_sync); segment 0's checks (pcm_head) give the audio flag */
void acq_symbols(unsigned mhz, unsigned car, int64_t t_us, const uint8_t *sym, int n, int p,
                 int cfo_hz, int cen_khz, unsigned q, unsigned rms, unsigned gl, const uint8_t *hdr)
{
    static struct {
        ev_t e;
        uint64_t h;
        unsigned car;
        int r;
    } o; /* the carrier demodulated last */
    uint64_t h;
    int at = p - 28, r = s_demod ? pcm_head(sym, n, p, &h) : -1;
    if (r < 0) return;
    if (hdr) /* verified: constant header bits and group bits with up to 4 bit errors corrected */
        for (int i = 0; i < 5; ++i) h = i ? h << 8 | hdr[i] : hdr[0];
    if (!car && mhz == s_vmhz &&
        q <= Q_SUSPECT) { /* the lower carrier's group bits; not an image */
        unsigned st = s_hv;
        acq_vote(&st, acq_hdr_side(h) == 1 && !(h >> 3 & 1) ? 3 : acq_hdr_side(h)),
            s_hv = st; /* 01: 3 */
    }
    int ns = (n - at - 89) / 228;
    ev_t e = {t_us + at * 2 / 3,
              (cen_khz - 350) * 1000 + cfo_hz,
              mhz,
              -1,
              r > 0,
              q,
              rms > 255 ? 255 : rms,
              gl,
              ns < 0    ? 0
              : ns > 16 ? 16
                        : ns};
    if (!s_st.have && o.e.mhz == mhz && o.car != car &&
        llabs(e.t_us - o.e.t_us) < 20) { /* both carriers: the centre */
        if (o.r > 0)
            learn(o.car, o.h), o.e.half = o.car, xQueueSend(s_q, &o.e, 0); /* the burst counts */
        if (r > 0) learn(car, h);
    } else if (r > 0 && s_st.have && mhz == s_lock && !(s_st.have >> car & 1)) learn(car, h);
    o.e = e, o.h = h, o.car = car, o.r = r;
    e.half = acq_match(s_id, s_st.have, h);
    /* the bar's silence: a header-only burst (N = 0, no segment after the lower header), 64 us, too
     * short to drive the AGC (acq_agc_in), is no empty slot for the ramp (agc_ramp; measured: every
     * pause between songs ramped both channels to 82, 38-50 % of the samples clipped, the first
     * audio bursts after it failed) */
    if (!car && !e.half && !e.nseg && s_hop_run) acq_empty[mhz == s_hch[1]] = 0;
    if (e.half == (int)car) xQueueSend(s_q, &e, 0);
}

/* The bar's third group (acq_hdr_side): channels whose group bits named it (acq_vote 3), each not
 * taken for THIRD_S after (scan, relock, partner and other-group sweeps: accept). Its channels
 * stayed fixed while the main groups re-planned. Two entries and a fixed hold; a main group
 * re-planned onto one waits out the hold (its other channel locks meanwhile, partnerless) */
#define THIRD_S 600
static uint16_t s_third[2];
static int64_t s_third_t[2];
static bool third(unsigned mhz)
{
    for (int i = 0; i < 2; ++i)
        if (s_third[i] == mhz && NOW() - s_third_t[i] < THIRD_S * 1000000LL) return true;
    return false;
}
static void third_add(unsigned mhz)
{
    int i = s_third[0] != mhz &&
            (s_third[1] == mhz || s_third_t[1] < s_third_t[0]); /* its entry, else the oldest */
    s_third[i] = mhz, s_third_t[i] = NOW();
    note("# THIRD %u.35 group bits 01 only: the bar's third group, skipped %u s\n", mhz, THIRD_S);
}

static bool accept(const ev_t *e)
{
    return !third(e->mhz) &&
           (e->audio || (s_st.off_hz != OFF_NONE && abs(e->off_hz - s_st.off_hz) <= OFF_TOL &&
                         !acq_beacon(e->mhz)));
}

/* A burst as a time reference (the partner search's, the hop grid's, the side check's) must be the
 * tuned channel's own: a channel 8 MHz away folds onto it at 8 MS/s, and its bursts there decode,
 * audio included, at 14-16 deg (q 55-65) and a quarter of the level, one frame off our own
 * (measured on 5801/5809: all 27 audio bursts of a side check q 55-65, rms 17-21 against 50-64 for
 * 5801's own). Anchored on one, the pair hopped each channel in the other's frames (q 13-15 deg,
 * the AGC raised both gains to the top) and the partner search took 5793, 5801's own image */
static bool image(const ev_t *e) { return e->q > Q_SUSPECT; }

/* Next accepted burst within ms; mhz 0: any channel; ref: only one frame (4.520 ms +- 50 us) off
 * ref's bursts. One event per burst: with both carriers demodulated each queues one (L header on
 * the lower, U on the upper), and the second, within 300 us of the burst last returned on its
 * channel, is skipped (it counted every hit twice, `# HOP` miss went negative). The second
 * carrier's audio (segment 0 passed) is lost when the first had none; the pipeline demodulates the
 * carrier holding the played stream first */
static bool wait_ev(unsigned gen, int ms, ev_t *e, unsigned mhz, int64_t ref)
{
    static ev_t last;
    for (int64_t end = NOW() + ms * 1000LL; gen == s_gen && NOW() < end;) {
        if (xQueueReceive(s_q, e, pdMS_TO_TICKS(5)) != pdTRUE || !accept(e) ||
            (mhz && e->mhz != mhz))
            continue;
        if (e->mhz == last.mhz && llabs(e->t_us - last.t_us) < 300) continue;
        if (!ref || s_other || acq_one_off(e->t_us - ref, s_per))
            return last = *e, gen == s_gen; /* forget may have cleared the state */
    }
    return false;
}

static void tune_to(unsigned mhz)
{
    int cen = mhz == s_st.mhz[0]        ? s_st.cen[0]
              : mhz == s_st.mhz[1]      ? s_st.cen[1]
              : s_st.off_hz != OFF_NONE ? 350 + s_st.off_hz / 1000
                                        : CEN_KEEP;
    int64_t t = rx_tune(mhz, cen);
    s_tune_sum += t, ++s_tunes;
    if (t > s_tune_max) s_tune_max = t;
}

/* Software AGC only: on mhz, dwell at each setting (gain_next: from GAIN_LO up 6 indices at a time,
 * past the top into the fine lanes) until the bar's bursts reach the AGC band, and stay there. Only
 * the bar counts: bursts that carry its constant header bits, received at the dwell's setting.
 * Measured: the highest burst of any sender stopped the search at index 73 on a foreign burst of
 * rms 53 while the bar needed 82 (and lost the lock); before, the first peak level 5 landed at 77
 * on 5805, clipped. The bar decodes over a 7-10 index window (rms 30 to 66), so a dwell lands
 * inside it and the next step goes by the reading. Each dwell is 26 ms from 4 ms after the change
 * (two of the bar's bursts, demodulated). from: the first setting (after a LOST the one of the
 * channel's last burst, at least 60; nothing of the bar there in the first dwell: from GAIN_LO).
 * Leaves rx_gain_now() at the result; nothing of the bar seen: from, at least 60 (the scan that
 * follows runs there). */
static void gain_search(unsigned gen, unsigned mhz, unsigned from)
{
    unsigned t = rx_agc_t, lane = from / GAIN_LANE, r = 0, n = 0, seen = 0, k = 0, gl = 0;
    int g = from % GAIN_LANE;
    if (!rx_agc() || !mhz) return;
    int64_t t0 = NOW();
    tune_to(mhz);
    for (bool done = false; !done && gen == s_gen && k < 24; ++k) {
        rx_gain(g + lane * GAIN_LANE);
        int64_t tc = NOW(); /* a burst that began before the change carries the new setting but the
                             * old gain (measured: rms 64 at index 40 on the first dwell, 5797
                             * needed 70; scan at 40, NOLOCK) */
        vTaskDelay(pdMS_TO_TICKS(4)); /* bursts closed this soon: the old setting */
        gl = rx_gain_now(), g = gl % GAIN_LANE, r = n = 0;
        ev_t e;
        for (int64_t end = NOW() + 26000; wait_ev(gen, (end - NOW()) / 1000 + 1, &e, mhz, 0);)
            if (e.gl == gl && e.t_us > tc) r = e.rms > r ? e.rms : r, ++n;
        seen += n, done = gain_next(n, r, t, &g, &lane, gain_max());
        if (!seen && !k && from != GAIN_LO) g = GAIN_LO, lane = 0, done = false;
    }
    note("# GAIN %u.35 index=%u lane=%u rms=%u bursts=%u dwells=%u ms=%lld\n", mhz, gl % GAIN_LANE,
         gl / GAIN_LANE, r, n, k, (NOW() - t0) / 1000);
    if (!seen) rx_gain(from < 60 ? 60 : from);
}

/* Dwell on the grid: stored pair, their +-8 MHz neighbours (a stored alias: its true channel),
 * +-2/+-4 MHz, then the rest. With e: stop at the first accepted burst (on any channel:
 * demodulation lags the dwell). */
static bool scan(unsigned gen, ev_t *e)
{
    static const int8_t dist[] = {0, 4, 1, 2}; /* grid steps of 2 MHz */
    uint8_t ch[GRID_N], used[GRID_N] = {0};
    int n = 0, active = 0;
    for (int d = 0; d < 4; ++d)
        for (int i = 0; i < 4; ++i) {
            int g = (s_st.mhz[i >> 1] - GRID0) / 2 + (i & 1 ? -dist[d] : dist[d]);
            if (s_st.mhz[i >> 1] >= GRID0 && g >= 0 && g < GRID_N && !used[g])
                used[g] = 1, ch[n++] = g;
        }
    for (int g = 0; g < GRID_N; ++g)
        if (!used[g]) ch[n++] = g;
    int64_t t0 = NOW();
    unsigned g0 = rx_gain_now(); /* held: the AGC's idle search raised it to 82 over the quiet
                                    channels (clipped) */
    s_tune_sum = s_tune_max = s_tunes = 0;
    for (int i = 0; i < n && gen == s_gen; ++i) {
        unsigned mhz = GRID0 + 2 * ch[i];
        s_dwell = 0, rx_gain(g0), tune_to(mhz), s_n = s_long = s_pk = 0, s_dwell = mhz;
        bool hit =
            e ? wait_ev(gen, DWELL_MS, e, 0, 0) : (vTaskDelay(pdMS_TO_TICKS(DWELL_MS)), false);
        s_dwell = 0, active += !!s_n;
        if (s_n && !e)
            note("# SCAN %u.35 bursts=%lu long=%lu pk=%ddB\n", mhz, s_n, s_long,
                 (int)(10 * log10f(s_pk / 16.0f)));
        if (hit) return true;
    }
    if (e && wait_ev(gen, 10, e, 0, 0)) return true;
    note("# SCAN done channels=%d active=%d ms=%lld tune_us=%lld max=%lld\n", n, active,
         (NOW() - t0) / 1000, s_tune_sum / (s_tunes ? s_tunes : 1), s_tune_max);
    return false;
}

/* A channel carrying the same header constants one frame off a's bursts. First the bar's period on
 * a (reference bursts over 200 ms, at most 0.5 s; *ta: the last one): bursts with audio (segment 0
 * decoded) or 8 segments. The bar's header-only bursts in the partner's frames carry the header
 * constants too, and as the reference they put the partner's slots on a's own frames (the partner
 * not found) and, mixed with a's own, the period back to nominal (measured 1-29 ppm off: up to 35
 * us over the side check's 1.2 s, more than the two groups' distance in the frame can be). Only
 * without any (a pause) the last accepted burst, as before. Then the stored partner, then a sweep
 * of the grid 5729-5875 (not a, the beacons and their images), all with the LO alone as hopping
 * does (rx_hop: 0.5 ms, no DC calibration, the lock channel's gain), 10-15 ms on each channel (one
 * burst period), the gate cutting only bursts in the partner's slots. The partner's aliases 8 MHz
 * away are measured in the same sweep. About 1 s away from a. One burst per channel decides; a miss
 * or a wrong pick is caught by the pair health check (REPAIR, a new sweep). The other speaker's
 * channel in the same frame would pass if it ever sat within 50 us of ours. other: the same sweep
 * for the other group instead (bursts with the header constants on channels more than 8 MHz from
 * our pair, where none of its 8 MS/s images land, at any time: the two groups' bursts sat 80 us,
 * 660 us and 5-60 us apart in three recordings; no stored partner, the gate open, no alias move).
 * A group within 8 MHz of ours is not found */
/* m is a channel of the other group's pair the side check measured (a not in it): never a's
 * partner. The two groups' bursts sat 80 us, 660 us and 5-60 us apart in three recordings (a fourth
 * showed both signs); acq_one_off passes a burst within 50 us of one frame off a's, so this holds
 * for the 5-60 us offset only (with 80 us or 660 us the other group's channel is rejected there,
 * and a pair of the other group is found by the `other` sweep). Before a side check (boot without a
 * stored partner, `forget`) the other group's channel can still be picked */
static bool other_gs(unsigned m, unsigned a)
{ return a != s_gs[0] && a != s_gs[1] && (m == s_gs[0] || m == s_gs[1]); }

static void save_pending(void);
static unsigned partner(unsigned gen, unsigned a, int64_t *ta, ev_t *e, bool other)
{
    ev_t f, c[8]; /* the best burst of each channel that decoded one frame off a */
    uint8_t pk[GRID_N] = {
        0}; /* highest burst level in the partner's slots per channel (peak / floor) */
    int64_t t0 = NOW(), t1 = 0, ts;
    int64_t r1 = 0, h1 = 0;
    tune_to(a);
    for (int64_t end = NOW() + 500000;
         NOW() < end && (!t1 || r1 - t1 < 200000) && wait_ev(gen, LOST_MS, &f, a, 0);)
        if (image(&f)) continue;
        else if (f.audio || f.nseg >= 8) r1 = f.t_us, t1 = t1 ? t1 : r1;
        else h1 = f.t_us;
    *ta = t1 ? r1 : h1 ? h1 : *ta;
    if (t1 && r1 - t1 >= 200000) s_per = acq_period(r1 - t1);
    unsigned sp = s_st.mhz[0] == a ? s_st.mhz[1] : s_st.mhz[0], ch = 0, nc = 0, b = 0;
    if (other && !sp && s_own[0] == a)
        sp = s_own[1]; /* a partner rejected by the probe is still our group's */
    if (!other && sp >= GRID0 && sp != a && !acq_beacon(sp) && !other_gs(sp, a)) {
        /* at the partner's own setting (its last hop, else the stored one), then the lock channel's
         * again. Measured: at the lock channel's (5773, index 73) 5829 (82) was missed and the
         * sweep ran (1.3 s) */
        unsigned g0 = rx_gain_of(0), gs = sp == s_pg[0] ? s_pg[1] : s_st.gl[s_st.mhz[0] == a];
        rx_gain(gs ? gs : g0), rx_hop(sp, 0, 50);
        bool ok = wait_ev(gen, 2 * HOLD_MS, e, sp, *ta);
        rx_gain(g0);
        if (ok) return sp;
    }
    ts = NOW(), s_solo10 = (uint32_t)(*ta * 10 + PERIOD10 / 2),
    s_solo = !other; /* only bursts in the partner's slots */
    save_pending();  /* the sweep decodes no audio: a deferred store goes here */
    s_other = other; /* other: the gate open (the other group sits up to 2 ms off our grid) */
    unsigned g = rx_gain_now(), g0 = g, t = rx_agc(), n2 = 0;
    for (unsigned m = 5729, me = GRID0 + 2 * GRID_N; m <= me && gen == s_gen;
         m += 2) { /* me: no tune, the last
                    * channel's bursts */
        if (s_dwell) pk[(s_dwell - GRID0) / 2] = s_pk > 255 * 16 ? 255 : s_pk / 16;
        s_dwell = 0;
        if (m < me && (m == a || acq_beacon(m) ||
                       (other && (abs((int)(m - a)) <= 8 || abs((int)(m - sp)) <= 8)) ||
                       (!other && other_gs(m, a))))
            continue;
        if (m < me)
            rx_hop(m, 0, 50), ++ch, s_solo_ms = NOW() / 1000, s_pk = s_n = s_rms = 0, s_dwell = m;
        /* the partner's level differs from the lock channel's by several dB (5805 clipped at 5773's
         * index, 1 in 4 sweeps missed it; on another recording 5773 sat 6 dB under 5805's index): a
         * channel with bursts in the partner's slots and no audio decoded gets a second dwell 6
         * indices toward the AGC band from its measured rms */
        for (int pass = 0; pass < 2; ++pass) {
            for (int64_t end = NOW() + 10000; wait_ev(gen, (end - NOW()) / 1000 + 1, &f, 0, *ta);) {
                unsigned i = 0;
                for (; i < nc && c[i].mhz != f.mhz; ++i) {}
                if (f.mhz != a && i < 8 &&
                    (i == nc || f.audio > c[i].audio || (f.audio == c[i].audio && f.q < c[i].q)))
                    c[i] = f, nc += i == nc;
            }
            unsigned i = 0;
            for (; i < nc && c[i].mhz != m; ++i) {}
            if (pass || m == me || !s_n || (i < nc && c[i].audio) || !t ||
                (s_rms <= t + 8 && s_rms + 8 >= t))
                break;
            rx_gain(s_rms > t + 8 ? g - 6 : g + 6), ++n2;
        }
        if (rx_gain_now() != g) rx_gain(g);
        /* nothing decoded at the lock channel's gain: the grid once more 12 indices higher (+6 more
         * in a dwell's second pass). Measured: the right group's 5849 needed index 82 for the AGC
         * band where its partner 5773 took 64; at 64 its bursts stayed under the gate, no sweep
         * found it and the centre played every other frame */
        if (m == me && !nc && t && g == g0 && g % GAIN_LANE < 82)
            m = 5727, rx_gain(g = g % GAIN_LANE + 12 > 82 ? g - g % GAIN_LANE + 82 : g + 12);
    }
    if (g != g0) rx_gain(g0);
    s_solo = s_other = false;
    /* audio, then level: an alias 8 MHz away is 12-16 dB weaker (clipped bursts gave it the true
     * channel's q), then q. other: an image (q over Q_SUSPECT) only when nothing else decoded (the
     * lock's alias check then moves it). Measured OSEARCH picks 2-4 MHz off the other group's
     * channel at q 50-60 (5803, 5805, 5797, 5793), one to a NOLOCK; its true channels read q 21-43.
     * The partner keeps the rule (a clipped true channel reads 12-15 deg there too), except between
     * two channels 8 MHz apart: one over Q_SUSPECT and one under it are an image and its true
     * channel. The level does not tell them apart: a dwell's peak also holds bursts 4 MHz off (on
     * the band edge, no decode), and pk tops out at 255, so a pick at 128 or more is never doubled.
     * Measured: from 5789 the sweep took 5785's image 5777 (q 55, pk 209) twice, the second time
     * confirmed (its trigger lifted to 19 deg), and the pair played it an hour */
    for (unsigned i = 0; i < nc; ++i) {
        unsigned p = pk[(c[i].mhz - GRID0) / 2], pb = b ? pk[(c[b - 1].mhz - GRID0) / 2] : 0;
        int im = b && (other || abs((int)(c[i].mhz - c[b - 1].mhz)) == 8)
                     ? image(&c[b - 1]) - image(&c[i])
                     : 0; /* > 0: i is no image, the best so far is */
        if (!b || im > 0 ||
            (!im &&
             (c[i].audio > c[b - 1].audio ||
              (c[i].audio == c[b - 1].audio && (p > pb || (p == pb && c[i].q < c[b - 1].q))))))
            b = i + 1;
    }
    if (b) *e = c[b - 1];
    for (int d = -8; b && !other && d <= 8;
         d += 16) { /* an alias decoded, its true channel not (clipped): twice the
                     * level (other: the lock's alias check runs on the pick) */
        unsigned n = e->mhz + d;
        unsigned i = 0;
        for (; i < nc && c[i].mhz != n; ++i) {}
        if (i < nc && image(&c[i]) && !image(e)) continue; /* n decoded as e's image */
        if (n >= GRID0 && n < GRID0 + 2 * GRID_N &&
            pk[(n - GRID0) / 2] > 2 * pk[(e->mhz - GRID0) / 2])
            e->mhz = n;
    }
    note(
        "# %cSEARCH %u%s q=%u audio=%u pk=%u channels=%u second=%u gain=%u lane=%u sweep_ms=%lld ms=%lld per=%lldppm\n",
        "PO"[other], b ? e->mhz : 0, b ? ".35" : "", b ? e->q : 0, b ? e->audio : 0,
        b ? pk[(e->mhz - GRID0) / 2] : 0, ch, n2, g % GAIN_LANE, g / GAIN_LANE, (NOW() - ts) / 1000,
        (NOW() - t0) / 1000, (s_per - PER100) * 1000000 / PER100);
    return b ? e->mhz : 0;
}

/* Aliases: at 8 MS/s a channel 8 MHz away folds onto the tuned one (4 MHz away lands on the band
 * edge) and carries the bar's constant header bits, weaker (12-16 dB) and at 15-27 deg phase error
 * against 5-7 on the true channel at a fitting gain; at a gain that clips the true channel both
 * read 12-14 deg. Mean q (0.25 deg) of up to 4 accepted bursts on mhz within HOLD_MS, 1000 none;
 * *pk the highest burst level. */
static unsigned qmean(unsigned gen, unsigned mhz, ev_t *e, bool *audio, unsigned *pk)
{
    unsigned s = 0, n = 0;
    ev_t f;
    /* events still queued are bursts from before the tune (another channel or gain: the gain
     * search's, the stored check's); left queued, they ended the dwell at once with their q and no
     * level (pk=0) */
    tune_to(mhz), xQueueReset(s_q), *audio = false, s_pk = 0, s_dwell = mhz,
                                    s_solo_ms = NOW() / 1000;
    for (int64_t end = NOW() + HOLD_MS * 1000LL;
         n < 4 && wait_ev(gen, (end - NOW()) / 1000 + 1, &f, mhz, 0);)
        s += f.q, ++n, *audio |= f.audio, *e = f;
    s_dwell = 0, *pk = s_pk / 16;
    return n ? s / n : 1000;
}

/* The channel among mhz and its +-4/+-8 MHz grid neighbours with the lowest phase error, 0 none; *e
 * its last burst, e->q the mean. Evidence: a burst measured there with audio, or header only on the
 * stored pair (header constants matched) or with any: the switch to the other group from the side
 * check, whose channels may send header-only bursts while that group is silent (the partner then
 * passes # PROBE, both channels at a healthy rate); an alias is still refused by the level of its
 * true channel 8 MHz away, which decodes header-only bursts too. Twice the level of the others wins
 * (bursts on e's grid only), else the lowest q. mhz and its +-4 neighbours are measured at the gain
 * search's index on mhz, the +-8 neighbours 12 lower: an 8 MS/s image 8 MHz away is 12-16 dB below
 * its true channel (measured, filter code 60), so if mhz is an image its true channel lands in the
 * band there instead of clipping at the image's index (measured: at 77, 5805 read q 40 and lost to
 * its image 5797, q 52), and if mhz is the true channel its images sit 24-28 dB under the band and
 * decode nothing. A channel 4 MHz away leaks at about -1 dB but on the band edge, where it does not
 * decode: no evidence, and no level advantage. The lock channel only: a partner's aliases are
 * measured by the partner sweep itself (retuned with a DC calibration the found partner read q 62
 * header-only or nothing within HOLD_MS, its alias 8 MHz away q 54 with audio) */
static unsigned dealias(unsigned gen, unsigned mhz, ev_t *e, bool any)
{
    static const int8_t d[] = {0, -8, -4, 4, 8};
    unsigned best = 0, bq = 1000, q0 = 1000, bp = 0, p;
    bool audio;
    ev_t f;
    gain_search(gen, mhz, GAIN_LO);
    unsigned g = rx_gain_now(), g8 = rx_agc() && g % GAIN_LANE > 32 ? g - 12 : g;
    s_solo10 = (uint32_t)(e->t_us * 10), s_solo = true;
    for (int i = 0; i < 5 && gen == s_gen; ++i) {
        unsigned m = mhz + d[i], q;
        if (m < GRID0 || m > GRID0 + 2 * (GRID_N - 1) || m == 5855 || m == 5865) continue;
        rx_gain(d[i] == 8 || d[i] == -8 ? g8 : g);
        q = qmean(gen, m, &f, &audio, &p);
        if (!i) q0 = q;
        if (q == 1000 || (!audio && !any && m != s_st.mhz[0] && m != s_st.mhz[1]))
            continue; /* no evidence */
        if (!best || p > 2 * bp || (2 * p >= bp && q < bq)) bq = q, bp = p, best = m, *e = f;
    }
    s_solo = false;
    rx_gain(best && best != mhz ? g8
                                : g); /* moved to the true channel 8 MHz away: about its own gain */
    if (best) e->q = bq, acq_alias_n += best != mhz;
    note("# ALIAS %u.35 q=%u -> %u%s q=%u pk=%u%s\n", mhz, q0, best, best ? ".35" : "", bq, bp,
         bq > Q_SUSPECT ? " suspect" : "");
    return best;
}

/* ---- Hop: both channels of the pair on one radio -------------------------------------------
 * An esp_timer moves the LO (rx_hop: RF PLL only) lead us before each predicted burst start,
 * alternating A, B one frame apart; every accepted burst pulls the slot grid toward its start. */
/* frame, 0.1 us; 0.05 us long to 0.08 us short of the measured frame (1-29 ppm over PER100 / 2),
 * the tracking absorbs it */
#define SLOT10 45200
static esp_timer_handle_t s_hop_t;
/* lead: the switch before the slot (call 460-540 us, then the LO settles and the blank runs), s_hl
 * the one in use (a `hop lead` change applies from the next hop): 600 us more on a pair more than
 * 16 MHz apart. Measured on the right group 5773/5849 (76 MHz apart, 5849 at index 82): at a lead
 * of 600 and 800 us 5849 decoded in a quarter of its slots, at 1000 in 94 %, at 1200 and 1400 in
 * all (5773 q 10 deg against 5 at 600); the left group 5801/5809 (8 MHz) hopped without a miss at
 * 600 and 1200 alike. Two steps, no curve over the distance between 8 and 76 MHz. 750, not 600:
 * after a short burst the record write and USB interrupts stretch the call to 560-615 us, and at
 * 600 the blank then ended up to 136 us into the burst (missed). blank: the gate ignores this long
 * after the switch */
static volatile unsigned s_lead = 750, s_hl = 750, s_blank_us = 50;
static volatile uint32_t
    s_next10; /* start of the slot of the next switch, 0.1 us (esp_timer x 10, mod 2^32) */
static volatile int32_t s_corr10; /* correction from the bursts, applied at the next switch */
static volatile uint32_t s_hops, s_late, s_hit[2], s_lo_sum, s_lo_max;
volatile unsigned acq_empty[2]; /* ++ only in hop_cb (esp_timer task, above the gate and send tasks
                                 * on the one core), which only store 0: no update is lost */

static uint32_t now10(void) { return (uint32_t)(NOW() * 10); }

static void hop_arm(uint32_t t10)
{
    int32_t d = (int32_t)(t10 - s_hl * 10 - now10()) / 10;
    esp_timer_start_once(s_hop_t, d > 0 ? d : 0);
}

/* The slot 3 hops back (13.6 ms ago, its burst decoded by now): no accepted burst within 300 us of
 * it, queue a MISS with the gate's bursts from 1 ms before to 3 ms after its start */
static void miss_check(miss_t *m)
{
    if (!m->t) return;
    for (unsigned i = 0; i < 8; ++i)
        if ((uint32_t)abs((int32_t)(s_dg->ht[i] - m->t)) < 300) return;
    m->ng = 0, m->wrap = (int32_t)(s_dg->gb[s_dg->gbi % GB_N].t - (m->t - 1000)) > 0;
    for (unsigned i = 0; i < GB_N; ++i) {
        gb_t g = s_dg->gb[i];
        if ((uint32_t)(g.t - (m->t - 1000)) < 4000) {
            if (m->ng < 3) m->g[m->ng] = g;
            ++m->ng;
        }
    }
    if (s_dg->qw - s_dg->qr < 8) s_dg->q[s_dg->qw++ % 8] = *m;
    else ++s_dg->lost;
}

/* 99th percentile of the hop call times since the hop schedule started: the upper edge of its 10 us
 * bin, us */
static unsigned lo_p99(void)
{
    if (!s_dg_on) return 0;
    uint32_t n = 0, c = 0, k = 0;
    for (; k < 64; ++k) n += s_dg->loh[k];
    for (k = 0; k < 63 && (c += s_dg->loh[k]) * 100 < n * 99; ++k);
    return 110 + k * 10;
}

static void hop_cb(void *arg)
{
    if (!s_hop_run) return;
    uint32_t t = s_next10 + __atomic_exchange_n(&s_corr10, 0, __ATOMIC_RELAXED);
    bool late = (int32_t)(now10() - (t - s_hl * 10)) > 1000;
    s_late += late; /* switch started 100 us late or more */
    miss_t *m = s_dg_on ? &s_dg->sl[s_hops % 4] : NULL;
    if (m)
        miss_check(m), *m = (miss_t){.t = (uint32_t)NOW() + (int32_t)(t - now10()) / 10,
                                     .mhz = s_hch[s_k],
                                     .gl = rx_gain_of(s_k),
                                     .nf = rx_nf(),
                                     .late = late};
    int r = rx_agc() ? agc_ramp((unsigned *)&acq_empty[s_k], rx_gain_of(s_k), gain_max())
                     : -1; /* before rx_hop */
    if (r >= 0) rx_ramp(s_k, r);
    uint32_t us = rx_hop(s_hch[s_k], s_k, s_blank_us);
    if (m) m->lo_us = us;
    s_lo_sum += us, s_lo_max = us > s_lo_max ? us : s_lo_max, ++s_hops;
    if (s_dg_on) ++s_dg->loh[us < 100 ? 0 : us >= 730 ? 63 : (us - 100) / 10];
    s_k ^= 1, s_next10 = t + SLOT10;
    hop_arm(s_next10);
}

static void hop_start(unsigned a, unsigned b, int64_t ta) /* ta: start of an A burst, us */
{
    s_hl = s_lead + (abs((int)a - (int)b) > 16 ? 600 : 0);
    int64_t k = (NOW() - ta + s_hl + 500) * 10 / SLOT10 + 1; /* first slot far enough ahead */
    s_hch[0] = a, s_hch[1] = b, s_k = k & 1, s_corr10 = 0;
    s_next10 = (uint32_t)(ta * 10 + k * SLOT10);
    s_hops = s_late = s_hit[0] = s_hit[1] = s_lo_sum = s_lo_max = 0,
    acq_empty[0] = acq_empty[1] = 0;
    if (!s_dg) s_dg = heap_caps_calloc(1, sizeof(*s_dg), MALLOC_CAP_RTCRAM);
    if (s_dg)
        memset(s_dg->sl, 0, sizeof(s_dg->sl)), memset(s_dg->loh, 0, sizeof(s_dg->loh)),
            s_dg->qr = s_dg->qw;
    s_dg_on = s_dg != NULL;
    s_hop_run = true;
    hop_arm(s_next10);
}

/* The burst on a (tuned) the hop grid starts from: one with audio or 8 segments within 0.5 s, as
 * partner() takes its reference; the bar's header-only bursts on a in the partner's frames would
 * put the partner's slots on a's frames. None (a pause): the last header-only one. false: no burst
 * within LOST_MS */
static bool hop_anchor(unsigned gen, unsigned a, ev_t *e)
{
    ev_t f;
    bool any = false;
    for (int64_t end = NOW() + 500000; NOW() < end && wait_ev(gen, LOST_MS, &f, a, 0);)
        if (*e = f, any = true, (f.audio || f.nseg >= 8) && !image(&f)) return true;
    return any;
}

static bool near(int64_t t_us, uint32_t ref10, int32_t per10)
{
    int32_t d = (int32_t)((uint32_t)(t_us * 10) - ref10) % per10;
    return abs((d + per10 + per10 / 2) % per10 - per10 / 2) < 3000;
}

/* Does a burst starting at t_us (gate) sit on the grid: hopping, the slot grid; one channel, its
 * own bursts? (else: replies, neighbours, the frames between; not dumped) */
bool acq_on_grid(int64_t t_us)
{
    if (s_hop_run) return near(t_us, s_next10, SLOT10);
    return !s_solo || (uint32_t)(NOW() / 1000) - s_solo_ms > 500 || near(t_us, s_solo10, PERIOD10);
}

/* Does the software AGC step on a burst (gate.c)? On the grid (replies, images and other senders
 * off it do not drive the gain) and over 300 us: the parts of a shadowed burst the gate fragments
 * count too (on a recorded walk the gain stood still under the gate's 112-780 us bursts); a reply
 * is 68 us, and so are the bar's header-only silence frames (64 us), which stop the empty-slot ramp
 * instead (acq_symbols) */
bool acq_agc_in(int64_t t_us, uint32_t len_us) { return len_us > AGC_LEN_US && acq_on_grid(t_us); }

static void hop_stop(void) { s_hop_run = false, esp_timer_stop(s_hop_t); }

/* An accepted burst within 300 us of the slot grid pulls it by a quarter of the error */
static void hop_track(const ev_t *e)
{
    int32_t d = (int32_t)((uint32_t)(e->t_us * 10) - s_next10 - s_corr10) % SLOT10;
    d = (d + SLOT10 + SLOT10 / 2) % SLOT10 - SLOT10 / 2;
    if (abs(d) > 3000) return;
    __atomic_fetch_add(&s_corr10, d / 4, __ATOMIC_RELAXED);
    ++s_hit[e->mhz == s_hch[1]];
    if (s_dg_on) s_dg->ht[s_dg->hti++ % 8] = (uint32_t)e->t_us;
}

static void clear(void)
{ memset(&s_st, 0, sizeof(s_st)), memset(s_id, 0, sizeof(s_id)), s_st.off_hz = OFF_NONE; }

static uint8_t s_nvs; /* the acq record at boot: 0 loaded, 1 none stored, 2 unreadable (a read
                         error, a short blob) */
static bool s_unread; /* boot found no record: no blob is written until one holds the header
                         constants and a pair */

/* Written only when it changed: the header constants, pair, auto flag, a side's last pair, or the
 * carrier by more than 2 kHz (it drifts by a few hundred Hz between locks; the gain settings never
 * count). Every autoplay boot (auto) and every verified lock used to rewrite it with a new count,
 * and NVS entries cost DRAM the I2S channel needs. NVS itself skips an unchanged agc_t. Never while
 * audio plays: the flash accesses (the read of the stored blob included) stall every task running
 * from flash and the I2S callback (not IRAM-safe) with them, so the DMA repeats its queued buffers
 * (audible) and the bursts in flight are decoded late (measured: each verified pair stored
 * mid-play, the acq task 1.3 + 2.0 ms over two bursts, 3 bursts pushed up to 8.4 ms after their
 * time). Callers: the lock phase (side learned), console commands, and the lock loop's deferred
 * store of a verified pair (s_pend). */
static void store(store_t *st)
{
    nvs_handle_t h;
    store_t o;
    size_t n = sizeof(o);
    for (int i = 0; i < 10; ++i) st->id[i] = s_id[i / 5] >> (32 - 8 * (i % 5));
    ++acq_save_n;
    esp_err_t r = nvs_open("Open-Ensemble", NVS_READWRITE, &h);
    if (!r) {
        bool same = !nvs_get_blob(h, "acq", &o, &n) && n == sizeof(o) &&
                    !memcmp(&o, st, offsetof(store_t, cen)) &&
                    !memcmp(o.gp, st->gp, sizeof(o.gp)) && abs(o.cen[0] - st->cen[0]) <= 2 &&
                    abs(o.cen[1] - st->cen[1]) <= 2 &&
                    llabs((int64_t)o.off_hz - st->off_hz) <= 2000;
        /* a failed load cleared the state; the `auto` of autoplay used to write that empty record
         * over the stored pair. The pair on flash (if any) stays until a lock has found the header
         * constants and a pair */
        if (!same && s_unread && !(st->have && st->mhz[0] && st->mhz[1]))
            note("# NVS kept: no header constants and pair\n");
        else if (!same)
            s_unread = false, st->count++, st->up_s = NOW() / 1000000,
            r = nvs_set_blob(h, "acq", st, sizeof(*st)), st->count -= !!r;
        if (!r) r = nvs_set_u8(h, "agc_t", rx_agc_t);
        if (!r) r = nvs_set_u8(h, "chan", s_chan);
        if (!r) r = nvs_set_u8(h, "hq", pcm_hq);
        if (!r) r = nvs_set_u8(h, "i2s_gain", (uint8_t)i2s_gain_db);
        if (!r) r = nvs_commit(h);
        nvs_close(h);
    }
    if (r) note("# ERR store %d\n", r);
}
static void save(void) { store(&s_st); }
static store_t s_pend; /* a verified pair to store when playout is next interrupted */
static bool s_pend_on;
static void save_pending(void)
{
    if (!s_pend_on) return;
    s_pend_on = false, store(&s_pend), s_st.count = s_pend.count, s_st.up_s = s_pend.up_s;
}

/* The side from the group bits of e's channel (acq_vote; both carriers demodulated meanwhile,
 * acq_learn), without hopping, from e's grid on: until the votes decide, 50 audio bursts come or 1
 * s passes. *nb audio bursts; e: the last audio burst. Returns acq_vote's side: 1 left, 2 right, 3
 * the third group, 0 undecided */
static int hside(unsigned gen, ev_t *e, unsigned *nb)
{
    ev_t f;
    unsigned st = 0;
    tune_to(e->mhz), xQueueReset(s_q), *nb = 0, s_hv = 0, s_vmhz = e->mhz;
    s_solo10 = (uint32_t)(e->t_us * 10), s_solo_ms = NOW() / 1000, s_solo = true;
    for (int64_t end = NOW() + 1000000;
         *nb < 50 && !acq_vote(&st, 0) && wait_ev(gen, (end - NOW()) / 1000 + 1, &f, e->mhz, 0);
         st = s_hv) {
        if (!f.audio || image(&f)) continue;
        ++*nb, *e = f;
        s_solo10 = (uint32_t)(f.t_us * 10), s_solo_ms = NOW() / 1000;
    }
    s_solo = false, s_vmhz = 0, st = s_hv;
    return acq_vote(&st, 0);
}

/* Is mhz the bar's third group? Its group bits (acq_vote; both carriers demodulated meanwhile,
 * acq_learn) on the burst grid of t_us (us), until they decide, a 10 or 11 comes (no third group),
 * 4 of its bursts gave no vote (the header not read) or 250 ms pass: the left group shows a 10
 * within 3 of its bursts, the right group an 11 in each, the third group decides in THIRD_N (145
 * ms) */
static bool gvote(unsigned gen, unsigned mhz, int64_t t_us)
{
    ev_t f;
    unsigned st = 0, n = 0;
    tune_to(mhz), xQueueReset(s_q), s_hv = 0, s_vmhz = mhz;
    s_solo10 = (uint32_t)(t_us * 10), s_solo_ms = NOW() / 1000, s_solo = true;
    for (int64_t end = NOW() + 250000; wait_ev(gen, (end - NOW()) / 1000 + 1, &f, mhz, 0);)
        if (st = s_hv, acq_vote(&st, 0) || st >> 2 & 7 || (!st && ++n >= 4)) break;
    s_solo = false, s_vmhz = 0, st = s_hv;
    return acq_vote(&st, 0) == 3;
}

/* # MISS <MHz> t=<slot us> g=<gain setting> lo=<hop call us> late nf gate=<gate bursts from 1 ms
 * before to 3 ms after the slot start>[ wrap: older ones overwritten] then per burst (up to 3) <dt
 * us from the slot>:<len us>:<peak dB over the floor>:<rms 0.1 LSB>; lost=<reports dropped, queue
 * full> */
static void miss_say(const miss_t *m)
{
    char b[96];
    int n = 0;
    if (!rx_trace())
        return; /* formatted only when printed: up to 8 a second, 0.5 ms of the acq task, which
                 * preempts the decode */
    for (unsigned i = 0; i < m->ng && i < 3; ++i)
        n += snprintf(b + n, sizeof(b) - n, " %ld:%u:%d:%u", (long)(int32_t)(m->g[i].t - m->t),
                      m->g[i].len, m->g[i].pk ? (int)(10 * log10f(m->g[i].pk / 16.0f)) : 0,
                      m->g[i].rms);
    b[n] = 0;
    note("# MISS %u t=%lu g=%u lo=%u late=%u nf=%u gate=%u%s%s lost=%lu\n", m->mhz, m->t, m->gl,
         m->lo_us, m->late, m->nf, m->ng, m->wrap ? " wrap" : "", b, s_dg->lost);
}

/* A partner found with header-only bursts only (nothing tells it from the other group's channel or
 * an image): the pair hops for 1 s and the partner must bring at least half the lock channel's
 * bursts. Measured: 5793 (q 14 deg, audio=0, side unknown) was taken and hopped at 70-80 misses a
 * second, above the 30 % repair rule. In a pause (no audio anywhere) the hop grid starts from a
 * header-only burst (hop_anchor), which may be one of a's in the partner's frames and reject a true
 * partner (the sweep then runs again, REPAIR nopartner) */
static bool probe(unsigned gen, unsigned a, unsigned b, unsigned gb)
{
    ev_t e;
    unsigned n[2] = {0};
    tune_to(a);
    if (!hop_anchor(gen, a, &e)) return false;
    rx_hop_seed(b, gb), hop_start(a, b, e.t_us);
    for (int64_t end = NOW() + 1000000; wait_ev(gen, (end - NOW()) / 1000 + 1, &e, 0, 0);)
        hop_track(&e), ++n[e.mhz == b];
    hop_stop();
    note("# PROBE %u.35 hit=%u,%u%s\n", b, n[0], n[1], 2 * n[1] >= n[0] && n[0] ? "" : " rejected");
    return 2 * n[1] >= n[0] && n[0];
}

static void lock_loop(unsigned gen)
{
    unsigned a = 0;               /* nonzero after a repair: a kept, its partner searched again */
    int64_t rep[REP_MAX] = {0};   /* the last repairs (us), oldest first */
    ev_t o;                       /* the other group's burst when switching to it */
    bool sw = false, via = false; /* via: locked on the other group from the side check */
    s_tries = 0;
    unsigned w =
        (s_chan & 3) == 3
            ? 1
            : s_chan & 3; /* a feed switch to the other side: its last pair first. Measured:
                           * from the stored pair of the other group a switch took 4.4-7.9 s (lock
                           * there, side check, other-group sweep, gain search, alias check, partner
                           * sweep); a pair gone since falls back to the scan */
    int16_t *gp = s_st.gp[w ? w - 1 : 0];
    if (w && s_side != w && gp[0] && s_st.mhz[0] != gp[0] && s_st.mhz[0] != gp[1])
        s_st.mhz[0] = gp[0], s_st.mhz[1] = gp[1], s_st.cen[0] = gp[2], s_st.cen[1] = gp[3],
        s_st.gl[0] = s_st.gl[1] = 0;
    unsigned b = 0, gb = 0; /* partner, its gain setting (the sweep's, then the AGC's) */
    unsigned gl0 = GAIN_LO; /* gain search and scan start after a LOST: the setting of the lock
                             * channel's last burst, at least 60 (a hold or `gain N` may have left
                             * it far under the bar's level) */
    unsigned cf = 0, cq = Q_SUSPECT; /* channel the partner sweep found again after its repair, its
                                        suspect level */
    unsigned rd = 0, rq = 0;         /* channel dropped by the last repair, its mean q (0.25 deg) */
    bool recheck = false;            /* side check again on the kept pair (acq_side_due) */
    int64_t t_side = NOW();          /* last side check */
    int64_t t_gone = NOW() - 60000000; /* last sweep past the repair cap for a partner gone */
    while (gen == s_gen) {
        ev_t e, f;
        int64_t t0 = NOW();
        rx_agc_hold(true); /* every dwell measures at the gain it set, not one the AGC moved from
                              the last channel */
        bool ok = a && (tune_to(a), wait_ev(gen, LOST_MS, &e, a, 0));
        if (!ok) {
            s_lock = a = 0, recheck = false, cf = rd = 0, cq = Q_SUSPECT, via = false;
            if (sw)
                e = o, sw = false, via = true; /* the other group's channel from the side check */
            else {
                if (gl0 != GAIN_LO)
                    rx_gain(gl0); /* the AGC off: no gain search, the scan runs at it */
                gain_search(gen, s_st.mhz[0], gl0), gl0 = GAIN_LO;
                for (int i = 0; i < 2 && !ok; ++i) /* the channel's own burst: an 8 MHz image
                                                    * anchors dealias on the image's frames */
                    for (int64_t end = NOW() + HOLD_MS * 1000LL;
                         s_st.mhz[i] && (ok || (tune_to(s_st.mhz[i]), true)) &&
                         wait_ev(gen, (end - NOW()) / 1000 + 1, &f, s_st.mhz[i], 0);)
                        if (e = f, ok = true, !image(&f)) break;
                if (!ok && !scan(gen, &e)) {
                    note("# NOLOCK ms=%lld\n", (NOW() - t0) / 1000);
                    continue;
                }
            }
            bool stored = e.mhz == s_st.mhz[0] || e.mhz == s_st.mhz[1];
            a = stored && e.q <= Q_SUSPECT ? e.mhz : dealias(gen, e.mhz, &e, via);
            if (gen != s_gen) break;
            if (!a) {
                note("# NOLOCK ms=%lld\n", (NOW() - t0) / 1000);
                continue;
            } /* no evidence */
            if (s_st.off_hz == OFF_NONE || e.audio) s_st.off_hz = e.off_hz;
            note("# LOCK %u.35 ms=%lld stream=%c audio=%d off=%ld id=%010llx\n", a,
                 (NOW() - t0) / 1000, "LU"[e.half], e.audio, e.off_hz, s_id[0]);
        }
        if (!recheck) {
            int cen_a = 350 + e.off_hz / 1000;
            /* found again: its own last setting (the sweep's is the lock channel's, where a partner
             * 11 dB stronger clipped and failed the probe) */
            for (int k = 0; k < 2;
                 ++k) { /* a partner whose group bits name the third group: once more without it */
                b = partner(gen, a, &e.t_us, &f, false), gb = b && b == s_pg[0] ? s_pg[1] : f.gl;
                if (!b || !gvote(gen, b, f.t_us)) break;
                third_add(b), b = 0;
            }
            if (b && !f.audio && s_hop_on && !probe(gen, a, b, gb)) b = 0;
            if (gen != s_gen) break;
            if (rd && b == rd) { /* found again: the sweep measured its 8 MHz neighbours */
                cq = acq_confirm(rq, cf == b ? cq : 0), cf = b;
                note("# CONFIRM %u.35 q=%u suspect=%u\n", b, rq / 4, cq / 4);
            }
            rd = 0;
            unsigned own = s_st.mhz[0] == a ? s_st.mhz[1] : s_st.mhz[1] == a ? s_st.mhz[0] : 0;
            if (b || own) s_own[0] = a, s_own[1] = b ? b : own;
            s_st.mhz[0] = a, s_st.mhz[1] = b, s_st.cen[0] = cen_a,
            s_st.cen[1] = b ? 350 + f.off_hz / 1000 : 0;
            s_st.gl[0] = rx_gain_of(0), s_st.gl[1] = b ? gb : 0;
            note("# PAIR %u.35 %u%s ms=%lld cen=%d,%d\n", a, b, b ? ".35" : "", (NOW() - t0) / 1000,
                 s_st.cen[0], s_st.cen[1]);
        } else s_tries = 2, recheck = false; /* one attempt */
        /* side check, once per group (a repair keeps the group): find the other group, order the
         * two in the frame */
        unsigned want = (s_chan & 3) == 3 ? 1 : s_chan & 3, lead = s_chan >> 2;
        if (a != s_gs[0] && a != s_gs[1]) s_side = s_by = 0;
        /* the third group (group bits 01 only) is no feed, whatever the side wanted: no L0, its
         * bursts L1 and U1 */
        if (!want && !s_learn && gvote(gen, a, e.t_us)) {
            third_add(a), s_st.mhz[0] = s_st.mhz[1] = 0, a = 0;
            continue;
        }
        if (s_learn ||
            (want && s_side != want && (s_tries < 3 || via))) { /* via: one check on a switch */
            via = false;
            /* the header's group bits decide (by=header, 4 votes in a row, header-only bursts too).
             * Without a decision on ours the other group is measured, and its group bits name ours.
             * Without one there either the frame order (learned) decides while audio comes; without
             * audio on either group (under 10 audio bursts in a check) nothing decides: the side
             * stays unknown (by=none), this group plays on, muted, and the check runs again once
             * audio comes (acq_side_due). Measured: the frame order alone there locked the wrong
             * group */
            unsigned nb[2] = {0}, c = 0;
            int hs[2] = {hside(gen, &e, &nb[0]), 0};
            if (hs[0] == 3) { /* the third group: searched again without it (a stored pair there
                                 forgotten) */
                third_add(a), s_st.mhz[0] = s_st.mhz[1] = 0, a = 0;
                continue;
            }
            bool quiet = nb[0] < 10 && !hs[0];
            if (s_learn || hs[0] != (int)want) c = partner(gen, a, &e.t_us, &o, true);
            if (gen != s_gen) break;
            if (!hs[0] && c) { /* at the other group's own gain: its level differs by several dB */
                unsigned g = rx_gain_now();
                gain_search(gen, c, GAIN_LO), hs[1] = hside(gen, &o, &nb[1]), rx_gain(g);
                quiet = quiet && nb[1] < 10 && !hs[1];
                if (hs[1] == 3) third_add(c), c = 0; /* the third group is no other group */
                else if (hs[1]) hs[0] = 3 - hs[1];   /* the other group's header names ours */
            }
            int64_t dt = o.t_us - e.t_us;
            int s = c ? acq_side(dt, s_per, s_learn ? s_learn : lead) : 0;
            if (s_learn && s)
                s_chan = (s_chan & 3) | s << 2, s_side = s_learn, s_by = 3,
                save(); /* s: who leads */
            else if (!s_learn && hs[0]) s_side = hs[0], s_by = 1;
            else if (!s_learn) s_side = quiet ? 0 : lead ? s : 0, s_by = s_side ? 2 : quiet ? 4 : 5;
            s_gs[0] = a, s_gs[1] = b, s_learn = 0, lead = s_chan >> 2;
            if (s_side && b)
                memcpy(s_st.gp[s_side - 1], (int16_t[4]){a, b, s_st.cen[0], s_st.cen[1]},
                       sizeof(s_st.gp[0]));
            s_tries = s_side == want ? 0 : quiet ? s_tries : s_tries + 1, t_side = NOW();
            note(
                "# SIDE %u.35 other=%u%s dt=%lld side=%c order=%c want=%c audio=%u,%u hdr=%c by=%s\n",
                a, c, c ? ".35" : "", c ? dt : 0, "-LR"[s_side], "-LR"[lead], "-LR"[want], nb[0],
                nb[1], "-LR" [hs[0]], (const char *const[]) {
                    "-", "header", "order", "learned", "none", "undecided"
                }[s_by]);
            if (want && s_side && s_side != want && c) {
                a = 0, sw = true;
                continue;
            } /* lock the other group */
            if (want && s_side != want && !quiet && s_tries < 3)
                continue; /* undecided, other group not found: again */
        }
        tune_to(a), s_lock = a, rx_agc_hold(false);
        bool hop = s_hop_on && b && hop_anchor(gen, a, &e), repair = false;
        if (hop) rx_hop_seed(b, gb), hop_start(a, b, e.t_us);
        unsigned hit[2] = {0}, aud[2] = {0}, qs[2] = {0}, bad = 0, good = 0, saved = 0, gk = 0,
                 dcr = 0;
        bool ver =
            false; /* the pair had a verified second (both channels with audio at a healthy rate) */
        unsigned zero = 0; /* seconds in a row without a partner burst */
        s_solo_ms = NOW() / 1000 - 1000, s_solo = !hop;
        int64_t t_aud = NOW(); /* the last audio burst */
        for (int64_t next = NOW() + 1000000;
             !repair && !recheck && wait_ev(gen, hop ? FADE_MS : LOST_MS, &e, hop ? 0 : a, 0);) {
            int k = b && e.mhz == b;
            if (!k) gl0 = e.gl < 60 ? 60 : e.gl;
            s_st.off_hz += (e.off_hz - s_st.off_hz) / 8, ++hit[k], aud[k] += e.audio, qs[k] += e.q;
            /* a verified pair is stored once no audio came for 100 ms, on the air and into the I2S
             * ring: the ring (at most 92 ms) has played out as silence, so the stall of the flash
             * write repeats silent buffers. Measured: continuous music never left a whole second
             * without audio, and the pair stayed unstored; the song's gaps (0.3 s at Spotify's
             * repeat) do */
            if (e.audio) t_aud = NOW();
            else if (s_pend_on && NOW() - t_aud >= 100000 &&
                     (uint32_t)NOW() - i2s_audio_us() >= 100000)
                save_pending();
            if (hop) hop_track(&e);
            else if (e.audio) s_solo10 = (uint32_t)(e.t_us * 10), s_solo_ms = NOW() / 1000;
            if (!s_hop_on || NOW() < next) continue;
            next += 1000000;
            if (hop)
                note(
                    "# HOP hops=%lu hit=%lu,%lu miss=%ld late=%lu lo_us=%lu max=%lu p99=%u lead=%u settle=%u blank=%u q=%u,%u\n",
                    s_hops, s_hit[0], s_hit[1], (long)(s_hops - s_hit[0] - s_hit[1]), s_late,
                    s_lo_sum / (s_hops ? s_hops : 1), s_lo_max, lo_p99(), s_hl, rx_settle_us,
                    s_blank_us, hit[0] ? qs[0] / hit[0] / 4 : 0, hit[1] ? qs[1] / hit[1] / 4 : 0);
            for (; hop && s_dg_on && s_dg->qr != s_dg->qw; ++s_dg->qr)
                miss_say(&s_dg->q[s_dg->qr % 8]);
            if (hop) rx_dc_check(&dcr);
            /* suspect: a channel's mean q this second above 12 deg (an alias; the single bursts of
             * the lock and the partner search read 12-15 deg on the true channels too while the
             * gain clipped them) */
            unsigned qt[2] = {a == cf ? cq : Q_SUSPECT, b == cf ? cq : Q_SUSPECT};
            bool sus;
            int h, al = acq_second(hit, aud, qs, qt, b, &h, &sus);
            ver |= h > 0, zero = hit[1] ? 0 : zero + 1;
            if (b && !ver && !h && acq_health(hit, aud, 50) < 0)
                h = -1; /* unverified: half the rate, 2 s */
            bad = h < 0 || al >= 0 ? bad + 1 : 0, good = h > 0 && hop && !sus ? good + 1 : 0;
            /* only a verified pair goes to NVS, and not while it plays: kept, and stored after 100
             * ms without audio (above), in the sweep of the next partner search (repair, side
             * retry) or at a loss */
            if (good == SAVE_S && s_st.autom && !saved)
                s_st.gl[0] = rx_gain_of(0), s_st.gl[1] = rx_gain_of(1), s_pend = s_st,
                s_pend_on = true, saved = 1;
            if (bad >= (b && !ver ? 2 : BAD_S)) {
                int w = h < 0 ? hit[1] < hit[0] : al; /* the bad channel */
                unsigned q0 = hit[0] ? qs[0] / hit[0] / 4 : 0, q1 = hit[1] ? qs[1] / hit[1] / 4 : 0;
                const char *why = !b ? "nopartner" : h < 0 ? "rate" : "alias";
                /* past the cap once a minute when the partner sent nothing for 3 s: its channel is
                 * gone (a re-plan), not fading; held, the board played partnerless for 40 s */
                /* no partner found: the sweep (1.2-2.2 s off the lock channel, its frames lost)
                 * runs again once, then once a minute; the sweeps at 3, 7 and 12 s and one a minute
                 * cut the audio each time. A partner missed by two sweeps plays half the frames up
                 * to a minute */
                bool ok = b ? acq_repair_ok(rep, NOW()) : NOW() - t_gone >= 60000000;
                if (!b && ok) t_gone = NOW();
                if (!ok && zero >= 3 && NOW() - t_gone >= 60000000)
                    ok = true, t_gone = NOW(), why = "gone";
                if (!ok) { /* keep the pair and look again in BAD_S */
                    bad = 0;
                    note("# REPAIR held %u.35 hit=%u,%u q=%u,%u why=%s (%d in 60 s)\n", w ? b : a,
                         hit[0], hit[1], q0, q1, why, REP_MAX);
                } else {
                    note("# REPAIR %u%s hit=%u,%u q=%u,%u why=%s keep %u.35\n", w ? b : a,
                         w && !b ? "" : ".35", hit[0], hit[1], q0, q1, why, w ? a : b);
                    gk =
                        rx_gain_of(!w); /* the kept channel's index: the partner sweep runs at it */
                    rd = w ? b : a, rq = hit[w] ? qs[w] / hit[w] : 0;
                    if (!w) a = b, s_st.cen[0] = s_st.cen[1];
                    s_st.mhz[0] = a, s_st.mhz[1] = 0, ++acq_repair_n, repair = true;
                }
            }
            bool heard =
                s_by == 4 && aud[0] >= 10; /* side unknown for want of audio, and audio now */
            if (!repair &&
                acq_side_due(want, s_side, heard, NOW() - t_side)) { /* the other group, again */
                recheck = true, gk = rx_gain_of(0);
                note("# SIDE retry %u.35 side=%c want=%c after=%llds\n", a, "-LR"[s_side],
                     "-LR"[want], (NOW() - t_side) / 1000000);
            }
            hit[0] = hit[1] = aud[0] = aud[1] = qs[0] = qs[1] = 0;
        }
        if (hop) s_pg[0] = b, s_pg[1] = gb = rx_gain_of(1), hop_stop();
        /* a request (console) ends play with up to 92 ms of audio in the I2S ring, and the tuned
         * channel still decodes: muted, the ring plays out as silence in 100 ms, so the stall of
         * the store repeats silent buffers */
        if (!repair && !recheck && gen != s_gen && s_pend_on)
            s_hush = true, vTaskDelay(pdMS_TO_TICKS(100));
        if (!repair && !recheck)
            save_pending(); /* lost (or a new request): no audio; a repair stores in its sweep */
        s_hush = false;
        if (repair || recheck) rx_gain(gk);
        s_solo = false;
        if (gen == s_gen && !repair && !recheck) note("# LOST %u.35\n", a);
        if (!repair && !recheck) a = 0;
    }
    s_lock = 0;
}

static void acq_task(void *arg)
{
    for (;;) {
        unsigned gen = s_gen;
        s_demod = s_req == 2;
        xQueueReset(s_q); /* no events from before the request */
        if (s_req == 1) scan(gen, NULL);
        else if (s_req == 2) lock_loop(gen);
        rx_agc_hold(false);
        if (gen == s_gen) s_req = 0, s_demod = false, ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    }
}

bool acq_command(const char *line)
{
    int req = -1;
    unsigned v, w;
    if (!strcmp(line, "scan")) req = 1;
    else if (!strcmp(line, "hop on") || !strcmp(line, "hop off"))
        s_hop_on = line[5] == 'n', req = s_req == 2 ? 2 : -1;
    else if (sscanf(line, "pair %u %u", &v, &w) == 2 && v >= GRID0 && w >= GRID0 && v < 6000 &&
             w < 6000) {
        int c = s_st.off_hz != OFF_NONE ? 350 + s_st.off_hz / 1000 : 350;
        s_st.mhz[0] = v, s_st.mhz[1] = w, s_st.cen[0] = s_st.cen[1] = c,
        s_st.gl[0] = s_st.gl[1] = 0, req = s_req == 2 ? 2 : -1;
    } else if (sscanf(line, "hop lead %u", &v) == 1 && v >= 20 && v <= 2000)
        s_hl += v - s_lead, s_lead = v;
    else if (sscanf(line, "hop settle %u", &v) == 1 && v >= 20 && v <= 300) rx_settle_us = v;
    else if (sscanf(line, "hop blank %u", &v) == 1 && v <= 1000) s_blank_us = v;
    else if (!strcmp(line, "lock")) req = 2;
    else if (!strcmp(line, "release")) req = 0; /* stop following */
    else if (!strcmp(line, "auto")) s_st.autom = 1, save(), req = 2;
    else if (!strcmp(line, "auto off")) s_st.autom = 0, save();
    else if (!strcmp(line, "store")) save();
    else if (!strncmp(line, "chan", 4) && (!line[4] || line[4] == ' ')) {
        static const char *const nm[4] = {"any", "left", "right", "bass"};
        for (v = 0; v < 4 && strcmp(line + 5 - !line[4], nm[v]); ++v) {}
        if (v < 4) {
            nvs_handle_t h;
            if (v != (s_chan & 3))
                i2s_command(v == 3 ? "i2s src l1"
                                   : "i2s src l0"); /* the group playing: no ring reset */
            s_chan = (s_chan & ~3) | v;
            if (!nvs_open("Open-Ensemble", NVS_READWRITE, &h))
                nvs_set_u8(h, "chan", s_chan), nvs_commit(h), nvs_close(h);
            w = v == 3 ? 1 : v; /* locked, order learned, group of unknown or other side: relock,
                                   the side check decides */
            req = s_req == 2 && w && s_side != w ? 2 : -1;
        } else if (!strcmp(line, "chan learn left") || !strcmp(line, "chan learn right"))
            s_learn = line[11] == 'l' ? 1 : 2, req = 2;
        else if (line[4]) return say("# ERR %s\n", line), true;
    } else if (!strcmp(line, "forget")) {
        nvs_handle_t h;
        if (!nvs_open("Open-Ensemble", NVS_READWRITE, &h))
            nvs_erase_key(h, "acq"), nvs_erase_key(h, "agc_t"), nvs_commit(h), nvs_close(h);
        clear(), s_pend_on = s_unread = false,
                 req = 0; /* and stop: the lock loop writes the state (not the pending pair) */
        s_side = s_by = s_gs[0] = s_gs[1] = s_own[0] =
            0; /* the side was decided on the forgotten pair: check again */
    } else return false;
    if (req >= 0) s_req = req, ++s_gen, xTaskNotifyGive(s_task);
    say(
        "# OK acq chan=%s side=%c by=%s order=%c alias=%lu hop=%u lead=%u blank=%u req=%u lock=%u auto=%u have=%u "
        "L=%010llx U=%010llx pair=%u,%u cen=%d,%d off=%ld count=%lu nvs=%s\n",
        (const char *const[]){"any", "left", "right", "bass"}[s_chan & 3], "-LR" [s_side],
        (const char *const[]) { "-", "header", "order", "learned", "none", "undecided" }[s_by],
        "-LR"[s_chan >> 2], acq_alias_n, s_hop_on, s_lead, s_blank_us, s_req, s_lock, s_st.autom,
        s_st.have, s_id[0], s_id[1], s_st.mhz[0], s_st.mhz[1], s_st.cen[0], s_st.cen[1],
        s_st.off_hz, s_st.count, (const char *const[]){"ok", "empty", "bad"}[s_nvs]);
    return true;
}

void acq_init(void)
{
    nvs_handle_t h;
    size_t n = sizeof(s_st);
    uint8_t t = 0;
    esp_err_t r = nvs_open("Open-Ensemble", NVS_READONLY, &h), rb = r;
    if (!r) {
        if ((rb = nvs_get_blob(h, "acq", &s_st, &n)) || n < offsetof(store_t, gl)) clear();
        else
            memset((char *)&s_st + n, 0,
                   sizeof(s_st) - n); /* an older, shorter blob (32 bytes: up to up_s) */
        if (!nvs_get_u8(h, "agc_t", &t) && t >= 20 && t <= 95)
            rx_agc_t = t; /* the AGC target with the pair */
        if (!nvs_get_u8(h, "chan", &s_chan) && (s_chan & 3) == 3) i2s_command("i2s src l1");
        if (!nvs_get_u8(h, "hq", &t))
            pcm_hq = t; /* full-layer mode, stored with the pair (`store`) */
        if (!nvs_get_u8(h, "i2s_gain", &t)) {
            char c[16];
            snprintf(c, sizeof(c), "i2s gain %d", (int8_t)t), i2s_command(c);
        }
        nvs_close(h);
    }
    s_nvs = rb == ESP_ERR_NVS_NOT_FOUND       ? 1
            : rb || n < offsetof(store_t, gl) ? 2
                                              : 0; /* rb is r when r failed */
    s_unread = s_nvs; /* empty too: a record was once seen missing after a restart (count 2 before,
                         pair 0,0 after) */
    for (int i = 0; i < 10; ++i) s_id[i / 5] |= (uint64_t)s_st.id[i] << (32 - 8 * (i % 5));
    /* the stored pair as loaded (0 or the esp_err_t of the namespace, then of the blob; its size):
     * a blob seen missing once after the first restart on a fresh namespace (count 2 before, pair
     * 0,0 after) */
    say("# NVS acq=%d,%d n=%u count=%lu pair=%u,%u chan=%u\n", r, rb, (unsigned)n, s_st.count,
        s_st.mhz[0], s_st.mhz[1], s_chan);
    s_q = xQueueCreate(8, sizeof(ev_t));
    esp_timer_create(&(esp_timer_create_args_t){.callback = hop_cb, .name = "hop"}, &s_hop_t);
    xTaskCreate(acq_task, "acq", 3072, NULL, 9, &s_task);
    if (s_st.autom) s_req = 2, ++s_gen, xTaskNotifyGive(s_task);
}
