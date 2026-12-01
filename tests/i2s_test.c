// SPDX-License-Identifier: GPL-3.0-only
/* Host check of the I2S playout ring and clock trim (main/i2s_out.c): concealment, silence,
 * underrun, late frames (written into the queued DMA buffers up to 2 buffers late, else dropped),
 * and the fill level under bar clock offsets, frame loss and a stall. Unity (ESP-IDF's copy); by
 * hand, in tests/: U=${IDF_PATH:-$HOME/esp/esp-idf}/components/unity/unity/src cc -O2 -Wall
 * -DUNITY_INCLUDE_DOUBLE -I$U -o /tmp/i2s_test i2s_test.c $U/unity.c -lm && /tmp/i2s_test [-v] */
#define I2S_HOST
#include <math.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
/* The MCLK divider: 240 MHz / (N + b/a), a < 512, as i2s_hal_calc_mclk_precise_division
 * (hal_utils_calc_clk_div_frac_accurate) */
typedef struct {
    uint32_t integer, denominator, numerator;
} hal_utils_clk_div_t;
static void i2s_hal_calc_mclk_precise_division(uint32_t src, uint32_t exp, hal_utils_clk_div_t *d)
{
    uint32_t n = src / exp, e = src % exp, a = 2, b = 0;
    if (e && e >= exp - exp / 511 * 2) ++n;
    else
        for (uint32_t c, sub, min = UINT32_MAX, x = 2; e && min && x < 512; ++x) {
            c = (x * e + exp / 2) / exp, sub = exp * c > e * x ? exp * c - e * x : e * x - exp * c;
            if (sub < min) a = x, b = c, min = sub;
        }
    *d = (hal_utils_clk_div_t){n, a, b};
}
static unsigned n_write; /* divider writes */
static bool clk_write(const hal_utils_clk_div_t *d) { return (void)d, ++n_write; }
static void put_copied(void); /* put: between the copy and the publish (test_publish) */
#define PUT_COPIED() put_copied()
#include "../firmware/main/i2s_out.c"
#include "unity.h"

unsigned pcm_stream; /* pcm.c: the feed's stream, L0 */
bool pcm_hq;         /* pcm.c: the full-layer mode */
static bool muted;   /* acq.c: the side check has not passed */
bool acq_mute(void) { return muted; }
static int verbose;
static char said[1024]; /* the last line */
void say(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(said, sizeof(said), fmt, ap);
    va_end(ap);
    if (verbose) fputs(said, stdout);
}
static pcm_out_t fr(uint32_t i, int nseg, int present)
{
    pcm_out_t f = {.nseg = nseg,
                   .present = present}; /* not known whole: missing channels are a loss */
    for (int j = 0; j < 192; ++j)
        f.pcm[0][j] = (int16_t)(i * 211 + j * 7), f.pcm[1][j] = (int16_t)(1000 - j);
    return f;
}

static void reset(unsigned src)
{
    s_tgt = 0; /* half the ring: the frame layouts below */
    ring_reset(src);
    s_frames = s_conceal = s_silence = s_under = s_late = s_resync = s_patched = s_restored =
        s_rpart = 0;
    s_hqdue = s_hq2 = s_hq3 = s_hqlate = 0;
    s_trim = s_err = s_int = 0, s_mclk = MCLK, s_sec = s_cb_t = 0, s_auto = true,
    s_div = (hal_utils_clk_div_t){0};
}

/* Play the rest of the frame playing (the anchor may set the position within it); frames played so
 * far */
static uint32_t align(void)
{
    static int16_t x[2 * 192];
    play(x, (192 - s_pos) % 192);
    return s_rd;
}

/* Exact output: frames 0, 1, 3, 5 sent, 2 missing, 4 the bar's header-only frame (whole); then
 * nothing */
static void test_content(void)
{
    reset(0);
    uint32_t a = 0; /* frame 0's playout slot, from the anchor */
    for (int i = 0; i < 6; ++i) {
        pcm_out_t f = fr(i, i == 4 ? 0 : 14, i == 4 ? 0 : 3);
        if (i == 4) f.whole = 1;
        int64_t t = (int64_t)(i * 4519.95);
        if (i != 2) put(t, t, &f);
        if (!i) a = s_newest, a -= align();
    }
    static int16_t o[2 * 192 * (MAX_FRAMES + 9)];
    play(o, 192 * (a + 9));
    for (unsigned k = 0; k < a + 9; ++k)
        for (int j = 0; j < 192; ++j) {
            int i = k - (int)a, want = 0;
            pcm_out_t f = fr(i == 2 ? 1 : i >= 5 ? 5 : i, 14, 3);
            if (i == 0 || i == 1 || i == 3 || i == 5 || i == 7) want = f.pcm[0][j];
            if (i == 2 || i == 6)
                want = f.pcm[0][191 - j]; /* frame 1 mirrored; 6, 7: nothing newer, 5 mirrored */
            TEST_ASSERT_EQUAL_INT(want, o[2 * (192 * k + j)]);
            TEST_ASSERT_EQUAL_INT(want, o[2 * (192 * k + j) + 1]);
        }
    TEST_ASSERT_EQUAL_UINT(3, s_conceal);
    TEST_ASSERT_EQUAL_UINT(1, s_silence);
    TEST_ASSERT_EQUAL_UINT(1, s_under);
    TEST_ASSERT_EQUAL_UINT(0, s_late);
    TEST_ASSERT_EQUAL_UINT(0, s_resync);

    /* stereo L0 left, L1 right; mix needs both channels, a frame with L1 missing is concealed */
    reset(3);
    pcm_out_t f = fr(0, 14, 3);
    put(0, 0, &f);
    a = s_newest - align();
    play(o, 192 * (a + 1));
    TEST_ASSERT_EQUAL_INT(f.pcm[0][5], o[2 * 192 * a + 10]);
    TEST_ASSERT_EQUAL_INT(f.pcm[1][5], o[2 * 192 * a + 11]);
    reset(2);
    put(0, 0, &f);
    a = s_newest - align();
    f = fr(1, 14, 1);
    put(4520, 4520, &f);
    f = fr(2, 14, 3);
    put(9040, 9040, &f);
    play(o, 192 * (a + 3));
    TEST_ASSERT_EQUAL_INT(f.pcm[0][0] - 2 * 211 + f.pcm[1][0], o[2 * 192 * a]);
    TEST_ASSERT_EQUAL_UINT(1, s_conceal);
    /* a whole burst without L1 (a pause ramp): silence, not concealed; with it: played */
    reset(2);
    put(0, 0, &f);
    a = s_newest - align();
    f = fr(1, 3, 1), f.whole = 1;
    put(4520, 4520, &f);
    f = fr(2, 3, 3), f.whole = 1;
    put(9040, 9040, &f);
    play(o, 192 * (a + 3));
    TEST_ASSERT_EQUAL_INT(0, o[2 * 192 * (a + 1)]);
    TEST_ASSERT_EQUAL_INT(f.pcm[0][0] + f.pcm[1][0], o[2 * 192 * (a + 2)]);
    TEST_ASSERT_EQUAL_UINT(0, s_conceal);
    TEST_ASSERT_EQUAL_UINT(1, s_silence);
    /* centre (L1): a frame from the upper carrier without L1 while the lower carrier (which may
     * carry L1) failed: not known whole, so a loss, concealed and counted, not the bar's silence;
     * with both carriers whole silence */
    reset(1);
    f = fr(0, 14, 3);
    put(0, 0, &f);
    a = s_newest - align();
    f = fr(1, 8, 1);
    put(4520, 4520, &f);
    f = fr(2, 8, 1), f.whole = 1;
    put(9040, 9040, &f);
    play(o, 192 * (a + 3));
    TEST_ASSERT_EQUAL_INT(fr(0, 14, 3).pcm[1][191], o[2 * 192 * (a + 1)]);
    TEST_ASSERT_EQUAL_UINT(1, s_conceal);
    TEST_ASSERT_EQUAL_UINT(1, s_silence);
    /* a burst cut to its header by a fade (no segments, not whole): a loss, the previous frame
     * mirrored */
    reset(0);
    f = fr(0, 14, 3);
    put(0, 0, &f);
    a = s_newest - align();
    pcm_out_t h = fr(1, 0, 0);
    put(4520, 4520, &h);
    play(o, 192 * (a + 2));
    TEST_ASSERT_EQUAL_INT(f.pcm[0][191], o[2 * 192 * (a + 1)]);
    TEST_ASSERT_EQUAL_UINT(1, s_conceal);
    TEST_ASSERT_EQUAL_UINT(0, s_silence);
    /* muted by the acquisition (side check): frames with audio play as silence, not concealed; then
     * audio again. A muted frame does not anchor the timeline (test_mute_anchor): frame 0 does */
    reset(0);
    f = fr(0, 14, 3), put(0, 0, &f);
    muted = true;
    for (int i = 1; i < 4; ++i) f = fr(i, 14, 3), put(i * 4520, i * 4520, &f);
    a = s_newest - 3 - align();
    muted = false;
    f = fr(4, 14, 3), put(4 * 4520, 4 * 4520, &f);
    play(o, 192 * (a + 5));
    for (int i = 1; i < 4; ++i) TEST_ASSERT_EQUAL_INT(0, o[2 * 192 * (a + i) + 2 * 7]);
    TEST_ASSERT_EQUAL_INT(f.pcm[0][7], o[2 * 192 * (a + 4) + 2 * 7]);
    TEST_ASSERT_EQUAL_UINT(0, s_conceal);
    TEST_ASSERT_EQUAL_UINT(3, s_silence);
    TEST_ASSERT_EQUAL_UINT(0, s_under);
    /* underruns count audio that ran dry, once per run: the bar silent (whole header-only frames)
     * with frames 2 and 4 missed, then nothing for 10 frames (a search) is no underrun; audio, then
     * nothing for 10 frames: two concealed, one */
    reset(0);
    for (int i = 0; i < 6; ++i)
        f = fr(i, 0, 0), f.whole = 1, i == 2 || i == 4 ? (void)0 : put(i * 4520, i * 4520, &f);
    a = s_newest - 5 - align();
    play(o, 192 * (a + 6)), play(o, 192 * 10);
    TEST_ASSERT_EQUAL_UINT(0, s_conceal);
    TEST_ASSERT_EQUAL_UINT(0, s_under);
    reset(0);
    f = fr(0, 14, 3), put(0, 0, &f);
    a = s_newest - align();
    play(o, 192 * (a + 1)), play(o, 192 * 10);
    TEST_ASSERT_EQUAL_UINT(2, s_conceal);
    TEST_ASSERT_EQUAL_UINT(1, s_under);
}

/* Event simulation: the bar sends frame i at i * p_bar, decoded 1-4 ms later; the DMA takes
 * DMA_FRAMES samples at the trimmed MCLK. loss: percent of frames lost; stall_s: no frames for this
 * long in the middle; tgt: fill target in frames from 30 s on (0: default; the timeline re-anchors
 * there, as i2s target). After 20 s (and 20 s after the target change) the trim must stay within 10
 * ppm of the bar and the delay within one frame. jump_us: for one controller second in every 15
 * (from 25 s) the burst times read this much late: held as an outlier, not fed to the trim. dma0:
 * time of the first DMA callback, us (the playout's phase against the bar's frames); t_set: time
 * the target is set. Every anchor must put its frame's hand-off within one DMA buffer above the
 * latency margin plus target - 1 frames, at any phase. */
static uint32_t lcg = 12345;
static int s_target_set;
static int lat_lo = 1000, lat_span = 3000; /* decode latency model: burst time to its push, us */
static double strag_s; /* > 0: the burst at this time is pushed one frame later (a straggler) */
static double dma0, t_set = 30e6;
static unsigned rnd(unsigned n)
{
    lcg = lcg * 1103515245 + 12345;
    return (lcg >> 8) % n;
}

static void run(double ppm, unsigned loss, double stall_s, double secs, unsigned tgt, int jump_us)
{
    reset(0);
    double p_bar = 192e6 / RATE / (1 + ppm * 1e-6), tp = dma0, end = secs * 1e6,
           s0 = secs / 2 * 1e6;
    static int16_t o[2 * DMA_FRAMES];
    uint32_t i = 0;
    int emax = 0, lost = 0;
    double ppm_late = 0, lo = 1e9, hi = -1e9, settle = 0, t_ok = 20e6;
    int64_t h_lo = INT64_MAX,
            h_hi = INT64_MIN; /* anchors: hand-off delay above margin + target - 1 frames */
    while (tp < end) {
        if (tgt && !s_target_set && tp >= t_set)
            s_tgt = s_target = tgt, s_anchored = false, s_target_set = 1, t_ok = t_set + 20e6;
        double tb = i * p_bar, ta = tb + lat_lo + rnd(lat_span) +
                                    (strag_s && fabs(tb - strag_s * 1e6) < p_bar / 2 ? 5000 : 0);
        if (ta < tp) {
            bool stalled = tb >= s0 && tb < s0 + stall_s * 1e6;
            if (loss == 50 ? i & 1 : rnd(100) < loss) ++lost; /* 50: every other frame (hop off) */
            else if (!stalled) {
                pcm_out_t f = fr(i, 14, 3);
                int64_t t = (int64_t)tb +
                            (s_sec > 25e6 && (s_sec + 500000) / 1000000 % 15 == 0 ? jump_us : 0);
                bool was = s_anchored;
                put((int64_t)ta, t, &f);
                if (!was && s_anchored) {
                    int64_t h =
                        due(s_newest) - t - LAT_US - (int64_t)(s_target - 1) * FRAME_X100 / 100;
                    h_lo = h < h_lo ? h : h_lo, h_hi = h > h_hi ? h : h_hi;
                }
            }
            ++i;
            double a = (s_mclk / (double)MCLK - 1) * 1e6; /* applied trim, ppm */
            if (fabs(a - ppm) >= 10 && tb < s0) settle = tb;
            if (tb > t_ok && tb < s0) { /* settled, before the stall */
                if (abs(s_err) > emax) emax = abs(s_err);
                lo = fmin(lo, a), hi = fmax(hi, a);
            }
            if (tb < s0) ppm_late = a;
        } else {
            play(o, DMA_FRAMES);
            s_cb_t = (int64_t)tp;
            tp += DMA_FRAMES * 256e6 / s_mclk;
        }
    }
    printf(
        "bar %+5.0f ppm loss %2u%% stall %.1f s tgt %2u: settled at %4.1f s, then trim %+6.1f..%+6.1f ppm, "
        "max err %d samples; anchor +%lld..+%lld us; frames %u conceal %u (lost %d) under %u late %u resync %u outl %u, final err %d trim %+.1f\n",
        ppm, loss, stall_s, s_target, settle / 1e6, lo, hi, emax, (long long)h_lo, (long long)h_hi,
        s_frames, s_conceal, lost, s_under, s_late, s_resync, s_outl, s_err, ppm_late);
    if (jump_us) TEST_ASSERT_GREATER_OR_EQUAL_DOUBLE(secs / 2 / 15, s_outl);
    else TEST_ASSERT_LESS_THAN_UINT(10, s_outl);   /* without outliers: only while settling */
    TEST_ASSERT_LESS_THAN_DOUBLE(t_ok, settle);    /* settled within 10 ppm of the bar, */
    TEST_ASSERT_GREATER_THAN_DOUBLE(ppm - 10, lo); /* no limit cycle */
    TEST_ASSERT_LESS_THAN_DOUBLE(ppm + 10, hi);
    TEST_ASSERT_LESS_THAN_INT(192, emax); /* delay held within one frame of the anchor */
    TEST_ASSERT_GREATER_OR_EQUAL_INT64(0,
                                       h_lo); /* hand-off within one DMA buffer above the margin */
    TEST_ASSERT_LESS_THAN_INT64(BUF_US, h_hi);
    TEST_ASSERT_EQUAL_UINT(0, s_resync);
    if (strag_s) {
        TEST_ASSERT_GREATER_OR_EQUAL_UINT(1, s_late + s_patched);
        TEST_ASSERT_LESS_OR_EQUAL_UINT(2, s_late + s_patched);
    } else TEST_ASSERT_EQUAL_UINT(0, s_late);
    /* a missing frame is concealed while nothing newer is in for up to 2 frames: at a target of 1
     * or 2 frames the third of three lost in a row plays as silence (underrun; 2 % random loss: one
     * or two in 10 min) */
    if (stall_s > 0) TEST_ASSERT_GREATER_OR_EQUAL_UINT(1, s_under); /* the stall: one run */
    else if (tgt && tgt <= 2) TEST_ASSERT_LESS_OR_EQUAL_UINT((unsigned)lost, s_under * 500);
    else TEST_ASSERT_EQUAL_UINT(0, s_under);
    TEST_ASSERT_LESS_THAN_INT(192, abs(s_err)); /* level again after the stall */
    TEST_ASSERT_GREATER_OR_EQUAL_UINT((unsigned)lost * 9 / 10, s_conceal);
    TEST_ASSERT_LESS_OR_EQUAL_UINT((unsigned)lost + 2 + (stall_s > 0) + s_target_set * 10,
                                   s_conceal);
    s_tgt = 0, s_target_set = 0, s_outl = 0;
}

/* A frame late by x DMA buffers at target 1 (its hand-off x buffers before its push): with the
 * DMA's 3 buffers in turn, up to 2 buffers late its samples are patched into the queued buffers and
 * it plays whole; later it is a late frame (concealed). Output: each buffer's content when the DMA
 * is done with it (its next refill). */
static void patch(double x, bool want)
{
    reset(0);
    s_tgt = 1, ring_reset(0), s_patched = 0;
    static int16_t buf[3][2 * DMA_FRAMES], out[2 * 192 * 40];
    unsigned nout = 0, cb = 0, sent = 0, k0 = 0; /* k0: frame 0's playout frame */
    memset(buf, 0, sizeof(buf));
    double tc = 300; /* next callback */
    while (cb < 60) {
        double tb = sent * 4519.95,
               ta = tb + 5000; /* on time: the hand-off is 6.0-7.1 ms after the burst */
        if (sent < 7 && sent != 3 && ta < tc) {
            pcm_out_t f = fr(sent, 14, 3);
            put((int64_t)ta, (int64_t)tb, &f), k0 = sent++ ? k0 : s_newest;
            continue;
        }
        int16_t *b = buf[cb++ % 3];
        memcpy(out + 2 * nout, b, sizeof(buf[0])), nout += DMA_FRAMES;
        play(b, DMA_FRAMES);
        s_cb_t = (int64_t)tc, tc += DMA_FRAMES * 1e6 / RATE;
        if (sent == 3 && s_rd == k0 + 3 &&
            s_pos == DMA_FRAMES * (unsigned)ceil(x)) { /* x buffers of frame 3 handed off */
            pcm_out_t f = fr(3, 14, 3);
            put(s_cb_t + (int64_t)((x - floor(x)) * BUF_US), (int64_t)(3 * 4519.95), &f), ++sent;
        }
    }
    unsigned a = 0; /* frame 2 in the output */
    while (a < nout && out[2 * a] != fr(2, 14, 3).pcm[0][0]) ++a;
    TEST_ASSERT_LESS_OR_EQUAL_UINT(nout, a + 4 * 192);
    for (int i = 2; i < 6; ++i)
        for (int j = 0; j < 192; ++j) {
            int16_t v = out[2 * (a + (i - 2) * 192 + j)],
                    w = fr(i == 3 && !want ? 2 : i, 14, 3).pcm[0][i == 3 && !want ? 191 - j : j];
            TEST_ASSERT_EQUAL_INT(w, v);
            TEST_ASSERT_EQUAL_INT(w, out[2 * (a + (i - 2) * 192 + j) + 1]);
        }
    printf("frame %.2f buffers late: patched %u late %u conceal %u under %u\n", x, s_patched,
           s_late, s_conceal, s_under);
    /* after frame 6 nothing: frames 7 and 8 concealed, then underruns */
    TEST_ASSERT_EQUAL_UINT(want, s_patched);
    TEST_ASSERT_EQUAL_UINT(!want, s_late);
    TEST_ASSERT_EQUAL_UINT(want ? 2 : 3, s_conceal);
    TEST_ASSERT_EQUAL_UINT(0, s_resync);
    TEST_ASSERT_EQUAL_UINT(0, s_silence);
}

/* Frame 3 of 0..6 lost (bursts pushed 5 ms after their time) and restored from frame 4's padding
 * copy, applied lat us after frame 4's burst, at target tgt. Every sample of frame 3 plays either
 * restored (samples 4i from the copy, the rest interpolated) or as frame 2 mirrored (the
 * concealment); returns how many play restored, a tail of the frame. */
static int restore_run(unsigned tgt, double lat)
{
    reset(0);
    s_tgt = tgt, ring_reset(0);
    static int16_t buf[3][2 * DMA_FRAMES], out[2 * 192 * 60];
    unsigned nout = 0, cb = 0, sent = 0;
    bool padded = false;
    memset(buf, 0, sizeof(buf));
    pcm_out_t p = fr(4, 14, 3), l = fr(3, 14, 3), f;
    p.has_pad = 1;
    for (int i = 0; i < 48; ++i) p.pad[i] = l.pcm[0][4 * i];
    double tc = 300, tp = 4 * 4519.95 + lat; /* next callback, the copy */
    while (cb < 80) {
        double tb = sent * 4519.95, ta = tb + 5000;
        if (sent < 7 && ta < tc) {
            if (sent != 3) f = fr(sent, 14, 3), put((int64_t)ta, (int64_t)tb, &f);
            ++sent;
        } else if (!padded && sent > 4 && tp < tc)
            restore((int64_t)tp, (int64_t)(4 * 4519.95), &p), padded = true;
        else {
            int16_t *b = buf[cb++ % 3];
            memcpy(out + 2 * nout, b, sizeof(buf[0])), nout += DMA_FRAMES;
            play(b, DMA_FRAMES);
            s_cb_t = (int64_t)tc, tc += DMA_FRAMES * 1e6 / RATE;
        }
    }
    unsigned a = 0; /* frame 3 in the output */
    while (a < nout && out[2 * a] != fr(2, 14, 3).pcm[0][0]) ++a;
    a += 192;
    TEST_ASSERT_LESS_OR_EQUAL_UINT(nout, a + 192);
    int n = 0, e = fr(4, 14, 3).pcm[0][0];
    for (int j = 0; j < 192; ++j) {
        int x0 = p.pad[j / 4], x1 = j < 188 ? p.pad[j / 4 + 1] : e,
            r = (x0 * (4 - j % 4) + x1 * (j % 4) + 2) >> 2, v = out[2 * (a + j)];
        TEST_ASSERT_EQUAL_INT(v, out[2 * (a + j) + 1]);
        if (v == r) ++n;
        else
            TEST_ASSERT_EQUAL_INT_MESSAGE(fr(2, 14, 3).pcm[0][191 - j], v,
                                          n ? "restored, then concealed" : "concealed");
    }
    printf(
        "target %u, copy %.1f ms after the next burst: %d of 192 samples restored (restored %u partial %u conceal %u)\n",
        tgt, lat / 1000, n, s_restored, s_rpart, s_conceal);
    TEST_ASSERT_EQUAL_UINT(n == 192, s_restored);
    TEST_ASSERT_EQUAL_UINT(n > 0 && n < 192, s_rpart);
    TEST_ASSERT_EQUAL_UINT(2 + (n < 192),
                           s_conceal); /* frames 7 and 8 (nothing after frame 6), 3 unless whole */
    return n;
}

/* a lost frame's L0 from the next burst's padding copy: its tail at target 1, whole at target 2 */
static void test_restore(void)
{
    s_restore = false;
    TEST_ASSERT_EQUAL_INT(0, restore_run(2, 5300));
    s_restore = true;
    for (int lat = 5300; lat <= 6800;
         lat += 500) { /* the copy: the next burst's push plus the tail demodulation */
        int n = restore_run(1, lat);
        TEST_ASSERT_GREATER_THAN_INT(0, n);
        TEST_ASSERT_LESS_THAN_INT(192, n);
        TEST_ASSERT_EQUAL_INT(192, restore_run(2, lat));
    }
    TEST_ASSERT_EQUAL_INT(
        0, restore_run(1, 9000)); /* past the queued buffers: nothing left to restore */
}

void setUp(void) {}
void tearDown(void) {}

/* a frame late by up to 2 DMA buffers is patched in, later it is late */
static void test_patch(void)
{
    patch(0.5, true);
    patch(1.5, true);
    patch(2.5, false);
    patch(1.97, false); /* the older queued buffer read by the DMA within PATCH_US: late */
}

/* put copies a frame outside its section and publishes it after. At the point between (put_copied):
 * the slot holds the whole frame and its tag is not yet the frame's. A DMA callback there that
 * hands the frame off (due at the next callback, its first buffer played meanwhile) plays silence,
 * not a concealment written into the slot, and the publish patches the frame into that buffer: it
 * plays whole. Further on, a callback that played the frame past the patch rule leaves it late. */
static const pcm_out_t *cp_f;  /* the frame put is copying; NULL: no check */
static unsigned cp_n, cp_play; /* checks done; DMA buffers the callback plays at the point */
static int64_t cp_cb;          /* the callback's time */
static int16_t cp_buf[3][2 * DMA_FRAMES];
static void put_copied(void)
{
    if (!cp_f) return;
    uint32_t k = s_newest, sl = k % s_cap;
    ++cp_n;
    TEST_ASSERT_EQUAL_UINT32(sl, s_wr);
    TEST_ASSERT_NOT_EQUAL_UINT32(k << 1, s_tag[sl]); /* tag not yet visible to the player */
    TEST_ASSERT_EQUAL_INT16_ARRAY(cp_f->pcm[0], s_ring + sl * 192, 192);
    for (unsigned b = 0; b < cp_play; ++b) play(cp_buf[b], DMA_FRAMES), s_cb_t = cp_cb;
}

static void test_publish(void)
{
    static int16_t o[2 * 192 * (MAX_FRAMES + 2)];
    for (unsigned n = 0; n < 4; ++n) { /* buffers played between the copy and the publish */
        reset(0);
        pcm_out_t f0 = fr(0, 14, 3), f1 = fr(1, 14, 3);
        cp_f = &f0, cp_n = cp_play = 0;
        put(0, 0, &f0);
        TEST_ASSERT_EQUAL_UINT(1, cp_n);
        TEST_ASSERT_EQUAL_UINT32(s_newest << 1, s_tag[s_newest % s_cap]); /* published after */
        uint32_t a = s_newest - align();
        play(o, 192 * (a + 1)); /* frame 0 played; frame 1 is due at the next callback */
        memset(cp_buf, 0x55, sizeof(cp_buf));
        cp_f = &f1, cp_play = n, cp_cb = 4600;
        put(4600, 4520, &f1);
        cp_f = NULL;
        TEST_ASSERT_EQUAL_UINT(2, cp_n);
        TEST_ASSERT_EQUAL_UINT(0, s_conceal);
        TEST_ASSERT_EQUAL_UINT(n && n <= 2, s_patched);
        TEST_ASSERT_EQUAL_UINT(n > 2, s_late);
        play(o, 192 - n * DMA_FRAMES);
        for (unsigned j = 0; j < 192; ++j) {
            int16_t v = j < n * DMA_FRAMES ? cp_buf[j / DMA_FRAMES][2 * (j % DMA_FRAMES)]
                                           : o[2 * (j - n * DMA_FRAMES)];
            TEST_ASSERT_EQUAL_INT(n > 2 ? 0 : f1.pcm[0][j], v);
        }
    }
}

/* clock trim and fill level under bar clock offsets, loss, a stall, targets, outliers and a
 * straggler */
static void test_clock(void)
{
    run(0, 0, 0, 300, 0, 0);
    run(50, 2, 0, 600, 0, 0);
    run(-150, 10, 0, 900, 0, 0);
    run(-39, 50, 0, 600, 0, 0); /* hop off */
    run(80, 2, 1.0, 600, 0, 0);
    run(300, 2, 0, 300, 0, 0); /* at the limit: anti-windup */
    run(-39, 2, 0, 600, 2, 0); /* target 2 frames (11 ms) */
    run(-150, 2, 0, 600, 2, 0);
    run(-39, 2, 0, 600, 3, 0); /* target 3 frames: every loss concealed */
    run(-72, 2, 0, 600, 3,
        200); /* 8-sample delay outliers every 15 s: held, the trim stays within 10 ppm */
    /* decode latency 4.4-5.5 ms: up to the measured p99.9, the margin less 0.5 ms */
    lat_lo = 4400, lat_span = LAT_US - 500 - 4400;
    run(-150, 2, 0, 600, 1, 0); /* target 1 frame */
    run(80, 2, 0, 600, 1, 0);
    strag_s = 100; /* one burst a frame late: late, not resync; its frame concealed */
    run(-39, 0, 0, 200, 1, 0);
    strag_s = 0;
}

/* the divider is written only when the trim moves it to another step (0.1-6 ppm apart): a write
 * passes through divider 2 on the C5, so each needless one plays extra samples */
static void test_set_clock(void)
{
    reset(0);
    n_write = 0;
    set_clock();
    uint32_t m = s_mclk;
    TEST_ASSERT_EQUAL_UINT(1, n_write);
    TEST_ASSERT_UINT_WITHIN(5, MCLK, m);
    unsigned steps = 0;
    for (s_trim = 1; s_trim <= 650; ++s_trim) { /* 60 ppm in 1 Hz steps */
        hal_utils_clk_div_t d0 = s_div, d;
        i2s_hal_calc_mclk_precise_division(SCLK, MCLK + s_trim, &d);
        steps += memcmp(&d, &d0, sizeof d) != 0;
        set_clock();
        TEST_ASSERT_EQUAL_UINT(1 + steps, n_write);
        TEST_ASSERT_EQUAL_MEMORY(&d, &s_div, sizeof d);
        TEST_ASSERT_UINT_WITHIN(70, MCLK + s_trim, s_mclk); /* within a step of the trim */
    }
    /* over the whole trim range no fraction 1/n (div_y 0, dropped at a write on the C5), each
     * within 7 ppm; the calculation gives 1/14, 1/15 and 1/16 at the edges of the three bands */
    static const int band[][2] = {{-1161, 14}, {-1026, 14}, {1191, 15},
                                  {1315, 15},  {3249, 16},  {3262, 16}};
    for (unsigned j = 0; j < 6; ++j) {
        hal_utils_clk_div_t d;
        i2s_hal_calc_mclk_precise_division(SCLK, MCLK + band[j][0], &d);
        TEST_ASSERT_EQUAL_UINT(1, d.numerator), TEST_ASSERT_EQUAL_UINT(band[j][1], d.denominator);
        s_trim = band[j][0], set_clock();
        TEST_ASSERT_GREATER_THAN_UINT(1, s_div.numerator);
    }
    for (s_trim = -TRIM_MAX_HZ; s_trim <= TRIM_MAX_HZ; ++s_trim) {
        set_clock();
        uint32_t z = s_div.numerator * 2 > s_div.denominator ? s_div.denominator - s_div.numerator
                                                             : s_div.numerator;
        TEST_ASSERT(!s_div.numerator || s_div.denominator % z);
        TEST_ASSERT_UINT_WITHIN(77, MCLK + s_trim, s_mclk);
    }
    TEST_ASSERT_GREATER_THAN_UINT(5, steps); /* the divider follows the trim, */
    TEST_ASSERT_LESS_THAN_UINT(325, steps);  /* most 1 Hz steps keep it */
    s_trim = 0, set_clock();
    TEST_ASSERT_EQUAL_UINT(m, s_mclk);
    /* the servo: one write per second at most, none while the trim stays on a step */
    n_write = 0, run(-44.6, 2, 0, 300, 0, 0);
    TEST_ASSERT_LESS_THAN_UINT(300, n_write);
    printf("divider steps over 60 ppm: %u; writes in a 300 s run: %u\n", steps, n_write);
}

/* anchor phase sweep: the first DMA callback at each of the 4 buffers of a frame and offsets within
 * a buffer */
static void test_anchor_phase(void)
{
    for (int q = 0; q < 4; ++q)
        for (int u = 0; u < 4; ++u)
            dma0 = q * BUF_US + u * 280, t_set = 0, run(-150, 2, 0, 120, 1, 0);
    dma0 = 0, t_set = 30e6;
}

/* a straggler from far behind while frames are buffered: dropped, the stream goes on */
static void test_straggler_and_jump(void)
{
    reset(0);
    for (int i = 0; i < 40; ++i) {
        pcm_out_t f = fr(i, 14, 3);
        int64_t t = (int64_t)(i * 4519.95);
        put(t, t, &f);
        if (i == 30) put(t, (int64_t)(10 * 4519.95), &f);
        static int16_t o[2 * 192];
        play(o, 192);
    }
    TEST_ASSERT_EQUAL_UINT(1, s_late);
    TEST_ASSERT_EQUAL_UINT(0, s_resync);
    /* a jump beyond the ring re-anchors: the frame starts in the first buffer due the latency
     * margin plus target - 1 frames after it */
    pcm_out_t f = fr(0, 14, 3);
    int64_t t = (int64_t)(400 * 4519.95), at = t + LAT_US + (s_target - 1) * FRAME_X100 / 100;
    s_cb_t = t - 1000;
    put(t, t, &f);
    TEST_ASSERT_EQUAL_UINT(1, s_resync);
    TEST_ASSERT_GREATER_OR_EQUAL_INT64(at, due(s_newest));
    TEST_ASSERT_LESS_THAN_INT64(at + BUF_US, due(s_newest));
}

/* bursts decoded 20 ms after their time (a stall) do not anchor the timeline, up to 2 in a row */
static void test_stall_no_anchor(void)
{
    pcm_out_t f = fr(0, 14, 3);
    reset(0);
    put(20000, 0, &f);
    put(24520, 4520, &f);
    TEST_ASSERT_FALSE(s_anchored);
    TEST_ASSERT_EQUAL_UINT(2, s_late);
    put(10040, 9040, &f);
    TEST_ASSERT_TRUE(s_anchored);
    TEST_ASSERT_EQUAL_UINT(1, s_frames);
}

/* hq: the timeline two frames later than without it; frame 0 (s = 8 with layers 0 and 1: exponent
 * field 4) refined in the ring by the layer 2 segment of burst 2 (field 4 + 12) as pcm_hq_add adds
 * it, frame 1 (s = 8) without its burst 3 plays without layers 2 and 3, frame 2 (no layers due) as
 * pushed; hq off ignores the layers */
static void test_hq(void)
{
    uint32_t a[2];
    for (int h = 0; h < 2; ++h) {
        reset(0), pcm_hq = h;
        pcm_out_t f = fr(0, 14, 3);
        put(0, 0, &f);
        a[h] = s_newest - s_rd;
    }
    TEST_ASSERT_EQUAL_UINT32(a[0] + 2, a[1]);
    for (int h = 0; h < 2; ++h) {
        reset(0), pcm_hq = h;
        uint32_t a0 = 0;
        static pcm_out_t f[5];
        for (int i = 0; i < 5; ++i) {
            f[i] = fr(i, 14, 3);
            memset(f[i].ex, 0xff, 2), memset(f[i].lx, 0xff, 4);
            if (i < 2) f[i].ex[0] = 4;
            if (i == 2) f[i].lx[0][0] = 16;
            for (int j = 0; j < 48; ++j) f[i].l23[0][0][j] = (uint8_t)(j * 37 + 11);
            int64_t t = (int64_t)(i * 4519.95);
            if (i != 3) put(t, t, &f[i]);
            if (!i) a0 = s_newest, a0 -= align();
        }
        static int16_t o[2 * 192 * (MAX_FRAMES + 6)], w[192];
        play(o, 192 * (a0 + 3));
        for (int i = 0; i < 3; ++i) {
            memcpy(w, f[i].pcm[0], sizeof(w));
            if (h && !i) /* the refined frame differs from the pushed one */
                TEST_ASSERT_TRUE(pcm_hq_add(w, 1, 4, 0, &f[2], 0) == 1 &&
                                 memcmp(w, f[0].pcm[0], sizeof(w)));
            for (int j = 0; j < 192; ++j) TEST_ASSERT_EQUAL_INT(w[j], o[2 * (192 * (a0 + i) + j)]);
        }
        TEST_ASSERT_EQUAL_UINT32(h, s_hq2);
        TEST_ASSERT_EQUAL_UINT32(h ? 2 : 0, s_hqdue);
    }
    pcm_hq = false;
}

/* hq deadline: frame k0 (s = 6 after layers 0 and 1) pushed, then nb DMA callbacks one buffer
 * apart. hq_want's time for k0 must be the callback that copies k0's first buffer out of the ring,
 * less HQ_GUARD_US, wherever the playout stands (frames in flight, the position within the frame
 * playing); found by playing on until k0 has started. Burst k0 + 2's layer 2 then refines k0 when
 * put at that time, and counts hqlate 1 us later */
static int64_t cb_at(unsigned n) { return (int64_t)n * DMA_FRAMES * 1000000 / RATE; }
static uint32_t hq_setup(unsigned nb, pcm_out_t *f)
{
    static int16_t o[2 * DMA_FRAMES];
    reset(0), pcm_hq = true;
    for (int i = 0; i < 2; ++i) {
        f[i] = fr(i, 14, 3), memset(f[i].ex, 0xff, 2), memset(f[i].lx, 0xff, 4);
        for (int j = 0; j < 48; ++j) f[i].l23[0][0][j] = (uint8_t)(j * 37 + 11);
    }
    f[0].ex[0] = 6, f[1].lx[0][0] = 18;
    put(0, 0, &f[0]);
    for (unsigned n = 1; n <= nb; ++n) play(o, DMA_FRAMES), s_cb_t = cb_at(n);
    return s_newest;
}

static void test_hq_deadline(void)
{
    static int16_t o[2 * DMA_FRAMES];
    static pcm_out_t f[2];
    unsigned nb = 0;
    for (int64_t at, at2;; ++nb) {
        uint32_t k0 = hq_setup(nb, f);
        if (!hq_want(k0, &at)) break; /* k0 handed off */
        TEST_ASSERT_TRUE(nb < 4 * MAX_FRAMES * 4);
        unsigned n = nb;
        while ((int32_t)(k0 - s_rd) * 192 - (int32_t)s_pos >= 0)
            play(o, DMA_FRAMES), s_cb_t = cb_at(++n);
        TEST_ASSERT_INT64_WITHIN(1, s_cb_t - HQ_GUARD_US,
                                 at); /* the simulated clock rounds each callback time */
        for (int late = 0; late < 2; ++late) {
            TEST_ASSERT_EQUAL_UINT32(k0, hq_setup(nb, f));
            TEST_ASSERT_EQUAL_UINT(1, hq_want(k0, &at2));
            TEST_ASSERT_EQUAL_INT64(at, at2);
            put(at + late, (int64_t)(2 * 4519.95), &f[1]);
            TEST_ASSERT_EQUAL_UINT32(!late, s_hq2);
            TEST_ASSERT_EQUAL_UINT32(late, s_hqlate);
            TEST_ASSERT_EQUAL_UINT(late, hq_want(k0, NULL) & 1); /* refined: no longer awaited */
        }
    }
    printf("hq deadline: %u playout positions before the hand-off\n", nb);
    TEST_ASSERT_TRUE(nb > 40);
    pcm_hq = false;
}

/* The patch rule writes only into whole DMA buffers, all of them: frame k + 2 handed off by a whole
 * buffer and then a callback of 240 samples (5 buffers' worth: no whole buffer to patch, s_buf[0]
 * none) is late, not patched through the missing buffer */
static void test_patch_partial(void)
{
    static int16_t b[2 * DMA_FRAMES], o[2 * 240];
    reset(0), s_tgt = 1, ring_reset(0);
    pcm_out_t f = fr(0, 14, 3);
    put(0, 0, &f);
    uint32_t k = s_newest;
    int64_t t = 0;
    while (s_rd != k + 1 || s_pos) play(b, DMA_FRAMES), s_cb_t = t += BUF_US;
    play(b, DMA_FRAMES), s_cb_t = t += BUF_US;
    play(o, 240), s_cb_t = t += 5 * BUF_US;
    TEST_ASSERT_TRUE(s_rd == k + 2 && s_pos == 2 * DMA_FRAMES && !s_buf[0] && s_buf[1]);
    f = fr(2, 14, 3);
    put(t, (int64_t)(2 * 4519.95), &f);
    TEST_ASSERT_EQUAL_UINT(0, s_patched);
    TEST_ASSERT_EQUAL_UINT(1, s_late);
}

/* hq: the cases refine and hq_want leave a frame alone. Frame k0 (s = 6, layer 2 due) pushed, then
 * burst k0 + 2's layer 2 offered: not to a slot holding another frame (k0 + the ring), nor to one
 * concealed, nor to an output the source does not play, nor while the timeline is not anchored
 * (i2s_hq toggled; hq_want awaits nothing); once k0 has been handed off it counts hqlate and the
 * samples stay; in time it refines k0 once */
static void test_hq_guards(void)
{
    static pcm_out_t f[2];
    static int16_t w[192], o[2 * DMA_FRAMES];
    uint32_t k0 = hq_setup(0, f), sl = k0 % s_cap;
    memcpy(w, s_ring + sl * 192, sizeof(w));
    int64_t at;
    TEST_ASSERT_EQUAL_UINT(1, hq_want(k0, &at));
    refine(k0 + s_cap, &f[1], 0); /* the slot holds k0, not k0 + the ring */
    TEST_ASSERT_EQUAL_UINT(0, hq_want(k0 + s_cap, NULL));
    s_cmask |= 1u << sl; /* concealed */
    refine(k0, &f[1], 0);
    TEST_ASSERT_EQUAL_UINT(0, hq_want(k0, NULL));
    s_cmask = 0, s_src = 1; /* L1 alone: output 0's layers are not played */
    refine(k0, &f[1], 0);
    TEST_ASSERT_EQUAL_UINT(0, hq_want(k0, NULL));
    s_src = 0;
    i2s_hq(true); /* re-anchors: nothing awaited until the next push */
    TEST_ASSERT_EQUAL_UINT(0, hq_want(k0, &at));
    TEST_ASSERT_EQUAL_INT64(0, at);
    s_anchored = true;
    TEST_ASSERT_EQUAL_MEMORY(w, s_ring + sl * 192, sizeof(w));
    TEST_ASSERT_EQUAL_UINT32(0, s_hq2 + s_hqlate);
    for (unsigned n = 1; ahead_of(k0) >= 0; ++n)
        play(o, DMA_FRAMES), s_cb_t = cb_at(n); /* k0 handed off */
    TEST_ASSERT_EQUAL_UINT(0, hq_want(k0, NULL));
    refine(k0, &f[1], s_cb_t);
    TEST_ASSERT_EQUAL_UINT32(1, s_hqlate);
    TEST_ASSERT_EQUAL_UINT32(0, s_hq2);
    TEST_ASSERT_EQUAL_MEMORY(w, s_ring + sl * 192, sizeof(w));
    k0 = hq_setup(0, f), sl = k0 % s_cap;
    refine(k0, &f[1], 0), refine(k0, &f[1], 0); /* in time: once */
    TEST_ASSERT_EQUAL_UINT32(1, s_hq2);
    TEST_ASSERT_EQUAL_UINT(0, hq_want(k0, NULL));
    pcm_hq = false;
}

/* hq_want on a timeline not anchored after ring_reset (i2s src, i2s on): s_rd is 0 while the frame
 * numbers go on from s_last_k, 14 hours of frames (11.2 million) and more past it. Nothing is
 * awaited, and the distance to the frame wraps in 32 bits (it overflowed a signed multiply) */
static void test_hq_unanchored(void)
{
    reset(0), pcm_hq = true;
    s_last_k = 0x40000000u, s_last_t = 0;
    int64_t at = 1;
    TEST_ASSERT_EQUAL_UINT(0, hq_want(frame_of(4520) - 2, &at));
    TEST_ASSERT_EQUAL_INT64(0, at);
    TEST_ASSERT_EQUAL_INT32(-192 - 5, (s_pos = 5, ahead_of(s_rd - 1)));
    TEST_ASSERT_EQUAL_INT32(-5,
                            ahead_of(s_rd + 0x40000000u)); /* 2^30 frames: 192 2^30 wraps to 0 */
    s_pos = 0, pcm_hq = false;
}

/* air to DAC (# I2S a2d, a2dmin, a2dmax): every decoded frame's burst time to the DMA's output of
 * its first sample, the hand-off callback plus the 2 queued buffers: within one DMA buffer above
 * LAT_US (+ HQ_US with hq) + 2 buffers, for every playout phase; a lost frame (concealed: its slot
 * holds a frame from a ring earlier) is not counted */
static void test_a2d(void)
{
    for (int hq = 0; hq < 2; ++hq)
        for (int q = 0; q < 8; ++q) {
            reset(0), pcm_hq = hq, s_tgt = 1, ring_reset(0);
            static int16_t o[2 * DMA_FRAMES];
            double tp = q * 141.2, p = FRAME_X100 / 100.0;
            unsigned lines = 0;
            for (uint32_t i = 0; i * p < 5e6;) {
                double tb = i * p;
                if (tb + 3000 < tp) {
                    pcm_out_t f = fr(i, 14, 1);
                    if (i % 7 != 3) put((int64_t)(tb + 3000), (int64_t)tb, &f);
                    ++i;
                    continue;
                }
                play(o, DMA_FRAMES), played((int64_t)tp), tp += DMA_FRAMES * 256e6 / s_mclk;
                long a, lo, hi;
                const char *m = strstr(said, " a2d=");
                /* a line after a whole second of this run */
                if (!m || sscanf(m, " a2d=%ld a2dmin=%ld a2dmax=%ld", &a, &lo, &hi) != 3 ||
                    tb < 2.5e6)
                    continue;
                said[0] = 0, ++lines;
                int64_t base = LAT_US + HQ_DELAY + 2 * BUF_US;
                TEST_ASSERT_GREATER_OR_EQUAL_INT64(base - 150,
                                                   lo); /* the clock loop settling: a few samples */
                TEST_ASSERT_LESS_THAN_INT64(base + BUF_US + 150, hi);
                TEST_ASSERT_TRUE(lo <= a && a <= hi);
            }
            TEST_ASSERT_GREATER_OR_EQUAL_UINT(3, lines);
            TEST_ASSERT_GREATER_THAN_UINT(100, s_conceal);
        }
    pcm_hq = false;
}

/* a DMA callback held off 17 ms (a flash write) while the DMA replays its buffers: the next
 * callback skips the buffers that ended meanwhile, but its own, (catch_up), so the frames after the
 * stall hand off on the timeline as before (a2d within its bounds, err within a few samples, no
 * re-anchor); without the skip each of them played 17 ms later */
static void test_stall(void)
{
    reset(0), s_tgt = 1, ring_reset(0), s_stall = 0;
    static int16_t o[2 * DMA_FRAMES];
    double tp = 0, p = FRAME_X100 / 100.0, stall = 0;
    int emax = 0;
    long hi_after = 0;
    unsigned held = 0; /* callbacks that did not come */
    for (uint32_t i = 0; i * p < 12e6;) {
        double tb = i * p;
        if (tb + 3000 < tp) {
            pcm_out_t f = fr(i, 14, 1);
            put((int64_t)(tb + 3000), (int64_t)tb, &f);
            ++i;
            continue;
        }
        if (!stall && tp >= 6e6)
            stall = tp + 17000; /* callbacks held from here; the bursts too (the send task) */
        if (stall > 0 && tp < stall) {
            tp += DMA_FRAMES * 256e6 / s_mclk, i = (uint32_t)(stall / p) + 1, ++held;
            continue;
        }
        if (stall > 0) catch_up((int64_t)tp), stall = -1;
        play(o, DMA_FRAMES), played((int64_t)tp), tp += DMA_FRAMES * 256e6 / s_mclk;
        long a, lo, hi;
        const char *m = strstr(said, " a2d=");
        if (m && sscanf(m, " a2d=%ld a2dmin=%ld a2dmax=%ld", &a, &lo, &hi) == 3 && tb > 7e6) {
            said[0] = 0, hi_after = hi > hi_after ? hi : hi_after;
            emax = abs(s_err) > emax ? abs(s_err) : emax;
        }
    }
    TEST_ASSERT_EQUAL_UINT(16, held); /* 17 ms: the callbacks of 16 buffer ends */
    TEST_ASSERT_EQUAL_UINT(held, s_stall);
    TEST_ASSERT_LESS_THAN_INT64(LAT_US + 3 * BUF_US + 150, hi_after);
    TEST_ASSERT_LESS_THAN_INT(48, emax);
    TEST_ASSERT_EQUAL_UINT(0, s_resync);
}

/* A feed switch to the other group: the ring is reset at the command and the old group's bursts
 * come on, muted, until the retune; the new group's bursts sit 2 ms (a fraction of a frame) off
 * them. The muted ones do not anchor, so every new-group frame hands off within one DMA buffer
 * above the margin (a2d LAT_US + 2-3 buffers); anchored on the old group's, the new group's frames
 * played 2 ms early */
static void test_mute_anchor(void)
{
    reset(0), s_tgt = 1, ring_reset(0);
    static int16_t o[2 * DMA_FRAMES];
    double tp = 0, p = FRAME_X100 / 100.0;
    long lo_after = 1 << 30, hi_after = 0;
    muted = true;
    for (uint32_t i = 0; i * p < 5e6;) {
        double tb = i * p + (muted ? 2000 : 0);
        if (tb + 3000 < tp) {
            pcm_out_t f = fr(i, 14, 1);
            put((int64_t)(tb + 3000), (int64_t)tb, &f);
            if (muted) TEST_ASSERT_FALSE(s_anchored);
            if (++i * p >= 0.3e6) muted = false; /* the side check passes 0.3 s after the command */
            continue;
        }
        play(o, DMA_FRAMES), played((int64_t)tp), tp += DMA_FRAMES * 256e6 / s_mclk;
        long a, lo, hi;
        const char *m = strstr(said, " a2d=");
        if (m && sscanf(m, " a2d=%ld a2dmin=%ld a2dmax=%ld", &a, &lo, &hi) == 3 && tb > 1.5e6) {
            said[0] = 0, lo_after = lo < lo_after ? lo : lo_after,
            hi_after = hi > hi_after ? hi : hi_after;
        }
    }
    TEST_ASSERT_GREATER_OR_EQUAL_INT64(LAT_US + 2 * BUF_US - 150, lo_after);
    TEST_ASSERT_LESS_THAN_INT64(LAT_US + 3 * BUF_US + 150, hi_after);
    TEST_ASSERT_EQUAL_UINT(0, s_resync);
    /* the switch in a pause: muted header-only frames (whole, no channels) for 1 s, unmuted ones
     * for 1 s (the side check decides on the header's group bits), then audio. The first unmuted
     * frame anchors (silence plays from it on), the audio after it plays from its first frame, on
     * the timeline, with no frame lost or concealed */
    reset(0), s_tgt = 1, ring_reset(0), muted = true;
    uint32_t first = 0, audio0 = (uint32_t)(2e6 / p) + 1, k0 = 0;
    tp = 0;
    unsigned dark = 0; /* buffers of silence output after the first audio frame's hand-off */
    for (uint32_t i = 0; i * p < 4e6;) {
        double tb = i * p + (muted ? 2000 : 0);
        if (tb + 3000 < tp) {
            pcm_out_t f = i < audio0 ? (pcm_out_t){.whole = 1} : fr(i, 14, 1);
            muted = i * p < 1e6;
            put((int64_t)(tb + 3000), (int64_t)tb, &f);
            if (muted) TEST_ASSERT_FALSE(s_anchored);
            if (!muted && !first) {
                first = i;
                TEST_ASSERT_TRUE(s_anchored);
            }
            if (i == audio0) k0 = s_newest;
            ++i;
            continue;
        }
        play(o, DMA_FRAMES), played((int64_t)tp), tp += DMA_FRAMES * 256e6 / s_mclk;
        if (k0 && (int32_t)(s_rd - k0) > 0 && !o[2 * (DMA_FRAMES - 1)]) ++dark;
    }
    TEST_ASSERT_EQUAL_UINT((uint32_t)(1e6 / p) + 1, first);
    TEST_ASSERT_EQUAL_UINT(0, dark);
    TEST_ASSERT_EQUAL_UINT(0, s_conceal);
    TEST_ASSERT_EQUAL_UINT(0, s_under);
    TEST_ASSERT_EQUAL_UINT(0, s_resync);
}

/* output gain (i2s gain): 0 dB is bit-exact, -6 dB is x 0.501 within 1 LSB, +12 dB saturates,
 * -40 dB of full scale is 328, out of range keeps the gain */
static void test_gain(void)
{
    TEST_ASSERT_TRUE(set_out_gain(0));
    for (int x = -32768; x <= 32767; ++x) TEST_ASSERT_EQUAL_INT(x, gain(x));
    TEST_ASSERT_TRUE(set_out_gain(-6));
    for (int x = -32768; x <= 32767; x += 97)
        TEST_ASSERT_INT_WITHIN(1, lround(x * pow(10, -0.3)), gain(x));
    TEST_ASSERT_INT_WITHIN(1, 500, gain(1000));
    TEST_ASSERT_TRUE(set_out_gain(12));
    TEST_ASSERT_EQUAL_INT(32767, gain(30000));
    TEST_ASSERT_EQUAL_INT(-32768, gain(-30000));
    TEST_ASSERT_TRUE(set_out_gain(-40));
    TEST_ASSERT_INT_WITHIN(1, 328, gain(32767));
    TEST_ASSERT_INT_WITHIN(1, -328, gain(-32768));
    TEST_ASSERT_FALSE(set_out_gain(13));
    TEST_ASSERT_FALSE(set_out_gain(-41));
    TEST_ASSERT_EQUAL_INT(-40, i2s_gain_db);
    set_out_gain(0);
}

int main(int argc, char **argv)
{
    verbose = argc > 1;
    static int16_t ring[RING_BYTES / 2];
    s_ring = ring;
    UNITY_BEGIN();
    RUN_TEST(test_content);
    RUN_TEST(test_patch);
    RUN_TEST(test_publish);
    RUN_TEST(test_restore);
    RUN_TEST(test_clock);
    RUN_TEST(test_set_clock);
    RUN_TEST(test_anchor_phase);
    RUN_TEST(test_straggler_and_jump);
    RUN_TEST(test_stall_no_anchor);
    RUN_TEST(test_hq);
    RUN_TEST(test_hq_deadline);
    RUN_TEST(test_patch_partial);
    RUN_TEST(test_hq_guards);
    RUN_TEST(test_hq_unanchored);
    RUN_TEST(test_a2d);
    RUN_TEST(test_stall);
    RUN_TEST(test_mute_anchor);
    RUN_TEST(test_gain);
    return UNITY_END();
}
