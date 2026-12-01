// SPDX-License-Identifier: GPL-3.0-only
/* The burst gate (gate_rules.h) on the host: synthetic bursts (make(): 600 records of 4-bit IQ with
 * their 100 us pads, built at test start from a fixed seed) run back to back through the gate at
 * the firmware's parameters (thr 8 dB, the per-block order of gate_task), at 8 block alignments.
 * Checks the open time against a reference onset from the full-rate power, the close against the
 * full-rate burst end, the noise floor in the gaps, the DC tracker and the AGC input, then compares
 * the counts and timing statistics with testdata/gate_golden.txt. Synthetic cases cover the state
 * machine edges (open on one block, no reopen while closing, the early cut, the length cut), the
 * floor, the DC and the lane rescale; gate_run with gate_task's event handling against the
 * per-block loop. --write regenerates the golden file after an intended gate change. Unity
 * (ESP-IDF's copy); in tests/: U=${IDF_PATH:-$HOME/esp/esp-idf}/components/unity/unity/src cc -O2
 * -Wall -DUNITY_INCLUDE_DOUBLE -I$U -o /tmp/gate_test gate_test.c $U/unity.c -lm && /tmp/gate_test
 * [--write] */
#include "../firmware/main/gate_rules.h"
#include "../firmware/main/acq_rules.c"
#include "enc.h"
#include "mod.h"
#include <stdio.h>
#include <string.h>
#include "unity.h"

#define DIR "testdata/"
#define THR_DB 8 /* console.c s_thr_db */
#define AGC_T 54 /* radio.c rx_agc_t */
#define TOP 82   /* radio.c gain_max */
#define SHIFTS 8 /* block alignments: the stream from sample 0, 4, .. 28 */
#define MAXB 8192

static uint32_t s_tab[256];
static uint8_t s_amp[256];
static char msg[512];

typedef struct {
    uint32_t start, last, early, nf, rms, pk,
        bn;         /* early: 0 or the block that completed PCM_CUT + TAIL */
    int32_t di, dq; /* DC at the open */
    unsigned e;     /* gate_close events */
} burst_t;

/* One block at pos with power p, in gate_task's order (no LO blanking, one lane); a closed burst
 * goes to *out. */
static int step(gate_t *g, const uint8_t *b, uint32_t pos, uint32_t p, uint32_t thr, bool pcm,
                burst_t *out)
{
    if (!g->in_burst) {
        if (gate_idle(g, pos, p, thr) & GATE_OPEN)
            out->nf = g->nf, out->di = g->di, out->dq = g->dq, out->early = 0;
        return 0;
    }
    gate_hold(g, s_amp, b, pos, p, thr);
    if (!g->early && pcm && gate_early(g, pos)) out->early = pos + BLK, g->early = true;
    unsigned e = gate_close(g, p, thr);
    if (!e) return 0;
    out->start = g->start, out->last = g->last, out->rms = gate_rms(g->bpow, g->bn),
    out->pk = g->pk, out->bn = g->bn, out->e = e;
    return 1;
}

/* The gate over n samples x (the firmware's per-block path from the taps on); bursts into out,
 * their count */
static unsigned run(const uint8_t *x, uint32_t n, burst_t *out, gate_t *g)
{
    uint32_t lin = gate_thr_x16(THR_DB);
    unsigned k = 0;
    *g = (gate_t){0};
    for (uint32_t pos = 0; pos + BLK <= n && k < MAXB; pos += BLK) {
        uint32_t w = gate_taps(s_tab, x + pos);
        gate_dc(g, w);
        uint32_t p = gate_power(g, w);
        if (!g->nf) g->nf = p;
        k += step(g, x + pos, pos, p, (uint64_t)g->nf * lin / 16, false, &out[k]);
    }
    return k;
}

static int i2(uint8_t v) { return 2 * (((v >> 4) ^ 8) - 8) + 1; }
static int q2(uint8_t v) { return 2 * (((v & 15) ^ 8) - 8) + 1; }
static int pw(uint8_t v) { return i2(v) * i2(v) + q2(v) * q2(v); }

/* ---- synthetic bursts ---- */

static uint8_t *s_x; /* the payloads back to back */
static uint32_t s_n, s_nrec;
static uint32_t s_off[1024], s_len[1024];
static int32_t s_on[1024], s_end[1024]; /* reference onset and end per record (-1: none or weak) */
static double s_nref[1024];             /* full-rate noise power per sample of the leading pad */

#define NREC 600
#define SEED 7

static double
noise(void) /* Gaussian, 0.45 LSB, DC +0.3 on I and -0.2 on Q (mod_iq asks for I, then Q) */
{
    static int q;
    double u = drand48(), v = drand48();
    return 0.45 * sqrt(-2 * log(u + 1e-300)) * cos(2 * M_PI * v) + ((q ^= 1) ? 0.3 : -0.2);
}

/* NREC records of 4-bit IQ from seed SEED (enc.h, mod.h), each burst with its 100 us pads (a jitter
 * of up to 31 samples on the leading one, so the bursts take every block alignment): header-only
 * bursts, every fourth an audio burst of 8-14 segments per carrier, at rms 3, 3.5, 4.5 and 5.5 LSB,
 * and every 33rd a short reply in its place, one carrier of 40-70 random symbols at 2.5 LSB
 * anywhere in the first 400 samples after the pad */
static void make(void)
{
    static uint8_t p[2][ENC_BYTES], sym[2][ENC_SYM(0, ENC_BYTES) / 4 + 2];
    static const double amp[4] = {3, 3.5, 4.5, 5.5};
    s_x = malloc(NREC * (SLOT_BYTES + 2 * PAD));
    srand48(SEED);
    for (s_nrec = 0; s_nrec < NREC; ++s_nrec) {
        unsigned k = s_nrec, nseg = k % 4 == 2 ? 8 + lrand48() % 7 : 0;
        int n[2], t0 = PAD + lrand48() % 32;
        if (k % 33 == 7) {
            n[0] = 40 + lrand48() % 31, t0 += lrand48() % 400;
            for (int i = 0; i < n[0]; ++i) enc_sym(sym[0], i, lrand48() & 3);
        } else {
            uint8_t h[2][9];
            for (int c = 0; c < 2; ++c)
                for (int i = 0; i < 9 + ENC_SEG * (int)nseg; ++i) p[c][i] = lrand48();
            for (int c = 0; c < 2; ++c) memcpy(h[c], p[c], 9);
            enc_hdr(h, nseg);
            for (int c = 0; c < 2; ++c) {
                memcpy(p[c], h[c], 9);
                for (unsigned i = 0; i < nseg; ++i) {
                    enc_seg_t g = {.id = p[c][9 + ENC_SEG * i], .e = p[c][10 + ENC_SEG * i] & 15};
                    memcpy(g.body, p[c] + 11 + ENC_SEG * i, 48);
                    enc_seg(p[c] + 9 + ENC_SEG * i, &g);
                }
                n[c] = enc_carrier(sym[c], 0, p[c], 9 + ENC_SEG * nseg);
            }
        }
        uint32_t len = t0 + (n[0] + 2) * 16 / 3 + PAD;
        mod_iq((const uint8_t *const[2]){sym[0], k % 33 == 7 ? NULL : sym[1]}, n, t0,
               k % 33 == 7 ? 2.5 : amp[k / 4 % 4], noise, s_x + s_n, len);
        s_off[s_nrec] = s_n, s_len[s_nrec] = len, s_n += len;
    }
}

/* Reference per record, as the gate's design check measured it: noise = mean power of the first PAD
 * - 64 samples; onset = first 32-sample mean after PAD - 200 above thr; bursts whose next 400
 * samples are not 13 dB above the noise are skipped (no sharp onset). End = last 32-sample window
 * above thr - 3 dB before the trailing pad. */
static void load(void)
{
    make();
    double lin = pow(10, THR_DB / 10.0);
    for (unsigned i = 0; i < s_nrec; ++i) {
        const uint8_t *x = s_x + s_off[i];
        uint32_t n = s_len[i];
        double nf = 0, c = 0, after = 0;
        for (int k = 0; k < PAD - 64; ++k) nf += pw(x[k]);
        s_nref[i] = nf /= PAD - 64;
        s_on[i] = s_end[i] = -1;
        for (int k = 0; k < 32; ++k) c += pw(x[PAD - 200 + k]);
        for (uint32_t k = PAD - 200; k + 32 < n; c += pw(x[k + 32]) - pw(x[k]), ++k)
            if (c / 32 > lin * nf) {
                s_on[i] = k;
                break;
            }
        if (s_on[i] < 0 || (uint32_t)s_on[i] + 400 > n) continue;
        for (int k = s_on[i] + 32; k < s_on[i] + 400; ++k) after += pw(x[k]);
        if (after / 368 < 20 * nf) {
            s_on[i] = -1;
            continue;
        }
        c = 0;
        for (uint32_t k = s_on[i]; k < s_on[i] + 32u; ++k) c += pw(x[k]);
        for (uint32_t k = s_on[i]; k + 32 < n - PAD + 200; c += pw(x[k + 32]) - pw(x[k]), ++k)
            if (c / 32 > lin / 2 * nf) s_end[i] = k + 32;
    }
}

/* golden lines: "key value" */
static FILE *s_w;
static char *s_g;
static void golden(const char *key, long v)
{
    if (s_w) {
        fprintf(s_w, "%s %ld\n", key, v);
        return;
    }
    if (!s_g) TEST_FAIL_MESSAGE("testdata/gate_golden.txt missing (gate_test --write)");
    char want[64];
    snprintf(want, sizeof(want), "\n%s ", key);
    char *p = strstr(s_g, want);
    snprintf(msg, sizeof(msg), "%s: not in gate_golden.txt", key);
    TEST_ASSERT_NOT_NULL_MESSAGE(p, msg);
    snprintf(msg, sizeof(msg), "%s (testdata/gate_golden.txt)", key);
    TEST_ASSERT_EQUAL_INT64_MESSAGE(strtol(p + strlen(want), NULL, 10), v, msg);
}

static int cmp(const void *a, const void *b) { return *(const int *)a - *(const int *)b; }

void setUp(void) {}
void tearDown(void) {}

/* Open, close, floor and DC on the bursts, at each block alignment. Late: gate start minus the
 * reference onset; at most 1 percent of the opens may be more than 25 us late (the criterion the
 * taps were chosen on). */
static void test_bursts(void)
{
    static burst_t b[MAXB];
    static int late[SHIFTS * 1024], tail[SHIFTS * 1024];
    unsigned nl = 0, nt = 0, nb = 0, extra = 0, miss = 0, nf_lo = 0, nf_hi = 0, cut = 0, early = 0;
    gate_t g;
    for (unsigned s = 0; s < SHIFTS; ++s) {
        uint32_t sh = 4 * s;
        unsigned n = run(s_x + sh, s_n - sh, b, &g), j = 0;
        TEST_ASSERT_LESS_THAN(MAXB, n);
        nb += n;
        for (unsigned i = !!sh; i < s_nrec; ++i) { /* bursts that start in record i */
            uint32_t a = s_off[i] - sh, e = a + s_len[i];
            unsigned k = 0;
            for (; j < n && b[j].start + sh < s_off[i]; ++j) {}
            for (; j < n && b[j].start < e; ++j, ++k) {
                cut += !!(b[j].e & GATE_CUT), early += !!b[j].early;
                if (k || s_on[i] < 0) continue;
                late[nl++] = (int)(b[j].start - (a + s_on[i]));
                if (s_end[i] >= 0) tail[nt++] = (int)(b[j].last - (a + s_end[i]));
                /* floor at the open against the pad's noise (gate units: 4 taps x 2 x 32 / 2 = 128
                 * x power) */
                double r = b[j].nf / (128 * s_nref[i]);
                nf_lo += r < 0.5, nf_hi += r > 1.5;
            }
            extra += k > 1, miss += !k && s_on[i] >= 0;
        }
    }
    qsort(late, nl, sizeof(int), cmp), qsort(tail, nt, sizeof(int), cmp);
    unsigned l25 = 0, l10 = 0, t20 = 0;
    for (unsigned i = 0; i < nl; ++i)
        l25 += late[i] > 25 * RATE_MSPS, l10 += late[i] > 10 * RATE_MSPS;
    for (unsigned i = 0; i < nt; ++i) t20 += abs(tail[i]) > 20 * RATE_MSPS;
    printf(
        "gate_test: %u records, %u bursts at %u alignments, %u opens matched, %u missed, %u records with a second "
        "burst; late > 25 us %u, > 10 us %u, median %d, p99 %d samples; close: median %d, p1 %d, p99 %d samples, "
        "off > 20 us %u; floor off by 3 dB: %u low %u high\n",
        s_nrec, nb, SHIFTS, nl, miss, extra, l25, l10, late[nl / 2], late[nl * 99 / 100],
        tail[nt / 2], tail[nt / 100], tail[nt * 99 / 100], t20, nf_lo, nf_hi);
    TEST_ASSERT_TRUE_MESSAGE(nl >= SHIFTS * 500, "too few reference onsets matched");
    TEST_ASSERT_TRUE_MESSAGE(l25 * 100 <= nl,
                             "gate opens more than 25 us late on over 1 percent of the bursts");
    TEST_ASSERT_TRUE_MESSAGE(t20 * 100 <= nt,
                             "gate close more than 20 us off the burst end on over 1 percent");
    TEST_ASSERT_TRUE_MESSAGE((nf_lo + nf_hi) * 100 <= nl,
                             "noise floor off the gap's noise on over 1 percent");
    TEST_ASSERT_EQUAL_MESSAGE(0, cut + early, "a burst was length-cut or early-cut");
    golden("bursts", nb), golden("opens", nl), golden("missed", miss), golden("second", extra);
    golden("late25", l25), golden("late10", l10), golden("late_median", late[nl / 2]);
    golden("late_p99", late[nl * 99 / 100]), golden("close_median", tail[nt / 2]);
    golden("close_p1", tail[nt / 100]), golden("close_p99", tail[nt * 99 / 100]);
    golden("floor_low", nf_lo), golden("floor_high", nf_hi);
}

/* DC tracker on the stream: after the whole stream the gate's DC equals the mean of the last 256
 * blocks' taps within 0.25 code (its IIR spans 256 blocks); the AGC input of the bursts against
 * their full-rate rms */
static void test_bursts_dc_agc(void)
{
    static burst_t b[MAXB];
    gate_t g;
    unsigned n = run(s_x, s_n, b, &g);
    double mi = 0, mq = 0, w = 0;
    uint32_t end = s_n / BLK * BLK;
    for (uint32_t pos = end - 1024 * BLK; pos < end;
         pos += BLK) { /* IIR weights, 1 - 1/256 per block */
        double a = pow(1 - 1 / 256.0, (end - BLK - pos) / BLK);
        for (int t = 0; t < 4; ++t) {
            uint8_t v = s_x[pos + (int[]){0, 9, 18, 27}[t]];
            mi += a * i2(v), mq += a * q2(v);
        }
        w += 4 * a;
    }
    double di = g.di / 65536.0,
           dq = g.dq / 65536.0; /* Q16 of the 8-sample sum: 8 x 8192 per 2v+1 */
    printf("DC: gate %.3f %.3f, taps %.3f %.3f\n", di, dq, mi / w, mq / w);
    TEST_ASSERT_DOUBLE_WITHIN(0.25, mi / w, di);
    TEST_ASSERT_DOUBLE_WITHIN(0.25, mq / w, dq);
    /* AGC input: rms (0.1 LSB) of each burst against the full-rate |x| rms of the blocks it sums
     * (the ones after the open block up to the close, END_BLKS of trailing noise included: on a 64
     * us header-only burst that reads about 9 % under the burst alone, on a 2 ms audio burst about
     * 3 %); the firmware steps only on bursts over 300 us on the slot grid, which this check leaves
     * out */
    unsigned big = 0, steps[3] = {0}, lanes = 0;
    for (unsigned k = 0; k < n; ++k) {
        double p = 0;
        for (uint32_t i = b[k].start + BLK; i < b[k].start + BLK + b[k].bn * BLK; ++i)
            p += pw(s_x[i]);
        double ref = 5 * sqrt(p / (b[k].bn * BLK)); /* |x| = sqrt(power) / 2 LSB, in 0.1 LSB */
        big += fabs(b[k].rms - ref) > 0.15 * ref;
        TEST_ASSERT_TRUE(b[k].last - b[k].start + 2 * PAD <= SLOT_BYTES);
        int gi = 60;
        unsigned l = agc_move(b[k].rms, AGC_T, 0, &gi, TOP, NULL);
        steps[gi < 60 ? 0 : gi > 60 ? 2 : 1]++, lanes += l != 0;
    }
    printf(
        "AGC input: %u of %u bursts off the full-rate rms by over 15 %%; at index 60 the AGC would step down %u, "
        "hold %u, up %u, change lane %u\n",
        big, n, steps[0], steps[1], steps[2], lanes);
    TEST_ASSERT_TRUE_MESSAGE(big * 20 <= n, "AGC input off the full-rate rms on over 5 percent");
    golden("rms_off15", big), golden("agc_down", steps[0]), golden("agc_hold", steps[1]),
        golden("agc_up", steps[2]);
}

/* AGC step decisions for the bursts' levels: the middle burst of each rms decile, at index 60 */
static void test_bursts_agc_levels(void)
{
    static burst_t b[MAXB];
    static int rms[MAXB];
    gate_t g;
    unsigned n = run(s_x, s_n, b, &g);
    for (unsigned k = 0; k < n; ++k) rms[k] = b[k].rms;
    qsort(rms, n, sizeof(int), cmp);
    char key[32];
    for (unsigned d = 0; d < 10; ++d) {
        int gi = 60, r = rms[n * d / 10 + n / 20];
        unsigned l = agc_move(r, AGC_T, 0, &gi, TOP, NULL);
        snprintf(key, sizeof(key), "agc_rms%u", d), golden(key, r);
        snprintf(key, sizeof(key), "agc_step%u", d), golden(key, gi - 60 + 100 * (int)l);
    }
}

/* ---- synthetic: the state machine on block powers ---- */

static const uint8_t z[BLK]; /* raw bytes for gate_hold's peak level: code 0 */

/* blocks of power p from pos at threshold thr; bursts closed */
static unsigned feed(gate_t *g, uint32_t *pos, uint32_t p, unsigned blocks, uint32_t thr, bool pcm,
                     burst_t *out)
{
    unsigned k = 0;
    for (unsigned i = 0; i < blocks; ++i, *pos += BLK) k += step(g, z, *pos, p, thr, pcm, &out[k]);
    return k;
}

/* one block above thr opens (START_BLKS 1) at that block; END_BLKS blocks below thr - 3 dB close it
 * with last at the end of the last block above thr - 3 dB; a block between thr - 3 dB and thr keeps
 * it open; blocks below the close level that do not reach END_BLKS do not close; the floor is
 * frozen while open */
static void test_open_close(void)
{
    gate_t g = {.nf = 1000};
    burst_t b[4];
    uint32_t pos = 0, thr = 6300;
    TEST_ASSERT_EQUAL(0, feed(&g, &pos, 1000, 10, thr, false, b));
    TEST_ASSERT_EQUAL(GATE_FIRST | GATE_OPEN, gate_idle(&g, pos, 6301, thr));
    TEST_ASSERT_TRUE(g.in_burst);
    TEST_ASSERT_EQUAL(320, g.start);
    pos += BLK;
    TEST_ASSERT_EQUAL(0, feed(&g, &pos, 3200, 5, thr, false, b)); /* above thr - 3 dB: holds */
    TEST_ASSERT_EQUAL(0,
                      feed(&g, &pos, 1000, END_BLKS - 1, thr, false, b)); /* 3 below: still open */
    TEST_ASSERT_EQUAL(0, feed(&g, &pos, 3200, 1, thr, false, b));         /* resets the count */
    uint32_t end = pos;
    TEST_ASSERT_EQUAL(0,
                      feed(&g, &pos, 3150, END_BLKS - 1, thr, false, b)); /* at thr - 3 dB: below */
    TEST_ASSERT_EQUAL(1, feed(&g, &pos, 1000, 1, thr, false, b));
    TEST_ASSERT_EQUAL(GATE_CLOSE, b[0].e);
    TEST_ASSERT_EQUAL(320, b[0].start);
    TEST_ASSERT_EQUAL(end, b[0].last);
    TEST_ASSERT_EQUAL(6301, b[0].pk);
    TEST_ASSERT_EQUAL(1010, g.nf); /* the opening block's 1/512 only: frozen while open */
    TEST_ASSERT_FALSE(g.in_burst);
}

/* While open nothing reopens: blocks above thr in the close window extend the same burst (one
 * burst, one close); after the close the next block above thr opens a new burst at its own position
 */
static void test_no_reopen(void)
{
    gate_t g = {.nf = 1000};
    burst_t b[4];
    uint32_t pos = 0, thr = 6300;
    TEST_ASSERT_EQUAL(0, feed(&g, &pos, 7000, 3, thr, false, b));
    TEST_ASSERT_EQUAL(0, feed(&g, &pos, 1000, END_BLKS - 1, thr, false, b));
    TEST_ASSERT_EQUAL(0, feed(&g, &pos, 7000, 1, thr, false, b));
    TEST_ASSERT_EQUAL(0, g.start);
    TEST_ASSERT_EQUAL(1, feed(&g, &pos, 1000, END_BLKS, thr, false, b));
    TEST_ASSERT_EQUAL(0, b[0].start);
    TEST_ASSERT_EQUAL((3 + END_BLKS) * BLK, b[0].last);
    uint32_t at = pos;
    TEST_ASSERT_EQUAL(0, feed(&g, &pos, 7000, 1, thr, false, b));
    TEST_ASSERT_TRUE(g.in_burst);
    TEST_ASSERT_EQUAL(at, g.start);
}

/* PCM modes: the early cut on the block that completes PCM_CUT + TAIL samples, once; without pcm
 * none. A burst longer than SLOT_BYTES - 2 PAD is cut (GATE_CUT) with last at start + SLOT_BYTES -
 * 2 PAD, and the next block above thr starts a new burst */
static void test_early_and_length_cut(void)
{
    for (int pcm = 0; pcm < 2; ++pcm) {
        gate_t g = {.nf = 1000};
        burst_t b[4];
        uint32_t pos = 64, thr = 6300;
        unsigned k = feed(&g, &pos, 7000, (SLOT_BYTES - 2 * PAD) / BLK + 1, thr, pcm, b);
        TEST_ASSERT_EQUAL(1, k);
        TEST_ASSERT_EQUAL(GATE_CLOSE | GATE_CUT, b[0].e);
        TEST_ASSERT_EQUAL(64, b[0].start);
        TEST_ASSERT_EQUAL(64 + SLOT_BYTES - 2 * PAD, b[0].last);
        TEST_ASSERT_EQUAL(pcm ? 64 + (PCM_CUT + TAIL + BLK - 1) / BLK * BLK : 0, b[0].early);
        TEST_ASSERT_EQUAL(0, feed(&g, &pos, 7000, 1, thr, pcm, b));
        TEST_ASSERT_TRUE(g.in_burst);
        TEST_ASSERT_EQUAL(pos - BLK, g.start);
    }
}

/* Floor over a quiet gap: down by 1/8 of the gap per block (after noise 6 dB up: within 10 % in 26
 * blocks, 104 us); up by 1/512 in whole units, so it rises by 1 a block and stops 511 short of a
 * higher level (2 ms of noise 3 dB up from 1000 leaves it at 1489); that noise does not open (thr 8
 * dB) */
static void test_floor(void)
{
    uint32_t nf = 4000;
    unsigned k = 0;
    for (; nf > 1100; ++k) nf = gate_floor(nf, 1000);
    TEST_ASSERT_EQUAL(26, k);
    gate_t g = {.nf = 1000};
    burst_t b[4];
    uint32_t pos = 0;
    TEST_ASSERT_EQUAL(0, feed(&g, &pos, 2000, 512, 6300, false, b));
    TEST_ASSERT_FALSE(g.in_burst);
    TEST_ASSERT_EQUAL(1489, g.nf);
}

/* DC: a constant offset is learned with the 256-block IIR (63 % after 256 blocks) and removed from
 * the power, which then sits on the 4-bit floor (8 x 32); the lane rescale moves floor and DC 6 dB
 * per lane, clamped at 256 down */
static void test_dc_and_lane(void)
{
    uint8_t blk[BLK];
    memset(blk, 3 << 4 | 14, BLK); /* I code 3 (2I+1 = 7), Q code -2 (-3) */
    gate_t g = {0};
    for (int k = 0; k < 256; ++k) gate_dc(&g, gate_taps(s_tab, blk));
    TEST_ASSERT_INT_WITHIN(2 * 8192, 7 * 8 * 8192 * 0.632, g.di);
    TEST_ASSERT_INT_WITHIN(2 * 8192, -3 * 8 * 8192 * 0.632, g.dq);
    for (int k = 0; k < 4096; ++k) gate_dc(&g, gate_taps(s_tab, blk));
    TEST_ASSERT_EQUAL(8 * 32, gate_power(&g, gate_taps(s_tab, blk)));
    unsigned lane = 0;
    uint32_t nf = 1000;
    int32_t di = 100, dq = -100;
    gate_lane_rescale(&lane, 2, &nf, &di, &dq);
    TEST_ASSERT_EQUAL(2, lane);
    TEST_ASSERT_EQUAL(16000, nf);
    TEST_ASSERT_EQUAL(400, di);
    TEST_ASSERT_EQUAL(-400, dq);
    gate_lane_rescale(&lane, 0, &nf, &di, &dq);
    TEST_ASSERT_EQUAL(1000, nf);
    TEST_ASSERT_EQUAL(100, di);
    nf = 600, lane = 1;
    gate_lane_rescale(&lane, 0, &nf, &di, &dq);
    TEST_ASSERT_EQUAL(256, nf);
}

/* A far hop pair: channel B's noise sits on 2 LSB of DC per axis, A's on none. Each channel keeps
 * its own floor and DC (gate_hop at the hop, the DC filter skipping the blank from the call's
 * start), so A's noise after a dwell on B stays under the threshold. With one DC for both (the old
 * gate) B's DC was still in the filter when A's dwell began (89 % of it at lead 600) and A's noise
 * opened the gate. The blank: from the call's start up to its end, also while the end is still open
 * (far ahead); positions before the start are not blanked. */
static void test_hop_dc(void)
{
    uint8_t x[2][2][BLK]; /* channel, two noise blocks: A codes 0/-1 (2v+1 = +-1), B codes 1/2 (3,
                             5: DC 4 = 2 LSB) */
    for (int k = 0; k < BLK; ++k)
        x[0][0][k] = 0, x[0][1][k] = 0xff, x[1][0][k] = 1 << 4 | 1, x[1][1][k] = 2 << 4 | 2;
    uint32_t lin = gate_thr_x16(THR_DB), pos = 0;
    gate_t g = {0};
    gate_ch_t ch[2] = {{0}};
    unsigned cur = 0, opens[2][3] = {{0}};
    for (int d = 0; d < 6;
         ++d) { /* dwells A B A B A B of 4.5 ms, a hop (blank 70 us) before each but the first */
        unsigned c = d & 1;
        if (d) gate_hop(&g, ch, &cur, c, 0);
        for (uint32_t k = 0, from = pos, to = pos + 70 * RATE_MSPS; k < 4520 * RATE_MSPS / BLK;
             ++k, pos += BLK) {
            if (!g.in_burst && gate_hop_blank(pos, from, d ? to : from)) continue;
            uint32_t w = gate_taps(s_tab, x[c][k & 1]);
            gate_dc(&g, w);
            uint32_t p = gate_power(&g, w);
            if (!g.nf) g.nf = p;
            uint32_t thr = (uint64_t)g.nf * lin / 16;
            if (!g.in_burst) opens[c][d / 2] += !!(gate_idle(&g, pos, p, thr) & GATE_OPEN);
            else gate_hold(&g, s_amp, z, pos, p, thr), gate_close(&g, p, thr);
        }
    }
    TEST_ASSERT_EQUAL(
        1, opens[1][0]); /* B's first dwell: A's DC carried on, until the filter learns B's */
    for (int r = 0; r < 3; ++r)
        TEST_ASSERT_EQUAL_MESSAGE(0, opens[0][r], "A's noise opened after a dwell on B");
    for (int r = 1; r < 3; ++r)
        TEST_ASSERT_EQUAL_MESSAGE(0, opens[1][r], "B's noise opened after a dwell on A");
    TEST_ASSERT_TRUE(gate_hop_blank(100, 100, 100 + 0x40000000u));
    TEST_ASSERT_TRUE(gate_hop_blank(99 + 560, 100, 100 + 560));
    TEST_ASSERT_FALSE(gate_hop_blank(100 + 560, 100, 100 + 560));
    TEST_ASSERT_FALSE(gate_hop_blank(99, 100, 100 + 0x40000000u));
    TEST_ASSERT_FALSE(gate_hop_blank(
        99, 100, 90)); /* the new start with the last hop's end (gate.c's read order) */
}

/* The AGC input must not depend on where the bar's symbols fall against the taps. At 1.5 Msym/s a
 * symbol is 16/3 samples and the bar's clock runs a few ppm off ours, so the symbol phase at a
 * fixed tap walks through the symbol at a few Hz; taps 0, 10, 16, 26 sat on 2 symbol phases (0 and
 * 7/8) and read the burst 2.1-2.3 dB p5-p95 apart while its full-rate power held within 0.1 dB
 * (3345 IQ records at a fixed index): the "level swing" the AGC stepped on at 8.6-9.6 Hz. Each
 * burst's taps over its reference span at 8 start offsets (0..7 samples, 8 different symbol phases
 * in steps of 3/16): the mean tap power against the full-rate power must not differ by more than
 * 0.5 dB between them */
/* the DC check (gate_dc_off): both hop channels over 1 LSB on an axis 3 seconds in a row calibrate
 * again, and the count starts over; one channel alone (a far pair's channel off the other's
 * tables), a channel not seen since the tune (0), 1.25 LSB exactly (a lock at 1.0-1.1 LSB plays
 * well) or a second back under it do not; in finer lanes the codes are scaled by the caller */
static void test_dc_off(void)
{
    int32_t bad[2][2] = {{-1178, 1229}, {-1024, 1229}}, one[2][2] = {{100, -50}, {1100, 1000}},
            unseen[2][2] = {{-1178, 1229}, {0, 0}}, edge[2][2] = {{640, -640}, {-640, 640}};
    unsigned run = 0, n = 0;
    for (int s = 0; s < 9; ++s) n += gate_dc_off(&run, bad);
    TEST_ASSERT_EQUAL_UINT(3, n); /* seconds 3, 6 and 9 */
    TEST_ASSERT_EQUAL_UINT(0, run);
    for (int s = 0; s < 10; ++s)
        TEST_ASSERT_FALSE(gate_dc_off(&run, one) || gate_dc_off(&run, unseen) ||
                          gate_dc_off(&run, edge));
    TEST_ASSERT_FALSE(gate_dc_off(&run, bad) || gate_dc_off(&run, bad) || gate_dc_off(&run, one));
    TEST_ASSERT_FALSE(gate_dc_off(&run, bad) || gate_dc_off(&run, bad));
    TEST_ASSERT_TRUE(gate_dc_off(&run, bad));
}

static void test_tap_symbol_phase(void)
{
    double m[8] = {0};
    unsigned nb = 0;
    for (unsigned i = 0; i < s_nrec; ++i) {
        const uint8_t *x = s_x + s_off[i];
        if (s_on[i] < 0 || s_end[i] - s_on[i] < 8 * BLK) continue;
        uint32_t n = (s_end[i] - s_on[i] - 8) / BLK * BLK;
        double full = 0;
        for (uint32_t k = 0; k < n + 8; ++k) full += pw(x[s_on[i] + k]);
        full /= n + 8;
        for (int a = 0; a < 8; ++a) {
            double tp = 0;
            for (uint32_t k = 0; k < n; k += BLK) {
                uint32_t w = gate_taps(s_tab, x + s_on[i] + a + k);
                tp += (double)(w & 2047) / 2; /* 4 taps' (i^2 + q^2) / 2, doubled */
            }
            m[a] += 10 * log10(tp / (n / BLK) / 4 / (full / 2));
        }
        ++nb;
    }
    double lo = 1e9, hi = -1e9;
    for (int a = 0; a < 8; ++a) m[a] /= nb, lo = m[a] < lo ? m[a] : lo, hi = m[a] > hi ? m[a] : hi;
    printf("taps against full rate over %u bursts, by sample offset 0-7 (dB):", nb);
    for (int a = 0; a < 8; ++a) printf(" %.2f", m[a]);
    printf("\n");
    TEST_ASSERT_TRUE(nb >= 100);
    TEST_ASSERT_DOUBLE_WITHIN(0.25, (lo + hi) / 2, hi);
}

/* gate_run with gate_task's handling of its events against the per-block loop it replaced (lane
 * switch, hop, blank, rules, early cut, close in that order per block), on the bursts in ticks of
 * 4000-12000 samples, with hops every 4.52 ms (blanked through a 0x40000000 window in the tick that
 * announces them, then 150 us), lane switches and a whole-cut decision that varies by burst: the
 * same events at the same positions with the same state. Each record's burst is repeated up to 0, 2
 * or 2.6 ms (pads kept), for the early cut and the length cut. */
typedef struct {
    uint32_t pos;
    unsigned e;
    gate_t g;
} ev_t;

static bool same(const gate_t *a, const gate_t *b)
{
    return a->nf == b->nf && a->di == b->di && a->dq == b->dq && a->start == b->start &&
           a->last == b->last && a->pk == b->pk && a->amp == b->amp && a->bpow == b->bpow &&
           a->bn == b->bn && a->above == b->above && a->below == b->below &&
           a->in_burst == b->in_burst && a->early == b->early;
}

static bool whole(uint32_t start) { return start / BLK % 3 == 0; } /* stands in for i2s_whole */

static uint8_t *s_y;           /* the stretched stream */
static unsigned s_blank_close; /* bursts closed at a hop's blank */
static uint32_t s_ny;

static unsigned drive(bool old, ev_t *log)
{
    if (!s_y) {
        s_y = malloc(s_nrec * (SLOT_BYTES + 2 * PAD) + s_n);
        for (unsigned i = 0; i < s_nrec; ++i) {
            const uint8_t *x = s_x + s_off[i];
            uint32_t body = s_len[i] - 2 * PAD, want = i % 3 * (i % 3 == 1 ? 16000 : 10400), k = 0;
            memcpy(s_y + s_ny, x, PAD), s_ny += PAD;
            do memcpy(s_y + s_ny, x + PAD, body), s_ny += body, k += body;
            while (k < want);
            memcpy(s_y + s_ny, x + s_len[i] - PAD, PAD), s_ny += PAD;
        }
    }
    uint32_t lin = gate_thr_x16(THR_DB), pos = 0, seed = 1, n = 0, hop_n = 0;
    unsigned lane = 1, ch_k = 0, lane_to = 1, hop_idx = 0;
    uint32_t lane_at = 0, hop_at = 0, bl = 0;
    gate_ch_t ch[2] = {{0}};
    gate_t g = {0};
    bool full = false;
    for (uint32_t head = 0; head + 12000 < s_ny;) {
        seed = seed * 1103515245 + 12345, head += 4000 + seed % 8000;
        /* the radio between ticks: a hop announced up to 4000 samples before its position, a lane
         * switch now and then */
        uint32_t at = 20000 + hop_n * 36160;
        if (at < head + 4000) hop_at = at, hop_idx = ++hop_n & 1, bl = at + 0x40000000u;
        else if (bl - hop_at == 0x40000000u) bl = hop_at + 1200;
        if (seed % 7 == 0) lane_to = seed / 7 % 3, lane_at = head - seed % 3000;
        if (old)
            for (; head - pos >= BLK; pos += BLK) {
                const uint8_t *b = s_y + pos;
                if (lane != lane_to && pos - lane_at < 0x80000000u)
                    gate_lane_rescale(&lane, lane_to, &g.nf, &g.di, &g.dq);
                if (ch_k != hop_idx && pos - hop_at < 0x80000000u)
                    gate_hop(&g, ch, &ch_k, hop_idx, lane);
                if (gate_hop_blank(pos, hop_at, bl)) {
                    g.above = 0;
                    if (g.in_burst) {
                        g.in_burst = false;
                        if (g.bn) log[n++] = (ev_t){pos, GATE_CLOSE, g};
                    }
                    continue;
                }
                uint32_t w = gate_taps(s_tab, b);
                gate_dc(&g, w);
                uint32_t p = gate_power(&g, w);
                if (!g.nf) g.nf = p;
                uint32_t thr = (uint64_t)g.nf * lin / 16;
                if (!g.in_burst) {
                    unsigned e = gate_idle(&g, pos, p, thr);
                    if (e) log[n++] = (ev_t){pos, e, g};
                    if (e & GATE_OPEN) full = false;
                } else {
                    gate_hold(&g, s_amp, b, pos, p, thr);
                    if (!g.early && !full && gate_early(&g, pos) && !(full = whole(g.start)))
                        g.early = true, log[n++] = (ev_t){pos, GATE_EARLY, g};
                    unsigned e = gate_close(&g, p, thr);
                    if (e) log[n++] = (ev_t){pos, e, g};
                }
            }
        else {
            gate_tick_t t = {.lin_x16 = lin,
                             .lane_at = lane_at,
                             .hop_at = hop_at,
                             .bl = bl,
                             .lane_pend = lane != lane_to,
                             .hop_pend = ch_k != hop_idx,
                             .early_ok = !full};
            for (unsigned e; (e = gate_run(&g, &t, &pos, head, s_y, 0xffffffffu, s_tab, s_amp));) {
                if (e & GATE_SWITCH) {
                    if (t.lane_pend && pos - lane_at < 0x80000000u)
                        gate_lane_rescale(&lane, lane_to, &g.nf, &g.di, &g.dq);
                    if (t.hop_pend && pos - hop_at < 0x80000000u)
                        gate_hop(&g, ch, &ch_k, hop_idx, lane);
                    t.lane_pend = lane != lane_to, t.hop_pend = ch_k != hop_idx;
                    continue;
                }
                if (e & (GATE_FIRST | GATE_OPEN)) log[n++] = (ev_t){pos, e, g};
                if (e & GATE_OPEN) full = false, t.early_ok = true;
                if (e & GATE_EARLY) {
                    if (!(full = whole(g.start)))
                        g.early = true, log[n++] = (ev_t){pos, GATE_EARLY, g};
                    t.early_ok = !full;
                    e = gate_close(&g, t.p, t.thr);
                }
                if (e & GATE_CLOSE) { /* a burst open at a hop's start ends there (the blank is not
                                         part of it) */
                    log[n++] = (ev_t){pos, e, g};
                    TEST_ASSERT_FALSE(hop_at - g.start < g.last - g.start && g.last - hop_at > BLK);
                    s_blank_close += gate_hop_blank(pos, hop_at, bl);
                }
                pos += BLK;
            }
        }
    }
    log[n++] = (ev_t){pos, 0, g};
    return n;
}

static void test_run_matches_blocks(void)
{
    static ev_t a[4 * MAXB], b[4 * MAXB];
    unsigned na = drive(true, a), nb = drive(false, b), early = 0, cut = 0;
    TEST_ASSERT_GREATER_THAN(1000, na);
    TEST_ASSERT_EQUAL(na, nb);
    for (unsigned i = 0; i < na; ++i) {
        snprintf(msg, sizeof(msg), "event %u at %u: %u against %u", i, (unsigned)a[i].pos, a[i].e,
                 b[i].e);
        TEST_ASSERT_TRUE_MESSAGE(a[i].pos == b[i].pos && a[i].e == b[i].e && same(&a[i].g, &b[i].g),
                                 msg);
        early += a[i].e == GATE_EARLY, cut += !!(a[i].e & GATE_CUT);
    }
    printf(
        "gate_test: gate_run %u events (%u early cuts, %u length cuts, %u closed at a hop) as the per-block loop\n",
        na, early, cut, s_blank_close);
    TEST_ASSERT_GREATER_THAN(10, s_blank_close);
    TEST_ASSERT_GREATER_THAN(100, early);
    TEST_ASSERT_GREATER_THAN(80, cut);
}

int main(int argc, char **argv)
{
    gate_tables(s_tab, s_amp);
    load();
    if (argc > 1 && !strcmp(argv[1], "--write")) s_w = fopen(DIR "gate_golden.txt", "w");
    else {
        FILE *f = fopen(DIR "gate_golden.txt", "rb");
        if (f) {
            s_g = calloc(1, 1 << 16), s_g[0] = '\n';
            if (!fread(s_g + 1, 1, (1 << 16) - 2, f)) s_g = NULL;
            fclose(f);
        }
    }
    UNITY_BEGIN();
    RUN_TEST(test_bursts);
    RUN_TEST(test_bursts_dc_agc);
    RUN_TEST(test_bursts_agc_levels);
    RUN_TEST(test_open_close);
    RUN_TEST(test_no_reopen);
    RUN_TEST(test_early_and_length_cut);
    RUN_TEST(test_floor);
    RUN_TEST(test_dc_and_lane);
    RUN_TEST(test_hop_dc);
    RUN_TEST(test_dc_off);
    RUN_TEST(test_tap_symbol_phase);
    RUN_TEST(test_run_matches_blocks);
    if (s_w) fclose(s_w);
    return UNITY_END();
}
