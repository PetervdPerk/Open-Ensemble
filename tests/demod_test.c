// SPDX-License-Identifier: GPL-3.0-only
/* Host check of the symbol timing in main/demod.c: synthetic two-carrier bursts (preamble, sync,
 * random data, 12 dB SNR, 4-bit codes) demodulated with the gate start moved by 0..7 samples, on
 * time and 32 us late. Fails if rejects, q or the timing estimate depend on the start alignment.
 * Also the lanes at a weak channel's SNR (the fine lane's quantization and wrap against the coarse
 * lane). The burst demodulated as it arrives (demod_feed in pieces) against one call, on synthetic
 * bursts and the recorded ones of testdata/iq.bin. Symbol errors, q and the offset estimate across
 * carrier offsets, timing, levels, DC and the carriers sent; heavily clipped bursts kept by the
 * structure check; records of any length with the gate start and end anywhere. Unity (ESP-IDF's
 * copy); by hand, in tests/: U=${IDF_PATH:-$HOME/esp/esp-idf}/components/unity/unity/src cc -O2
 * -Wall -DUNITY_INCLUDE_DOUBLE -I$U -o /tmp/demod_test demod_test.c $U/unity.c -lm &&
 * /tmp/demod_test */
#define DEMOD_HOST
#include "../firmware/main/demod.c"
#include <complex.h>
#include <stdio.h>
#include <string.h>
#include "unity.h"

#define NB 200
#define NSYM 400
#define PADS 800
#define LEN (2 * PADS + NSYM * 16 / 3)

static double rrc(double t) /* roll-off 0.5, t in symbols */
{
    const double b = 0.5, pi = 3.14159265358979;
    if (fabs(t) < 1e-9) return 1 - b + 4 * b / pi;
    if (fabs(fabs(4 * b * t) - 1) < 1e-9)
        return b / sqrt(2) * ((1 + 2 / pi) * sin(pi / 4 / b) + (1 - 2 / pi) * cos(pi / 4 / b));
    return (sin(pi * t * (1 - b)) + 4 * b * t * cos(pi * t * (1 + b))) /
           (pi * t * (1 - 16 * b * b * t * t));
}

static double gauss(void) { return sqrt(-2 * log(1 - drand48())) * cos(2 * M_PI * drand48()); }

/* One synthetic burst into 4-bit codes b: SNR (dB, over the 8 MHz band) and in-burst rms level
 * (LSB); wrap 0: the coarse lane (clips at -8..7), 1: a fine lane (sign kept, magnitude beyond 8
 * wraps back toward 0, bit 8 dropped) */
static void gen(uint8_t *b, double snr, double lvl, int wrap)
{
    static double complex x[LEN];
    double t0 = PADS + 32 * drand48(), p2 = 0; /* burst start, samples */
    for (int i = 0; i < LEN; ++i) x[i] = 0;
    for (int c = 0; c < 2; ++c) {
        double complex s[NSYM];
        double ph = 0;
        for (int k = 0; k < NSYM; ++k) {
            int d = k < 30   ? (k & 1 ? 0 : 2)
                    : k < 49 ? "1230123012301230123"[k - 30] - '0'
                             : (int)(4 * drand48());
            s[k] = cexp(I * (ph += M_PI / 4 + M_PI / 2 * d));
        }
        double w = 2 * M_PI * (c ? 1380e3 : -620e3) / 8e6;
        for (int i = 0; i < LEN; ++i) {
            double t = (i - t0) * 3 / 16;
            double complex y = 0;
            for (int k = (int)floor(t) - 6; k <= (int)floor(t) + 6; ++k)
                if (k >= 0 && k < NSYM) y += s[k] * rrc(t - k);
            x[i] += y * cexp(I * w * i);
        }
    }
    for (int i = PADS + 100; i < PADS + NSYM * 5; ++i) p2 += creal(x[i] * conj(x[i]));
    p2 /= NSYM * 5 - 100;
    double g = lvl / sqrt(p2 * (1 + pow(10, -snr / 10))), sn = pow(10, -snr / 20.0) / sqrt(2);
    for (int i = 0; i < LEN; ++i) {
        double complex y = g * (x[i] + sn * sqrt(p2) * (gauss() + I * gauss()));
        int v[2] = {(int)floor(creal(y)), (int)floor(cimag(y))};
        for (int k = 0; k < 2; ++k)
            v[k] = wrap ? (v[k] >= 0 ? v[k] & 7 : -8 + ((v[k] + 8) & 7)) : fmin(7, fmax(-8, v[k]));
        b[i] = (v[0] & 15) << 4 | (v[1] & 15);
    }
}

/* Mean q (deg) of n bursts on the lower carrier */
static double qmean(int n, double snr, double lvl, int wrap)
{
    static uint8_t b[LEN];
    static uint16_t work[LEN];
    double q = 0;
    int k = 0;
    for (int r = 0; r < n; ++r) {
        demod_out_t o;
        gen(b, snr, lvl, wrap);
        if (demod_carrier(b, LEN, PADS, LEN - PADS, 0, -620000, 0, 0, work, &o) > 0)
            q += o.q / 4.0, ++k;
    }
    return q / k;
}

void setUp(void) {}
void tearDown(void) {}

/* the gate start moved by 0..7 samples, on time and 32 us late: rejects, q and timing independent
 * of the alignment */
static void test_start_alignment(void)
{
    static uint8_t b[LEN];
    static uint16_t work[LEN];
    int rej[8] = {0};
    double qs[8] = {0}, tsp = 0;
    int nok = 0;
    for (int r = 0; r < NB; ++r) {
        gen(b, 12, 5.4, 0);
        int late = r & 1 ? 256 : 0, q[8], t[8], all = 1;
        double complex z = 0;
        for (int k = 0; k < 8; ++k) {
            demod_out_t o;
            if (demod_carrier(b, LEN, PADS + late + k, LEN - PADS, 0, -620000, 0, 0, work, &o) <=
                0) {
                ++rej[k], all = 0;
                continue;
            }
            q[k] = o.q, t[k] = o.pos48;
            z += cexp(I * 2 * M_PI * (t[k] & 255) / 256);
        }
        if (!all) continue;
        ++nok;
        for (int k = 0; k < 8; ++k) qs[k] += q[k] / 4.0;
        tsp += sqrt(-2 * log(fmin(1, cabs(z) / 8))) * 180 /
               M_PI; /* circular std over the shifts, degrees of a symbol */
    }
    int rmin = NB, rmax = 0, rsum = 0;
    double qmin = 1e9, qmax = 0;
    for (int k = 0; k < 8; ++k) {
        rmin = rej[k] < rmin ? rej[k] : rmin, rmax = rej[k] > rmax ? rej[k] : rmax, rsum += rej[k];
        qs[k] /= nok, qmin = fmin(qmin, qs[k]), qmax = fmax(qmax, qs[k]);
        printf("shift %d: rejects %d, mean q %.2f deg\n", k, rej[k], qs[k]);
    }
    printf(
        "timing spread across shifts %.1f deg of a symbol (mean), %d of %d bursts kept at every shift\n",
        tsp / nok, nok, NB);
    TEST_ASSERT_LESS_OR_EQUAL_INT(2 * rmin + 2, rmax); /* no alignment-dependent rejects, */
    TEST_ASSERT_LESS_OR_EQUAL_INT(NB * 8 / 100, rsum); /* under 1 % in all */
    TEST_ASSERT_LESS_THAN_DOUBLE(0.25, qmax - qmin);
    TEST_ASSERT_LESS_THAN_DOUBLE(8, tsp / nok);
}

/* from: the chunks between the first KA symbols and the one holding symbol from give zero dibits,
 * the first symbol after them too (no reference); every dibit after it as without the skip */
static void test_skip(void)
{
    static uint8_t b[LEN];
    static uint16_t w0[LEN], w1[LEN];
    demod_out_t o0, o1;
    int n = 0;
    for (int r = 0; r < 20; ++r) {
        gen(b, 12, 5.4, 0);
        if (demod_carrier(b, LEN, PADS, LEN - PADS, 0, -620000, 0, 0, w0, &o0) <= 0) continue;
        TEST_ASSERT_EQUAL_INT(o0.n,
                              demod_carrier(b, LEN, PADS, LEN - PADS, 300, -620000, 0, 0, w1, &o1));
        TEST_ASSERT_EQUAL_INT(o0.pos48, o1.pos48);
        for (int m = 0; m < o0.n; ++m) {
            int d0 = ((uint8_t *)w0)[m >> 2] >> (6 - 2 * (m & 3)) & 3,
                d1 = ((uint8_t *)w1)[m >> 2] >> (6 - 2 * (m & 3)) & 3;
            TEST_ASSERT_EQUAL_INT_MESSAGE(m < 239 || m >= 288 ? d0 : 0, d1, "dibit");
        }
        ++n;
    }
    TEST_ASSERT_GREATER_THAN_INT(15, n);
}

static void test_lanes_weak_channel(void)
{
    /* lanes at a weak channel's SNR (5801 on the fine lane: nf 29-36 against rms 32-40, about 10.5
     * dB over the band, q 12-15 deg): the fine lane at its target (32, 3.2 LSB) costs under 1 deg
     * against the coarse lane at 54, so its q is the channel's, not the lane's; above about 4 LSB
     * the wrap costs more */
    double qf = qmean(100, 10.5, 3.2, 1), qc = qmean(100, 10.5, 5.4, 0),
           qw = qmean(100, 10.5, 4.8, 1);
    printf(
        "10.5 dB: q fine lane at 3.2 LSB %.2f deg, coarse at 5.4 %.2f deg, fine at 4.8 (wraps) %.2f deg\n",
        qf, qc, qw);
    TEST_ASSERT_GREATER_THAN_DOUBLE(10, qf);
    TEST_ASSERT_LESS_THAN_DOUBLE(14, qf);
    TEST_ASSERT_LESS_THAN_DOUBLE(1.0, qf - qc);
    TEST_ASSERT_GREATER_THAN_DOUBLE(qf + 0.5, qw);
}

/* b[0..len), burst start..end, demodulated as the gate hands it over: the samples in random steps,
 * the end's lower bound up to 400 samples behind them, then the cut (all samples, not yet final)
 * and the final call; must match demod_carrier bit for bit, with less than a chunk left for the
 * final call once the burst holds the timing window */
static void stream_check(const uint8_t *b, int len, int start, int end, int32_t f, const char *what)
{
    static uint16_t w1[4096], w2[4096]; /* len * 3 / 16 for records up to 20000 */
    static demod_t d;
    demod_out_t o1 = {0}, o2 = {0};
    int n1 = demod_carrier(b, len, start, end, 0, f, 0, 0, w1, &o1), n2 = -1;
    demod_begin(&d, b, start, f, 0, 0, w2);
    for (int a = 0; n2 < 0 && a < len;) {
        a = a + 1 + (int)(lrand48() % 2048) < len ? a + 1 + (int)(lrand48() % 2048) : len;
        int e = a - (int)(lrand48() % 400);
        n2 = demod_feed(&d, a, e < end ? e : end, 0, &o2);
    }
    if (n2 < 0) n2 = demod_feed(&d, len, end, 0, &o2);
    int k0 = d.k0;
    if (n2 < 0) n2 = demod_feed(&d, len, end, 1, &o2);
    TEST_ASSERT_EQUAL_INT_MESSAGE(n1, n2, what);
    if (n1 <= 0) return;
    TEST_ASSERT_EQUAL_INT_MESSAGE(o1.pos48, o2.pos48, what);
    TEST_ASSERT_EQUAL_INT_MESSAGE(o1.cfo_hz, o2.cfo_hz, what);
    TEST_ASSERT_EQUAL_INT_MESSAGE(o1.q, o2.q, what);
    TEST_ASSERT_EQUAL_MEMORY_MESSAGE(w1, w2, (n1 + 3) / 4, what);
    /* a chunk and the up to 9 symbols past the gate's end + 16 (the samples the filter reads after
     * them arrive last) */
    if (end - start >= 240) TEST_ASSERT_LESS_THAN_INT_MESSAGE(CH + 10, n1 + 1 - k0, what);
}

static void test_stream(void)
{
    static uint8_t b[LEN];
    char what[64];
    int nrec = 0;
    for (int r = 0; r < 40;
         ++r) { /* synthetic: random end, the record cut 64 samples after it (PCM modes) or not */
        gen(b, 12, 5.4, 0);
        int end = PADS + 100 + (int)(lrand48() % (NSYM * 16 / 3 - 100));
        snprintf(what, sizeof(what), "synthetic %d end %d", r, end);
        stream_check(b, r & 1 ? LEN : end + 64, PADS + (r & 7), r & 1 ? LEN - PADS : end, -620000,
                     what);
    }
    FILE *f = fopen("testdata/iq.bin", "rb");
    TEST_ASSERT_NOT_NULL(f);
    static uint8_t h[30];
    while (fread(h, 1, 30, f) == 30) { /* "OQRX" seq t_us len ..., as replay_test */
        int len = h[16] | h[17] << 8 | h[18] << 16 | h[19] << 24;
        static uint8_t rb[20000];
        TEST_ASSERT_TRUE(len <= (int)sizeof(rb) && fread(rb, 1, len, f) == (size_t)len);
        for (int c = 0; c < 2; ++c) {
            snprintf(what, sizeof(what), "iq.bin record %d carrier %d", nrec, c);
            stream_check(rb, len, 800, len - 800, 350000 + (c ? 1000000 : -1000000), what);
        }
        ++nrec;
    }
    fclose(f);
    printf(
        "streamed demodulation identical on 40 synthetic bursts and %d recorded ones (both carriers)\n",
        nrec);
    TEST_ASSERT_GREATER_THAN_INT(100, nrec);
}

/* One burst of known symbols d[c][k] (preamble, sync-like word, then random) on the carriers in
 * mask (bit 0 lower at -620 kHz, bit 1 upper at +1380 kHz), both moved by df Hz, the burst starting
 * frac samples after PADS, at rms level lvl (LSB, in the burst), SNR snr dB over the 8 MHz band, DC
 * (dc LSB on I, -dc / 2 on Q) before the 4-bit codes (clipped at -8..7) */
static void gen2(uint8_t *b, int d[2][NSYM], int mask, double df, double frac, double lvl,
                 double snr, double dc)
{
    static double complex x[LEN];
    double t0 = PADS + frac, p2 = 0;
    for (int i = 0; i < LEN; ++i) x[i] = 0;
    for (int c = 0; c < 2; ++c) {
        double complex s[NSYM];
        double ph = 0;
        for (int k = 0; k < NSYM; ++k) {
            d[c][k] = k < 30   ? (k & 1 ? 0 : 2)
                      : k < 49 ? "1230123012301230123"[k - 30] - '0'
                               : (int)(4 * drand48());
            s[k] = cexp(I * (ph += M_PI / 4 + M_PI / 2 * d[c][k]));
        }
        if (!(mask >> c & 1)) continue;
        double w = 2 * M_PI * ((c ? 1380e3 : -620e3) + df) / 8e6;
        for (int i = 0; i < LEN; ++i) {
            double t = (i - t0) * 3 / 16;
            double complex y = 0;
            for (int k = (int)floor(t) - 6; k <= (int)floor(t) + 6; ++k)
                if (k >= 0 && k < NSYM) y += s[k] * rrc(t - k);
            x[i] += y * cexp(I * w * i);
        }
    }
    for (int i = PADS + 100; i < PADS + NSYM * 5; ++i) p2 += creal(x[i] * conj(x[i]));
    p2 /= NSYM * 5 - 100;
    double g = lvl / sqrt(p2 * (1 + pow(10, -snr / 10))), sn = pow(10, -snr / 20.0) / sqrt(2);
    for (int i = 0; i < LEN; ++i) {
        double complex y = g * (x[i] + sn * sqrt(p2) * (gauss() + I * gauss())) + dc - I * dc / 2;
        int v[2] = {(int)fmin(7, fmax(-8, floor(creal(y)))),
                    (int)fmin(7, fmax(-8, floor(cimag(y))))};
        b[i] = (v[0] & 15) << 4 | (v[1] & 15);
    }
}

/* symbol errors of n demodulated symbols w against d (burst symbols 1..NSYM-2, the alignment
 * searched) */
static int ser(const uint16_t *w, int n, const int *d, int *cnt)
{
    int best = 1 << 30;
    for (int o = DEMOD_LEAD - 24; o <= DEMOD_LEAD + 24; ++o) {
        int e = 0, m = 0;
        for (int k = 1; k < NSYM - 1 && k + o - 1 < n; ++k, ++m)
            e +=
                (((const uint8_t *)w)[(k + o - 1) >> 2] >> (6 - 2 * ((k + o - 1) & 3)) & 3) != d[k];
        if (m > NSYM / 2 && e < best) best = e, *cnt = m;
    }
    return best;
}

/* Carrier offsets 0, +-5, +-20 kHz against the NCO, the burst 0 to 1 sample after the nominal
 * start, levels from 2 LSB rms to deep clipping (10 LSB against the 4-bit rails at 8), a DC offset
 * of 1.5 LSB removed with the gate's estimate (dci, dcq), one carrier or both: symbol errors, q and
 * the offset estimate within bounds on each carrier sent at 20 dB SNR; a carrier not sent is
 * rejected (structure check); each burst also through stream_check (demod_feed in pieces against
 * one call, symbol for symbol) */
static void test_conditions(void)
{
    static uint8_t b[LEN];
    static uint16_t work[LEN];
    static int d[2][NSYM];
    static const double dfs[5] = {0, 5e3, -5e3, 20e3, -20e3}, lvls[5] = {2, 3.2, 5.4, 8, 10};
    long err[5] = {0}, sym[5] = {0}, rej = 0, gone = 0;
    double qmax[5] = {0};
    char what[96];
    for (int r = 0; r < 300; ++r) {
        int li = r % 5, mask = r % 7 == 6 ? 1 + (r / 7 & 1) : 3, dcon = r % 3 == 2;
        double df = dfs[r / 5 % 5], frac = (r / 25 % 5) / 4.0, dc = dcon ? 1.5 - 3 * (r & 1) : 0;
        gen2(b, d, mask, df, frac, lvls[li], 20, dc);
        for (int c = 0; c < 2; ++c) {
            demod_out_t o;
            int32_t f = c ? 1380000 : -620000;
            int n = demod_carrier(b, LEN, PADS, LEN - PADS, 0, f, (int)lround(512 * dc),
                                  (int)lround(-256 * dc), work, &o);
            snprintf(what, sizeof(what),
                     "burst %d carrier %d: df %.0f frac %.2f level %.1f dc %.1f", r, c, df, frac,
                     lvls[li], dc);
            if (!(mask >> c & 1)) {
                ++gone, rej += n <= 0;
                continue;
            }
            TEST_ASSERT_GREATER_THAN_INT_MESSAGE(0, n, what);
            int cnt = 0, e = ser(work, n, d[c], &cnt);
            err[li] += e, sym[li] += cnt, qmax[li] = fmax(qmax[li], o.q / 4.0);
            snprintf(what + strlen(what), sizeof(what) - strlen(what), ": %d errors, q %.1f", e,
                     o.q / 4.0);
            snprintf(what + strlen(what), sizeof(what) - strlen(what), ", offset %d Hz", o.cfo_hz);
            /* up to 8 LSB (the AGC band and its clipping edge): no error, q under 12 deg, the
             * offset within 3 kHz; at 10 LSB (deep clipping, with DC) 2 errors, 18 deg, 6 kHz */
            TEST_ASSERT_TRUE_MESSAGE(li < 4 ? !e && o.q <= 4 * 12 && abs(o.cfo_hz - (int)df) < 3000
                                            : e <= 2 && o.q <= 4 * 18 &&
                                                  abs(o.cfo_hz - (int)df) < 6000,
                                     what);
            stream_check(b, LEN, PADS, LEN - PADS, f, what);
        }
    }
    for (int li = 0; li < 5; ++li)
        printf("level %.1f LSB: symbol error rate %.2e (%ld symbols), q up to %.1f deg\n", lvls[li],
               (double)err[li] / sym[li], sym[li], qmax[li]);
    printf("carrier not sent: %ld of %ld rejected\n", rej, gone);
    TEST_ASSERT_EQUAL_INT(gone, rej);
}

/* Heavy clipping (14 LSB rms against the 4-bit rails at 8, 25 dB SNR: half the codes on the rails,
 * as bursts reading 60 and above on air): the structure check's |mean e^(j 4 dphase)| reads
 * 0.44-0.65 here (down to 0.31 on recorded clipped bursts that decode whole), as the 4th power
 * multiplies the phase error by 4, yet each carrier decodes with at most 2 symbol errors. No
 * carrier may be rejected; a threshold of 0.5 rejects about one in eight */
static void test_clipped(void)
{
    static uint8_t b[LEN];
    static uint16_t work[LEN];
    static int d[2][NSYM];
    long err = 0, sym = 0, rail = 0, codes = 0;
    char what[64];
    for (int r = 0; r < 100; ++r) {
        gen2(b, d, 3, 0, (r % 4) / 4.0, 14, 25, 0);
        for (int i = PADS + 100; i < LEN - PADS; ++i, codes += 2)
            rail += ((b[i] >> 4) == 7 || (b[i] >> 4) == 8) + ((b[i] & 15) == 7 || (b[i] & 15) == 8);
        for (int c = 0; c < 2; ++c) {
            demod_out_t o;
            int n = demod_carrier(b, LEN, PADS, LEN - PADS, 0, c ? 1380000 : -620000, 0, 0, work,
                                  &o),
                cnt = 0, e;
            snprintf(what, sizeof(what), "burst %d carrier %d", r, c);
            TEST_ASSERT_GREATER_THAN_INT_MESSAGE(0, n, what);
            err += e = ser(work, n, d[c], &cnt), sym += cnt;
            TEST_ASSERT_LESS_OR_EQUAL_INT_MESSAGE(2, e, what);
        }
    }
    printf(
        "clipped: %.0f %% of the codes on the rails, 200 carriers demodulated, symbol error rate %.1e\n",
        100.0 * rail / codes, (double)err / sym);
}

/* Records of any length (0 up to a burst and more), gate starts and ends anywhere in them or past
 * the end, random or burst samples, demodulated in one call, in pieces and then demod_span over any
 * range: never a read past the record or a write past work's len * 3 / 16 entries (exactly sized
 * buffers; the sanitizer build finds any), and the symbol count within what the record holds */
static void test_edges(void)
{
    static uint8_t g[LEN];
    static demod_t dd;
    int ok = 0;
    for (int r = 0; r < 400; ++r) {
        if (!(r & 15)) gen(g, 12, 5.4, 0);
        int len = r & 1 ? (int)(lrand48() % 400) : (int)(lrand48() % LEN),
            start = len ? (int)(lrand48() % (len + 1)) : 0;
        int end = start + (int)(lrand48() % (len + 600 - start + 1));
        uint8_t *b = malloc(len + 1);
        uint16_t *w = malloc((len * 3 / 16 + 1) * sizeof(uint16_t));
        for (int i = 0; i < len; ++i) b[i] = r & 2 ? g[i] : (uint8_t)lrand48();
        demod_out_t o;
        int n = demod_carrier(b, len, start, end, r & 4 ? 300 : 0, -620000, 0, 0, w, &o);
        TEST_ASSERT_TRUE(n <= len * 3 / 16); /* symbols the record can hold */
        demod_begin(&dd, b, start, -620000, 0, 0, w);
        int m = -1;
        for (int a = 0; m < 0 && a <= len; a += 1 + (int)(lrand48() % 700))
            m = demod_feed(&dd, a, a < end ? a : end, 0, &o);
        if (m < 0) m = demod_feed(&dd, len, end, 1, &o);
        TEST_ASSERT_EQUAL_INT(n, m);
        if (m > 0) {
            int a = (int)(lrand48() % (m + 400)), e = a + (int)(lrand48() % 400);
            TEST_ASSERT_TRUE(demod_span(&dd, len, a, e) <= e);
            ++ok;
        }
        free(b), free(w);
    }
    printf("edges: 400 records, %d demodulated\n", ok);
}

int main(void)
{
    demod_init();
    srand48(1);
    UNITY_BEGIN();
    RUN_TEST(test_start_alignment);
    RUN_TEST(test_skip);
    RUN_TEST(test_lanes_weak_channel);
    RUN_TEST(test_stream);
    RUN_TEST(test_conditions);
    RUN_TEST(test_clipped);
    RUN_TEST(test_edges);
    return UNITY_END();
}
