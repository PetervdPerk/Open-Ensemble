// SPDX-License-Identifier: GPL-3.0-only
/* pi/4-DQPSK symbol demodulator for one carrier of a burst held in memory
 * (one byte per 8 MS/s complex sample, high nibble I, low nibble Q).
 *
 * 16-tap RRC matched filter (roll-off 0.5, tabulated at 1/48 sample so any
 * timing phase is a table offset) with the carrier's mix folded into the taps:
 * g_j = h_j e^(-j w (j - 7)), computed only at the symbol instants (one output
 * per symbol; the timing phase repeats every 3 symbols = 16 samples, so three
 * tap sets). Open-loop symbol timing from the |y|^2 line at 1.5 MHz over the
 * first 256 samples, every second one. The burst is filtered in chunks of 48 symbols: the chunk's
 * samples are converted to words once, then eight outputs of the same tap set
 * share each tap load. The first KA symbols (lead-in, preamble, sync, header)
 * are detected by angle (integer atan2): structure check, carrier offset from
 * the 4th power of the in-burst differential products, and the error statistic
 * q. The rest by decision-feedback differential detection: the sign of y_k against
 * a reference built from the previous symbols and decisions, turned by the NCO
 * step and the carrier offset (dfdd): no atan, no division. Dibit
 * k = 0..3 for dphase = 45 + 90 k degrees. Angles are uint16 (65536 per turn).
 *
 * A sample is one word, I * 65536 + Q (4-bit codes as 2v + 1, |.| <= 15), so
 * one multiply per tap and part of g gives I g and Q g at once (SWAR). Taps
 * peak at 256 and |h| sums to at most 1552, so each part stays below
 * 15 * 1552 = 23280 and inside 16 bits.
 *
 * DC (the gate's running mean of the codes) is removed after the filter: the
 * filter is linear, so sum g_j (x_j - d) = sum g_j x_j - d sum g_j, a constant
 * per tap set; two subtractions per output and nothing per sample. */
#include <math.h>
#include <stdlib.h>
#include "demod.h"
#ifdef DEMOD_HOST
#define CYC() 0u
#else
#include "esp_cpu.h"
#define CYC() esp_cpu_get_cycle_count()
#endif
uint32_t demod_prof[8]; /* cycles: timing, sample conversion, filter, detection (header, body);
                           symbols; bursts */
uint32_t
    demod_rej[2]; /* carriers not demodulated: record too short for the timing window and lead-in;
                   * structure check (|mean e^(j 4 dphase)| below 0.3: no pi/4-DQPSK) */

#define TAPS                                                                                       \
    16 /* +-1.5 symbols; 24 gain 0.2 deg rms; 14 lose 0.5 deg, 12 lose 2.75 deg (98.7 % checks) */
#define LEAD DEMOD_LEAD /* 64 us */
#define SPS48 256       /* samples per symbol in 1/48 sample: 8 MS/s / 1.5 Msym/s * 48 */

static int16_t s_h[48 * TAPS + 1];     /* h[48 (j + 1) - f]: tap j = 0..15 (sample i - 7 + j) at
                                          fractional offset f/48 */
static uint16_t s_atan[257];           /* atan(r / 256), r = 0..256 */
static int16_t s_cos[256], s_sin[256]; /* 4096 cos, 4096 sin */
static int16_t s_c16[16],
    s_s16[16];            /* 256 cos, 256 sin of 2 pi k / 16 (1.5 MHz at 8 MS/s: 3 / 16) */
static int32_t s_iq[256]; /* byte -> I * 65536 + Q, codes as 2v + 1 */

void demod_init(void)
{
    const float pi = 3.14159265f, b = 0.5f;
    float hmax = 1 - b + 4 * b / pi;
    for (int i = 0; i <= 48 * TAPS; ++i) {
        float t = (i - 48 * TAPS / 2) / (float)SPS48, h;
        if (fabsf(t) < 1e-6f) h = hmax;
        else if (fabsf(fabsf(4 * b * t) - 1) < 1e-6f)
            h = b / sqrtf(2) * ((1 + 2 / pi) * sinf(pi / 4 / b) + (1 - 2 / pi) * cosf(pi / 4 / b));
        else
            h = (sinf(pi * t * (1 - b)) + 4 * b * t * cosf(pi * t * (1 + b))) /
                (pi * t * (1 - 16 * b * b * t * t));
        s_h[i] = lroundf(h / hmax * 256);
    }
    for (int r = 0; r <= 256; ++r) s_atan[r] = lroundf(atanf(r / 256.0f) / (2 * pi) * 65536);
    for (int k = 0; k < 256; ++k)
        s_cos[k] = lroundf(4096 * cosf(2 * pi * k / 256)),
        s_sin[k] = lroundf(4096 * sinf(2 * pi * k / 256));
    for (int k = 0; k < 16; ++k)
        s_c16[k] = lroundf(256 * cosf(2 * pi * k / 16)),
        s_s16[k] = lroundf(256 * sinf(2 * pi * k / 16));
    for (int v = 0; v < 256; ++v)
        s_iq[v] = (2 * (((v >> 4) ^ 8) - 8) + 1) * 65536 + 2 * (((v & 15) ^ 8) - 8) + 1;
}

/* x, y below 2^24 */
static uint16_t atan16(int32_t x, int32_t y)
{
    uint32_t ax = abs(x), ay = abs(y), a;
    if (ax >= ay) a = ax ? s_atan[(ay << 8) / ax] : 0;
    else a = 16384 - s_atan[(ax << 8) / ay];
    if (x < 0) a = 32768 - a;
    return y < 0 ? -a : a;
}

typedef __typeof__(((demod_t *)0)->g[0]) taps_t; /* TAPS taps */

/* g_j = h_j e^(-j w (j - 7)) for fractional offset f; inc: carrier offset, 2^32 per sample;
 * dci, dcq: DC as the mean 2v+1 code, Q8 */
static void taps(taps_t *g, int f, uint32_t inc, int dci, int dcq)
{
    int32_t sr = 0, si = 0;
    for (int j = 0; j < TAPS; ++j) {
        int h = s_h[48 * (j + 1) - f], p = (uint8_t)(-(inc * (uint32_t)(j - TAPS / 2 + 1)) >> 24);
        g->r[j] = h * s_cos[p] >> 12, g->i[j] = h * s_sin[p] >> 12;
        sr += g->r[j], si += g->i[j];
    }
    g->dr = (dci * sr - dcq * si) >> 8, g->di = (dcq * sr + dci * si) >> 8;
}

/* Filter output at sample i (DC removed), not yet mixed to baseband */
static inline void mfy(const uint8_t *b, int i, const taps_t *g, int32_t *yr, int32_t *yi)
{
    const uint8_t *x = b + i - TAPS / 2 + 1;
    uint32_t ar = 0, ai = 0;
#pragma GCC unroll 16
    for (int j = 0; j < TAPS; ++j) {
        uint32_t w = s_iq[x[j]];
        ar += w * (uint32_t)g->r[j], ai += w * (uint32_t)g->i[j];
    }
    int32_t qr = (int16_t)ar, ir = (int32_t)(ar - qr) >> 16, qi = (int16_t)ai,
            ii = (int32_t)(ai - qi) >> 16;
    *yr = ir - qi - g->dr, *yi = qr + ii - g->di; /* (I + jQ - DC)(gr + j gi) */
}

#define CH 48       /* symbols per chunk: 256 samples, a whole number of 3-symbol phase cycles */
#define KA (5 * CH) /* symbols detected by angle: structure check, carrier offset, q */
/* structure check: |mean e^(j 4 dphase)| over symbols LEAD..2 LEAD at least 0.3. The 4th power
 * multiplies the phase error by 4: clipped bursts (a third of the codes on the rails) that decode
 * without error read 0.3-0.5 */
#define STRUCT_MIN (LEAD * 4096 * 3 / 10)

/* Eight outputs of one tap set, 16 samples apart (symbols k, k+3, ..., k+21), DC removed, into y
 * (re, im; 3 symbols apart): each tap pair is loaded once for all eight. Each sample is loaded one
 * multiply pair ahead of its use: the C5 stalls a cycle when an instruction reads a load's (or a
 * multiply's) result right after it (measured), and load-then-use cost 128 cycles a call. Not
 * inlined and not scheduled before register allocation: GCC otherwise hoists all 32 taps and
 * spills. The tap loop unrolled by 4, not 16: 1.6 KB less IRAM for about 22 cycles a call */
static __attribute__((noinline, optimize("no-schedule-insns"))) void
fir8(const int32_t *x, const taps_t *g, int32_t *y)
{
    uint32_t a0 = 0, b0 = 0, a1 = 0, b1 = 0, a2 = 0, b2 = 0, a3 = 0, b3 = 0;
    uint32_t a4 = 0, b4 = 0, a5 = 0, b5 = 0, a6 = 0, b6 = 0, a7 = 0, b7 = 0;
#pragma GCC unroll 4
    for (int j = 0; j < TAPS; ++j) {
        uint32_t gr = g->r[j], gi = g->i[j], u = x[j], w = x[j + 16];
        a0 += u * gr, b0 += u * gi, u = x[j + 32], a1 += w * gr, b1 += w * gi, w = x[j + 48];
        a2 += u * gr, b2 += u * gi, u = x[j + 64], a3 += w * gr, b3 += w * gi, w = x[j + 80];
        a4 += u * gr, b4 += u * gi, u = x[j + 96], a5 += w * gr, b5 += w * gi, w = x[j + 112];
        a6 += u * gr, b6 += u * gi, a7 += w * gr, b7 += w * gi;
    }
    uint32_t a[8] = {a0, a1, a2, a3, a4, a5, a6, a7}, b[8] = {b0, b1, b2, b3, b4, b5, b6, b7};
    int32_t dr = g->dr, di = g->di;
#pragma GCC unroll 8
    for (int m = 0; m < 8; ++m) {
        uint32_t u = a[m], c = b[m];
        int32_t qr = (int16_t)u, ir = (int32_t)(u - qr) >> 16, qi = (int16_t)c,
                ii = (int32_t)(c - qi) >> 16;
        y[6 * m] = ir - qi - dr, y[6 * m + 1] = qr + ii - di; /* (I + jQ - DC)(gr + j gi) */
    }
}

/* The turn (Q8) from one symbol's output to the next's, 5 or 6 samples on (j = 0, 1): back by the
 * NCO step over them and the carrier offset th */
static void turn(int32_t *rc, int32_t *rs, uint32_t inc, int th)
{
    for (int j = 0; j < 2; ++j) {
        uint8_t ph = (uint16_t)(-((inc * (5u + j)) >> 16) - th) >> 8;
        rc[j] = s_cos[ph] >> 4, rs[j] = s_sin[ph] >> 4;
    }
}

/* Decision-feedback differential detection of y against the reference S = (*sr, *si) of the symbols
 * before it: the dibit of z = y conj(S rot*), rot (Q8) turning back the NCO step and the carrier
 * offset, from the signs of z; then S = y + beta S rot* e^(j (45 + 90 dibit) deg), beta 0.75: the
 * reference sums the previous symbols, turned onto y by the decisions, with weights 0.75^n, so its
 * SNR is 8 dB above one symbol's and z's noise nearly that of y alone (plain differential
 * detection, S = the previous y, doubles it). A wrong decision enters S with its weight and fades
 * by beta per symbol. |y| < 2^10 keeps |S| < 2^12 and z below 2^24. w (unless NULL): z turned back
 * by the decision (z conj(e^(j (45 + 90 dibit) deg)) sqrt 2, over 2^6) added, the residual turn for
 * the carrier offset's refinement */
static inline uint32_t dfdd(int32_t yr, int32_t yi, int32_t *sr, int32_t *si, int32_t rc,
                            int32_t rs, int32_t *w)
{
    int32_t tr = (*sr * rc + *si * rs) >> 8,
            ti = (*si * rc - *sr * rs) >> 8; /* S rot*: S turned by the step */
    int32_t zr = yr * tr + yi * ti, zi = yi * tr - yr * ti, mr = zr >> 31,
            mi = zi >> 31; /* -1: negative */
    /* e^(j (45 + 90 dibit) deg) sqrt 2 = sign(zr) + j sign(zi); beta / sqrt 2 = 136 / 256 = 17 / 32
     * (x 136 >> 8 is x 17 >> 5: one shift less). No branch */
    *sr = yr + ((((tr ^ mr) - mr) - ((ti ^ mi) - mi)) * 17 >> 5);
    *si = yi + ((((tr ^ mi) - mi) + ((ti ^ mr) - mr)) * 17 >> 5);
    if (w)
        w[0] += (((zr ^ mr) - mr) + ((zi ^ mi) - mi)) >> 6,
            w[1] += (((zi ^ mr) - mr) - ((zr ^ mi) - mi)) >> 6;
    return ((uint32_t)zi >> 30 & 2) | (uint32_t)(zr ^ zi) >> 31; /* quadrant 0..3 */
}

void demod_begin(demod_t *d, const uint8_t *b, int start, int32_t f_hz, int dci, int dcq,
                 uint16_t *work)
{
    *d = (demod_t){.b = b,
                   .work = work,
                   .start = start,
                   .dci = dci,
                   .dcq = dcq,
                   .k0 = -1,
                   .inc = (uint32_t)(int32_t)llroundf(f_hz * (4294967296.0f / 8e6f))};
}

int demod_feed(demod_t *d, int len, int end, int final, demod_out_t *o)
{
    static int32_t xw[CH * 16 / 3 + 64],
        yv[2 * CH]; /* chunk samples as words; filter outputs (re, im) */
    const uint8_t *b = d->b;
    uint16_t *work = d->work;
    taps_t *g = d->g; /* not on the stack: task stacks can land in slow LP SRAM */
    uint32_t inc = d->inc, c0 = CYC(), c1;
    if (d->rej) return 0;
    if (d->k0 < 0) {
        /* the window ends at the burst's end, inside the record (the filter reads TAPS / 2 samples
         * ahead) */
        int base = d->start - 16, e = end < len - TAPS / 2 ? end : len - TAPS / 2,
            L = e - base < 256 ? e - base : 256;
        if (!final && (L < 256 || len < base + 256 + TAPS / 2))
            return -1; /* the timing window not in yet */
        if (base < TAPS / 2 || L < 64) return d->rej = 1, ++demod_rej[0], 0;
        /* timing: phase of the 1.5 MHz line of |y|^2, every second sample, over the preamble and
         * sync. At 4 MS/s nothing of |y|^2 (within +-2.25 MHz) folds onto the line. Every fourth
         * sample (2 MS/s) folded the -0.5 MHz part of the preamble's |y|^2 onto it: the estimate
         * then depended on the gate start modulo 4 samples, and a beat of the bar's frame length
         * against that grid rejected or degraded bursts */
        int64_t C = 0, S = 0;
        taps(&g[0], 0, inc, d->dci, d->dcq);
        /* the window's samples as words (zero past the record: only outputs past L read them), then
         * the outputs at every second sample n by fir8, eight 16 apart per call */
        const uint8_t *x = b + base - TAPS / 2 + 1;
        for (int n = 0, nv = len - (base - TAPS / 2 + 1); n < 256 + TAPS; ++n)
            xw[n] = n < nv ? s_iq[x[n]] : 0;
        for (int o = 0; o < 256; o += o % 16 == 14 ? 114 : 2) { /* o = 0, 2, .., 14, 128, .., 142 */
            fir8(xw + o, &g[0], yv);
            for (int m = 0, n = o; m < 8 && n < L; ++m, n += 16) {
                int32_t yr = yv[6 * m], yi = yv[6 * m + 1];
                int32_t p = (uint32_t)((yr >> 2) * (yr >> 2) + (yi >> 2) * (yi >> 2)) >> 4;
                C += (int64_t)p * s_c16[n * 3 & 15], S -= (int64_t)p * s_s16[n * 3 & 15];
            }
        }
        while (llabs(C) >= 1 << 23 || llabs(S) >= 1 << 23) C >>= 1, S >>= 1;
        int t0 = (uint16_t)(65536 - atan16(C, S)) >> 8;
        c1 = CYC(), demod_prof[0] += c1 - c0, c0 = c1;
        /* symbols: the timing phase repeats every 3 symbols (16 samples) */
        for (int k = 0; k < 3; ++k) taps(&g[k], (t0 + k * SPS48) % 48, inc, d->dci, d->dcq);
        /* symbols from LEAD before the timing window: the gate opens up to ~55 us late when a
         * neighbour raised the noise floor; the host finds the sync word */
        d->first = base * 48 + t0 - LEAD * SPS48, d->ip = d->first / 48, d->k0 = 0;
        if (d->first < 48 * TAPS) return d->rej = 1, ++demod_rej[0], 0;
    }
    /* the burst still arriving: last from the lower bound of the end (a chunk inside it is inside
     * the record too, which ends at least TAIL = 64 samples after the end), KA as for any burst
     * long enough to hold that chunk. A burst with symbols after KA to 55 samples (7 us) past the
     * gate's end, the most a cut record holds (the filter reads 8 ahead): the gate closes 1.5-5 us
     * before the burst does, which cut the last segment. Shorter ones (header only) to 16: their
     * carrier offset and q from the burst alone */
    int first = d->first, cap = len - TAPS / 2 - 1;
    int nsym = ((final && cap < end + 16 ? cap : end + 16) * 48 - first) / SPS48,
        ka = final && nsym < KA ? nsym : KA;
    if (nsym > KA) nsym = ((final && cap < end + 55 ? cap : end + 55) * 48 - first) / SPS48;
    uint16_t prev = d->prev;
    int32_t c4 = d->c4, s4 = d->s4, pr = d->pr, pi = d->pi, rc[2] = {d->rc[0], d->rc[1]},
            rs[2] = {d->rs[0], d->rs[1]};
    int th = d->th, ip = d->ip;
    uint64_t e2 = d->e2;
    uint8_t *out = (uint8_t *)work;
    uint32_t v = d->v;
    int ref = d->ref; /* the next symbol computed follows skipped ones: it is only the reference of
                         the one after */
    int32_t w[2] = {0, 0}; /* residual turn over the first body chunk */
    for (; d->k0 < nsym; d->k0 += CH) {
        if (d->k0 >= KA && d->k0 + CH <= d->from) { /* skipped chunk: zero dibits */
            for (int m = d->k0 - 1; m < d->k0 + CH - 1 && m < nsym - 1; ++m)
                if (v <<= 2, (m & 3) == 3) out[m >> 2] = v;
            ref = 1;
            continue;
        }
        /* samples of this chunk as words, from TAPS / 2 - 1 before the first output; zero past the
         * record */
        int k0 = d->k0, i0 = (first + k0 * SPS48) / 48, x0 = i0 - TAPS / 2 + 1,
            nx = CH * 16 / 3 + TAPS + 8;
        if (!final && (k0 + CH > nsym || x0 + nx > len)) break;
        int nv = len - x0 < nx ? len - x0 : nx;
        const uint8_t *p = b + x0;
        int n = 0;
        for (; n + 4 <= nv; n += 4) {
            uint32_t u0 = p[n], u1 = p[n + 1], u2 = p[n + 2], u3 = p[n + 3];
            xw[n] = s_iq[u0], xw[n + 1] = s_iq[u1], xw[n + 2] = s_iq[u2], xw[n + 3] = s_iq[u3];
        }
        for (; n < nx; ++n) xw[n] = n < nv ? s_iq[p[n]] : 0;
        c1 = CYC(), demod_prof[1] += c1 - c0, c0 = c1;
        for (int c = 0; c < 3; ++c) {
            int off = (first + (k0 + c) * SPS48) / 48 - i0;
            for (int m = 0; m < CH / 3; m += 8)
                fir8(xw + off + 16 * m, &g[c], yv + 2 * (c + 3 * m));
        }
        int kn = nsym - k0 < CH ? nsym - k0 : CH;
        c1 = CYC(), demod_prof[2] += c1 - c0, c0 = c1;
        if (k0 < ka) {
            /* first KA symbols: differential angle, for the structure check, the carrier offset
             * (4th power) and the error statistic */
            for (int k = k0, n = 0; n < kn; ++k, ++n) {
                int32_t yr = yv[2 * n], yi = yv[2 * n + 1];
                int i = (first + k * SPS48) / 48;
                pr = yr >> 5, pi = yi >> 5, ip = i;
                uint16_t a = atan16(yr, yi) - (uint16_t)((inc * (uint32_t)i) >> 16), dd = a - prev;
                prev = a;
                if (!k) continue;
                work[k - 1] = dd;
                c4 += s_cos[(uint16_t)(4 * dd) >> 8], s4 += s_sin[(uint16_t)(4 * dd) >> 8];
                if (k == LEAD)
                    c4 = s4 = 0; /* carrier offset and check from the burst only, not the lead-in */
                /* no pi/4-DQPSK at this offset (another channel's burst): |mean d^4| ~ 1 on the
                 * link, ~0 on noise */
                if (k == 2 * LEAD &&
                    (int64_t)c4 * c4 + (int64_t)s4 * s4 < (int64_t)STRUCT_MIN * STRUCT_MIN)
                    return d->rej = 1, ++demod_rej[1], 0;
            }
            if (k0 + kn < ka) {
                c1 = CYC(), demod_prof[3] += c1 - c0, c0 = c1;
                continue;
            }
            th = d->th0 =
                (int16_t)(atan16(c4 >> 2, s4 >> 2) ^ 0x8000) / 4; /* ideal 4 dphase = 180 degrees */
            for (int m = 0; m < ka - 1; ++m) {
                uint16_t u = work[m] - th;
                int e = (u & 16383) - 8192;
                if (m >= LEAD + 8) e2 += e * e;
                v = v << 2 | u >> 14;
                if ((m & 3) == 3)
                    out[m >> 2] = v; /* in place: byte m/4 lies in work[m/8], already read */
            }
            /* the rest: dfdd, the reference turned by the NCO step over the 5 or 6 samples between
             * two outputs and the carrier offset th; no angle, no division. y >> 5: |y| < 2^10 */
            turn(rc, rs, inc, th);
            c1 = CYC(), demod_prof[3] += c1 - c0, c0 = c1;
            continue;
        }
        n = 0;
        if (!ref && k0 != KA) {
            /* the turn of symbol k depends on k mod 3 only (the timing phase repeats every 3
             * symbols, chunks start at a multiple of 3): 3 symbols unrolled keep the three turns in
             * registers, no division and no index per symbol. By 3, not 12 (12 also fixes the dibit
             * byte stores): 1.8 KB less IRAM for about 2 cycles a symbol (detect 68 -> 70 on air);
             * unroll by 12 if IRAM frees up */
            int32_t tc[3], ts[3];
            for (int c = 0; c < 3; ++c) {
                int j = (first + (k0 + c) * SPS48) / 48 - (first + (k0 + c - 1) * SPS48) / 48 - 5;
                tc[c] = rc[j], ts[c] = rs[j];
            }
            for (; n + 3 <= kn; n += 3) {
#pragma GCC unroll 3
                for (int c = 0; c < 3; ++c) {
                    int32_t *y = yv + 2 * (n + c), m = k0 + n + c - 1;
                    v = v << 2 | dfdd(y[0] >> 5, y[1] >> 5, &pr, &pi, tc[c], ts[c], NULL);
                    if ((m & 3) == 3) out[m >> 2] = v;
                }
            }
            if (n) ip = (first + (k0 + n - 1) * SPS48) / 48;
        }
        for (int k = k0 + n; n < kn; ++k, ++n) {
            int32_t yr = yv[2 * n] >> 5, yi = yv[2 * n + 1] >> 5, m = k - 1;
            int i = (first + k * SPS48) / 48, j = i - ip - 5;
            ip = i;
            if (ref) { /* no previous symbol: dibit 0 */
                pr = yr, pi = yi, ref = 0;
                if (v <<= 2, (m & 3) == 3) out[m >> 2] = v;
                continue;
            }
            uint32_t q = dfdd(yr, yi, &pr, &pi, rc[j], rs[j], k0 == KA ? w : NULL);
            v = v << 2 | q;
            if ((m & 3) == 3) out[m >> 2] = v;
        }
        /* the carrier offset refined once from the first body chunk's decisions: the preamble's
         * estimate is off by about 1 kHz (2.5-20 kHz on noisy or clipped carriers), and the
         * decision feedback's reference, summed over the symbols with weights 0.75^n, turns its
         * decisions by 4 times that error. The residual turn of z is 4 times the error per symbol.
         * It also takes up the turn table's floor (half a step, 2.9 kHz), so the reported offset
         * stays the preamble's (th0) */
        if (k0 == KA && (w[0] || w[1])) {
            while (abs(w[0]) >= 1 << 23 || abs(w[1]) >= 1 << 23) w[0] >>= 1, w[1] >>= 1;
            th += (int16_t)atan16(w[0], w[1]) / 4, turn(rc, rs, inc, th);
        }
        c1 = CYC(), demod_prof[4] += c1 - c0, c0 = c1;
    }
    d->prev = prev, d->c4 = c4, d->s4 = s4, d->pr = pr, d->pi = pi, d->th = th, d->ip = ip,
    d->e2 = e2, d->v = v;
    d->ref = ref;
    d->rc[0] = rc[0], d->rc[1] = rc[1], d->rs[0] = rs[0], d->rs[1] = rs[1]; /* demod_span's too */
    if (!final) return -1;
    int n = nsym - 1;
    if (n & 3) out[n >> 2] = v << (8 - 2 * (n & 3));
    demod_prof[5] += n, ++demod_prof[6];
    o->n = n;
    o->pos48 = first;
    o->cfo_hz = (int64_t)d->th0 * 1500000 /
                65536; /* the preamble's: the refined th also takes up the table's floor */
    o->q = ka - 1 > LEAD + 24 ? lroundf(sqrtf((float)e2 / (ka - 1 - LEAD - 8)) * (1440.0f / 65536))
                              : 255;
    return n;
}

int demod_span(demod_t *d, int len, int a, int b)
{
    uint8_t *out = (uint8_t *)d->work;
    int32_t pr = 0, pi = 0;
    int ip = 0;
    for (int k = a; k <= b; ++k) {
        int32_t yr, yi, i = (d->first + k * SPS48) / 48;
        if (i + TAPS / 2 >= len) return k - 1 > a ? k - 1 : a;
        mfy(d->b, i, &d->g[k % 3], &yr,
            &yi); /* the chunk's output for symbol k: same samples and tap set */
        yr >>= 5, yi >>= 5;
        if (k > a) { /* as the chunk loop's detection, the reference starting afresh at symbol a */
            int j = i - ip - 5, m = k - 1, sh = 6 - 2 * (m & 3);
            out[m >> 2] =
                (out[m >> 2] & ~(3 << sh)) | dfdd(yr, yi, &pr, &pi, d->rc[j], d->rs[j], NULL) << sh;
        }
        if (k == a || k < KA)
            pr = yr, pi = yi; /* the start; in the first KA symbols plain differential, as the main
                               * pass's angle detection */
        ip = i;
    }
    return b;
}

void demod_head(demod_t *h, const demod_t *d, int32_t f_hz, uint16_t *work)
{
    *h = *d, h->work = work, h->inc = (uint32_t)(int32_t)llroundf(f_hz * (4294967296.0f / 8e6f));
    for (int k = 0; k < 3; ++k) taps(&h->g[k], (d->first + k * SPS48) % 48, h->inc, d->dci, d->dcq);
    turn(h->rc, h->rs, h->inc,
         d->th); /* as demod_feed's (th as refined), with the other carrier's NCO step */
}

int demod_carrier(const uint8_t *b, int len, int start, int end, int from, int32_t f_hz, int dci,
                  int dcq, uint16_t *work, demod_out_t *o)
{
    static demod_t d;
    demod_begin(&d, b, start, f_hz, dci, dcq, work);
    d.from = from;
    return demod_feed(&d, len, end, 1, o);
}
