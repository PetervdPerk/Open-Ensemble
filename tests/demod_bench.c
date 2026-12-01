// SPDX-License-Identifier: GPL-3.0-only
/* Every symbol demod.c gives on BURSTS synthetic audio bursts (enc.h, modulated by mod.h from a
 * fixed seed: both carriers, 12-14 random segments each, a carrier offset of up to 5 kHz, a dither
 * of up to 1 LSB), against a pinned hash: the whole burst (demod_carrier), the burst fed as it
 * arrives (demod_feed in pieces), a skip (from), the other carrier's head (demod_head, demod_span)
 * and a late span. An optimisation of the demodulator must keep the hash. With a repeat count it
 * also times the whole-burst pass, host ns per symbol: a relative indicator only, the cycles on the
 * C5 come from `# PROF`. After an intended change of the output, set HASH to the printed one. Unity
 * (ESP-IDF's copy); by hand, in tests/: U=${IDF_PATH:-$HOME/esp/esp-idf}/components/unity/unity/src
 *   cc -O2 -Wall -I$U -o /tmp/demod_bench demod_bench.c $U/unity.c -lm && /tmp/demod_bench [reps]
 */
#define DEMOD_HOST
#ifndef DEMOD_C
#define DEMOD_C "../firmware/main/demod.c"
#endif
#include DEMOD_C
#include "enc.h"
#include "mod.h"
#include <stdio.h>
#include <string.h>
#include <time.h>
#include "unity.h"

#define HASH 0x2fcb1d20u /* FNV-1a of all outputs */
#define BURSTS 300
#define CEN 380000 /* mod.h's carriers: -620 kHz and 2 MHz above */
enum { GATE = 800, T0 = GATE - DEMOD_LEAD * 16 / 3, MAXLEN = 20000 };

static uint32_t fnv(uint32_t h, const void *p, size_t n)
{
    for (size_t i = 0; i < n; ++i) h = (h ^ ((const uint8_t *)p)[i]) * 16777619u;
    return h;
}

static uint32_t out(uint32_t h, int n, const demod_out_t *o, const uint16_t *w)
{
    h = fnv(h, &n, sizeof(n));
    if (n > 0) h = fnv(fnv(h, o, sizeof(*o)), w, (n + 3) / 4);
    return h;
}

static int s_reps;
static uint8_t s_burst[BURSTS][MAXLEN];
static int s_len[BURSTS], s_off[BURSTS];

static double dither(void) { return lrand48() % 2001 / 1000.0 - 1; }

/* burst k: both carriers' headers (enc_hdr), 12-14 segments of random bodies, IDs and exponent
 * fields, random lead-in symbols, the gate GATE samples before the burst and after its end */
static void make(int k)
{
    static uint8_t p[2][ENC_BYTES], sym[2][ENC_SYM(DEMOD_LEAD, ENC_BYTES) / 4 + 2];
    uint8_t h[2][9];
    int n[2], ns = 12 + lrand48() % 3;
    for (int c = 0; c < 2; ++c) {
        for (int i = 0; i < 9; ++i) h[c][i] = lrand48();
        for (int i = 0; i < ns; ++i) {
            enc_seg_t g = {.id = lrand48(), .e = lrand48() & 15};
            for (int j = 0; j < 48; ++j) g.body[j] = lrand48();
            enc_seg(p[c] + 9 + ENC_SEG * i, &g);
        }
    }
    enc_hdr(h, ns);
    for (int c = 0; c < 2; ++c) {
        memcpy(p[c], h[c], 9);
        n[c] = enc_carrier(sym[c], DEMOD_LEAD, p[c], 9 + ENC_SEG * ns);
        for (int j = 0; j < DEMOD_LEAD; ++j) enc_sym(sym[c], j, lrand48() & 3);
    }
    s_len[k] = GATE + (n[0] - DEMOD_LEAD) * 16 / 3 + GATE, s_off[k] = lrand48() % 10001 - 5000;
    TEST_ASSERT_LESS_OR_EQUAL_INT(MAXLEN, s_len[k]);
    mod_iq((const uint8_t *const[2]){sym[0], sym[1]}, n, T0, 3.5, dither, s_burst[k], s_len[k]);
}

void setUp(void) {}
void tearDown(void) {}

static void test_bench(void)
{
    static uint16_t w[MAXLEN * 3 / 16 + 16], hw[MAXLEN * 3 / 16 + 16];
    static demod_t d, hd;
    int reps = s_reps;
    demod_init();
    srand48(1);
    for (int k = 0; k < BURSTS; ++k) make(k);
    uint32_t h = 2166136261u;
    long syms = 0;
    for (int k = 0; k < BURSTS; ++k) {
        uint8_t *p = s_burst[k];
        int len = s_len[k], end = len - GATE;
        for (int c = 0; c < 2; ++c) {
            int32_t fc = CEN + s_off[k] + (c ? 1000000 : -1000000);
            demod_out_t o;
            int m = demod_carrier(p, len, GATE, end, 0, fc, 0, 0, w, &o);
            h = out(h, m, &o, w), syms += m > 0 ? m : 0;
            m = demod_carrier(p, len, GATE, end, 2000, fc, 0, 0, w, &o);
            h = out(h, m, &o, w);
            demod_begin(&d, p, GATE, fc, 0, 0, w);
            m = -1;
            for (int a = 0; m < 0 && a < len;) {
                a = a + 1 + (int)(lrand48() % 2048) < len ? a + 1 + (int)(lrand48() % 2048) : len;
                int e = a - (int)(lrand48() % 400);
                m = demod_feed(&d, a, e < end ? e : end, 0, &o);
            }
            if (m < 0) m = demod_feed(&d, len, end, 1, &o);
            h = out(h, m, &o, w);
            if (m <= 0) continue;
            /* the other carrier over the frame state and the header (3 symbols of filter delay) */
            demod_head(&hd, &d, fc + (c ? -2000000 : 2000000), hw);
            int r = demod_span(&hd, len, DEMOD_LEAD + 51, DEMOD_LEAD + 92);
            h = fnv(fnv(h, &r, sizeof(r)), hw, (DEMOD_LEAD + 92 + 3) / 4);
            r = demod_span(&d, len, m - 700, m);
            h = fnv(fnv(h, &r, sizeof(r)), w, (m + 3) / 4);
        }
    }
    printf("hash %08x, %ld symbols\n", h, syms);
    TEST_ASSERT_EQUAL_HEX32(HASH, h);
    if (reps) {
        struct timespec t0, t1;
        double best = 1e30;
        for (int r = 0; r < reps; ++r) {
            clock_gettime(CLOCK_MONOTONIC, &t0);
            for (int k = 0; k < BURSTS; ++k) {
                demod_out_t o;
                for (int c = 0; c < 2; ++c)
                    demod_carrier(s_burst[k], s_len[k], GATE, s_len[k] - GATE, 0,
                                  CEN + s_off[k] + (c ? 1000000 : -1000000), 0, 0, w, &o);
            }
            clock_gettime(CLOCK_MONOTONIC, &t1);
            double ns = ((t1.tv_sec - t0.tv_sec) * 1e9 + (t1.tv_nsec - t0.tv_nsec)) / syms;
            best = ns < best ? ns : best;
        }
        printf("demod_carrier, whole burst: %.2f ns per symbol (best of %d)\n", best, reps);
    }
}

int main(int argc, char **argv)
{
    s_reps = argc > 1 ? atoi(argv[1]) : 0;
    UNITY_BEGIN();
    RUN_TEST(test_bench);
    return UNITY_END();
}
