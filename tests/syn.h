// SPDX-License-Identifier: GPL-3.0-only
/* Synthetic symbol records (records.h's OQSY, both carriers of each burst, lower first) for
 * replay_test.c and sym_test.c, built by the test encoder (enc.h) from known samples, a fixed seed:
 *   syn_build(0): the tone part, SYN_TONE bursts hopping 5801/5809 MHz: L0 (1 kHz) and L1 (100 Hz)
 * at a shift s = 1..8 that changes every frame, refinement layers 0 and 1 as the shift calls for,
 * layers 2 and 3 of the frame two bursts earlier, the 0x70 extra and the padding copy (ID 0x20) on
 * every fourth burst; a few faults: segments with 1 or 2 symbol errors (BCH-corrected), a segment
 * lost, a lower record cut after 4 segments, a burst whose records start 14 symbols into the
 * preamble, header check fields with 1, 2 and 4 wrong bits, one with 6 (a constant header bit among
 * them) syn_build(1): the quiet part, SYN_QUIET bursts: all four streams as quiet blocks (IDs 0x6x,
 * s = -4..-6), the 0x70 extra and the padding copy (ID 0x60, field + 4) on every other burst, one
 * header check field with 1 bit wrong syn_ref: the input samples of reference frames of the tone
 * part's L1 (out 1): exact with layers 0 and 1 at s <= 4, and at s >= 5 with layers 2 and 3.
 * syn_hdr: per burst the record pair, the header checks as received (CRC-24, BCH: 1 1 or 0 0), N
 * and the bits wrong (0, 1, 2, 4; -1: beyond the decode), lines as sym_test reads them. */
#pragma once
#include "enc.h"
#include "../firmware/main/records.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#define SYN_TONE 130
#define SYN_QUIET 110
#define SYN_LEAD 96 /* symbols before the preamble, as demod.c emits them */
#define SYN_US 4520 /* frame period */
#define SYN_REFS 32

typedef struct {
    uint32_t seq;
    int out, s;
    int x[192];
} syn_ref_t;

typedef struct {
    int on, s, quiet, nlay;
    int x[192];
    int8_t m[192];
    uint8_t f[4][192]; /* layer 0-3 fields */
} syn_st_t;

static uint8_t *syn_buf[2];
static long syn_len[2];
static syn_ref_t syn_ref[SYN_REFS];
static int syn_nref;
static char syn_hdr[16384];
static uint32_t syn_rng = 0x9E3779B9u, syn_seq = 4000;

static uint32_t syn_rnd(void)
{ return syn_rng ^= syn_rng << 13, syn_rng ^= syn_rng >> 17, syn_rng ^= syn_rng << 5; }
static int syn_efield(int s) { return (12 - s) & 15; } /* s = 12 - v, v from 16 a quiet ID */

static uint32_t syn_crc32(const uint8_t *p, int n) /* zlib's, as esp_rom_crc32_le(0, ...) */
{
    uint32_t c = ~0u;
    while (n--) {
        c ^= *p++;
        for (int k = 0; k < 8; ++k) c = c >> 1 ^ (0xEDB88320u & -(c & 1));
    }
    return ~c;
}

/* mantissas and layer fields of samples x at shift s >= 1 (the bar floors; the odd-shift bit at s =
 * 1, 3: the previous sample's sign at 4i+1, 4i+3) */
static void syn_cut(syn_st_t *t, int s)
{
    t->on = 1, t->s = s, t->quiet = 0, t->nlay = (s >= 1) + (s >= 3);
    for (int i = 0; i < 192; ++i) {
        int m = (int)floor(ldexp(t->x[i], -s)), rem = t->x[i] - m * (1 << s),
            F = s <= 8 ? rem << (8 - s) : rem >> (s - 8);
        t->m[i] = m;
        for (int k = 0; k < 4; ++k) t->f[k][i] = F >> (6 - 2 * k) & 3;
    }
    for (int i = 1; i < 192; i += 2) {
        if (s == 1) t->f[0][i] |= t->x[i - 1] < 0;
        if (s == 3) t->f[1][i] |= t->x[i - 1] < 0;
    }
}

static void syn_add(enc_seg_t *row, int *n, const uint8_t *body, unsigned id, unsigned e)
{ memcpy(row[*n].body, body, 48), row[*n].id = id, row[*n].e = e & 15, ++*n; }

static void syn_fields(uint8_t *body, const uint8_t *f)
{
    for (int i = 0; i < 48; ++i)
        body[i] = f[4 * i + 1] << 6 | f[4 * i] << 4 | f[4 * i + 3] << 2 | f[4 * i + 2];
}

/* symbol k of a carrier XORed with x (1: the second Gray bit, 3: the first) */
static void syn_flip(uint8_t *sym, int k, int x) { sym[k >> 2] ^= x << (6 - 2 * (k & 3)); }

static void syn_rec(uint8_t **w, uint64_t t, int car, unsigned mhz, uint8_t *sym, int n)
{
    if (n & 3) sym[n >> 2] &= (uint8_t)(0xff << (8 - 2 * (n & 3)));
    sym_hdr_t h = {SYM_MAGIC, syn_seq++, t, n, car, 20, 0, mhz, syn_crc32(sym, (n + 3) / 4)};
    memcpy(*w, &h, sizeof(h)), memcpy(*w + sizeof(h), sym, (n + 3) / 4),
        *w += sizeof(h) + (n + 3) / 4;
}

/* part q: 0 tone, 1 quiet (the file comment) */
static void syn_build(int q)
{
    static const unsigned SID[4] = {0x00, 0x10, 0x08, 0x18}; /* PCM_L0, PCM_L1, PCM_U0, PCM_U1 */
    static const int ORDER[4] = {0, 2, 1, 3}, PHASE[4] = {0, 2, 1, 3}; /* row order: L0 U0 L1 U1 */
    static syn_st_t st[3][4]; /* this frame, one and two back */
    static uint8_t p[2][ENC_BYTES], sym[2][ENC_SYM(SYN_LEAD, ENC_BYTES) / 4 + 2];
    enc_seg_t row[2 * ENC_MAXSEG];
    uint8_t body[48];
    int nf = q ? SYN_QUIET : SYN_TONE;
    uint8_t *w = syn_buf[q] = malloc(nf * 2 * (28 + sizeof(sym[0])));
    char *hl = syn_hdr + strlen(syn_hdr);
    memset(st, 0, sizeof(st));
    for (int f = 0; f < nf; ++f) {
        memmove(st[1], st[0], 2 * sizeof(st[0]));
        memset(st[0], 0, sizeof(st[0]));
        if (!q) {
            int s = 1 + f % 8;
            double a = (70 + syn_rnd() % 50) * (1 << s), fs = 192e6 / SYN_US;
            for (int i = 0; i < 192; ++i) {
                double t = (192.0 * f + i) / fs;
                st[0][0].x[i] = (int)floor(0.8 * a * sin(2 * M_PI * 1000 * t) + 0.5);
                st[0][1].x[i] = (int)floor(a * sin(2 * M_PI * 100 * t) + 0.5);
            }
            syn_cut(&st[0][0], s), syn_cut(&st[0][1], s);
            if (f % 5 == 2 &&
                syn_nref < SYN_REFS) { /* L1 goes on the upper carrier: the burst's second record */
                syn_ref[syn_nref] = (syn_ref_t){syn_seq + 1, 1, s};
                memcpy(syn_ref[syn_nref++].x, st[0][1].x, sizeof(st[0][1].x));
            }
        } else
            for (int j = 0; j < 4; ++j) {
                syn_st_t *t = &st[0][j];
                t->on = 1, t->quiet = 1, t->s = -4 - (int)(syn_rnd() % 3);
                for (int i = 0; i < 192; ++i) t->m[i] = (int)(syn_rnd() % 49) - 24;
            }
        int n = 0;
        for (int g = 0; g < 4; ++g)
            for (int j = 0; j < 4; ++j) {
                const syn_st_t *t = &st[0][ORDER[j]];
                if (!t->on) continue;
                for (int i = 0; i < 48; ++i) body[i] = t->m[4 * i + PHASE[g]];
                syn_add(row, &n, body, SID[ORDER[j]] | g | (t->quiet ? 0x60 : 0), syn_efield(t->s));
            }
        for (int k = 0; k < 4;
             ++k) /* layers 0 and 1 of this frame, 2 and 3 of the frame two bursts back */
            for (int j = 0; j < 4; ++j) {
                const syn_st_t *t = &st[k < 2 ? 0 : 2][ORDER[j]];
                if (!t->on || (k < 2 ? k >= t->nlay : t->s < 1 + 2 * k)) continue;
                int x = syn_efield(t->s) + 8 + 2 * k;
                syn_fields(body, t->f[k]);
                syn_add(row, &n, body, 0x04 | SID[ORDER[j]] | k | (x >= 16 ? 0x60 : 0), x);
            }
        int extra = q ? f & 1 : f % 4 == 1;
        if (extra) memset(body, 0, 48), syn_add(row, &n, body, 0x70, 15);
        enc_seg_t pad = {.id = 0x20};
        const syn_st_t *l0 = &st[1][0];
        for (int i = 0; i < 48; ++i) pad.body[i] = l0->m[4 * i];
        pad.e = syn_efield(l0->s);
        if (l0->quiet) pad.id = 0x60, pad.e += 4;
        uint8_t hdr[2][9] = {
            {0x00, 0x02, 0x03, 0xd9, 0xb4},
            {0x80, 0x40, 0x03, 0xc0, 0x30}}; /* the constant header
                                              * bits, the lower one's group bits 01 */
        int N = (n + (n & 1)) / 2, nb[2] = {0, 0}, ns[2];
        enc_hdr(hdr, N);
        enc_deal(row, n, f && n & 1 ? &pad : NULL, hdr, p, nb);
        for (int c = 0; c < 2; ++c)
            ns[c] = enc_carrier(sym[c], !q && f == 90 ? -14 : SYN_LEAD, p[c], nb[c]);
        int h0 = SYN_LEAD + 53, s0 = h0 + 36, wrong = 0; /* header, segment 0 */
        if (!q && f == 10) syn_flip(sym[1], s0 + 3 * 228 + 50, 1);
        if (!q && f == 20)
            syn_flip(sym[0], s0 + 2 * 228 + 7, 3), syn_flip(sym[0], s0 + 2 * 228 + 150, 1);
        if (!q && f == 30)
            for (int k = 0; k < 40; ++k) syn_flip(sym[1], s0 + 228 + 5 * k, 1);
        if (!q && f == 40) ns[0] = s0 + 4 * 228;
        for (int b = 0; b < (!q && f == 50   ? 1
                             : !q && f == 60 ? 2
                             : !q && f == 70 ? 4
                             : !q && f == 80 ? 5
                                             : q && f == 33);
             ++b, ++wrong)
            syn_flip(sym[b & 1], h0 + 21 + 3 * b,
                     b & 1 ? 1 : 3); /* header bits 42 + 6b, 43 + 6b: the check field */
        if (!q && f == 80) syn_flip(sym[0], h0 + 3, 3), wrong = -1; /* bit 6: a constant one */
        uint64_t t = 1000000 + (uint64_t)(q * (SYN_TONE + 10) + f) * SYN_US;
        hl += sprintf(hl, "%u %u %d %d %d %d\n", syn_seq, syn_seq + 1, !wrong, !wrong, N, wrong);
        for (int c = 0; c < 2; ++c) syn_rec(&w, t, c, f & 1 ? 5809 : 5801, sym[c], ns[c]);
    }
    syn_len[q] = w - syn_buf[q];
}
