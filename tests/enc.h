// SPDX-License-Identifier: GPL-3.0-only
/* Burst encoder (a test instrument; no RF path): the sender's framing, for the host tests,
 * written independently of the decoder
 * (pcm.c's table-driven decode) from the link's measured format; sym_test.c checks that it
 * reproduces every burst of a symbol record file (a run.bin), symbol for symbol. The property and
 * robustness cases (pcm_test.c), the synthetic streams (syn.h, gate_test.c, demod_bench.c) and
 * acq_test.c's listings build their bursts with it. enc_seg:     body, ID and exponent field -> the
 * 57 plain bytes with CRC-24 and BCH enc_carrier: header and segments -> symbols (demod.c's
 * packing): filler, preamble, sync, then whitened Gray dibits enc_deal:    a burst's row of
 * segments -> the two carriers (entry i on carrier i & 1, the padding copy last on the upper one
 * when the count is odd) enc_hdr:     both carriers' headers -> the segment count N and the header
 * checks in bits 38-71 and the sample rule the decode follows (enc_base, enc_layered, enc_third,
 * enc_fill), in floating point */
#pragma once
#include <math.h>
#include <stdint.h>
#include <string.h>

#define ENC_SEG 57
#define ENC_MAXSEG 16
#define ENC_BYTES (9 + ENC_SEG * ENC_MAXSEG) /* plain bytes of a carrier at most */
#define ENC_STATE "21300"                    /* symbols 48-52 (the frame state) on both carriers */
#define ENC_SYM(lead, nb) ((lead) + 53 + 4 * (nb)) /* symbols of a carrier of nb plain bytes */

typedef struct {
    uint8_t body[48], id, e; /* e: the 4-bit exponent field */
} enc_seg_t;

static inline int enc_bit(const uint8_t *s, int i) { return s[i >> 3] >> (7 - (i & 7)) & 1; }
static inline void enc_put(uint8_t *s, int i, int b)
{ s[i >> 3] = (s[i >> 3] & ~(0x80 >> (i & 7))) | b << (7 - (i & 7)); }

/* M(x) x^d mod g, M from bits 0..n-1 of s (bit 0 the highest power), g of degree d */
static inline uint64_t enc_rem(const uint8_t *s, int n, uint64_t g, int d)
{
    uint64_t r = 0;
    for (int i = 0; i < n + d; ++i)
        if ((r = r << 1 | (i < n && enc_bit(s, i))) >> d & 1) r ^= g;
    return r;
}

/* the segment's 57 plain bytes: bits 396-419 make bits 0-419 a multiple of the CRC-24 generator,
 * bits 420-455 make bits 0-455 a multiple of the BCH generator */
static inline void enc_seg(uint8_t *o, const enc_seg_t *g)
{
    memcpy(o, g->body, 48), memset(o + 48, 0, 9), o[48] = g->id, o[49] = g->e << 4;
    uint64_t c = enc_rem(o, 396, 0x15D6DCBull, 24);
    for (int i = 0; i < 24; ++i) enc_put(o, 396 + i, c >> (23 - i) & 1);
    c = enc_rem(o, 420, 0x1CC2B989A1ull, 36);
    for (int i = 0; i < 36; ++i) enc_put(o, 420 + i, c >> (35 - i) & 1);
}

static inline void enc_sym(uint8_t *sym, int k, int x)
{ sym[k >> 2] = (sym[k >> 2] & ~(3 << (6 - 2 * (k & 3)))) | x << (6 - 2 * (k & 3)); }

/* nb plain bytes p (header, then segments) -> lead filler symbols (1, never the sync word), the
 * preamble (0 2 ...), the sync word (0 1 2 3 x 5 at burst symbol 28), five frame-cycle symbols and
 * the data from symbol 53: each dibit XORed with the whitening (LFSR from 0xC2B930D5, x^32 + x^31 +
 * x^30 + x^10 + 1, three steps a symbol, the second output on the first bit, the first on the
 * second), then Gray coded (bits 00 01 11 10 -> symbol 0 1 2 3). Returns the symbol count; sym
 * holds (count + 3) / 4 + 1 bytes (the last one zero, as the decoder reads one byte ahead) */
static inline int enc_carrier(uint8_t *sym, int lead, const uint8_t *p, int nb)
{
    int n = ENC_SYM(lead, nb);
    uint32_t v = 0xC2B930D5u;
    memset(sym, 0, (n + 3) / 4 + 1);
    for (int k = 0; k < n; ++k) {
        int b = k - lead, x;
        if (b < 0) x = 1;
        else if (b < 28) x = b & 1 ? 2 : 0;
        else if (b < 48) x = b & 3;
        else if (b < 53) x = ENC_STATE[b - 48] - '0';
        else {
            int t = b - 53, w[3];
            for (int j = 0; j < 3; ++j)
                w[j] = v >> 31, v = v << 1 | ((v ^ v >> 1 ^ v >> 21 ^ v >> 31) & 1);
            x = (p[t >> 2] >> (6 - 2 * (t & 3)) & 3) ^ (w[1] << 1 | w[0]);
            x ^= x >> 1;
        }
        enc_sym(sym, k, x);
    }
    return n;
}

/* Both carriers' headers (lower first) of a burst of n segments per carrier. The header word, bits
 * 0-41 of both carriers in code order (nibble k: upper bits 2k and 2k+1, then lower bits 2k and
 * 2k+1), is flags 0-7, status 8-10, type ff 11-12, fixed 1212 13-16, sender 17, receiver 18 (its
 * low two bits the group bits, lower bits 36-37) and the length byte 2n 19-20, whose low six bits
 * this writes; the rest, upper bits 38-39 (the length's top, 0 from the bar) included, is the
 * caller's. Then bits 42-71 of both the checks: the code word is symbols 48-52
 * (ENC_STATE, as enc_carrier sends them) and the 36 header symbols as Gray bits, the plain ones for
 * the header, the upper carrier's symbol before the lower one's, with the first 12 bits XORed with
 * 0xfaf (the whitening of symbols 48-50); bits 104-127 make bits 0-127 a multiple of the CRC-24
 * generator, bits 128-163 make all 164 a multiple of the BCH generator */
static inline void enc_hdr(uint8_t hdr[2][9], int n)
{
    static const int G[4] = {0, 1, 3, 2}; /* symbol -> Gray bits */
    uint8_t w[21] = {0};
    for (int i = 2; i < 8; ++i) /* length byte bit 7 - i: nibble 19 + i / 4, upper first */
        enc_put(hdr[!(i & 2)], 38 + 2 * (i >> 2) + (i & 1), 2 * n >> (7 - i) & 1);
    for (int k = 0; k < 5; ++k)
        for (int c = 0; c < 2; ++c)
            for (int i = 0; i < 2; ++i)
                enc_put(w, 4 * k + 2 * c + i, G[ENC_STATE[k] - '0'] >> (1 - i) & 1);
    for (int j = 0; j < 21; ++j) /* header symbols 0-20: bits 0-41 */
        for (int c = 0; c < 2; ++c)
            for (int i = 0; i < 2; ++i)
                enc_put(w, 20 + 4 * j + 2 * c + i, enc_bit(hdr[1 - c], 2 * j + i));
    for (int i = 0; i < 12; ++i) enc_put(w, i, enc_bit(w, i) ^ (0xfaf >> (11 - i) & 1));
    uint64_t r = enc_rem(w, 104, 0x15D6DCBull, 24);
    for (int i = 0; i < 24; ++i) enc_put(w, 104 + i, r >> (23 - i) & 1);
    r = enc_rem(w, 128, 0x1CC2B989A1ull, 36);
    for (int i = 0; i < 36; ++i) enc_put(w, 128 + i, r >> (35 - i) & 1);
    for (int b = 104; b < 164; ++b) /* code word bit b: symbol (b - 20) / 4, upper first */
        enc_put(hdr[1 - ((b - 20) >> 1 & 1)], 2 * ((b - 20) >> 2) + (b & 1), enc_bit(w, b));
}

/* A burst's row dealt to the carriers: entry i on carrier i & 1, then the
 * padding copy pad (NULL: none) last on the upper carrier when the count is odd. hdr: each
 * carrier's header. Plain bytes into p[c] (ENC_BYTES each), their count into nb[c]; returns 0 when
 * a carrier would pass 16 segments */
static inline int enc_deal(const enc_seg_t *row, int n, const enc_seg_t *pad,
                           const uint8_t hdr[2][9], uint8_t p[2][ENC_BYTES], int nb[2])
{
    int m[2] = {0, 0};
    for (int c = 0; c < 2; ++c) memcpy(p[c], hdr[c], 9);
    for (int i = 0; i < n + (n & 1 && pad); ++i) {
        int c = i & 1;
        if (m[c] == ENC_MAXSEG) return 0;
        enc_seg(p[c] + 9 + ENC_SEG * m[c]++, i < n ? &row[i] : pad);
    }
    for (int c = 0; c < 2; ++c) nb[c] = 9 + ENC_SEG * m[c];
    return 1;
}

/* a sample to 16 bits: at s = 9 (exponent field 3) the bar's samples pass full scale */
static inline int enc_clip(int x) { return x > 32767 ? 32767 : x < -32768 ? -32768 : x; }

/* the base alone at shift s (docs/PROTOCOL.md's sign, positive loud): m 2^s, half a step added at s
 * > 0, rounded half to even at s < 0 (numpy's rule), clipped */
static inline int enc_base(int s, int m)
{ return enc_clip(s > 0 ? m * (1 << s) + (1 << (s - 1)) : (int)nearbyint(ldexp(m, s))); }

/* with k of layers 0 and 1 (fields f0, f1): (16 m + 4 f0 + f1) 2^(s - 4) floored, plus half of the
 * unit still cut (2^(s - 2k)) when that is 2 LSB or more, clipped */
static inline int enc_layered(int s, int m, int f0, int f1, int k)
{
    if (!k) return enc_base(s, m);
    int u = s - 2 * k;
    return enc_clip((int)floor(ldexp(16.0 * m + 4 * f0 + (k > 1 ? f1 : 0), s - 4)) +
                    (u > 0 ? 1 << (u - 1) : 0));
}

/* a half frame's missing samples: x / 3 to the nearest (never a tie) */
static inline int enc_third(int x) { return (int)lround(x / 3.0); }

/* one phase group missing (samples 4i + o, o = 2 or 3) from a frame whose others are in w: the
 * cubic through the two samples on each side, at the frame's end the quadratic through the three
 * present ones (o = 2) or the line through the two before (o = 3); x / 6 ties away from zero,
 * clipped */
static inline void enc_fill(int *w, int o)
{
    for (int p = o; p < 192; p += 4)
        w[p] =
            enc_clip(p < 190 ? (int)lround((4.0 * (w[p - 1] + w[p + 1]) - w[p - 2] - w[p + 2]) / 6)
                     : p == 190 ? (int)lround((3.0 * w[p - 1] + w[p + 1] - w[p - 2]) / 3)
                                : 2 * w[p - 1] - w[p - 2]);
}

/* a layer field: 2 bits of sample i (byte i / 4 holds samples 4n+1, 4n+0, 4n+3, 4n+2, most
 * significant first) */
static inline int enc_field(const uint8_t *l, int i)
{ return l[i >> 2] >> (6 - 2 * ((i & 3) ^ 1)) & 3; }
