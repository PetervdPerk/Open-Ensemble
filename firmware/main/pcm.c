// SPDX-License-Identifier: GPL-3.0-only
/* On-chip audio decode of one carrier's symbols (docs/PROTOCOL.md).
 *
 * From symbol 53 (25 after the sync word) the Gray-decoded dibits are XORed with the whitening
 * sequence (LFSR 0xC2B930D5, x^32 + x^31 + x^30 + x^10 + 1, three steps per symbol), precomputed at
 * 2 bits per symbol in the demodulator's packing, so one byte covers four symbols and Gray decoding
 * of a whole byte is x ^ (x >> 1 & 0x55). The plain stream is byte aligned: header 9 bytes, then
 * segments of 57 bytes (48 body, ID, exponent and 24-bit check, 36-bit check).
 *
 * Checks: both are table-driven divisions, a nibble per step (16-entry tables), of M(x) x^d, which
 * is zero exactly when M(x) is a multiple of G (G(0) = 1). The 36-bit register is kept as 32 high
 * bits and a 4-bit low part. A whole segment failing either check gets the BCH decode (t = 4,
 * GF(2^9) with x^9 + x^4 + 1, roots alpha^1..8): syndromes from the 36-bit remainder,
 * Berlekamp-Massey, Chien search over the 456 kept positions, then both checks again. The burst
 * header has the same two checks over both carriers together (hdr_check).
 *
 * The four streams are assembled by segment ID from the segments that pass (the first of an ID
 * wins), a quiet-block ID (bits 5 and 6 set) counting as its stream's plain ID; segment g holds
 * samples 4i + (0, 2, 1, 3)[g]. Two streams are decoded: pcm_stream (the feed, L0 by default) into
 * pcm[0], L1 into pcm[1]. Block floating point (docs/PROTOCOL.md's sign, positive for loud blocks):
 * x = m 2^s, s = 12 - v from segment g = 0's exponent field v (bits 5 and 6 adding 16: pcm_s; s =
 * 10 reaches 4 times 16-bit full scale), decoded at s - PCM_HEADROOM (12 dB down, so the loudest
 * blocks fit; clipped beyond), plus half a step where that shift is > 0 (the bar floors m), rounded
 * half to even as numpy does below 0. The code keeps the output's shift negated: shift() and sh are
 * PCM_HEADROOM - s. Refinement
 * layers 0 and 1 (ID bit 2, docs/PROTOCOL.md) of an output's stream, with pcm_layers on and the
 * output in need: byte n holds 2-bit fields for the samples 4n+1, 4n+0, 4n+3, 4n+2 (most
 * significant first), appended below the mantissa: x = (16 m + 4 f0 + f1) 2^(s - 4), an absent
 * layer's field 0, plus half of what is still cut. A layer counts only with the exponent field the
 * stream's + 8 + 2k (bits 5 and 6 adding 16), layer 1 only after layer 0, and only from a segment
 * that passed (no BCH decode is spent on a layer). Layers 2 and 3 refine the frame two bursts
 * earlier: their segments of each output's stream go into lx and l23, which the full-layer mode
 * adds to that frame in the playout ring (pcm_hq_add, i2s_out.c). */
#include <string.h>
#include "acq.h"
#include "pcm.h"

#define SEG 57 /* bytes per segment */

static uint32_t s_t24[16],
    s_t36h[16];                 /* nibble i: i x^24 mod G24 (<< 8); i x^36 mod G36, high 32 bits */
static uint8_t s_t36l[16];      /* and its low 4 bits */
static uint8_t *s_ws;           /* whitening sequence, 4 symbols per byte, first in the top bits */
static uint16_t *s_exp, *s_log; /* GF(2^9): alpha^i, i < 511; log, entry 0 unused */

void pcm_init(void *mem)
{
    s_ws = mem, s_exp = (uint16_t *)(s_ws + PCM_MAX_SYM / 4), s_log = s_exp + 511;
    memset(s_ws, 0, PCM_MAX_SYM / 4);
    uint32_t v = WHITEN;
    for (int t = 0; t < PCM_MAX_SYM; ++t) {
        int w[3];
        for (int j = 0; j < 3; ++j)
            w[j] = v >> 31, v = v << 1 | ((v ^ v >> 1 ^ v >> 21 ^ v >> 31) & 1);
        s_ws[t >> 2] |= (w[1] << 1 | w[0]) << (6 - 2 * (t & 3));
    }
    for (unsigned i = 0; i < 16; ++i) {
        uint32_t r = i << 24;
        uint64_t q = (uint64_t)i << 36;
        for (int b = 3; b >= 0; --b) {
            if (r >> (24 + b) & 1) r ^= (uint32_t)G24 << b;
            if (q >> (36 + b) & 1) q ^= G36 << b;
        }
        s_t24[i] = r << 8, s_t36h[i] = q >> 4, s_t36l[i] = q & 15;
    }
    for (int i = 0, a = 1; i < 511; ++i)
        s_exp[i] = a, s_log[a] = i, a = a << 1 ^ (a & 0x100 ? 0x211 : 0);
}

/* r24: 24-bit register in the top bits; h, l: 36-bit register, high 32 and low 4 bits */
#define STEP36(x) (j = (h >> 28) ^ (x), h = (h << 4 | l) ^ s_t36h[j], l = s_t36l[j])
#define STEP24(x) (r24 = (r24 << 4) ^ s_t24[(r24 >> 28) ^ (x)])

/* Both checks of the bits at s (first in the top bit), as nibbles: the CRC-24 over the first n24,
 * the BCH over all n36 (a segment: 105 and 114, a header code word: 32 and 41); *h, *l: the 36-bit
 * remainder of M x^36 */
static int check(const uint8_t *s, int n24, int n36, uint32_t *ph, uint32_t *pl)
{
    uint32_t r24 = 0, h = 0, l = 0, j;
    int i = 0;
    for (; i < n24 >> 1; ++i) {
        unsigned a = s[i] >> 4, b = s[i] & 15;
        STEP36(a), STEP24(a), STEP36(b), STEP24(b);
    }
    if (n24 & 1) STEP36(s[i] >> 4), STEP24(s[i] >> 4), STEP36(s[i] & 15), ++i;
    for (; i < n36 >> 1; ++i) STEP36(s[i] >> 4), STEP36(s[i] & 15);
    if (n36 & 1) STEP36(s[i] >> 4);
    *ph = h, *pl = l;
    return !r24 && !h && !l;
}
#define SEG_CHECK(s, h, l) check(s, 105, 114, h, l) /* the 24-bit check ends at bit 420 */

static unsigned mod511(unsigned x) { return x >= 511 ? x - 511 : x; } /* x < 1022: no division */
static unsigned gmul(unsigned a, unsigned b)
{ return a && b ? s_exp[mod511(s_log[a] + s_log[b])] : 0; }

/* BCH decode of nb bits (a segment 456, a header code word 164) from their 36-bit remainder (h, l)
 * of M x^36: flips the error bits, returns their count, -1 when uncorrectable. Bit i is the
 * coefficient of x^(nb - 1 - i). Exponents stay in 0..510 by one conditional subtraction (a
 * remainder costs tens of cycles here). */
static int bch_fix(uint8_t *s, int nb, uint32_t h, uint32_t l)
{
    uint64_t r = (uint64_t)h << 4 | l;
    unsigned S[8] = {0}, C[9] = {1}, B[9] = {1}, T[9], b = 1;
    for (unsigned k = 0; k < 36;
         ++k) /* S_j = M(alpha^j) = R(alpha^j) alpha^(-36 j): sum of alpha^(j (k - 36)) */
        if (r >> k & 1)
            for (unsigned j = 0, a = k + 511 - 36, x = a; j < 8; ++j, x = mod511(x + a))
                S[j] ^= s_exp[x];
    int L = 0, m = 1;
    for (int n = 0; n < 8; ++n) { /* Berlekamp-Massey: C = error locator */
        unsigned d = S[n];
        for (int i = 1; i <= L; ++i) d ^= gmul(C[i], S[n - i]);
        if (!d) {
            ++m;
            continue;
        }
        unsigned f = gmul(d, s_exp[mod511(511 - s_log[b])]);
        memcpy(T, C, sizeof(C));
        for (int i = 0; i < 9 - m; ++i) C[i + m] ^= gmul(f, B[i]);
        if (2 * L <= n) L = n + 1 - L, memcpy(B, T, sizeof(B)), b = d, m = 1;
        else ++m;
    }
    if (L > 4) return -1;
    /* Chien: C(alpha^-p) = 0 for an error at x^p; term i is C_i alpha^(-i p), its log stepped by -i
     * per position */
    int lt[5], e[4], ne = 0;
    for (int i = 1; i <= L; ++i) lt[i] = C[i] ? (int)s_log[C[i]] : -1;
    for (int p = 0; p < nb; ++p) {
        unsigned v = 1; /* C_0 = 1 */
        for (int i = 1; i <= L; ++i)
            if (lt[i] >= 0) {
                v ^= s_exp[lt[i]];
                if ((lt[i] -= i) < 0) lt[i] += 511;
            }
        if (!v && (e[ne++] = nb - 1 - p, ne == L))
            break; /* a locator of degree L has at most L roots */
    }
    if (ne != L) return -1;
    for (int i = 0; i < ne; ++i) s[e[i] >> 3] ^= 0x80 >> (e[i] & 7);
    return L;
}

unsigned pcm_stream = PCM_L0;

const feed_t feed_map[FEED_N] = {
    {"left-front", 1, PCM_L0, 1}, {"left-side", 1, PCM_U1, 3},   {"left-top", 1, PCM_U0, 3},
    {"sub", 3, PCM_L1, 3},        {"right-front", 2, PCM_L0, 1}, {"right-side", 2, PCM_U1, 3},
    {"right-top", 2, PCM_U0, 3},  {"centre", 2, PCM_L1, 3},
};

int feed_find(const char *name)
{
    for (int i = 0; i < FEED_N; ++i)
        if (!strcmp(name, feed_map[i].name)) return i;
    return -1;
}

/* An audio segment: plain ID, or a 0x6x ID with exponent field 0-2 (the bar's quiet-block IDs); a
 * 0x60 with a larger exponent is a non-audio segment that decoded as L0 g0 about 70 dB too loud */
static bool audio(const uint8_t *s)
{ return !(s[48] & 0x84) && (!(s[48] & 0x60) || ((s[48] & 0x60) == 0x60 && s[49] >> 4 <= 2)); }
/* The padding copy of the previous frame's L0 g0: ID 0x20, or 0x60 with exponent field
 * 4-7, which is then -s */
static bool pad(const uint8_t *s)
{ return s[48] == 0x20 || (s[48] == 0x60 && s[49] >> 4 >= 4 && s[49] >> 4 <= 7); }
/* its slot in at[]: stream (ID bit 4 -> 1, bit 3 -> 2: L0 0, L1 1, U0 2, U1 3) and phase group */
#define AT(id) at[((id) >> 4 & 1) | ((id) >> 2 & 2)][(id) & 3]

/* to 16 bits: the guard; s = 10 (plain field 2) with every layer stays under 2^17, 2^15 at the
 * output, while s = 11 and 12 (fields 1 and 0) would pass it */
static int16_t clip(int x) { return x > 32767 ? 32767 : x < -32768 ? -32768 : x; }

/* 48 mantissas m into z[0], z[d], ...: m 2^-sh (sh = -s). The bar floors the mantissa (m = floor(x
 * / step)), so at sh < 0 half a step is added back to centre the error (6 dB less noise), clipped;
 * at sh >= 0 m is exact (a multiple of 2^sh), rounded half to even as numpy does */
static void scale(const int8_t *b, int sh, int16_t *z, int d)
{
    if (sh < 0)
        for (int i = 0, c = 1 << (-sh - 1); i < 48; ++i) z[d * i] = clip(b[i] * (1 << -sh) + c);
    else if (!sh)
        for (int i = 0; i < 48; ++i) z[d * i] = b[i];
    else
        for (int i = 0; i < 48; ++i)
            z[d * i] = (b[i] + (1 << (sh - 1)) - 1 + (b[i] >> sh & 1)) >> sh;
}

/* a segment's exponent field, bits 5 and 6 of the ID extending it by 16 */
static int ext(const uint8_t *s) { return (s[49] >> 4) + ((s[48] & 0x60) == 0x60 ? 16 : 0); }
/* the output's shift of a block whose g0 segment is s, negated: PCM_HEADROOM - s */
static int shift(const uint8_t *s) { return PCM_HEADROOM - pcm_s(ext(s)); }
/* the refinement layers (0, 1, 2) the bar sends with a block whose g0 segment is s */
static int layers_due(const uint8_t *s) { return (pcm_s(ext(s)) >= 1) + (pcm_s(ext(s)) >= 3); }

/* a passing segment k into its stream's slot: audio into at[][g], layers 0-3 (ID bit 2, the layer
 * in bits 0 and 1, bits 5 and 6 both or neither) into lt[][layer]; the first segment of an ID wins
 */
static void slot(int8_t at[4][4], int8_t lt[4][4], const uint8_t *s, int k)
{
    unsigned id = s[48];
    int8_t *p = audio(s) ? &AT(id)
                : (id & 0x84) == 0x04 && !((id ^ id >> 1) & 0x20)
                    ? &lt[(id >> 4 & 1) | (id >> 2 & 2)][id & 3]
                    : NULL;
    if (p && (*p < 0 || *p > k)) *p = k;
}

/* 48 samples into z[0], z[4], ...: mantissas b refined by the 2-bit fields at bit q of layers l[0]
 * and l[1] (k of them sent, the others all zero), at the output's shift o = s - PCM_HEADROOM: (16 m
 * + 4 f0 + f1) 2^(o - 4) floored, plus half of the unit still cut (2^(o - 2k) LSB) where that is 2
 * LSB or more: 1/8 step with layer 0 alone, 1/32 step with both at o >= 5. Below that the floor
 * drops the bits under the output's LSB, among them the bit the bar sets to the previous sample's
 * sign at 4i+1 and 4i+3 where the last layer reaches 1/2 LSB of the stream (s = 1, 3): the sum's
 * lowest bit, which never changes the result. Clipped to 16 bits (s = 10 reaches 2047 * 16 + 8).
 * Its parameter s is shift(), -o. */
static void refine(const int8_t *b, const uint8_t *const *l, unsigned q, int s, int k, int16_t *z)
{
    int t = -s - 4, mul = 1 << (t > 0 ? t : 0), rs = t < 0 ? -t : 0, u = -s - 2 * k,
        c = u > 0 ? 1 << (u - 1) : 0;
    for (int i = 0; i < 48; ++i)
        z[4 * i] =
            clip(((b[i] * 16 + (l[0][i] >> q & 3) * 4 + (l[1][i] >> q & 3)) * mul >> rs) + c);
}

bool pcm_layers = true;
bool pcm_hq;

static int div3(int x) { return x >= 0 ? (x + 1) / 3 : -((1 - x) / 3); } /* x / 3 to the nearest */
static int div6(int x)
{ return x >= 0 ? (x + 3) / 6 : -((3 - x) / 6); } /* x / 6 to the nearest, halves away from 0 */

/* One phase group missing from a frame whose other three are in y: its samples y[p], p = 4i + o (o
 * = 2 for group 1, 3 for group 3), from their present neighbours by the four-point cubic (-y[p-2] +
 * 4 y[p-1] + 4 y[p+1] - y[p+2]) / 6; the frame's last such sample, short of y[p+2], by the
 * three-point form (-y[p-2] + 3 y[p-1] + y[p+1]) / 3 (p = 190) or the line through y[p-2], y[p-1]
 * (p = 191). Clipped to 16 bits */
static void fill(int16_t *y, int o)
{
    for (int p = o; p < 192; p += 4) {
        const int16_t *z = y + p;
        y[p] = clip(p < 190    ? div6(4 * (z[-1] + z[1]) - z[-2] - z[2])
                    : p == 190 ? div3(3 * z[-1] + z[1] - z[-2])
                               : 2 * z[-1] - z[-2]);
    }
}

/* plain byte j of the data from symbol s0 (pcm_decode's descrambling of one byte) */
static unsigned plain(const uint8_t *sym, int s0, int j)
{
    const uint8_t *in = sym + (s0 >> 2) + j;
    unsigned sh = 2 * (s0 & 3), x = (in[0] << sh | in[1] >> (8 - sh)) & 255;
    return x ^ (x >> 1 & 0x55) ^ s_ws[j];
}

uint32_t pcm_layskip;

/* a layer ID's bit in pcm_reach's want: 4 per stream (L0, L1, U0, U1), layer 0 first; 0 for other
 * IDs */
static uint32_t lbit(unsigned id)
{
    return (id & 0x84) == 0x04 && !((id ^ id >> 1) & 0x20)
               ? 1u << (4 * ((id >> 4 & 1) | (id >> 2 & 2)) + (id & 3))
               : 0;
}

/* The segment that should hold layer l (0, 1) of stream st: the 8 audio segments, then the layers
 * ordered by layer, then stream (L0 or U0 before L1 or U1). pcm_reach probes it first and scans
 * segments 8-11 when it holds another ID */
static int reach_at(unsigned st, int l) { return 8 + 2 * l + (st & 1); }

int pcm_reach(demod_t *d, int len, int n, unsigned need, uint32_t *skip, int spare_us)
{
    const uint8_t *sym = (const uint8_t *)d->work;
    /* bit 2 stream + layer. The stream of one output only (0, else 1): i2s src mix and stereo play
     * L1 without its layers; both streams' would take all 4 segments, about 0.25 M cycles (1.1 ms)
     * a burst */
    unsigned st = need & 1 ? pcm_stream : PCM_L1,
             want = !pcm_layers || !(need & 3) ? 0 : (3u | (need & 12)) << 4 * st;
    *skip = 0;
    int p = want ? acq_sync(sym, n) : -1, s0 = p + 25, e = n;
    if (p < 0 || s0 + 36 > n) return n;
    /* the segments to demodulate: the layers due at the shift of the stream's first g0 segment in
     * the main pass (unchecked: a wrong ID or shift costs a layer, pcm_decode checks; the time
     * stays bounded), both if none, less those the main pass holds (a carrier with one or two
     * streams has them among its first 8 segments) */
    int due = 2, dg = 0;
    uint32_t have = 0;
    for (int k = 0; k < 8 && s0 + 36 + 228 * (k + 1) <= n; ++k) {
        uint8_t h[50];
        h[48] = plain(sym, s0, 9 + SEG * k + 48), h[49] = plain(sym, s0, 9 + SEG * k + 49);
        if (!dg && audio(h) && (h[48] & 3) == 0 && ((h[48] >> 4 & 1) | (h[48] >> 2 & 2)) == st)
            due = layers_due(h), dg = 1;
        have |= lbit(h[48]);
    }
    want &= (((1u << due) - 1) | 12) << 4 * st & ~have; /* layers 2 and 3: any sent */
    /* layers 2 and 3 refine the frame two before, which starts at the anchor margin itself: they
     * need no 0.5 ms inside it (a late one costs only its refinement, hqlate). With too little left
     * layer 3 goes first, then layer 2, and layers 0 and 1 keep their own check */
    unsigned w23 = want >> 4 * st & 12; /* layers 2 and 3 awaited, before the deadline */
    int m = w23 ? 500 : 0;
    if (m && spare_us < REACH_US(__builtin_popcount(want)) - m)
        want &= ~(8u << 4 * st), m = want >> 4 * st & 4 ? 500 : 0;
    if (m && spare_us < REACH_US(__builtin_popcount(want)) - m) want &= ~(4u << 4 * st), m = 0;
    unsigned last = m ? 15 : 11; /* hq: they follow layers 0 and 1, at 11-13 (16 segments: 15) */
    *skip = (w23 & ~(want >> 4 * st))
            << 24; /* layers 2 and 3 dropped for the deadline: fetched after the push */
    if (want && spare_us < REACH_US(__builtin_popcount(want)) - m)
        return ++pcm_layskip, n; /* past the anchor margin */
    /* from the first segment the main pass did not complete; an unchecked ID only costs a layer
     * (pcm_decode checks) */
    int k0 = (n - s0 - 36) / 228;
    uint32_t seen = 0, got = 0;
    for (int i = 0; i < 18 && want; ++i) {
        int k =
            i < 2 ? reach_at(st, i) : i - 2; /* layer 0's and layer 1's segment, then the scan */
        if (k < k0 || k > (int)last || seen >> k & 1) continue;
        seen |= 1u << k;
        int a = s0 + 36 + 228 * k; /* the segment's first symbol; its ID (byte 48) at a + 192 */
        if (demod_span(d, len, a + 192, a + 196) < a + 196) {
            if (i < 2) continue;
            break;
        }
        unsigned id = plain(sym, s0, 9 + SEG * k + 48);
        unsigned w = lbit(id);
        if (w & want && demod_span(d, len, a, a + 228) == a + 228)
            want &= ~w, got |= 1u << k, e = a + 228 > e ? a + 228 : e;
        if (i >= 2 && (id & 0x86) == 0x06 && !(want >> 4 * st & 12))
            break; /* layer 2 or 3: layers 0 and 1 are over */
    }
    *skip |= ((1u << (e - s0 - 36) / 228) - 1) & ~((1u << k0) - 1) &
             ~got; /* those before the last one demodulated */
    *skip |= (want >> 4 * st & 12)
             << 22; /* layers 2 and 3 in time, not on this carrier: pcm_other */
    return e;
}

int pcm_other(demod_t *h, int len, int p, unsigned need, pcm_out_t *o)
{
    unsigned c = need & 1 ? 0 : 1, st = c ? PCM_L1 : pcm_stream, l23 = need >> 2 & 3, n = 0;
    const uint8_t *sym = (const uint8_t *)h->work;
    int s0 = p + 25;
    /* from the last segment down: layers 2 and 3 come after every layer 0 and 1 (and the audio), so
     * the scan ends at one of those */
    for (int k = 15; k >= 0 && l23 & ~((o->lx[c][0] != 0xff) | (o->lx[c][1] != 0xff) << 1); --k) {
        int a = s0 + 36 + 228 * k; /* the segment's first symbol; its ID (byte 48) at a + 192 */
        if (demod_span(h, len, a + 192, a + 196) < a + 196) continue; /* past the record */
        unsigned id = plain(sym, s0, 9 + SEG * k + 48), l = (id & 3) - 2;
        if (lbit(id) & 0x3333) break;
        if (!(lbit(id) & l23 << (4 * st + 2)) || o->lx[c][l] != 0xff ||
            demod_span(h, len, a, a + 228) < a + 228)
            continue;
        uint8_t b[SEG];
        uint32_t hh, hl;
        for (int j = 0; j < SEG; ++j) b[j] = plain(sym, s0, 9 + SEG * k + j);
        if (SEG_CHECK(b, &hh, &hl)) o->lx[c][l] = ext(b), memcpy(o->l23[c][l], b, 48), ++n;
    }
    return n;
}

/* nb plain bytes of the stream from symbol s0 of the n symbols at sym into o, which may be sym:
 * output byte j reads input bytes q + j and q + j + 1 (q = s0 / 4 >= 0), not yet written; none past
 * the last symbol's byte (ni from in) */
static void descramble(uint8_t *o, const uint8_t *sym, int n, int s0, int nb)
{
    const uint8_t *in = sym + (s0 >> 2);
    unsigned sh = 2 * (s0 & 3);
    for (int j = 0, ni = ((n + 3) >> 2) - (s0 >> 2); j < nb; ++j) {
        unsigned x = (in[j] << sh | (j + 1 < ni ? in[j + 1] : 0) >> (8 - sh)) & 255;
        o[j] = x ^ (x >> 1 & 0x55) ^ s_ws[j];
    }
}

int pcm_head(const uint8_t *sym, int n, int p, uint64_t *hdr)
{
    if (p < 0 || p + 45 > n) return -1;
    uint8_t b[9 + SEG];
    bool seg = p + 25 + 264 <= n; /* the header and segment 0 */
    uint32_t h, l;
    descramble(b, sym, n, p + 25, seg ? (int)sizeof(b) : 5);
    *hdr = (uint64_t)b[0] << 32 | (uint32_t)b[1] << 24 | b[2] << 16 | b[3] << 8 | b[4];
    return seg && SEG_CHECK(b + 9, &h, &l) ? 1 + (b[9 + 48] >> 3 & 1) : 0;
}

int acq_decode(const uint8_t *sym, int n, uint64_t *hdr, int *at)
{
    int p = acq_sync(sym, n);
    if (p < 0 || p + 45 > n) return -1;
    *at = p - 28;
    return pcm_head(sym, n, p, hdr);
}

int pcm_decode(uint8_t *sym, int n, pcm_out_t *o, unsigned need)
{
    static const uint8_t phase[4] = {0, 2, 1, 3};
    int p = acq_sync(sym, n), s0 = p + 25, nd = n - s0;
    if (p < 0 || nd < 36) return 0;
    if (nd > PCM_MAX_SYM) nd = PCM_MAX_SYM;
    descramble(sym, sym, n, s0, (nd + 3) >> 2);
    memcpy(o->hdr, sym, 9);
    int8_t at[4][4], lt[4][4]; /* [stream][g], [stream][layer]: segment index, -1 none */
    const unsigned st[2] = {pcm_stream, PCM_L1}; /* stream of pcm[0], pcm[1] */
    memset(at, -1, sizeof(at)), memset(lt, -1, sizeof(lt));
    o->seg = 0;
    /* Checks first, then the BCH decode of the failing whole segments (0.15-0.3 ms each on the
     * chip, most of a weak burst's decode: 8 of them took it from 0.17 to 1.9 ms) only while an
     * output in need lacks a segment (need bit 2: all of them, as the records carry every segment's
     * result); the first segment of an ID wins, as in one pass. */
    int m = 0, pd = -1; /* pd: the padding copy's segment */
    uint32_t hl[16][2];
    for (; m < 16 && 72 + 456 * m + 396 <= 2 * nd; ++m) {
        uint8_t *s = sym + 9 + SEG * m;
        /* a partial one never passes, nor one not demodulated: its symbols are another burst's or
         * carrier's */
        int r = 72 + 456 * (m + 1) <= 2 * nd && !(need >> (8 + m) & 1) &&
                SEG_CHECK(s, &hl[m][0], &hl[m][1]);
        o->seg |= (uint32_t)r << 2 * m;
        if (r == 1) slot(at, lt, s, m);
        if (r == 1 && pad(s) && pd < 0) pd = m;
    }
    for (int k = 0; k < m; ++k) {
        bool want = need & 4;
        for (int c = 0; c < 2; ++c)
            want |= (need >> c & 1) &&
                    (at[st[c]][0] < 0 || at[st[c]][1] < 0 || at[st[c]][2] < 0 || at[st[c]][3] < 0);
        if (!want) break;
        uint8_t *s = sym + 9 + SEG * k;
        if (o->seg >> 2 * k & 3 || need >> (8 + k) & 1 || 72 + 456 * (k + 1) > 2 * nd) continue;
        if (bch_fix(s, 456, hl[k][0], hl[k][1]) < 0 || !SEG_CHECK(s, &hl[k][0], &hl[k][1]))
            continue;
        o->seg |= 2u << 2 * k;
        slot(at, lt, s, k);
        if (pad(s) && (pd < 0 || pd > k)) pd = k;
    }
    o->nseg = m, o->present = 0, o->filled = 0, o->layers = 0, o->has_pad = pd >= 0;
    memset(o->ex, 0xff, sizeof(o->ex)), memset(o->lx, 0xff, sizeof(o->lx));
    for (int c = 0; c < 2; ++c)
        for (int k = 0; k < 2; ++k) {
            int j = lt[st[c]][k + 2];
            if (j >= 0)
                o->lx[c][k] = ext(sym + 9 + SEG * j), memcpy(o->l23[c][k], sym + 9 + SEG * j, 48);
        }
    if (pd >= 0) {
        const uint8_t *s = sym + 9 + SEG * pd;
        scale((const int8_t *)s, s[48] == 0x20 ? shift(s) : PCM_HEADROOM + (s[49] >> 4), o->pad, 1);
    }
    for (int c = 0; c < 2; ++c) {
        const int8_t *a = at[st[c]];
        int16_t *y = o->pcm[c];
        /* groups 0 and 2 here, 1 or 3 missing (a failed segment, or the bar's packing put it on the
         * other carrier): filled in (bit g of miss). One missing: from the three present groups,
         * refined by the layers, by fill(). Both (a half frame: the bar sends some frames, about 19
         * a minute, most of them under 8 segments, with only the g0 and g2 segments of a stream,
         * samples 4i and 4i+1): 4i+2, 4i+3 interpolated toward 4i+4 (on full frames 34 dB SNR, the
         * mirrored previous frame -3 dB), without layers. Linear, no filter */
        int8_t ip[2][48];
        unsigned miss = a[0] >= 0 && a[2] >= 0 ? (a[1] < 0) << 1 | (a[3] < 0) << 3 : 0;
        bool half = miss == 10;
        if (half) {
            const int8_t *m0 = (const int8_t *)sym + 9 + SEG * a[0],
                         *m2 = (const int8_t *)sym + 9 + SEG * a[2];
            for (int i = 0; i < 48; ++i) {
                int u = m2[i], v = i < 47 ? m0[i + 1] : m2[i];
                ip[0][i] = div3(2 * u + v), ip[1][i] = div3(u + 2 * v);
            }
        } else if (a[0] < 0 || a[2] < 0) {
            memset(y, 0, sizeof(o->pcm[c]));
            continue;
        }
        o->present |= 1 << c, o->filled |= miss << 4 * c;
        static const uint8_t zero[48];
        const uint8_t *b0 = sym + 9 + SEG * a[0], *l[2] = {zero, zero};
        bool on = pcm_layers && !half && (need >> c & 1);
        int k = 0, due = on ? layers_due(b0) : 0;
        for (; k < 2 && on; ++k) {
            int j = lt[st[c]][k];
            if (j < 0 || ext(sym + 9 + SEG * j) != ext(b0) + 8 + 2 * k) break;
            l[k] = sym + 9 + SEG * j;
        }
        o->layers |= (k ? 1 : 0) << c | (k < due ? 4 : 0) << c;
        if (k == 2 && pcm_s(ext(b0)) >= 5) o->ex[c] = ext(b0); /* layers 2 and 3 can refine it */
        for (int g = 0; g < 4; ++g) {
            if (a[g] < 0 && !half) continue; /* filled below */
            const int8_t *b = half && a[g] < 0 ? ip[g >> 1] : (const int8_t *)sym + 9 + SEG * a[g];
            if (k)
                refine(b, l, 6 - 2 * (phase[g] ^ 1), shift(b0), k,
                       y + phase[g]); /* 6 - 2 (p ^ 1): p's field */
            else scale(b, shift(b0), y + phase[g], 4);
        }
        if (miss && !half) fill(y, miss == 2 ? 2 : 3);
    }
    return 1;
}

/* symbol k of the demodulator's packing */
static unsigned sym2(const uint8_t *s, int k) { return s[k >> 2] >> (6 - 2 * (k & 3)) & 3; }

int hdr_check(const uint8_t *lo, int plo, const uint8_t *up, int pup, uint8_t hdr[2][9], int *nseg)
{
    const uint8_t *sym[2] = {lo, up};
    const int p[2] = {plo, pup};
    uint8_t w[21] = {
        0}; /* the code word: nibble k = upper symbol k's Gray bits, then the lower one's */
    for (int c = 0; c < 2; ++c)
        for (int k = 0; k < 41; ++k) {
            unsigned x = sym2(sym[c], p[c] + 20 + k);
            x ^= x >> 1;
            if (k >= 5) x ^= sym2(s_ws, k - 5); /* the header descrambled (s_ws from symbol 53) */
            w[k >> 1] |= x << (2 * c + (k & 1 ? 0 : 4));
        }
    w[0] ^= 0xfa, w[1] ^= 0xf0; /* the whitening of symbols 48-50, both carriers */
    uint32_t h, l;
    int r = 0;
    if (!check(w, 32, 41, &h, &l)) {
        uint8_t v[21];
        memcpy(v, w, sizeof(w));
        if ((r = bch_fix(w, 164, h, l)) < 0 || !check(w, 32, 41, &h, &l))
            r = -1, memcpy(w, v, sizeof(w));
    }
    memset(hdr, 0, 18);
    for (int k = 5; k < 41; ++k)
        for (int c = 0; c < 2; ++c) {
            unsigned x = w[k >> 1] >> (k & 1 ? 0 : 4) >> 2 * c & 3, j = k - 5;
            hdr[c][j >> 2] |= x << (6 - 2 * (j & 3));
        }
    *nseg = w[12] >> 1 & 31; /* the length byte, 2N; upper bits 38-39, its top, left out */
    return r;
}

bool pcm_whole(const pcm_out_t *o, unsigned len_us, bool cut, unsigned c, int hn)
{
    int y = 3 * (int)len_us - 178, n = cut ? 13
                                       : y < -18
                                           ? -1
                                           : (y + 18) / 456; /* y: 1/3 us over N = 0's length */
    /* the gate reads some short bursts up to 40 us short (the L1-only ramp at a track end, N = 2),
     * one N too few: with a verified N of at most 8 every segment is checked below, and a segment
     * passes only from its own symbols, so the passes prove the burst whole */
    if (hn >= 0 && hn <= 8 && !cut && n < hn) n = hn, y = 456 * hn;
    if (n < 0 || n > 16 || (!cut && y - 456 * n > 42)) return false;
    if (hn >= 0) { /* the verified header's N; the length agrees, or the record was cut past the
                      main pass */
        if (cut ? hn < 8 : hn != n) return false;
        n = hn;
    } else if (!c &&
               (cut ? !(o->hdr[4] & 3) : (o->hdr[4] & 3) != n >> 3 || (o->hdr[5] >> 7) != (n & 1)))
        return false;
    for (int k = 0; k < n && k < 8; ++k)
        if (!(o->seg >> 2 * k & 3)) return false;
    return true;
}
