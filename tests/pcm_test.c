// SPDX-License-Identifier: GPL-3.0-only
/* Properties of the audio decode (pcm.c, acq_rules.c's header decode) on bursts built by the test
 * encoder (enc.h) from known content: decode(encode(x)) against docs/PROTOCOL.md's audio coding, a
 * few thousand random bursts from a fixed seed. Each burst: any set of the four streams, each at a
 * random shift s = -6..12 (every exponent field: plain fields 0..15 as s = 12..-3, the quiet-block
 * IDs (0x6x) with fields 0..2 as s = -4..-6; s = 11, 12 clipped), mantissas at their extremes,
 * refinement layers 0 and 1 as the bar sends them (the odd-shift bit at s = 1, 3), sometimes fewer,
 * layers 2 and 3 after them, half frames (phase groups 0 and 2 only), the padding copy on odd
 * counts, the side bits in the lower header; with bit errors, lost segments (one phase group filled
 * in). The row is dealt to the two carriers and each carrier decoded for every stream: the samples
 * must equal the rule (layered x = (16 m + 4 f0 + f1) 2^(s - 4) floored plus half the unit still
 * cut, exact 16-bit at s
 * <= 4 with the layers due; the centred base without them; the fill-in of a missing phase group;
 * all of it at the output's shift s - PCM_HEADROOM),
 * present, layers, segments, padding copy, header, side and acq_decode's stream as the burst holds
 * them on that carrier. The frame rule (pcm_whole) on bursts cut short and whole. Unity. */
#define DEMOD_HOST
#include "../firmware/main/acq_rules.c"
#undef LEAD
#include "../firmware/main/demod.c"
#include "../firmware/main/pcm.c"
#include "enc.h"
#include <math.h>
#include <stdio.h>
#include "unity.h"

static char msg[512];
static uint32_t s_rng = 0x2545F491u;
static uint32_t rnd(void)
{ return s_rng ^= s_rng << 13, s_rng ^= s_rng >> 17, s_rng ^= s_rng << 5; }
static int rn(int n) { return rnd() % n; }

static const unsigned SID[4] = {0x00, 0x10, 0x08,
                                0x18}; /* PCM_L0, PCM_L1, PCM_U0, PCM_U1: ID bits 3-4 */
static const unsigned ORDER[4] = {PCM_L0, PCM_U0, PCM_L1,
                                  PCM_U1}; /* the row's stream order (by ID) */
static const int PHASE[4] = {0, 2, 1, 3};  /* phase group g: samples 4i + PHASE[g] */

typedef struct {
    int on, s, quiet, half,
        nlay;   /* s as in docs/PROTOCOL.md (positive loud); nlay: layers 0-1 sent */
    int x[192]; /* the bar's samples (16-bit, at s = 9 up to twice full scale) */
    int8_t m[192];
    uint8_t f[2][192]; /* layer 0 and 1 fields */
} st_t;

static int efield(int s) { return 12 - s; } /* v, s = 12 - v; from 16 a quiet ID */
static int due(int s) { return (s >= 1) + (s >= 3); }

/* the decoder's output for a block at shift s: the rule at s - PCM_HEADROOM */
static int base(int s, int m) { return enc_base(s - PCM_HEADROOM, m); }
static int layered(const st_t *t, int i, int k)
{ return enc_layered(t->s - PCM_HEADROOM, t->m[i], t->f[0][i], t->f[1][i], k); }
static int third(int x) { return enc_third(x); }

/* a stream at shift s: samples spanning the mantissa range (extremes -128, 127, 0 forced in),
 * mantissa and layer fields cut from them (the odd-shift bit: the last layer's low bit at s = 1, 3
 * is the previous sample's sign at 4i+1, 4i+3, else 0) */
static void gen(st_t *t, int s)
{
    t->on = 1, t->s = s, t->quiet = efield(s) >= 16, t->half = !rn(12), t->nlay = due(s);
    if (t->nlay && !rn(8)) t->nlay = rn(t->nlay); /* a layer not sent */
    for (int i = 0; i < 192; ++i) {
        int r = rn(16), m = r == 0   ? -128
                            : r == 1 ? 127
                            : r == 2 ? 0
                            : r == 3 ? -1
                                     : (int)(rnd() % 256) - 128;
        if (s >= 0) {
            int lo = rn(4)   ? (int)(rnd() % (1u << s))
                     : r & 1 ? (1 << s) - 1
                             : 0; /* the cut part, also its extremes */
            t->x[i] = m * (1 << s) + lo;
        } else t->x[i] = m >> -s, m = t->x[i] * (1 << -s); /* exact: m a multiple of 2^-s */
        t->m[i] = m;
        int rem = t->x[i] - (s >= 0 ? m * (1 << s) : t->x[i]), F = s >= 4   ? rem >> (s - 4)
                                                                   : s >= 0 ? rem << (4 - s)
                                                                            : 0;
        t->f[0][i] = F >> 2, t->f[1][i] = F & 3;
    }
    for (int i = 1; i < 192; i += 2) {
        if (s == 1) t->f[0][i] |= t->x[i - 1] < 0;
        if (s == 3) t->f[1][i] |= t->x[i - 1] < 0;
    }
    /* the model against the document: exact 16-bit with the layers due at s <= 4, within half a
     * step without */
    for (int i = 0; i < 192; ++i) {
        int f0 = t->f[0][i], f1 = t->f[1][i];
        if (s <= 4) TEST_ASSERT_EQUAL_INT(t->x[i], enc_layered(s, t->m[i], f0, f1, due(s)));
        if (s > 0)
            TEST_ASSERT_TRUE(abs(enc_layered(s, t->m[i], f0, f1, 0) - enc_clip(t->x[i])) <=
                             1 << (s - 1));
    }
}

typedef struct {
    int st, g,
        k; /* stream, phase group (-1: a layer), layer (-1: audio); st -1: the padding copy */
} what_t;

typedef struct {
    st_t st[4];
    int side, pad, nrow, pad_s, pad_id, pad_e;
    uint8_t hdr[2][9], pad_body[48];
    enc_seg_t row[ENC_MAXSEG * 2];
    what_t what[ENC_MAXSEG * 2 + 1];
} burst_t;

static void add(burst_t *b, int st, int g, int k, const uint8_t *body, unsigned id, unsigned e)
{
    memcpy(b->row[b->nrow].body, body, 48), b->row[b->nrow].id = id, b->row[b->nrow].e = e & 15;
    b->what[b->nrow++] = (what_t){st, g, k};
}

/* the row: audio by phase group, then stream in ID order; layers 0 and 1 by layer
 * then stream (field e + 8 + 2k, in the extended form from 16), then layers 2 and 3 (random, a
 * field of their own); the padding copy of the previous frame's L0 g0 (ID 0x20, 0x60 with the field
 * + 4 for a quiet block, 0x60 field 7 when L0 was not sent) when the count is odd */
static void row(burst_t *b)
{
    uint8_t body[48];
    b->nrow = 0;
    for (int g = 0; g < 4; ++g)
        for (int j = 0; j < 4; ++j) {
            st_t *t = &b->st[ORDER[j]];
            if (!t->on || (t->half && g & 1)) continue;
            for (int i = 0; i < 48; ++i) body[i] = t->m[4 * i + PHASE[g]];
            add(b, ORDER[j], g, -1, body, SID[ORDER[j]] | g | (t->quiet ? 0x60 : 0), efield(t->s));
        }
    for (int k = 0; k < 4; ++k)
        for (int j = 0; j < 4; ++j) {
            st_t *t = &b->st[ORDER[j]];
            if (!t->on || (k < 2 ? k >= t->nlay : t->s < 1 + 2 * k)) continue;
            int x = efield(t->s) + 8 + 2 * k;
            for (int i = 0; i < 48; ++i)
                body[i] = k < 2 ? t->f[k][4 * i + 1] << 6 | t->f[k][4 * i] << 4 |
                                      t->f[k][4 * i + 3] << 2 | t->f[k][4 * i + 2]
                                : rnd();
            if (k >= 2) x = efield(t->s + rn(3) - 1) + 8 + 2 * k; /* the frame two bursts earlier */
            if (b->nrow < 2 * ENC_MAXSEG - 1)
                add(b, ORDER[j], -1, k, body, 0x04 | SID[ORDER[j]] | k | (x >= 16 ? 0x60 : 0), x);
        }
    b->pad = b->nrow & 1;
    int ps =
        rn(19) - 6; /* the previous frame's L0: plain, quiet (0x60, field -s) or not sent (-7) */
    b->pad_s = rn(8) ? ps : -7;
    b->pad_id = b->pad_s <= -4 ? 0x60 : 0x20;
    b->pad_e = b->pad_id == 0x60 ? -b->pad_s : efield(b->pad_s);
    for (int i = 0; i < 48; ++i) b->pad_body[i] = b->pad_s == -7 ? -(rnd() & 1) : rnd();
}

/* a random burst: each stream sent with probability 2/3 at a random shift; lower header with the
 * side bits (byte 4 0xb0 | side << 2 | N bits 4 and 3, byte 0 0, byte 3 0xd9: acq_hdr_side's gate),
 * N and the header checks (enc_hdr) */
static int s_loud; /* test_reach: most streams sent, most of them loud (with layers) */
static void burst(burst_t *b)
{
    memset(b, 0, sizeof(*b));
    for (int st = 0; st < 4; ++st)
        if (s_loud ? rn(8) : rn(3)) gen(&b->st[st], s_loud && rn(5) ? 1 + rn(10) : rn(19) - 6);
    b->side = 1 + rn(3);
    for (int c = 0; c < 2; ++c)
        for (int i = 0; i < 9; ++i) b->hdr[c][i] = rnd();
    b->hdr[0][0] = 0, b->hdr[0][3] = 0xd9, b->hdr[0][4] = 0xb0 | b->side << 2;
    row(b);
    enc_hdr(b->hdr, (b->nrow + b->pad) / 2);
}

static uint16_t s_mem[PCM_MEM / 2];
static int s_lead;

/* the burst's two carriers as symbols (lead filler symbols first) */
static void encode(const burst_t *b, uint8_t sym[2][ENC_SYM(200, ENC_BYTES) / 4 + 2], int n[2])
{
    static uint8_t p[2][ENC_BYTES];
    int nb[2];
    enc_seg_t pad = {.id = b->pad_id, .e = b->pad_e};
    memcpy(pad.body, b->pad_body, 48);
    TEST_ASSERT_TRUE(enc_deal(b->row, b->nrow, b->pad ? &pad : NULL, b->hdr, p, nb));
    for (int c = 0; c < 2; ++c) n[c] = enc_carrier(sym[c], s_lead, p[c], nb[c]);
}

/* carrier c's view of the burst: lost (bit i: row entry i, bit nrow: the padding copy) fails its
 * checks there. Output o (stream st) against it: complete (its four groups) with layer 0 and then 1
 * where they arrived with the right field (k layers); groups 0 and 2 with one of 1, 3: the same
 * with the missing one filled in by enc_fill; groups 0 and 2 alone: a half frame (samples 4i+2 and
 * 4i+3 interpolated toward 4i+4, no layers); else absent and zero. The filled bits name the missing
 * groups of the last two */
static long s_one[2],
    s_two; /* outputs with one phase group filled in (without, with layers), with both */
static void expect(const burst_t *b, int c, const pcm_out_t *r, int o, unsigned st, unsigned need,
                   uint64_t lost, int cs)
{
    const st_t *t = &b->st[st];
    int gs = 0, ks = 0;
    for (int i = 0; i < b->nrow; ++i)
        if ((i & 1) == c && b->what[i].st == (int)st && !(lost >> i & 1))
            gs |= b->what[i].g >= 0 ? 1 << b->what[i].g : 0,
                ks |= b->what[i].k >= 0 ? 1 << b->what[i].k : 0;
    int full = gs == 15, half = !full && (gs & 5) == 5, one = gs == 7 || gs == 13, k = 0;
    int d = (full || one) && pcm_layers && need >> o & 1 ? due(t->s) : 0;
    if (d) k = ks & 1 ? ks & 2 ? 2 : 1 : 0;
    snprintf(
        msg, sizeof(msg),
        "case %d carrier %d output %d stream %u: s %d quiet %d half %d layers sent %d here %x, "
        "groups here %x",
        cs, c, o, st, t->s, t->quiet, t->half, t->nlay, ks, gs);
    TEST_ASSERT_EQUAL_INT_MESSAGE(full || half, r->present >> o & 1, msg);
    TEST_ASSERT_EQUAL_INT_MESSAGE((k ? 1 : 0) | (k < d ? 4 : 0),
                                  (r->layers >> o & 1) | (r->layers >> (o + 2) & 1) << 2, msg);
    TEST_ASSERT_EQUAL_HEX8_MESSAGE(half ? (~gs & 10) << 4 * o : 0, r->filled & 15 << 4 * o, msg);
    int want[192];
    for (int i = 0; i < 192; ++i) {
        want[i] = 0;
        if (full || one) want[i] = layered(t, i, k);
        else if (half && (i & 3) >= 2) {
            int u = t->m[(i & ~3) + 1], v = i < 188 ? t->m[(i & ~3) + 4] : u;
            want[i] = base(t->s, third((i & 3) == 2 ? 2 * u + v : u + 2 * v));
        } else if (half) want[i] = base(t->s, t->m[i]);
    }
    if (one) enc_fill(want, gs == 7 ? 3 : 2), ++s_one[k > 0];
    else if (half) ++s_two;
    for (int i = 0; i < 192; ++i)
        if (r->pcm[o][i] != want[i]) {
            snprintf(msg + strlen(msg), sizeof(msg) - strlen(msg),
                     ": sample %d %d, want %d (bar %d)", i, r->pcm[o][i], want[i], t->x[i]);
            TEST_FAIL_MESSAGE(msg);
        }
}

/* the segments of carrier c (row entries c, c + 2, ..., the padding copy last on the upper one) */
static int nseg(const burst_t *b, int c) { return (b->nrow + !c) / 2 + (c && b->pad); }

/* carrier c's n symbols decoded for every stream, from a buffer of exactly the bytes they take: seg
 * the expected check results, lost as in expect() */
static void decode(const burst_t *b, int c, const uint8_t *sym, int n, unsigned need, uint32_t seg,
                   int ns, uint64_t lost, int cs)
{
    uint8_t *s = malloc((n + 3) / 4);
    for (int st = 0; st < 4; ++st) {
        pcm_out_t r;
        memcpy(s, sym, (n + 3) / 4);
        pcm_stream = st, pcm_layers = rn(8) != 0;
        snprintf(msg, sizeof(msg), "case %d carrier %d stream %d", cs, c, st);
        TEST_ASSERT_EQUAL_INT_MESSAGE(1, pcm_decode(s, n, &r, need), msg);
        TEST_ASSERT_EQUAL_INT_MESSAGE(ns, r.nseg, msg);
        TEST_ASSERT_EQUAL_HEX32_MESSAGE(seg, r.seg, msg);
        TEST_ASSERT_EQUAL_MEMORY_MESSAGE(b->hdr[c], r.hdr, 9, msg);
        int has = c && b->pad &&
                  !(lost >> b->nrow & 1); /* or a re-sent copy of the same segment (st -3) */
        for (int i = c; i < b->nrow; i += 2) has |= b->what[i].st == -3 && !(lost >> i & 1);
        TEST_ASSERT_EQUAL_INT_MESSAGE(has, r.has_pad, msg);
        if (r.has_pad) {
            int sh =
                b->pad_id == 0x20 ? -b->pad_s : b->pad_e; /* 0x60: the field is the shift (-s) */
            for (int i = 0; i < 48; ++i)
                TEST_ASSERT_EQUAL_INT_MESSAGE(base(-sh, (int8_t)b->pad_body[i]), r.pad[i], msg);
        }
        expect(b, c, &r, 0, st, need, lost, cs);
        expect(b, c, &r, 1, PCM_L1, need, lost, cs);
    }
    free(s);
    pcm_stream = PCM_L0, pcm_layers = true;
}

#define SYMB (ENC_SYM(200, ENC_BYTES) / 4 + 2)

/* the clean burst: decode() on each carrier, acq_decode's header, stream and side; the header
 * checks over both carriers pass with nothing corrected and give N */
static void verify(const burst_t *b, int cs)
{
    static uint8_t sym[2][SYMB];
    int n[2], hn;
    encode(b, sym, n);
    uint8_t hdr[2][9];
    snprintf(msg, sizeof(msg), "case %d: hdr_check", cs);
    TEST_ASSERT_EQUAL_INT_MESSAGE(
        0, hdr_check(sym[0], acq_sync(sym[0], n[0]), sym[1], acq_sync(sym[1], n[1]), hdr, &hn),
        msg);
    TEST_ASSERT_EQUAL_MEMORY_MESSAGE(b->hdr, hdr, 18, msg);
    TEST_ASSERT_EQUAL_INT_MESSAGE(nseg(b, 0), hn, msg);
    for (int c = 0; c < 2; ++c) {
        int ns = nseg(b, c);
        decode(b, c, sym[c], n[c], 1 + 2 * rn(2), 0x55555555u & ((1ull << 2 * ns) - 1), ns, 0, cs);
        uint64_t h;
        int at, a;
        a = acq_decode(sym[c], n[c], &h, &at);
        snprintf(msg, sizeof(msg), "case %d carrier %d: acq_decode", cs, c);
        TEST_ASSERT_EQUAL_INT_MESSAGE(ns ? 1 + (b->row[c].id >> 3 & 1) : 0, a, msg);
        TEST_ASSERT_EQUAL_INT_MESSAGE(s_lead, at, msg);
        uint64_t want = 0;
        for (int i = 0; i < 5; ++i) want = want << 8 | b->hdr[c][i];
        TEST_ASSERT_EQUAL_HEX64_MESSAGE(want, h, msg);
        if (!c) TEST_ASSERT_EQUAL_INT_MESSAGE(b->side == 3 ? 2 : 1, acq_hdr_side(h), msg);
    }
}

void setUp(void) {}
void tearDown(void) {}

/* random bursts at random lead-ins (the sync anywhere acq_sync looks) */
static void test_roundtrip(void)
{
    static burst_t b;
    int lay = 0, half = 0, pad = 0, quiet = 0, segs = 0;
    for (int cs = 0; cs < 3000; ++cs) {
        burst(&b);
        s_lead = rn(4) ? DEMOD_LEAD - 20 + rn(40) : rn(LEAD + 120 - 20 - 28 + 1);
        verify(&b, cs);
        for (int st = 0; st < 4; ++st)
            lay += b.st[st].on && b.st[st].nlay, half += b.st[st].half, quiet += b.st[st].quiet;
        pad += b.pad, segs += b.nrow + b.pad;
    }
    printf(
        "round trip: 3000 bursts, %d segments, %d streams with layers, %d half, %d quiet, %d padding copies\n",
        segs, lay, half, quiet, pad);
}

/* plain bit x of a segment's 456 (or of the header's 72 with seg -1) flipped in the symbols: the
 * high bit of a dibit flips both Gray bits, the low one the low bit */
static void flip(uint8_t *sym, int seg, int x)
{
    int pos = seg < 0 ? x : 72 + 456 * seg + x, k = s_lead + 53 + pos / 2;
    sym[k >> 2] ^= (pos & 1 ? 1 : 3) << (6 - 2 * (k & 3));
}

/* t distinct bits of segment j flipped */
static void flips(uint8_t *sym, int j, int t)
{
    int x[16];
    for (int i = 0; i < t; ++i) {
        x[i] = rn(456);
        for (int q = 0; q < i; ++q)
            if (x[q] == x[i]) --i;
    }
    for (int i = 0; i < t; ++i) flip(sym, j, x[i]);
}

/* the row entries (and padding copy) of carrier c in its segment j */
static uint64_t entry(const burst_t *b, int c, int j)
{ return 1ull << (2 * j + c < b->nrow ? 2 * j + c : b->nrow); }

/* Bit errors: up to 4 in a segment are corrected (check result 2, the frame as sent); 5 to 12 are
 * not, and the segment then counts as lost: the frame as with that segment gone (partial, half or
 * absent as its groups leave it); errors in the header change only the header */
static void test_bit_errors(void)
{
    static burst_t b;
    static uint8_t sym[2][SYMB];
    int n[2], fixed = 0, lost = 0;
    s_lead = DEMOD_LEAD;
    for (int cs = 0; cs < 2000; ++cs) {
        burst(&b);
        encode(&b, sym, n);
        int c = rn(2), ns = nseg(&b, c);
        if (!ns) continue;
        int j = rn(ns), t = 1 + rn(12), j2 = rn(ns), t2 = rn(5);
        flips(sym[c], j, t);
        if (j2 != j) flips(sym[c], j2, t2);
        else t2 = 0;
        uint32_t seg = 0x55555555u & ((1ull << 2 * ns) - 1);
        uint64_t l = 0;
        if (t > 4) seg &= ~(3u << 2 * j), l |= entry(&b, c, j), ++lost;
        else seg ^= 3u << 2 * j, ++fixed;
        if (t2) seg ^= 3u << 2 * j2;
        decode(&b, c, sym[c], n[c], 7, seg, ns, l, cs);
    }
    printf(
        "bit errors: %d segments corrected, %d rejected; outputs with one phase group filled in %ld (with layers %ld), "
        "both %ld\n",
        fixed, lost, s_one[0] + s_one[1], s_one[1], s_two);
    TEST_ASSERT_TRUE(s_one[0] && s_one[1] && s_two); /* each fill-in rule met */
    for (int cs = 0; cs < 200; ++cs) {               /* the header (no check of its own) */
        burst(&b);
        encode(&b, sym, n);
        for (int i = 0; i < 3; ++i) {
            int x = rn(72);
            flip(sym[0], -1, x), b.hdr[0][x >> 3] ^= 0x80 >> (x & 7);
        }
        int ns = nseg(&b, 0);
        decode(&b, 0, sym[0], n[0], 7, 0x55555555u & ((1ull << 2 * ns) - 1), ns, 0, cs);
    }
}

/* the BCH decode only where it is wanted: need 0 none, bit 2 every failing segment, bits 0 and 1
 * while output 0's stream (pcm_stream) or output 1's (L1) lacks a phase group on this carrier,
 * never for a segment in bits 8-23 */
static void test_bch_need(void)
{
    static burst_t b;
    static uint8_t sym[2][SYMB];
    int n[2], fixed = 0, kept = 0;
    s_lead = DEMOD_LEAD;
    for (int cs = 0; cs < 1500; ++cs) {
        burst(&b);
        encode(&b, sym, n);
        int c = rn(2), ns = nseg(&b, c);
        if (!ns) continue;
        int j = rn(ns);
        unsigned need = rn(5), st = rn(4), skip = !rn(4);
        flips(sym[c], j, 1 + rn(4));
        int lacks[2] = {0, 0}; /* the outputs' streams lack a group, segment j aside */
        for (int o = 0; o < 2; ++o) {
            int gs = 0;
            for (int i = c; i < b.nrow; i += 2)
                if (i != 2 * j + c && b.what[i].st == (int)(o ? PCM_L1 : st) && b.what[i].g >= 0)
                    gs |= 1 << b.what[i].g;
            lacks[o] = gs != 15;
        }
        int fix = !skip && (need & 4 || (need & 1 && lacks[0]) || (need & 2 && lacks[1]));
        uint32_t seg = 0x55555555u & ((1ull << 2 * ns) - 1);
        seg = fix ? seg ^ 3u << 2 * j : seg & ~(3u << 2 * j);
        fixed += fix, kept += !fix;
        uint8_t *s = malloc((n[c] + 3) / 4);
        memcpy(s, sym[c], (n[c] + 3) / 4);
        pcm_out_t r;
        pcm_stream = st;
        TEST_ASSERT_EQUAL_INT(1, pcm_decode(s, n[c], &r, need | (skip ? 1u << (8 + j) : 0)));
        snprintf(msg, sizeof(msg), "case %d carrier %d segment %d need %u stream %u skip %u", cs, c,
                 j, need, st, skip);
        TEST_ASSERT_EQUAL_HEX32_MESSAGE(seg, r.seg, msg);
        free(s);
        pcm_stream = PCM_L0;
    }
    printf("BCH by need: %d corrected, %d left failed\n", fixed, kept);
    TEST_ASSERT_TRUE(fixed > 300 && kept > 300);
}

/* a segment whose CRC-24 is wrong under a BCH code word that fits it: no correction to find, lost
 */
static void test_bad_crc(void)
{
    static burst_t b;
    static uint8_t p[2][ENC_BYTES], sym[SYMB];
    s_lead = DEMOD_LEAD;
    for (int cs = 0; cs < 300; ++cs) {
        burst(&b);
        enc_seg_t pad = {.id = b.pad_id, .e = b.pad_e};
        int nb[2];
        memcpy(pad.body, b.pad_body, 48);
        TEST_ASSERT_TRUE(enc_deal(b.row, b.nrow, b.pad ? &pad : NULL, b.hdr, p, nb));
        int c = rn(2), ns = nseg(&b, c);
        if (!ns) continue;
        int j = rn(ns);
        uint8_t *g = p[c] + 9 + ENC_SEG * j;
        g[50 + rn(2)] ^= 1 << rn(8); /* a CRC bit, then the BCH bits again */
        uint64_t r = enc_rem(g, 420, 0x1CC2B989A1ull, 36);
        for (int i = 0; i < 36; ++i) enc_put(g, 420 + i, r >> (35 - i) & 1);
        int n = enc_carrier(sym, s_lead, p[c], nb[c]);
        decode(&b, c, sym, n, 7, 0x55555555u & ((1ull << 2 * ns) - 1) & ~(3u << 2 * j), ns,
               entry(&b, c, j), cs);
    }
}

/* the burst cut short anywhere (at and around every segment boundary, and inside the segments):
 * segments that end past the cut fail (a partial one with its ID and exponent in still counts in
 * nseg), the frame is what the whole ones leave; under 36 data symbols (or before the sync) no
 * frame */
static void test_truncated(void)
{
    static burst_t b;
    static uint8_t sym[2][SYMB];
    int n[2], cuts = 0;
    s_lead = DEMOD_LEAD;
    for (int cs = 0; cs < 60; ++cs) {
        burst(&b);
        encode(&b, sym, n);
        int c = rn(2), s0 = s_lead + 53, ns = nseg(&b, c);
        for (int m = s0 - 2; m <= n[c]; m += 1 + rn(9)) {
            int nd = m - s0, k = 0, whole = 0;
            if (nd < 36) {
                pcm_out_t r;
                uint8_t *s = malloc((m + 3) / 4 + !m);
                memcpy(s, sym[c], (m + 3) / 4);
                TEST_ASSERT_EQUAL_INT(0, pcm_decode(s, m, &r, 7));
                free(s);
                continue;
            }
            while (k < ns && 72 + 456 * k + 396 <= 2 * nd)
                whole += 72 + 456 * (k + 1) <= 2 * nd, ++k;
            uint64_t lost = 0;
            for (int j = whole; j < ns; ++j) lost |= entry(&b, c, j);
            decode(&b, c, sym[c], m, 7, 0x55555555u & ((1ull << 2 * whole) - 1), k, lost, cs);
            ++cuts;
        }
    }
    printf("truncated: %d cuts\n", cuts);
}

/* random symbols, with and without a sync word and header in front: no frame or one with every
 * segment failed, the fields in range; acq_decode no stream */
static void test_garbage(void)
{
    for (int cs = 0; cs < 3000; ++cs) {
        int n = rn(4) ? rn(4200) : rn(400), sy = rn(2) && n > 100;
        uint8_t *s = malloc((n + 3) / 4 + !n), *s2 = malloc((n + 3) / 4 + !n);
        for (int i = 0; i < (n + 3) / 4; ++i) s[i] = rnd();
        if (sy) {
            int at = rn(n - 99 < 100 ? n - 99 : 100);
            for (int k = 0; k < 20; ++k) enc_sym(s, at + 28 + k, k & 3);
        }
        memcpy(s2, s, (n + 3) / 4);
        pcm_out_t r;
        uint64_t h;
        int at;
        pcm_stream = rn(4);
        int ok = pcm_decode(s, n, &r, rn(8) | rnd() << 8);
        snprintf(msg, sizeof(msg), "case %d: %d symbols", cs, n);
        TEST_ASSERT_TRUE_MESSAGE(ok == 0 || ok == 1, msg);
        if (ok) {
            TEST_ASSERT_TRUE_MESSAGE(r.nseg <= 16, msg);
            TEST_ASSERT_EQUAL_HEX32_MESSAGE(0, r.seg, msg);
            TEST_ASSERT_EQUAL_INT_MESSAGE(0, r.present | r.has_pad | r.layers, msg);
        }
        TEST_ASSERT_TRUE_MESSAGE(acq_decode(s2, n, &h, &at) <= 0, msg);
        free(s), free(s2);
    }
    pcm_stream = PCM_L0;
}

/* insert a segment at row position pos (what: st -2, a segment the decode must not use) */
static void insert(burst_t *b, int pos, const uint8_t *body, unsigned id, unsigned e)
{
    memmove(b->row + pos + 1, b->row + pos, (b->nrow - pos) * sizeof(b->row[0]));
    memmove(b->what + pos + 1, b->what + pos, (b->nrow - pos) * sizeof(b->what[0]));
    memcpy(b->row[pos].body, body, 48), b->row[pos].id = id, b->row[pos].e = e & 15;
    b->what[pos] = (what_t){-2, -1, -1};
    b->pad = ++b->nrow & 1;
}

/* Segments the decode must leave alone, each in the row where the bar puts it or on the same
 * carrier as the one it imitates: a layer 0 or 1 with a wrong exponent field (the layers after it
 * not used either), a second segment of an ID later on the same carrier (the first wins), re-sent
 * copies (ID bit 5: audio 0x20-0x3b after their phase group, layers 0x24-0x3d after their layer,
 * the quiet IDs' copies 0x61-0x63 with the field raised by 4), the extra 0x70 with field 15 after
 * the layers (single-stream bursts), a quiet-form audio ID with field 3 */
static void test_foreign(void)
{
    static burst_t b;
    uint8_t body[48];
    int kinds[6] = {0};
    s_lead = DEMOD_LEAD;
    for (int cs = 0; cs < 4000; ++cs) {
        burst(&b);
        for (int x = 0; x < 1 && b.nrow < 2 * ENC_MAXSEG - 2;
             ++x) { /* one each: a later one could move an earlier one's
                     * original to the other carrier */
            int i = rn(b.nrow ? b.nrow : 1), kind = rn(6);
            for (int q = 0; q < 48; ++q) body[q] = rnd();
            if (!b.nrow) kind = 4;
            const what_t w = b.what[i];
            unsigned id = b.row[i].id, e = b.row[i].e;
            if (kind == 0 && w.k >= 0 && w.k < 2 &&
                w.st >= 0) { /* wrong field: this layer and those after it unused */
                b.row[i].e = (e + 1 + rn(15)) & 15, b.what[i].st = -2;
                for (int q = i + 1; q < b.nrow; ++q)
                    if (b.what[q].st == w.st && b.what[q].k == 1) b.what[q].st = -2;
            } else if (kind == 1 && w.st >= 0 && i + 2 <= b.nrow)
                insert(&b, i + 2 + 2 * rn((b.nrow - i) / 2), body, id, e);
            else if (kind == 2 && w.st >= 0 &&
                     !(id & 0x60)) { /* a re-sent copy after its group or layer */
                int q = i;
                while (q < b.nrow && (w.g >= 0 ? b.what[q].g == w.g : b.what[q].k == w.k)) ++q;
                if (id == 0x00 && b.pad_id != 0x20) continue;
                insert(&b, q, id ? body : b.pad_body, id | 0x20,
                       id ? e : b.pad_e); /* 0x20: the padding copy's content */
                if (!id) b.what[q].st = -3;
            } else if (kind == 3 && w.st >= 0 && (id & 0x63) > 0x60)
                insert(&b, i + 1, body, id, e + 4);
            else if (kind == 4) insert(&b, b.nrow, body, 0x70, 15);
            else if (kind == 5) insert(&b, rn(b.nrow + 1), body, SID[rn(4)] | rn(4) | 0x60, 3);
            else continue;
            ++kinds[kind];
        }
        enc_hdr(b.hdr, nseg(&b, 0)); /* the count with the foreign segments */
        verify(&b, cs);
    }
    printf(
        "foreign segments: wrong layer field %d, duplicates %d, re-sent %d, quiet copies %d, 0x70/15 %d, quiet "
        "field 3 %d\n",
        kinds[0], kinds[1], kinds[2], kinds[3], kinds[4], kinds[5]);
}

/* 0 to 20 segments on a carrier: at most 16 decoded (PCM_MAX_SYM), every buffer read inside its
 * symbols */
static void test_count(void)
{
    static uint8_t p[9 + ENC_SEG * 20], sym[ENC_SYM(DEMOD_LEAD, 9 + ENC_SEG * 20) / 4 + 2];
    for (int ns = 0; ns <= 20; ++ns) {
        for (int i = 0; i < 9; ++i) p[i] = rnd();
        for (int j = 0; j < ns; ++j) {
            enc_seg_t g = {.id = SID[rn(4)] | rn(4), .e = rnd()};
            for (int i = 0; i < 48; ++i) g.body[i] = rnd();
            enc_seg(p + 9 + ENC_SEG * j, &g);
        }
        int n = enc_carrier(sym, DEMOD_LEAD, p, 9 + ENC_SEG * ns), m = ns < 16 ? ns : 16;
        uint8_t *s = malloc((n + 3) / 4);
        memcpy(s, sym, (n + 3) / 4);
        pcm_out_t r;
        TEST_ASSERT_EQUAL_INT(1, pcm_decode(s, n, &r, 7));
        TEST_ASSERT_EQUAL_INT(m, r.nseg);
        TEST_ASSERT_EQUAL_HEX32(0x55555555u & ((1ull << 2 * m) - 1), r.seg);
        free(s);
    }
}

#include "../firmware/main/gate_rules.h"
#include "mod.h"
enum { T0 = 800, START = T0 + DEMOD_LEAD * 16 / 3, CUT = START + PCM_CUT + TAIL };

static void modulate2(const uint8_t *s0, int n0, const uint8_t *s1, int n1, uint8_t *iq, int len)
{
    mod_iq((const uint8_t *const[2]){s0, s1}, (const int[2]){n0, n1}, T0, s1 ? 3.5 : 5, NULL, iq,
           len);
}

/* n symbols (from DEMOD_LEAD before the burst) as 4-bit IQ, pi/4-DQPSK, symbol 0 at sample T0, the
 * carrier at -620 kHz, rms about 5 LSB, len samples (the early cut: CUT); modulate2 with two: the
 * second 2 MHz above */
static void modulate(const uint8_t *sym, int n, uint8_t *iq, int len)
{ modulate2(sym, n, NULL, 0, iq, len); }

/* The early cut and pcm_reach as the send task runs them (pipeline.c), on encoded bursts: each
 * carrier modulated, cut at PCM_CUT + TAIL, the main pass to PCM_END, then the played stream's
 * layers 0 and 1 reached among segments 8-11 at a random spare time. The frame (output 0) must
 * equal the decode of the whole carrier's symbols, layers included where they are on this carrier;
 * with less than REACH_US(k) spare for the k layers its shift brings that the main pass does not
 * hold (a carrier with one or two streams holds them in its first 8 segments), the decode of the
 * main pass alone and pcm_layskip counted once. The work buffer starts with another burst's symbols
 * at the same alignment (the carrier demodulated last and not decoded): segments the reach skipped
 * must not be taken from it. Counts: layers at the index reach_at predicts, found by the scan,
 * skipped for the deadline */
static void test_reach(void)
{
    static burst_t b, b2;
    static uint8_t sym[2][SYMB], sym2[2][SYMB], s[SYMB], iq[CUT];
    static uint16_t work[CUT * 3 / 16 + 16];
    static demod_t d;
    int n[2], n2[2], at = 0, scan = 0, late = 0, frames = 0, lay = 0;
    s_lead = DEMOD_LEAD;
    for (int cs = 0; cs < 500; ++cs) {
        s_loud = 1, burst(&b), burst(&b2), s_loud = 0;
        encode(&b, sym, n);
        int c = rn(2);
        unsigned st = rn(4);
        for (int i = c; i < b.nrow && rn(4); i += 2) /* mostly a stream this carrier holds */
            if (b.what[i].g == 0) st = b.what[i].st;
        int spare = rn(4) ? REACH_US(2) + rn(500)
                          : REACH_US(0) + rn(REACH_US(2) - REACH_US(0)); /* mostly in time */
        for (int k = 0; k < DEMOD_LEAD; ++k) enc_sym(sym[c], k, rn(4));  /* the lead-in: noise */
        modulate(sym[c], n[c], iq, CUT);
        pcm_out_t r, o;
        pcm_stream = st, pcm_layers = true;
        memcpy(s, sym[c], sizeof(s));
        TEST_ASSERT_EQUAL_INT(1, pcm_decode(s, n[c], &r, 1));
        demod_out_t od;
        uint32_t sk, ls = pcm_layskip;
        demod_begin(&d, iq, START, -620000, 0, 0, work);
        int m0 = demod_feed(&d, CUT, START + PCM_END, 1, &od), m, p = acq_sync((uint8_t *)work, m0);
        TEST_ASSERT_TRUE(m0 > 0 && p >= 0);
        s_lead = p - 28, encode(&b2, sym2, n2),
        s_lead = DEMOD_LEAD; /* the other burst at the demodulator's alignment */
        memcpy(work, sym2[c ^ 1], sizeof(sym2[0]));
        demod_begin(&d, iq, START, -620000, 0, 0, work);
        TEST_ASSERT_EQUAL_INT(m0, demod_feed(&d, CUT, START + PCM_END, 1, &od));
        /* the layers the reach fetches: those due (the shift of the stream's g0 in the main pass,
         * else both) that the main pass's whole segments (up to 8) do not hold */
        int k0 = (m0 - p - 25 - 36) / 228, a0 = -1, want = 0, due;
        k0 = k0 < 8 ? k0 : 8;
        for (int i = c; i < 2 * k0 && i < b.nrow && a0 < 0; i += 2)
            if (b.what[i].st == (int)st && b.what[i].g == 0) a0 = i;
        due = a0 < 0 ? 2 : (b.st[st].s >= 1) + (b.st[st].s >= 3), want = (1 << due) - 1;
        for (int i = c; i < 2 * k0 && i < b.nrow; i += 2)
            if (b.what[i].st == (int)st && b.what[i].k >= 0 && b.what[i].k < 2)
                want &= ~(1 << b.what[i].k);
        int skip = want && spare < REACH_US(__builtin_popcount(want));
        for (int i = c; i < b.nrow; i += 2) /* where this carrier's layers of the stream are */
            if (b.what[i].st == (int)st && b.what[i].k >= 0 && b.what[i].k < 2 && i / 2 >= k0 &&
                i / 2 < 12)
                ++*(i / 2 == reach_at(st, b.what[i].k) ? &at : &scan);
        m = pcm_reach(&d, CUT, m0, 1, &sk, spare);
        snprintf(msg, sizeof(msg), "case %d carrier %d stream %u spare %d due %d", cs, c, st, spare,
                 due);
        /* a carrier of under 8 segments: the main pass reads noise IDs after it, which may drop
         * futile layer probes */
        if (nseg(&b, c) >= 8) TEST_ASSERT_EQUAL_UINT32_MESSAGE(ls + skip, pcm_layskip, msg);
        else skip = pcm_layskip != ls;
        if (skip) { /* nothing past the main pass: its symbols alone */
            TEST_ASSERT_TRUE_MESSAGE(m == m0 && !sk, msg);
            memcpy(s, sym[c], sizeof(s));
            TEST_ASSERT_EQUAL_INT(1, pcm_decode(s, m0, &r, 1));
        }
        TEST_ASSERT_EQUAL_INT_MESSAGE(1, pcm_decode((uint8_t *)work, m, &o, 1 | sk << 8), msg);
        TEST_ASSERT_EQUAL_INT_MESSAGE(r.present & 1, o.present & 1, msg);
        TEST_ASSERT_EQUAL_INT_MESSAGE(r.layers & 5, o.layers & 5, msg);
        TEST_ASSERT_EQUAL_INT16_ARRAY_MESSAGE(r.pcm[0], o.pcm[0], 192, msg);
        late += skip, frames += o.present & 1, lay += o.layers & 1;
    }
    printf(
        "reach: 500 carriers, %d frames, %d with layers; layers at the predicted index %d, elsewhere in 8-11 %d; "
        "%d skipped for the deadline\n",
        frames, lay, at, scan, late);
    TEST_ASSERT_TRUE(lay > 100 && at > 100 && scan > 10 && late > 20);
    pcm_stream = PCM_L0;
}

/* hq (need bits 2 and 3: layers 2 and 3): the burst cut whole, the main pass to PCM_END as before,
 * then pcm_reach also fetches the played stream's layers 2 and 3 anywhere up to the last segment.
 * With ample spare time the frame, its layers and the layer 2 and 3 segments of output 0's stream
 * (lx, l23) must equal the decode of the whole carrier's symbols, the work buffer starting with
 * another burst's symbols as in test_reach. With spare for layers 0 and 1 only, layers 2 and 3 are
 * dropped and the frame keeps layers 0 and 1 (nothing counted in pcm_layskip). With layer 2 alone
 * awaited (the frame two before at s = 5 or 6, need bit 2 without bit 3) the same spare fetches it
 * wherever the bar sent it: it costs one segment, not two. With no spare at all (the push deadline
 * passed) the reach fetches nothing and marks the awaited layers 2 and 3 dropped for the deadline
 * (skip bits 26 and 27); after the decode, pcm_other on the same carrier's demodulator (the send
 * task's fetch after the push) must bring exactly the whole decode's layer 2 and 3 segments, which
 * the old deadline left out */
static void test_reach_hq(void)
{
    enum { LEN = START + (ENC_SYM(0, ENC_BYTES) + 60) * 16 / 3 };
    static burst_t b, b2;
    static uint8_t sym[2][SYMB], sym2[2][SYMB], s[SYMB], iq[LEN];
    static uint16_t work[LEN * 3 / 16 + 16];
    static demod_t d;
    int n[2], n2[2], frames = 0, l23 = 0, dropped = 0, l2 = 0, after = 0, alone = 0;
    s_lead = DEMOD_LEAD;
    for (int cs = 0; cs < 300; ++cs) {
        s_loud = 1, burst(&b), burst(&b2), s_loud = 0;
        encode(&b, sym, n);
        int c = rn(2), len = START + (n[c] - DEMOD_LEAD + 20) * 16 / 3;
        unsigned st = rn(4);
        for (int i = c; i < b.nrow && rn(4); i += 2)
            if (b.what[i].g == 0) st = b.what[i].st;
        for (int k = 0; k < DEMOD_LEAD; ++k) enc_sym(sym[c], k, rn(4));
        modulate(sym[c], n[c], iq, len);
        pcm_out_t r, o;
        pcm_stream = st, pcm_layers = true;
        memcpy(s, sym[c], sizeof(s));
        TEST_ASSERT_EQUAL_INT(1, pcm_decode(s, n[c], &r, 1));
        demod_out_t od;
        uint32_t sk, ls = pcm_layskip;
        demod_begin(&d, iq, START, -620000, 0, 0, work);
        int m0 = demod_feed(&d, len, START + PCM_END, 1, &od), p = acq_sync((uint8_t *)work, m0);
        TEST_ASSERT_TRUE(m0 > 0 && p >= 0);
        s_lead = p - 28, encode(&b2, sym2, n2), s_lead = DEMOD_LEAD;
        memcpy(work, sym2[c ^ 1], sizeof(sym2[0]));
        demod_begin(&d, iq, START, -620000, 0, 0, work);
        TEST_ASSERT_EQUAL_INT(m0, demod_feed(&d, len, START + PCM_END, 1, &od));
        int m = pcm_reach(&d, len, m0, 13, &sk, REACH_US(4));
        snprintf(msg, sizeof(msg), "case %d carrier %d stream %u", cs, c, st);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(ls, pcm_layskip, msg);
        TEST_ASSERT_EQUAL_INT_MESSAGE(1, pcm_decode((uint8_t *)work, m, &o, 1 | sk << 8), msg);
        TEST_ASSERT_EQUAL_INT_MESSAGE(r.present & 1, o.present & 1, msg);
        TEST_ASSERT_EQUAL_INT_MESSAGE(r.layers & 5, o.layers & 5, msg);
        TEST_ASSERT_EQUAL_INT_MESSAGE(r.ex[0], o.ex[0], msg);
        TEST_ASSERT_EQUAL_INT16_ARRAY_MESSAGE(r.pcm[0], o.pcm[0], 192, msg);
        for (int k = 0; k < 2; ++k) {
            TEST_ASSERT_EQUAL_INT_MESSAGE(r.lx[0][k], o.lx[0][k], msg);
            if (r.lx[0][k] != 0xff)
                TEST_ASSERT_EQUAL_UINT8_ARRAY_MESSAGE(r.l23[0][k], o.l23[0][k], 48, msg), ++l23;
        }
        frames += o.present & 1;
        /* spare for layers 0 and 1 only (at most 2 segments): layer 3 goes first (layer 2 needs 0.5
         * ms less, so it fits beside them), never the frame's own */
        memcpy(work, sym2[c ^ 1], sizeof(sym2[0]));
        demod_begin(&d, iq, START, -620000, 0, 0, work);
        TEST_ASSERT_EQUAL_INT(m0, demod_feed(&d, len, START + PCM_END, 1, &od));
        m = pcm_reach(&d, len, m0, 13, &sk, REACH_US(2));
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(ls, pcm_layskip, msg);
        TEST_ASSERT_EQUAL_INT_MESSAGE(1, pcm_decode((uint8_t *)work, m, &o, 1 | sk << 8), msg);
        TEST_ASSERT_EQUAL_INT_MESSAGE(r.layers & 5, o.layers & 5, msg);
        TEST_ASSERT_EQUAL_INT16_ARRAY_MESSAGE(r.pcm[0], o.pcm[0], 192, msg);
        TEST_ASSERT_EQUAL_INT_MESSAGE(r.lx[0][0], o.lx[0][0], msg);
        if (o.lx[0][1] != 0xff) TEST_ASSERT_EQUAL_INT_MESSAGE(r.lx[0][1], o.lx[0][1], msg);
        l2 += r.lx[0][0] != 0xff, dropped += r.lx[0][1] != 0xff && o.lx[0][1] == 0xff;
        /* layer 2 alone awaited (need 5), the same spare: layer 2 fetched wherever it was sent,
         * nothing dropped */
        memcpy(work, sym2[c ^ 1], sizeof(sym2[0]));
        demod_begin(&d, iq, START, -620000, 0, 0, work);
        TEST_ASSERT_EQUAL_INT(m0, demod_feed(&d, len, START + PCM_END, 1, &od));
        m = pcm_reach(&d, len, m0, 5, &sk, REACH_US(2));
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, sk >> 26, msg);
        TEST_ASSERT_EQUAL_INT_MESSAGE(1, pcm_decode((uint8_t *)work, m, &o, 1 | sk << 8), msg);
        TEST_ASSERT_EQUAL_INT_MESSAGE(r.layers & 5, o.layers & 5, msg);
        TEST_ASSERT_EQUAL_INT_MESSAGE(r.lx[0][0], o.lx[0][0], msg);
        if (r.lx[0][0] != 0xff)
            TEST_ASSERT_EQUAL_UINT8_ARRAY_MESSAGE(r.l23[0][0], o.l23[0][0], 48, msg), ++alone;
        /* no spare: layers 2 and 3 marked for the fetch after the push */
        memcpy(work, sym2[c ^ 1], sizeof(sym2[0]));
        demod_begin(&d, iq, START, -620000, 0, 0, work);
        TEST_ASSERT_EQUAL_INT(m0, demod_feed(&d, len, START + PCM_END, 1, &od));
        m = pcm_reach(&d, len, m0, 13, &sk, 0);
        TEST_ASSERT_EQUAL_INT_MESSAGE(m0, m, msg);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, sk & 0x3ffffff, msg);
        TEST_ASSERT_EQUAL_INT_MESSAGE(1, pcm_decode((uint8_t *)work, m, &o, 1), msg);
        unsigned main = (o.lx[0][0] != 0xff) | (o.lx[0][1] != 0xff)
                                                   << 1; /* in the main pass's 8 segments */
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(sk >> 26, (sk >> 26) & ~main, msg);
        pcm_other(&d, len, p, 1 | (sk >> 26) << 2, &o);
        for (int k = 0; k < 2; ++k) {
            TEST_ASSERT_EQUAL_INT_MESSAGE(r.lx[0][k], o.lx[0][k], msg);
            if (r.lx[0][k] != 0xff)
                TEST_ASSERT_EQUAL_UINT8_ARRAY_MESSAGE(r.l23[0][k], o.l23[0][k], 48, msg);
            after += r.lx[0][k] != 0xff && !(main >> k & 1);
        }
    }
    printf(
        "reach hq: 300 carriers, %d frames, %d layer 2 or 3 segments fetched; at the short spare %d layer 2 "
        "segments fetched, %d layer 3 dropped, %d layer 2 fetched alone; with no spare %d fetched after the "
        "decode\n",
        frames, l23, l2, dropped, alone, after);
    TEST_ASSERT_TRUE(l23 > 40 && l2 > 20 && dropped > 5 && alone > 20 && after > 30);
    pcm_stream = PCM_L0;
}

/* hq, layers 2 and 3 on the other carrier: both carriers on air (2 MHz apart), the burst cut whole,
 * one carrier's main pass, pcm_reach and pcm_decode, then pcm_other with the other carrier's head
 * on the first one's timing (demod_head, as pipeline.c) and the decoded work buffer. The frame must
 * equal the whole followed carrier's decode, and the layer 2 and 3 segments of the played stream
 * equal those of whichever carrier the bar dealt them to; without pcm_other only those on the
 * followed carrier come. The same for output 1 (need bit 1: L1's layers, pcm_other's second output)
 */
static void test_reach_other(void)
{
    enum { LEN = START + (ENC_SYM(0, ENC_BYTES) + 60) * 16 / 3 };
    static burst_t b;
    static uint8_t sym[2][SYMB], s[SYMB], iq[LEN];
    static uint16_t work[LEN * 3 / 16 + 16];
    static demod_t d, h;
    int n[2], here = 0, there = 0, without = 0, here1 = 0, there1 = 0;
    s_lead = DEMOD_LEAD;
    for (int cs = 0; cs < 200; ++cs) {
        s_loud = 1, burst(&b), s_loud = 0;
        encode(&b, sym, n);
        int c = rn(2), len = START + ((n[0] > n[1] ? n[0] : n[1]) - DEMOD_LEAD + 20) * 16 / 3;
        unsigned st = rn(4);
        for (int k = 0; k < DEMOD_LEAD; ++k) enc_sym(sym[0], k, rn(4)), enc_sym(sym[1], k, rn(4));
        modulate2(sym[0], n[0], sym[1], n[1], iq, len);
        pcm_out_t r[2], o;
        pcm_stream = st, pcm_layers = true;
        for (int k = 0; k < 2; ++k) memcpy(s, sym[k], sizeof(s)), pcm_decode(s, n[k], &r[k], 1);
        demod_out_t od;
        uint32_t sk;
        for (int with = 0; with < 4;
             ++with) { /* without, with pcm_other; then for output 1 (L1, need bit 1) */
            unsigned out = with >> 1, nd = out ? 2 : 1;
            memset(work, 0, sizeof(work));
            demod_begin(&d, iq, START, -620000 + 2000000 * c, 0, 0, work);
            int m0 = demod_feed(&d, len, START + PCM_END, 1, &od);
            TEST_ASSERT_TRUE(m0 > 0 && acq_sync((uint8_t *)work, m0) >= 0);
            int p = acq_sync((uint8_t *)work, m0),
                m = pcm_reach(&d, len, m0, nd | 12, &sk, REACH_US(4));
            snprintf(msg, sizeof(msg), "case %d carrier %d stream %u with %d", cs, c, st, with);
            TEST_ASSERT_EQUAL_INT_MESSAGE(
                1, pcm_decode((uint8_t *)work, m, &o, nd | (sk & 0xffff) << 8), msg);
            demod_head(&h, &d, -620000 + 2000000 * !c, work);
            if (with & 1 && sk >> 24) pcm_other(&h, len, p, nd | (sk >> 24) << 2, &o);
            if (!out) {
                TEST_ASSERT_EQUAL_INT_MESSAGE(r[c].present & 1, o.present & 1, msg);
                TEST_ASSERT_EQUAL_INT16_ARRAY_MESSAGE(r[c].pcm[0], o.pcm[0], 192, msg);
            }
            for (int k = 0; k < 2; ++k) {
                const pcm_out_t *q = r[c].lx[out][k] != 0xff ? &r[c] : &r[!c];
                if (!(with & 1) && q != &r[c]) {
                    without += !out && q->lx[out][k] != 0xff && o.lx[out][k] == 0xff;
                    continue;
                }
                TEST_ASSERT_EQUAL_INT_MESSAGE(q->lx[out][k], o.lx[out][k], msg);
                if (q->lx[out][k] != 0xff)
                    TEST_ASSERT_EQUAL_UINT8_ARRAY_MESSAGE(q->l23[out][k], o.l23[out][k], 48, msg),
                        ++*(q == &r[c] ? out ? &here1 : &here
                            : out      ? &there1
                                       : &there);
            }
        }
    }
    printf(
        "reach other: 200 bursts, layer 2 and 3 segments on the followed carrier %d, on the other %d (missed without "
        "pcm_other %d); for output 1 (L1) %d and %d\n",
        here / 2, there, without, here1 / 2, there1);
    TEST_ASSERT_TRUE(there > 20 && without == there && there1 > 10);
    pcm_stream = PCM_L0;
}

/* every exponent field at full scale: mantissas 127 (groups 0, 2: samples 4i, 4i+1) and -128
 * (groups 1, 3), layers 0 and 1 with the fields that push each sample outward (3 on the positive, 0
 * on the negative ones), then layers 2 and 3 the same way through pcm_hq_add where the shift has
 * them: every sample keeps its mantissa's sign (a sum past int16 that wrapped would flip it). With
 * the output's headroom s = 10 (plain field 2, the stream's loudest) reaches exactly 32767 and
 * -32768, 128 m 2^(s - 2) less one LSB on the positive side, unclipped, and s = 9 half of that; s
 * = 11 and 12 (fields 1 and 0) sit on the rails */
static void test_full_scale(void)
{
    for (unsigned e = 0; e < 16; ++e) {
        static uint8_t p[9 + ENC_SEG * 6], sym[ENC_SYM(DEMOD_LEAD, 9 + ENC_SEG * 6) / 4 + 2];
        memset(p, 0, 9);
        for (int g = 0; g < 6; ++g) {
            unsigned x = e + 8 + 2 * (g - 4);
            enc_seg_t q = {.id = g < 4 ? g : 0x04 | (g - 4) | (x >= 16 ? 0x60 : 0),
                           .e = g < 4 ? e : x & 15};
            memset(q.body, g < 4 ? g & 1 ? 0x80 : 0x7f : 0xf0, 48);
            enc_seg(p + 9 + ENC_SEG * g, &q);
        }
        int n = enc_carrier(sym, DEMOD_LEAD, p, sizeof(p)), s = 12 - (int)e;
        pcm_out_t r, f;
        pcm_stream = PCM_L0, pcm_layers = true;
        TEST_ASSERT_EQUAL_INT(1, pcm_decode(sym, n, &r, 1));
        TEST_ASSERT_EQUAL_INT(1, r.present & 1);
        unsigned done = 0;
        if (s >= 5) { /* layers 2 and 3 of the burst two frames on */
            TEST_ASSERT_EQUAL_INT(e, r.ex[0]);
            memset(&f, 0, sizeof(f)), memset(f.l23, 0xf0, sizeof(f.l23));
            f.lx[0][0] = e + 12, f.lx[0][1] = e + 14;
            done = pcm_hq_add(r.pcm[0], 1, r.ex[0], 0, &f, 0);
            TEST_ASSERT_EQUAL_INT(s >= 7 ? 3 : 1, done);
        }
        for (int i = 0; i < 192; ++i) {
            int pos = (i & 3) < 2, y = r.pcm[0][i];
            snprintf(msg, sizeof(msg), "exponent field %u (s %d, layers 2-3 %u): sample %d = %d", e,
                     s, done, i, y);
            TEST_ASSERT_TRUE_MESSAGE(pos ? y > 0 : y < 0, msg);
            if (s >= 9)
                TEST_ASSERT_EQUAL_INT_MESSAGE(pos ? (32768 >> (s < 10)) - 1 : -32768 >> (s < 10), y,
                                              msg);
        }
    }
}

/* The top of the exponent range (docs/PROTOCOL.md, Block floating point): plain fields 0 to 2 are
 * s = 12, 11, 10 (the centre's loudest dialogue reaches s = 10), field 3 s = 9 (the bass during
 * the LFE test tone), not s = -6..-7 at the bottom; the quiet IDs keep fields 0 to 2 as s = -4 to
 * -6, and every other field keeps s = 9 - ((e + 13) mod 16). Every field's shift and the layers
 * due with it (layer k at s >= 2k + 1), then L0 at fields 3 and 2 with its layers 0 and 1 (fields e
 * + 8 and e + 10) and without them: groups 0-3 with the mantissas 72, -128, 63 and -1, all layer
 * fields 0, then all 3, at the output's shift s - 2 (PCM_HEADROOM): nothing clips */
static void test_exp_top(void)
{
    TEST_ASSERT_EQUAL_INT(2, PCM_HEADROOM);
    for (unsigned v = 0; v < 19; ++v) {
        uint8_t g[57] = {[48] = v >= 16 ? 0x60 : 0x00, [49] = (v & 15) << 4};
        int s = v <= 2 ? 12 - (int)v : 9 - (int)(((v & 15) + 13) & 15);
        snprintf(msg, sizeof(msg), "exponent field %u%s", v & 15, v >= 16 ? " (quiet ID)" : "");
        TEST_ASSERT_EQUAL_INT_MESSAGE(2 - s, shift(g), msg); /* the output's shift, negated */
        TEST_ASSERT_EQUAL_INT_MESSAGE((s >= 1) + (s >= 3), layers_due(g), msg);
    }
    static const int8_t m[4] = {72, -128, 63, -1};
    static const int16_t want[2][3][4] = {
        /* [field 3, 2][layers off, fields 0, fields 3][group]: sample 4i + PHASE[g] */
        {{9280, -16320, 8128, -64},    /* s 9: m 128 + 64 */
         {9220, -16380, 8068, -124},   /* (16 m) 8 + 4 */
         {9340, -16260, 8188, -4}},    /* (16 m + 15) 8 + 4 */
        {{18560, -32640, 16256, -128}, /* s 10: m 256 + 128 */
         {18440, -32760, 16136, -248}, /* (16 m) 16 + 8 */
         {18680, -32520, 16376, -8}}}; /* (16 m + 15) 16 + 8 */
    for (int f = 0; f < 2; ++f)
        for (int v = 0; v < 3; ++v) {
            static uint8_t p[9 + ENC_SEG * 6], sym[ENC_SYM(DEMOD_LEAD, 9 + ENC_SEG * 6) / 4 + 2];
            unsigned e = 3 - f;
            memset(p, 0, 9);
            for (int g = 0; g < 6; ++g) {
                enc_seg_t q = {.id = g < 4 ? g : 0x04 | (g - 4),
                               .e = g < 4 ? e : e + 8 + 2 * (g - 4)};
                memset(q.body, g < 4 ? (uint8_t)m[g] : v == 2 ? 0xff : 0, 48);
                enc_seg(p + 9 + ENC_SEG * g, &q);
            }
            int n = enc_carrier(sym, DEMOD_LEAD, p, sizeof(p));
            pcm_out_t r;
            pcm_stream = PCM_L0, pcm_layers = v > 0;
            TEST_ASSERT_EQUAL_INT(1, pcm_decode(sym, n, &r, 1));
            TEST_ASSERT_EQUAL_INT(1, r.present & 1);
            TEST_ASSERT_EQUAL_INT(v > 0, r.layers & 1);
            TEST_ASSERT_EQUAL_INT(0, r.layers & 4); /* both layers due, both used */
            TEST_ASSERT_EQUAL_INT(v > 0 ? (int)e : 0xff, r.ex[0]);
            for (int g = 0; g < 4; ++g)
                for (int i = 0; i < 48; ++i) {
                    snprintf(msg, sizeof(msg), "field %u, layers %s: group %d sample %d", e,
                             v ? v == 1 ? "fields 0" : "fields 3" : "off", g, 4 * i + PHASE[g]);
                    TEST_ASSERT_EQUAL_INT_MESSAGE(want[f][v][g], r.pcm[0][4 * i + PHASE[g]], msg);
                }
        }
    /* the quiet form of field 2: s = -6, the output's shift -8, no layers due */
    static uint8_t p[9 + ENC_SEG * 4], sym[ENC_SYM(DEMOD_LEAD, 9 + ENC_SEG * 4) / 4 + 2];
    memset(p, 0, 9);
    for (int g = 0; g < 4; ++g) {
        enc_seg_t q = {.id = 0x60 | g, .e = 2};
        memset(q.body, (uint8_t)m[g], 48);
        enc_seg(p + 9 + ENC_SEG * g, &q);
    }
    int n = enc_carrier(sym, DEMOD_LEAD, p, sizeof(p));
    pcm_out_t r;
    pcm_layers = true;
    TEST_ASSERT_EQUAL_INT(1, pcm_decode(sym, n, &r, 1));
    TEST_ASSERT_EQUAL_INT(1, r.present & 1);
    TEST_ASSERT_EQUAL_INT(0, r.layers & 5);
    for (int g = 0; g < 4; ++g)
        for (int i = 0; i < 48; ++i)
            TEST_ASSERT_EQUAL_INT(enc_base(-8, m[g]), r.pcm[0][4 * i + PHASE[g]]);
    /* the round trip at s = 9 and 10 only: every stream, mantissas and layer fields at random and
     * at their extremes */
    static burst_t b;
    for (int cs = 0; cs < 200; ++cs) {
        memset(&b, 0, sizeof(b));
        for (int st = 0; st < 4; ++st)
            if (rn(4)) gen(&b.st[st], 9 + rn(2));
        b.side = 1;
        b.hdr[0][3] = 0xd9, b.hdr[0][4] = 0xb4;
        row(&b);
        enc_hdr(b.hdr, (b.nrow + b.pad) / 2);
        s_lead = DEMOD_LEAD;
        verify(&b, cs);
    }
}

/* The frame rule (pcm_whole): a frame without the played stream is the bar's silence only from a
 * burst that arrived whole. A lower carrier of n segments (IDs ids, field 8), header bits 38 to 40
 * as the bar sets them (bits 4, 3 and 0 of n), received up to k whole segments and q symbols of the
 * next (k = n: complete) with the gate's length that long plus ov us (on air 3 us under to 13 us
 * over); err: bits flipped in the fifth segment (more than the BCH decode corrects). hn: the
 * verified header's N, -1 none. Returns pcm_whole, *pr output 0's presence for stream st */
static int whole_of(const uint8_t *ids, int n, int k, int q, int ov, int err, unsigned st, bool cut,
                    int *pr, int hn)
{
    static uint8_t p[9 + ENC_SEG * 16], sym[ENC_SYM(DEMOD_LEAD, 9 + ENC_SEG * 16) / 4 + 2];
    memset(p, 0, 9), p[3] = 0xd9, p[4] = 0xb4 | (n >> 3 & 3), p[5] = (n & 1) << 7;
    for (int j = 0; j < n; ++j) {
        enc_seg_t g = {.id = ids[j], .e = 8};
        for (int i = 0; i < 48; ++i) g.body[i] = rnd();
        enc_seg(p + 9 + ENC_SEG * j, &g);
    }
    int all = enc_carrier(sym, DEMOD_LEAD, p, 9 + ENC_SEG * n),
        m = k >= n ? all : DEMOD_LEAD + 89 + 228 * k + q;
    s_lead = DEMOD_LEAD;
    if (err) flips(sym, 4, err);
    uint8_t *s = malloc((m + 3) / 4);
    memcpy(s, sym, (m + 3) / 4);
    pcm_out_t r;
    pcm_stream = st;
    TEST_ASSERT_EQUAL_INT(1, pcm_decode(s, m, &r, 7));
    free(s);
    pcm_stream = PCM_L0;
    *pr = r.present & 1;
    return pcm_whole(&r, (unsigned)((2 * (m - DEMOD_LEAD) + 1) / 3 + ov), cut, 0, hn);
}

static void test_whole(void)
{
    /* N = 6: U0 whole, then L0 groups 0 and 2 (a half frame), as a quiet passage or a test tone
     * sends it */
    static const uint8_t six[6] = {0x08, 0x09, 0x0a, 0x0b, 0x00, 0x02};
    /* N = 10: L1 and U0 whole, then L0 groups 0 and 2 */
    static const uint8_t ten[10] = {0x10, 0x11, 0x12, 0x13, 0x08, 0x09, 0x0a, 0x0b, 0x00, 0x02};
    int pr, ov[4] = {-5, 0, 5, 13};
    for (int i = 0; i < 4; ++i) {
        snprintf(msg, sizeof(msg), "gate %+d us", ov[i]);
        /* complete: L0 played (half frame); U1 not sent: silence */
        TEST_ASSERT_EQUAL_INT_MESSAGE(
            1, whole_of(six, 6, 6, 0, ov[i], 0, PCM_L0, false, &pr, -1) && pr, msg);
        TEST_ASSERT_EQUAL_INT_MESSAGE(
            1, whole_of(six, 6, 6, 0, ov[i], 0, PCM_U1, false, &pr, -1) && !pr, msg);
        /* N = 10 complete without U1: silence, though bit 39 is set */
        TEST_ASSERT_EQUAL_INT_MESSAGE(
            1, whole_of(ten, 10, 10, 0, ov[i], 0, PCM_U1, false, &pr, -1) && !pr, msg);
        /* the header-only burst (N = 0, 59 us): silence */
        TEST_ASSERT_EQUAL_INT_MESSAGE(
            1, whole_of(six, 0, 0, 0, ov[i], 0, PCM_L0, false, &pr, -1) && !pr, msg);
    }
    /* cut short after 4 of 6 (in segment 5, from 14 symbols in: the gate's length then is no whole
     * count), and at the end of segment 5 (bit 40, N bit 0, disagrees): L0 missing, a loss, not
     * silence */
    for (int q = 14; q < 228; ++q) {
        snprintf(msg, sizeof(msg), "N = 6 cut after 4 segments and %d symbols", q);
        TEST_ASSERT_EQUAL_INT_MESSAGE(0, whole_of(six, 6, 4, q, 5, 0, PCM_L0, false, &pr, -1) || pr,
                                      msg);
    }
    TEST_ASSERT_EQUAL_INT_MESSAGE(0, whole_of(six, 6, 5, 0, 5, 0, PCM_L0, false, &pr, -1) || pr,
                                  "N = 6 cut after 5");
    /* complete, but L0's group 0 segment failed: a loss */
    TEST_ASSERT_EQUAL_INT_MESSAGE(0, whole_of(six, 6, 6, 0, 5, 8, PCM_L0, false, &pr, -1) || pr,
                                  "N = 6, the fifth segment failed");
    /* N = 10 cut after 7, anywhere in segment 8 (bit 39 disagrees with 7): a loss */
    for (int q = 0; q < 228; q += 7) {
        snprintf(msg, sizeof(msg), "N = 10 cut after 7 segments and %d symbols", q);
        TEST_ASSERT_EQUAL_INT_MESSAGE(
            0, whole_of(ten, 10, 7, q, 5, 0, PCM_L0, false, &pr, -1) || pr, msg);
    }
    /* cut early by the gate past segment 8 (PCM modes): whole when the 8 passed and bit 39 is set
     */
    TEST_ASSERT_EQUAL_INT(1, whole_of(ten, 10, 9, 0, 5, 0, PCM_U1, true, &pr, -1) && !pr);
    TEST_ASSERT_EQUAL_INT(
        0, whole_of(six, 6, 6, 0, 5, 0, PCM_U1, true, &pr, -1)); /* bit 39 clear: no early cut */
    /* a verified header's N: N = 10 cut at the end of segment 8 (bits 39 and 40, N bits 3 and 0,
     * agree with 8, so unverified it passes as whole): a loss */
    for (int i = 0; i < 4; ++i) {
        TEST_ASSERT_EQUAL_INT(1, whole_of(ten, 10, 8, 0, ov[i], 0, PCM_U1, false, &pr, -1) && !pr);
        TEST_ASSERT_EQUAL_INT(0, whole_of(ten, 10, 8, 0, ov[i], 0, PCM_U1, false, &pr, 10));
        TEST_ASSERT_EQUAL_INT(1, whole_of(ten, 10, 10, 0, ov[i], 0, PCM_U1, false, &pr, 10) && !pr);
        TEST_ASSERT_EQUAL_INT(1, whole_of(six, 0, 0, 0, ov[i], 0, PCM_L0, false, &pr, 0) && !pr);
    }
    /* the length only cross-checks: a header N it does not give is no whole burst; the first 8 must
     * still pass */
    TEST_ASSERT_EQUAL_INT(0, whole_of(ten, 10, 10, 0, 5, 0, PCM_U1, false, &pr, 9));
    TEST_ASSERT_EQUAL_INT(0, whole_of(six, 6, 6, 0, 5, 8, PCM_L0, false, &pr, 6));
    /* cut early: whole with a header N of 8 or more, not with less */
    TEST_ASSERT_EQUAL_INT(1, whole_of(ten, 10, 9, 0, 5, 0, PCM_U1, true, &pr, 10) && !pr);
    TEST_ASSERT_EQUAL_INT(0, whole_of(ten, 10, 9, 0, 5, 0, PCM_U1, true, &pr, 6));
    /* N = 16 (count bit 4, lower bit 38, alone; L1, U0, L0 and copies, no U1): whole complete,
     * verified or not, and cut early; cut after 15 a loss */
    static const uint8_t sixteen[16] = {0x10, 0x11, 0x12, 0x13, 0x08, 0x09, 0x0a, 0x0b,
                                        0x00, 0x01, 0x02, 0x03, 0x10, 0x11, 0x12, 0x13};
    TEST_ASSERT_EQUAL_INT(1, whole_of(sixteen, 16, 16, 0, 5, 0, PCM_U1, false, &pr, -1) && !pr);
    TEST_ASSERT_EQUAL_INT(1, whole_of(sixteen, 16, 16, 0, 5, 0, PCM_U1, false, &pr, 16) && !pr);
    TEST_ASSERT_EQUAL_INT(1, whole_of(sixteen, 16, 9, 0, 5, 0, PCM_U1, true, &pr, -1) && !pr);
    TEST_ASSERT_EQUAL_INT(0, whole_of(sixteen, 16, 15, 0, 5, 0, PCM_U1, false, &pr, -1));
    /* lengths off every count: under the header-only burst's (59 us read as 19) and past 16
     * segments, verified or not; one segment short of a verified N above 8 (the short-ramp rule
     * takes N of 8 or less) */
    TEST_ASSERT_EQUAL_INT(0, whole_of(six, 0, 0, 0, -40, 0, PCM_L0, false, &pr, -1));
    TEST_ASSERT_EQUAL_INT(0, whole_of(sixteen, 16, 16, 0, 160, 0, PCM_U1, false, &pr, -1));
    TEST_ASSERT_EQUAL_INT(0, whole_of(sixteen, 16, 16, 0, 160, 0, PCM_U1, false, &pr, 16));
    TEST_ASSERT_EQUAL_INT(0, whole_of(ten, 10, 10, 0, -152, 0, PCM_U1, false, &pr, 10));
}

/* Two recorded track ends (left-front feed, car 1, PCM records): per burst the
 * lower carrier's N, whether it held L0, its segment results and the symbols demodulated, from
 * which the gate's length follows (len = (n - DEMOD_LEAD) * 2 / 3 us, within 3 us). The quiet L0
 * frames end and the L1-only ramp (N = 2, every segment passed) follows; its first burst was read
 * 20 and 32 us short, which made it a loss after audio and a concealed frame. With the verified
 * header's N each ramp burst is whole: silence, no conceal */
static void test_ramp_replay(void)
{
    static const struct {
        int nseg, l0, seg, n;
    } take[2][11] = {{{8, 1, 0x5555, 2108},
                      {5, 1, 0x155, 1338},
                      {6, 1, 0x555, 1511},
                      {5, 1, 0x155, 1349},
                      {4, 1, 0x55, 1019},
                      {4, 1, 0x55, 995},
                      {2, 0, 0x5, 611},
                      {2, 0, 0x5, 653},
                      {2, 0, 0x5, 623},
                      {2, 0, 0x5, 660},
                      {2, 0, 0x5, 636}},
                     {{8, 1, 0x5555, 2107},
                      {7, 1, 0x1555, 1799},
                      {5, 1, 0x155, 1284},
                      {5, 1, 0x155, 1278},
                      {4, 1, 0x55, 1080},
                      {2, 0, 0x5, 593},
                      {2, 0, 0x5, 647},
                      {2, 0, 0x5, 641},
                      {2, 0, 0x5, 641},
                      {2, 0, 0x5, 647},
                      {0, 0, 0, 196}}};
    for (int t = 0; t < 2; ++t) {
        int conceal = 0,
            prev = 0; /* i2s_out.c next_frame: a loss right after audio or a concealed frame */
        for (int i = 0; i < 11; ++i) {
            pcm_out_t o = {
                .nseg = take[t][i].nseg, .seg = take[t][i].seg, .present = take[t][i].l0};
            if (o.present) {
                prev = 1;
                continue;
            }
            unsigned len = (unsigned)((take[t][i].n - DEMOD_LEAD) * 2 / 3);
            bool w = pcm_whole(&o, len, false, 0, take[t][i].nseg);
            conceal += !w && prev, prev = !w && prev;
            snprintf(msg, sizeof(msg), "track end %d, burst %d (N = %d, %u us)", t, i, o.nseg, len);
            TEST_ASSERT_TRUE_MESSAGE(w, msg);
        }
        TEST_ASSERT_EQUAL_INT(0, conceal);
    }
    /* the same short length without a verified header stays a loss (it gives N = 1, which bit 40
     * contradicts), as does a verified N = 2 whose second segment failed */
    pcm_out_t o = {.nseg = 2, .seg = 0x5};
    TEST_ASSERT_FALSE(pcm_whole(&o, (593 - DEMOD_LEAD) * 2 / 3, false, 0, -1));
    o.seg = 0x1;
    TEST_ASSERT_FALSE(pcm_whole(&o, (593 - DEMOD_LEAD) * 2 / 3, false, 0, 2));
}

/* a bit of the header code word (enc_hdr in enc.h): bit b sits in symbol 48 + b / 4, upper carrier
 * first */
static void hflip(uint8_t sym[2][SYMB], int b)
{
    int k = s_lead + 48 + b / 4;
    sym[!(b >> 1 & 1)][k >> 2] ^= (b & 1 ? 1 : 3) << (6 - 2 * (k & 3));
}

/* The header checks over both carriers (hdr_check): random headers with their checks (enc_hdr) and
 * N 0-16, header only, at random lead-ins; 1-4 wrong bits of the 164 corrected (header and N as
 * sent), 5 rejected. The bar's all-zero power-up header (frame state 22102/23202, lower bits 40-71
 * 3f7727d5, upper 1d2a102e) passes, and as one receiver recorded it (the last symbol of each
 * carrier misread: 3f7727d4, 1d2a102c) is corrected in 2 bits */
static void test_header(void)
{
    static uint8_t sym[2][SYMB];
    uint8_t h[2][9], r[2][9];
    int cnt[6] = {0}, hn, n[2];
    for (int cs = 0; cs < 3000; ++cs) {
        for (int c = 0; c < 2; ++c)
            for (int i = 0; i < 9; ++i) h[c][i] = rnd();
        int nn = rn(17), t = cs % 6, x[5];
        enc_hdr(h, nn);
        s_lead = rn(LEAD + 120 - 20 - 28 + 1);
        for (int c = 0; c < 2; ++c) n[c] = enc_carrier(sym[c], s_lead, h[c], 9);
        for (int i = 0; i < t; ++i) {
            x[i] = rn(164);
            for (int q = 0; q < i; ++q)
                if (x[q] == x[i]) --i;
        }
        for (int i = 0; i < t; ++i) hflip(sym, x[i]);
        int k = hdr_check(sym[0], acq_sync(sym[0], n[0]), sym[1], acq_sync(sym[1], n[1]), r, &hn);
        snprintf(msg, sizeof(msg), "case %d: %d bits wrong, N %d", cs, t, nn);
        TEST_ASSERT_EQUAL_INT_MESSAGE(t <= 4 ? t : -1, k, msg);
        if (t <= 4) {
            TEST_ASSERT_EQUAL_MEMORY_MESSAGE(h, r, 18, msg);
            TEST_ASSERT_EQUAL_INT_MESSAGE(nn, hn, msg);
        }
        ++cnt[t];
    }
    printf(
        "header checks: %d bursts each with 0, 1, 2, 3, 4 bits wrong (corrected), %d with 5 (rejected)\n",
        cnt[0], cnt[5]);
    /* every N and group bits: N from the length byte (hdr_check) is the per-carrier gather (lower
     * bits 38, 39 N bits 4, 3; upper 40, 41 N bits 2, 1; lower 40 N bit 0), the group bits (the
     * receiver nibble's low two bits) lower bits 36-37; 2N = 32 is lower bit 38 alone */
    for (int v = 0; v < 17 * 4; ++v) {
        memset(h, 0, sizeof(h)), h[0][4] = (v & 3) << 2, enc_hdr(h, v >> 2);
        s_lead = DEMOD_LEAD;
        for (int c = 0; c < 2; ++c) n[c] = enc_carrier(sym[c], s_lead, h[c], 9);
        TEST_ASSERT_EQUAL_INT(
            0, hdr_check(sym[0], acq_sync(sym[0], n[0]), sym[1], acq_sync(sym[1], n[1]), r, &hn));
        TEST_ASSERT_EQUAL_INT(v >> 2, hn);
        TEST_ASSERT_EQUAL_INT(v >> 2, (r[0][4] & 3) << 3 | (r[1][5] >> 6 & 3) << 1 | r[0][5] >> 7);
        TEST_ASSERT_EQUAL_INT(v & 3, r[0][4] >> 2 & 3);
    }
    TEST_ASSERT_EQUAL_HEX8(0x02, r[0][4] & 0xf3); /* N = 16, the last case */
    static const uint32_t f[2][2] = {{0x3f7727d5, 0x1d2a102e}, {0x3f7727d4, 0x1d2a102c}};
    for (int v = 0; v < 2; ++v) {
        memset(h, 0, sizeof(h));
        for (int c = 0; c < 2; ++c)
            for (int i = 0; i < 4; ++i) h[c][5 + i] = f[v][c] >> (24 - 8 * i);
        s_lead = DEMOD_LEAD;
        for (int c = 0; c < 2; ++c) {
            n[c] = enc_carrier(sym[c], s_lead, h[c], 9);
            for (int k = 0; k < 5; ++k)
                enc_sym(sym[c], s_lead + 48 + k, (c ? "23202" : "22102")[k] - '0');
        }
        TEST_ASSERT_EQUAL_INT_MESSAGE(
            2 * v,
            hdr_check(sym[0], acq_sync(sym[0], n[0]), sym[1], acq_sync(sym[1], n[1]), r, &hn),
            v ? "power-up header as recorded" : "power-up header");
        TEST_ASSERT_EQUAL_HEX8(0xd5, r[0][8]);
        TEST_ASSERT_EQUAL_HEX8(0x2e, r[1][8]);
    }
    /* pcm_head and acq_decode on a U0 burst cut at every length, from a buffer of exactly its
     * symbols: no sync word (p < 0) or not the header's 20 symbols after it: -1; the header without
     * the whole of segment 0 (p + 25 + 264 symbols): 0, read no further; segment 0 whole: its
     * stream U, 2 */
    static uint8_t p[9 + ENC_SEG], s2[ENC_SYM(DEMOD_LEAD, 9 + ENC_SEG) / 4 + 2];
    enc_seg_t g = {.id = 0x08, .e = 8};
    memset(p, 0, 9), enc_seg(p + 9, &g);
    int all = enc_carrier(s2, DEMOD_LEAD, p, 9 + ENC_SEG), q = DEMOD_LEAD + 28, at;
    uint64_t x;
    TEST_ASSERT_EQUAL_INT(-1, pcm_head(s2, all, -1, &x));
    for (int m = 0; m <= all; ++m) {
        uint8_t *b = malloc((m + 3) / 4 + 1);
        memcpy(b, s2, (m + 3) / 4);
        snprintf(msg, sizeof(msg), "%d symbols", m);
        TEST_ASSERT_EQUAL_INT_MESSAGE(m < q + 45         ? -1
                                      : m < q + 25 + 264 ? 0
                                                         : 2,
                                      acq_decode(b, m, &x, &at), msg);
        if (m >= q + 45) TEST_ASSERT_EQUAL_INT_MESSAGE(q - 28, at, msg);
        free(b);
    }
}

int main(void)
{
    pcm_init(s_mem), demod_init();
    UNITY_BEGIN();
    RUN_TEST(test_roundtrip);
    RUN_TEST(test_bit_errors);
    RUN_TEST(test_bch_need);
    RUN_TEST(test_bad_crc);
    RUN_TEST(test_truncated);
    RUN_TEST(test_garbage);
    RUN_TEST(test_foreign);
    RUN_TEST(test_count);
    RUN_TEST(test_reach);
    RUN_TEST(test_reach_hq);
    RUN_TEST(test_reach_other);
    RUN_TEST(test_exp_top);
    RUN_TEST(test_full_scale);
    RUN_TEST(test_whole);
    RUN_TEST(test_ramp_replay);
    RUN_TEST(test_header);
    return UNITY_END();
}
