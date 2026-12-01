// SPDX-License-Identifier: GPL-3.0-only
/* Symbol records (OQSY, docs/CODE.md, Record formats; text and other records between them skipped,
 * each record's CRC-32 checked) through pcm.c, and the test encoder (enc.h) against them.
 * Arguments: record files (a reporter's run.bin, with an optional .txt header reference); none: the
 * synthetic stream of syn.h (the suite). Encoder: every segment that passes its checks re-encodes
 * (enc_seg) to the same 57 bytes, and the carrier re-encoded from the decoded header and segments
 * (enc_carrier) equals the record's symbols in every segment that passed, in at most as many
 * symbols as bits the BCH decode corrected in the others. Header checks (hdr_check) on every burst
 * with both carriers (consecutive records of the two carriers, starts within 20 us): at least 99.9
 * % of those with the bar's constant header bits pass, and against a reference (syn.h's syn_hdr, or
 * a .txt argument: per burst the record pair, the CRC-24 and BCH results as received, N and the
 * bits wrong), the same burst pairs, results, N and corrections. Unity (ESP-IDF's copy). */
#define DEMOD_HOST
#include "../firmware/main/acq_rules.c"
#undef LEAD /* demod.c defines its own, the same 96 symbols */
#include "../firmware/main/demod.c"
#include "../firmware/main/pcm.c"
#include "enc.h"
#include "syn.h"
#include <stdio.h>
#include <stdlib.h>
#include "unity.h"

static int s_argc;
static char **s_argv;
static char msg[512];

static uint32_t rd(const uint8_t *p, int n)
{
    uint32_t v = 0;
    while (n--) v = v << 8 | p[n];
    return v;
}

static uint32_t crc32(const uint8_t *p, int n) /* zlib's, as esp_rom_crc32_le(0, ...) */
{
    uint32_t c = ~0u;
    while (n--) {
        c ^= *p++;
        for (int k = 0; k < 8; ++k) c = c >> 1 ^ (0xEDB88320u & -(c & 1));
    }
    return ~c;
}

typedef struct {
    uint32_t seq;
    uint64_t t_us;
    int n, car;
    const uint8_t *sym;
} rec_t;

/* every symbol record of the files given (none: the synthetic stream, syn.h), in order, to f */
static long each(void (*f)(const rec_t *))
{
    long nrec = 0;
    for (int a = 1; a < (s_argc > 1 ? s_argc : 3); ++a) {
        uint8_t *b = s_argc > 1 ? NULL : syn_buf[a - 1];
        long len = s_argc > 1 ? 0 : syn_len[a - 1];
        if (!b) {
            FILE *fp = fopen(s_argv[a], "rb");
            TEST_ASSERT_NOT_NULL_MESSAGE(fp, s_argv[a]);
            fseek(fp, 0, SEEK_END);
            len = ftell(fp);
            rewind(fp);
            b = malloc(len + 4);
            TEST_ASSERT_EQUAL_INT64(len, (long)fread(b, 1, len, fp));
            fclose(fp);
        }
        for (long i = 0; i + 28 <= len; ++i) {
            if (memcmp(b + i, "OQSY", 4)) continue;
            int n = rd(b + i + 16, 2), nb = (n + 3) / 4;
            if (b[i + 18] > 1 || i + 28 + nb > len || crc32(b + i + 28, nb) != rd(b + i + 24, 4))
                continue;
            rec_t r = {rd(b + i + 4, 4), rd(b + i + 8, 4) | (uint64_t)rd(b + i + 12, 4) << 32, n,
                       b[i + 18], b + i + 28};
            f(&r), ++nrec;
            i += 27 + nb;
        }
        if (s_argc > 1) free(b);
    }
    return nrec;
}

/* ---- the header checks over both carriers ---- */

static FILE *s_ref;
static long s_hp[6]; /* pairs, with the bar's constant header bits, of those passed as received,
                        corrected, failed; reference lines */
static rec_t s_hprev;
static uint8_t s_hsym[8192 / 4 + 8];
static char s_hfirst[400];

static void hdr_pair(const rec_t *r)
{
    rec_t q = s_hprev, *p = &q;
    if (!p->sym || p->car == r->car || llabs((long long)(r->t_us - p->t_us)) >= 20) {
        s_hprev = *r;
        memcpy(s_hsym, r->sym, (r->n + 3) / 4), s_hprev.sym = s_hsym;
        return;
    }
    s_hprev.sym = NULL;
    const rec_t *lo = p->car ? r : p, *up = p->car ? p : r;
    int pl = acq_sync(lo->sym, lo->n), pu = acq_sync(up->sym, up->n), n, at;
    if (pl < 0 || pu < 0 || pl + 61 > lo->n || pu + 61 > up->n) return;
    uint8_t hdr[2][9];
    uint64_t hl, hu;
    int k = hdr_check(lo->sym, pl, up->sym, pu, hdr, &n);
    acq_decode(lo->sym, lo->n, &hl, &at), acq_decode(up->sym, up->n, &hu, &at);
    ++s_hp[0];
    if (!((hl ^ 0x000203d9b0ull) & s_mask[0]) && !((hu ^ 0x804003c030ull) & s_mask[1]))
        ++s_hp[1], ++s_hp[k < 0 ? 4 : k ? 3 : 2];
    unsigned sl, su;
    int crc, bch, rn, fix;
    if (!s_ref || fscanf(s_ref, "%u %u %d %d %d %d", &sl, &su, &crc, &bch, &rn, &fix) != 6) return;
    ++s_hp[5];
    bool ok = sl == lo->seq && su == up->seq && (crc && bch) == !k && (k || n == rn) &&
              (fix > 0   ? k == fix
               : fix < 0 ? k < 0 || k > 2
                         : true);
    if (!ok && !s_hfirst[0])
        snprintf(s_hfirst, sizeof(s_hfirst),
                 "seq %u/%u: hdr_check %d N %d, reference seq %u/%u checks %d %d N %d fix %d",
                 lo->seq, up->seq, k, n, sl, su, crc, bch, rn, fix);
}

static void test_header(void)
{
    for (int a = 1; a < s_argc; ++a)
        if (strstr(s_argv[a], ".txt")) s_ref = fopen(s_argv[a], "r");
    if (s_argc == 1) s_ref = fmemopen(syn_hdr, strlen(syn_hdr), "r");
    each(hdr_pair);
    printf(
        "header checks: %ld bursts with both carriers, %ld with the header constants: passed %ld, corrected %ld, failed %ld "
        "(%.4f %% pass); %ld against the reference%s%s\n",
        s_hp[0], s_hp[1], s_hp[2], s_hp[3], s_hp[4],
        s_hp[1] ? 100.0 * (s_hp[2] + s_hp[3]) / s_hp[1] : 0.0, s_hp[5],
        s_hfirst[0] ? ", first differing: " : "", s_hfirst);
    TEST_ASSERT_EQUAL_STRING_MESSAGE("", s_hfirst, s_hfirst);
    TEST_ASSERT_TRUE_MESSAGE(s_hp[1] && (s_hp[2] + s_hp[3]) * 1000 >= s_hp[1] * 999,
                             "under 99.9 % of the headers pass");
    if (s_ref) {
        unsigned x;
        TEST_ASSERT_TRUE_MESSAGE(s_hp[5] >= 120 && fscanf(s_ref, "%u", &x) != 1,
                                 "reference lines left or too few");
        fclose(s_ref);
    }
}

static int sym_at(const uint8_t *s, int k) { return s[k >> 2] >> (6 - 2 * (k & 3)) & 3; }

static uint16_t s_mem[PCM_MEM / 2];
static long s_seg[3], s_bad_seg, s_bad_sym, s_fixed_sym, s_fixed_bits, s_frames, s_pre[2];

static void enc_check(const rec_t *r)
{
    static uint8_t s[8192 / 4 + 8], e[8192 / 4 + 8];
    pcm_out_t o;
    memcpy(s, r->sym, (r->n + 3) / 4), s[(r->n + 3) / 4] = 0;
    int p = acq_sync(s, r->n);
    if (!pcm_decode(s, r->n, &o, 7)) return;
    ++s_frames;
    int lead = p - 28, m = 0, ne;
    while (m < o.nseg && o.seg >> 2 * m & 3)
        ++m; /* the whole segments up to the first failing one */
    for (int k = 0; k < o.nseg; ++k) {
        int c = o.seg >> 2 * k & 3;
        ++s_seg[c];
        if (c != 1) continue;
        uint8_t q[ENC_SEG];
        enc_seg_t g;
        memcpy(g.body, s + 9 + SEG * k, 48), g.id = s[9 + SEG * k + 48],
                                             g.e = s[9 + SEG * k + 49] >> 4;
        enc_seg(q, &g);
        s_bad_seg += memcmp(q, s + 9 + SEG * k, ENC_SEG) != 0;
    }
    ne = enc_carrier(e, lead, s,
                     9 + SEG * m); /* the header and the segments before the first failing one */
    for (int k = 0; k < m; ++k) {
        int d = 0, a = p + 25 + 36 + 228 * k;
        for (int t = a; t < a + 228 && t < ne; ++t) d += sym_at(e, t) != sym_at(r->sym, t);
        if ((o.seg >> 2 * k & 3) == 1) s_bad_sym += d;
        else {
            /* the bits corrected: the plain bytes against the descrambled record, re-derived from
             * the symbols */
            int bits = 0;
            for (int t = a; t < a + 228; ++t) {
                int x = sym_at(e, t) ^ sym_at(r->sym, t);
                bits += (x ^ x >> 1) == 3 ? 2 : (x ^ x >> 1) != 0;
            }
            s_fixed_sym += d, s_fixed_bits += bits;
            snprintf(msg, sizeof(msg),
                     "seq %u carrier %d segment %d: %d symbols differ after the BCH decode", r->seq,
                     r->car, k, d);
            TEST_ASSERT_TRUE_MESSAGE(d <= 4 && bits <= 4, msg);
        }
    }
    /* preamble and sync, from symbol 0 of a record that starts inside the preamble (lead < 0) */
    for (int t = lead < 0 ? -lead : 0; t < 48; ++t)
        s_pre[0] += sym_at(e, lead + t) != sym_at(r->sym, lead + t), ++s_pre[1];
}

/* ---- invariants of the decode ---- */

static int field(const uint8_t *g) { return g[49] >> 4; }
static int quietid(unsigned id) { return (id & 0x60) == 0x60; }
/* audio (pcm.c's audio()): bit 7 and 2 clear, bits 5 and 6 neither, or both with field 0-2 */
static int is_audio(const uint8_t *g)
{
    unsigned id = g[48];
    return !(id & 0x84) && (!(id & 0x60) || (quietid(id) && field(g) <= 2));
}
static int is_layer(const uint8_t *g)
{
    unsigned id = g[48];
    return (id & 0x84) == 0x04 && (!(id & 0x60) || quietid(id));
}
static int is_pad(const uint8_t *g)
{ return g[48] == 0x20 || (g[48] == 0x60 && field(g) >= 4 && field(g) <= 7); }
static int xfield(const uint8_t *g) { return field(g) + (quietid(g[48]) ? 16 : 0); }
static int sh_of(const uint8_t *g) { return 12 - xfield(g); } /* s, positive loud */
static const unsigned SID[4] = {0x00, 0x10, 0x08, 0x18};      /* PCM_L0, PCM_L1, PCM_U0, PCM_U1 */

typedef struct {
    uint64_t t;
    int nseg, used;
    uint32_t seg;
    uint8_t p[9 + SEG * 16];
} car_t;

static int pass(const car_t *c, int k) { return c->seg >> 2 * k & 3; }
static const uint8_t *sg(const car_t *c, int k) { return c->p + 9 + SEG * k; }

/* the first passing segment of stream st that is audio of group g (k < 0) or layer k, -1 none */
static int find(const car_t *c, unsigned st, int g, int k)
{
    for (int j = 0; j < c->nseg; ++j) {
        const uint8_t *x = sg(c, j);
        if (pass(c, j) && (x[48] & 0x18) == SID[st] &&
            (k < 0 ? is_audio(x) && (x[48] & 3) == g : is_layer(x) && (x[48] & 3) == k))
            return j;
    }
    return -1;
}

static long s_out[4], s_bad_out, s_cls[7], s_half[2], s_split[4][2];
static char s_first[3][400];

/* output o of a decode (pcm_stream st, need 7) against the rule applied to the plain segments:
 * present (four groups, or groups 0 and 2: half, with one of 1 and 3 filled in by enc_fill), the
 * samples (layers 0 and 1 with the field the rule names, the first passing one of an ID), the
 * layers bits */
static void out_check(const car_t *c, const pcm_out_t *r, int o, unsigned st, unsigned seq)
{
    int a[4], d = 0;
    for (int g = 0; g < 4; ++g) a[g] = find(c, st, g, -1);
    int full = a[0] >= 0 && a[1] >= 0 && a[2] >= 0 && a[3] >= 0,
        half = !full && a[0] >= 0 && a[2] >= 0, k = 0, bad = 0;
    int16_t want[192] = {0};
    if (full || half) {
        const uint8_t *b0 = sg(c, a[0]), *l[2] = {NULL, NULL};
        int s = sh_of(b0), o = s - PCM_HEADROOM; /* the output's shift */
        int one = !full && (a[1] >= 0 || a[3] >= 0), w[192];
        d = full || one ? (s >= 1) + (s >= 3) : 0;
        for (; (full || one) && k < 2; ++k) {
            int j = find(c, st, -1, k);
            if (j < 0 || xfield(sg(c, j)) != xfield(b0) + 8 + 2 * k) break;
            l[k] = sg(c, j);
        }
        for (int i = 0; i < 192; ++i) {
            static const int G[4] = {0, 2, 1, 3}; /* sample 4n + q is in group G[q] */
            int q = i & 3, g = G[q];
            if (a[g] >= 0)
                w[i] = enc_layered(o, (int8_t)sg(c, a[g])[i >> 2], k ? enc_field(l[0], i) : 0,
                                   k > 1 ? enc_field(l[1], i) : 0, k);
            else if (!one) {
                int u = (int8_t)sg(c, a[2])[i >> 2],
                    v = i < 188 ? (int8_t)sg(c, a[0])[(i >> 2) + 1] : u;
                w[i] = enc_base(o, enc_third(q == 2 ? 2 * u + v : u + 2 * v));
            }
        }
        if (one) enc_fill(w, a[1] < 0 ? 2 : 3);
        for (int i = 0; i < 192; ++i) want[i] = w[i];
        ++s_half[half];
    }
    bad |= (r->present >> o & 1) != (full || half);
    bad |= ((r->layers >> o & 1) | (r->layers >> (o + 2) & 1) << 1) != ((k > 0) | (k < d) << 1);
    bad |= memcmp(want, r->pcm[o], sizeof(want)) != 0;
    ++s_out[2 * (full || half) + (k > 0)];
    if (bad && s_bad_out++ < 1)
        snprintf(s_first[0], sizeof(s_first[0]),
                 "seq %u output %d stream %u: present %d, layers %x, k %d of %d", seq, o, st,
                 r->present, r->layers, k, d);
}

/* every passing segment's kind: audio, layer 0-1, layer 2-3, padding copy, re-sent copy (ID bit 5
 * alone, or a quiet ID with its field raised by 4), the extra 0x70 with field 15, anything else */
static int kind(const uint8_t *g)
{
    unsigned id = g[48];
    if (is_audio(g)) return 0;
    if (is_layer(g)) return 1 + ((id & 2) != 0);
    if (is_pad(g)) return 3;
    if (id == 0x70 && field(g) == 15) return 5;
    if (!(id & 0x80) && ((id & 0x60) == 0x20 || (quietid(id) && field(g) >= 4))) return 4;
    return 6;
}

/* a segment's place in the row (enc_deal in enc.h): audio by group then stream (ID order), each
 * re-sent copy after its group; layers by layer then stream, copies after their layer; the 0x70
 * extra after them */
static int key(const uint8_t *g)
{
    unsigned id = g[48], r = id >> 3 & 3;
    switch (kind(g)) {
    case 0:
        return 16 * (id & 3) + r;
    case 1:
    case 2:
        return 64 + 16 * (id & 3) + r;
    case 3:
    case 4:
        return (id & 4 ? 64 : 0) + 16 * (id & 3) + 8 + r;
    case 5:
        return 128;
    }
    return -1;
}

static long s_deal[5], s_pad[4];
static car_t s_lo, s_prev; /* this burst's lower carrier, the previous frame's */

/* a burst's carriers (all segments passing): their merged row in the rule's order, the padding copy
 * last on the upper one exactly when the rest is odd in number. s_deal: bursts checked, keyed in
 * order, counts differing (a record cut at a segment boundary), out of order, an unknown ID */
static void deal_check(const car_t *lo, const car_t *up, unsigned seq)
{
    if (lo->seg != (0x55555555u & ((1ull << 2 * lo->nseg) - 1)) ||
        up->seg != (0x55555555u & ((1ull << 2 * up->nseg) - 1)))
        return;
    ++s_deal[0];
    int padded = up->nseg && is_pad(sg(up, up->nseg - 1)), rest = lo->nseg + up->nseg - padded,
        last = -1, ok = 1;
    if (lo->nseg != up->nseg) {
        ++s_deal[2];
        return;
    }
    for (int i = 0; i < rest && ok; ++i) {
        int k = key(sg(i & 1 ? up : lo, i >> 1));
        if (k < 0) ++s_deal[4], ok = 0;
        else if (k < last) {
            ++s_deal[3], ok = 0;
            if (!s_first[1][0])
                snprintf(s_first[1], sizeof(s_first[1]), "seq %u: row entry %d key %d after %d",
                         seq, i, k, last);
        } else last = k;
    }
    if (ok && padded != (rest & 1)) {
        ++s_deal[3], ok = 0;
        if (!s_first[1][0])
            snprintf(s_first[1], sizeof(s_first[1]), "seq %u: %d segments, padding %d", seq, rest,
                     padded);
    }
    s_deal[1] += ok;
}

/* the padding copy (last on the upper carrier) against the previous frame's L0 group 0 (from its
 * lower carrier, 4520 us earlier, with segments that all passed): ID 0x20 with the same field, or
 * 0x60 with the field + 4 for a quiet block, 0x60 field 7 when L0 was not sent; the body bit for
 * bit. s_pad: copies, previous frame decoded, equal, differing */
static void pad_check(const car_t *up, unsigned seq)
{
    if (!up->nseg || !pass(up, up->nseg - 1) || !is_pad(sg(up, up->nseg - 1))) return;
    ++s_pad[0];
    if (!s_prev.used || s_lo.t - s_prev.t < 4500 || s_lo.t - s_prev.t > 4540) return;
    const uint8_t *g = sg(up, up->nseg - 1);
    int a = find(&s_prev, PCM_L0, 0, -1), ok;
    if (!s_prev.nseg)
        return; /* header only: the frame without audio, or its record cut short (seen 8 times with
                 * a copy of a sent L0 block): not known */
    if (a < 0) {
        for (int j = 0; j < s_prev.nseg; ++j)
            if (!pass(&s_prev, j)) return; /* unknown whether L0 was sent */
        ok = g[48] == 0x60 && field(g) == 7;
    } else {
        const uint8_t *p = sg(&s_prev, a);
        ok = !memcmp(g, p, 48) && (g[48] == 0x20 ? p[48] == 0x00 && field(g) == field(p)
                                                 : p[48] == 0x60 && field(g) == field(p) + 4);
    }
    ++s_pad[1], ++s_pad[2 + !ok];
    if (!ok && !s_first[2][0])
        snprintf(s_first[2], sizeof(s_first[2]), "seq %u: padding %02x/%d", seq, g[48], field(g));
}

static long s_acq[2], s_side[3];

static void inv_check(const rec_t *r)
{
    static uint8_t s[8192 / 4 + 8];
    static car_t c;
    pcm_out_t o;
    uint64_t h;
    int at, a = (memcpy(s, r->sym, (r->n + 3) / 4), acq_decode(s, r->n, &h, &at));
    memcpy(s, r->sym, (r->n + 3) / 4);
    pcm_stream = PCM_L0;
    if (!pcm_decode(s, r->n, &o, 7)) return;
    /* acq_decode: the header's first 40 bits, a stream (1 + ID bit 3) exactly when segment 0 passed
     * without the BCH decode; the side (group bits) of each lower header */
    uint64_t want = 0;
    for (int i = 0; i < 5; ++i) want = want << 8 | o.hdr[i];
    int w = a < 0 ? a : !o.nseg || (o.seg & 3) != 1 ? 0 : 1 + (s[57] >> 3 & 1);
    ++s_acq[0], s_acq[1] += a >= 0 && (a != w || h != want);
    if (a >= 0 && (a != w || h != want) && !s_first[0][0])
        snprintf(s_first[0], sizeof(s_first[0]),
                 "seq %u: acq_decode %d header %010llx, pcm_decode %d %010llx", r->seq, a,
                 (unsigned long long)h, w, (unsigned long long)want);
    if (!r->car) ++s_side[acq_hdr_side(h)];
    c.t = r->t_us, c.nseg = o.nseg, c.seg = o.seg, c.used = 1;
    memcpy(c.p, s, 9 + SEG * o.nseg);
    for (int k = 0; k < o.nseg; ++k)
        if (pass(&c, k)) ++s_cls[kind(sg(&c, k))];
    out_check(&c, &o, 0, PCM_L0, r->seq), out_check(&c, &o, 1, PCM_L1, r->seq);
    for (unsigned st = PCM_U0; st <= PCM_U1; ++st) {
        if (find(&c, st, 0, -1) < 0 && find(&c, st, 1, -1) < 0) continue;
        memcpy(s, r->sym, (r->n + 3) / 4);
        pcm_stream = st;
        pcm_decode(s, r->n, &o, 7);
        out_check(&c, &o, 0, st, r->seq);
    }
    pcm_stream = PCM_L0;
    if (!r->car) {
        if (s_lo.used) s_prev = s_lo;
        s_lo = c;
        return;
    }
    if (!s_lo.used || s_lo.t != c.t) return;
    deal_check(&s_lo, &c, r->seq), pad_check(&c, r->seq);
    for (unsigned st = 0; st < 4;
         ++st) { /* a stream split: groups 0 and 2 on the lower carrier, 1 and 3 on the upper */
        int lo = find(&s_lo, st, 0, -1) >= 0 && find(&s_lo, st, 2, -1) >= 0,
            up = find(&c, st, 1, -1) >= 0 && find(&c, st, 3, -1) >= 0;
        s_split[st][0] += lo && find(&s_lo, st, 1, -1) >= 0 && find(&s_lo, st, 3, -1) >= 0,
            s_split[st][1] += lo && up;
    }
}

void setUp(void) {}
void tearDown(void) {}

static void test_encoder(void)
{
    long n = each(enc_check);
    printf(
        "encoder: %ld records, %ld frames, segments passed %ld, after BCH %ld, failed %ld; preamble and sync "
        "symbols differing %.3f %%\n",
        n, s_frames, s_seg[1], s_seg[2], s_seg[0], 100.0 * s_pre[0] / (s_pre[1] ? s_pre[1] : 1));
    printf("  BCH-corrected segments: %ld symbols differ from the re-encoded ones (%ld bits)\n",
           s_fixed_sym, s_fixed_bits);
    TEST_ASSERT_GREATER_THAN_INT64(0, s_seg[1]);
    if (s_argc == 1)
        TEST_ASSERT_EQUAL_INT64_MESSAGE(0, s_pre[0], "preamble and sync symbols differ");
    TEST_ASSERT_EQUAL_INT64_MESSAGE(0, s_bad_seg,
                                    "segments whose CRC-24 or BCH bits differ from the encoder's");
    TEST_ASSERT_EQUAL_INT64_MESSAGE(0, s_bad_sym,
                                    "symbols of passing segments that differ from the encoder's");
}

/* every output decoded as the rule applied to the plain segments says; every passing segment of a
 * known kind; acq_decode's header and stream as pcm_decode's */
static void test_outputs(void)
{
    long n = each(inv_check);
    printf(
        "outputs: %ld records; absent %ld, present without layers %ld, with %ld (half frames %ld); %ld differ%s%s\n",
        n, s_out[0] + s_out[1], s_out[2], s_out[3], s_half[1], s_bad_out,
        s_bad_out ? ", first: " : "", s_first[0]);
    printf(
        "  passing segments: audio %ld, layer 0-1 %ld, layer 2-3 %ld, padding %ld, re-sent %ld, 0x70/15 %ld, other %ld\n",
        s_cls[0], s_cls[1], s_cls[2], s_cls[3], s_cls[4], s_cls[5], s_cls[6]);
    printf(
        "  acq_decode: %ld records, %ld differ; lower headers' side: none %ld, left %ld, right %ld\n",
        s_acq[0], s_acq[1], s_side[0], s_side[1], s_side[2]);
    TEST_ASSERT_EQUAL_INT64_MESSAGE(0, s_bad_out + s_acq[1], s_first[0]);
    TEST_ASSERT_EQUAL_INT64(0, s_cls[6]);
}

/* the dealing rule in every burst whose segments all pass on both carriers (the order census's
 * rule) */
static void test_dealing(void)
{
    static const char *nm[4] = {"L0", "L1", "U0", "U1"};
    printf(
        "dealing: %ld undamaged bursts, %ld in order, %ld with counts differing (cut records), %ld out of order%s%s, "
        "%ld with an unknown ID\n",
        s_deal[0], s_deal[1], s_deal[2], s_deal[3], s_deal[3] ? ", first: " : "", s_first[1],
        s_deal[4]);
    for (int st = 0; st < 4; ++st)
        printf(
            "  %s on the lower carrier: whole %ld, split with the upper (a half frame per carrier) %ld\n",
            nm[st], s_split[st][0], s_split[st][1]);
    TEST_ASSERT_EQUAL_INT64_MESSAGE(0, s_deal[3], s_first[1]);
    TEST_ASSERT_EQUAL_INT64(0, s_deal[4]);
}

/* the padding copy is the previous frame's L0 group 0 bit for bit */
static void test_padding(void)
{
    printf("padding copies: %ld, previous frame decoded %ld, equal %ld, differing %ld%s%s\n",
           s_pad[0], s_pad[1], s_pad[2], s_pad[3], s_pad[3] ? ", first: " : "", s_first[2]);
    TEST_ASSERT_EQUAL_INT64_MESSAGE(0, s_pad[3], s_first[2]);
}

int main(int argc, char **argv)
{
    s_argc = argc, s_argv = argv;
    if (argc == 1) syn_build(0), syn_build(1);
    pcm_init(s_mem);
    UNITY_BEGIN();
    RUN_TEST(test_encoder);
    RUN_TEST(test_outputs);
    RUN_TEST(test_dealing);
    RUN_TEST(test_padding);
    RUN_TEST(test_header);
    return UNITY_END();
}
