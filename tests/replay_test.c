// SPDX-License-Identifier: GPL-3.0-only
/* Golden replay through the host build of demod.c, the header decode in acq_rules.c and pcm.c: the
 * IQ records of testdata/iq.bin and the synthetic symbol records of syn.h's tone part. Each IQ
 * record is demodulated on both carriers as the slot task does (gate start and end 100 us inside
 * the record, DC 0, the lower carrier at cen - 1 MHz); each carrier's symbols, and each symbol
 * record's, go through acq_decode and pcm_decode. One line per carrier: symbols, timing, carrier
 * offset, q, header decode and the PCM frame (header, segments, a hash of the samples). Fails on
 * the first line that differs from testdata/golden.txt and names that burst. --write regenerates
 * the golden file after an intended change. Unity (ESP-IDF's copy); by hand, in tests/:
 *   U=${IDF_PATH:-$HOME/esp/esp-idf}/components/unity/unity/src
 *   cc -O2 -Wall -DUNITY_INCLUDE_DOUBLE -I$U -o /tmp/replay_test replay_test.c $U/unity.c -lm &&
 * /tmp/replay_test [--write] */
#define DEMOD_HOST
#include "../firmware/main/acq_rules.c"
#include "../firmware/main/demod.c"
#include "../firmware/main/pcm.c"
#include "../firmware/main/gate_rules.h"
#include "syn.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "unity.h"

#define DIR "testdata/"
#define CEN_KHZ 350 /* the firmware's default centre (no `cen` set when recorded) */

static char *load(const char *path, long *n)
{
    FILE *f = fopen(path, "rb");
    TEST_ASSERT_NOT_NULL_MESSAGE(f, path);
    fseek(f, 0, SEEK_END), *n = ftell(f), rewind(f);
    char *b = malloc(*n + 1);
    TEST_ASSERT_EQUAL_size_t_MESSAGE(*n, fread(b, 1, *n, f), path);
    fclose(f);
    b[*n] = 0;
    return b;
}

static uint32_t rd(const char *p, int n)
{
    uint32_t v = 0;
    while (n--) v = v << 8 | (uint8_t)p[n];
    return v;
}

/* header decode and PCM frame of n symbols s (packed, from LEAD before the gate) appended to out;
 * 1: a PCM frame */
static int decode(char *out, int len, uint8_t *s, int n)
{
    static uint16_t mem[PCM_MEM / 2];
    static int init;
    uint64_t h = 0;
    if (!init) pcm_init(mem), init = 1; /* pcm_head's tables */
    int at = -1, k, r = acq_decode(s, n, &h, &at);
    pcm_out_t o;
    k = snprintf(out, len, " acq=%d hdr=%010llx at=%d", r, (unsigned long long)h, at);
    if (!pcm_decode(s, n, &o, 7)) return snprintf(out + k, len - k, " pcm=-"), 0;
    uint32_t fnv = 2166136261u;
    for (unsigned i = 0; i < sizeof(o.pcm); ++i) fnv = (fnv ^ ((uint8_t *)o.pcm)[i]) * 16777619u;
    k += snprintf(out + k, len - k, " pcm nseg=%u seg=%08lx present=%u hdr=", o.nseg,
                  (unsigned long)o.seg, o.present);
    for (int i = 0; i < 9; ++i) k += snprintf(out + k, len - k, "%02x", o.hdr[i]);
    snprintf(out + k, len - k, " fnv=%08x", fnv);
    return 1;
}

static FILE *s_w; /* --write: the golden file */
static int s_write;
static char *s_g, *s_ge; /* else: the golden lines still to match */
static int s_lines;
static char msg[2048];

static void emit(const char *line) /* write the line, or compare it with the next golden one */
{
    ++s_lines;
    if (s_w) {
        fprintf(s_w, "%s\n", line);
        return;
    }
    char *nl = s_g < s_ge ? strchr(s_g, '\n') : NULL;
    if (nl && (long)strlen(line) == nl - s_g && !memcmp(line, s_g, nl - s_g)) {
        s_g = nl + 1;
        return;
    }
    snprintf(msg, sizeof(msg), "first difference at golden line %d; golden: %.*s; now: %s", s_lines,
             nl ? (int)(nl - s_g) : 6, nl ? s_g : "(none)", line);
    TEST_FAIL_MESSAGE(msg);
}

void setUp(void) {}
void tearDown(void) {}

static void test_replay(void)
{
    static char line[1024];
    static uint8_t s[8192];
    static uint16_t work[20000 * 3 / 16 + 16];
    long n, ng;
    int iqn = 0, symn = 0, pcmn = 0;
    char *b, *p, *e;
    if (s_write) TEST_ASSERT_NOT_NULL(s_w = fopen(DIR "golden.txt", "w"));
    else s_g = load(DIR "golden.txt", &ng), s_ge = s_g + ng;
    demod_init();
    pcm_layers = false;
    for (b = p = load(DIR "iq.bin", &n), e = b + n; p < e;
         p += 30 + rd(p + 16, 4)) { /* "OQRX" seq t_us len crc
                                     * MHz rate lane gain flags */
        int len = rd(p + 16, 4);
        if (memcmp(p, "OQRX", 4) || len > 20000 || p + 30 + len > e)
            TEST_FAIL_MESSAGE("bad IQ record");
        for (int c = 0; c < 2; ++c, ++iqn) {
            demod_out_t o;
            int m = demod_carrier((uint8_t *)p + 30, len, 800, len - 800, 0,
                                  CEN_KHZ * 1000 + (c ? 1000000 : -1000000), 0, 0, work, &o);
            int k = snprintf(line, sizeof(line), "iq seq=%u c%d n=%d", rd(p + 4, 4), c, m);
            if (m > 0) {
                k += snprintf(line + k, sizeof(line) - k, " pos48=%d cfo=%d q=%d", o.pos48,
                              o.cfo_hz, o.q);
                memcpy(s, work, (m + 3) / 4);
                pcmn += decode(line + k, sizeof(line) - k, s, m);
            }
            emit(line);
        }
    }
    for (pcm_layers = true, b = p = (char *)syn_buf[0], e = b + syn_len[0]; p < e;
         p += 28 + (rd(p + 16, 2) + 3) / 4,
        ++symn) { /* "OQSY" seq t_us n carrier q cfo MHz crc; layers on */
        int len = rd(p + 16, 2);
        if (memcmp(p, "OQSY", 4) || len > 4 * (int)sizeof(s) || p + 28 + (len + 3) / 4 > e)
            TEST_FAIL_MESSAGE("bad symbol record");
        memcpy(s, p + 28, (len + 3) / 4);
        int k = snprintf(line, sizeof(line), "sym seq=%u mhz=%u n=%d", rd(p + 4, 4), rd(p + 22, 2),
                         len);
        pcmn += decode(line + k, sizeof(line) - k, s, len);
        emit(line);
    }
    if (s_w) fclose(s_w);
    else TEST_ASSERT_TRUE_MESSAGE(s_g == s_ge, "golden.txt has lines beyond the records");
    printf("replay_test %s: %d IQ carriers, %d symbol records, %d PCM frames\n",
           s_w ? "golden written" : "compared", iqn, symn, pcmn);
}

/* A quiet passage (syn.h's quiet part): no decoded L0, U0 or U1 frame (pcm_stream) above -70 dBFS
 * rms, and each stream decoded from its quiet-block IDs (0x60-0x63, 0x68-0x6b, 0x78-0x7b) in at
 * least min frames. Every other burst carries a non-audio 0x60 segment (exponent field 4-6, the
 * padding copy), which must not play as audio */
static void quiet(unsigned stream, int min)
{
    static uint8_t s[8192];
    int frames = 0;
    char *b = (char *)syn_buf[1], *e = b + syn_len[1];
    pcm_stream = stream;
    for (char *p = b; p < e; p += 28 + (rd(p + 16, 2) + 3) / 4) {
        int len = rd(p + 16, 2);
        pcm_out_t o;
        if (memcmp(p, "OQSY", 4) || len > 4 * (int)sizeof(s))
            TEST_FAIL_MESSAGE("bad symbol record");
        memcpy(s, p + 28, (len + 3) / 4);
        if (!pcm_decode(s, len, &o, 7) || !(o.present & 1)) continue;
        double sum = 0;
        for (int i = 0; i < 192; ++i) sum += (double)o.pcm[0][i] * o.pcm[0][i];
        snprintf(msg, sizeof(msg), "seq %u: stream %u %.1f dBFS", rd(p + 4, 4), stream,
                 10 * log10(sum / 192 / 32768 / 32768 + 1e-20));
        TEST_ASSERT_TRUE_MESSAGE(sum / 192 < 32768.0 * 32768 * 1e-7, msg);
        ++frames;
    }
    printf("stream %u: %d frames\n", stream, frames);
    TEST_ASSERT_GREATER_OR_EQUAL_INT(min, frames);
    pcm_stream = PCM_L0;
}
/* Refinement layers (syn.h's tone part): L1 carries only the bass there (100 Hz), so what a
 * fourth difference within a frame leaves (gain under -100 dB at 330 Hz) is quantisation noise.
 * Layers 0 and 1 must lower it by at least 10 dB in the frames that carry them. */
static void test_layers(void)
{
    static uint8_t s[8192], s2[8192];
    int frames = 0, same = 0;
    double pw[2] = {0, 0};
    char *b = (char *)syn_buf[0], *e = b + syn_len[0];
    for (char *p = b; p < e; p += 28 + (rd(p + 16, 2) + 3) / 4) {
        int len = rd(p + 16, 2);
        pcm_out_t o[2];
        if (memcmp(p, "OQSY", 4) || len > 4 * (int)sizeof(s))
            TEST_FAIL_MESSAGE("bad symbol record");
        memcpy(s, p + 28, (len + 3) / 4), memcpy(s2, s, sizeof(s));
        pcm_layers = false;
        int ok = pcm_decode(s, len, &o[0], 2);
        pcm_layers = true;
        if (!ok || !pcm_decode(s2, len, &o[1], 2) || !(o[0].present & 2)) continue;
        if (!memcmp(o[0].pcm[1], o[1].pcm[1], sizeof(o[0].pcm[1]))) {
            ++same;
            continue;
        }
        for (int c = 0; c < 2; ++c)
            for (int i = 4; i < 192; ++i) {
                const int16_t *x = o[c].pcm[1] + i;
                double d = x[0] - 4.0 * x[-1] + 6.0 * x[-2] - 4.0 * x[-3] + x[-4];
                pw[c] += d * d;
            }
        ++frames;
    }
    double db = 10 * log10(pw[1] / pw[0]);
    printf("layers: %d L1 frames refined, %d unchanged, high band %.1f dB\n", frames, same, db);
    TEST_ASSERT_GREATER_OR_EQUAL_INT(100, frames);
    TEST_ASSERT_TRUE_MESSAGE(db <= -10, "layers lower the high band by less than 10 dB");
}

/* Sample values against syn_ref: L1 frames of the tone part against the 16-bit samples they were
 * encoded from (seq, output, s). The bar floors the mantissa, so the base decode plus half a step
 * must lie in (x - step / 2, x + step / 2], and as x is whole, its error is (step - 1) / 2 + 1/2 -
 * step / 2 = 1/2 LSB on average. With layers 0 and 1 (each frame here carries those its shift calls
 * for) the unit still cut is step / 4 at s = 1, 2 and step / 16 above: at s <= 4 the decode is
 * exact, at s = 6, 7 within half that unit (s as in docs/PROTOCOL.md, positive for loud blocks; sh
 * = -s). The output sits PCM_HEADROOM bits down, so these bounds hold for its samples x 4 where
 * that unit is 8 or more (the output's centring); below, where the output's LSB is the coarser one,
 * the output is x / 4 floored (the base at s = 1, m / 2 rounded half to even, may be 1 above) */
static void test_ref(void)
{
    static uint8_t s[8192];
    int frames = 0;
    double sum[2] = {0, 0};
    char *b = (char *)syn_buf[0], *e = b + syn_len[0];
    for (int r = 0; r < syn_nref; ++r) {
        unsigned seq = syn_ref[r].seq;
        int out = syn_ref[r].out, sh = -syn_ref[r].s;
        const int *x = syn_ref[r].x;
        char *p = b;
        while (p < e && rd(p + 4, 4) != seq) p += 28 + (rd(p + 16, 2) + 3) / 4;
        TEST_ASSERT_TRUE(p < e);
        int len = rd(p + 16, 2), step = 1 << -sh;
        for (int lay = 0; lay < 2; ++lay) {
            int unit = lay ? step >> (sh <= -3 ? 4 : 2) : step; /* 0: exact */
            pcm_out_t o;
            memcpy(s, p + 28, (len + 3) / 4);
            pcm_layers = lay;
            TEST_ASSERT_TRUE(pcm_decode(s, len, &o, 7) && (o.present >> out & 1));
            for (int i = 0; i < 192; ++i) {
                int d = o.pcm[out][i] * (1 << PCM_HEADROOM) - x[i],
                    q = o.pcm[out][i] - (x[i] >> PCM_HEADROOM);
                snprintf(msg, sizeof(msg), "seq %u output %d s %d layers %d sample %d: %d, bar %d",
                         seq, out, sh, lay, i, o.pcm[out][i], x[i]);
                TEST_ASSERT_TRUE_MESSAGE(unit >= 8 ? 2 * d > -unit && 2 * d <= unit
                                                   : q == 0 || (sh == -1 && !lay && q == 1),
                                         msg);
                sum[lay] += unit >= 8 ? (d - 0.5) / unit : 0;
            }
        }
        ++frames;
    }
    printf(
        "reference frames: %d, error - 1/2 LSB: %.3f step, %.3f unit with the layers, on average\n",
        frames, sum[0] / frames / 192, sum[1] / frames / 192);
    TEST_ASSERT_GREATER_OR_EQUAL_INT(15, frames);
    TEST_ASSERT_TRUE(fabs(sum[0] / frames / 192) < 0.05 && fabs(sum[1] / frames / 192) < 0.05);
    pcm_layers = true;
}

/* hq (pcm_hq_add): the reference frames at s >= 5 refined by the layer 2 and 3 segments of the
 * bursts two frame periods (2 x 4520 us) later, on either carrier, must equal the encoded samples
 * exactly, at the output's level (x / 4 floored: PCM_HEADROOM); every other frame is exact with
 * layers 0 and 1 alone (test_ref). (At other offsets the exponent field can match too where the
 * shift did not change: the offset is fixed, not searched.)
 */
static void test_hq(void)
{
    static uint8_t s[8192];
    int frames = 0, refined = 0;
    char *b = (char *)syn_buf[0], *e = b + syn_len[0];
    pcm_layers = true;
    for (int r = 0; r < syn_nref; ++r) {
        unsigned seq = syn_ref[r].seq;
        int out = syn_ref[r].out, sh = -syn_ref[r].s;
        const int *x = syn_ref[r].x;
        char *p = b;
        while (p < e && rd(p + 4, 4) != seq) p += 28 + (rd(p + 16, 2) + 3) / 4;
        TEST_ASSERT_TRUE(p < e);
        int64_t t0 = rd(p + 8, 4) | (int64_t)rd(p + 12, 4) << 32;
        pcm_out_t o, o2;
        int16_t y[192];
        memcpy(s, p + 28, (rd(p + 16, 2) + 3) / 4);
        TEST_ASSERT_TRUE(pcm_decode(s, rd(p + 16, 2), &o, 7) && (o.present >> out & 1));
        memcpy(y, o.pcm[out], sizeof(y));
        unsigned done = 0,
                 pass = 0; /* a second pass: layer 3 on the carrier read before layer 2's */
        for (char *q = b; q < e || (q = b, !(done & 2) && ++pass < 2);
             q += 28 + (rd(q + 16, 2) + 3) / 4) {
            int64_t dt = (rd(q + 8, 4) | (int64_t)rd(q + 12, 4) << 32) - t0;
            if (llabs(dt - 9040) >= 1000) continue;
            memcpy(s, q + 28, (rd(q + 16, 2) + 3) / 4);
            if (!pcm_decode(s, rd(q + 16, 2), &o2, 7)) continue;
            done = pcm_hq_add(y, 1, o.ex[out], done, &o2, out);
        }
        for (int i = 0; i < 192; ++i) {
            snprintf(msg, sizeof(msg), "seq %u output %d s %d layers 2-3 %x sample %d: %d, bar %d",
                     seq, out, -sh, done, i, y[i], x[i]);
            TEST_ASSERT_EQUAL_INT_MESSAGE(x[i] >> PCM_HEADROOM, y[i], msg);
        }
        TEST_ASSERT_TRUE(sh > -5 || (done & 1));
        ++frames, refined += done & 1;
    }
    printf("hq: %d reference frames exact, %d of them with layers 2-3 from two frames later\n",
           frames, refined);
    TEST_ASSERT_TRUE(frames >= 15 && refined >= 5);
}

static void test_quiet(void) { quiet(PCM_L0, 100), quiet(PCM_U0, 90), quiet(PCM_U1, 90); }

/* The padding copy (pcm.c's pad()) in the quiet part: where the previous frame (4520 us earlier)
 * decoded L0 on the lower carrier and the upper carrier carries the copy, the copy equals that
 * frame's L0 samples 4i */
static void test_pad(void)
{
    static uint8_t s[8192];
    static int16_t l0[SYN_QUIET][192];
    int64_t tl[SYN_QUIET];
    int nl = 0, checked = 0;
    char *b = (char *)syn_buf[1], *e = b + syn_len[1];
    for (char *p = b; p < e; p += 28 + (rd(p + 16, 2) + 3) / 4) {
        int len = rd(p + 16, 2), k;
        int64_t t = rd(p + 8, 4) | (int64_t)rd(p + 12, 4) << 32;
        pcm_out_t o;
        memcpy(s, p + 28, (len + 3) / 4);
        if (!pcm_decode(s, len, &o, 7)) continue;
        if (!p[18]) {
            if ((o.present & 1) && nl < SYN_QUIET)
                memcpy(l0[nl], o.pcm[0], sizeof(l0[0])), tl[nl++] = t;
            continue;
        }
        for (k = 0; k < nl && llabs(t - tl[k] - 4520) > 20; ++k) {}
        if (k == nl || !o.has_pad)
            continue; /* sent only when the burst's other segments are odd in number */
        snprintf(msg, sizeof(msg), "seq %u", rd(p + 4, 4));
        for (int i = 0; i < 48; ++i) TEST_ASSERT_EQUAL_INT_MESSAGE(l0[k][4 * i], o.pad[i], msg);
        ++checked;
    }
    printf("padding copies checked: %d\n", checked);
    TEST_ASSERT_GREATER_OR_EQUAL_INT(20, checked);
}

/* feed names -> (chan, stream, car), the default centre; the NVS value is the index, read back
 * through feed_map; unknown names rejected */
static void test_feed(void)
{
    static const feed_t want[] = {
        {"left-front", 1, PCM_L0, 1}, {"left-side", 1, PCM_U1, 3},   {"left-top", 1, PCM_U0, 3},
        {"sub", 3, PCM_L1, 3},        {"right-front", 2, PCM_L0, 1}, {"right-side", 2, PCM_U1, 3},
        {"right-top", 2, PCM_U0, 3},  {"centre", 2, PCM_L1, 3},
    };
    TEST_ASSERT_EQUAL_STRING("centre",
                             feed_map[FEED_DEFAULT].name); /* the feed with nothing stored */
    for (unsigned i = 0; i < sizeof(want) / sizeof(want[0]); ++i) {
        int k = feed_find(want[i].name);
        TEST_ASSERT_GREATER_OR_EQUAL_INT_MESSAGE(0, k, want[i].name);
        const feed_t *f = &feed_map[(uint8_t)k]; /* stored as a u8 */
        TEST_ASSERT_EQUAL_STRING(want[i].name, f->name);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(want[i].chan, f->chan, want[i].name);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(want[i].stream, f->stream, want[i].name);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(want[i].car, f->car, want[i].name);
    }
    for (const char *const *b =
             (const char *const[]){"", "left", "right-aux", "Left-top", "left-top ", NULL};
         *b; ++b)
        TEST_ASSERT_EQUAL_INT_MESSAGE(-1, feed_find(*b), *b);
}

/* The other carrier's head on the first one's timing and carrier offset (demod_head, demod_span
 * over the frame-state symbols and the header, as pipeline.c does for the header checks): on every
 * IQ record of iq.bin, with either carrier first, the 41 symbols equal that carrier's own
 * demodulation, and the header checks over the two carriers give the same result and header as over
 * both carriers demodulated whole */
static void test_head(void)
{
    static uint16_t w[2][20000 * 3 / 16 + 16], hw[64];
    static demod_t d[2], h;
    long n;
    int heads = 0, pass = 0;
    char *b, *p, *e;
    demod_init();
    for (b = p = load(DIR "iq.bin", &n), e = b + n; p < e; p += 30 + rd(p + 16, 4)) {
        int len = rd(p + 16, 4), m[2], at[2];
        demod_out_t o;
        for (int c = 0; c < 2; ++c) {
            demod_begin(&d[c], (uint8_t *)p + 30, 800, CEN_KHZ * 1000 + (c ? 1000000 : -1000000), 0,
                        0, w[c]);
            m[c] = demod_feed(&d[c], len, len - 800, 1, &o),
            at[c] = m[c] > 0 ? acq_sync((uint8_t *)w[c], m[c]) : -1;
        }
        if (at[0] < 0 || at[0] != at[1] || at[0] + 61 > m[0] || at[1] + 61 > m[1]) continue;
        uint8_t hd[2][9], hs[2][9];
        int nd, ns, k = hdr_check((uint8_t *)w[0], at[0], (uint8_t *)w[1], at[1], hd, &nd);
        for (int c = 0; c < 2; ++c) { /* c demodulated, !c its head */
            memset(hw, 0, sizeof(hw));
            demod_head(&h, &d[c], CEN_KHZ * 1000 + (c ? -1000000 : 1000000), hw);
            TEST_ASSERT_EQUAL_INT(at[0] + 61, demod_span(&h, len, at[0] + 20, at[0] + 61));
            const uint8_t *y = (uint8_t *)w[!c], *z = (uint8_t *)hw;
            snprintf(msg, sizeof(msg), "iq seq=%u: carrier %d's head on carrier %d's timing",
                     rd(p + 4, 4), !c, c);
            for (int t = at[0] + 20; t < at[0] + 61; ++t)
                TEST_ASSERT_EQUAL_INT_MESSAGE(y[t >> 2] >> (6 - 2 * (t & 3)) & 3,
                                              z[t >> 2] >> (6 - 2 * (t & 3)) & 3, msg);
            TEST_ASSERT_EQUAL_INT_MESSAGE(
                k,
                hdr_check(c ? z : (uint8_t *)w[0], at[0], c ? (uint8_t *)w[1] : z, at[0], hs, &ns),
                msg);
            TEST_ASSERT_EQUAL_MEMORY_MESSAGE(hd, hs, 18, msg);
            TEST_ASSERT_EQUAL_INT_MESSAGE(nd, ns, msg);
        }
        ++heads, pass += k >= 0;
    }
    free(b);
    printf("head: %d bursts, header checks passed %d\n", heads, pass);
    TEST_ASSERT_GREATER_THAN_INT(60, heads);
}

int main(int argc, char **argv)
{
    s_write = argc > 1 && !strcmp(argv[1], "--write");
    syn_build(0), syn_build(1);
    UNITY_BEGIN();
    RUN_TEST(test_replay);
    if (!s_write) {
        RUN_TEST(test_quiet);
        RUN_TEST(test_pad);
        RUN_TEST(test_layers);
        RUN_TEST(test_ref);
        RUN_TEST(test_hq);
        RUN_TEST(test_feed);
        RUN_TEST(test_head);
    }
    return UNITY_END();
}
