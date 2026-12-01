// SPDX-License-Identifier: GPL-3.0-only
/* On-chip audio decode (pcm.c). */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "demod.h"

/* data symbols (from symbol 53) the whitening sequence covers; a 2.5 ms slot gives at most 3750 */
#define PCM_MAX_SYM 3776
/* pcm_init's memory (multiple of 4): whitening sequence, GF(2^9) antilog, log */
#define PCM_MEM (PCM_MAX_SYM / 4 + 1024 * 2)

typedef struct {
    uint8_t hdr[9];  /* burst header, 72 plain bits, first bit in the top bit */
    uint8_t nseg;    /* segments (whole, or partial with at least 396 bits), at most 16 */
    uint8_t present; /* bit 0 pcm[0], bit 1 pcm[1] */
    uint8_t filled; /* bits 4c to 4c + 3: the phase groups of output c filled in (bit 1 group 1, bit
                       3 group 3) */
    uint8_t has_pad; /* pad holds the burst's padding copy */
    uint8_t layers;  /* outputs in need (pcm_layers on, full frame): bit c output c refined by layer
                      * 0, bit 2 + c output c lacks a layer its shift has (layer 0 at s >= 1, layer 1
                      * at s >= 3) */
    uint8_t whole;   /* set by the send task (pcm_whole on every carrier that can hold the played
                      * stream): 1 and the played channels missing is the bar's silence (the stream
                      * not sent), 0 a loss */
    uint32_t
        seg; /* 2 bits per segment from bit 0: 0 failed, 1 passed, 2 passed after BCH correction */
    int16_t pcm[2][192]; /* pcm_stream (L0 by default), L1 at the output level (PCM_HEADROOM); zero
                            when absent */
    int16_t pad[48]; /* the padding copy (ID 0x20, or 0x60 with exponent field 4-7): the previous
                      * frame's L0 samples 4i, at the output level */
    uint8_t
        ex[2]; /* output c refined by layers 0 and 1 at s >= 5: its exponent field (bits 5 and 6
                * adding 16), which layers 2 and 3 two bursts later match (pcm_hq_add); else 0xff */
    uint8_t lx[2][2];      /* exponent field of the layer 2, 3 segment of output c's stream in this
                              burst, 0xff none */
    uint8_t l23[2][2][48]; /* their 48 bytes: they refine the frame two bursts back */
} pcm_out_t;

/* an output of need (bit c: output c) has a phase group filled in */
static inline bool pcm_filled(const pcm_out_t *o, unsigned need)
{ return o->filled & ((need & 1 ? 0x0f : 0) | (need & 2 ? 0xf0 : 0)); }

/* A block's shift s (x = m 2^s, docs/PROTOCOL.md's sign, positive loud) from its exponent field v,
 * the ID's bits 5 and 6 (a quiet ID) adding 16: plain IDs carry fields 0 to 15 (s = 12 to -3),
 * quiet ones 0 to 2 (v = 16 to 18, s = -4 to -6) */
static inline int pcm_s(unsigned v) { return 12 - (int)v; }
/* The stream carries about 17 bits: s = 10 with m = 127 and its layers reaches just under 2^17. The
 * output keeps 2 bits of headroom: every sample is decoded at s - PCM_HEADROOM, so the I2S output
 * and the PCM records sit 12 dB below the stream's 16-bit scale and the loudest blocks fit int16 */
#define PCM_HEADROOM 2

enum { PCM_L0, PCM_L1, PCM_U0, PCM_U1 };
extern unsigned pcm_stream; /* the stream pcm_decode puts in pcm[0] */
extern bool pcm_layers; /* refinement layers 0 and 1 for the outputs in need (`pcm layers on|off`,
                           default on) */
extern bool pcm_hq; /* full-layer mode (`hq on|off`, default off): I2S plays two frames later and
                     * adds layers 2 and 3 to the frame two bursts back (the reach fetches them
                     * where that frame awaits them) */

/* hq: layers 2 and 3 of output c from f (the burst two frames later: lx, l23) added to that
 * output's 192 samples y[0], y[d], ... of a frame that layers 0 and 1 refined at s >= 5 (ex: its
 * pcm_out_t ex; done: bit 0 layer 2, bit 1 layer 3 already added). At the output's shift o = s -
 * PCM_HEADROOM such a sample is (16 m + 4 f0 + f1) 2^(o - 4) + c(2), floored, c(n) = 2^(o - 2n - 1)
 * where o - 2n > 0 (half the unit still cut), so layer k adds floor(f 4^(3 - k) 2^(o - 8)) + c(k +
 * 1) - c(k): its field below the others (the floor drops the bits under the output's LSB, among
 * them the odd-shift bit at s = 2k + 1). Layer 3 only after layer 2; each only where the block's
 * shift has it and with the exponent field ex + 8 + 2k. Returns done with the layers added. */
static inline unsigned pcm_hq_add(int16_t *y, unsigned d, unsigned ex, unsigned done,
                                  const pcm_out_t *f, unsigned c)
{
    int s = pcm_s(ex), o = s - PCM_HEADROOM, t = o - 8;
    for (int k = 2; k < 4; ++k) {
        if (done >> (k - 2) & 1) continue;
        if (s < 2 * k + 1 || f->lx[c][k - 2] != ex + 8 + 2 * k || (k == 3 && !(done & 1))) break;
        int u = o - 2 * k, dc = (u > 2 ? 1 << (u - 3) : 0) - (u > 0 ? 1 << (u - 1) : 0);
        const uint8_t *l = f->l23[c][k - 2];
        for (int j = 0; j < 192; ++j) {
            int v = (l[j >> 2] >> (6 - 2 * ((j & 3) ^ 1)) & 3) << (6 - 2 * k),
                x = y[j * d] + (t >= 0 ? v << t : v >> -t) + dc;
            y[j * d] = x > 32767 ? 32767 : x < -32768 ? -32768 : x;
        }
        done |= 1u << (k - 2);
    }
    return done;
}

/* Speaker feeds (`feed <name>`): the group (chan 1 left, 2 right, 3 bass: the left group for the
 * subwoofer), the stream and the carriers to demodulate (car: 1 lower, 2 upper, 3 both). The bar
 * moves the U streams and L1 between the carriers (docs/PROTOCOL.md), so those feeds take both:
 * console.c feed_use sets car 3 as s_car 4 (carrier follow: the carrier that held the stream last,
 * the other only when the stream is missing there). `centre` is the right group's L1, the centre
 * channel full band (a mono feed); it is the feed of a board with no `feed` and no `chan` stored
 * (FEED_DEFAULT). */
typedef struct {
    const char *name;
    uint8_t chan, stream, car;
} feed_t;
#define FEED_N 8
#define FEED_DEFAULT 7 /* centre */
extern const feed_t feed_map[FEED_N];
int feed_find(const char *name); /* index into feed_map, -1 unknown */

void pcm_init(void *mem); /* mem: PCM_MEM bytes, 2-byte aligned, kept */
/* One carrier's symbols (demod.c packing, from LEAD before the gate) -> header, segment checks and
 * the L0/L1 frame. sym is overwritten with the plain bytes. Returns 0 without a sync word or with
 * fewer than 36 data symbols. */
int pcm_decode(uint8_t *sym, int n, pcm_out_t *o,
               unsigned need); /* need: bit 0 pcm[0], bit 1 pcm[1]:
failing segments get the BCH decode while these outputs' streams are incomplete (the others may stay
absent); bit 2: every failing segment; bits 8-23: segments not demodulated (pcm_reach's skip):
failed, not checked (their symbols are stale: another burst's or carrier's) */
/* One carrier's symbols (demod.c packing) with the sync word at p (acq_sync; -1 none) -> the first
 * 40 plain header bits in *hdr (header bit 0 = 1 << 39). Returns -1 without a sync or a header, 0
 * header only or segment 0 failing its checks as received (no BCH decode), 1 + its stream (0 L, 1
 * U: bit 3 of the segment ID) when it passes: the acquisition's header constants and audio per
 * burst (acq_symbols), with the segment checks' tables */
int pcm_head(const uint8_t *sym, int n, int p, uint64_t *hdr);
/* After pcm_decode of carrier c (0 lower): true when the burst arrived whole on it, so a stream
 * missing there was not sent. hn: the segment count N of a header that passed hdr_check (-1:
 * unverified). The gate's burst length len_us (without the pads; docs/PROTOCOL.md, the burst: (89 +
 * 228 N) / 1.5 us, the gate's reading 3 us under to 13 us over it on air) must give N, or, when the
 * record was cut at SLOT_BYTES or early (cut: the audio segments are in), N >= 8 (an N = 16 record
 * cut at SLOT_BYTES lacks its 16th segment, gate_rules.h). Unverified, N (at most 16) comes from
 * the length (13 when cut) and on the lower carrier must match header bits 38 and 39 (N bits 4 and
 * 3; cut: one of them set) and, uncut, bit 40 (N bit 0). Then the first min(N, 8) segments, which
 * hold the carrier's audio, all passed. A length off a whole segment count (a fade, the gate closed
 * early, a record ended by a retune) is no whole burst. Unverified, a cut within 6 us before to 14
 * us after a segment's end looks whole when bits 38 to 40 agree */
bool pcm_whole(const pcm_out_t *o, unsigned len_us, bool cut, unsigned c, int hn);
/* The burst header's checks over both carriers: lo, up the two carriers'
 * symbols (demod.c's packing) with the sync word at plo, pup (acq_sync), each holding the five
 * frame-state symbols 48-52 and the 36 header symbols after it. The code word: those 41 symbols'
 * Gray bits (the header descrambled), the upper carrier's symbol before the lower one's, 164 bits,
 * the first 12 XORed with 0xfaf (the whitening of symbols 48-50); bits 0-127 a multiple of G24 and
 * all of G36. Up to 4 wrong bits are corrected (the segment trailer's BCH decode). hdr: both
 * carriers' 72 plain header bits (lower first), corrected; *nseg: N, half the code word's length
 * byte (byte 12: header nibbles 19-20, upper and lower bits 38-41; its top two bits, 0 from the
 * bar, left out; 16 at most). Returns the bits corrected (0-4), -1 when the header fails (hdr as
 * received) */
int hdr_check(const uint8_t *lo, int plo, const uint8_t *up, int pup, uint8_t hdr[2][9], int *nseg);
/* After the final demod_feed of n symbols (header and the first 8 segments): the refinement layers
 * 0 and 1 of the stream of output 0 if in need (need bit 0), else of output 1 (bit 1), with
 * pcm_layers on; with need bits 2 and 3 (hq: the frame two bursts back awaits layer 2, layer 3,
 * i2s_hq_want) also those, scanning up to the 16th segment; the ones in time that this carrier does
 * not hold go to *skip bits 24 and 25 (pcm_other), those dropped for the deadline to bits 26 and 27
 * (the send task fetches them after the push, pcm_other, up to their frame's hand-off). Probes the
 * ID (its 4 symbols) of the segment each layer should be in (reach_at), then of each next segment
 * up to the 12th, and demodulates the whole segment when it is one of them (demod_span); they
 * follow the 8 audio segments, ordered by layer, then stream, so on a carrier with two streams they
 * sit in segments 8-11. len: the record's samples. Returns the symbols to decode, *skip the
 * segments before that not demodulated (for pcm_decode's need) */
int pcm_reach(demod_t *d, int len, int n, unsigned need, uint32_t *skip, int spare_us);
/* hq: after pcm_decode of the carrier pcm_reach served, the layers 2 and 3 it left (its skip bits
 * 24 and 25, as need bits 2 and 3, with the output in bits 0 and 1 as pcm_reach's) from the other
 * carrier, which the bar deals them to as well: h is that carrier's head on the first one's timing
 * and offset (demod_head) with a work buffer as long as the burst's symbols, sync at p; after the
 * push also the served carrier's own demodulator, for the layers pcm_reach dropped for the deadline
 * (its skip bits 26 and 27). Probes the IDs from the last segment down to the first layer 0 or 1
 * and demodulates and checks a match (demod_span), into o's lx and l23. Returns the segments taken
 */
int pcm_other(demod_t *h, int len, int p, unsigned need, pcm_out_t *o);
/* spare_us: time left from the end of the main pass to the anchor margin (LAT_US after the first
 * symbol). With less than REACH_US(k) for the k layer segments the block's shift brings beyond the
 * main pass the layers are skipped (counted in pcm_layskip) and the frame plays the centred base.
 * Layers 2 and 3 (need bits 2 and 3) need 0.5 ms less, as the frame two before, which they refine,
 * starts at the margin itself; with less left they are dropped first (layer 3, then layer 2), so a
 * frame keeps layers 0 and 1 when only those fit. The full-layer mode keeps this margin: a later
 * push holds the slot past the next burst's cut. REACH_US(k) is the reach and decode on air after
 * the main pass: the decode and the ID probes 0.25 ms and 0.45 ms a segment (centre, prof slow: two
 * segments and the probes up to 0.9 ms, the decode up to 0.22 ms; 229 symbols at 280 cycles are
 * 0.27 ms, the rest preemption), plus the 0.5 ms the margin keeps above the 99.9th percentile of
 * `lat`. A block with no layers due needs no reach */
#define REACH_US(k) (750 + 450 * (k))
extern uint32_t
    pcm_layskip; /* bursts whose layers pcm_reach skipped for the deadline (`stats` layskip) */
