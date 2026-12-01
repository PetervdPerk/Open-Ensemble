// SPDX-License-Identifier: GPL-3.0-only
/* Burst gate rules: the gate's per-block arithmetic and decisions as pure inline functions (no
 * ESP-IDF calls), so the gate's IRAM code gains no calls and the host test (tests/gate_test.c) runs
 * the same code. The ring, the DMA position, the radio state and the slot hand-off stay in gate.c.
 * Callers: gate.c, host tests. */
#pragma once
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>

#define RATE_MSPS 8 /* 240 MHz / 30; any 240/(3k) keeps a fixed bus phase */
/* longest record: 2.5 ms. Bursts up to N = 14 fit with both pads (2.39 ms); N = 15 and 16 (2.54
 * and 2.69 ms with the pads) are cut here (GATE_CUT), the record ending 2.4 ms after the gate
 * opened: N = 15 keeps all its segments, an N = 16 burst (2.49 ms on air) loses its 16th segment on
 * each carrier (a layer 3, or the padding copy when it is last), and pcm_whole still takes it as
 * whole. Ceiling N = 15; 2.7 ms records keep N = 16 whole at the cost of slot memory and demod time
 */
#define SLOT_BYTES (2500 * RATE_MSPS)
#define PAD (100 * RATE_MSPS) /* 100 us before start and after end */
#define BLK 32                /* samples per power block (4 of them used) */
#define START_BLKS 1          /* blocks above threshold to open a burst */
#define END_BLKS 4            /* blocks below threshold - 3 dB to close it */
/* mode pcm: samples after the gate opens that hold the header and the plain L0/L1 set (53 + 36 + 8
 * x 228 = 1913 symbols): the demodulator's main pass */
#define PCM_END (2000 * 16 / 3)
/* mode pcm: the early cut, 4 segments later: layers 0 and 1 of the carrier's two streams (segments
 * 8-11), pcm_reach's for the played one */
#define PCM_CUT (PCM_END + 4 * 228 * 16 / 3)
#define TAIL 64 /* PCM modes: samples cut after PCM_CUT (the demodulator reads 24 past its end) */

/* Gate state between blocks. */
typedef struct {
    uint32_t nf;    /* noise block power, x64 per 4 samples; 0: the next block seeds it */
    int32_t di, dq; /* DC, Q16 code units */
    uint32_t start,
        last; /* burst: position of its first block, end of its last block above thr - 3 dB */
    uint32_t pk, amp, bpow,
        bn; /* burst: peak block power, peak level (0-7), power sum (>> 6), blocks */
    unsigned above,
        below;            /* blocks above the threshold (closed), below it - 3 dB (open) in a row */
    bool in_burst, early; /* early: the burst's PCM cut is queued (set by the caller) */
} gate_t;

enum {
    GATE_FIRST = 1,
    GATE_OPEN = 2,
    GATE_CLOSE = 4,
    GATE_CUT = 8,
    GATE_SWITCH = 16,
    GATE_EARLY = 32
};
/* gate_idle, gate_close and gate_run events */

/* Per byte (Q low nibble, I high nibble, two's complement): power ((2I+1)^2 + (2Q+1)^2) / 2
 * (mid-rise levels, 1..225) in bits 0-10, 2I+1 + 16 in bits 11-18, 2Q+1 + 16 in bits 19-26, so one
 * add per sample sums power, I and Q of 8 samples; amp: peak level max(|2I+1|, |2Q+1|) / 2, 0..7
 * (7: full scale). */
static inline void gate_tables(uint32_t tab[256], uint8_t amp[256])
{
    for (int v = 0; v < 256; ++v) {
        int q = 2 * (((v & 15) ^ 8) - 8) + 1, in = 2 * (((v >> 4) ^ 8) - 8) + 1;
        tab[v] = (in * in + q * q) / 2 | (uint32_t)(in + 16) << 11 | (uint32_t)(q + 16) << 19;
        amp[v] = (abs(in) > abs(q) ? abs(in) : abs(q)) / 2;
    }
}

/* Threshold factor x16 for db (10^(1/10) per dB). */
static inline uint32_t gate_thr_x16(unsigned db)
{
    uint32_t lin_x16 = 16;
    for (unsigned d = 0; d < db; ++d) lin_x16 = lin_x16 * 1259 / 1000;
    return lin_x16;
}

/* 4 samples of 32 (all of them took a third of the CPU), doubled to the scale of 8: each packed
 * field fits twice its 4-sample sum (power 4 x 225, I and Q 4 x 31). Taps 0, 9, 18, 27, not every
 * 8th: sampled at every 8th sample (1 MS/s) the two carriers 2 MHz apart fold together and, in part
 * of their beat, cancel through the ~33 us lead-in where both send the same symbols (late opens,
 * mid-burst closes); the taps sit on all 4 phases of that beat (period 4 samples), so they cannot
 * cancel together. They also spread over the symbol: at 1.5 Msym/s a symbol is 16/3 samples at 8
 * MS/s (a 32-sample block holds exactly 6), and the taps sit at 0, 1/16, 3/8 and 11/16 of a symbol
 * (4 different phases). The bar's clock is a few ppm off ours, so a fixed tap walks through the
 * symbol at a few Hz, and taps 0, 10, 16, 26 (2 symbol phases) read a steady burst 2.1-2.3 dB
 * p5-p95 apart at 8.6-9.6 Hz, the "level swing" the AGC stepped on (full-rate power steady within
 * 0.1 dB); these taps: 0.6 dB, the 4-sample sampling noise (gate_test test_tap_symbol_phase) */
static inline uint32_t gate_taps(const uint32_t *tab, const uint8_t *b)
{
    uint32_t w = tab[b[0]] + tab[b[9]] + tab[b[18]] + tab[b[27]];
    return w * 2;
}

/* DC: slow IIR of the I and Q means (256 blocks, 1 ms) */
static inline void gate_dc(gate_t *g, uint32_t w)
{
    int32_t si = (int32_t)(w >> 11 & 255) - 128, sq = (int32_t)(w >> 19 & 255) - 128;
    g->di += (si * 8192 - g->di) >> 8, g->dq += (sq * 8192 - g->dq) >> 8;
}

/* Block power around the DC, x64 per 4 samples, not below the 4-bit floor:
 * sum (c - d)^2 / 2 = sum c^2 / 2 - d . sum c + 4 |d|^2 over the 8 samples */
static inline uint32_t gate_power(const gate_t *g, uint32_t w)
{
    int32_t si = (int32_t)(w >> 11 & 255) - 128, sq = (int32_t)(w >> 19 & 255) - 128;
    int32_t ci = g->di >> 8, cq = g->dq >> 8;
    int32_t pc = (int32_t)(w & 2047) - ((ci * si + cq * sq) >> 8) + ((ci * ci + cq * cq) >> 14);
    return (pc > 8 ? pc : 8) * 32;
}

/* Noise floor between bursts: fast down (1/8 per block), slow up (1/512). */
static inline uint32_t gate_floor(uint32_t nf, uint32_t p)
{ return nf + (p < nf ? -((nf - p) >> 3) : (p - nf) >> 9); }

/* Burst |x| rms, 0.1 LSB (|x|^2 = power / 2), from the power sum and block count: the AGC input. */
static inline uint32_t gate_rms(uint32_t bpow, uint32_t bn) { return sqrtf(bpow * 12.5f / bn); }

/* The open/close state machine, one block at position pos (p: gate_power, thr: the threshold; the
 * caller seeds the floor and handles the LO blanking). Closed, gate_idle: the floor follows, a
 * block above thr opens (START_BLKS). Open, per block: gate_hold, then (PCM modes, not yet early)
 * gate_early, then gate_close. */

/* GATE_FIRST: first block above thr (the burst's start); GATE_OPEN: the burst opened. */
static inline unsigned gate_idle(gate_t *g, uint32_t pos, uint32_t p, uint32_t thr)
{
    unsigned e = 0;
    g->nf = gate_floor(g->nf, p);
    if (p > thr) {
        if (++g->above == 1) g->start = pos, e = GATE_FIRST;
        if (g->above >= START_BLKS)
            g->in_burst = true, g->early = false, g->below = 0, g->last = pos + BLK, g->pk = p,
            g->amp = g->bpow = g->bn = 0, e |= GATE_OPEN;
    } else g->above = 0;
    return e;
}

/* Blocks above thr - 3 dB extend the burst; peak, peak level (raw bytes b: clipping) and power sum.
 */
static inline void gate_hold(gate_t *g, const uint8_t *amp_tab, const uint8_t *b, uint32_t pos,
                             uint32_t p, uint32_t thr)
{
    if (p * 2 > thr) g->below = 0, g->last = pos + BLK;
    if (p > g->pk) g->pk = p;
    for (unsigned k = 0; k < BLK; k += 8) g->amp = amp_tab[b[k]] > g->amp ? amp_tab[b[k]] : g->amp;
    g->bpow += p >> 6, ++g->bn;
}

/* PCM modes: the slot needs only the audio segments and layers 0 and 1, so the burst is cut as soon
 * as those are in (up to about 0.5 ms before it ends; the close then only counts): true once the
 * block at pos completes PCM_CUT + TAIL samples. */
static inline bool gate_early(const gate_t *g, uint32_t pos)
{ return pos + BLK - g->start >= PCM_CUT + TAIL; }

/* END_BLKS blocks below thr - 3 dB close the burst (GATE_CLOSE); a burst that with both pads would
 * pass SLOT_BYTES is cut there (GATE_CLOSE | GATE_CUT, last moved back). 0: still open. */
static inline unsigned gate_close(gate_t *g, uint32_t p, uint32_t thr)
{
    if ((p * 2 <= thr && ++g->below >= END_BLKS) || g->last - g->start + 2 * PAD > SLOT_BYTES) {
        unsigned e = GATE_CLOSE;
        if (g->last - g->start + 2 * PAD > SLOT_BYTES)
            g->last = g->start + SLOT_BYTES - 2 * PAD, e |= GATE_CUT;
        g->in_burst = false, g->above = 0;
        return e;
    }
    return 0;
}

/* The noise floor and DC in the new lane's codes, 6 dB per lane (1 bit). Up: x4 is at or above the
 * new floor (it comes down within about 40 us, fast down); down: not under the 4-bit floor (256),
 * as the floor clamp keeps every block */
static inline void gate_lane_rescale(unsigned *lane, unsigned to, uint32_t *nf, int32_t *di,
                                     int32_t *dq)
{
    for (; *lane < to; ++*lane) *nf *= 4, *di *= 2, *dq *= 2;
    for (; *lane > to; --*lane) *nf = *nf / 4 > 256 ? *nf / 4 : *nf ? 256 : 0, *di /= 2, *dq /= 2;
}

/* Floor and DC per hop channel, in the lane they were taken in. The two channels of a pair differ
 * in gain, LO and the PHY's DC tables (a far pair measured about 2 LSB of DC on one channel against
 * 0.5 on the other); with one 1 ms DC filter for both, the DC left over from one channel's dwell
 * opened the gate early on the other and cost its lower carrier (618 kHz from DC). */
typedef struct {
    uint32_t nf; /* 0: not seen since the gate's reset */
    int32_t di, dq;
    unsigned lane;
} gate_ch_t;

/* The hop to channel to (0 A, 1 B), at its sample position; lane: the lane of the samples there.
 * Keeps the floor and DC of the channel left and takes channel to's (rescaled to lane); a channel
 * not seen yet carries them on. */
static inline void gate_hop(gate_t *g, gate_ch_t ch[2], unsigned *cur, unsigned to, unsigned lane)
{
    ch[*cur & 1] = (gate_ch_t){g->nf, g->di, g->dq, lane};
    gate_ch_t n = ch[(*cur = to) & 1];
    if (!n.nf) return;
    gate_lane_rescale(&n.lane, lane, &n.nf, &n.di, &n.dq);
    g->nf = n.nf, g->di = n.di, g->dq = n.dq;
}

/* DC tables gone bad: the DC calibration at a tune is measured on the air, and a lock played on
 * with 2.3 LSB of DC on both channels of a 4 MHz pair (against 0.0-0.5 on every other lock, the
 * tables measured at the same channel), 15 % of the slots missed for as long as the lock held; a
 * `cal` while hopping once left 4-7 LSB. dc: the gate's DC per hop channel (0 A, 1 B) and axis, Q8
 * in the coarse lane's codes (512 = 1 LSB), 0 for a channel not seen since the tune. Once a second
 * while hopping: true (calibrate again) when both channels sat over DC_OFF on an axis DC_OFF_S
 * seconds in a row (run counts them); one channel alone is a far pair's channel off the tables
 * measured on the other (about 2 LSB measured, gate_ch_t). The bad locks read 1.3 LSB or more in 9
 * of 10 seconds; a lock at 1.0-1.1 LSB played without a miss. Hopping only; one channel without a
 * partner is not checked */
#define DC_OFF 640 /* 1.25 LSB */
#define DC_OFF_S 3
static inline bool gate_dc_off(unsigned *run, const volatile int32_t dc[2][2])
{
    bool off = 1;
    for (int k = 0; k < 2; ++k) off &= abs(dc[k][0]) > DC_OFF || abs(dc[k][1]) > DC_OFF;
    *run = off ? *run + 1 : 0;
    if (*run < DC_OFF_S) return false;
    *run = 0;
    return true;
}

/* A hop's blank: from the PLL call's start (from) up to blank_us after its end (to); the DC filter,
 * the floor and the open rule skip these blocks, and a burst still open closes at its start (the
 * LO's settling otherwise held it open into the call). While the call runs, to is far ahead
 * (radio.c rx_hop). */
static inline bool gate_hop_blank(uint32_t pos, uint32_t from, uint32_t to)
{ return pos - from < to - from; }

/* One gate tick's inputs for gate_run (the radio's lane and hop positions and the PCM mode, read
 * once a tick) */
typedef struct {
    uint32_t lin_x16;         /* threshold factor x16 */
    uint32_t lane_at, hop_at; /* lane switch and hop positions */
    uint32_t bl;              /* the hop's blank end */
    bool lane_pend, hop_pend; /* the gate has not switched to them yet */
    bool early_ok;            /* PCM mode and no whole cut wanted: the early cut applies */
    uint32_t p, thr; /* out, GATE_EARLY: the block's power and threshold, for its gate_close */
} gate_tick_t;

/* The per-block rules in gate_task's order from *pos over every whole block before head (ring: mask
 * + 1 bytes), up to the first block with something for the caller to do: a lane switch or hop at or
 * before it (GATE_SWITCH, the block not yet run: the caller switches and calls again), the early
 * cut due (GATE_EARLY, the block run up to gate_close, which the caller runs after the cut), an
 * open (GATE_FIRST, GATE_OPEN) or a close (GATE_CLOSE, GATE_CUT); *pos is then that block's, else
 * the end with 0. The state is copied in and out, so that it stays in registers in here. */
static inline unsigned gate_run(gate_t *gs, gate_tick_t *t, uint32_t *pp, uint32_t head,
                                const uint8_t *ring, uint32_t mask, const uint32_t *tab,
                                const uint8_t *amp_tab)
{
    gate_t g = *gs;
    uint32_t pos = *pp, lin_x16 = t->lin_x16, lane_at = t->lane_at, hop_at = t->hop_at, bl = t->bl;
    bool lane_pend = t->lane_pend, hop_pend = t->hop_pend, early_ok = t->early_ok;
    unsigned e = 0;
    for (; head - pos >= BLK; pos += BLK) {
        if ((lane_pend && pos - lane_at < 0x80000000u) ||
            (hop_pend && pos - hop_at < 0x80000000u)) {
            e = GATE_SWITCH;
            break;
        }
        if (gate_hop_blank(pos, hop_at,
                           bl)) { /* LO hop: the PLL call and its settling, no DC, floor or open */
            g.above = 0;
            if (!g.in_burst) continue;
            g.in_burst = false; /* a burst still open ends at the call's start (one just opened, no
                                   block held: none) */
            if (!g.bn) continue;
            e = GATE_CLOSE;
            break;
        }
        const uint8_t *b = ring + (pos & mask);
        uint32_t w = gate_taps(tab, b);
        gate_dc(&g, w);
        uint32_t p = gate_power(&g, w);
        if (!g.nf) g.nf = p;
        uint32_t thr = (uint64_t)g.nf * lin_x16 / 16;
        if (!g.in_burst) {
            if ((e = gate_idle(&g, pos, p, thr))) break;
        } else {
            gate_hold(&g, amp_tab, b, pos, p, thr);
            if (!g.early && early_ok && gate_early(&g, pos)) {
                t->p = p, t->thr = thr, e = GATE_EARLY;
                break;
            }
            if ((e = gate_close(&g, p, thr))) break;
        }
    }
    *gs = g, *pp = pos;
    return e;
}
