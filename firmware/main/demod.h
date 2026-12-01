// SPDX-License-Identifier: GPL-3.0-only
/* pi/4-DQPSK demodulator of one carrier (demod.c). */
#pragma once
#include <stdint.h>

typedef struct {
    int n;      /* symbols */
    int pos48;  /* first symbol sample (reference of symbol 0's differential phase), 1/48 sample */
    int cfo_hz; /* residual carrier offset against the NCO */
    int q;      /* rms differential phase error, 0.25 degree units (255: too short) */
} demod_out_t;

#define DEMOD_LEAD 96 /* symbols emitted before the gate start */

extern uint32_t demod_rej[2]; /* carriers rejected: [0] record too short, [1] structure check */

/* State of one carrier's demodulation, kept across demod_feed calls */
typedef struct {
    const uint8_t *b;
    uint16_t *work;
    int start, dci, dcq, rej, k0, first, th,
        ip;        /* k0: next symbol, -1 before the timing estimate */
    int th0;       /* the preamble's carrier offset; th: refined on the first body chunk */
    int from, ref; /* from: demod_carrier's skip (0: none); ref: the next symbol computed follows
                      skipped ones */
    uint32_t inc, v;
    int32_t c4, s4, pr, pi, rc[2], rs[2];
    uint16_t prev;
    uint64_t e2;
    struct {
        int32_t r[16], i[16], dr, di; /* dr, di: the DC's filter output */
    } g[3];
} demod_t;

void demod_init(void);
/* b[0..len): burst with the gate's start and end sample; f_hz: carrier offset from the LO;
 * dci, dcq: DC to remove, mean 2v+1 code in Q8 (512 = 1 LSB; 0 for none).
 * Symbols go packed into work (4 per byte, first in the top bits); work holds len * 3 / 16 uint16.
 */
void demod_begin(demod_t *d, const uint8_t *b, int start, int32_t f_hz, int dci, int dcq,
                 uint16_t *work);
/* Demodulates what b[0..len) holds. final: len is the record length and end the burst's end;
 * finishes into o and returns the symbols (0: rejected). Else (the burst still arriving) end is a
 * lower bound of the end, only whole chunks inside both are demodulated, and it returns -1 (call
 * again) or 0 (rejected). The symbols, chunk boundaries and arithmetic are those of a single final
 * call. */
int demod_feed(demod_t *d, int len, int end, int final, demod_out_t *o);
/* After a final demod_feed that returned symbols: the symbols a..b-1 (counted as the output, as
 * demod_feed's) computed one at a time with demod_feed's filter and detection, the one before a
 * only as the reference (the decision feedback starts afresh there, as after demod_carrier's skip;
 * within the first 240 symbols plain differential detection, as demod_feed's angle detection
 * there); the rest of work is left as it is. len: the record length. Returns b, or less where the
 * record ends. Skipping a stretch costs nothing: the timing is open loop (fixed from the burst's
 * start) and the carrier offset fixed after the first KA symbols */
int demod_span(demod_t *d, int len, int a, int b);
/* The other carrier of d's burst for demod_span (after d's final demod_feed): d's symbol timing and
 * carrier offset (one transmitter clocks both carriers), the taps and the NCO step of the carrier
 * at f_hz; its symbols go to work. The frame-state symbols and header of that carrier then cost a
 * span of 42 symbols, against a demodulation of the burst's first 240 symbols (timing window, angle
 * detection) of their own */
void demod_head(demod_t *h, const demod_t *d, int32_t f_hz, uint16_t *work);
/* demod_begin and one final demod_feed. from: the symbols after the first 240 and before the
 * 48-symbol chunk holding symbol from (counted as the output, from DEMOD_LEAD before the gate
 * start) are not computed: dibit 0, as is the first one after them (0: none skipped) */
int demod_carrier(const uint8_t *b, int len, int start, int end, int from, int32_t f_hz, int dci,
                  int dcq, uint16_t *work, demod_out_t *o);
