// SPDX-License-Identifier: GPL-3.0-only
/* Interface between the receiver and the acquisition (acq_rules.c, acq.c). */
#pragma once
#include <stdbool.h>
#include <stdint.h>

#define CEN_KEEP (-9999)
/* The whitening generator (x^32 + x^31 + x^30 + x^10 + 1 and this state) was recovered from the
 * recordings: the received symbols XORed with the known header and segment structure give the
 * sequence, and the linear recurrence of that sequence gives the polynomial and the start state.
 * tests/sym_test.c verifies it symbol for symbol against the recorded bursts. */
#define WHITEN 0xC2B930D5u /* whitening LFSR state at symbol 53 */
#define G24 0x15D6DCBull   /* segment checks: bits 0-419 a multiple of G24, bits 0-455 of G36 */
#define G36 0x1CC2B989A1ull

/* radio.c, usb_io.c */
void say(const char *fmt, ...);
int64_t rx_tune(unsigned mhz,
                int cen_khz); /* retune, calibrate DC, verify (cen_khz CEN_KEEP: unchanged); us */
int64_t rx_hop(unsigned mhz, unsigned idx,
               unsigned blank_us);     /* LO only (idx 0 A, 1 B: own gain), gate blanked
                                           blank_us after; call time us */
extern volatile unsigned rx_settle_us; /* the hop's PLL settling sleep, us (`hop settle`) */
unsigned rx_agc(
    void); /* software AGC target rms (0.1 LSB) on the lane in use, 0 when the AGC is off or hw */
void rx_agc_hold(bool on); /* hold the software AGC's indices (acquisition dwells) */
#define GAIN_LANE 256      /* gain settings: PHY index + lane * GAIN_LANE */
void rx_gain(
    unsigned setting);      /* set the PHY gain index and lane (software AGC continues from them) */
unsigned rx_gain_now(void); /* the gain setting in use */
void rx_hop_seed(unsigned mhz, unsigned g); /* hop channel B's starting gain setting */
unsigned rx_gain_of(unsigned idx); /* the software AGC's setting for hop channel idx (0 A, 1 B) */
unsigned gain_max(void);           /* the top calibrated gain index (82 at most) */
void rx_ramp(unsigned idx,
             unsigned g); /* hop channel idx's next AGC index (coarse lane), applied at its hop */
unsigned rx_nf(void);     /* the gate's noise block power (status nf) */
void rx_dc_check(
    unsigned *run);  /* once a second while hopping: calibrate DC again when the tables went bad */
bool rx_trace(void); /* `trace on` or `trace miss` */
extern unsigned rx_agc_t; /* software AGC in-burst rms target, 0.1 LSB (stored with the pair) */

/* acq_rules.c and acq.c */
extern const uint64_t s_mask[2]; /* constant header bits matched, per stream (L, U) */
#define Q_SUSPECT 48             /* 12 deg */
#define BAD_S 3       /* partner below 30 % of the lock channel this long: search again */
#define REP_MAX 2     /* pair repairs per minute; beyond, the pair is kept (REPAIR held) */
#define PER100 903990 /* bursts on one channel: every other frame, 0.01 us (acq_period) */

/* acq_rules.c: header constants and the acquisition rules (host-testable) */
int acq_sync(const uint8_t *sym,
             int n); /* sync word (burst symbol 28) within the first LEAD + 120 symbols, -1 none */
extern int acq_sync_err; /* wrong symbols (0, 1) in the sync word acq_sync found last */
int acq_decode(const uint8_t *sym, int n, uint64_t *hdr,
               int *at); /* pcm.c: acq_sync, then pcm_head; *at: the
                         burst's first symbol */
int acq_match(const uint64_t id[2], unsigned have, uint64_t hdr);
int agc_step(unsigned rms, unsigned target); /* gain index change for one bar burst's in-burst rms,
                                                0.1 LSB (host-testable) */
unsigned agc_t(unsigned lane, unsigned t);   /* the AGC target on a lane (fine lanes wrap: lower) */
unsigned agc_move(unsigned rms, unsigned t, unsigned lane, int *g, int top,
                  unsigned *mem); /* AGC per bar burst, the lanes as the table's top: next lane, *g
                                     next index; *mem the channel's fold memory (NULL none) */
bool agc_fold(
    unsigned rms, unsigned gl, unsigned prev, unsigned pgl, unsigned t,
    unsigned *mem); /* failed burst at setting gl (previous burst prev at pgl): a fine-lane fold */
/* bursts the AGC steps on and takes decode results from: longer than this */
#define AGC_LEN_US 300
bool agc_decoded(unsigned rms, unsigned gl, unsigned len_us, bool failed, unsigned *prev,
                 unsigned *pgl, unsigned t,
                 unsigned *mem); /* a demodulated burst's result for the fold rule (gate.c
                                    agc_done): true a fold */
int agc_ramp(unsigned *empty, unsigned gl,
             int top); /* empty-slot ramp at a channel's hop: the new setting, -1 none */
bool gain_next(unsigned n, unsigned rms, unsigned t, int *g, unsigned *lane,
               int top); /* gain search: next setting
                          after a dwell, true: stop */
int acq_beacon(
    unsigned mhz); /* speaker beacon channel or its 8 MS/s image: no header-only bursts */
int acq_health(const unsigned hit[2], const unsigned aud[2],
               unsigned bad_pct); /* pair per second: 1 verified, -1 one channel bad */
int acq_alias_ch(const unsigned hit[2], const unsigned qs[2],
                 const unsigned qt[2]); /* pair per second: the channel that is an alias, -1 none */
int acq_second(const unsigned hit[2], const unsigned aud[2], const unsigned qs[2],
               const unsigned qt[2], bool partner, int *h,
               bool *sus); /* one second of the pair: the alias channel or -1, *h health, *sus */
unsigned
acq_confirm(unsigned qd,
            unsigned old); /* suspect level (0.25 deg) of a channel found again after its repair */
bool acq_repair_ok(int64_t rep[],
                   int64_t now); /* pair repair cap (2 a minute); rep: last repair times, us */
int64_t
acq_period(int64_t dt_us); /* one channel's burst period (0.01 us) from two bursts dt_us apart */
int acq_one_off(
    int64_t dt_us,
    int64_t per100); /* burst dt_us after a reference one frame off its channel's bursts */
int acq_side(int64_t dt_us, int64_t per100,
             unsigned lead); /* other group's burst dt_us after ours: our side, 0 none */
bool acq_side_due(
    unsigned want, unsigned side, bool heard,
    int64_t since_us); /* side check again: not the wanted side, 60 s on or audio after by=none */
int acq_hdr_side(
    uint64_t h);   /* lower-carrier header's group bits: 1 left (10 or 01), 2 right, 0 no vote */
#define THIRD_N 16 /* 01 votes in a row (no 10 or 11) that name the bar's third group */
unsigned
acq_vote(unsigned *st,
         int v); /* header side votes (v: acq_hdr_side, 01 as 3): the side once 4 in a row
                    agree, 3 (the third group) once THIRD_N of 01 come without a 10 or 11, else 0 */

/* acq.c: acquisition */
void acq_init(void);
bool acq_command(const char *line); /* false: not an acquisition command */
bool acq_on_grid(
    int64_t t_us); /* burst start on the hop slot grid, or on the one channel's own burst grid */
bool acq_agc_in(int64_t t_us,
                uint32_t len_us); /* a burst the software AGC steps on: on the grid, over 300 us */
bool acq_busy(void);              /* bursts must be dumped and demodulated */
bool acq_learn(unsigned c); /* c's half of the header constants unknown: demodulate both carriers */
bool acq_mute(void); /* I2S plays silence: the side check has not passed (chan left|right|bass) */
void acq_burst(
    int64_t t_us, unsigned mhz, uint32_t len_us, uint32_t pk_x16,
    unsigned rms); /* gate: burst closed, peak / floor
                                                                      x16, in-burst rms 0.1 LSB */
void acq_symbols(
    unsigned mhz, unsigned car, int64_t t_us, const uint8_t *sym, int n, int p, int cfo_hz,
    int cen_khz, unsigned q, unsigned rms, unsigned gl,
    const uint8_t *hdr); /* p: the sync word's symbol (acq_sync, -1 none); q: rms differential phase
                            error, 0.25 deg; rms: the gate's (0.1 LSB); gl: the gain setting the
                            burst was received at; hdr: the carrier's 72 header bits as the header
                            checks over both carriers passed and corrected them (hdr_check), NULL:
                            unverified, the bits as demodulated */
extern volatile unsigned acq_empty[2]; /* per hop channel: slots since its last burst that drove the
                                          AGC (gate.c agc_burst resets, the hop counts) */
extern volatile uint32_t acq_alias_n;  /* locks moved off an alias channel */
extern volatile uint32_t acq_repair_n; /* partners dropped by the health check */
extern volatile uint32_t acq_save_n;   /* NVS stores of the pair (save) */
