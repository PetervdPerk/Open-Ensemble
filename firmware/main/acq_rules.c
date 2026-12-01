// SPDX-License-Identifier: GPL-3.0-only
/* Acquisition rules: pure functions (no ESP-IDF calls), built into the host tests too. Callers:
 * acq.c, and gate.c (agc_move for the software AGC). The channel acquisition and lock they serve:
 *
 * Header constants: after descrambling (LFSR 0xC2B930D5 from symbol 53) the first 40
 * header bits of each stream hold 73 constant bits: U 0-39 and L 0-35 without
 * L 14 and L 20-21, bits of the status word (header nibbles 7-10, bits 14-21 of both). The mask
 * matches 62 of them: not bits 16-21 of both nor L 15, which header messages and announcements
 * change while the frames carry audio. L is the lower carrier's header, U the upper one's, whatever
 * streams they carry. The receiver learns each half from a carrier whose segment 0 passes the 24-
 * and 36-bit checks (audio), the first one only from a burst on both carriers (acq_symbols: the
 * channel's centre), then accepts a burst when its header matches under the mask and it carries
 * audio or, header only, sits within OFF_TOL of the bar's carrier offset and off the speaker beacon
 * channels 5855/5865 and their images (speakers sit 23-37 kHz above the bar). */
#include <stdlib.h>
#include <string.h>
#include "acq.h"

#define LEAD 96 /* demod.c emits symbols from 96 before the gate opened */

/* L, U; header bit 0 = 1 << 39. The two halves of one 80-bit mask over the header word (header
 * nibbles 0-19 in code order): the lower carrier's the low two bits of each nibble, the upper's the
 * high two */
const uint64_t s_mask[2] = {0xFFFC03FFF0ull, 0xFFFF03FFFFull};

static int symk(const uint8_t *s, int i) { return s[i >> 2] >> (6 - 2 * (i & 3)) & 3; }

/* The sync word ('0123' x 5 at burst symbol 28) within the first LEAD + 120 symbols of the symbols
 * s (demod.c packing): its first symbol, -1 none. A sync word at p holds a whole byte from symbol 4
 * ceil(p / 4), which reads k, k + 1, k + 2, k + 3 (mod 4) with k = 4 ceil(p / 4) - p; the scan
 * takes the bytes in order, each such byte naming one p, and checks the 20 symbols there, so the
 * first p found is the first sync word, as a symbol-by-symbol search finds it at a quarter of the
 * reads. Without an exact one the first p with one wrong symbol of the 20 is taken (acq_sync_err
 * 1): on a weak channel a burst demodulated whole was otherwise lost at its sync word; the header
 * check and the segment checks still guard a wrong position (host check: acq_test.c,
 * test_sync_search) */
int acq_sync_err;
int acq_sync(const uint8_t *s, int n)
{
    static const uint8_t whole[4] = {0x1b, 0x6c, 0xb1, 0xc6}; /* 0123, 1230, 2301, 3012 */
    int lim = (n < LEAD + 120 ? n : LEAD + 120) - 20;
    acq_sync_err = 0;
    for (int b = 0; 4 * b - 3 <= lim; ++b) {
        int k = s[b] >> 6, p = 4 * b - k, i = 0;
        if (s[b] != whole[k] || p < 0 || p > lim) continue;
        for (; i < 20 && symk(s, p + i) == (i & 3); ++i) {}
        if (i == 20) return p;
    }
    for (int p = 0; p <= lim; ++p) {
        int e = 0;
        for (int i = 0; i < 20 && e < 2; ++i) e += symk(s, p + i) != (i & 3);
        if (e < 2) return acq_sync_err = 1, p;
    }
    return -1;
}

/* Stream whose known half of the header constants matches hdr under the mask, else -1 */
int acq_match(const uint64_t id[2], unsigned have, uint64_t hdr)
{
    for (int h = 0; h < 2; ++h)
        if ((have >> h & 1) && !((hdr ^ id[h]) & s_mask[h])) return h;
    return -1;
}

static int db(double r) /* 20 log10(r), rounded (1 dB steps; no libm) */
{
    int d = 0;
    for (; r > 1.0593; r /= 1.122) ++d;
    for (; r < 0.944; r *= 1.122) --d;
    return d;
}

/* Software AGC step for one of the bar's bursts (0.1 LSB in-burst |x| rms), applied to the index
 * that burst was received at: toward the target when outside target +- 8, 2 to 6 indices, else
 * none. An index moves the reading 0.93-0.99 dB at once below clipping (measured hopping at fixed
 * indices with the AGC off), with no settling after a change, so the step is the error in dB:
 * unclipped it lands at about the target (under the band, and the fine lanes' 35-42 over theirs,
 * before the fold). On the coarse lane over the band the 4-bit samples clip (from about 4 LSB rms;
 * the phase survives clipping: the band, target 54, holds the phase error lowest and clear of the
 * losses from about 70) and the reading compresses to 3-4.5 per index (centre 66.5, 73.5, 79.5 at
 * 72, 74, 76, 89 at 81), so the dB error undershoots (1-4 there: +12 dB took 6 bursts out of the
 * band); a quarter of rms - target is larger there and taken: 63-65 step 2, 66-69 3, 70-73 4, 74-77
 * 5, from 78 6, each landing at 69-70.2 on the centre's table (readings 52-58, 2 dB over the band's
 * bottom for the burst noise; +12 dB now 2 bursts out of the band). The reading used to
 * swing 2.1-2.7 dB peak to peak at 8.4-9.6 Hz (the gate's taps on 2 of a symbol's 8 phases,
 * gate_rules.h gate_taps), and one-index steps near the band kept that from stepping edge to edge;
 * the taps now read it within 0.6 dB */
int agc_step(unsigned rms, unsigned target)
{
    if (rms + 8 >= target && rms <= target + 8) return 0;
    int d = abs(db((double)target / (rms ? rms : 1))), c = ((int)rms - (int)target) / 4;
    d = c > d ? c : d;
    d = d < 2 ? 2 : d > 6 ? 6 : d;
    return rms < target ? d : -d;
}

/* The AGC target on a lane: the coarse lane clips (target t, into clipping); the fine and ultrafine
 * lanes keep the sign bit and three lower bits, so beyond 8 LSB a sample's magnitude folds back
 * toward 0 with its sign kept. The reading then stops rising: measured at fixed indices on the fine
 * lane, rms 26, 32, 40, 50 at indices 64-70 decoded 100 %, at 72 the reading stayed at 52-54 while
 * 30-100 % of the bursts failed, above it nothing decoded. With target 40 (band top 48) the AGC
 * held 5777 at 72 on readings of 44-48 and lost a third of its bursts. At 32 the envelope peaks of
 * the two carriers (crest 1.3-2.5) already reach the fold edge (8 LSB) and a walk lost the fine
 * lane's bursts at readings 40-49 (12 of 22, 30-39: 2 of 30); 26 leaves 2 dB under 40 for the
 * level's 8-9 Hz swing (crest 1.35 dB) and a rising edge (host check: acq_test.c, a folding lane)
 */
#define LANE_T 26
unsigned agc_t(unsigned lane, unsigned t) { return lane && t > LANE_T ? LANE_T : t; }

/* Software AGC for one of the bar's bursts received at index *g (gain table, about 1 dB each, top
 * the highest) on lane: the lane to use next, *g its index (unclamped). The lanes extend the table
 * at its top, each 6 dB more (one ADC bit): at the top index and below the band and below the next
 * lane's target (26) the next lane, at the index that puts the burst on that lane's target; on a
 * fine lane, the lane below as soon as its index for the target lies 2 or more under the top. The
 * coarse lane decodes down to about rms 25 (recorded walk: coarse readings 20-29 decoded 12 of 14),
 * so it is kept at the top on readings 26-45: measured, a one-burst dip took 5777 to the top, a
 * reading of 43 there moved it to the fine lane although the level had recovered, and the next
 * burst folded (lost). Hysteresis between entry and exit: coarse reading 26 at the top against the
 * coarse target 54 two indices under it (68 at the top), about 8 dB; fine to ultrafine, entry under
 * the band (18) against 26 two indices under the top, about 5 dB. So a steady level never changes
 * lanes back and forth. A fine-lane reading past its band top + 8 (42) is a fold (it stops at 52-63
 * whatever the level): back to the coarse lane at the top index, where the lane was entered
 * (measured: the level returned 2 bursts after the entry and 3 folded bursts were lost while the
 * index stepped down the fine lane 2 a burst). The fine lane is entered again only on a coarse
 * reading under 26 at the top. A reading above the band on a fine lane (a rising level) leaves it
 * earlier, when the lane below reads 4 over its entry level at the top (coarse 30, fine 22): the
 * next burst is read on the lane that cannot fold (on a recorded walk fine 43 and 44 at 78 were
 * each followed by a folded, lost burst), and the 4 over the entry keeps a steady level from coming
 * straight back. Else agc_step on the lane's target.
 * Fold memory (*mem, per channel, NULL none; C5VRX blocks a folded row for 300 ms): after a fold
 * the coarse lane is kept for FOLD_MEM of the channel's bursts (300 ms) unless one of its bursts
 * fails to decode (agc_fold), so a level that dips again within one crossing of the path is not met
 * on the fine lane once more (recorded walk: one crossing went fine, ultrafine, coarse and fine
 * again, 11 bursts lost). */
#define FOLD_MEM 33
unsigned agc_move(unsigned rms, unsigned t, unsigned lane, int *g, int top, unsigned *mem)
{
    int d = agc_step(rms, agc_t(lane, t));
    double r = rms ? rms : 1;
    bool fold = lane && rms > agc_t(lane, t) + 16;
    if (mem) *mem = fold ? FOLD_MEM : *mem ? *mem - 1 : 0;
    if (fold) return *g = top, 0;
    if (d > 0 && *g >= top && lane < 2 && rms < agc_t(lane + 1, t) && !(lane == 0 && mem && *mem))
        return *g = top - db(2 * r / agc_t(lane + 1, t)), lane + 1;
    int e =
        lane ? db(2 * agc_t(lane - 1, t) / r) : 0; /* the lane below: index change to its target */
    if (lane && (*g + e <= top - 2 ||
                 (d < 0 && *g + db(2 * (agc_t(1, t) + 4 - 8 * (lane > 1)) / r) <= top)))
        return *g += e, lane - 1;
    return *g += d, lane;
}

/* A burst on a fine lane that failed to decode while reading above the band (> 34) is a fold: the
 * channel's next burst goes to the coarse lane at the top index, as on a reading past 42. One
 * reading cannot tell a fold at 35-42 from a steady level (agc_move keeps the fine lane within 4-5
 * indices of the top there), the failure can (on a recorded walk fine readings 40-49 failed 12 of
 * 22, the coarse lane at those readings 0 of 20 185). A failure at or under the band (a deep
 * shadow) is no fold and changes nothing. No flapping: agc_move enters the fine lane again only on
 * a coarse reading under 26 at the top, at the index that puts the fine reading on its target (26),
 * so a steady level reads there under this rule's threshold. Also a fold: a failed fine-lane burst
 * at or above the target that reads 4 dB or more over the channel's previous fine-lane burst (prev
 * at setting pgl, 0 none), moved to this burst's setting gl (index + lane * GAIN_LANE; 1 dB an
 * index, 6 dB a lane): a jump the level rose by, the fold reading low (recorded walk replay: 7 lost
 * slots saved against 5 by the reading alone). The AGC's own steps are taken out, so climbing the
 * fine lane under a shadow is no jump. A fold starts the fold memory *mem (agc_move); a failed
 * burst on the coarse lane ends it. Caller: agc_decoded (gate.c agc_done, from the decode in
 * pipeline.c) */
bool agc_fold(unsigned rms, unsigned gl, unsigned prev, unsigned pgl, unsigned t, unsigned *mem)
{
    unsigned lane = gl / GAIN_LANE, a = agc_t(lane, t);
    int d =
        (int)(gl % GAIN_LANE) - (int)(pgl % GAIN_LANE) + 6 * ((int)lane - (int)(pgl / GAIN_LANE));
    bool f = lane && (rms > a + 8 ||
                      (rms >= a && prev && pgl >= GAIN_LANE && db((double)rms / prev) - d >= 4));
    if (f || !lane) *mem = f ? FOLD_MEM : 0;
    return f;
}

/* A demodulated burst's result (gate.c agc_done) as the fold rule takes it: a burst of AGC_LEN_US
 * or less (a 64 us silence frame, which car 3 reports as failed, a reply, a fragment of a shadowed
 * burst) changes nothing, as for the AGC's step (acq_agc_in): it would clear the fold memory (a
 * failed coarse burst), fold a fine lane on its reading, or become the jump rule's previous burst.
 * A longer one becomes the channel's previous burst (*prev reading at setting *pgl) and, failed
 * (and the AGC free to act), goes to agc_fold with the one before. True: a fold */
bool agc_decoded(unsigned rms, unsigned gl, unsigned len_us, bool failed, unsigned *prev,
                 unsigned *pgl, unsigned t, unsigned *mem)
{
    if (len_us <= AGC_LEN_US) return false;
    unsigned p = *prev, pg = *pgl;
    *prev = rms, *pgl = gl;
    return failed && agc_fold(rms, gl, p, pg, t, mem);
}

/* Empty-slot ramp while hopping, per channel: *empty counts the channel's slots since its last
 * burst that drove the AGC (acq_agc_in), or since its last silence frame (acq_symbols: header-only,
 * 64 us, N = 0), the slot ahead included. Past RAMP_N the index gl rises 6 (agc_step's largest
 * step) at each of the channel's hops, up to top: a channel whose bursts sink under the gate, or
 * into fragments too short for the AGC, gets no reading to step on, and the gate's idle ramp waits
 * for 100 ms without a burst on either channel (the other one's every 9 ms defeats it). Returns the
 * new setting, -1 none. Any lane, the lane kept: a fine lane at its top already sits at or above
 * the coarse top's gain, so the ramp never changes lanes (a channel that faded on the fine lane
 * never ramped and ended in a LOST). A ramped channel that then reads high is placed by agc_move as
 * any reading: a coarse step down (the coarse lane clips, never folds), on a fine lane its fold and
 * exit rules */
/* no run of 2 or more empty slots in 53 k steady slots (recorded traces), only in deep shadows */
#define RAMP_N 2
int agc_ramp(unsigned *empty, unsigned gl, int top)
{
    int g = (int)(gl % GAIN_LANE), l = (int)(gl - g);
    return ++*empty > RAMP_N && g < top ? l + (g + 6 > top ? top : g + 6) : -1;
}

/* Gain search, one dwell: n of the bar's bursts (header constants) seen at the setting (*g, *lane),
 * rms the highest. Nothing of the bar: up 6 indices to the top (on the coarse lane): the bar
 * decodes over readings 30-66, 6.8 dB, so a 6-index step (5.6-6 dB) cannot pass it and lands
 * under 60. Below the band: up by the error in dB (agc_step, 2-6), then at the top the AGC's own
 * move (the next lane, then up the fine lane). From 40 the top is 8 dwells away (3 a dwell: 15). In
 * or above the band, or nowhere further: true, the search ends there (the AGC takes over); else
 * false and *g, *lane the next setting. */
bool gain_next(unsigned n, unsigned rms, unsigned t, int *g, unsigned *lane, int top)
{
    int g0 = *g;
    unsigned l0 = *lane;
    if (!n || (!*lane && *g < top && agc_step(rms, t) > 0)) {
        if (*lane || *g >= top) return true;
        int d = n ? agc_step(rms, t) : 6;
        return *g = *g + d > top ? top : *g + d, false;
    }
    if (agc_step(rms, agc_t(*lane, t)) <= 0) return true;
    *lane = agc_move(rms, t, *lane, g, top, NULL);
    *g = *g > top ? top : *g;
    return *g == g0 && *lane == l0;
}

/* Side check again while the side is not the wanted one (unknown, or the other group not found at a
 * weak position), every SIDE_RETRY_S, one attempt each: an attempt stops playback for up to
 * about 2.5 s (the group bits on our group, the other group's sweep). heard: the last check had no
 * audio to judge (by=none) and audio plays now: at once. A fixed period, also where no other group
 * exists (2.5 s a minute) */
#define SIDE_RETRY_S 60
bool acq_side_due(unsigned want, unsigned side, bool heard, int64_t since_us)
{ return want && side != want && (heard || since_us >= SIDE_RETRY_S * 1000000LL); }

/* Speaker beacon channels 5855/5865 and their images 8 MHz away (at 8 MS/s 5855 folds onto 5847 and
 * 5863, 5865 onto 5857 and 5873): the beacons carry the bar's constant header bits without audio,
 * so no header-only acceptance there and the partner search skips them. 5865 also carries the bar's
 * third group, whose audio bursts are accepted and then rejected by the group-bit vote (acq_vote 3)
 */
int acq_beacon(unsigned mhz)
{
    for (unsigned b = 5855; b <= 5865; b += 10)
        if (mhz == b || mhz + 8 == b || mhz == b + 8) return 1;
    return 0;
}

/* One second of the locked pair: accepted (hit) and audio bursts per channel (1: partner, 0 none).
 * 1 verified: both carry audio at a healthy rate, each at least 60 % of the other, or, in a second
 * without audio on either (the bar silent), both are hit at the full rate (90 % of 110.6/s): sparse
 * content (test tones) otherwise held the first store of the pair back to the first 5 s with audio;
 * -1: one channel below bad_pct % of the other, healthy one; else 0. Fixed rates for the bar's 110
 * bursts/s per channel */
#define HEALTHY 40
#define FULL 100
int acq_health(const unsigned hit[2], const unsigned aud[2], unsigned bad_pct)
{
    int w = hit[1] < hit[0];
    if (hit[!w] >= HEALTHY && hit[w] * 100 < hit[!w] * bad_pct) return -1;
    if (!aud[0] && !aud[1]) return hit[0] >= FULL && hit[1] >= FULL;
    return aud[0] >= HEALTHY && aud[1] >= HEALTHY && aud[0] * 10 >= aud[1] * 6 &&
           aud[1] * 10 >= aud[0] * 6;
}

/* One second of a hopping pair: the channel (0, 1) whose accepted bursts' summed q (0.25 deg) is
 * above its suspect level qt on average while the other one is below its own at a healthy rate: an
 * alias of the true channel; else -1. Measured: the alias 5797 of 5805 ran at 65 % of 5773's hits
 * (q 13 against 6 deg), its AGC at 82, and passed the 60 % rate rule. qt is Q_SUSPECT (12 deg), or
 * for a channel the partner sweep found again after an alias repair (acq_confirm) its mean q then
 * plus Q_MARGIN: a weak true channel reads the same 12-15 deg as that alias (measured, 5801 on the
 * fine lane at 4-5 dB under 5809: 12-15 deg every second, 6-12 sweeps per 10 min, each finding
 * 5801) */
#define Q_MARGIN 16 /* 4 deg */
int acq_alias_ch(const unsigned hit[2], const unsigned qs[2], const unsigned qt[2])
{
    int s0 = qs[0] > qt[0] * hit[0], s1 = qs[1] > qt[1] * hit[1];
    return s0 != s1 && hit[s0] >= HEALTHY ? s1 : -1;
}

/* One second of the locked pair as the lock loop judges it: *sus a channel above its suspect level
 * qt, *h acq_health at 30 % (60 % while suspect); the alias channel (acq_alias_ch, with a partner)
 * or -1. The loop repairs after BAD_S seconds in a row with *h < 0 or an alias channel. */
int acq_second(const unsigned hit[2], const unsigned aud[2], const unsigned qs[2],
               const unsigned qt[2], bool partner, int *h, bool *sus)
{
    *sus = qs[0] > qt[0] * hit[0] || qs[1] > qt[1] * hit[1];
    *h = acq_health(hit, aud,
                    *sus ? 60 : 30); /* partnerless: hit[1] 0, a healthy lock searches again;
                                      * suspect (an alias of the partner): below 60 % */
    return partner ? acq_alias_ch(hit, qs, qt)
                   : -1; /* one channel suspect, the other healthy: an alias */
}

/* Suspect level of a channel the partner sweep found again (it measured the 8 MHz neighbours, where
 * an alias's true channel sits 12-16 dB stronger) after a repair of it at mean q qd (0.25 deg): its
 * alias trigger moves to qd plus Q_MARGIN, never down (old: the level of an earlier confirmation of
 * the same channel). The evidence that changes is the phase error; a channel that also loses its
 * rate is still caught by the rate rule. */
unsigned acq_confirm(unsigned qd, unsigned old)
{
    unsigned q = qd + Q_MARGIN > Q_SUSPECT ? qd + Q_MARGIN : Q_SUSPECT;
    return q > old ? q : old;
}

/* A pair repair at now (us): allowed unless REP_MAX repairs already fell within the last minute; an
 * allowed one is recorded. rep: the last REP_MAX repair times, oldest first, 0 none. Beyond the cap
 * the channel is weak, not wrong. */
bool acq_repair_ok(int64_t rep[], int64_t now)
{
    if (rep[0] && now - rep[0] < 60000000) return false;
    memmove(rep, rep + 1, (REP_MAX - 1) * sizeof(rep[0])), rep[REP_MAX - 1] = now;
    return true;
}

/* Bursts on one channel: every other frame, 9039.9 us nominal (0.01 us). Against the receiver's
 * clock the bar's period is measured 1-29 ppm long (per= in # PSEARCH; the spread is the receivers'
 * crystals), up to 30 us over a 1 s partner search against the +-50 us window, so the search
 * measures it first. */
int64_t acq_period(int64_t dt_us)
{
    int64_t n = (dt_us * 100 + PER100 / 2) / PER100, p = n > 0 ? dt_us * 100 / n : PER100;
    return llabs(p - PER100) * 2000 < PER100
               ? p
               : PER100; /* beyond 500 ppm: a burst was missed or misread */
}

/* A burst dt_us after a reference burst sits one frame (half the period per100) off it, within 50
 * us. The other speaker's group hops in the same frames but about 100 us later (5795/5803 against
 * 5773/5785). */
int acq_one_off(int64_t dt_us, int64_t per100)
{
    int64_t d = (dt_us * 100 % per100 + per100) % per100;
    return llabs(d - per100 / 2) < 5000;
}

/* The two hop groups carry the same header constants; what tells them apart on air is their order
 * in the frame: the other group's bursts sat 80 us, 660 us and 5-60 us (three recordings) after the
 * group holding 5773. For a burst of the other group dt_us after one of ours: our side (1 left, 2
 * right) when lead (1, 2) is the side whose group leads; 0 when it sits within 25 us of our frame
 * grid (our own group, its aliases) or within 200 us of half a frame (no order). lead 1 also tests
 * a burst for the other group (nonzero). The order is inferred from three recordings; a bar that
 * swaps it after a power cycle needs `chan learn` again */
int acq_side(int64_t dt_us, int64_t per100, unsigned lead)
{
    int64_t f = per100 / 2,
            d = ((dt_us * 100 % f) + f + f / 2) % f - f / 2; /* -f/2 .. f/2, 0.01 us */
    if (llabs(d) < 2500 || llabs(d) > f / 2 - 20000) return 0;
    return d > 0 ? lead : 3 - lead;
}

/* Group bits: lower-carrier header bits 36-37 (byte 4, mask 0x0c) read 11 on the right group in
 * every frame and 10 or 01 on the left group, with or without the subwoofer, on header-only bursts
 * too (1.49 million labelled headers over 6 channel plans, 8 single frames read wrong, 7 of them on
 * a weak channel). The left group reads 10 in every cycle: on its start step and its last two steps
 * with the subwoofer, in every frame without it. The bar's third group (5865/5871 so far, L1 and U1
 * only, no L0: no speaker feed) reads 01 in every frame (acq_vote tells it from the left group).
 * The mask of the constant header bits clears them. Gate: byte 0 0x00, byte 3 0xd9, byte 4 0xb0
 * under 0xf0: values measured on the bar family's headers (learned from the air, as the constant
 * header bits are). 1 left (10 or 01), 2 right, 0 no vote */
int acq_hdr_side(uint64_t h)
{
    if ((h >> 32 & 0xff) || (h >> 8 & 0xff) != 0xd9 || (h & 0xf0) != 0xb0) return 0;
    return (h >> 2 & 3) == 3 ? 2 : h >> 2 & 3 ? 1 : 0;
}

/* Header side votes, v from acq_hdr_side with 01 as 3: *st = 01 votes in a row << 5 | votes in a
 * row << 2 | their side. A 10 or 11 vote counts toward its side (a different side starts again) and
 * ends a run of 01; a 01 vote leaves the side's run, so the left group's 10 votes add up across its
 * 01 steps. The side once 4 in a row agree; 3 (the third group) once THIRD_N votes of 01 come
 * without a 10 or 11 between (then kept: later votes change nothing), else 0. Measured on one
 * channel of the left group from every recorded start point: left after 7 votes (median), at most
 * 16; 01 runs of 2, up to 8 where the recording lost the 10 bursts between; never the third group
 * at THIRD_N 12 or more */
unsigned acq_vote(unsigned *st, int v)
{
    unsigned s = *st & 3, n = *st >> 2 & 7, r = *st >> 5;
    if (n < 4 && v == 3) {
        if (++r >= THIRD_N) s = 3, n = 4;
    } else if (n < 4 && v) r = 0, n = (int)s == v ? n + 1 : 1, s = v;
    *st = r << 5 | n << 2 | s;
    return n >= 4 ? s : 0;
}

/* Carrier follow (car 4, the feeds whose stream the bar moves between the carriers): each burst
 * demodulates first the carrier that held the played stream last (*car), and the other one only
 * when the stream is missing from the first one's frame and there is time (spare) before the
 * playout deadline. A stream found on the other carrier moves *car there (*sw counts the moves);
 * found on neither, *car stays. After carrier c's frame (has: the stream is in it): true when the
 * other carrier is to be demodulated too. The bar moves a stream rarely (at content changes in the
 * captures), so a feed costs about one carrier's demodulation (car 3: two) */
bool cf_step(unsigned *car, uint32_t *sw, unsigned c, bool has, bool spare)
{
    if (has && c != *car) *car = c, ++*sw;
    return !has && c == *car && spare;
}
