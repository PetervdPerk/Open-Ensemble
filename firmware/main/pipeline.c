// SPDX-License-Identifier: GPL-3.0-only
/* Send task: takes each cut burst from the slot, demodulates one or both carriers (demod.c), hands
 * the symbols to the acquisition (acq_symbols), decodes the audio (pcm.c) and pushes it to I2S,
 * writes the IQ, symbol, PCM and dropped-burst records to USB, and prints the once-a-second status
 * and profile lines. Owns the demodulator's work buffer, the PCM frame, the cycle and latency
 * counters and the `prof slow` task list. Callers: main.c starts send_task. */
#include <stdio.h>
#include <string.h>
#include "esp_cpu.h"
#include "esp_heap_caps.h"
#include "esp_rom_crc.h"
#include "esp_timer.h"
#include "acq.h"
#include "demod.h"
#include "i2s_out.h"
#include "rx.h"

/* car 4 (carrier follow): the other carrier is demodulated only this soon after the burst start.
 * Its demod and decode (about 2 ms) then push the frame by about 7.5 ms: up to 1.5 ms past its
 * hand-off (anchored 6.0-7.1 ms after the burst, LAT_US in i2s_out.h), inside the patch rule's 2
 * DMA buffers, where a late frame is still written into the queued buffers and plays whole. The
 * first carrier's push comes 4-4.5 ms after the burst on air */
#define CF_SPARE_US 5500
/* hq: a layer 2 or 3 segment fetched after the push: the ID probes, its demodulation (229 symbols)
 * and check, with preemption, as REACH_US's per segment */
#define HQ_SEG_US 450
unsigned s_cf; /* car 4: the carrier that held the played stream last (0 lower, 1 upper),
                  demodulated first */
uint32_t
    s_cf_sw; /* car 4: moves of the played stream to the other carrier since the feed was set */
static uint16_t
    s_work[SLOT_BYTES * 3 / 16 / 8 + 8]; /* demod: packed symbols of one carrier (4 per byte) */
/* this second: symbols sent, cycles in demod, gate, header decode (acq) and after the demod (acq,
 * CRC, USB); lowest demod cycles per symbol of a burst */
static uint32_t s_acq_cyc, s_syms, s_dem_cyc, s_ovh_cyc, s_min_cps = ~0u;
static uint32_t s_reach_cyc; /* pcm_reach cycles this second: in s_dem_cyc (dem), # PROF reach, not
                                in all or send */
static uint32_t s_pcm_cyc, s_pcm_max; /* pcm_decode cycles this second, most in one burst */
static uint32_t s_lat_sum, s_lat_n,
    s_lat_max; /* this second: burst time (first symbol) to the I2S push, us */
/* LP SRAM, with pcm.c's tables: [0] written once per burst; [1] car 3, 4: the first carrier's frame
 * with a phase group filled in, kept while the other carrier is tried */
pcm_out_t *s_pcm;
extern uint32_t demod_prof[8];
uint32_t s_sent_bytes, s_norec; /* cut bursts without a symbol record */
/* frames pushed with every refinement layer their shift has (layers 0 and 1, at least one), with
 * one missing (the output pcm_reach serves, pcm layers on): `stats` lay, nolay; skipped reaches:
 * pcm_layskip (layskip) */
uint32_t s_lay, s_nolay;
static demod_t s_dem; /* the carrier being demodulated (demod_slot, pcm_reach); not on the stack
                       * (taps): task stacks can land in slow LP SRAM */
/* The header checks over both carriers (hdr_check) on every burst: after the first carrier's
 * demodulation the other carrier's five frame-state symbols and header (41 symbols, the one before
 * them as the reference) on its timing and at its sync word's place (demod_head, demod_span) into
 * s_head, while the slot still holds the burst; a head the timing does not fit fails the checks.
 * Bursts whose header passed, passed after correction, failed (`stats` hdrok, hdrfix, hdrfail); the
 * cycles of the head and the checks, and their count (# PROF hdr: cycles per burst) */
static demod_t s_hd;
static uint16_t s_head[36]; /* symbols up to LEAD + 120 + 41 */
uint32_t s_hdr_ok, s_hdr_fix, s_hdr_fail;
static uint32_t s_sync1; /* bursts whose sync word was taken with one wrong symbol (acq_sync_err) */
static uint32_t s_hdr_cyc, s_hdr_n;
static uint32_t
    s_nol0; /* decoded bursts whose first 8 segments all passed, none of them L0 (# NOL0) */
/* prof slow on: one # SLOW line per burst pushed more than SLOW_US after its time, with its stages
 * and what else ran meanwhile (docs/CODE.md) */
bool s_slow;
static int64_t s_stat_us; /* last once-a-second status block */
TaskHandle_t s_pt[PT_N];  /* tasks at prof slow on */
TaskHandle_t s_send;      /* this task: the gate wakes it for every tick of a live slot */
unsigned s_pt_n;
/* the frame of the burst at t_sym into I2S, counted in lat, lmax, lay and nolay; returns the push
 * time */
static int64_t push(uint64_t t_sym, const pcm_out_t *f)
{
    int64_t t = esp_timer_get_time();
    uint32_t lat = t - t_sym;
    s_lat_sum += lat, ++s_lat_n, s_lat_max = lat > s_lat_max ? lat : s_lat_max;
    i2s_push(t_sym, f);
    unsigned c1 = i2s_need() & 1 ? 1 : 2, lw = f->layers & (c1 | c1 << 2); /* pcm_reach's output */
    if (lw & 12) ++s_nolay;
    else if (lw & 3) ++s_lay;
    return t;
}

static void
prof_snap(uint32_t *c) /* run time per task, us (the running one: up to its last switch-in) */
{
    for (unsigned k = 0; k < s_pt_n; ++k) {
        TaskStatus_t t;
        vTaskGetInfo(s_pt[k], &t, pdFALSE, eRunning);
        c[k] = t.ulRunTimeCounter;
    }
}

/* One carrier of slot s: of a live slot (gate.c) the whole chunks in as the gate fills it, woken
 * every gate tick, the rest at its cut; a complete slot in one call. *cyc: the demodulator's cycles
 * (not the waits) */
static int demod_slot(slot_t *s, int32_t f_hz, demod_out_t *o, uint32_t *cyc)
{
    demod_t *d = &s_dem;
    demod_begin(d, s->data, PAD, f_hz, s->dci, s->dcq, s_work);
    for (;;) {
        /* the gate (priority 10) updates the slot within its tick, never while this task runs */
        bool done = !s->live;
        int tail = s->h.flags & 4 ? TAIL : PAD, len = done ? (int)s->h.len : s->fill;
        int end = !done                                        ? s->end
                  : (s_mode & 4) && len - tail > PAD + PCM_END ? PAD + PCM_END
                                                               : len - tail;
        uint32_t t = esp_cpu_get_cycle_count();
        int n = demod_feed(d, len, end, done, o);
        *cyc += esp_cpu_get_cycle_count() - t;
        if (done) return n;
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(5));
    }
}

/* ---- USB: records, status, commands ---------------------------------------- */

void send_task(void *arg)
{
    uint32_t seq = 0, sent = 0, idle0 = 0, now0 = 0;
    int64_t next = esp_timer_get_time() + 1000000;
    uint32_t pc0[PT_N] = {0}, pc1[PT_N] = {0},
             ps0[4] = {
                 0}; /* prof slow: task run times and say/save/DC counts at the wait, at the push */
    s_send = xTaskGetCurrentTaskHandle();
    for (;;) {
        unsigned i = 0;
        int64_t wait = next - esp_timer_get_time(), t_w = esp_timer_get_time(), t_rx = 0, t_d0 = 0,
                t_d1 = 0, t_p0 = 0, t_p1 = 0, t_push = 0;
        if (s_slow)
            prof_snap(pc0), ps0[0] = s_say_n, ps0[1] = s_say_us, ps0[2] = acq_save_n,
                            ps0[3] = s_dc_gen;
        bool got = wait > 0 && xQueueReceive(s_full, &i, pdMS_TO_TICKS(wait / 1000 + 1)) == pdTRUE;
        t_rx = esp_timer_get_time();
        bool take = s_rec && s_drop_r != s_drop_w && usb_take();
        while (s_drop_r != s_drop_w) {
            rec_hdr_t h = s_drop_log[s_drop_r % DROP_LOG];
            if (s_rec) {
                h.seq = seq++;
                if (take && usb_write(&h, sizeof(h), REC_WAIT)) sent += sizeof(h);
                else ++s_recskip;
            }
            ++s_drop_r;
        }
        if (take) xSemaphoreGive(s_usb);
        slot_t *s = &s_slots[i];
        bool acq = acq_busy(), out = s_dump; /* acquisition demodulates without sending records */
        int cen = s_cen_khz;
        bool held = got, iq = out && s_rec && (s_mode & 1);
        uint64_t t_rec = s->h.t_us;
        int64_t t_cut = s->cut_us;
        bool rec = false;
        /* car 3: the lower carrier's frame with the outputs I2S plays, else the upper one's; car 4:
         * the carrier that held them last, the other one only when they are missing (cf_step) */
        bool pushed = false, more = s_car == 4 && out && (s_mode & 4) && s_pcm;
        uint64_t t_kept = 0; /* s_pcm[1] holds this burst's frame (its time) */
        unsigned c0 = s_car == 4 ? s_cf : s_car == 2;
        bool two = s_car == 3 || acq_learn(c0); /* both carriers: car 3, or its header constants are
                                                   being learned (acq_symbols) */
        /* a lost frame before this burst and the burst cut whole (gate.c): its padding copy is
         * looked for below; known once the slot is complete (a live slot: after the first carrier)
         */
        bool pad = false;
        unsigned hqw = 0; /* the layers the frame two before awaits from this burst: bit 0 layer 2,
                             bit 1 layer 3 */
        int64_t hq_at =
            0; /* until when they can be added: that frame's hand-off less the refinement's guard */
        bool hd = false;  /* s_hd holds the other carrier's head (demod_head): layers 2 and 3 there
                             (pcm_other) */
        unsigned nwh = 0; /* carriers decoded so far on which the burst arrived whole (pcm_whole) */
        int hc = -2, hn = -1; /* hdr_check's result (-2: not run), N */
        uint8_t hdr[2][9];    /* both headers as it corrected them */
        unsigned f_rec = s->h.freq_mhz, g_rec = s->h.gain, l_rec = s->h.lane, rms = s->rms,
                 amp = s->amp, q_rec = 255, ok_rec = 0, len_us = 0;
        for (unsigned j = 0; got && ((s_mode & 6) || acq) && j < (two ? 2u : 1u + more); ++j) {
            unsigned c = c0 ^ j;
            demod_out_t o;
            uint32_t t = 0;
            if (!j) t_d0 = esp_timer_get_time();
            /* the PCM modes (pcm, sympcm) demodulate the first 8 segments, which hold the carrier's
             * audio streams (quiet-block IDs in place of the plain ones), then only the refinement
             * layers 0 and 1 of the played outputs among segments 8-11 (pcm_reach): the bar sends
             * 13-16 segments (2.0-2.5 ms, 3050-3740 symbols), and demodulating all of them while
             * hopping left a fifth (sympcm: 13 %) of the bursts dropped for a busy slot. sympcm's
             * symbol records hold the same symbols (those of skipped segments stale), so a
             * recording plays what pcm plays.
             * A stream segment after the eighth is not decoded; demodulate further if a feed needs
             * it */
            int n = demod_slot(s, cen * 1000 + (c ? 1000000 : -1000000), &o, &t);
            s_dem_cyc += t, rms = s->rms, amp = s->amp; /* final once the slot is complete */
            len_us = (s->h.len - PAD - (s->h.flags & 4 ? TAIL : PAD)) /
                     RATE_MSPS; /* the burst, without its pads */
            if (!j)
                t_d1 = esp_timer_get_time(),
                pad = (s_mode & 4) && s_pcm && !(s->h.flags & 4) && i2s_lost(t_rec);
            int p = n > 0 && (!j || acq) ? acq_sync((uint8_t *)s_work, n)
                                         : -1; /* for the head and acq_symbols */
            s_sync1 += !j && p >= 0 && acq_sync_err;
            if (!j && p >= 0 &&
                p + 61 <= n) { /* the other carrier's head: both headers for the checks */
                uint32_t th = esp_cpu_get_cycle_count();
                demod_head(&s_hd, &s_dem, cen * 1000 + (c ? -1000000 : 1000000), s_head), hd = true;
                if (demod_span(&s_hd, s->h.len, p + 20, p + 61) ==
                    p + 61) { /* symbols 48-52 and the header */
                    const uint8_t *y = (const uint8_t *)s_work, *z = (const uint8_t *)s_head;
                    hc = hdr_check(c ? z : y, p, c ? y : z, p, hdr, &hn);
                    ++*(hc < 0 ? &s_hdr_fail : hc ? &s_hdr_fix : &s_hdr_ok);
                }
                s_hdr_cyc += esp_cpu_get_cycle_count() - th, ++s_hdr_n;
            }
            /* the slot is free once the last carrier is demodulated (unless its IQ record goes
             * out): the next burst can be cut while this one's symbols are sent; car 4 keeps it
             * until the decode tells, hq for a burst with layers 2 and 3 due until the reach (past
             * the next burst's fill, which overwrites the slot from its start) */
            if (!j) hqw = i2s_hq_want(t_rec, &hq_at);
            if (!iq && !pad && !hqw && (j || (s_car < 3 && !two)))
                xQueueSend(s_free, &i, 0), held = false;
            if (n <= 0) continue;
            rec = true, q_rec = j ? q_rec : o.q;
            if (t / n < s_min_cps) s_min_cps = t / n;
            uint32_t ta = t = esp_cpu_get_cycle_count();
            if (acq)
                acq_symbols(f_rec, c, t_rec + o.pos48 / (48 * RATE_MSPS), (uint8_t *)s_work, n, p,
                            o.cfo_hz, cen, o.q, rms, g_rec + l_rec * GAIN_LANE,
                            hc >= 0 ? hdr[c] : NULL);
            s_acq_cyc += esp_cpu_get_cycle_count() - ta;
            if (!out || !(s_mode & 6)) continue;
            uint32_t skip = 0; /* segments pcm_reach did not demodulate */
            uint64_t t_sym = t_rec + o.pos48 / (48 * RATE_MSPS);
            if ((s_mode & 4) && !pushed && s_pcm) {
                /* the layers only while the push can still land within the anchor margin
                 * (REACH_US(k)). A car 1-2 slot is already free here and pcm_reach reads it while
                 * the gate may fill it with the next burst from its start; within the deadline the
                 * reach ends by 5.3 ms after this burst's first symbol, the fill reaches segment 8
                 * at about 5.8 ms. hq keeps this deadline: its two frames of delay are for the
                 * playout, the frame two before (layers 2 and 3) starts at this margin, and a later
                 * push holds the slot (car 4, hqw) past the age at which the next burst's waiting
                 * cut is dropped (gate.c) */
                uint32_t tr = esp_cpu_get_cycle_count();
                n = pcm_reach(&s_dem, s->h.len, n, i2s_need() | hqw << 2, &skip,
                              LAT_US - (int)(esp_timer_get_time() - t_sym));
                tr = esp_cpu_get_cycle_count() - tr, s_dem_cyc += tr, s_reach_cyc += tr;
            }
            if ((s_mode & 2) && s_rec) {
                sym_hdr_t y = {.magic = SYM_MAGIC,
                               .t_us = t_sym,
                               .n = n,
                               .carrier = c,
                               .q = o.q,
                               .cfo_10hz = o.cfo_hz / 10,
                               .freq_mhz = f_rec,
                               .crc = esp_rom_crc32_le(0, (uint8_t *)s_work, (n + 3) / 4)};
                y.seq = seq++;
                rec_write(&y, sizeof(y), s_work, (n + 3) / 4);
                sent += sizeof(y) + (n + 3) / 4;
            }
            if ((s_mode & 4) && !pushed && s_pcm) { /* the feed's stream and L1 (pcm.c) */
                uint32_t tp = esp_cpu_get_cycle_count();
                t_p0 = esp_timer_get_time();
                /* overwrites the symbols; the BCH decode for the channels the I2S plays, all of
                 * them for records */
                int ok = pcm_decode((uint8_t *)s_work, n, s_pcm,
                                    (s_rec ? 7 : i2s_need()) | (skip & 0xffff) << 8);
                /* hq: layers 2 and 3 the reach kept in time but did not find here, from the other
                 * carrier (its head on this one's timing, the symbols into the decoded work buffer;
                 * the slot is held for them, hqw). Not when car 3 or 4 may decode the other carrier
                 * for the played outputs: that must start within CF_SPARE_US */
                if (ok && !j && hd && skip >> 24 & 3 &&
                    (s_car < 3 || ((s_pcm->present & i2s_need()) == i2s_need() &&
                                   !pcm_filled(s_pcm, i2s_need())))) {
                    s_hd.work = s_work;
                    pcm_other(&s_hd, s->h.len, p, (i2s_need() & 3) | (skip >> 24 & 3) << 2, s_pcm);
                    s_hd.work = s_head;
                }
                tp = esp_cpu_get_cycle_count() - tp, s_pcm_cyc += tp, t_p1 = esp_timer_get_time();
                if (tp > s_pcm_max) s_pcm_max = tp;
                /* whole on every carrier that can hold the played stream (car 3 and 4: both), else
                 * a frame without it is a loss: a carrier not decoded may hold it */
                nwh += ok && pcm_whole(s_pcm, len_us, s->h.flags & 6, c, hc >= 0 ? hn : -1);
                s_pcm->whole = nwh >= (s_car >= 3 ? 2u : 1u);
                /* has: the outputs I2S plays, none with a phase group filled in; a frame with one
                 * plays when the other carrier is not tried or its frame lacks them too */
                unsigned need = i2s_need();
                bool in = ok && (s_pcm->present & need) == need,
                     has = in && !pcm_filled(s_pcm, need);
                if (s_car == 4)
                    more = cf_step(&s_cf, &s_cf_sw, c, has,
                                   esp_timer_get_time() - (int64_t)t_rec < CF_SPARE_US);
                if (!j && in && !has && (s_car == 3 || more)) s_pcm[1] = *s_pcm, t_kept = t_sym;
                if ((ok || t_kept) &&
                    (has || (s_car == 4 ? !more : s_car != 3 || j))) { /* push before the record */
                    const pcm_out_t *f = has || !t_kept ? s_pcm : s_pcm + 1;
                    t_push = push(t_sym, f), ok_rec = 1 + (f->present & 1), pushed = true;
                    if (s_slow && t_push - t_sym > SLOW_US) prof_snap(pc1);
                    /* hq: layers 2 and 3 the reach dropped for the push deadline (skip bits 26 and
                     * 27) refine frame k - 2 until its hand-off, not the push: fetched after the
                     * push while hq_at leaves HQ_SEG_US a segment, from this carrier, then the
                     * other one (as above), and added in place (i2s_refine, which counts hqlate
                     * past the guard). The slot is still held (hqw) */
                    unsigned l = skip >> 26 & 3, oc = need & 1 ? 0 : 1;
                    if (!j && f == s_pcm && l &&
                        esp_timer_get_time() + HQ_SEG_US * __builtin_popcount(l) <= hq_at) {
                        uint32_t tr = esp_cpu_get_cycle_count();
                        pcm_other(&s_dem, s->h.len, p, (need & 3) | l << 2, s_pcm);
                        l &= ~((s_pcm->lx[oc][0] != 0xff) | (s_pcm->lx[oc][1] != 0xff) << 1);
                        if (l && hd &&
                            esp_timer_get_time() + HQ_SEG_US * __builtin_popcount(l) <= hq_at)
                            s_hd.work = s_work,
                            pcm_other(&s_hd, s->h.len, p, (need & 3) | l << 2, s_pcm),
                            s_hd.work = s_head;
                        i2s_refine(t_sym, s_pcm);
                        tr = esp_cpu_get_cycle_count() - tr, s_dem_cyc += tr, s_reach_cyc += tr;
                    }
                }
                if (ok && s_rec) {
                    pcm_hdr_t y = {
                        .magic = PCM_MAGIC,
                        .t_us = t_sym,
                        .n = n,
                        .nseg = s_pcm->nseg,
                        .present = s_pcm->present,
                        .seg = s_pcm->seg,
                        .q = o.q,
                        .freq_mhz = f_rec,
                        .crc = esp_rom_crc32_le(0, (uint8_t *)s_pcm->pcm, sizeof(s_pcm->pcm))};
                    memcpy(y.hdr, s_pcm->hdr, sizeof(y.hdr));
                    y.seq = seq++;
                    rec_write(&y, sizeof(y), s_pcm->pcm, sizeof(s_pcm->pcm));
                    sent += sizeof(y) + sizeof(s_pcm->pcm);
                }
                if (ok && !c && pcm_stream == PCM_L0 && !(s_pcm->present & 1) && s_pcm->nseg >= 8 &&
                    ((s_pcm->seg | s_pcm->seg >> 1) & 0x5555) == 0x5555) {
                    /* rare (2 in hours of play): the 8 segment IDs and the header (after the push)
                     */
                    const uint8_t *p = (const uint8_t *)s_work;
                    ++s_nol0;
                    say("# NOL0 %u %lld q=%u ids=%02x %02x %02x %02x %02x %02x %02x %02x hdr=%02x%02x%02x%02x%02x\n",
                        f_rec, t_rec, o.q, p[57], p[114], p[171], p[228], p[285], p[342], p[399],
                        p[456], p[0], p[1], p[2], p[3], p[4]);
                }
            }
            s_syms += n, s_ovh_cyc += esp_cpu_get_cycle_count() - t;
        }
        if (t_kept && !pushed)
            t_push = push(t_kept, s_pcm + 1),
            ok_rec = 1 + (s_pcm[1].present & 1); /* no other frame */
        while (held && s->live)
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(5)); /* nothing demodulated it */
        /* the decode result for the AGC's fold rule (failed, as in the walk tests: q 255, or the
         * PCM decode found nothing to push) */
        if (got && ((s_mode & 6) || acq))
            agc_done(f_rec, g_rec + l_rec * GAIN_LANE, rms, len_us,
                     q_rec == 255 || (out && (s_mode & 4) && s_pcm && !ok_rec));
        if (pad) {
            /* the padding copy (the lost frame's L0 samples 4i) goes last on the upper carrier:
             * demodulate its head (sync) and its last segment (228 symbols, from the gate's end
             * less 16 symbols of slack), skip the rest */
            demod_out_t o;
            int end = s->h.len - PAD, n;
            uint32_t t = esp_cpu_get_cycle_count();
            n = demod_carrier(s->data, s->h.len, PAD, end,
                              DEMOD_LEAD + (end - PAD) * 3 / 16 - 228 - 16, cen * 1000 + 1000000,
                              s->dci, s->dcq, s_work, &o);
            s_dem_cyc += esp_cpu_get_cycle_count() - t, t = esp_cpu_get_cycle_count();
            if (n > 0 && pcm_decode((uint8_t *)s_work, n, s_pcm, 0) && s_pcm->has_pad)
                i2s_pad(t_rec + o.pos48 / (48 * RATE_MSPS), s_pcm);
            s_pcm_cyc += esp_cpu_get_cycle_count() - t;
        }
        if (held && iq) {
            s->h.crc = esp_rom_crc32_le(0, s->data, s->h.len);
            xSemaphoreTake(s_usb, portMAX_DELAY);
            s->h.seq = seq++;
            usb_write(&s->h, sizeof(rec_hdr_t) + s->h.len, 100); /* IQ: backpressure by design */
            xSemaphoreGive(s_usb);
            sent += sizeof(rec_hdr_t) + s->h.len;
        }
        if (held) xQueueSend(s_free, &i, 0);
        if (got && (s_mode & 2) && !rec) ++s_norec;
        if (s_slow && t_push && t_push - (int64_t)t_rec > SLOW_US) {
            /* stages from the burst start (us): cut into the slot, taken by this task (busy: it was
             * still on the previous burst or the status lines when the cut came), demod start/end,
             * PCM decode start/end, push; then from this task's wait to the push: say() calls and
             * their time, NVS stores, PHY DC updates, the status block's age at the push, PCM
             * segments (2 bits each: 0 failed, 1 passed, 2 BCH-corrected), and the run time of
             * every other task that ran (us) */
            char b[160];
            int m = 0;
            for (unsigned k = 0; k < s_pt_n && m < (int)sizeof(b) - 24; ++k)
                if (pc1[k] - pc0[k] >= 10 && s_pt[k] != xTaskGetCurrentTaskHandle())
                    m += snprintf(b + m, sizeof(b) - m, " %s=%lu", pcTaskGetName(s_pt[k]),
                                  pc1[k] - pc0[k]);
            b[m] = 0;
            say("# SLOW %u %lld cut=%d rx=%d busy=%d d0=%d d1=%d p0=%d p1=%d push=%d win=%d say=%lu/%lu nvs=%lu dc=%lu st=%d "
                "seg=%lx/%u%s\n",
                f_rec, t_rec, (int)(t_cut - t_rec), (int)(t_rx - t_rec),
                (int)(t_w > t_cut ? t_w - t_cut : 0), (int)(t_d0 - t_rec), (int)(t_d1 - t_rec),
                (int)(t_p0 - t_rec), (int)(t_p1 - t_rec), (int)(t_push - t_rec),
                (int)(t_push - t_w), s_say_n - ps0[0], s_say_us - ps0[1], acq_save_n - ps0[2],
                s_dc_gen - ps0[3], (int)(t_push - s_stat_us), (unsigned long)s_pcm->seg,
                s_pcm->nseg, b);
        }
        if (got && s_trace > 1 &&
            s_dump) /* ok: 0 no PCM decode, 1 decoded without the feed's stream, 2 with it */
            say("# B %u %lld g=%u rms=%u pk=%u q=%u ok=%u l=%u\n", f_rec, t_rec, g_rec, rms, amp,
                q_rec, ok_rec, l_rec);
        if (esp_timer_get_time() >= next) {
            /* busy: everything but the idle task (run-time counter in us) over the last second */
            uint32_t idle = ulTaskGetIdleRunTimeCounter(), now = esp_timer_get_time();
            unsigned busy = 100 - (idle - idle0) / ((now - now0) / 100 + 1);
            idle0 = idle, now0 = now;
            s_sent_bytes = sent, sent = 0, next += 1000000, s_stat_us = esp_timer_get_time();
            if (s_cal_auto && s_cal_gen != s_dc_gen)
                tune(false), ++s_restale; /* the PHY replaced the DC tables */
            if (s_dump)
                say("# t=%lld freq=%u gain=%u lane=%u thr=%u nf=%lu seen=%lu dumped=%lu dropped=%lu "
                    "overruns=%lu cut=%lu usb_Bps=%lu mode=%u car=%u sym=%lu busy=%u dem=%lu gate=%lu "
                    "agc=%u agcs=%lu pk=%lu rms=%lu dc=%ld,%ld tf=%u hopb=%u gaina=%d gainb=%d lanea=%u laneb=%u "
                    "norec=%lu nol0=%lu rshort=%lu rstruct=%lu offgrid=%lu sync1=%lu alias=%lu recskip=%lu sayskip=%lu "
                    "heap=%u cf=%s cfsw=%lu\n",
                    esp_timer_get_time() / 1000000, s_freq, s_gain, s_lane, s_thr_db, s_nf_x16 / 16,
                    s_seen, s_dumped, s_dropped, s_overruns, s_cut, s_sent_bytes, s_mode, s_car,
                    s_syms, busy, s_dem_cyc / 2400000, s_gate_cyc / 2400000, s_agc, s_agc_n, s_pk_s,
                    s_rms_n ? s_rms_s / s_rms_n : 0, s_dci * 10 / 512, s_dcq * 10 / 512,
                    s_tune_fail, s_hop_b, s_greq[0], s_greq[1], s_lreq[0], s_lreq[1], s_norec,
                    s_nol0, demod_rej[0], demod_rej[1], s_offgrid, s_sync1, acq_alias_n, s_recskip,
                    s_sayskip, (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                    s_car == 4 ? s_cf ? "upper" : "lower" : "-", s_cf_sw);
            if (s_dump && demod_prof[5]) {
                uint32_t *p = demod_prof, n = p[5];
                say("# PROF n=%lu bursts=%lu timing=%lu conv=%lu filter=%lu detect=%lu acq=%lu send=%lu reach=%lu min=%lu "
                    "all=%lu pcm=%lu pmax=%lu lat=%lu lmax=%lu hdr=%lu hq=%u\n",
                    n, p[6], p[0] / n, p[1] / n, p[2] / n, (p[3] + p[4]) / n, s_acq_cyc / n,
                    (s_ovh_cyc - s_acq_cyc - s_pcm_cyc - s_reach_cyc) / n, s_reach_cyc / n,
                    s_min_cps, (s_dem_cyc - s_reach_cyc) / n, s_pcm_cyc / n, s_pcm_max,
                    s_lat_n ? s_lat_sum / s_lat_n : 0, s_lat_max, s_hdr_n ? s_hdr_cyc / s_hdr_n : 0,
                    pcm_hq);
                s_acq_cyc = s_pcm_cyc = s_pcm_max = s_lat_sum = s_lat_n = s_lat_max = s_hdr_cyc =
                    s_hdr_n = 0;
                memset(demod_prof, 0, sizeof(demod_prof));
            }
            s_syms = s_dem_cyc = s_gate_cyc = s_pk_s = s_rms_s = s_rms_n = s_agc_n = s_ovh_cyc =
                s_reach_cyc = 0;
            s_min_cps = ~0u;
        }
    }
}
