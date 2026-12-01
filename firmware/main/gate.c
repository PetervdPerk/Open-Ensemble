// SPDX-License-Identifier: GPL-3.0-only
/* PARLIO RX ring and burst gate. The GDMA ring holds the 4-bit IQ samples; gate_task follows its
 * write position, keeps the noise floor and DC, opens and closes bursts on energy (the per-block
 * rules: gate_rules.h, inline, host tested), cuts each burst (plus pads) into the slot for the send
 * task, steps the software AGC per burst and reports every burst to the acquisition. One file on
 * purpose: dump and pos_us are inlined into gate_task, which runs from IRAM with ring_head and
 * run_blocks (linker.lf). Also the sampling-phase probe. Owns the ring, the slot and its queues,
 * the burst counters and the drop log. Callers: main.c (ring_start, gate_task), console.c
 * (phase_probe).
 *
 * The eight loopback pads (s_pins, radio.c) carry the MODEM_DIAG bits out through the GPIO matrix
 * and back into PARLIO: they must stay unconnected. On the Seeed XIAO ESP32-C5, GPIO 27 is the user
 * LED (it flickers while receiving) and GPIO 0, 1 and 25 are the header pins D1, D0 and D2. */
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "driver/parlio_rx.h"
#include "esp_cpu.h"
#include "esp_timer.h"
#include "hal/parlio_ll.h"
#include "hal/dma_types.h"
#include "soc/ahb_dma_struct.h"
#include "soc/parl_io_struct.h"
#include "soc/pcr_struct.h"
#include "acq.h"
#include "i2s_out.h"
#include "rx.h"

uint8_t *s_ring;
slot_t *s_slots;
QueueHandle_t s_free, s_full;
static int s_dma = -1;   /* GDMA channel serving PARLIO RX */
int64_t s_t0_us;         /* stream start */
static int64_t s_abs_us; /* last ring_head() call */
static uint64_t s_abs;   /* bytes written up to the last completed descriptor */
static uint32_t s_off;   /* its ring offset */
static unsigned s_burst_mhz, s_burst_gain, s_burst_lane; /* LO, gain index and lane when the current
                                                            burst opened (hopping changes them) */
uint32_t s_seen, s_dumped, s_dropped, s_overruns, s_cut, s_nf_x16;
uint32_t s_offgrid; /* bursts not cut (off the hop grid) */
uint32_t s_pk_s, s_rms_s, s_rms_n,
    s_agc_n;          /* this second: highest burst peak level (0-7); the bar's bursts
                                 (AGC input): in-burst rms sum (0.1 LSB), count; AGC steps */
int32_t s_dci, s_dcq; /* gate's DC per I and Q: mean 2v+1 code, Q8 (512 = 1 LSB) */
uint32_t s_gate_cyc;  /* cycles in the gate this second */
rec_hdr_t s_drop_log[DROP_LOG];
volatile unsigned s_drop_w, s_drop_r;

/* ---- PARLIO RX ring ------------------------------------------------------ */

/* Bytes written by the DMA (absolute, end of the last completed descriptor).
 * The ring offset comes from the GDMA done-descriptor register; whole laps are
 * recovered from the elapsed time, so a late call loses nothing. */
static uint32_t ring_head(void)
{
    const dma_descriptor_t *d = (const void *)AHB_DMA.done_des_addr[s_dma].in_done_des_addr.val;
    int64_t now = esp_timer_get_time();
    if (!d) return (uint32_t)s_abs;
    uint32_t off = ((const uint8_t *)d->buffer - s_ring + d->dw0.size) % RING_BYTES;
    uint32_t delta = (off - s_off) % RING_BYTES, expect = (uint32_t)((now - s_abs_us) * RATE_MSPS);
    if (expect > delta + RING_BYTES / 2)
        delta += (expect - delta + RING_BYTES / 2) / RING_BYTES * RING_BYTES;
    s_off = off, s_abs += delta, s_abs_us = now;
    return (uint32_t)s_abs;
}

/* Sample-clock time of absolute position p (low 32 bits), in microseconds. */
static int64_t pos_us(uint32_t p)
{ return s_t0_us + (int64_t)(s_abs - (uint32_t)((uint32_t)s_abs - p)) / RATE_MSPS; }

void ring_start(void)
{
    parlio_rx_unit_config_t cfg = {
        .trans_queue_depth = 1,
        .max_recv_size = RING_BYTES,
        .dma_burst_size = 32,
        .data_width = 8,
        .clk_src = PARLIO_CLK_SRC_DEFAULT,
        .exp_clk_freq_hz = RATE_MSPS * 1000000,
        .clk_in_gpio_num = -1,
        .clk_out_gpio_num = -1,
        .valid_gpio_num = -1,
        .flags = {.free_clk = true},
    };
    for (unsigned k = 0; k < 8; ++k) cfg.data_gpio_nums[k] = s_pins[k];
    parlio_rx_unit_handle_t rx;
    parlio_rx_delimiter_handle_t delim;
    ESP_ERROR_CHECK(parlio_new_rx_unit(&cfg, &rx));
    parlio_rx_soft_delimiter_config_t dc = {
        .sample_edge = PARLIO_SAMPLE_EDGE_POS,
        .bit_pack_order = PARLIO_BIT_PACK_ORDER_LSB,
        .eof_data_len = PARLIO_LL_RX_MAX_BYTES_PER_FRAME, /* replaced below */
    };
    ESP_ERROR_CHECK(parlio_new_rx_soft_delimiter(&dc, &delim));
    ESP_ERROR_CHECK(parlio_rx_unit_enable(rx, false));
    ESP_ERROR_CHECK(parlio_rx_soft_delimiter_start_stop(rx, delim, true));
    parlio_receive_config_t rc = {.delimiter = delim, .flags = {.partial_rx_en = true}};
    ESP_ERROR_CHECK(parlio_rx_unit_receive(rx, s_ring, RING_BYTES, &rc));
    s_t0_us = s_abs_us = esp_timer_get_time();
    for (int k = 0; k < 3; ++k)
        if (AHB_DMA.channel[k].in.in_peri_sel.peri_in_sel_chn == 9) s_dma = k; /* 9: PARLIO */
    ESP_ERROR_CHECK(s_dma < 0 ? ESP_ERR_NOT_FOUND : ESP_OK);
    /* EOF on the (never deasserted) enable instead of a byte count: the soft
     * delimiter otherwise ends the frame after eof_data_len and the stream stops. */
    parlio_ll_rx_set_eof_condition(&PARL_IO, PARLIO_LL_RX_EOF_COND_EN_INACTIVE);
    parlio_ll_rx_update_config(&PARL_IO);
}

/* ---- Burst gate ------------------------------------------------------------ */

static uint32_t s_tab[256]; /* gate_tables */
static uint8_t s_amp[256];

static inline rec_hdr_t hdr(uint32_t from, uint32_t n, uint8_t flags, unsigned mhz, unsigned gain,
                            unsigned lane)
{
    return (rec_hdr_t){.magic = MAGIC,
                       .t_us = (uint64_t)pos_us(from),
                       .len = n,
                       .freq_mhz = mhz,
                       .rate_msps = RATE_MSPS,
                       .lane = lane,
                       .gain = gain,
                       .flags = flags};
}

static inline void ring_copy(uint8_t *to, uint32_t from, uint32_t n)
{
    uint32_t o = from % RING_BYTES, first = n < RING_BYTES - o ? n : RING_BYTES - o;
    memcpy(to, s_ring + o, first);
    memcpy(to + first, s_ring, n - first);
}

static void dump(uint32_t from, uint32_t to, uint8_t flags, unsigned mhz, unsigned gain,
                 unsigned lane, unsigned rms, unsigned amp)
{
    uint32_t n = to - from;
    rec_hdr_t h = hdr(from, n, flags, mhz, gain, lane);
    unsigned i;
    if (xQueueReceive(s_free, &i, 0) != pdTRUE) {
        ++s_dropped;
        h.len = 0, h.flags |= 1, h.crc = n; /* crc field carries the burst length */
        if (s_drop_w - s_drop_r < DROP_LOG) s_drop_log[s_drop_w++ % DROP_LOG] = h;
        return;
    }
    slot_t *s = &s_slots[i];
    ring_copy(s->data, from, n);
    if (ring_head() - from > SAFE_BYTES) { /* the writer caught up during the copy */
        ++s_overruns;
        xQueueSend(s_free, &i, 0);
        return;
    }
    s->h = h, s->cut_us = esp_timer_get_time(), s->dci = s_dci, s->dcq = s_dcq, s->rms = rms,
    s->amp = amp;
    s->live = 0;
    ++s_dumped;
    xQueueSend(s_full, &i, 0);
}

/* Sampling-phase probe. PARLIO samples the ~80 MHz MODEM_DIAG bus at 240 MHz / 30, so the sampling
 * edge keeps one of three phases against the bus from clock start; an edge on a bus transition
 * mixes bits of two words. phase: power of the 4th difference (taps 1 -4 6 -4 1) over total power
 * (DC removed), x100, on the strongest of the 8 windows of 2048 samples behind the DMA write
 * position. Host calibration (synthetic bursts, 4-bit coarse lane): clean 300-375, every sample
 * garbled 1250-2500; noise alone reads 7000 and a burst image at the band edge (the neighbour
 * channel 4 MHz off) about 15500 at any phase, so it needs a burst of the tuned channel in the
 * window. Measured on the receiver, bar playing: 280-353 (host metric on the IQ records over 15
 * restarts: 276-292). The ring is read without the gate's state; the oldest sample read is 2 ms
 * old, 6 ms before overwrite. */
void phase_probe(void)
{
    const dma_descriptor_t *d = (const void *)AHB_DMA.done_des_addr[s_dma].in_done_des_addr.val;
    if (!d) {
        say("# PHASE none\n");
        return;
    }
    uint32_t end = (const uint8_t *)d->buffer - s_ring + d->dw0.size, best = 0;
    int64_t best_p = -1;
    for (unsigned w = 8; w; --w) {
        int64_t p = 0, dd = 0, si = 0, sq = 0;
        int h[2][4] = {{0}}; /* last 4 I and Q values, newest first */
        for (unsigned k = 0; k < 2048; ++k) {
            uint32_t t = s_tab[s_ring[(end - w * 2048 + k) & (RING_BYTES - 1)]];
            int x[2] = {(int)(t >> 11 & 255) - 16, (int)(t >> 19 & 255) - 16}; /* 2I+1, 2Q+1 */
            for (int c = 0; c < 2; ++c) {
                int e = x[c] - 4 * h[c][0] + 6 * h[c][1] - 4 * h[c][2] + h[c][3];
                if (k >= 4) dd += e * e;
                p += x[c] * x[c];
                h[c][3] = h[c][2], h[c][2] = h[c][1], h[c][1] = h[c][0], h[c][0] = x[c];
            }
            si += x[0], sq += x[1];
        }
        p = p * 2048 - si * si - sq * sq; /* 2048^2 x DC-free power */
        if (p > best_p) best_p = p, best = (uint32_t)(p ? dd * 2048 * 2048 * 100 / 2044 / p : 0);
    }
    say("# PHASE metric=%lu pow=%lld div=%u\n", best, best_p / 2048 / 2048 / 4,
        (unsigned)PCR.parl_clk_rx_conf.parl_clk_rx_div_num + 1);
}

/* Gate helpers kept out of IRAM (gate_task is placed there; DRAM is short for the I2S channel):
 * once per burst or per lane switch, not per sample. */

/* The floor and DC to lane to (gate_lane_rescale). */
static void __attribute__((noinline)) lane_rescale(unsigned *lane, unsigned to, uint32_t *nf,
                                                   int32_t *di, int32_t *dq)
{ gate_lane_rescale(lane, to, nf, di, dq); }

/* Floor and DC per hop channel (gate_hop), to the channel to of the samples at the gate's position
 */
static gate_ch_t s_ch[2];
static unsigned s_ch_k;
volatile int32_t
    s_dc_ch[2][2]; /* the DC per hop channel for the DC check (gate_dc_off), cleared at a tune */
static void __attribute__((noinline)) hop_switch(gate_t *g, unsigned to, unsigned lane)
{ gate_hop(g, s_ch, &s_ch_k, to, lane); }

/* Software AGC, per burst, from the bar's bursts only: on the slot grid and over 300 us
 * (acq_agc_in; measured: off-grid bursts of other senders at rms 70-85 stepped the old 8-burst
 * window down 5-8 times a second while the bar's bursts sat at most at 61; speaker replies are
 * short). The step goes on the index the burst was received at, so a burst still measured at the
 * old index cannot step twice. Each hop channel has its own index and lane (fading; the two
 * channels sat 3 dB apart at the stress position, so a lane switch at the hops is rare, and cheap:
 * 8 GPIO matrix writes inside the hop's blank). */
static unsigned s_fmem[2]; /* fold memory per hop channel (agc_move): written by the gate and, a
                            * single store, the send task (agc_done), which the gate preempts */
static void __attribute__((noinline)) agc_burst(unsigned rms)
{
    s_rms_s += rms, ++s_rms_n;
    int g = s_burst_gain;
    unsigned c = s_burst_mhz == s_hop_b;
    acq_empty[c] = 0; /* the empty-slot ramp (acq.c hop_cb) */
    unsigned l = agc_move(rms, rx_agc_t, s_burst_lane, &g, gain_max(), &s_fmem[c]);
    g = gain_clamp(g);
    if (s_agc == 1 && !s_agc_hold && (g != (int)s_burst_gain || l != s_burst_lane)) {
        s_greq[c] = g, s_lreq[c] = l, ++s_agc_n;
    }
}

/* Each demodulated burst's result (pipeline.c, the send task, after the burst's end; gl its
 * setting). A failed one on a fine lane above the band, or after a jump of the level over the
 * channel's previous burst: a fold (agc_fold), so its channel's next burst is read on the coarse
 * lane at the top. agc_burst set that channel's request at the burst's close, before the decode;
 * the hop applies it s_hl (0.75 or 1.35 ms) before the channel's next slot, 9.04 ms after this
 * one's (one channel: the gate between bursts), so a verdict within about 7.8 ms of the burst's
 * start steers that channel's next burst, a later one the burst after. A request already on the
 * coarse lane is kept. The lane goes first: a hop between the two writes then takes the coarse lane
 * at the old index, not the top on a fine lane. Bursts of 300 us or less change nothing
 * (agc_decoded). */
void agc_done(unsigned mhz, unsigned gl, unsigned rms, unsigned len_us, bool failed)
{
    static unsigned prev[2], pgl[2]; /* the channel's previous burst: reading, setting */
    unsigned c = mhz == s_hop_b;
    if (agc_decoded(rms, gl, len_us, failed && s_agc == 1 && !s_agc_hold, &prev[c], &pgl[c],
                    rx_agc_t, &s_fmem[c]) &&
        s_lreq[c])
        s_lreq[c] = 0, s_greq[c] = gain_max();
}

/* gate_run on the ring, its own function in IRAM (linker.lf) so that the gate state stays in
 * registers over the blocks (gate_task's other state and calls would push it to the stack) */
static unsigned __attribute__((noinline)) run_blocks(gate_t *g, gate_tick_t *t, uint32_t *pos,
                                                     uint32_t head)
{ return gate_run(g, t, pos, head, s_ring, RING_BYTES - 1, s_tab, s_amp); }

void gate_task(void *arg)
{
    gate_tables(s_tab, s_amp);
    uint32_t pos = 0;
    gate_t g = {0};
    int64_t quiet_us = 0;   /* last burst close or gain change */
    unsigned lane = s_lane; /* lane of the samples at pos */
    bool full =
        false; /* cut whole at its end (PCM modes: a lost frame before it, for its padding copy) */
    struct {
        uint32_t start, last;
        unsigned mhz;
        uint16_t rms, tail;
        uint8_t amp, gain, lane;
    } cut[4]; /* bursts waiting for the slot */
    unsigned cw = 0, cr = 0;
    int live = -1;                 /* slot handed over while its burst arrives (PCM modes) */
    uint32_t lfrom = 0, lfill = 0; /* its first byte and how far it is filled, ring positions */
    for (;;) {
        vTaskDelay(1);
        uint32_t head = ring_head();
        int64_t now = esp_timer_get_time();
        if (s_tuning || s_retuned ||
            head - pos > SAFE_BYTES) { /* tuning: the DC cal runs the PHY's own AGC */
            if (!s_tuning && !s_retuned) ++s_overruns;
            s_retuned = false;
            pos = head - head % BLK, g.nf = 0, g.in_burst = false, cw = cr = 0, g.above = 0,
            g.di = g.dq = 0;
            memset(s_ch, 0, sizeof(s_ch)), s_ch_k = s_hop_idx,
                                           memset((void *)s_dc_ch, 0, sizeof(s_dc_ch));
            if (live >= 0) /* the live slot ends with what it holds */
                s_slots[live].h.len = lfill - lfrom, s_slots[live].live = 0, live = -1,
                xTaskNotifyGive(s_send);
            continue;
        }
        /* software AGC: a new index only between bursts, after the last one's record is cut.
         * The ring head lags the radio by up to ~1 ms, so a change can still
         * land in the first part of a burst the gate has not seen yet (only after a burst outside
         * the AGC band; while hopping a channel's index is applied at its hop, before the slot). */
        if (s_agc == 1 && !s_agc_hold && !g.in_burst && cr == cw && !g.above) {
            unsigned gn = s_gain, c = s_freq == s_hop_b;
            if (now - quiet_us > AGC_IDLE && g.nf && g.nf <= NF_RAMP) { /* idle: search up */
                s_agc_n += gain_clamp((int)gn + 2) != (int)gn, s_greq[c] = gain_clamp((int)gn + 2),
                                                               quiet_us = now;
            }
            int r = gain_clamp(s_greq[c]);
            if ((r != (int)gn || s_lreq[c] != s_lane) && set_gain(r, s_lreq[c], c)) quiet_us = now;
        }
        /* The radio's lane and hop positions, read once a tick: a switch while the blocks run is at
         * a later sample position than head (its time against the ring head), so it applies to none
         * of this tick's blocks. Each is read before the fields the radio writes ahead of it
         * (radio.c set_lane, rx_hop), so none is newer than one read after it. */
        unsigned to_lane = s_lane, hop_idx;
        gate_tick_t t = {.lin_x16 = gate_thr_x16(s_thr_db),
                         .lane_at = s_lane_at,
                         .bl = s_blank}; /* s_blank first */
        hop_idx = s_hop_idx, t.hop_at = s_hop_at;
        t.lane_pend = lane != to_lane, t.hop_pend = s_ch_k != hop_idx,
        t.early_ok = !full && (s_mode & 4);
        uint32_t c0 = esp_cpu_get_cycle_count();
        for (unsigned e; (e = run_blocks(&g, &t, &pos, head));) {
            if (e & GATE_SWITCH) { /* lane switched, hop at or before pos: rescale the floor and DC,
                                      then the block */
                if (t.lane_pend && pos - t.lane_at < 0x80000000u)
                    lane_rescale(&lane, to_lane, &g.nf, &g.di, &g.dq);
                if (t.hop_pend && pos - t.hop_at < 0x80000000u) hop_switch(&g, hop_idx, lane);
                t.lane_pend = lane != to_lane, t.hop_pend = s_ch_k != hop_idx;
                continue;
            }
            if (e & GATE_FIRST) s_burst_mhz = s_freq, s_burst_gain = s_gain, s_burst_lane = lane;
            if (e & GATE_OPEN) full = false, t.early_ok = s_mode & 4;
            /* After a lost frame the whole burst is cut at its end instead of early: its last
             * segment may be the padding copy that restores the lost frame; in hq every burst, for
             * layers 2 and 3 */
            if (e & GATE_EARLY) {
                if (!(full = i2s_whole(pos_us(g.start)))) {
                    if (cw - cr < 4)
                        cut[cw++ % 4] = (typeof(cut[0])){
                            g.start, g.start + PCM_CUT, s_burst_mhz, gate_rms(g.bpow, g.bn), TAIL,
                            g.amp,   s_burst_gain,      s_burst_lane};
                    else ++s_dropped;
                    g.early = true;
                }
                t.early_ok = !full && (s_mode & 4);
                e = gate_close(&g, t.p, t.thr);
            }
            if (e & GATE_CLOSE) {
                if (e & GATE_CUT) ++s_cut;
                ++s_seen;
                uint32_t rms = gate_rms(g.bpow, g.bn);
                if (g.early) {
                } else if (cw - cr < 4)
                    cut[cw++ % 4] = (typeof(cut[0])){g.start, g.last, s_burst_mhz,  rms,
                                                     PAD,     g.amp,  s_burst_gain, s_burst_lane};
                else ++s_dropped;
                int64_t t_us = pos_us(g.start);
                uint32_t len_us = (g.last - g.start) / RATE_MSPS;
                acq_burst(t_us, s_burst_mhz, len_us, (uint64_t)g.pk * 16 / g.nf, rms);
                if (g.amp > s_pk_s) s_pk_s = g.amp;
                quiet_us = now;
                if (acq_agc_in(t_us, len_us)) agc_burst(rms);
            }
            pos += BLK;
        }
        /* PCM modes: an open burst (none waiting before it) gets the free slot at once, and the
         * send task demodulates it as it arrives: the slot is filled every tick and completed by
         * its cut below (early, or for a burst cut whole after a lost frame at its close: the send
         * task keeps being fed until then). No overrun check per copy (dump's): the claim checks
         * the burst's start, later copies are at most a tick old */
        unsigned li;
        if (live < 0 && g.in_burst && !g.early && cr == cw && (s_mode & 4) && s_send &&
            (s_dump || acq_busy()) && head - (g.start - PAD) < SAFE_BYTES - 16000 &&
            acq_on_grid(pos_us(g.start)) && xQueueReceive(s_free, &li, 0) == pdTRUE) {
            slot_t *s = &s_slots[live = li];
            lfrom = lfill = g.start - PAD;
            s->h = hdr(lfrom, 0, 0, s_burst_mhz, s_burst_gain, s_burst_lane);
            s->cut_us = esp_timer_get_time(), s->dci = s_dci, s->dcq = s_dcq, s->live = 1,
            s->fill = s->end = 0;
            xQueueSend(s_full, &li, 0);
        }
        /* cut queued bursts (after their trailing pad or tail) into the slot, in the tick that saw
         * their end; while the slot is still busy with the previous burst a cut waits in the ring,
         * up to 4.5 ms old, then goes out as a dropped record */
        while (cr != cw && pos - (cut[cr % 4].last + cut[cr % 4].tail) < 0x80000000u) {
            uint32_t a = cut[cr % 4].start, l = cut[cr % 4].last, e = cut[cr % 4].tail;
            uint8_t fl = (l - a + PAD + e >= SLOT_BYTES ? 2 : 0) | (e != PAD ? 4 : 0);
            if (live >= 0 &&
                a - PAD ==
                    lfrom) { /* the live slot: the rest, then complete (the same bytes a cut has) */
                slot_t *s = &s_slots[live];
                ring_copy(s->data + (lfill - lfrom), lfill, l + e - lfill);
                s->h.len = l + e - lfrom, s->h.flags = fl, s->rms = cut[cr % 4].rms,
                s->amp = cut[cr % 4].amp;
                s->live = 0, live = -1, ++s_dumped, ++cr;
                xTaskNotifyGive(s_send);
                continue;
            }
            bool want = s_dump || acq_busy();
            if (want && !acq_on_grid(pos_us(a))) want = false, ++s_offgrid;
            if (want && !uxQueueMessagesWaiting(s_free) && head - (a - PAD) < SAFE_BYTES - 16000)
                break;
            if (want)
                dump(a - PAD, l + e, fl, cut[cr % 4].mhz, cut[cr % 4].gain, cut[cr % 4].lane,
                     cut[cr % 4].rms, cut[cr % 4].amp);
            ++cr;
        }
        if (live >= 0) { /* what arrived of the live burst; its end so far while it is open (a lower
                            bound) */
            slot_t *s = &s_slots[live];
            uint32_t to = pos - lfrom < SLOT_BYTES ? pos : lfrom + SLOT_BYTES;
            ring_copy(s->data + (lfill - lfrom), lfill, to - lfill), lfill = to;
            if (g.in_burst && g.start == lfrom + PAD)
                s->end = g.last - g.start < PCM_END ? g.last - lfrom : PAD + PCM_END;
            s->fill = to - lfrom;
            xTaskNotifyGive(s_send);
        }
        s_gate_cyc += esp_cpu_get_cycle_count() - c0;
        s_nf_x16 = g.nf, s_dci = g.di >> 8, s_dcq = g.dq >> 8;
        s_dc_ch[s_ch_k & 1][0] = s_dci / (1 << lane), s_dc_ch[s_ch_k & 1][1] = s_dcq / (1 << lane);
    }
}
