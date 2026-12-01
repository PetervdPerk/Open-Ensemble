// SPDX-License-Identifier: GPL-3.0-only
/* Receiver internals shared by main.c, usb_io.c, radio.c, gate.c, pipeline.c and console.c:
 * configuration, the slot, the shared state and the module entry points. The interface to the
 * acquisition (acq.c) is acq.h. */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "pcm.h"
#include "gate_rules.h" /* RATE_MSPS, SLOT_BYTES, PAD, BLK and the gate constants */
#include "records.h"

#define RING_BYTES (64 * 1024) /* power of two, one byte per sample: 8.2 ms */
#define SLOTS 1                /* One slot fits next to the ring; USB is the limit anyway */
#define SAFE_BYTES                                                                                 \
    (RING_BYTES - 3 * 4096) /* oldest data still safe: the writer is <= 2 nodes ahead */
#define AGC_IDLE 100000     /* us without a burst before the AGC raises the gain */
#define AGC_MIN 20          /* lowest index the AGC uses */
#define NF_RAMP 768  /* gate floor (x64 per 4 samples) up to which idle raises gain: 1.2 LSB rms */
#define NF_BAD 16000 /* status nf 1000: a tune that did not land (radio deaf/saturated) */
#define DC_BAD (4 * 512)     /* |DC| above 4 LSB after a tune: not landed */
#define GAIN_REG 0x600a702cu /* AGCPWR_CTRL7: bits 8..14 top calibrated index, bit 23 manual */

#define REG(a) (*(volatile uint32_t *)(uintptr_t)(a))

typedef struct {
    int64_t cut_us;
    int32_t dci, dcq;
    uint16_t rms;
    uint8_t amp;
    volatile uint8_t
        live; /* 1: handed over while the burst arrives (PCM modes); the gate fills it every tick */
    volatile int fill,
        end; /* while live: bytes in data, lower bound of the burst's end (from data[0]) */
    rec_hdr_t h;
    uint8_t data[SLOT_BYTES];
} slot_t; /* dc: gate's DC at
                                                                            the burst; its rms (0.1
             LSB), peak level */

/* header-only records of dropped bursts (drained every burst; 32 took 720 bytes more of the
 * DMA-capable DRAM the I2S channel needs) */
#define DROP_LOG 8
#define REC_WAIT 2
#define SLOW_US 6300
#define PT_N 12

/* Shared state: s_ here means module state shared through rx.h; each variable is defined in the
 * module named. */

/* usb_io.c */
extern SemaphoreHandle_t s_usb;
extern uint32_t s_say_n, s_say_us, s_recskip, s_sayskip;
void usb_init(void);
bool usb_take(void);
bool usb_write(const void *p, size_t n, unsigned wait_ms);
void rec_write(const void *h, size_t hn, const void *p, size_t pn);

/* radio.c */
extern const int s_pins[8];
extern unsigned s_freq, s_gain, s_agc;
extern volatile unsigned s_lane;
extern volatile int s_greq[2];
extern volatile unsigned s_lreq[2];
extern volatile uint32_t s_lane_at;
extern volatile unsigned s_hop_b;
extern volatile bool s_agc_hold;
extern volatile bool s_retuned, s_tuning;
extern volatile uint32_t s_blank, s_hop_at;
extern volatile unsigned s_hop_idx;
extern volatile unsigned s_dc_gen;
extern unsigned s_cal_gen, s_tune_fail, s_restale;
extern bool s_cal_auto;
extern int64_t s_cal_us;
void route_lane(unsigned lane);
unsigned gain_max(void);
int gain_clamp(int g);
void tune(bool cal);
bool set_gain(unsigned g, unsigned lane, int c);
void pll_timer_init(void);

/* gate.c */
extern uint8_t *s_ring;
extern slot_t *s_slots;
extern QueueHandle_t s_free, s_full;
extern int64_t s_t0_us;
extern uint32_t s_seen, s_dumped, s_dropped, s_overruns, s_cut, s_nf_x16, s_offgrid;
extern uint32_t s_pk_s, s_rms_s, s_rms_n, s_agc_n, s_gate_cyc;
extern int32_t s_dci, s_dcq;
extern volatile int32_t
    s_dc_ch[2][2]; /* gate.c: DC per hop channel and axis, Q8 in coarse-lane codes (gate_dc_off) */
extern rec_hdr_t s_drop_log[DROP_LOG];
extern volatile unsigned s_drop_w, s_drop_r;
void ring_start(void);
void phase_probe(void);
void gate_task(void *arg);
void agc_done(unsigned mhz, unsigned gl, unsigned rms, unsigned len_us,
              bool failed); /* a burst's decode result: the fold rule */

/* pipeline.c */
extern pcm_out_t *s_pcm;
extern unsigned s_cf;
extern uint32_t s_cf_sw;
/* acq_rules.c (host-testable): carrier follow (car 4) after carrier c's frame of a burst; has: the
 * played stream is in it; spare: time for the other carrier. true: demodulate the other carrier too
 */
bool cf_step(unsigned *car, uint32_t *sw, unsigned c, bool has, bool spare);
extern uint32_t s_sent_bytes, s_norec, s_lay, s_nolay;
extern uint32_t s_hdr_ok, s_hdr_fix,
    s_hdr_fail; /* header checks over both carriers: passed, corrected, failed */
extern bool s_slow;
extern TaskHandle_t s_pt[PT_N], s_send;
extern unsigned s_pt_n;
void send_task(void *arg);

/* console.c */
extern unsigned s_thr_db, s_mode, s_car;
extern int s_cen_khz;
extern volatile bool s_dump;
extern bool s_rec;
extern uint8_t s_trace;
void command(const char *line);
void feed_init(void); /* the stored feed's stream and carriers (boot, after acq_init) */
