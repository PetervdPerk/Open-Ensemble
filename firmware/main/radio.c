// SPDX-License-Identifier: GPL-3.0-only
/* Radio control: PHY tuning with the RF test calls, DC calibration at the tuned LO, LO hops for
 * channel hopping, gain index and ADC bit lane, and the modem setup that streams the ADC samples
 * onto the MODEM_DIAG bus.
 *
 * The capture path is ported from C5VRX (https://github.com/Twotoz/C5VRX), Copyright (C) Twotoz and
 * the C5VRX contributors, GPL-3.0-only, and modified in 2026 for Open-Ensemble: the modem dump
 * writer started in its circular mode on a trigger that never fires (modem_stream), the pad list
 * {1, 0, 25, 2, 27, 5, 3, 4} (s_pins), the ADC bit lanes (s_lanes) and the 4-bit I/Q nibble
 * packing.
 *
 * The receive DC calibration (dc_cal and the two __wrap_ functions before it) is translated from
 * esp-sdr main/common/rx_recalibration.c (https://github.com/ESPARGOS/esp-sdr), Copyright (C) the
 * ESP-SDR contributors (ESPARGOS), GPL-3.0-or-later, used here under GPL-3.0-only and modified in
 * 2026 for Open-Ensemble: the same phy_param offsets, flag masks and call sequence, the LO held at
 * the tuned frequency through the wrap.
 *
 * PHY: libphy (with the RF test archive) is distributed in object form under Apache-2.0
 * (ESP-IDF components/esp_phy/lib/README.rst). The private symbols declared below come from its
 * symbol table and the ESP-IDF headers and serve a receive-only path. This firmware calls no
 * transmit routine (libphy's own calibration code links TX calibration and tone routines; nothing
 * here calls them): Wi-Fi runs in WIFI_MODE_NULL (app_main in main.c), the MAC TX queues are
 * turned off (modem_stream) and the TX front end is powered down (tune).
 *
 * Owns the tuned frequency, gain index and lane, the software AGC's requests per hop channel, the
 * DC calibration state and the PLL sleep timer. Callers: acq.c (rx_tune, rx_hop, rx_gain*), gate.c
 * (set_gain, gain_clamp, gain_max), pipeline.c (tune after the PHY replaced its DC tables),
 * console.c, main.c (route_lane, pll_timer_init, the first tune). */
#include <stdlib.h>
#include "driver/gptimer.h"
#include "../src/gptimer_priv.h" /* the driver handle's group and timer (ESP-IDF 6.0.1 layout, checked at build) */
#include "esp_rom_gpio.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "heap_memory_layout.h"
#include "esp_private/phy.h"
#include <sys/lock.h>
#include "soc/gpio_sig_map.h"
#include "acq.h"
#include "rx.h"

/* The modem dump writer owns this whole 128 KiB bank while it runs. */
SOC_RESERVE_MEMORY_REGION(0x40820000, 0x40840000, c5_rf_dump);

extern void phy_set_chanfreq(unsigned mhz, unsigned mode);
extern void phy_stop_tx_tone(unsigned);
extern void phy_pbus_workmode(void);
extern void phy_pbus_xpd_tx_off(void);
extern void phy_pbus_xpd_rx_on(unsigned);
extern void phy_set_rxclk_en(unsigned);
extern void force_rx_gain(unsigned manual, unsigned index, unsigned);
extern unsigned phy_chip_i2c_readReg(unsigned, unsigned, unsigned);
extern void phy_i2c_writeReg(unsigned, unsigned, unsigned, unsigned);
extern unsigned char phy_param[];
extern void __real_phy_chip_set_chan_ana(unsigned);
extern void __real_phy_set_rx_gain_cal_dc(uintptr_t, uintptr_t, uintptr_t, uintptr_t);
extern void phy_set_rx_gain_cal_dc(unsigned, unsigned, void *, void *);
extern void phy_adc_rate_cal_rxdc(void);
extern void phy_set_rx_gain_table(unsigned, unsigned);
/* Referenced by the RF test archive; no shell is exposed. */
int cmd_parse(char *cmd, char *name, int *argc, char **argv) { return -1; }

/* PARLIO data line k <- pad s_pins[k] <- MODEM_DIAG bit s_lanes[lane][k].
 * Lines 0-3: Q (LSB first, line 3 = sign), lines 4-7: I. DIAG bits 0-9 carry
 * Q, 10-19 carry I. Each lane keeps the sign bit plus three ADC bits. */
const int s_pins[8] = {1, 0, 25, 2, 27, 5, 3, 4};
static const uint8_t s_lanes[3][8] = {
    {6, 7, 8, 9, 16, 17, 18, 19}, /* coarse: bits 9..6, LSB 64 ADC codes */
    {5, 6, 7, 9, 15, 16, 17, 19}, /* fine: sign + 7..5, LSB 32, folds above |256| */
    {4, 5, 6, 9, 14, 15, 16, 19}, /* ultrafine: sign + 6..4, LSB 16, folds above |128| */
};

unsigned s_freq = 5773, s_gain = 60;
volatile unsigned s_lane; /* ADC bit lane routed now (0 coarse, 1 fine, 2 ultrafine) */
unsigned s_agc = 1;       /* AGC: 0 off (fixed gain), 1 software, 2 PHY hardware */
unsigned rx_agc_t =
    54; /* software AGC target rms, 0.1 LSB (NVS agc_t with the pair).
                 54: from a gain sweep, both channels decode from rms 25 to 66, lowest phase
                 error at 46-56, losses from about 70 (the old target 60's band reached 68) */
volatile int s_greq[2] = {60,
                          60}; /* software AGC's next index per channel (1: hop channel B), applied
                                        between bursts (current channel) or at the hop (rx_hop) */
volatile unsigned s_lreq[2];   /* and its lane: the fine lanes extend the gain table at its top */
volatile uint32_t s_lane_at; /* sample position of the last lane switch (the gate rescales there) */
volatile unsigned s_hop_b;   /* hop channel B (LO MHz), 0 while not hopping */
volatile bool s_agc_hold;    /* acquisition measuring: the software AGC keeps its indices */
volatile bool s_retuned, s_tuning; /* tuning: the gate (and AGC) holds while the PHY is retuned */
volatile uint32_t
    s_blank; /* sample position up to which the gate ignores blocks (LO hop settling) */
volatile uint32_t
    s_hop_at; /* sample position of the last hop's start (the gate's blank and channel switch) */
volatile unsigned
    s_hop_idx; /* and its channel (0 A, 1 B): the gate keeps floor and DC per channel */
static volatile unsigned s_cal_lo; /* LO forced during a DC measurement */
volatile unsigned s_dc_gen;        /* DC measurements so far (any caller) */
static unsigned s_cal_mhz;
unsigned s_cal_gen, s_tune_fail, s_restale;
bool s_cal_auto = true;
int64_t s_cal_us;

/* ---- RF ---------------------------------------------------------------- */

static void modem_stream(void)
{
    REG(0x60095004) = (REG(0x60095004) & ~0x10f00u) | 0x10000u; /* SRAM bank to the modem */
    REG(0x600a08cc) &= ~0x00780000u;                            /* dump source control */
    REG(0x600a70b8) = (REG(0x600a70b8) & ~7u) | 1u;             /* dump source: front end */
    REG(0x600a9c04) = ~0u;                                      /* force modem clocks on */
    REG(0x600a0800) |= 4u;
    REG(0x600a20b4) &= ~1u;
    uint32_t f = REG(0x600a9018); /* dump format */
    f = (f & ~0x00fc0000u) | 0x006c0000u;
    f = (f & ~0x0003f000u) | 0x0001a000u;
    f = (f & ~0x00000fc0u) | 0x00000640u;
    REG(0x600a9018) = (f & ~0x3fu) | 0x18u | 0x01000000u;
    for (unsigned q = 0; q < 5; ++q)
        REG(0x600a4d6c - 0x10 * q) &= ~0x80000000u; /* MAC TX queues off */
    /* Circular pre-trigger mode, trigger = TX start, which never comes. */
    REG(0x600a9008) = (REG(0x600a9008) & ~0x01fe0000u) | 0x00060000u;
    uint32_t c = (REG(0x600a9004) & ~0x800dffffu) | 0x00020000u | 16384u;
    REG(0x600a9004) = c;
    __asm__ __volatile__("fence iorw, iorw" ::: "memory");
    REG(0x600a9004) = c | 0x80000000u;
    __asm__ __volatile__("fence iorw, iorw" ::: "memory");
}

void route_lane(unsigned lane)
{
    for (unsigned k = 0; k < 8; ++k)
        esp_rom_gpio_connect_out_signal(s_pins[k], MODEM_DIAG0_IDX + s_lanes[lane][k], false,
                                        false);
}

/* Switch the lane (callers hold the PHY lock): 8 GPIO matrix writes, effective at once while PARLIO
 * and the GDMA run on. The gate reads the ring up to about 1 ms behind the radio, so it rescales
 * its noise floor and DC (in lane codes) when it reaches this sample position, not now. */
static void set_lane(unsigned lane)
{
    if (lane == s_lane) return;
    s_lane_at = (uint32_t)((esp_timer_get_time() - s_t0_us) * RATE_MSPS);
    s_lane = lane, route_lane(lane);
}

/* Receive DC calibration at the tuned LO (esp-sdr rx_recalibration.c, C5; same
 * phy_param layout in the ESP-IDF 6.0.1 libphy): the PHY measures DC on its own
 * reference channels, so the LO is held at our frequency through the wrap. */
void __wrap_phy_chip_set_chan_ana(unsigned mhz)
{ __real_phy_chip_set_chan_ana(s_cal_lo ? s_cal_lo : mhz); }
void __wrap_phy_set_rx_gain_cal_dc(uintptr_t a, uintptr_t b, uintptr_t c, uintptr_t d)
{
    __real_phy_set_rx_gain_cal_dc(a, b, c, d);
    ++s_dc_gen;
}

static void dc_cal(unsigned mhz)
{
    int64_t t = esp_timer_get_time();
    s_cal_lo = mhz;
    REG(GAIN_REG) &= ~(1u << 23); /* manual gain off: the measurement sweeps the gain */
    __real_phy_chip_set_chan_ana(mhz);
    uint32_t *flags = (uint32_t *)(phy_param + 148);
    *flags &= ~0x280u; /* expire DC and table, keep the startup IQ coefficients */
    if (phy_param[42]) phy_set_rx_gain_cal_dc(0, 1, phy_param + 384, phy_param + 912);
    else {
        phy_set_rx_gain_cal_dc(0, 1, phy_param + 312, phy_param + 896);
        phy_adc_rate_cal_rxdc();
        phy_set_rx_gain_cal_dc(1, 1, phy_param + 348, phy_param + 904);
    }
    *flags |= 0x480u;
    phy_set_rx_gain_table(mhz, 0);
    s_cal_lo = 0, s_cal_mhz = mhz, s_cal_gen = s_dc_gen, s_cal_us = esp_timer_get_time() - t;
}

unsigned gain_max(void)
{
    unsigned m = REG(GAIN_REG) >> 8 & 127; /* top calibrated table index */
    return m && m < 82 ? m : 82;
}

int gain_clamp(int g) { return g > (int)gain_max() ? (int)gain_max() : g < AGC_MIN ? AGC_MIN : g; }

/* Tune to s_freq (read under the PHY lock, so concurrent callers end on the latest).
 * DC calibration when the frequency changed, the PHY replaced the DC tables, or cal. */
void tune(bool cal)
{
    _lock_t l = phy_get_lock();
    _lock_acquire(&l);
    s_tuning = true;
    if (cal || (s_cal_auto && (s_cal_mhz != s_freq || s_cal_gen != s_dc_gen))) dc_cal(s_freq);
    phy_set_chanfreq(s_freq, 0); /* mode 0: narrow analog branch, 11-23 MHz */
    phy_stop_tx_tone(1);
    phy_pbus_workmode();
    phy_pbus_xpd_tx_off();
    phy_pbus_xpd_rx_on(1);
    phy_set_rxclk_en(1);
    force_rx_gain(s_agc != 2, s_gain, 0);
    for (unsigned j = 0; j < 2; ++j) /* BBTOP RX capacitor code 60: ~11 MHz full width */
        phy_i2c_writeReg(0x67, 1, 6 + j, (phy_chip_i2c_readReg(0x67, 1, 6 + j) & ~63u) | 60u);
    modem_stream();
    s_retuned = true, s_tuning = false;
    if (s_cal_mhz == s_freq)
        s_cal_gen = s_dc_gen; /* only measurements outside a tune count as stale */
    _lock_release(&l);
}

/* Once a second while hopping: the DC calibration again at the tuned channel when the tables went
 * bad (gate_dc_off); counted in restale. run: the caller's count of seconds over the limit */
void rx_dc_check(unsigned *run)
{
    if (gate_dc_off(run, s_dc_ch) && s_cal_auto) tune(true), ++s_restale;
}

/* Landed: the gate has run on fresh samples and sees a sane floor and DC */
static bool tune_ok(void)
{
    vTaskDelay(pdMS_TO_TICKS(3));
    return !s_retuned && s_nf_x16 < NF_BAD && abs(s_dci) < DC_BAD && abs(s_dcq) < DC_BAD;
}

/* Tune and verify; a retry recalibrates, the last one follows a PHY restart.
 * The restart is esp_wifi_stop/start (phy_wakeup_init), not the full
 * boot calibration; a strong continuous in-band signal also fails the check. */
int64_t rx_tune(unsigned mhz, int cen_khz)
{
    int64_t t = esp_timer_get_time();
    _lock_t l = phy_get_lock();
    _lock_acquire(&l); /* after a hop still in flight: hop_stop does not wait for one, and a hop
                        * sleeping in its PLL settle wrote its own channel into s_freq when it
                        * ended, so the tune went there */
    s_freq = mhz, s_hop_b = 0;
    _lock_release(&l);
    if (cen_khz != CEN_KEEP) s_cen_khz = cen_khz;
    for (int a = 0; a < 3; ++a) {
        tune(a > 0);
        if (tune_ok()) break;
        ++s_tune_fail;
        if (a == 1) esp_wifi_stop(), esp_wifi_start(), esp_wifi_set_promiscuous(true);
    }
    return esp_timer_get_time() - t;
}

/* rx_hop retunes the LO only: the RF PLL (its calibration wait included), then the channel's gain
 * again (the PLL routine drops the forced gain by about 12 dB). DC tables and filter stay:
 * re-applying them per hop changed nothing. idx: 0 channel A, 1 channel B of the hop pair. The gate
 * ignores the samples from the call's start to blank_us after its end (its DC filter too: the PLL
 * transition is not the channel's DC) and switches to idx's floor and DC at the start (gate_hop);
 * the order of the writes is the one gate_task reads them in. Returns the call time, us. The PLL
 * routine spins 300 us in ets_delay_us before its calibration check. During a hop the calling task
 * sleeps on a hardware timer instead of spinning (the ets_delay_us wrap below), so the gate and the
 * demodulator run meanwhile; the sequence stays the same, the sleep is at most rx_settle_us (`hop
 * settle`, default 300: shorter ones measured more misses on air, docs/CODE.md "Hop timing"). */
static volatile bool s_hop_nowait;
static gptimer_handle_t s_pll_tmr;
static timg_dev_t
    *s_pll_hw; /* the timer's group registers and its timer there; NULL: the wait spins */
static unsigned s_pll_id;
static SemaphoreHandle_t s_pll_sem;
#define PLL_ALARM                                                                                  \
    (1u << 20) /* alarm count, set once; a wait of us starts the count at PLL_ALARM - us */
extern void __real_ets_delay_us(uint32_t us);
volatile unsigned rx_settle_us = 300;
/* A wait arms the timer with register writes alone (load, reload, alarm and counter enable): no
 * driver call and no critical section; the timer is the PLL sleep's own, and stopped between waits
 */
void IRAM_ATTR __wrap_ets_delay_us(uint32_t us)
{
    if (!s_hop_nowait || us < 100 || !s_pll_hw) {
        __real_ets_delay_us(us);
        return;
    }
    if (us > rx_settle_us) us = rx_settle_us;
    timer_ll_set_reload_value(s_pll_hw, s_pll_id, PLL_ALARM - us);
    timer_ll_trigger_soft_reload(s_pll_hw, s_pll_id);
    timer_ll_enable_alarm(s_pll_hw, s_pll_id, true);
    timer_ll_enable_counter(s_pll_hw, s_pll_id, true);
    xSemaphoreTake(s_pll_sem, portMAX_DELAY);
}

/* the alarm has disabled itself: stop the counter until the next wait */
static bool IRAM_ATTR pll_alarm(gptimer_handle_t t, const gptimer_alarm_event_data_t *e, void *arg)
{
    BaseType_t hp = pdFALSE;
    timer_ll_enable_counter(s_pll_hw, s_pll_id, false);
    xSemaphoreGiveFromISR(s_pll_sem, &hp);
    return hp == pdTRUE;
}

void pll_timer_init(void)
{
    s_pll_sem = xSemaphoreCreateBinary();
    gptimer_config_t c = {.clk_src = GPTIMER_CLK_SRC_DEFAULT,
                          .direction = GPTIMER_COUNT_UP,
                          .resolution_hz = 1000000};
    ESP_ERROR_CHECK(gptimer_new_timer(&c, &s_pll_tmr));
    ESP_ERROR_CHECK(gptimer_register_event_callbacks(
        s_pll_tmr, &(gptimer_event_callbacks_t){.on_alarm = pll_alarm}, NULL));
    ESP_ERROR_CHECK(gptimer_enable(s_pll_tmr));
    /* a failure here costs only the sleep (the PLL wait spins as in libphy), never the boot */
    if (gptimer_set_alarm_action(s_pll_tmr, &(gptimer_alarm_config_t){.alarm_count = PLL_ALARM}) ==
        ESP_OK)
        s_pll_hw = s_pll_tmr->hal.dev, s_pll_id = s_pll_tmr->timer_id;
}

int64_t rx_hop(unsigned mhz, unsigned idx, unsigned blank_us)
{
    _lock_t l = phy_get_lock();
    _lock_acquire(&l);
    int64_t t = esp_timer_get_time();
    uint32_t at = (uint32_t)((t - s_t0_us) * RATE_MSPS);
    s_hop_at = at, s_hop_idx = idx, s_blank = at + 0x40000000u; /* blanked until the end is known */
    s_hop_nowait = true;
    __real_phy_chip_set_chan_ana(mhz);
    s_hop_nowait = false;
    if (idx && s_hop_b != mhz)
        s_hop_b = mhz, s_greq[1] = s_greq[0], s_lreq[1] = s_lreq[0]; /* B starts from A's gain */
    if (s_agc == 1)
        s_gain = gain_clamp(s_greq[idx]),
        set_lane(s_lreq[idx]); /* in the gate's blank after the hop */
    force_rx_gain(s_agc != 2, s_gain, 0);
    int64_t e = esp_timer_get_time();
    s_freq = mhz;
    _lock_release(&l);
    s_blank = (uint32_t)((e - s_t0_us + blank_us) * RATE_MSPS);
    return e - t;
}

/* hop channel B's gain before the first hop to it: the partner sweep's setting (else B starts from
 * A's; the two channels of a pair sat up to 18 indices apart) */
void rx_hop_seed(unsigned mhz, unsigned g)
{
    s_hop_b = mhz, s_greq[1] = gain_clamp(g % GAIN_LANE),
    s_lreq[1] = g / GAIN_LANE > 2 ? 2 : g / GAIN_LANE;
}

unsigned rx_agc(void) { return s_agc == 1 ? agc_t(s_lane, rx_agc_t) : 0; }
void rx_agc_hold(bool on) { s_agc_hold = on; }
/* the empty-slot ramp (acq.c hop_cb, agc_ramp): hop channel idx's next index, applied by rx_hop;
 * not while the acquisition holds the AGC or with it off */
void rx_ramp(unsigned idx, unsigned g)
{
    g = gain_clamp(g % GAIN_LANE); /* the lane stays (agc_ramp keeps it) */
    if (s_agc == 1 && !s_agc_hold) s_agc_n += s_greq[idx & 1] != g, s_greq[idx & 1] = g;
}

/* c < 0: manual index and lane (commands, the acquisition's gain search), both channels, waits for
 * the PHY lock. c 0/1: the software AGC's index and lane for that hop channel, applied only if it
 * is still the tuned one (a hop between the gate's choice and this call would put one channel's
 * gain on the other and store it there). */
bool set_gain(unsigned g, unsigned lane, int c)
{
    _lock_t l = phy_get_lock();
    if (c < 0) _lock_acquire(&l);
    else if (_lock_try_acquire(&l)) return false;
    else if (c != (s_freq == s_hop_b)) {
        _lock_release(&l);
        return false;
    }
    force_rx_gain(s_agc != 2, g, 0);
    set_lane(lane);
    s_gain = s_greq[c > 0] = g, s_lreq[c > 0] = lane;
    if (c < 0) s_greq[1] = g, s_lreq[1] = lane;
    _lock_release(&l);
    return true;
}

void rx_gain(unsigned g)
{ set_gain(gain_clamp(g % GAIN_LANE), g / GAIN_LANE > 2 ? 2 : g / GAIN_LANE, -1); }
unsigned rx_gain_now(void) { return s_gain + s_lane * GAIN_LANE; }
unsigned rx_gain_of(unsigned idx)
{ return gain_clamp(s_greq[idx & 1]) + s_lreq[idx & 1] * GAIN_LANE; }
unsigned rx_nf(void) { return s_nf_x16 / 16; }
bool rx_trace(void) { return s_trace; }
