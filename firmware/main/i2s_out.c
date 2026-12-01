// SPDX-License-Identifier: GPL-3.0-only
/* I2S audio output: the decoded L0/L1 frames played at the air rate, 42480 Hz, 16-bit stereo.
 *
 * Frames go into a playout ring by burst timestamp (frame number = previous one + the elapsed
 * frame periods). The I2S DMA callback copies one DMA buffer at a time out of the ring: a frame
 * that never arrived is the previous frame mirrored in time (written into its slot, so a run of
 * them plays reversed, forward, reversed, ...), a frame of a burst that arrived whole (pcm_whole)
 * without the channels the source needs is silence (the bar did not send them: header-only frames,
 * pause ramps), nothing buffered ahead (underrun) is silence. A lost L0 frame is restored from the
 * next burst's padding copy (its samples 4i, the rest interpolated) as far as the ring and the
 * queued DMA buffers still hold it (docs/CODE.md, "I2S push and the anchor"). Once a second a PI
 * controller on the mean playout delay sets the MCLK trim, so the bar's frame rate drives the
 * sample clock and the ring stays level. Host build: i2s_test.c. Output: a PCM5102A DAC on GPIO 8
 * (BCK), 9 (LRCK) and 10 (DIN). */
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "acq.h"
#include "i2s_out.h"

#define RATE 42480
#define MCLK (RATE * 256) /* I2S_MCLK_MULTIPLE_256 */
#define SCLK 240000000    /* I2S_CLK_SRC_PLL_240M */
#define FRAME_X100 451995 /* frame period, 0.01 us (as tools/open_ensemble_play.py) */
#define RING_BYTES 7680   /* 20 mono frames (90 ms) or 10 stereo; see docs/CODE.md for the memory */
#define MAX_FRAMES (RING_BYTES / 384)
/* PI gains. 1 Hz of MCLK moves the delay by 1/256 sample/s, so with KP = 2 x 0.2 x 256 and KI =
 * 0.2^2 x 256 the loop is critically damped, both poles at 0.2/s: from a 150 ppm offset it settles
 * within 10 ppm in 12-17 s (i2s_test.c). Faster gains pass more of the timestamp jitter into the
 * trim. */
#define KP_HZ 102        /* MCLK Hz per sample of delay error (9.4 ppm) */
#define KI_HZ 10         /* MCLK Hz per sample of delay error per second */
#define TRIM_MAX_HZ 3262 /* +-300 ppm */
#define OUTLIER 48       /* 3 samples (1/16): a second's mean this far off the last one is held, */
#define OUTLIER_S 3      /* unless it persists this many seconds (a real step), */
#define QUIET_S 10       /* once the loop has been this many seconds within OUTLIER (settled) */
#define BCLK_GPIO 8
#define WS_GPIO 9
#define DOUT_GPIO 10
#define DMA_FRAMES 48 /* stereo samples per DMA buffer (1.13 ms; 4 per frame): 2 queued ahead */
#define DMA_DESC 3
#define BUF_US (DMA_FRAMES * 1000000 / RATE) /* one DMA buffer, us (1129) */
/* a late frame is written into a queued buffer only this long before the DMA starts reading it */
#define PATCH_US 50
/* hq: layers 2 and 3 are added to a frame in the ring only while the DMA callback that copies its
 * first buffer is at least this far ahead: the add with any preemption of the send task during it
 * (measured on air: 26 us mean, up to 0.32 ms), so the callback never copies a frame being refined
 */
#define HQ_GUARD_US 350

static int16_t *s_ring;            /* s_cap frames of 192 x s_ch samples */
static uint32_t s_tag[MAX_FRAMES]; /* per slot: frame number << 1 | 1 for silence (N = 0) */
/* hq: per slot and output, the decoded frame's exponent field (pcm_out_t ex, 0xff: not one layers 2
 * and 3 refine) with bit 5 layer 2, bit 6 layer 3 added; frames whose layer 2 is due, refined by
 * layer 2, by layer 3, layers that came after their frame had started playing */
static uint8_t s_hx[MAX_FRAMES][2];
static uint32_t s_hqdue, s_hq2, s_hq3, s_hqlate;
static unsigned s_src, s_ch = 1, s_cap = MAX_FRAMES,
                       s_target = MAX_FRAMES / 2; /* src: 0 L0, 1 L1, 2 mix, 3 stereo */
static const uint8_t s_need[4] = {1, 2, 3, 3};    /* present bits each source needs */
static unsigned s_tgt =
    1; /* i2s target, frames (0: half the ring): the latency margin plus target - 1 frames */
static volatile uint32_t s_rd, s_pos,
    s_newest;                         /* frame playing, next sample in it; newest frame received */
static const int16_t *s_cur, *s_prev; /* frame playing and the one before (NULL: silence) */
static bool s_anchored, s_auto = true;
static unsigned s_blind,
    s_lrun;         /* frames concealed in a row with nothing newer in; late bursts in a row */
static bool s_ucnt; /* the frame playing counted an underrun at its hand-off */
static bool s_restore =
    true; /* i2s restore: a lost L0 frame restored from the next burst's padding copy */
static uint32_t s_cmask;             /* slots holding a concealed frame (bit per slot) */
static uint32_t s_restored, s_rpart; /* lost frames restored whole, in part (their tail) */
static uint32_t s_interp;            /* frames played with a phase group filled in (pcm.c) */
static uint32_t s_last_k;
static int64_t s_last_t, s_sec, s_fill_sum, s_x0, s_int; /* delay sum and its anchor value, 1/16
                                                          * samples; integral, 1/16 MCLK Hz */
static int64_t s_cb_t; /* esp_timer at the last DMA callback, us */
static bool s_x0_ok;
static uint32_t s_fill_n, s_frames, s_conceal, s_silence, s_under, s_late, s_resync, s_patched;
static int16_t *s_buf[2]; /* the DMA buffers the last two callbacks filled, newest first (NULL: not
                           * a whole DMA buffer) */
static int s_trim, s_err; /* MCLK trim, Hz; last delay error, samples */
static int s_e1, s_held,
    s_quiet; /* last accepted delay error (1/16 samples); seconds held since; settled for */
static uint32_t s_outl;        /* seconds held as outliers */
static uint32_t s_mclk = MCLK; /* applied MCLK, Hz */
static int64_t s_smin =
    INT64_MAX; /* this second: least slack of a frame put, us (playout deadline - put) */
static void set_clock(void);
static volatile uint32_t s_aud_us; /* the last frame with audio put into the ring (esp_timer, us) */
static uint32_t s_wr =
    ~0u; /* the slot put is copying a frame into outside its section (~0u: none) */
/* Air to DAC: per slot the burst time of the decoded frame in it (-1: none, a restored one); the
 * frame that started in the last DMA buffer (its burst time, -1 none, and the sample it started
 * at); this second's sum, count, min, max of its burst time to the DMA's output of its first sample
 * (the buffer filled at a callback goes out after the DMA_DESC - 1 queued ones), us. The DAC's
 * interpolation filter (about 0.5 ms) comes after. */
static int64_t s_bt[MAX_FRAMES], s_a2d_t = -1, s_a2d_sum;
static unsigned s_a2d_i;
static uint32_t s_a2d_n;
static int32_t s_a2d_min = INT32_MAX, s_a2d_max;
#ifndef PUT_COPIED
/* host test (i2s_test.c): the DMA callback between put's copy and its publish */
#define PUT_COPIED()
#endif
uint32_t i2s_audio_us(void) { return s_aud_us; }

#ifdef I2S_HOST
#define LOCK()
#define UNLOCK()
#define CLOCK(now) (now)
#else
#include "driver/i2s_std.h"
#include "hal/i2s_hal.h"
#include "hal/i2s_ll.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
#define LOCK()                                                                                     \
    portENTER_CRITICAL(&s_mux) /* masks the I2S interrupt: the ring is shared with play() */
#define UNLOCK() portEXIT_CRITICAL(&s_mux)
#define CLOCK(now)                                                                                 \
    esp_timer_get_time() /* time inside the critical section (now was read before it) */
static i2s_chan_handle_t s_tx; /* created at the first i2s on, kept (with the ring) */

/* The MCLK divider write, from IRAM (linker.lf) in a critical section. The C5 sequence
 * (i2s_ll_tx_set_mclk) passes through divider 2 (MCLK 120 MHz, 11x the rate) before the target,
 * which clocks out extra samples on every write (about 0.65 from IRAM, 2 from flash). The trim
 * never moves the integer part (22 within +-300 ppm), so once the full sequence has run, a change
 * of the fractional part alone is one 32-bit store of div_conf (the HAL's x/y/z/yn1 mapping) with
 * no intermediate divider. False: no channel yet. */
static __attribute__((noinline)) bool clk_write(const hal_utils_clk_div_t *d)
{
    static bool full; /* the full sequence has run since boot */
    if (!s_tx) return false;
    LOCK();
    if (full && d->integer == PCR.i2s_tx_clkm_conf.i2s_tx_clkm_div_num) {
        pcr_i2s_tx_clkm_div_conf_reg_t r = {.val = PCR.i2s_tx_clkm_div_conf.val};
        r.i2s_tx_clkm_div_yn1 = r.i2s_tx_clkm_div_z = r.i2s_tx_clkm_div_y = r.i2s_tx_clkm_div_x = 0;
        if (d->denominator && d->numerator) { /* as i2s_ll_tx_set_mclk */
            uint32_t yn1 = d->numerator * 2 > d->denominator,
                     z = yn1 ? d->denominator - d->numerator : d->numerator;
            r.i2s_tx_clkm_div_yn1 = yn1, r.i2s_tx_clkm_div_z = z;
            r.i2s_tx_clkm_div_x = d->denominator / z - 1, r.i2s_tx_clkm_div_y = d->denominator % z;
        }
        PCR.i2s_tx_clkm_div_conf.val = r.val;
    } else i2s_ll_tx_set_mclk(&I2S0, d), full = true;
    UNLOCK();
    return true;
}
#endif

static uint32_t
    s_reset; /* ring resets of a playing timeline (i2s src, feed, chan): the queued audio dropped */
static void ring_reset(unsigned src)
{
    LOCK();
    s_reset += s_anchored;
    s_src = src, s_ch = s_src == 3 ? 2 : 1, s_cap = MAX_FRAMES / s_ch;
    s_target = s_tgt && s_tgt <= s_cap - 2 ? s_tgt : s_cap / 2;
    memset(s_tag, 0xff, sizeof(s_tag)), memset(s_hx, 0xff, sizeof(s_hx));
    s_rd = s_pos = s_newest = 0, s_cur = s_prev = NULL, s_anchored = false, s_blind = s_lrun = 0,
    s_cmask = 0;
    s_wr = ~0u;
    s_fill_sum = s_fill_n = 0;
    UNLOCK();
}

/* Decide what frame s_rd plays (DMA callback, at its first sample); the burst time of a decoded
 * frame, else -1 */
static int64_t next_frame(void)
{
    uint32_t r = s_rd, sl = r % s_cap;
    int16_t *f = s_ring + sl * 192 * s_ch;
    int64_t bt = -1;
    s_ucnt = false;
    if (s_tag[sl] == r << 1) s_cur = f, s_blind = 0, bt = s_bt[sl];
    else if (s_tag[sl] == (r << 1 | 1)) s_cur = NULL, ++s_silence, s_blind = 0;
    else if (sl != s_wr && s_prev && ((int32_t)(s_newest - r) > 0 || s_blind < 2)) {
        /* missing: the previous frame mirrored in time; with nothing newer in yet (the frame may
         * only be late, or the next ones lost too) for up to 2 frames in a row. Never into the slot
         * put is copying a frame into (s_wr): that frame plays silence from its hand-off until put
         * patches it in (put, the publish) */
        s_blind += (int32_t)(s_newest - r) <= 0;
        for (unsigned j = 0; j < 192; ++j)
            for (unsigned c = 0; c < s_ch; ++c) f[j * s_ch + c] = s_prev[(191 - j) * s_ch + c];
        s_tag[sl] = r << 1, s_cur = f, ++s_conceal, s_cmask |= 1u << sl;
    } else {
        /* underrun: audio ran dry (the frame before played audio, the concealment is used up,
         * nothing buffered ahead), counted once per run; a frame missing after silence (the bar's
         * no-audio frames, a search after a loss) plays silence uncounted */
        s_ucnt = s_anchored && s_prev && (int32_t)(r - s_newest) > 0, s_under += s_ucnt;
        s_cur = NULL;
    }
    s_prev = s_cur;
    return bt;
}

int i2s_gain_db;               /* output gain, dB (i2s gain), stored by `store` */
static int32_t s_gain = 32768; /* its multiplier, x 32768 (32768: unity, bypassed) */
static bool set_out_gain(int db)
{
    if (db < -40 || db > 12) return false;
    i2s_gain_db = db, s_gain = (int32_t)lround(32768 * pow(10, db / 20.0));
    return true;
}

/* One sample through the output gain, rounded and saturated to 16 bits: every write into a DMA
 * buffer (play, patch_in, restore) goes through it, so it covers every source */
static inline int16_t gain(int x)
{
    if (s_gain == 32768) return (int16_t)x;
    int64_t y = ((int64_t)x * s_gain + 16384) >> 15;
    return y > 32767 ? 32767 : y < -32768 ? -32768 : (int16_t)y;
}

/* n stereo samples into o (DMA callback) */
static void play(int16_t *o, unsigned n)
{
    s_buf[1] = s_buf[0], s_buf[0] = n == DMA_FRAMES ? o : NULL;
    s_a2d_t = -1;
    for (unsigned i = 0; i < n; ++i, o += 2) {
        int64_t bt = s_pos ? -1 : next_frame();
        if (bt >= 0) s_a2d_t = bt, s_a2d_i = i;
        const int16_t *p = s_cur ? s_cur + s_pos * s_ch : NULL;
        o[0] = p ? gain(p[0]) : 0, o[1] = p ? gain(p[s_ch - 1]) : 0;
        if (++s_pos == 192) s_pos = 0, ++s_rd;
    }
}

/* A DMA callback held off (a flash write, the NVS store of a verified pair in a music gap: this
 * interrupt is not IRAM-safe) while the DMA went on: it replayed its queued buffers, and one
 * callback comes for all their ends. The playout position follows the DMA (the samples due
 * meanwhile are skipped), so the timeline keeps its delay; without it every later frame played that
 * much later, and the clock loop pulled the delay back at its 300 ppm limit (measured: a store held
 * the callback 17 ms, 15 buffers: 720 samples of delay, then 57 s at the limit). now: this
 * callback's time; the buffers that ended since the last one: the elapsed buffer periods (0.1 of
 * slack for that one's latency), at least 1. A previous callback late by over 0.1 buffer and a
 * stall ending just before a buffer's end can skip one buffer too many (1.13 ms), which the clock
 * loop then takes back; at most 4 rings are skipped */
static uint32_t s_stall; /* DMA buffers skipped so */
static void catch_up(int64_t now)
{
    static int16_t o[2 * DMA_FRAMES];
    int64_t n = ((now - s_cb_t) * 10 + BUF_US) / (BUF_US * 10) - 1;
    for (n = n > 4 * MAX_FRAMES * 4 ? 4 * MAX_FRAMES * 4 : n; n > 0; --n)
        play(o, DMA_FRAMES), ++s_stall;
}

/* The DMA callback's time, after play(): the air-to-DAC time of the frame that started in its
 * buffer */
static void played(int64_t now)
{
    s_cb_t = now;
    if (s_a2d_t < 0) return;
    int32_t a = (int32_t)(now + (DMA_DESC - 1) * BUF_US + s_a2d_i * 1000000LL / RATE - s_a2d_t);
    s_a2d_sum += a, ++s_a2d_n, s_a2d_min = a < s_a2d_min ? a : s_a2d_min,
                               s_a2d_max = a > s_a2d_max ? a : s_a2d_max;
}

/* From the last DMA callback to the one that takes the sample d >= 0 samples after the next one to
 * play, us: the callback copies the DMA buffer's 48 samples out of the ring at once, the one after
 * the next at the next callback */
static int64_t ahead_us(int32_t d)
{ return (int64_t)(d / DMA_FRAMES + 1) * DMA_FRAMES * 1000000 / RATE; }

/* Time the DMA callback takes the sample d samples after the next one to play, projected from the
 * last callback, us */
static int64_t due_at(int32_t d) { return s_cb_t + ahead_us(d); }

/* Samples from the next one to play to the first sample of frame k, negative behind it: in wrapping
 * 32-bit arithmetic, so a frame number far from s_rd (the timeline not anchored after ring_reset,
 * s_last_k from before it) wraps instead of overflowing */
static int32_t ahead_of(uint32_t k) { return (int32_t)((k - s_rd) * 192 - s_pos); }

/* The same as due_at for the first sample of frame k */
static int64_t due(uint32_t k) { return due_at(ahead_of(k)); }

/* Frame number of burst time t (anchored timeline). The anchor is read in a short section of its
 * own and the 64-bit division runs unmasked: callers call it before they take the lock (the
 * division was most of i2s_hq_want's 7.6 us) */
static uint32_t frame_of(int64_t t)
{
    LOCK();
    uint32_t k = s_last_k;
    int64_t d = (t - s_last_t) * 100;
    UNLOCK();
    return k + (int32_t)((d + (d < 0 ? -FRAME_X100 / 2 : FRAME_X100 / 2)) / FRAME_X100);
}

/* hq: layers 2 and 3 of burst f into frame k (two frames before it) where it still holds the
 * decoded frame and its hand-off (the callback that copies its first DMA buffer out of the ring) is
 * at least HQ_GUARD_US ahead of now; the outputs the source plays, added to its mix or channel.
 * Runs unmasked (send task: put, i2s_refine after a fetch past the push): the slot is published
 * (its tag is k's), so the callback reads it but never writes it, and the guard keeps that read
 * after the add. A layer that misses the guard counts hqlate and the frame plays without it. */
static void refine(uint32_t k, const pcm_out_t *f, int64_t now)
{
    uint32_t sl = k % s_cap;
    if (s_tag[sl] != k << 1 || s_cmask >> sl & 1) return;
    LOCK();
    int32_t d = ahead_of(k);
    int64_t cb = s_cb_t;
    UNLOCK();
    bool on = d >= 0 && cb + ahead_us(d) - CLOCK(now) >= HQ_GUARD_US;
    for (unsigned c = 0; c < 2; ++c) {
        unsigned h = s_hx[sl][c], e = h & 31, was = h >> 5 & 3;
        if (h == 0xff || !(s_need[s_src] >> c & 1)) continue;
        if (!on) {
            s_hqlate += was < 3 && f->lx[c][was & 1] == e + 12 + 2 * (was & 1);
            continue;
        }
        unsigned now =
            pcm_hq_add(s_ring + sl * 192 * s_ch + (s_src == 3 ? c : 0), s_ch, e, was, f, c);
        s_hq2 += (now & ~was) & 1, s_hq3 += (now & ~was) >> 1 & 1, s_hx[sl][c] = e | now << 5;
    }
}

/* Frame f's samples, as the source plays them, into ring slot d */
static void copy_in(int16_t *d, const pcm_out_t *f)
{
    for (unsigned j = 0; j < 192; ++j) {
        int a = f->pcm[0][j], b = f->pcm[1][j], m = a + b;
        if (s_src == 3) d[2 * j] = a, d[2 * j + 1] = b;
        else d[j] = s_src == 0 ? a : s_src == 1 ? b : m > 32767 ? 32767 : m < -32768 ? -32768 : m;
    }
}

/* Patch rule (put): may the first s_pos samples of the frame playing, handed off by the last nb
 * callbacks, be rewritten in the DMA buffers? Only whole buffers, at most 2, each still PATCH_US
 * from the DMA's read of it */
static bool patch_ok(int64_t now)
{
    unsigned nb = s_pos / DMA_FRAMES;
    return s_pos && s_pos % DMA_FRAMES == 0 && nb <= 2 && s_buf[0] && s_buf[nb - 1] &&
           CLOCK(now) + PATCH_US < s_cb_t + (int64_t)(3 - nb) * BUF_US;
}

/* The frame playing, k in slot p (NULL: the bar's no-audio frame, silence), written over its first
 * s_pos samples in the DMA buffers; from there on it plays from p. The counts of its hand-off are
 * replaced */
static void patch_in(const int16_t *p)
{
    for (unsigned j = 0; j < s_pos; ++j) {
        int16_t *o = s_buf[(s_pos - 1 - j) / DMA_FRAMES] + 2 * (j % DMA_FRAMES);
        o[0] = p ? gain(p[j * s_ch]) : 0, o[1] = p ? gain(p[j * s_ch + s_ch - 1]) : 0;
    }
    s_conceal -= s_cur != NULL, s_under -= s_ucnt, s_silence += !p;
    s_cur = s_prev = p, s_blind = 0, ++s_patched;
}

/* One burst into the ring (send task); now: current time, t: burst time, us.
 * The section decides the frame and claims its slot; the copy into the slot (192 samples, LP SRAM)
 * and the hq refinement of frame k - 2 run unmasked, and a second section publishes the frame. The
 * ring has one producer (the send task: put, restore) and one consumer (the I2S DMA callback,
 * play), on one core. Races with the callback:
 * - The claim sets the slot's tag to missing and s_wr to the slot. A hand-off of the frame before
 * the publish finds no tag of its own and does not conceal into s_wr (next_frame): it plays
 * silence, and the slot's samples are written by the copy alone.
 * - The publish (tag k << 1) comes after the copy, so the callback never sees the tag over a slot
 * still being written: what it sees before is the missing tag (silence, above).
 * - A hand-off during the copy is found at the publish (frame k behind the playing position):
 * patched into the queued DMA buffers by the late-frame rule (it plays whole), else counted late
 * (silence for the rest).
 * - A frame already late when it arrives (the patch case at entry) rewrites the slot of the frame
 * playing and the DMA buffers: copied and patched in the first section, as before. The console's
 * ring_reset, i2s_hq and i2s target run at a lower priority than the send task, so they cannot fall
 * between the sections; ring_reset clears s_wr anyway, and the publish then writes nothing. */
static void put(int64_t now, int64_t t, const pcm_out_t *f)
{
    uint32_t kt = frame_of(t);
    if (pcm_hq && s_anchored) refine(kt - 2, f, now);
    LOCK();
    uint32_t rd = s_rd, k = s_anchored ? kt : rd;
    int32_t ahead = (int32_t)(k - rd);
    /* Too late: the frame has started playing (at s_pos 0 frame rd has not: the next callback
     * starts it). Dropped (late) while later frames are buffered, or as a straggler: at most one
     * frame late and fewer than 2 late in a row (its frame was concealed, the timeline holds). Late
     * otherwise (a stall) or past the ring (the slot of frame rd - 1 must survive for the
     * concealment) re-anchors. */
    bool late = s_anchored && (ahead < 0 || (!ahead && s_pos));
    /* Patch: a frame late by at most 2 DMA buffers (its first s_pos samples copied, by the last nb
     * callbacks) whose copied samples all sit in buffers the DMA has not started reading is written
     * into them and plays whole. Races: the callback cannot run meanwhile (this is a critical
     * section that masks the I2S interrupt, and the callback is the only writer of the buffers and
     * of s_buf). The DMA hardware can: it reads the 3 buffers in turn, each from the callback of
     * the one before, so the buffer filled at the last callback (s_cb_t) is read from s_cb_t + 2
     * buffers and the one filled at the callback before from s_cb_t + 1 buffer. The time is read
     * here, inside the critical section, and the oldest buffer written must still be PATCH_US (a
     * write of at most 96 samples takes a few us) from its read; a callback overdue past that
     * (masked or slow) leaves the frame late, as it was. */
    bool patch = late && !ahead && patch_ok(now);
    late &= !patch;
    if (late && ((int32_t)(s_newest - rd) > 0 || (ahead >= -1 && s_lrun < 2))) {
        ++s_late, ++s_lrun, s_last_k = k, s_last_t = t;
        UNLOCK();
        return;
    }
    if (!s_anchored || late || ahead > (int32_t)s_cap - 2) {
        /* Anchor: the frame starts in the first DMA buffer due at least the latency margin plus
         * target - 1 frames after the burst time, so the delay does not depend on this burst's
         * decode latency nor on the playout's phase: the frame boundaries move to that buffer
         * (s_pos set in whole buffers; the frame playing skips or repeats up to 3 of them), so the
         * hand-off lands within one buffer (1.13 ms) above the margin. A burst decoded more than a
         * frame past the margin (after a stall) would hold the whole timeline that much later:
         * dropped, up to 2 in a row. */
        if (now - t > LAT_US + HQ_DELAY + FRAME_X100 / 100 && s_lrun < 2) {
            ++s_late, ++s_lrun;
            UNLOCK();
            return;
        }
        /* A muted frame (the side check pending) does not set a new timeline: after a feed switch
         * to the other group the old group's bursts come on until the retune, a fraction of a frame
         * off the new group's, which then played that much off the anchor margin
         * (measured: 16.4-18.9 ms burst to DMA output with hq on, against 17.3-18.4) and the clock
         * loop held them there; the frames of the group the side check passes anchor it */
        if (!s_anchored && acq_mute()) {
            UNLOCK();
            return;
        }
        int64_t at = t + LAT_US + HQ_DELAY + (int64_t)(s_target - 1) * FRAME_X100 / 100;
        int32_t d = 0; /* samples from the playing position to that buffer */
        while (due_at(d) < at && d < ((int32_t)s_cap - 2) * 192) d += DMA_FRAMES;
        s_pos = (192 - d % 192) % 192, k = rd + (s_pos + d) / 192;
        s_resync += s_anchored, s_anchored = true;
        s_newest = k, s_fill_sum = s_fill_n = 0, s_x0_ok = false,
        s_sec = now; /* new timeline: new delay anchor */
    }
    s_lrun = 0, s_last_k = k, s_last_t = t, ++s_frames;
    if (due(k) - now < s_smin) s_smin = due(k) - now;
    uint32_t sl = k % s_cap;
    int16_t *d = s_ring + sl * 192 * s_ch;
    s_cmask &= ~(1u << sl), s_hx[sl][0] = s_hx[sl][1] = 0xff, s_bt[sl] = t;
    bool mute = acq_mute(), has = !mute && (f->present & s_need[s_src]) == s_need[s_src],
         own = has && !patch;
    /* silence: a frame without the channels from a burst that arrived whole (the bar did not send
     * them: its header-only frames, pause ramps, a silent stream), or every frame while the
     * acquisition mutes (side check); from a burst not known whole (cut short by a fade, a segment
     * failed, the other carrier not decoded) a frame without them is a loss, concealed */
    if (!has && (mute || f->whole)) s_tag[sl] = k << 1 | 1;
    else if (own) s_tag[sl] = ~0u, s_wr = sl; /* claimed: copied below, published after the copy */
    else if (has) copy_in(d, f), s_tag[sl] = k << 1, s_hx[sl][0] = f->ex[0], s_hx[sl][1] = f->ex[1];
    else s_tag[sl] = ~0u; /* channels missing: concealed when played */
    if (patch && s_tag[sl] != ~0u)
        patch_in(s_tag[sl] == k << 1 ? d : NULL); /* a loss stays concealed */
    if ((int32_t)(k - s_newest) > 0) s_newest = k;
    /* Playout delay of this burst: from its time t to the DMA hand-off of frame k, projected from
     * the last DMA callback (1/16 samples). It moves only with the clock difference: not with the
     * decode latency of the burst nor with the DMA granularity, as the fill level does. */
    s_fill_sum +=
        ((int64_t)(int32_t)(k - rd) * 192 - s_pos) * 16 - (t - s_cb_t) * RATE * 16 / 1000000,
        ++s_fill_n;
    UNLOCK();
    if (own) {
        copy_in(d, f);
        PUT_COPIED();
        LOCK();
        if (s_wr == sl) {
            s_wr = ~0u;
            bool ok = ahead_of(k) >= 0, in = ok || (s_rd == k && patch_ok(now));
            if (in) s_tag[sl] = k << 1, s_hx[sl][0] = f->ex[0], s_hx[sl][1] = f->ex[1];
            if (in && !ok) patch_in(d); /* handed off during the copy (as silence): patched in */
            else if (!in) ++s_late;     /* past the patch rule: silence for the rest */
        }
        UNLOCK();
    }
    if (has) {
        s_aud_us = (uint32_t)now, s_interp += pcm_filled(f, s_need[s_src]);
        s_hqdue += pcm_hq && ((s_need[s_src] & 1 && f->ex[0] != 0xff) ||
                              (s_need[s_src] & 2 && f->ex[1] != 0xff));
    }
    if (now - s_sec < 1000000 || !s_fill_n) return;
    /* Once a second: PI control of the clock on the mean delay against the delay of the first
     * second after the anchor. The integral carries the bar's offset (no steady-state error); it is
     * held while the trim is at the limit (anti-windup). The divider quantises to up to 6 ppm;
     * set_clock writes it only when the trim moves it to another step. */
    s_sec = now;
    int64_t m = s_fill_sum / s_fill_n;
    s_fill_sum = s_fill_n = 0;
    if (!s_x0_ok) s_x0 = m, s_x0_ok = true, s_e1 = s_held = s_quiet = 0;
    int e = (int)(m - s_x0), jump = abs(e - s_e1) > OUTLIER,
        out = jump && s_quiet >= QUIET_S && s_held < OUTLIER_S - 1;
    s_err = e / 16;
    /* An outlier leaves the trim and the integral alone (settled loop only: while it settles the
     * mean moves faster) */
    if (out) ++s_held, ++s_outl;
    else s_quiet = jump ? 0 : s_quiet + 1, s_e1 = e, s_held = 0;
    if (s_auto && !out) {
        int64_t i = s_int + KI_HZ * e, u = (KP_HZ * e + i) / 16;
        if (u > TRIM_MAX_HZ) u = TRIM_MAX_HZ;
        else if (u < -TRIM_MAX_HZ) u = -TRIM_MAX_HZ;
        else s_int = i;
        if (u != s_trim) s_trim = (int)u, set_clock();
    }
    LOCK();
    int32_t a2d = s_a2d_n ? (int32_t)(s_a2d_sum / s_a2d_n) : 0, a2dmin = s_a2d_n ? s_a2d_min : 0,
            a2dmax = s_a2d_max;
    s_a2d_sum = s_a2d_n = s_a2d_max = 0, s_a2d_min = INT32_MAX;
    UNLOCK();
    say("# I2S err=%d tgt=%u trim=%d mclk=%u frames=%u conceal=%u silence=%u under=%u late=%u resync=%u outl=%u "
        "smin=%d patched=%u restored=%u restored_partial=%u interp=%u hq=%u hqdue=%u hq2=%u hq3=%u hqlate=%u "
        "a2d=%ld a2dmin=%ld a2dmax=%ld stall=%u reset=%u%s\n",
        s_err, s_target, s_trim, (unsigned)s_mclk, (unsigned)s_frames, (unsigned)s_conceal,
        (unsigned)s_silence, (unsigned)s_under, (unsigned)s_late, (unsigned)s_resync,
        (unsigned)s_outl, (int)s_smin, (unsigned)s_patched, (unsigned)s_restored, (unsigned)s_rpart,
        (unsigned)s_interp, pcm_hq, (unsigned)s_hqdue, (unsigned)s_hq2, (unsigned)s_hq3,
        (unsigned)s_hqlate, (long)a2d, (long)a2dmin, (long)a2dmax, (unsigned)s_stall,
        (unsigned)s_reset, out ? " held" : "");
    s_smin = INT64_MAX;
}

/* Frame k is a loss the padding copy of frame k + 1 restores: the source plays L0 alone, and k is
 * missing and not yet handed off, or concealed (the previous frame mirrored) with samples still in
 * the ring or the queued DMA buffers */
static bool lost(uint32_t k)
{
    uint32_t sl = k % s_cap;
    int32_t a = (int32_t)(k - s_rd);
    if (!s_restore || s_src || pcm_stream != PCM_L0 || !s_anchored || a < -1 ||
        a > (int32_t)s_cap - 2)
        return false;
    if (s_tag[sl] == k << 1) return s_cmask >> sl & 1;
    return s_tag[sl] != (k << 1 | 1) && (a > 0 || (!a && !s_pos));
}

/* The padding copy f->pad of burst t (the previous frame's L0 samples 4i) into that frame when it
 * is a loss: samples 4i from the copy, 4i+1..4i+3 linear toward 4i+4 (the last ones toward the next
 * frame's first sample when that one is real, else held), written into the ring from the playing
 * position on and, behind it, into the queued DMA buffers the DMA has not started reading (the
 * late-frame patch rule). Whole: counted restored (and no longer concealed); a tail:
 * restored_partial. Linear, no filter, as pcm.c's half frames (about 34 dB SNR) */
static void restore(int64_t now, int64_t t, const pcm_out_t *f)
{
    uint32_t k = frame_of(t) - 1;
    LOCK();
    uint32_t sl = k % s_cap, nx = (k + 1) % s_cap;
    if (!f->has_pad || !lost(k)) {
        UNLOCK();
        return;
    }
    int16_t *d = s_ring + sl * 192, e = s_tag[nx] == (k + 1) << 1 ? s_ring[nx * 192] : f->pad[47];
    int32_t a = ahead_of(k); /* sample 0 ahead of the playing position */
    int64_t c = CLOCK(now) + PATCH_US;
    bool ok[2] = {s_buf[0] && c < s_cb_t + 2 * BUF_US,
                  s_buf[1] && c < s_cb_t + BUF_US}; /* newest first */
    unsigned w = 0;
    for (int j = 0; j < 192; ++j) {
        int q = j & 3, x0 = f->pad[j >> 2], x1 = j < 188 ? f->pad[(j >> 2) + 1] : e, p = a + j,
            b = (-p - 1) / DMA_FRAMES;
        int16_t v = (int16_t)((x0 * (4 - q) + x1 * q + 2) >> 2);
        if (p >= 0) d[j] = v, ++w;
        else if (b < 2 && ok[b]) {
            int16_t *o = s_buf[b] + 2 * (p + DMA_FRAMES * (b + 1));
            o[0] = o[1] = gain(v), ++w;
        }
    }
    if (w == 192) s_conceal -= s_cmask >> sl & 1, ++s_restored;
    else s_rpart += w > 0;
    s_tag[sl] = k << 1, s_cmask &= ~(1u << sl), s_hx[sl][0] = s_hx[sl][1] = 0xff, s_bt[sl] = -1;
    UNLOCK();
}

/* The layers frame k awaits (i2s_hq_want); *at (if not NULL): the latest time refine still adds
 * them, its hand-off less HQ_GUARD_US (the 64-bit division outside the section) */
static unsigned hq_want(uint32_t k, int64_t *at)
{
    LOCK();
    uint32_t sl = k % s_cap;
    unsigned r = 0;
    for (unsigned c = 0; c < 2; ++c) {
        unsigned h = s_hx[sl][c], s = pcm_s(h & 31); /* layers 0 and 1 refined it at s >= 5 */
        if (h != 0xff && s_need[s_src] >> c & 1)
            r |= (~h >> 5 & 1) | (s >= 7 && !(h >> 6 & 1)) << 1;
    }
    int32_t d = ahead_of(k);
    int64_t cb = s_cb_t;
    if (!s_anchored || s_tag[sl] != k << 1 || s_cmask >> sl & 1 || d < 0) r = 0;
    UNLOCK();
    if (at) *at = r ? cb + ahead_us(d) - HQ_GUARD_US : 0;
    return r;
}

void i2s_hq(bool on) /* the timeline re-anchors at the new delay */
{
    LOCK();
    pcm_hq = on, s_anchored = false;
    UNLOCK();
}

/* Apply the trim: the divider as i2s_channel_tune_rate computes it, written only when it changes
 * (its steps are 0.1-6 ppm apart, so most small moves of the trim keep it and the I2S clock is left
 * alone). A fraction 1/n (div_z 1, div_y 0; trims -1161..-1026, +1191..+1315 and from +3249 Hz) is
 * not used: written over another fraction, it was dropped in about 1 write of 12 and the clock ran
 * at the integer divider, 240 MHz / 22
 * (+3250 ppm), until the next write. The delay fell 135 samples in that second and the loop then
 * held the trim at its -300 ppm limit for 40 s. Its neighbour k/(nk - 1) or k/(nk + 1) on the
 * target's side (the largest k with a denominator under 512) takes its place, at most 6.4 ppm off,
 * as the divider's own steps. Fractions near 1 (the other div_y 0 case) do not occur within +-300
 * ppm. */
static hal_utils_clk_div_t s_div; /* divider last written */
static void set_clock(void)
{
    hal_utils_clk_div_t d = {0};
    uint32_t m = MCLK + s_trim, n;
    i2s_hal_calc_mclk_precise_division(SCLK, m, &d);
    if (d.numerator == 1 && (n = d.denominator) > 2) {
        bool up = (uint64_t)(SCLK % m) * n > m; /* the target fraction above 1/n */
        d.numerator = (up ? 512 : 510) / n, d.denominator = n * d.numerator + (up ? -1 : 1);
    }
    if (!memcmp(&d, &s_div, sizeof d) || !clk_write(&d)) return;
    s_div = d;
    s_mclk = d.numerator ? (uint32_t)((uint64_t)SCLK * d.denominator /
                                      ((uint64_t)d.integer * d.denominator + d.numerator))
                         : SCLK / d.integer;
}

#ifndef I2S_HOST
static volatile bool s_on;
static uint64_t s_cb_n; /* stereo samples handed to the DMA, at s_cb_t */

static bool on_sent(i2s_chan_handle_t h, i2s_event_data_t *e, void *ctx)
{
    int64_t now = esp_timer_get_time();
    catch_up(now);
    play(e->dma_buf, e->size / 4);
    s_cb_n += e->size / 4, played(now);
    return false;
}

unsigned i2s_need(void) { return s_on ? s_need[s_src] : 3; }

void i2s_push(uint64_t t_us, const pcm_out_t *f)
{
    if (s_on) put(esp_timer_get_time(), (int64_t)t_us, f);
}

unsigned i2s_hq_want(uint64_t t_us, int64_t *at)
{ return s_on && pcm_hq ? hq_want(frame_of((int64_t)t_us) - 2, at) : 0; }

void i2s_refine(uint64_t t_us, const pcm_out_t *f)
{
    if (s_on && pcm_hq && s_anchored) refine(frame_of((int64_t)t_us) - 2, f, esp_timer_get_time());
}

bool i2s_whole(uint64_t t_us) { return i2s_hq_want(t_us, NULL) || i2s_lost(t_us); }

bool i2s_lost(uint64_t t_us)
{
    if (!s_on) return false;
    uint32_t k = frame_of((int64_t)t_us) - 1;
    LOCK();
    bool r = s_anchored && lost(k);
    UNLOCK();
    return r;
}

void i2s_pad(uint64_t t_us, const pcm_out_t *f)
{
    if (s_on) restore(esp_timer_get_time(), (int64_t)t_us, f);
}

/* Ring in LP SRAM (the DRAM heap is nearly gone), DMA buffers (3 x 192 bytes) and the channel in
 * DMA-capable DRAM, about 1.3 KB of it. Created once at boot, after Wi-Fi and the receiver have
 * theirs, and kept: i2s off only stops the channel, so a burst being pushed never sees them freed.
 * Allocated at the first i2s on instead, they met a heap that NVS writes and runtime allocations
 * had shrunk (ESP_ERR_NO_MEM with 1600 bytes free). i2s on retries the creation if the boot one
 * failed. */
int i2s_init(void)
{
    s_ring = heap_caps_malloc(RING_BYTES, MALLOC_CAP_RTCRAM);
    if (!s_ring) s_ring = heap_caps_malloc(RING_BYTES, MALLOC_CAP_INTERNAL);
    if (!s_ring) return ESP_ERR_NO_MEM;
    i2s_chan_config_t cc = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    cc.dma_desc_num = DMA_DESC, cc.dma_frame_num = DMA_FRAMES;
    /* PLL 240 MHz: the fractional MCLK divider lands within 6 ppm of any rate +-300 ppm around
     * 42480 Hz (160 MHz: 19 ppm) */
    i2s_std_config_t sc = {
        .clk_cfg = {.sample_rate_hz = RATE,
                    .clk_src = I2S_CLK_SRC_PLL_240M,
                    .mclk_multiple = I2S_MCLK_MULTIPLE_256},
        .slot_cfg =
            I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {.mclk = I2S_GPIO_UNUSED,
                     .bclk = BCLK_GPIO,
                     .ws = WS_GPIO,
                     .dout = DOUT_GPIO,
                     .din = I2S_GPIO_UNUSED},
    };
    i2s_event_callbacks_t cb = {.on_sent = on_sent};
    esp_err_t e = i2s_new_channel(&cc, &s_tx, NULL);
    if (!e) e = i2s_channel_init_std_mode(s_tx, &sc);
    if (!e) e = i2s_channel_register_event_callback(s_tx, &cb, NULL);
    if (e) {
        if (s_tx) i2s_del_channel(s_tx), s_tx = NULL;
        free(s_ring), s_ring = NULL;
    }
    return e;
}

bool i2s_command(const char *line)
{
    static const char *const src[4] = {"l0", "l1", "mix", "stereo"};
    char w[8];
    int v;
    if (strncmp(line, "i2s", 3) || (line[3] && line[3] != ' ')) return false;
    if (!strcmp(line, "i2s on")) {
        esp_err_t e = s_tx ? ESP_OK : i2s_init();
        if (!e && !s_on)
            ring_reset(s_src), s_trim = s_err = s_int = 0, s_cb_t = esp_timer_get_time(),
                               set_clock(), e = i2s_channel_enable(s_tx);
        if (e) {
            say("# ERR i2s on %d lp=%u dma=%u\n", e,
                (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_RTCRAM),
                (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_DMA));
            return true;
        }
        s_on = true;
    } else if (!strcmp(line, "i2s off")) {
        if (s_on) s_on = false, i2s_channel_disable(s_tx);
    } else if (sscanf(line, "i2s src %7s", w) == 1) {
        for (v = 0; v < 4 && strcmp(w, src[v]); ++v) {}
        if (v == 4) {
            say("# ERR %s\n", line);
            return true;
        }
        ring_reset(v);
    } else if (sscanf(line, "i2s target %d", &v) ==
               1) { /* re-anchors the timeline at the new target */
        if (v < 1 || v > (int)s_cap - 2) {
            say("# ERR %s (1..%u)\n", line, s_cap - 2);
            return true;
        }
        LOCK();
        s_tgt = s_target = v, s_anchored = false;
        UNLOCK();
    } else if (!strcmp(line, "i2s restore on") || !strcmp(line, "i2s restore off"))
        s_restore = line[13] == 'n';
    else if (!strcmp(line, "i2s trim auto"))
        s_auto = true, s_int = (int64_t)s_trim * 16; /* bumpless */
    else if (sscanf(line, "i2s trim %d", &v) == 1 && abs(v) <= 300)
        s_auto = false, s_trim = (int)((int64_t)v * MCLK / 1000000), set_clock();
    else if (!strcmp(
                 line,
                 "i2s count")) { /* sample clock against esp_timer: two readings give the rate */
        LOCK();
        uint64_t n = s_cb_n;
        int64_t t = s_cb_t;
        UNLOCK();
        say("# I2S count n=%llu us=%lld hq=%u\n", n, t, pcm_hq);
        return true;
    } else if (sscanf(line, "i2s gain %d", &v) == 1 && set_out_gain(v)) {
    } else if (strcmp(line, "i2s") && strcmp(line, "i2s target")) {
        say("# ERR %s\n", line);
        return true;
    }
    say("# OK i2s=%u src=%s cap=%u target=%u auto=%u trim=%d mclk=%u err=%d frames=%u conceal=%u silence=%u "
        "under=%u late=%u resync=%u outl=%u patched=%u restore=%u restored=%u restored_partial=%u interp=%u hq=%u "
        "hqdue=%u hq2=%u hq3=%u hqlate=%u gain=%d pins=%u,%u,%u\n",
        s_on, src[s_src], s_cap, s_target, s_auto, s_trim, (unsigned)s_mclk, s_err,
        (unsigned)s_frames, (unsigned)s_conceal, (unsigned)s_silence, (unsigned)s_under,
        (unsigned)s_late, (unsigned)s_resync, (unsigned)s_outl, (unsigned)s_patched, s_restore,
        (unsigned)s_restored, (unsigned)s_rpart, (unsigned)s_interp, pcm_hq, (unsigned)s_hqdue,
        (unsigned)s_hq2, (unsigned)s_hq3, (unsigned)s_hqlate, i2s_gain_db, BCLK_GPIO, WS_GPIO,
        DOUT_GPIO);
    return true;
}
#endif
