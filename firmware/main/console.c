// SPDX-License-Identifier: GPL-3.0-only
/* Console commands, one line each from USB (or the autoplay sequence at boot): tuning, gain and
 * AGC, gate threshold, output mode and carriers, records, tracing, profiling, status. acq_command
 * and i2s_command see each line first. Owns the settings s_mode, s_car, s_cen_khz, s_dump, s_rec,
 * s_trace and s_thr_db. Callers: main.c. Reference: docs/CODE.md. */
#include <stdio.h>
#include <string.h>
#include "esp_heap_caps.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "nvs.h"
#include "soc/lp_aon_reg.h"
#include "acq.h"
#include "demod.h"
#include "i2s_out.h"
#include "rx.h"

unsigned s_thr_db = 8;
unsigned s_mode = 1,
         s_car = 1; /* mode: 1 IQ records, 2 symbol records, 3 both, 4 PCM, 6 symbol and PCM; car: 1
                     * lower, 2 upper, 3 both, 4 follow the played stream (pipeline.c) */
int s_cen_khz = 350; /* channel centre above the LO (the grid's .35 MHz) */
volatile bool s_dump;
bool s_rec = true; /* records on: written to USB (off: decode and I2S only) */
uint8_t s_trace; /* 2 (on): one # B line per demodulated burst (level, gain, q, audio); 1 (miss): #
                    MISS only */
static TaskStatus_t s_ts[PT_N]; /* tasks command, prof slow on */
static int s_feed = -1; /* feed_map index of the last `feed` (NVS Open-Ensemble/feed), -1 none */
static uint8_t s_play;  /* NVS Open-Ensemble/autoplay, read at boot: `stats` reads no flash while
                           audio plays */

/* the feed's stream and carriers; its group is `chan`'s (acq.c stores it), so a later `chan` moves
 * the feed to the other group. A feed on both carriers follows its stream (car 4), from the carrier
 * it usually rides (L lower, U upper) */
static void feed_use(int i)
{
    s_feed = i, pcm_stream = feed_map[i].stream, s_car = feed_map[i].car == 3 ? 4 : feed_map[i].car;
    s_cf = pcm_stream >= PCM_U0, s_cf_sw = 0;
}

/* the stored feed; none stored: the default feed (centre), unless a `chan` is stored (a board set
 * up before `feed`: that group's L0, or L1 for bass) */
void feed_init(void)
{
    nvs_handle_t h;
    uint8_t v, c;
    int i = FEED_DEFAULT;
    if (!nvs_open("Open-Ensemble", NVS_READONLY, &h)) {
        i = !nvs_get_u8(h, "feed", &v) && v < FEED_N ? v
            : nvs_get_u8(h, "chan", &c)              ? FEED_DEFAULT
                                                     : -1;
        nvs_get_u8(h, "autoplay", &s_play), nvs_close(h);
    }
    if (i >= 0) feed_use(i);
}

void command(const char *line)
{
    unsigned v;
    int c;
    if (acq_command(line) || i2s_command(line)) return;
    if (!strcmp(line, "feed list")) {
        char b[128];
        for (int i = 0, k = 0; i < FEED_N; ++i)
            k += snprintf(b + k, sizeof(b) - k, "%s%s", i ? "," : "", feed_map[i].name);
        say("# OK feed list=%s default=%s\n", b, feed_map[FEED_DEFAULT].name);
        return;
    }
    if (!strncmp(line, "feed", 4) && (!line[4] || line[4] == ' ')) {
        int i = line[4] ? feed_find(line + 5) : s_feed;
        if (line[4] && i < 0) {
            say("# ERR %s\n", line);
            return;
        }
        /* the group (relocks when it changes), then the stream and carriers; I2S plays pcm[0]. The
         * feed playing sent again (Play on PC sends the board's own feed) changes nothing: the ring
         * reset cost the audio queued in the ring (10-15 ms of silence, not counted), the carrier
         * follow went back to the feed's usual carrier */
        if (line[4] && (i != s_feed || pcm_stream != feed_map[i].stream ||
                        s_car != (feed_map[i].car == 3 ? 4 : feed_map[i].car))) {
            nvs_handle_t h;
            acq_command((const char *const[]){"chan any", "chan left", "chan right",
                                              "chan bass"}[feed_map[i].chan]);
            feed_use(i), i2s_command("i2s src l0");
            if (!nvs_open("Open-Ensemble", NVS_READWRITE, &h))
                nvs_set_u8(h, "feed", i), nvs_commit(h), nvs_close(h);
        }
        say("# OK feed=%s stream=%s car=%u\n", i < 0 ? "-" : feed_map[i].name,
            (const char *const[]){"L0", "L1", "U0", "U1"}[pcm_stream], s_car);
        return;
    }
    if (sscanf(line, "freq %u", &v) == 1 && v >= 5000 && v <= 6000) {
        int64_t us = rx_tune(v, CEN_KEEP);
        if (s_trace > 1) say("# TUNE %u t=%lld us=%lld\n", v, esp_timer_get_time(), us);
    } else if (sscanf(line, "lo %u", &v) == 1 && v >= 5000 && v <= 6000) { /* LO alone, as a hop */
        int64_t us = rx_hop(v, 0, 50);
        say("# LO %u t=%lld us=%lld\n", v, esp_timer_get_time(), us);
    } else if (sscanf(line, "gain %u", &v) == 1 && v <= 82)
        s_agc = 0, set_gain(v, 0, -1), s_retuned = true; /* coarse lane */
    else if (!strcmp(line, "agc on") || !strcmp(line, "agc off") || !strcmp(line, "agc hw"))
        s_agc = line[5] == 'n' ? 1 : line[5] == 'f' ? 0 : 2, set_gain(s_gain, s_lane, -1);
    else if (sscanf(line, "agc target %u", &v) == 1 && v >= 20 && v <= 95) rx_agc_t = v;
    else if (!strcmp(line, "cal")) tune(true), s_retuned = true;
    else if (!strcmp(line, "cal auto")) s_cal_auto = true;
    else if (!strcmp(line, "cal off")) s_cal_auto = false;
    else if (sscanf(line, "lane %u", &v) == 1 && v < 3)
        set_gain(s_gain, v, -1), s_retuned = true; /* AGC goes on from it */
    else if (sscanf(line, "thr %u", &v) == 1 && v >= 1 && v <= 40) s_thr_db = v;
    else if (!strcmp(line, "mode iq")) s_mode = 1;
    else if (!strcmp(line, "mode sym")) s_mode = 2;
    else if (!strcmp(line, "mode both")) s_mode = 3;
    else if (!strcmp(line, "mode pcm")) s_mode = 4;
    else if (!strcmp(line, "mode sympcm")) s_mode = 6;
    else if (sscanf(line, "car %u", &v) == 1 && v >= 1 && v <= 4) s_car = v;
    else if (sscanf(line, "cen %d", &c) == 1 && c > -2000 && c < 2000) s_cen_khz = c;
    else if (!strcmp(line, "restart")) esp_restart();
    else if (!strcmp(line, "phase")) {
        phase_probe();
        return;
    } else if (!strcmp(line, "download")) /* restarts into ROM download (flash) mode, no
                                           * confirmation; flash with
                                           * --before no-reset, or reset or power cycle to run the
                                           * firmware again */
    {
        REG_SET_FIELD(LP_AON_SYS_CFG_REG, LP_AON_FORCE_DOWNLOAD_BOOT, 1);
        esp_restart();
    } else if (!strcmp(line, "start")) s_dump = true;
    else if (!strcmp(line, "stop")) s_dump = false;
    else if (!strcmp(line, "records on") || !strcmp(line, "records off")) s_rec = line[9] == 'n';
    else if (!strcmp(line, "trace on") || !strcmp(line, "trace off") || !strcmp(line, "trace miss"))
        s_trace = line[7] == 'n' ? 2 : line[7] == 'i';
    else if (!strcmp(line, "pcm layers on") || !strcmp(line, "pcm layers off"))
        pcm_layers = line[12] == 'n';
    else if (!strcmp(line, "hq on") || !strcmp(line, "hq off") ||
             !strcmp(line, "hq")) { /* `store` keeps it */
        if (line[2]) i2s_hq(line[4] == 'n');
        say("# OK hq=%u\n", pcm_hq);
        return;
    } else if (!strcmp(line, "prof slow on") || !strcmp(line, "prof slow off")) {
        uint32_t tot;
        s_slow = false;
        s_pt_n = uxTaskGetSystemState(s_ts, PT_N, &tot);
        for (unsigned k = 0; k < s_pt_n; ++k) s_pt[k] = s_ts[k].xHandle;
        s_slow = line[11] == 'n';
    } else if (!strcmp(line, "autoplay on") || !strcmp(line, "autoplay off")) {
        nvs_handle_t h;
        s_play = line[10] == 'n';
        if (!nvs_open("Open-Ensemble", NVS_READWRITE, &h))
            nvs_set_u8(h, "autoplay", s_play), nvs_commit(h), nvs_close(h);
    } else if (!strcmp(line, "autoplay")) {
        say("# OK autoplay=%u\n", s_play);
        return;
    } else if (!strcmp(line, "tasks")) { /* run time per task since boot, us */
        uint32_t tot, n = uxTaskGetSystemState(s_ts, PT_N, &tot);
        for (uint32_t k = 0; k < n; ++k)
            say("# TASK %s %lu %u hwm=%u\n", s_ts[k].pcTaskName, s_ts[k].ulRunTimeCounter,
                s_ts[k].uxCurrentPriority, (unsigned)s_ts[k].usStackHighWaterMark);
        say("# TASK total %lu 0\n", tot);
        return;
    } else if (strcmp(line, "stats")) {
        say("# ERR %s\n", line);
        return;
    }
    nvs_stats_t nv = {0};
    nvs_get_stats(NULL, &nv); /* page counters kept in RAM */
    say("# OK freq=%u gain=%u lane=%u thr=%u rate=%u nf=%lu seen=%lu dumped=%lu dropped=%lu overruns=%lu cut=%lu "
        "usb_Bps=%lu dump=%u rec=%u mode=%u car=%u cen=%d heap=%u agc=%u target=%u gmax=%u cal=%u cal_us=%lld dcgen=%u "
        "restale=%u tf=%u lp=%u dmafree=%u dmabig=%u nvs=%u norec=%lu rshort=%lu rstruct=%lu offgrid=%lu alias=%lu repair=%lu "
        "feed=%s autoplay=%u layers=%u hq=%u lay=%lu nolay=%lu layskip=%lu hdrok=%lu hdrfix=%lu hdrfail=%lu\n",
        s_freq, s_gain, s_lane, s_thr_db, RATE_MSPS, s_nf_x16 / 16, s_seen, s_dumped, s_dropped,
        s_overruns, s_cut, s_sent_bytes, s_dump, s_rec, s_mode, s_car, s_cen_khz,
        (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL), s_agc, rx_agc_t, gain_max(),
        s_cal_auto, s_cal_us, s_dc_gen, s_restale, s_tune_fail,
        (unsigned)heap_caps_get_free_size(MALLOC_CAP_RTCRAM),
        (unsigned)heap_caps_get_free_size(MALLOC_CAP_DMA),
        (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_DMA), (unsigned)nv.free_entries,
        s_norec, demod_rej[0], demod_rej[1], s_offgrid, acq_alias_n, acq_repair_n,
        s_feed < 0 ? "-" : feed_map[s_feed].name, s_play, pcm_layers, pcm_hq, s_lay, s_nolay,
        pcm_layskip, s_hdr_ok, s_hdr_fix, s_hdr_fail);
}
