// SPDX-License-Identifier: GPL-3.0-only
/* USB-Serial-JTAG output. Every writer holds s_usb: usb_write with its no-reader rule, rec_write
 * for the symbol and PCM records (takes s_usb itself), say() for text lines. Owns s_usb and the
 * say/skip counters. Callers: pipeline.c (records), every module (say), main.c (usb_init at boot).
 */
#include <stdarg.h>
#include <stdio.h>
#include "driver/usb_serial_jtag.h"
#include "esp_timer.h"
#include "acq.h"
#include "rx.h"

SemaphoreHandle_t s_usb;
#define SAY_MAX 848         /* the widest format: the stats line, 842 */
uint32_t s_say_n, s_say_us; /* say() calls and the time in them, any task */

/* The driver queues into its 2 KiB TX ring (two 1024-byte chunks, about 2.5 ms of host reads),
 * which only the host's reads drain: with no reader (port closed, no host) a blocking write never
 * returns. A reader gets backpressure as before; nothing fitting for 100 ms (one 100 ms write, or
 * the short waits of records and text lines) means no reader, and from then on writes do not wait
 * (dropped while the ring is full) until one fits again. Without the time rule a closed port cost
 * every record its 2 ms wait, 221 a second in mode pcm. A record cut there is resynchronised on by
 * the reader. Callers hold s_usb. */
bool usb_write(const void *p, size_t n, unsigned wait_ms)
{
    static bool noreader;
    if (wait_ms < 100 && xTaskGetCurrentTaskHandle() == s_send) wait_ms = 0; /* see usb_take */
    static int64_t fit_us; /* last chunk that fitted */
    const uint8_t *b = p;
    while (n) {
        size_t k = n > 1024 ? 1024 : n; /* the driver's ring takes a chunk whole or not at all */
        if (usb_serial_jtag_write_bytes(b, k, noreader ? 0 : pdMS_TO_TICKS(wait_ms)) != (int)k) {
            noreader |= wait_ms >= 100 || esp_timer_get_time() - fit_us > 100000;
            return false;
        }
        noreader = false, fit_us = esp_timer_get_time(), b += k, n -= k;
    }
    return true;
}

/* The send task never waits for USB: not for s_usb (another task's line may be waiting its REC_WAIT
 * for room) and not for room in the ring (usb_write). A host that stalls its reads by tens of ms
 * (WSL, a busy terminal, the TUI with --log) used to hold the task REC_WAIT per `# B` line or
 * record while the next bursts aged out of the ring: 77 bursts lost in 4 min with trace on
 * (centre). Its lines and records are dropped instead (sayskip, recskip); the audio is kept. Every
 * other task takes s_usb as before. False: not taken, nothing to give. */
bool usb_take(void)
{
    return xSemaphoreTake(s_usb, xTaskGetCurrentTaskHandle() == s_send ? 0 : portMAX_DELAY) ==
           pdTRUE;
}

/* Symbol and PCM records: written by the send task between two bursts' demodulation, so they wait
 * at most REC_WAIT for room. A host that reads late (host stalls of tens of ms) used to hold the
 * task in the write while the next bursts aged out of the ring: with PCM records read on the
 * host, 6.2 bursts/s dropped, 2.7 I2S frames/s of underrun against none with records off. Now the
 * record is skipped (counted in recskip); a payload that does not fit after its header leaves a cut
 * record, which the readers resynchronise on. */
uint32_t s_recskip;
void rec_write(const void *h, size_t hn, const void *p, size_t pn)
{
    if (!usb_take()) {
        ++s_recskip;
        return;
    }
    if (!usb_write(h, hn, REC_WAIT) || !usb_write(p, pn, REC_WAIT)) ++s_recskip;
    xSemaphoreGive(s_usb);
}

/* Text lines wait as records do (REC_WAIT; the send task not at all, usb_take): a line waiting 100
 * ms for room held s_usb, and the send task with it, while bursts aged out of the ring (0.5
 * bursts/s dropped with records on). A line that does not fit is skipped (sayskip). */
uint32_t s_sayskip;
void say(const char *fmt, ...)
{
    /* every say() format fits with all fields at their widest (tests/test_host.py test_say_fits); a
     * longer line is cut and still ends in a newline. Static, formatted under s_usb: no task stack
     * needs the room. The formatting (tens of us for the stats line) adds to the time s_usb is
     * held; a per-task buffer if it shows */
    static char line[SAY_MAX];
    va_list ap;
    int64_t t0 = esp_timer_get_time();
    ++s_say_n;
    if (!usb_take()) {
        ++s_sayskip;
        return;
    }
    va_start(ap, fmt);
    int n = vsnprintf(line, sizeof(line), fmt, ap);
    va_end(ap);
    if (n < 0) n = 0;
    else if (n >= (int)sizeof(line)) n = sizeof(line) - 1, line[n - 1] = '\n';
    if (!usb_write(line, n, REC_WAIT)) ++s_sayskip;
    xSemaphoreGive(s_usb);
    s_say_us += esp_timer_get_time() - t0;
}

/* RX must exceed one 64-byte USB packet; the host tools send at most 42 bytes of commands at once.
 */
void usb_init(void)
{
    usb_serial_jtag_driver_config_t usb = {.tx_buffer_size = 2048, .rx_buffer_size = 128};
    ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&usb));
    s_usb = xSemaphoreCreateMutex();
}
