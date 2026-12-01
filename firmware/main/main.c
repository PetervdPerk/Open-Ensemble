// SPDX-License-Identifier: GPL-3.0-only
/* Open-Ensemble: continuous single-channel receiver for the ESP32-C5.
 *
 * The PHY is tuned with the RF test calls (narrow analog branch, 11 MHz filter,
 * fixed gain). The modem's dump writer is started in a circular mode that never
 * triggers, which keeps the ADC samples flowing on the MODEM_DIAG debug bus;
 * eight of its bits (4-bit I, 4-bit Q) are looped through the GPIO matrix into
 * PARLIO RX, which samples them at RATE_MSPS into a GDMA ring. An energy gate
 * cuts each burst (plus 100 us either side) out of the ring; the send task
 * writes it over USB-Serial-JTAG as a framed IQ record and/or demodulates one or
 * both carriers (demod.c) and writes a symbol record per carrier.
 *
 * This file: app_main, the boot order (NVS, USB, Wi-Fi as the PHY's owner, ring and slot memory,
 * the loopback pads, demodulator tables, PLL timer, first tune, PARLIO ring, gate and send tasks,
 * acquisition, PCM tables, I2S), the autoplay start and the console read loop. It owns no state.
 * Module map: docs/CODE.md. */
#include <stdlib.h>
#include "driver/gpio.h"
#include "driver/usb_serial_jtag.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "hal/uart_ll.h"
#include "nvs_flash.h"
#include "acq.h"
#include "demod.h"
#include "pcm.h"
#include "i2s_out.h"
#include "rx.h"

void app_main(void)
{
    /* ESP-IDF #18089: on C5 rev <= 1.0 the ROM hangs on an external reset when
     * startup has gated the UART0 clocks (USB console). Drop once the
     * IDF clk.c fix ships (after 6.0.1). */
    uart_ll_enable_bus_clock(0, true);
    uart_ll_sclk_enable(&UART0);
    esp_err_t e = nvs_flash_init();
    bool erased = e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND;
    if (erased) { /* full or from another NVS version: the stored pair and settings go */
        ESP_ERROR_CHECK(nvs_flash_erase());
        e = nvs_flash_init();
    }
    ESP_ERROR_CHECK(e);
    usb_init();
    if (erased) say("# NVS erased: stored pair and settings cleared\n");
    s_free = xQueueCreate(SLOTS, sizeof(unsigned));
    s_full = xQueueCreate(SLOTS, sizeof(unsigned));
    for (unsigned i = 0; i < SLOTS; ++i) xQueueSend(s_free, &i, 0);

    /* before Wi-Fi: its allocations would split the large region (0x40840000) the ring and the slot
     * need whole */
    unsigned big0 = heap_caps_get_largest_free_block(MALLOC_CAP_DMA);
    s_ring = heap_caps_aligned_alloc(64, RING_BYTES, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    unsigned big1 = heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL);
    s_slots = heap_caps_malloc(SLOTS * sizeof(slot_t), MALLOC_CAP_INTERNAL);
    if (!s_ring || !s_slots) {
        say("# largest before ring %u, before slot %u\n", big0, big1);
        heap_caps_print_heap_info(MALLOC_CAP_INTERNAL);
        say("# no memory: heap=%u\n", (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
        abort();
    }

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    cfg.sta_disconnected_pm =
        false; /* Wi-Fi power management would gate the PHY clocks MODEM_DIAG needs (C5VRX) */
    unsigned wifi0 = heap_caps_get_free_size(
        MALLOC_CAP_INTERNAL); /* wifi_heap= on the boot line: Wi-Fi's cost */
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_NULL));
    ESP_ERROR_CHECK(esp_wifi_start());
    unsigned wifi1 = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    ESP_ERROR_CHECK(esp_wifi_set_promiscuous(true));
    /* zero filter: the MAC buffers no frames and raises no RX interrupts (C5VRX) */
    esp_wifi_set_promiscuous_filter(&(wifi_promiscuous_filter_t){.filter_mask = 0});
    esp_log_level_set("*", ESP_LOG_NONE); /* nothing may interleave with binary records */

    gpio_config_t io = {.mode = GPIO_MODE_INPUT_OUTPUT};
    for (unsigned k = 0; k < 8; ++k) io.pin_bit_mask |= 1ULL << s_pins[k];
    ESP_ERROR_CHECK(gpio_config(&io));
    route_lane(s_lane);
    demod_init();
    pll_timer_init();
    tune(false);
    ring_start();
    /* Static stacks in DRAM: the heap hands out LP SRAM here (0x5000xxxx), where the demodulator's
     * stack accesses ran it 1.6x slower */
    /* gate uses about 700 bytes, send about 1800 (tasks: hwm, during playback) */
    static StackType_t gate_stack[2048 / sizeof(StackType_t)],
        send_stack[3072 / sizeof(StackType_t)];
    static StaticTask_t gate_tcb, send_tcb;
    xTaskCreateStatic(gate_task, "gate", sizeof(gate_stack), NULL, 10, gate_stack, &gate_tcb);
    xTaskCreateStatic(send_task, "send", sizeof(send_stack), NULL, 8, send_stack, &send_tcb);
    /* the PCM tables before acq_init: its task starts the lock at once and acq_symbols reads them
     * (pcm_head) */
    void *pm =
        heap_caps_malloc(PCM_MEM + 2 * sizeof(pcm_out_t), MALLOC_CAP_RTCRAM); /* off the hot DRAM */
    if (pm) pcm_init(pm), s_pcm = (pcm_out_t *)((uint8_t *)pm + PCM_MEM);
    acq_init();
    feed_init();
    int i2s = i2s_init(); /* after the PCM tables: both take LP SRAM */
    say("# Open-Ensemble ready: rate=%u MS/s ring=%u slot=%u heap=%u big=%u lp=%u dma=%u pcm=%u i2s=%d "
        "wifi_heap=%u/%u\n",
        RATE_MSPS, RING_BYTES, SLOT_BYTES, (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
        (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL),
        (unsigned)heap_caps_get_free_size(MALLOC_CAP_RTCRAM),
        (unsigned)heap_caps_get_free_size(MALLOC_CAP_DMA), s_pcm != NULL, i2s, wifi0, wifi1);
    /* standalone playback: with autoplay set, lock, hop and play on I2S without a host; without a
     * stored pair `auto` scans and learns (a group on one channel is never verified, so its pair is
     * never stored: such a board used to boot without hopping or I2S, silent, after a `forget`) */
    uint8_t play = 0;
    nvs_handle_t h;
    if (!nvs_open("Open-Ensemble", NVS_READONLY, &h))
        nvs_get_u8(h, "autoplay", &play), nvs_close(h);
    if (play)
        for (const char *const *c = (const char *const[]){"auto", "hop on", "mode pcm",
                                                          "records off", "start", "i2s on", NULL};
             *c; ++c)
            command(*c);

    char line[48];
    unsigned n = 0;
    for (;;) {
        char c;
        if (usb_serial_jtag_read_bytes(&c, 1, portMAX_DELAY) != 1) continue;
        if (c == '\r' || c == '\n') {
            line[n] = 0;
            if (n) command(line);
            n = 0;
        } else if (n < sizeof(line) - 1) line[n++] = c;
    }
}
