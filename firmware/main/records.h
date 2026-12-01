// SPDX-License-Identifier: GPL-3.0-only
/* Record headers written to USB, each followed by its payload (docs/CODE.md, Record formats).
 * Little endian, packed. Written by gate.c (dropped bursts) and pipeline.c; read by the tools on
 * the host. */
#pragma once
#include <stdint.h>

#define MAGIC 0x5852514Fu     /* "OQRX" little endian */
#define SYM_MAGIC 0x5953514Fu /* "OQSY" */
#define PCM_MAGIC 0x4350514Fu /* "OQPC" */

typedef struct __attribute__((packed)) {
    uint32_t magic, seq;
    uint64_t t_us; /* first sample, us: esp_timer at stream start + sample count / rate */
    uint32_t len;  /* payload bytes = complex samples */
    uint32_t crc;  /* CRC-32 (esp_rom_crc32_le) of the payload */
    uint16_t freq_mhz;
    uint8_t rate_msps, lane, gain,
        flags; /* flags: 1 = dropped (header only), 2 = cut at SLOT_BYTES, 4 = early cut
                    (PCM modes: ends TAIL samples after PCM_CUT, the audio set plus the
                    layer segments 8-11; slots only) */
} rec_hdr_t;

typedef struct __attribute__((packed)) {
    uint32_t magic, seq;
    uint64_t t_us;    /* first symbol sample (the reference of symbol 0's differential phase) */
    uint16_t n;       /* symbols; payload ceil(n / 4) bytes, 4 per byte, first in the top bits */
    uint8_t carrier;  /* 0 lower (centre - 1 MHz), 1 upper */
    uint8_t q;        /* rms differential phase error, 0.25 degree (255: burst too short) */
    int16_t cfo_10hz; /* carrier offset against the NCO (cen +- 1 MHz), 10 Hz units */
    uint16_t freq_mhz;
    uint32_t crc; /* CRC-32 of the payload */
} sym_hdr_t;

typedef struct __attribute__((packed)) {
    uint32_t magic, seq;
    uint64_t t_us;         /* first symbol sample, as in the symbol record */
    uint16_t n;            /* symbols */
    uint8_t nseg, present; /* segments; bit 0 output 0 (pcm_stream, L0 by default), bit 1 L1 */
    uint32_t seg;          /* 2 bits per segment from bit 0: 0 failed, 1 passed, 2 BCH-corrected */
    uint8_t hdr[9];        /* burst header, 72 plain bits */
    uint8_t q;             /* as in the symbol record */
    uint16_t freq_mhz;
    uint32_t crc; /* CRC-32 of the payload: int16 output 0[192], L1[192] */
} pcm_hdr_t;
