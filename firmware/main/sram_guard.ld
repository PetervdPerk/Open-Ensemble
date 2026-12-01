/* SPDX-License-Identifier: GPL-3.0-only */
/* The modem dump writer owns SRAM 0x40820000-0x40840000 while it runs: nothing may be placed there. */
ASSERT(_iram_end <= 0x40820000, "IRAM overlaps the modem SRAM bank")
ASSERT(_data_end <= 0x40820000, "data overlaps the modem SRAM bank")
ASSERT(_bss_end <= 0x40820000, "BSS overlaps the modem SRAM bank")
