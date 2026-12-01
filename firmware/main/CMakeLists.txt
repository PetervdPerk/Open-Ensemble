# SPDX-License-Identifier: GPL-3.0-only
idf_component_register(SRCS "main.c" "usb_io.c" "radio.c" "gate.c" "pipeline.c" "console.c" "demod.c" "acq_rules.c" "acq.c" "pcm.c" "i2s_out.c"
    LDFRAGMENTS "linker.lf"
    PRIV_REQUIRES esp_wifi esp_phy nvs_flash esp_event esp_timer esp_driver_parlio esp_driver_gpio esp_driver_gptimer
                  esp_driver_usb_serial_jtag esp_hal_uart esp_hal_parlio heap esp_driver_i2s)
# The modem dump writer owns SRAM 0x40820000-0x40840000 while it runs.
target_link_options(${COMPONENT_LIB} INTERFACE "-T${CMAKE_CURRENT_LIST_DIR}/sram_guard.ld")
# DC calibration at the tuned LO, and a count of DC measurements (radio.c dc_cal).
target_link_options(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=phy_chip_set_chan_ana" "-Wl,--wrap=phy_set_rx_gain_cal_dc"
    "-Wl,--wrap=ets_delay_us")   # rx_hop: the PLL settling sleeps instead of spinning
