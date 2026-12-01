# Hardware

One receiver needs a Seeed Studio XIAO ESP32-C5, an output board (the geediy PCM5102 MK2.0 DAC board or the Adafruit 6513 MAX98357A amplifier board, the two shown below), five wires and a USB-C cable. A DAC board needs an amplifier or active speaker with a line input; an amplifier board needs passive speakers.

Power: USB-C into the ESP32-C5 board; a plain USB supply is enough once the board is set up for standalone playback. Both output boards shown run from the XIAO's 5V pin, which is simply the USB bus voltage (a bare PCM5102A board also runs from 3V3). The PCM5102 MK2.0 needs 5V: fed from 3V3, its regulators sit below the DAC's minimum supply and the board stays silent.

Output: on a PCM5102A board the DAC's line out, about 2 V rms; on a MAX98357A board a speaker output. By default the right channel is a copy of the left. `i2s src stereo` puts the group's L1 stream on the right channel instead (on the left group the `sub` feed: the LFE plus the bass of every channel), and `i2s src mix` plays the sum of both on both channels. The output level is adjustable in software with `i2s gain <dB>` (-40 to +12 dB, stored with `store`), for a quiet DAC or a loud amplifier. The DAC's filter or the amplifier adds a fraction of a millisecond; the playout timing is the firmware's and is the same with either output board.

The I2S output is 16-bit stereo Philips I2S at 42480 Hz (the rate of RSL-SRD, no resampling), bit clock 32 fs = 1.36 MHz, no master clock. The PCM5102A and the MAX98357A both derive their clocks from BCK.

## Seeed Studio XIAO ESP32-C5 (tested)

The tested and recommended board. The output board goes on the row of pins opposite D0 to D6. Counted from the USB connector:

| Position | Board pin | GPIO |
|---|---|---|
| 1 | 5V (USB bus voltage) | |
| 2 | GND | |
| 3 | 3V3 | |
| 4 | D10 | 10 |
| 5 | D9 | 9 |
| 6 | D8 | 8 |
| 7 | D7 | 12 |

So the audio data pin D10 sits next to 3V3, and the bit clock pin D8 sits next to D7. Counting from the wrong end swaps data and bit clock, and the output stays silent.

<p align="center"><img src="img/wiring.svg" alt="Wiring: XIAO ESP32-C5 to the PCM5102 MK2.0 DAC board and to the Adafruit 6513 amplifier board" width="900"></p>

### geediy PCM5102 MK2.0 DAC board

The six-pin header is VCC, GND, GND, LRCK, DATA, BCK; either GND works. Set the FMT jumper to I2S and the FLT pad to N. There is no SCK and no XSMT to handle: the board does both. Feed VCC from 5V; 3V3 is not enough because of the board's regulators. The line out is on the RCA and 3.5 mm jacks, about 2 V rms, into an amplifier or active speaker.

| XIAO ESP32-C5 | DAC board |
|---|---|
| D8 (GPIO 8) | BCK |
| D9 (GPIO 9) | LRCK |
| D10 (GPIO 10) | DATA |
| GND | GND |
| 5V | VCC |

### Adafruit 6513 stereo MAX98357A amplifier board

Two MAX98357A chips, screw terminals LEFT and RIGHT, pins Vin, GND, BCLK, LRC, DIN and GAIN. There is no master clock: the chips take their clocks from BCLK, and the firmware's 42480 Hz, 16-bit, 32 fs stream needs no setting.

| XIAO ESP32-C5 | Amplifier board |
|---|---|
| D8 (GPIO 8) | BCLK |
| D9 (GPIO 9) | LRC |
| D10 (GPIO 10) | DIN |
| GND | GND |
| 5V | Vin |
| | GAIN: open |

**Speakers.** 4 ohm or more; about 3 W into 4 ohm and 1.8 W into 8 ohm at 5 V. Speaker output only, no headphone or line output.

**Gain.** GAIN open: 9 dB (default); to GND: 12 dB; 100 kohm to GND: 15 dB. Power-cycle the board after a change.

**Current.** Both channels at full output draw up to about 1 A from the USB port, through the 5V pin. Use a PC port or a proper USB supply, not a bus-powered hub.

Both chips share BCLK, LRC and DIN on the board, so the same three wires feed both. With the default output both terminals play the same stream; `i2s src stereo` puts the group's L1 stream on RIGHT.

Other PCM5102A boards: bare boards with solder pads take FMT low, FLT low, DEMP low, XSMT high and SCK tied to GND, and run from 3V3 or 5V.

**Antenna.** The XIAO has a U.FL (MHF1) connector only. Fit a dual-band 2.4/5 GHz antenna of 2 to 3 dBi through a short U.FL pigtail, mounted upright and away from metal (MHF4 pigtails do not fit). Antennas have not been measured here; feedback on better ones is welcome ([README](../README.md#board-and-antenna), "Board and antenna").

**Pins to leave unconnected.** D0 (GPIO 1), D1 (GPIO 0) and D2 (GPIO 25) are internal loopback pads for the IQ tap, as are the JTAG pads GPIO 2-5 on the back of the board: the firmware routes the radio's sample bits out to these pads and reads them back. Leave them free, with no pull-ups, jumpers or wires: the chip drives these pads, so anything connected loads the sample bits and can break the capture, and a short to ground or supply stresses the pin. The yellow user LED on GPIO 27 sits on another loopback pad and flickers with the IQ data; that is harmless.

## Flash and recover

Build the firmware as in the README (`idf.py build` in `firmware/`, ESP-IDF 6.0.1), then:

1. **Put the board in download mode.** Hold BOOT while plugging in the USB cable (on the XIAO: hold BOOT and press RESET, or replug with BOOT held). A board that runs this firmware can do it itself: the console command `download`, or `d` `d` in the setup tool, restarts it into download mode.
2. **Flash** from `firmware/build`, with no reset before or after:

   ```
   cd firmware/build
   python -m esptool --chip esp32c5 -p <port> --before no-reset --after no-reset write-flash @flash_args
   ```

   The port is `/dev/ttyACM0` (or a `/dev/serial/by-id/` name) on Linux, `COM<n>` on Windows, `/dev/cu.usbmodem...` on macOS. Run it in the ESP-IDF environment (`. ./export.sh` in the ESP-IDF directory) so `python` finds esptool.
3. **Start the new firmware**: replug the USB cable.

**Recovery.** A board that no longer answers on USB, or stays in download mode, comes back with a replug. A terminal program or flash tool that toggles DTR or RTS on the port can leave the chip hung until that replug.

## Talking to the board

The board's console is one text command per line on its USB serial port; replies start with `#` (all commands: [CODE.md](CODE.md), section 7). Open the port without toggling DTR or RTS: on the ESP32-C5 USB port a line toggle resets the chip, and a terminal program that pulses these lines on open (`idf.py monitor` among them) does that. The PC tools leave both lines alone: `--cmd` on `open_ensemble_play.py` sends any command, and `open_ensemble_tool.py --log FILE` records every board line ([tools/README.md](../tools/README.md)).

A board boots with `mode iq` and records on, so `i2s on` alone plays nothing. To start playback by hand, send the commands autoplay sends at boot: `auto`, `hop on`, `mode pcm`, `records off`, `start`, `i2s on`.

## Clock check without a DAC

The I2S clock can be checked before any DAC is wired. On the console:

1. `i2s on` (no audio needed).
2. `i2s count`, note `n` and `us`.
3. About 10 s later, `i2s count` again.

The rate is (n2 - n1) / (us2 - us1) x 10^6 and should be 42480 Hz within a few ppm (the divider lands within 6 ppm; set `i2s trim 0` first to take the automatic trim out). With a logic analyzer, GPIO 9 shows the 42.48 kHz word clock and GPIO 8 the 1.36 MHz bit clock.
