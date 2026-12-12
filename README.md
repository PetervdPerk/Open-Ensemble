# Open-Ensemble

<p align="center"><img src="docs/img/logo-wordmark.svg" alt="Open-Ensemble: open multi-room audio receiver for the rear speakers of a Samsung soundbar" width="675"></p>

**Open multi-room audio receiver for the rear-speaker stream of Samsung soundbars.**

Open-Ensemble is a hobby project: an ESP32-C5 board that receives what a Samsung soundbar sends to its rear speakers and subwoofer, and plays one of those channels on a speaker of your choice.

## Why

My HW-Q990F is in the living room. I wanted the same sound in the kitchen, without a streaming app and without a speaker that runs half a second behind the TV.

The soundbar already sends its rear and subwoofer audio over the air as one synchronized wireless stream. However, the bar offers no way to play that stream on a speaker of my choice. Its own rear speakers and kit use it, and the TV mode pairs with a TV. The signal is already there, there was just no open receiver for it. This project changes that.

The link is called Remote Speaker Link in the 5.8 GHz SRD band, RSL-SRD, a name given here because the maker publishes none. How it works is in [docs/PROTOCOL.md](docs/PROTOCOL.md). RSL-SRD is not Wi-Fi and not Bluetooth. An ESP32-C5 radio can listen to that band through the debug path in its radio, and the same chip can decode it.

![Setup: XIAO ESP32-C5 with the PCM5102 MK2.0 board](docs/img/setup.jpg)

## How it works

<p align="center"><img src="docs/img/signal-chain.svg" alt="Signal chain: antenna, ESP32-C5 radio with the IQ debug tap, radio decoder and frame decode on the chip, then an I2S DAC or USB" width="900"></p>

The hardware used is a Seeed Studio XIAO ESP32-C5 and an I2S DAC. The ESP32-C5 radio has a debug path that gives raw radio samples, the rest is software on the chip. It finds the soundbar, it follows its channel hops, decodes the audio and sends it to the DAC. No Wi-Fi network, no app, nothing to pair. The receiver only listens: the firmware starts the radio with no Wi-Fi mode, disables the MAC transmit queues and holds the transmitter off (the firmware calls no transmit routine), and the soundbar and its speakers need no change.

## Quick start

1. **Parts**: a Seeed Studio XIAO ESP32-C5, a PCM5102A DAC board or a MAX98357A amplifier board, five wires, a USB-C cable, an amplifier for the DAC board or passive speakers for the amplifier board ([What you need](#what-you-need)).
2. **Wire** D8, D9, D10 (GPIO 8, 9, 10), GND and 5V to the output board's BCK, LRCK, DATA, GND and VCC ([wiring table](#what-you-need)).
3. **Build and flash** with ESP-IDF 6.0.1 ([Build and flash](#build-and-flash)):
   ```
   cd firmware && idf.py set-target esp32c5 && idf.py build
   ```
   then, with BOOT held while plugging in, `python -m esptool --chip esp32c5 -p <port> --before no-reset --after no-reset write-flash @flash_args` in `firmware/build`, and replug.
4. **Set up once**: `pip install textual pyserial numpy`, run `./tools/open_ensemble_tool.py`, play something on the TV, pick the feed (`centre` by default), press `f` (find the soundbar), then `s` (store) and `a` (autoplay).
5. **Working** means `Link: GOOD` in the tool's Bar panel. The board shows no status light (the XIAO's user LED only flickers with the radio data); with autoplay on it locks and plays by itself at every power-up.

## Use case 1: An extra speaker in the kitchen/living room

Put a receiver and a speaker in the kitchen. It plays what the TV plays, in sync, at the soundbar's volume.

By default the board plays the **centre channel** (`centre`): dialogue and most of the mix, full range, mono. No speaker of the Q990F set plays this stream; the centre driver sits in the soundbar itself, and the soundbar sends the channel over the air with the others. That makes it a good fit for a single extra speaker.

5.8 GHz does not go through many walls. An open kitchen or the far end of the living room works; a room two walls away probably does not.

## Use case 2: Height and side channels using extra speakers

Each rear speaker of the Q990F has three drivers: front, side-firing and up-firing. The side-firing driver bounces sound off the wall, the up-firing driver off the ceiling. The soundbar sends every one of those drivers its own channel, and a receiver can pick any of them:

- **Left rear** or **right rear** (`left-front`, `right-front`): the front driver's channel.
- **Rear side-firing** (`left-side`, `right-side`): the channel meant to bounce off the side wall.
- **Rear up-firing** (`left-top`, `right-top`): the channel meant to bounce off the ceiling.
- **Subwoofer** (`sub`): the bass the soundbar sends to its wireless sub.

The names in code are the firmware's feed names; the setup tool shows them as "Left front", "Left top (ceiling)" and so on. Front here means the rear speaker's front-firing driver, not the front of the room.

The interesting ones are the last three. A speaker in the ceiling can work better than a bounce off it, and that is normally the expensive part of a surround setup with height speakers: a receiver with enough channels, speaker wire through the house. Here it is one receiver board, a DAC and a small amplifier per speaker, and the soundbar's own processing does the rest. Put a receiver on the up-firing channel and connect a ceiling speaker; put one on the side-firing channel and connect a speaker on the side wall. The same goes for a second subwoofer.

One receiver plays one channel. For more speakers, use more receivers, each set to its own channel. The soundbar keeps driving its own rear speakers and sub at the same time, so you are adding to the setup, not replacing it.

## What you need

- A Seeed Studio XIAO ESP32-C5 with an antenna on its U.FL connector; see the next section. It is the tested and recommended board.
- An I2S output board: a PCM5102A DAC board, which is cheap and works well, or a MAX98357A amplifier board, which drives passive speakers of 4 ohm or more instead of an amplifier. Any I2S DAC with BCK, LRCK and DIN works if you want something better.
- Five wires and a USB-C cable.
- For the DAC board, an amplifier, or a passive speaker on a small amplifier board.
- A Samsung soundbar from the table below.

Soundbars:

| Model | Status | Note |
|---|---|---|
| HW-Q990F | Confirmed | The set everything here was measured on |
| HW-Q930F | Confirmed | Same header constants, codes and audio format; all four streams of its group received, decodes unchanged |
| HW-Q990D, HW-Q930D | Same rear speaker family, untested | 2024, bundled wireless rear speakers |
| HW-Q990C | Same rear speaker family, untested | 2023, bundled wireless rear speakers |
| HW-Q990B, HW-Q930B | Same rear speaker family, untested | 2022, bundled wireless rear speakers |
| HW-Q990H, HW-Q930H | Same rear speaker family, untested | 2026, bundled wireless rear speakers |
| HW-Q900F, HW-Q800F, HW-QS700F, HW-Q800D, earlier Q800 and Q900 models | Optional rear kit, untested, may use another link | Take the optional SWA-9500S wireless rear kit |

The link was measured on the F series only. The receiver does not care about the model: it stores the channel pair it finds, so any soundbar that sends the same link works the same way. If yours is not in the table as confirmed, a report helps: open an issue with the model and the setup tool's Header row, or a short recording made as described in [CONTRIBUTING.md](CONTRIBUTING.md), "Reporting a reception or audio bug".

Wiring:

| XIAO ESP32-C5 | DAC or amplifier board |
|---|---|
| D8 (GPIO 8) | BCK (BCLK) |
| D9 (GPIO 9) | LRCK (LRC) |
| D10 (GPIO 10) | DATA (DIN) |
| GND | GND |
| 5V | VCC (Vin) |

The jumper and pad settings and the amplifier gain are in [docs/HARDWARE.md](docs/HARDWARE.md).

Leave D0, D1 and D2 (GPIO 1, 0 and 25) and the JTAG pads GPIO 2 to 5 unconnected; the firmware uses them inside the chip.

## Board and antenna

The tested board is the Seeed Studio XIAO ESP32-C5. It has a U.FL connector and no PCB antenna, so it always takes an external antenna, and that antenna can be chosen for the location. A board built on a WROOM-1U module, with a U.FL connector, works the same way.

A good start is a dual-band 2.4/5 GHz dipole of 2 to 3 dBi on a short U.FL pigtail, the kind sold for routers and ESP32 kits, a few euros. Mount it upright and away from metal. The XIAO's bundled flexible antenna is reported to work at 5 GHz at short range; over a longer distance it is untested.

Antennas on an ESP32-C5 at 5.7 GHz have not been measured here, and feedback on better antennas is welcome: open an issue with the board, the antenna, the distance to the soundbar and the miss rate `open_ensemble_tool.py` shows. That is how this section gets better.

## Build and flash

Install [ESP-IDF 6.0.1](https://docs.espressif.com/projects/esp-idf/en/v6.0.1/esp32c5/get-started/index.html) and load its environment (`. ./export.sh` in the ESP-IDF directory), then:

```
cd firmware
idf.py set-target esp32c5
idf.py build
```

Hold BOOT while plugging the board in (download mode), then flash with no reset before or after, and replug to start it:

```
cd build
python -m esptool --chip esp32c5 -p <port> --before no-reset --after no-reset write-flash @flash_args
```

The port names per system, the XIAO's buttons, putting a running board into download mode from the console, and recovery are in [docs/HARDWARE.md](docs/HARDWARE.md), "Flash and recover".

## Set up

After flashing, the board stays silent until you run the setup tool once: press `f` (find the soundbar), `s` (store), `a` (autoplay). From then on it locks to the soundbar and plays by itself at every power-up. Plug the board into a PC and run `./tools/open_ensemble_tool.py`. It is a small terminal screen and needs Python with textual and pyserial (`pip install textual pyserial numpy`). Play something on the TV, then:

1. Pick the channel in the Feed list (arrow keys, Enter). Centre is the default.
2. Press `f` to find the soundbar. The Bar panel shows `Link: GOOD` when the signal is clean.
3. Press `s` to store, and `a` to turn on autoplay.

<p align="center"><img src="docs/img/tool-80x24.svg" alt="The setup tool in an 80x24 terminal" width="760"></p>
<p align="center"><em>The setup tool following the soundbar, with the link verdict and playback on the PC.</em></p>

The choice is kept on the board. After that it plays by itself from any USB power supply.

The screen shows the stored soundbar; Forget bar (`c`) forgets it and the board searches again. Press `p` to hear it on the PC before wiring a DAC.

Tool options, and `open_ensemble_play.py` for playing on the PC without the screen, are in [tools/README.md](tools/README.md); the board's console commands are in [docs/CODE.md](docs/CODE.md).

## Good to know

- **Delay** is 8.8-9.9 ms from the air to the DAC (low-latency mode, the default), 17.8-18.9 ms in the full-layer mode (`hq on`, `h` in the setup tool). How fast Samsung's own speakers are is not measured yet. For a kitchen speaker it is not noticeable.
- **Volume.** The board has a software volume. `i2s gain <dB>` on the console, -40 to +12 dB, or `+` and `-` in the setup tool; `store` keeps it. Handy for a quiet DAC or a loud amplifier. The soundbar's own volume still applies on top, the board plays at whatever level the soundbar sends.
- **What to connect.** Ideally just an amplifier. The DAC gives a clean analog line signal and the chain stays short. An active speaker or soundbar with its own digital processing converts the signal again and adds its own delay.
- **The soundbar hops between two radio channels.** The board follows.
- **One receiver, one channel.** The soundbar sends two signals side by side on each radio channel and the chip decodes one of them at a time. The soundbar sometimes moves a channel from one to the other; the board follows the one it plays.
- **Left or right.** Both rears look the same on air, but every frame names its group in its header, and the board reads the side from that a few seconds after it locks, with or without sound playing.
- **Wi-Fi** on the same 5 GHz channels can cause short dropouts. If that happens, move the router off channels 149 to 173 (channel numbering of IEEE Std 802.11-2020).
- **Dropouts.** [docs/DIAGNOSIS.md](docs/DIAGNOSIS.md) walks through telling a reception problem from a software one with the PC tools.
- **Sound quality.** The soundbar sends 16-bit audio in layers, its loudest blocks up to 9 dB over 16-bit full scale; the board's output keeps 12 dB of headroom, so they play unclipped. By default the board plays 12 bits at about 10 ms: the 8-bit base plus layers 0 and 1 from the same burst (about 0.55 ms of CPU a burst), exact in quiet passages (below -24 dBFS) and 60-65 dB below the music in loud ones. The full-layer mode (`hq on|off`, off at boot unless stored with `store`) plays the full 16 bits at about 19 ms on the board's DAC; the difference sits 60-70 dB under the music. It does not change what the PC receives: the PCM records never carry layers 2 and 3. The sample rate is 42.48 kHz, the soundbar's own. Details: [docs/PROTOCOL.md](docs/PROTOCOL.md) (the audio coding), [docs/CODE.md](docs/CODE.md) "Refinement layers".
- **Status.** Tested on air with a HW-Q990F; a HW-Q930F recording decodes unchanged. The DAC output is checked by its clock and by bit-exact decoding; a long listen through a DAC and speaker is next.

## Scope

Open-Ensemble is a receiver only: the firmware calls no transmit routine and holds the transmitter off. It does not pair with the soundbar, does not answer it and does not change the set. Features that would send on RSL-SRD are out of scope; see [CONTRIBUTING.md](CONTRIBUTING.md). The receiver is for your own soundbar: it plays what your soundbar already sends to its rear speakers.

## Troubleshooting

| Symptom | Likely cause | Do this |
|---|---|---|
| No sound ever, also after a power cycle | autoplay was never set | Run `./tools/open_ensemble_tool.py` once: `f`, `s`, `a` |
| The board is not on USB, or stays in download mode | a terminal or flash tool toggled DTR or RTS, or the console's `download` | Replug the USB cable ([docs/HARDWARE.md](docs/HARDWARE.md), "Flash and recover") |
| The tool shows `SEARCHING`, then `BAD` after 30 s | the soundbar is paused or silent, or too far away | Play something on the TV; move the board closer; check `Link:` again |
| Wrong side, or silence right after a feed change | the side check is still running (a few seconds after the lock) | Wait for the side in the Bar panel; `chan` on the console prints it (`side=`, `by=`) |
| Short gaps or choppy audio | reception, Wi-Fi on channels 149 to 173, or a software loss | Move the router off those channels; [docs/DIAGNOSIS.md](docs/DIAGNOSIS.md) tells the causes apart |
| `Link: GOOD` but the DAC is silent | the board's DAC output is off, or a wiring fault | Press `i` in the tool (or `i2s on` on the console); check the wiring against the pin order in docs/HARDWARE.md, VIN on 5V, and on a bare PCM5102A board SCK to GND and the solder pads; `i2s count` twice checks the clock ([docs/HARDWARE.md](docs/HARDWARE.md), "Clock check without a DAC") |
| A short silence, then the Bar panel shows other channels | the soundbar moved its channels (re-plan) | Nothing: the board finds the new channels by itself; if it stays `SEARCHING`, press `f` |

The console commands are in [docs/CODE.md](docs/CODE.md), section 7.

## Host tests

`python3 -m pytest -n auto tests` (needs pytest, pytest-xdist, numpy, a C compiler and ESP-IDF for its copy of Unity); expected result `23 passed`. The fixtures: one short recording of header-only bursts during silence; everything else is synthetic ([tests/testdata/README.md](tests/testdata/README.md)).

## More

- [docs/PROTOCOL.md](docs/PROTOCOL.md): how RSL-SRD works, in principle
- [docs/CODE.md](docs/CODE.md): firmware internals and console commands
- [docs/HARDWARE.md](docs/HARDWARE.md): wiring for the XIAO ESP32-C5 with the PCM5102 MK2.0 DAC board or the Adafruit 6513 amplifier board
- [docs/DIAGNOSIS.md](docs/DIAGNOSIS.md): analysing a dropout or audio fault yourself
- [tools/README.md](tools/README.md): the PC tools, and how to log and record
- [CONTRIBUTING.md](CONTRIBUTING.md): how the project works, building, testing, what it accepts

## Thanks

- [C5VRX](https://github.com/Twotoz/C5VRX) by Twotoz and contributors: the way to get a continuous stream of raw radio samples out of the ESP32-C5 comes from this project. Copyright (C) Twotoz and the C5VRX contributors, GPL-3.0-only, ported and modified for this project.
- [ESPARGOS esp-sdr](https://github.com/ESPARGOS/esp-sdr): the receiver calibration follows their work, and they showed that the ESP32-C5 debug path carries usable radio samples. The receive DC calibration is translated from esp-sdr's rx_recalibration.c, Copyright (C) the ESP-SDR contributors (ESPARGOS), GPL-3.0-or-later, used under GPL-3.0-only.
- [ESP-IDF](https://github.com/espressif/esp-idf) by Espressif: the firmware is built on it and links its binary PHY and Wi-Fi libraries, which Espressif distributes under Apache-2.0.

## License

GPL-3.0-only, see [LICENSE](LICENSE).

Samsung and the product names are trademarks of Samsung Electronics, used only to identify the products concerned; ESP32 is a trademark of Espressif Systems. Open-Ensemble is an independent project: it is not affiliated with, endorsed by or connected to Samsung or any other soundbar maker, and nothing here is a Samsung product or service.
