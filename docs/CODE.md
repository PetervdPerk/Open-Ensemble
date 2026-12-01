# Firmware internals

How the Open-Ensemble firmware (`firmware/`, built as `Open-Ensemble.bin`) turns the ESP32-C5's radio into a continuous burst receiver for RSL-SRD ([PROTOCOL.md](PROTOCOL.md)), decodes the audio on the chip and plays it on I2S. For wiring see [HARDWARE.md](HARDWARE.md).

## Developing

- **Build.** `idf.py build` in `firmware/` with ESP-IDF 6.0.1 (README, "Build and flash").
- **Flash.** Download mode, then esptool with `--before no-reset --after no-reset` from the build directory, then a replug ([HARDWARE.md](HARDWARE.md), "Flash and recover").
- **Console.** One command per line on the USB serial port (section 7). Open the port without toggling DTR or RTS: on the ESP32-C5 USB port a line toggle resets the chip, and `idf.py monitor` resets it when it opens the port. The PC tools leave both lines alone (`open_port` in `tools/open_ensemble_serial.py`); `--cmd` on `open_ensemble_play.py` sends any command, and `open_ensemble_tool.py --log FILE` records every board line.
- **A new console command.** `command()` in `console.c` hands each line to `acq_command` (`acq.c`) and `i2s_command` (`i2s_out.c`) first, then to its own chain; add the command to the parser whose module owns its state, and a row to section 7.
- **A new test.** [tests/README.md](../tests/README.md), "Adding a test"; the suite is section 9.
- **A panic.** Keep the ELF of the flashed build: `idf.py monitor` decodes the backtrace against `build/Open-Ensemble.elf`; for a log captured elsewhere, `riscv32-esp-elf-addr2line -pfiaC -e build/Open-Ensemble.elf <addresses>` names each `MEPC`, `RA` or assert address. Crash output carries addresses only (section 5).

## 1. Module map

All sources are in `firmware/main/`.

| File | Owns | Called by |
|---|---|---|
| `main.c` | `app_main`: boot order, the UART0 clock workaround for ESP-IDF issue 18089 on rev 1.0 chips, NVS init, USB, slot queues, ring and slot allocation, Wi-Fi init in null mode (only to bring the radio up), task creation, `acq_init`, PCM tables, `i2s_init`, the boot line, autoplay, the console read loop | ESP-IDF startup |
| `usb_io.c` | USB-Serial-JTAG driver and bounded non-blocking writes (`usb_write`, `rec_write`, `say`, one 848-byte line buffer `SAY_MAX`); the send task never waits for USB: with a slow reader its lines and records are skipped and counted (`recskip`, `sayskip`), the audio is kept | every module |
| `radio.c` | undocumented PHY access, receive only (section 6): tune, analog low-pass, gain table and lanes, DC calibration per tune, the fast hop with its PLL sleep timer, the capture path on MODEM_DIAG | `main.c`, `gate.c`, `acq.c`, `pipeline.c`, `console.c` |
| `gate.c` | PARLIO RX ring, the energy gate (rules in `gate_rules.h`), burst cuts into the slot and the live slot, per-burst AGC with lane changes, the dropped-burst log, the `phase` probe; `gate_task` | its own task |
| `gate_rules.h` | the gate's per-block rules as pure inline functions on `gate_t` (tap power, DC, noise floor, open/hold/cut/close, AGC rms, lane rescale, `gate_run`) and the gate constants; host-testable, inline so the IRAM gate makes no calls | `gate.c`, host tests |
| `pipeline.c` | `send_task`: demodulation dispatch and carrier follow, the header check, `acq_symbols`, the layer reach, segment decode, the whole-burst rule, `i2s_push`, records, the padding-copy step after a lost frame, the per-burst and per-second status lines | its own task |
| `console.c` | `command()` and the settings it owns (`mode`, `car`, `cen`, `start`/`stop`, `records`, `trace`, `thr`, `feed`), `tasks`, `prof slow`, `autoplay`, the `stats` line | console loop, autoplay |
| `rx.h` | receiver configuration (`RING_BYTES`, `SLOTS`, AGC constants), `slot_t`, the shared state and entry points of each module | firmware modules |
| `records.h` | record header structs and magics (section 8) | `gate.c`, `pipeline.c` |
| `acq.h` | interface between receiver and acquisition: the radio calls, the masks of the constant header bits `s_mask`, the acquisition constants and prototypes | modules, host tests |
| `acq_rules.c` | pure rules, host-testable: sync search and header-constant match, AGC step and lane rules, gain search, side and beacon rules, pair health, alias and repair rules, slot grid, the carrier follow rule `cf_step` | `acq.c`, `gate.c`, `pipeline.c`, host tests |
| `acq.c` | acquisition task: gain search, scan, partner sweep, alias check, side check, hop timer, slot grid, NVS store and load, lock loop, `acq_command` | `console.c`, `pipeline.c`, `gate.c`, `main.c` |
| `demod.c`, `demod.h` | pi/4-DQPSK demodulator: matched filter, open-loop symbol timing, detection; whole (`demod_carrier`) or in pieces while the burst arrives (`demod_begin`, `demod_feed`); the other carrier's head on the first one's timing (`demod_head`); single runs (`demod_span`) | `pipeline.c` |
| `pcm.c`, `pcm.h` | audio frame decode: layer reach (`pcm_reach`), descramble, segment checks, BCH, block floating point, refinement layers, padding copy, whole-burst rule (`pcm_whole`), the header code check (`hdr_check`), the feed table `feed_map` | `pipeline.c`, `console.c` |
| `i2s_out.c`, `i2s_out.h` | playout ring, concealment, restore from the padding copy, latency anchor, clock trim, I2S driver, the `i2s` commands | `pipeline.c`, `gate.c`, `console.c`, `acq.c`, `main.c` |
| `CMakeLists.txt` | sources, `linker.lf`, `sram_guard.ld` and the three linker wraps (section 6) | build |
| `linker.lf` | IRAM placement of the gate and the demodulator's hot functions and `clk_write` | linker |
| `sram_guard.ld` | asserts that IRAM, data and BSS end below 0x40820000 | linker |
| `sdkconfig.defaults` (in `firmware/`) | `CONFIG_ESP_PHY_ENABLE_CERT_TEST=y` (gives `phy_set_chanfreq` and `force_rx_gain`, used receive-only), options that return IRAM to the heap | build |

Settings kept over a reboot live in the NVS namespace `Open-Ensemble`: `acq` (header constants, pair, centres, carrier offset, auto flag, gain per channel, each side's last pair), `agc_t`, `chan` and `hq`, written by `acq.c`; `autoplay` and `feed`, written by `console.c`. With no `feed` and no `chan` stored the board plays the default feed `centre`; with only a `chan` stored it plays that group's L0 (L1 for `bass`).

## 2. Data flow

```mermaid
flowchart TB
  RADIO["radio<br/>undocumented PHY: tune, DC calibration, gain lanes, hop"]
  subgraph ROW[" "]
    direction LR
    subgraph CAP["Capture (gate task, priority 10)"]
      direction LR
      BUS["MODEM_DIAG bus<br/>ADC samples, about 80 MS/s"] --> MTX["GPIO matrix<br/>loopback pads 1, 0, 25, 2, 27, 5, 3, 4"]
      MTX --> PIO["PARLIO RX<br/>8 MS/s, 8 bits"] --> RING["GDMA ring<br/>64 KiB, 8.2 ms"] --> GATE["gate<br/>1 ms tick"] --> SLOT["slot<br/>one cut burst"]
    end
    subgraph CTL["Control (acq task, priority 9)"]
      direction TB
      LOCK["lock<br/>find the bar and its partner,<br/>keep the lock, store the pair"]
      LOCK --> HOP["hop timer<br/>switch 750 us before each burst,<br/>slot grid for the gate"]
    end
  end
  subgraph DEC["Decode and play (send task, priority 8)"]
    direction LR
    SEND["send task"] --> DEM["demod<br/>main pass"] --> HEAD["demod_head<br/>other carrier's head"] --> HC["hdr_check<br/>header code"] --> PCM["pcm<br/>reach, decode"] --> I2R["i2s_out ring"] --> CB["I2S DMA callback"] --> PINS["I2S pins<br/>GPIO 8, 9, 10"]
    PCM -. "records (test path)" .-> USB["usb_io<br/>USB serial to a PC"]
  end
  RADIO --> BUS
  RADIO -. "tune, hop, gain" .- LOCK
  SLOT --> SEND
  LOCK <-. "burst events" .-> SEND
  style ROW fill:none,stroke:none
```

### Acquisition

Code: `acq_task` in `acq.c` (`scan`, `gain_search`, `lock_loop`), fed by `acq_symbols` from `send_task`.

A gain search and a channel scan find a burst whose header carries the stored header constants, the receiver's copy of the bar's constant header bits. `acq_match` matches the constant header bits except the fields that change with announcements (`s_mask`, `acq_rules.c`). The header constants are learned per carrier (lower and upper half) on a fresh board or after `forget`, and an accepted burst must carry the half of the carrier it was demodulated on. The sync word is searched at each whole sync byte first, then once more allowing one wrong symbol (`sync1`).

The second channel of the pair is found one frame away by the frame period and a sweep of the grid; a sweep that decodes nothing runs once more 12 gain indices higher, since the two channels of a pair can sit 18 indices apart. A partner seen with audio is taken at once; one seen with header-only bursts is hopped for 1 s first (`# PROBE`) and taken with at least half the lock channel's rate. Of two channels 8 MHz apart the one under the phase-error suspect level (12 deg) is the true channel and the other its 8 MS/s image.

### Lock loop, repair and side

Code: `lock_loop`, `hop_cb`, `partner`, `dealias`, `hside`, `gvote` in `acq.c`; votes in `acq_vote`.

The lock loop watches hit rate and phase error per channel, repairs a starving channel (`# REPAIR`, at most 2 a minute) and declares a loss after 1.5 s without a burst while hopping (`FADE_MS`; 226 ms on one channel). The hop timer moves the LO 750 us before each expected burst (1350 us on a pair more than 16 MHz apart) and hands the gate the slot grid.

The side check (`# SIDE`, once per group while `chan` is `left`, `right` or `bass`) reads the side from the lower carrier's group bits (`acq_hdr_side`); four votes in a row decide. A verified header (below) gives its corrected bits. Without a decision on the lock channel the other group is measured and its bits name ours; `chan learn` is the fallback when no group bits can be read. A check that names the other side switches group once. Until the check passes, a board with a side set plays silence (`acq_mute`); after 3 undecided checks it plays the group it has.

A long run of the group-bit value that neither main group shows in every cycle marks the bar's third group, which carries no speaker feed (`THIRD_N` votes, `# THIRD`). Such a channel is rejected as lock channel or partner and skipped for 10 minutes (`THIRD_S`).

### Samples, lanes and AGC

Code: `agc_move`, `agc_step` in `acq_rules.c`; `agc_burst` in `gate.c`.

Each sample is one byte: low nibble Q, high nibble I, 4-bit two's complement. The lane selects which ADC bits reach the pads: coarse (default), fine or ultrafine; the fine lanes fold large signals back toward zero instead of clipping. The software AGC reads each on-grid burst's rms (over 300 us) against `agc target` (54, band +-8) and steps 2 to 6 indices, the larger of the dB error and a quarter of the clipped excess. It enters a fine lane at the top index under a coarse reading of 26 (fine target 26), leaves it above the fine band, and on a fold (a failed fine-lane decode above 34, or a jump of 4 dB) returns to the coarse lane for 33 bursts (`agc_fold`). A hop channel without a usable burst for 3 slots is raised 6 indices a hop (`agc_ramp`). The gate's four power taps sit at samples 0, 9, 18 and 27 of each 32-sample block, spread over the symbol, so a steady level reads steady.

### Gate, capture slot and live slot

Code: `gate_task` in `gate.c`, on `gate_run` in `gate_rules.h`.

The gate measures 32-sample block power against a noise floor and DC tracked per hop channel, opens one block `thr` dB over the floor, and closes after 4 blocks under `thr` - 3 dB. The record window is 100 us either side of the burst, at most 2.5 ms. There is one slot (`SLOTS 1`). In the PCM modes the slot is handed over while the burst arrives (the live slot): the gate copies what arrived every 1 ms tick and wakes the send task, which demodulates the chunks in. The early cut (`PCM_CUT`) ends the slot after the header, the 8 audio segments and segments 8-11 (refinement layers 0 and 1); a burst after a lost frame, or one whose layers 2 and 3 the full-layer mode wants, is cut whole. Bursts off the slot grid are not cut (`offgrid`).

### Carriers per feed

`car` selects the carriers: lower (`car 1`), upper (`car 2`), both (`car 3`), or the one that held the played stream last, the other only when the stream is missing (`car 4`, `cf_step`). The centre, sub and U feeds use `car 4`, since the bar moves L1, U0 and U1 between the carriers.

### Demodulation

Code: `demod.c`, called from `demod_slot` and `send_task`.

A 16-tap root raised cosine matched filter (roll-off 0.5) with the carrier mix folded into the taps, evaluated only at the symbol instants (`fir8`). Symbol timing is open loop from the 1.5 MHz line of |y|^2 over the first 256 samples. The first 240 symbols use angle detection for the structure check, carrier offset and phase error; the body uses decision-feedback differential detection (beta 0.75), with one carrier-offset refinement over the first body chunk. A carrier whose 4th-power structure metric over the preamble is under 0.3 is dropped (`rstruct`). `demod_span` demodulates any further run with the same timing and offset; the header check, the layer reach and the padding-copy step use it.

### Header check

Code: `hdr_check` in `pcm.c`; `demod_head` in `demod.c`.

The header code is one CRC-24 and BCH-36 computed over both carriers' headers together. After the first carrier's main pass the other carrier's head is demodulated on the first carrier's timing and offset (`demod_head`), and `hdr_check` checks the code word and corrects up to 4 wrong bits. A verified header gives the acquisition its corrected bits (constant header bits, group bits) and `pcm_whole` its segment count N. Counters: `hdrok`, `hdrfix`, `hdrfail`. The receiver keeps only the gate's start times of the speakers' replies, not their symbols.

A header that fails the checks does not stop the decode: the audio comes only from segments that pass their own CRC-24 and BCH-36, never from header bits. The bits as received then serve only `pcm_whole` (N from the gate's length, cross-checked against the lower carrier's count bits) and the acquisition, where `acq_match` (the constant header bits under `s_mask`) and the gate of `acq_hdr_side` already refuse a word that is not the bar's; no further structural check runs on the raw word. The constant header bits are learned, not fixed in the code, one half per carrier, because a burst is matched on the one carrier demodulated.

### Layer reach and segment decode

Code: `pcm_reach`, `pcm_decode`, `refine` in `pcm.c`.

`pcm_reach` fetches refinement layers 0 and 1 of the played stream beyond the 8 audio segments of the main pass: it probes each candidate segment's ID byte (5 symbols) and demodulates only the wanted ones. It runs only while `REACH_US(k)` (0.75 + 0.45 k ms) is left before the anchor margin, else the frame plays the base (`layskip`).

`pcm_decode` Gray-decodes and descrambles against a whitening sequence precomputed at boot, runs each segment's CRC-24 and BCH-36 checks, and BCH-corrects (t = 4) only segments an I2S output needs. It assembles the four streams (L0, L1, U0, U1) by segment ID and scales the feed's stream into output 0 and L1 into output 1. A stream missing one phase group plays with it filled in by a four-point cubic (`filled`, counted as `interp`); one missing groups 1 and 3 plays as a half frame interpolated linearly; one without group 0 or 2 is absent.

The samples are block floating point: an 8-bit mantissa per sample and a shift s per block, s = 12 - v from the exponent field e, with v = e under a plain segment ID and e + 16 under a quiet one (ID bits 5 and 6). Plain IDs may carry fields 0 to 2 (s = 12, 11, 10), quiet IDs carry fields 0 to 2 for s = -4 to -6. One function, `pcm_s`, gives s to the decode, the layers due, the reach and the full-layer add.

The stream carries about 17 bits: s = 10 with m = 127 and its layers reaches just under 2^17. The output keeps 2 bits of headroom (`PCM_HEADROOM`): every sample is decoded at the output's shift s - 2, so the I2S output and the PCM records sit 12 dB below the stream's 16-bit scale and the loudest blocks fit int16 without saturating; the output still clips to int16 beyond (s = 11 and 12). Where the output's shift is > 0 half a step is added to centre the floored mantissa.

### Refinement layers

For an output I2S plays the decoder appends layers 0 and 1 from the same burst (`pcm layers on`): x = (16 m + 4 f0 + f1) 2^(o - 4) at the output's shift o = s - 2, floored, plus half of what is still cut where that is 2 output LSB or more (1/8 step with layer 0, 1/32 with both at o >= 5). Below that the output is the stream's sample over 4, floored (at s = 1 to 4, where the stream's sample is exact, it is exactly that). A layer is used only from a segment that passed its checks and with the matching exponent field.

### Full-layer mode (`hq`)

Code: `refine`, `i2s_hq_want` in `i2s_out.c`; `pcm_hq_add` in `pcm.h`; `pcm_other` in `pcm.c`.

`hq on` plays every frame two frames (`HQ_US`, 9.04 ms) later and adds layers 2 and 3, which ride in the burst two frames on, to it in the playout ring while its hand-off to the DMA is at least `HQ_GUARD_US` (0.35 ms) away. The layers are fetched from either carrier, within the reach's deadline (layer 3 dropped first) and after the push up to that hand-off. A frame whose layers do not come plays as in the default mode (`hqlate`, `hqdue`, `hq2`, `hq3` in `# I2S`). At the output's level layer 2 changes samples from s = 7 and layer 3 from s = 9; below, their bits fall under the output's LSB. Record with `hq off`: with records on the mode does not fit the CPU. The mode is off at boot unless stored with `store`, and it changes only the I2S output: the PCM records to the PC never carry layers 2 and 3.

### Whole-burst rule and padding copy

Code: `pcm_whole` in `pcm.c`.

A frame without the played stream is the bar's silence only when its burst arrived whole, else a loss. A burst is whole when its segment count N from a verified header agrees with the gate's burst length, (89 + 228 N) / 1.5 us (docs/PROTOCOL.md, the burst); without a verified header N follows from the length and the lower carrier's count bits. The first min(N, 8) segments must pass, and with both carriers demodulated both must be whole.

Of a lost frame the L0 samples 4i come again in the next burst's padding copy. After a loss the next burst is cut whole, the upper carrier's head and tail are demodulated, and `i2s_pad` rewrites the lost frame from the playing position on (`restored`, `restored_partial`). At `i2s target 1` the copy usually arrives while the lost frame plays, so its tail is restored; at target 2 the whole frame is.

### I2S push and the anchor

Code: `i2s_push`, `put` in `i2s_out.c`.

`i2s_push` places each frame in the playout ring by its burst time: the anchor margin `LAT_US` (6.0 ms after the first symbol) plus `i2s target` - 1 frames. A push past its hand-off is patched into the queued DMA buffers up to 2 buffers late (`patched`), later it counts `late`. The timeline re-anchors (`resync`) on a push 2 or more frames late, the third late in a row, or a frame past the ring. A PI loop on the mean playout delay trims the I2S clock to the bar's. The ring has one producer (the send task) and one consumer (the DMA callback); `put` copies the frame outside its critical section and publishes the tag after the copy. The output gain (`i2s gain`) scales each sample as it is written into a DMA buffer (`gain` in `play`, `patch_in` and `restore`), so the ring keeps the decoded samples and every source and patch passes it once: one multiplier in 1/32768 steps, computed when the gain is set, then a multiply per sample, rounded and saturated to 16 bits, bypassed at 0 dB.

## 3. Tasks and priorities

| Context | Priority | Stack | Work |
|---|---|---|---|
| gate task | 10 | 2 KiB, static DRAM | ring scan every 1 ms tick, gate, cut, live slot copy, AGC writes; IRAM |
| acq task | 9 | 3 KiB, heap | acquisition, lock loop, NVS |
| send task | 8 | 3 KiB, static DRAM | demod, PCM, records, I2S push, status lines |
| esp_timer `hop` callback | 22 | 2 KiB | moves the LO before the next slot |
| GPTimer alarm ISR | interrupt, IRAM | | ends the PLL settle sleep during a hop |
| I2S DMA callback | interrupt | | copies one 48-sample buffer out of the playout ring; not IRAM-safe |
| main task | 1 | 3 KiB | console read loop |

### NVS writes

The I2S DMA callback is not IRAM-safe, so any flash access stalls the DMA, which repeats its queued buffers. Rule: **never write NVS while audio plays.** The verified pair is stored after 100 ms without audio on air and in the ring, in a partner sweep, at a loss, or 100 ms after a console command with the output muted. Console commands that store (`store`, `auto`, `auto off`, `chan`, `feed`, `forget`, `autoplay`) write when they run. The pair is rewritten only when it changed. When the `acq` blob did not load at boot, no blob is written until the record holds the header constants and a pair, so the `auto` autoplay sends does not write a cleared record over the stored pair (`nvs=ok|empty|bad` in `# OK acq`). A corrupt or version-changed partition is erased at boot (`# NVS erased`).

## 4. Timing budget per burst

| Step | Time |
|---|---|
| burst on air | 1.3-2.5 ms |
| live slot handed over | at the first gate tick that sees the burst open |
| early cut | 1.94 ms after the gate opened, plus the 64-sample tail |
| main pass | about 2.8 ms of CPU for a PCM-mode burst, overlapping its arrival |
| header check | about 0.1 ms |
| layer reach | up to about 0.63 ms |
| segment decode and BCH | about 0.2 ms; up to 1.9 ms on weak bursts |
| push to the ring | up to about 5.9 ms after the first symbol |
| anchor margin (`LAT_US`) | 6.0 ms |
| queued DMA buffers | 2 x 1.13 ms |
| DAC interpolation filter | about 0.5 ms |
| **air to DAC** | **8.8-9.9 ms** at `i2s target 1`; 17.8-18.9 ms with `hq on` |

`a2d` in `# I2S` measures the delay up to the DAC filter per frame.

### Hop timing

The LO switch (`phy_chip_set_chan_ana`, the RF PLL with its calibration wait) takes about 460 us, at most about 520 us; the gate ignores the `hop blank` (50 us) after it. The lead of 750 us keeps the switch and its blank ahead of the burst when interrupt load stretches the call; a pair more than 16 MHz apart needs 600 us more to settle. The fixed 300 us PLL wait (`hop settle`) stays: shorter settings lost more bursts.

## 5. Memory placement

HP SRAM is three 128 KiB banks at 0x40800000, 0x40820000 and 0x40840000. Bank 0 holds IRAM code, `.data`, `.bss` and the first heap region; bank 1 is the modem dump writer's (reserved in `radio.c`, kept free of static RAM by `sram_guard.ld`); bank 2 is heap. The PARLIO ring (64 KiB, DMA-capable) and the slot (about 20 KiB) each need one contiguous block from bank 2 and are allocated before Wi-Fi starts, which otherwise splits it. `linker.lf` places `gate_task`, `run_blocks`, `ring_head`, `demod_feed`, `demod_span`, `fir8`, the demodulator tables and `clk_write` in IRAM, so idle gaps cause no cache misses; `clk_write` writes the I2S divider's fraction alone after the first write and never a fraction 1/n, which the C5 drops. LP SRAM holds what is touched once per burst (whitening sequence, GF(2^9) tables, the output frames, the playout ring). Asserts are silent and the IDF log is compiled out, so crash output carries addresses only; `say()` is not affected.

## 6. Undocumented PHY calls

libphy is Espressif's binary PHY library, shipped with ESP-IDF under Apache-2.0. The symbols below come from its symbol table and the ESP-IDF headers; what they do was found by observing the library's behaviour and reading its disassembly. They serve a receive-only path: the firmware calls no transmit routine and holds the transmitter off (`WIFI_MODE_NULL`, MAC transmit queues disabled, `phy_pbus_xpd_tx_off`); libphy's own calibration code links TX calibration and tone routines, which nothing here calls, and `phy_stop_tx_tone` is called to make sure no tone runs. All of it lives in `radio.c`, verified with the ESP-IDF 6.0.1 libphy only. The capture path is ported from [C5VRX](https://github.com/Twotoz/C5VRX) by Twotoz (GPL-3.0-only); the receive DC calibration at the tuned LO follows `rx_recalibration.c` of [ESPARGOS esp-sdr](https://github.com/ESPARGOS/esp-sdr).

| Symbol | Purpose | Where |
|---|---|---|
| `phy_set_chanfreq(mhz, 0)` | tune in whole MHz on the narrow analog branch (from the PHY RF test functions) | tune |
| `force_rx_gain(manual, index, 0)` | force a gain table index | tune, hop, AGC |
| `phy_stop_tx_tone`, `phy_pbus_workmode`, `phy_pbus_xpd_tx_off`, `phy_pbus_xpd_rx_on`, `phy_set_rxclk_en` | receive-only front end after a tune | tune |
| `phy_chip_i2c_readReg`, `phy_i2c_writeReg` | BBTOP 0x67 registers 6 and 7: analog low-pass code 60 | tune |
| `phy_chip_set_chan_ana` | RF PLL only, for the fast hop | hop, DC calibration |
| `phy_set_rx_gain_cal_dc`, `phy_adc_rate_cal_rxdc`, `phy_set_rx_gain_table` | receive DC measurement at the tuned LO | DC calibration |
| `phy_param` | PHY state (offsets of the 6.0.1 C5 libphy) | DC calibration |
| `phy_get_lock` | serialises tune, hop and gain writes | tune, hop, gain |
| AGCPWR_CTRL7 (rx.h) | top calibrated gain index, manual gain bit | gain table, DC calibration |
| modem dump writer registers | circular pre-trigger mode on a trigger that never fires, keeping samples on MODEM_DIAG | capture start |

Linker wraps in `CMakeLists.txt`: `phy_chip_set_chan_ana` (holds the LO at the tuned frequency during the DC measurement), `phy_set_rx_gain_cal_dc` (counts DC table replacements, so a stale table triggers a retune), `ets_delay_us` (during a hop the PLL settling delay sleeps on a GPTimer alarm instead of spinning).

## 7. Console reference

One command per line on the USB serial port (at most 47 characters). Receiver commands reply with the `stats` line (`# OK freq=...`), acquisition commands with `# OK acq ...`, I2S commands with `# OK i2s=...`; an unknown command or an argument out of range gets `# ERR <line>`. The firmware calls no transmit routine and holds the transmitter off whatever the command.

User commands:

| Command | Effect |
|---|---|
| `feed <name>`, `feed list` | speaker feed (group, stream, carriers), stored: `centre` (default), `left-front`, `right-front`, `left-side`, `right-side`, `left-top`, `right-top`, `sub` |
| `chan left\|right\|bass\|any` | group this board plays, stored; `chan` alone prints `# OK acq` |
| `chan learn left\|right` | the group playing now is the left (right) one; fallback when the group bits cannot be read |
| `auto` / `auto off` | lock now and at every boot / boot idle |
| `autoplay on\|off` | standalone playback at boot (`auto`, `hop on`, `mode pcm`, `records off`, `start`, `i2s on`), stored |
| `lock`, `release`, `scan` | acquire and follow the pair / stop following / dwell on every grid channel |
| `store`, `forget` | write the pair and settings to NVS / erase the header constants, pair and side decision |
| `hop on\|off` | follow both channels of the pair |
| `i2s on\|off` | I2S output (needs `mode pcm` and `start`) |
| `i2s src l0\|l1\|mix\|stereo` | output 0 (the feed's stream), output 1 (L1), both summed, or left/right |
| `i2s target [<frames>]` | playout delay in frames (default 1) |
| `i2s gain <dB>` | output gain on both channels, -40 to +12 dB (0, unity, by default), stored by `store` |
| `hq on\|off` | full-layer mode on the I2S output (16 bits, two frames later; the PCM records are unchanged), off at boot unless stored by `store` |
| `stats`, `i2s` | one status line each |
| `restart`, `download` | software restart / restart into ROM download mode |

Development commands:

| Command | Effect |
|---|---|
| `mode iq\|sym\|both\|pcm\|sympcm` | records per burst: IQ (boot default), symbols, both, PCM, or symbols then PCM per carrier |
| `start` / `stop` | records and status lines on / off (the gate always runs) |
| `records on\|off` | record bytes to USB on / off; decode and playback continue |
| `trace on\|miss\|off` | `# B` per burst and `# MISS` per empty slot / `# MISS` only |
| `car <1-4>` | carriers to demodulate: lower, upper, both, follow the played stream |
| `freq <MHz>`, `lo <MHz>` | retune / move the LO alone as a hop does |
| `gain <index>` | fixed gain index 0-82 (AGC off) |
| `agc on\|off\|hw`, `agc target <20-95>` | software AGC, fixed gain or the PHY's AGC / AGC rms target |
| `lane <0-2>`, `thr <dB>`, `cen <kHz>` | ADC lane / gate threshold / channel centre above the LO |
| `cal`, `cal auto\|off` | DC calibration now / on each new frequency or only on `cal` |
| `pair <A> <B>` | set the pair, LO MHz |
| `hop lead\|blank\|settle <us>` | hop lead (750), gate blank after the switch (50), PLL settle (300) |
| `pcm layers on\|off` | refinement layers 0 and 1 in the decode |
| `i2s restore on\|off`, `i2s trim auto\|<ppm>`, `i2s count` | padding-copy restore / clock trim / sample count |
| `phase` | sampling-phase check of the capture bus |
| `tasks`, `prof slow on\|off` | run time and stack per task / `# SLOW` per burst pushed past 6.3 ms |

### Status lines

The fields are named in the line itself; the ones read most:

- **`# t=`** (every second while started): `freq`, `gain`, `lane`, `nf` (noise floor), `seen`, `dumped`, `dropped` (bursts lost to a busy slot), `overruns`, `busy` (CPU %), `dem`, `gate`, `rms`, `hopb`, `gaina`/`gainb`, `rstruct`, `offgrid`, `recskip`, `cf`/`cfsw` (`car 4`'s carrier and its moves).
- **`# OK freq=...`** (`stats`): the settings and since-boot counters, with `lay`, `nolay`, `layskip` (refinement layers), `hdrok`, `hdrfix`, `hdrfail` (header code).
- **`# PROF`**: cycles per symbol per stage (`timing`, `conv`, `filter`, `detect`, `acq`, `send`, `reach`, `all`, `pcm`), `lat` and `lmax` (burst to push, us), `hdr`.
- **`# HOP`**: `hops`, `hit` and `miss` per channel, `late`, `lo_us`, `max`, `p99`, `lead`, `settle`, `blank`, `q` (phase error per channel, deg).
- **`# I2S`**: `err`, `tgt`, `trim`, `mclk`, `frames`, `conceal` (reception losses), `silence` (the bar sent no audio), `under`, `late`, `resync`, `smin`, `patched`, `restored`, `restored_partial`, `interp`, `hq`, `hqdue`, `hq2`, `hq3`, `hqlate`, `a2d`/`a2dmin`/`a2dmax` (air to DAC, us), `stall`, `reset`.
- **`# B <MHz> <t>`** (`trace on`): `g` gain, `rms` (0.1 LSB), `pk` peak 0-7, `q` phase error (0.25 deg, 255 no symbols), `ok` (0 no decode, 1 without the feed's stream, 2 with it), `l` lane.
- **`# MISS <MHz>`** (hopping, `trace on` or `miss`): an empty slot with `g`, `lo`, `late`, `nf`, `gate` and up to 3 gate bursts as `<dt>:<len>:<pk>:<rms>`.
- **`# OK acq`**: `chan`, `side`, `by` (`header`, `order`, `learned`, `none`, `undecided`), `lock`, `pair`, `cen`, `off`, `count`, `nvs`. Acquisition lines: `# GAIN`, `# LEARN`, `# LOCK`, `# PAIR`, `# PSEARCH`, `# PROBE`, `# OSEARCH`, `# ALIAS`, `# CONFIRM`, `# REPAIR`, `# SIDE`, `# THIRD`, `# LOST`, `# NOLOCK`, `# SCAN`.

How to read them to tell a reception loss from a software one is in [DIAGNOSIS.md](DIAGNOSIS.md).

## 8. Record formats

Header structs in `firmware/main/records.h`, packed, little endian. Each magic is 4 characters read as a little-endian u32. Text lines start with `#`; readers resynchronise on the magic. The CRC-32 (`esp_rom_crc32_le`, seed 0) equals `zlib.crc32` of the payload.

IQ record (`OQRX`, 30-byte header; `mode iq`, `mode both`, and a header-only record per dropped burst):

| Field | Type | Meaning |
|---|---|---|
| magic | 4 bytes | `OQRX` |
| seq | u32 | record sequence |
| t_us | u64 | first sample, us |
| len | u32 | payload bytes, one per complex sample (code v in -8..7 is (v + 0.5) / 8) |
| crc | u32 | CRC-32 of the payload; for a dropped burst its length in samples |
| freq_mhz | u16 | MHz |
| rate_msps | u8 | MS/s |
| lane | u8 | ADC lane |
| gain | u8 | gain index |
| flags | u8 | 1 dropped (no payload), 2 cut at 2.5 ms, 4 early cut |

Symbol record (`OQSY`, 28-byte header; `mode sym`, `both`, `sympcm`). Symbols k = 0..3 are a phase step of 45 + 90 k degrees, starting 96 symbols before the gate opened:

| Field | Type | Meaning |
|---|---|---|
| magic | 4 bytes | `OQSY` |
| seq | u32 | record sequence |
| t_us | u64 | first symbol sample |
| n | u16 | symbols; payload ceil(n / 4) bytes, first in the top bits |
| carrier | u8 | 0 lower, 1 upper |
| q | u8 | rms differential phase error, 0.25 degree |
| cfo_10hz | i16 | carrier offset, 10 Hz |
| freq_mhz | u16 | MHz |
| crc | u32 | CRC-32 of the payload |

PCM record (`OQPC`, 40-byte header; `mode pcm`, `sympcm`, per decoded carrier):

| Field | Type | Meaning |
|---|---|---|
| magic | 4 bytes | `OQPC` |
| seq | u32 | record sequence |
| t_us | u64 | first symbol sample |
| n | u16 | symbols |
| nseg | u8 | segments, at most 16 |
| present | u8 | bit 0 output 0, bit 1 L1 |
| seg | u32 | 2 bits per segment: 0 failed, 1 passed, 2 BCH-corrected |
| hdr | 9 bytes | burst header |
| q | u8 | as in the symbol record |
| freq_mhz | u16 | MHz |
| crc | u32 | CRC-32 of the payload |
| payload | 768 bytes | 192 int16 output 0, then 192 int16 L1 |

## 9. Host tests

```
python3 -m pytest -n auto tests
```

Each C test `#include`s the firmware modules it checks and runs on Unity (ESP-IDF's copy), once built with `-O2` and once with AddressSanitizer and UndefinedBehaviorSanitizer. The suite prints `23 passed`: 9 C tests in two builds, the three tools' self-tests, the `say()` buffer check and the formatting check (`tests/format.sh`). Keep logic that needs testing in pure files such as `acq_rules.c`, or inline in a header such as `gate_rules.h`, so it builds without ESP-IDF. After a change to `gate_rules.h` or `gate_task`, compare `gate_task`'s disassembly and `nm -S` size: it should gain no calls and stay in IRAM. Details in [tests/README.md](../tests/README.md).

## 10. Trade-offs

Design choices with a known ceiling: what the receiver does, what it costs, what would lift it.

### Finding and keeping the pair

- **Offset window.** A header-only burst is accepted within 15 kHz of the bar's carrier offset (`OFF_TOL`). Cost: another bar of the same model inside it passes too. Lift: a window that narrows as the estimate settles.
- **Partner sweep.** One burst per channel decides the partner. Cost: a wrong pick is caught only by the pair health check and a new sweep. Lift: more bursts per channel, a longer sweep.
- **Other group near the board's.** The other group's sweep looks only more than 8 MHz away, clear of the images. Cost: a group within 8 MHz is not found. Lift: telling such a channel from an image by level and phase error.
- **Probe in a pause.** With no audio anywhere the probe's grid starts from a header-only burst. Cost: a true partner can be rejected and swept for again. Lift: anchoring on the first audio burst.
- **No-partner retry.** After two failed sweeps the next comes a minute later, since every sweep cuts the audio. Cost: up to a minute on half the frames. Lift: a shorter period, with more cuts.
- **Side retry.** While the side is not the wanted one the check repeats every 60 s. Cost: up to 2.5 s of silence each time. Lift: a longer period after each check that found no other group.
- **Group order.** `chan learn`'s frame order is a fallback inferred from few observations. Cost: after a re-plan it must be learned again. Lift: checking it against the group bits on every lock.
- **Third group hold.** A rejected third-group channel is skipped for a fixed 10 minutes. Cost: a main group re-planned onto it in that time plays partnerless. Lift: clearing the hold when the channel shows a main group's bits.
- **Fixed rates.** Pair health uses fixed counts for 110.6 bursts a second. Lift: counts scaled from the measured period.
- **One event per burst.** With both carriers demodulated the second carrier's acquisition event is dropped. Lift: merging the two.
- **Fade hold.** A loss is declared after 1.5 s while hopping. Cost: a real re-plan is noticed up to 1.5 s late.

### Hopping and gain

- **Hop lead in two steps.** 750 us, and 600 us more on a pair over 16 MHz apart. Cost: no curve between 8 and 76 MHz. Lift: a lead measured per pair.
- **Frame length.** The hop grid uses 4520.0 us; burst tracking absorbs the drift. Lift: a fractional period.
- **AGC timing.** Outside hopping a gain change can land in the first part of a burst the gate has not seen. Lift: timing the write on the slot grid.
- **AGC step size.** 2 to 6 indices from a measured clipping table. Cost: a channel that compresses differently lands lower; a one-burst dip can make the next burst clip. Lift: a smaller step up after a single low reading.
- **AGC target 54.** Lowest phase error, though the filter-output SNR peaks lower. Cost: bursts sit where clipping costs 3-5 dB of SNR.
- **Empty-slot ramp.** From the third empty slot a channel's index rises 6 a hop, without lane changes. Cost: a channel the bar paused returns with 1-2 clipped bursts. Lift: a level measure without a burst.
- **Fine-lane exit.** A fine-lane reading of 35-42 at the top index stays on the fine lane. Cost: a rising level can fold the next burst. Lift: a trend over a few bursts.
- **Fine-lane target.** 26, 2 dB under the fold. Cost: little headroom on a rising edge. Lift: a peak-based measure.
- **Fold memory.** 300 ms after a fold, taken from C5VRX. Cost: a deeper second dip inside it costs one burst.
- **Fold feedback delay.** The fold rule acts after the decode. Cost: the folded burst itself is lost.

### Capture and demodulation

- **One capture slot.** Cost: a burst that finds the slot busy is demodulated after it ends instead of live; under `car 4` the next burst's push comes at about 6.3 ms. Lift: a second slot.
- **Symbol records on `car 4`.** Recording the centre feed with symbol records exceeds the per-burst budget; record it with `trace off` in short windows, or with `mode sym`.
- **Live copy checks.** The ring overrun check runs when a live slot is claimed, not per copy. Lift: a check per copy.
- **Segments after the eighth.** Only the played stream's layers are demodulated past the 8 audio segments. Lift: demodulating further, for a feed whose stream sits further back.
- **No timing tracking.** Symbol timing is open loop; the drift over a burst is a few hundredths of a sample. Lift: needed only for a transmitter whose clock drifts further.
- **Stream split across carriers.** With one or three streams in a burst a stream can have phase groups 0 and 2 on one carrier and 1 and 3 on the other; it plays as a half frame. A decode that gets the split stream whole is kept out of this firmware: it cost latency on the centre feed.
- **The 4-bit front end sets the SNR ceiling.** Quantisation and clipping of the two-carrier sum limit the SNR to about 21-22 dB at readings 30-40, less above. Lift: coherent detection, which the latency budget does not hold.

### Audio quality

- **Base floor.** A frame without its layers plays the 8-bit base with the half unit added back (`nolay`, `layskip`).
- **Layer deadline.** The reach runs only with `REACH_US(k)` left. Cost: a late main pass plays the base. Lift: a later anchor or a faster main pass.
- **Layers on the other carrier.** Layers 0 and 1 dealt to the other carrier are not fetched. Cost: those frames count in `nolay`.
- **Full layers, best effort.** `hq on` adds layers 2 and 3 when they arrive in time; otherwise the frame plays at 12 bits.
- **Second output without layers.** With `i2s src mix` or `stereo` output 1 plays without layers.
- **Linear restore.** A padding-copy restore and a half frame interpolate linearly. Lift: a better interpolator, which loses on loud frames.
- **Padding copy scope.** The restore covers L0 only.

### Storage and recovery

- **Store in a gap.** A verified pair is stored only after 100 ms without audio. Cost: with continuous music the store waits. Lift: an IRAM-safe I2S callback.
- **PHY restart.** The last tune retry restarts the PHY, not the full boot calibration.
- **UART clock workaround.** Kept for ESP-IDF issue 18089 on rev 1.0 chips until the fix ships after 6.0.1.

### Host tool

- **Stored pair.** The board does not report its stored pair; the tool infers it from the store count. Lift: a firmware field naming it.

## 11. Limits

- One group per board: stereo rears need two boards.
- The switch to a silent other group rests on the constant header bits and the level alone.
- 4-bit I and 4-bit Q only; no anti-alias filtering beyond the analog filter, so channels 8 MHz away fold onto the tuned one.
- Tuning is in whole MHz; the demodulator mixes the rest.
- The centre, sub and U feeds follow their stream across the carriers (`car 4`), about one carrier's demodulation per burst.
- USB serial sustains about 0.8 MB/s: IQ records of every audio burst do not fit; PCM and symbol records do.
