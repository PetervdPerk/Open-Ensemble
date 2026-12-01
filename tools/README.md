# Host tools

`open_ensemble_tool.py` is a setup and status screen for the receiver, in the terminal. Plug the board into a PC
over USB and run it:

```
./tools/open_ensemble_tool.py            # Windows: py tools\open_ensemble_tool.py
```

<p align="center"><img src="../docs/img/tool-80x24.svg" alt="The tool at 80x24: feed list, Bar panel with Link: GOOD, playback and spectrum" width="760"></p>

After flashing, the board stays silent until you run the tool once: press `f` (find the bar), `s` (store), `a`
(autoplay). From then on it locks to the bar and plays by itself at every power-up, and the tool is only needed to
change the channel, to hear the feed on the PC, to check the signal statistics and the link verdict, or to see and
clear the stored bar.

Without `--port` it picks the ESP32-C5 USB port (303a:1001), asks if there are several, and waits for one if there
is none. `--sim` runs it against a simulated board, so you can try it without hardware. `--log FILE` appends every
board line and every command sent (`> cmd`) with the PC time and turns on the board's per-burst trace, for a later
analysis of a recording.

## Keys

| Key | Does |
|---|---|
| `f` | Find bar: search for the bar (again) |
| `s` | Store: save the channels on the board |
| `c` | Forget bar: clear the stored channel pair and header and search again (asks first; `y` clears, `n` or Esc keeps) |
| `p` | Play on PC: play the board's feed on this PC, press again to stop |
| Up, Down, Enter | pick and apply a feed |
| `a` | autoplay on or off |
| `i` | the board's DAC on or off |
| `h` | output mode: toggles the board's DAC output between 12-bit, low latency (`hq off`, the default at boot) and 16-bit with refinement layers 2 and 3, about 9 ms more delay (`hq on`); `s` keeps it across a restart. Play on PC (`p`) is not affected: the PCM records never carry layers 2 and 3. The footer shows the current mode (`h 12-bit`, `h 16-bit`) |
| `+` `=` `]`, `-` `_` `[` | the board DAC's gain up (`+`, `=` or `]`) or down (`-`, `_` or `[`) by 1 dB (`i2s gain <dB>`, -40 to +12, 0 by default); `s` keeps it across a restart. The footer shows the pair as `+/- gain`, the Board DAC row shows the gain (`gain -3 dB`), and a press past -40 or +12 says `gain at limit` |
| `v` | show or hide the spectrum |
| `t` | dark or light theme |
| `r` `r` | restart the board (press twice within 3 s) |
| `d` `d` | flash mode (press twice within 3 s; replug or flash to leave) |
| `?` | help |
| `q` | quit (stops playback on this PC first) |

The four buttons carry their state in the label (`f Find bar: following`). Every key writes one line at the bottom
with its result; an `ERROR` or `WARN` line says what happened and what to do.

## Panels

- **Feed**: the eight feeds under their short names ("Left front", "Left top (ceiling)"), `›` at the cursor and
  `playing` at the board's feed.
- **Bar**: the `Link:` verdict, the output mode (`12-bit, low latency`, or `16-bit, +9 ms, refined N %` with N the
  share of due frames layer 2 refined in the last minute), the state, both channels in MHz, the side and how it was
  decided, the constant header bits the board learned, and whether the channels are saved.
- **Reception**: per channel the bursts per second, the share missed over the last 10 s with its word (`OK` under
  1 %, `WEAK` 1 to 5 %, `BAD` above 5 %), and a history; then the missed frames per minute and the burst headers
  (passed, corrected and failed: `hdrok`, `hdrfix`, `hdrfail` from the board's `stats`, polled every 5 s).
- **Playback**: the board's DAC (frames per second, missed frames, ran dry) and playback on this PC (packets per
  second, buffer, level in dBFS and its history). The board's output keeps 12 dB of headroom below the stream's own
  16-bit scale, so the PC's level sits 12 dB lower too: the bar's loudest blocks, about 9 dB over that scale, show at
  about -3 dBFS.
- **Spectrum**: the feed this PC plays (on the board's port: the frames as received, before loss concealment), 20 Hz
  to 21.2 kHz on a log scale, 20 times a second, with a peak mark held for 1 s.

Play on PC runs the player (`open_ensemble_play.py --ipc`) as a child process: the tool closes the board's port, the
child opens it, plays, and passes the board's lines and records on to the tool, which keeps the screen up to date and
sends its commands through the child; `p` again ends the child (it sends `records off`) and the tool opens the port
again. The screen can hold the tool's interpreter for 25 to 30 ms; in its own process the audio does not wait for it.
If the child cannot play (no sound output, the port does not open), the tool opens the port again and says why.
With `--sim` the simulated board plays in the tool's own process.

## The link verdict

- `GOOD`: both channels miss under 1 % of their bursts, at most 1 missed frame per minute, and the audio never ran
  dry. A clean link is about 110 bursts per second per channel.
- `WEAK`: a channel misses 1 to 5 % of its bursts, or more than 1 frame per minute is missed, or the second channel
  is still missing 10 s after the bar was found. It plays, with short gaps filled in.
- `BAD`: no bar found for 30 s, the bar lost for 5 s, the audio ran dry in the last minute, or a channel misses more
  than 5 %. Expect dropouts; move the board closer or check that the TV plays.
- `SEARCHING` (under 30 s, no verdict yet), `OFF` (not searching; press `f`) and `NO BOARD` (nothing on USB; the
  tool reconnects by itself).

A worse verdict shows at once; a better one only after 10 s, so it does not flicker. Picking another feed, or
turning Play on PC or the board's DAC on or off, starts the error counts, their histories and the verdict from zero
for the new source.

From 120 terminal columns the wide layout adds the full feed names, the tuning and the last event in Bar, more playback
counters, a 120 s reception history with totals, and a full-width spectrum.

## Packages

| Package | Needed for | Without it |
|---|---|---|
| `textual` 8.x (tested with 8.2.8) | the screen | the tool prints the pip command and exits |
| `pyserial` | the board's USB port | the tool prints the pip command and exits (`--sim` works) |
| `numpy` | Play on PC and the spectrum | the Play on PC button reads `needs numpy` |
| `sounddevice` | sound on Windows (WASAPI) and macOS (Core Audio) | packets, level and spectrum still run, without sound |

```
pip install textual pyserial numpy
pip install sounddevice      # Windows and macOS
```

## Platforms

- **Linux**: sound through PulseAudio (or PipeWire's PulseAudio server). No extra package.
- **Windows**: use Windows Terminal. Sound through WASAPI (needs `sounddevice`): shared mode, or exclusive mode with
  `--backend wasapi-exclusive`. The port is a `COM` name.
- **macOS**: Terminal and iTerm2 work. Sound needs `sounddevice`; the port is `/dev/cu.usbmodem...`.

The tools open the port without toggling DTR or RTS: on the ESP32-C5 USB port a line toggle resets the chip. Avoid
terminal programs that pulse these lines on open.

## Standalone and debugging

These are developer tools. Each takes `--selftest` and `--help`; the record layouts (`OQRX`, `OQSY`, `OQPC`) are in
[docs/CODE.md](../docs/CODE.md).

`open_ensemble_play.py` plays the board's PCM stream on the PC without the screen, through the same jitter buffer and
loss concealment as Play on PC. `--feed <name>` picks the feed (without it, a numbered prompt), `--l1` or `--stereo`
pick the layers, `--buffer` sets the jitter buffer in ms, `--backend` picks the audio output, `--car N` sends `car N`
(the board's carrier setting is otherwise left as it is), and `--pipe` sends raw s16le to any player
(`--pipe 'ffplay -nodisp -f s16le -ar 42480 -ch_layout mono -i -'`). `--raw run.bin` dumps the board's byte stream
(text lines and records) to a `.bin` file, and `--file run.bin` replays it. `--cmd` sends any console command.
A receiver that is not locked and hopping (it would deliver only every other frame) gets `lock` and `hop on` from the
player, with a warning; its stored settings stay as they are.
`--help` lists the other options.

On Windows `--backend` picks the output (the tool takes the same `--backend` for Play on PC). Measured on a Realtek
laptop device over a recorded stream, every core busy with other processes; Play on PC runs the player in its own
process, so the tool plays as the standalone player does. Chain: from a burst on air to the device.

| backend | output | device latency | jitter buffer | chain | under load |
|---|---|---|---|---|---|
| `wasapi` (the default, also for Play on PC) | WASAPI shared, 42480 Hz converted by Windows | 23.5 ms | 25 ms | 57 ms | clean |
| `wasapi-exclusive` | WASAPI exclusive, 48 kHz, 10 ms blocks | 12.7 ms | 25 ms | 46 ms | clean |

Shared mode leaves the conversion to 48 kHz to the Windows audio engine, at its better converter quality: measured
through the device's own loopback input, it matched a high-quality polyphase conversion within the measurement's
limits (no images above -84 dB for a 10 kHz tone, no high-frequency droop). `wasapi-exclusive` opens the device at
48 kHz and resamples 42480 Hz to it in the player with a polyphase filter (a Kaiser-windowed sinc, 56 taps a phase):
flat to 19 kHz, images below -90 dB; through the same loopback a 10 kHz tone's image at 15.5 kHz measured -91 dB
(shared mode -88 dB), at about 15 to 20 ms of CPU a second of audio. It also takes the output device from every
other program while it plays, and when another program already holds the device exclusively, Play on PC falls
back to `wasapi`. Exclusive mode needs the output callback within about 20 ms, which a process of its own meets
(callback gaps up to 17 ms under load); at 20 ms of jitter buffer and below it runs dry, since the device takes its
10 ms blocks in pairs.

`open_ensemble_serial.py` is the shared serial module (port discovery, the feed table, the record parser; `--selftest`).

### Recording for a bug report

For a dropout, log every board line with the PC time and the board's per-burst trace:

```
./tools/open_ensemble_tool.py --log board.log
```

For a decode or audio bug, record the decoded frames with each carrier's symbols for 30 to 60 s while the board
keeps playing, then send `mode pcm` to return to plain PCM records:

```
./tools/open_ensemble_play.py --feed <feed> --cmd 'mode sympcm' --raw run.bin
```

Attach the files to the issue ([CONTRIBUTING.md](../CONTRIBUTING.md)); the recording holds the audio your bar was
sending.
