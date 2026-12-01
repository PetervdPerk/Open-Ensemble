#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""Live playback of the Open-Ensemble receiver PCM stream (firmware mode pcm) on the PC.

A reader thread parses PCM records from the port and places each frame on the 4.520 ms timeline by its
timestamp; playback starts at the newest frames once the jitter buffer holds --buffer ms (plus the device
queue) and then writes one frame per frame period of the wall clock (wasapi: of the device clock). A missing
frame (or a channel absent from its burst) is concealed with conceal(): towards the next received
frame when one is already buffered, else from the last frame alone (underrun); after --idle ms without any
frame the output is silence. Header-only bursts (N = 0: the bar sends silence) play as silence. The mean
buffer level over each second is held at --buffer (clock drift between the bar and the PC output, and the
device's slow first header): with wasapi-exclusive by trimming the resampler's ratio (within 300 ppm), and beyond
what the trim covers by inserting (concealed) or dropping frames (`drift`). Frames arriving after
their playback time are dropped (late), unless nothing is buffered: then the timeline is re-anchored
(resync); a backlog beyond the buffer by more than 100 ms (a stall) is skipped down to the buffer.

Audio: 42480 Hz int16, L0 mono (default), --l1 for L1, --stereo for L0 L1: on Linux to the PulseAudio server
(libpulse-simple through ctypes), on Windows to WASAPI shared mode (--backend wasapi, the default; the engine converts
to its mix rate) or WASAPI exclusive mode (--backend wasapi-exclusive: the device at 48000 Hz, resampled here; it
takes the output device while playing, so other programs are not heard), on macOS to Core Audio (WASAPI shared mode's
stream, through sounddevice), or with --pipe to any command that reads raw s16le on stdin, for example
  --pipe 'ffplay -nodisp -loglevel error -f s16le -ar 42480 -ch_layout mono -i -'
  --pipe 'vlc --demux=rawaud --rawaud-channels=1 --rawaud-samplerate=42480 --rawaud-fourcc=s16l -'

The player sends `stats`, `chan`, `mode pcm`, `records on`, the --cmd commands and `start` (`start` alone leaves a
receiver set to `records off`, as autoplay leaves it, sending status lines only), then `lock` and `hop on` when the
reply to `chan` shows the receiver not locked or not hopping (nothing is stored); on exit `stop` and `records off`
again when the reply to `stats` showed dump=0 and rec=0 (`stop` also ends the board's own I2S playout), and the
board's mode again when it was not pcm. Without --port it picks the ESP32-C5 USB-Serial-JTAG port (303a:1001), asking
when there are several. --feed sends `feed <name>` (the board stores it); run in a terminal without --feed it asks for
one (Enter keeps the board's feed). The board's carrier setting is left as it is; --car N sends `car N` after the feed
(which sets the carriers itself).

  open_ensemble_play.py [--port /dev/serial/by-id/...] [--feed centre] [--cmd lock --cmd 'hop on'] [--raw run.bin]
  open_ensemble_play.py --file run.bin          (replays a saved stream at its own pace)
  open_ensemble_play.py --selftest
  open_ensemble_play.py --tone                  (2 s of 440 Hz through the audio output, no receiver needed)

--ipc runs the player as the child of open_ensemble_tool.py (Play on PC), so the audio has a process of its own: it
writes the board's byte stream (text lines and records, cut at their boundaries) to stdout, with a `# PLAY k=v ...`
status line once a second (Live.fields(), and `dropped`: output chunks dropped while the reader of stdout fell
behind); each stdin line goes to the board as a console command; stdin EOF (or SIGTERM) ends the run as above. Its default
output is the standalone player's (IPC_BACKEND); with --backend wasapi-exclusive it plays WASAPI shared when that does not
open. Without a sound output it writes `# PLAY WARN No sound output on this PC ...` and exits before opening the port.
"""

import argparse
import collections
import ctypes
import gc
import queue
import signal
import subprocess
import sys
import threading
import time

import numpy as np

from open_ensemble_serial import FEEDS, feed_cmds, open_port, pick_port, records

RATE = 42480
FRAME_US = 4520.0  # us: frame period, half the measured 9.040 ms burst period of one hop channel
WINDOW = 221  # frames (1 s) over which the mean buffer level is held at the target
# PI gains of the ratio trim on the window's mean level error (frames), as the board's MCLK loop (i2s_out.c): both
# poles at 0.2/s; the trim stays within +-300 ppm
KP, KI, TRIM = 0.4 / WINDOW, 0.04 / WINDOW, 3e-4
# frames concealed at once when nothing is buffered ahead (mirrored, so continuous)
UNDERRUN_RUN = 8


class FrameClock:
    """Frame index of each burst timestamp. Counted from the newest placed burst, not from the first one:
    the bar's frame is not exactly FRAME_US (about 4519.97 us, drifting tens of ppm), and from a fixed
    origin that error reaches half a frame after about 6 minutes, where bursts round onto the same index.
    A timestamp at or before the newest frame (late or duplicate) gets its index but does not move the clock."""

    def __init__(self):
        self.t = self.f = None

    def __call__(self, t_us):
        if self.t is None:
            self.t, self.f = t_us, 0
            return 0
        f = self.f + round((t_us - self.t) / FRAME_US)
        if f > self.f:
            self.t, self.f = t_us, f
        return f


XFADE = 48  # samples (1.1 ms): --gap reverse crossfade into the next frame


def conceal(prev, nxt, gap, mode):
    """(192 gap, 4) int16 fill between frames prev and nxt (prev None: zeros).
    repeat: prev again; zeros; reverse: prev mirrored in time (rev, fwd, rev, ...; continuous with
    prev's last sample), the last XFADE samples crossfaded into nxt mirrored backwards from its
    first sample; interp: equal-power crossfade over the whole gap from mirrored prev to mirrored nxt.
    Both mirrored modes join prev and nxt without a step."""
    if prev is None or mode == 'zeros':
        return np.zeros((192 * gap, nxt.shape[1]), '<i2')
    if mode == 'repeat':
        return np.tile(prev, (gap, 1))
    n = 192 * gap
    a = np.concatenate([prev[::-1] if i % 2 == 0 else prev for i in range(gap)]).astype(float)
    b = np.concatenate([nxt if i % 2 else nxt[::-1] for i in range(gap)][::-1]).astype(float)
    r = np.zeros(n)
    w = min(XFADE, n) if mode == 'reverse' else n
    r[n - w :] = np.arange(1, w + 1) / (w + 1)
    r = np.sin(np.pi / 2 * r)[:, None] ** 2
    # equal power: up to +3 dB
    return np.clip(np.round(np.sqrt(1 - r) * a + np.sqrt(r) * b), -32768, 32767).astype('<i2')


class Player:
    """Jitter buffer and concealment, without audio or clock: add() frames, frame() takes the next one."""

    def __init__(self, chans, buffer_ms=250, idle_ms=500, gap='reverse'):
        self.chans, self.gap = chans, gap
        self.target, self.idle = (round(ms * 1000 / FRAME_US) for ms in (buffer_ms, idle_ms))
        self.buf = {}  # frame index -> ((192, 2) int16 L0 L1, present L0, L1)
        self.clock, self.off, self.play = FrameClock(), 0, None  # frame index = clock + off
        # per channel: last real frame, concealment ahead
        self.prev, self.fill = [None, None], [{}, {}]
        self.last_rx = None  # frame index of the newest frame received
        self.played = self.silence = self.late = self.skipped = 0
        self.underruns = self.records = self.resync = 0
        # frames inserted (+) or dropped (-); level summed over a window
        self.drift = self.acc = self.nacc = 0
        self.cuts = 0  # level corrections and stall skips (each joined through a concealed frame)
        # resampling ratio trim (> 0: consume faster) and its integral, the standing clock offset
        self.trim = self.ti = 0.0
        self.concealed = [0, 0]

    def add(self, t_us, nseg, present, pcm):
        """One PCM record: pcm (2, 192) int16 as sent by the chip. A second record for a buffered frame (the other
        carrier's, same timestamp) adds only the channels it has."""
        self.records += 1
        f = self.clock(t_us) + self.off
        if self.play is not None and f < self.play:
            if f <= self.last_rx or self.last_rx >= self.play:
                self.late += 1
                return
            # newest frame, nothing buffered: the timeline drifted, re-anchor at the buffer
            self.resync += 1
            self.off += self.play + self.target - 1 - f
            f = self.play + self.target - 1
        if nseg == 0:  # header only: the bar sends silence
            self.buf.setdefault(f, (np.zeros((192, 2), '<i2'), (True, True)))
        else:
            x, has = self.buf.get(f, (np.zeros((192, 2), '<i2'), (False, False)))
            new = [bool(present >> c & 1) for c in (0, 1)]
            x[:, new] = pcm.T[:, new]
            self.buf[f] = (x, (has[0] or new[0], has[1] or new[1]))
        self.last_rx = f if self.last_rx is None else max(self.last_rx, f)

    def level(self):
        """Frames buffered from the playback position (or from the first frame before playback)."""
        if self.last_rx is None:
            return 0
        return (
            self.last_rx
            - (self.play if self.play is not None else min(self.buf, default=self.last_rx))
            + 1
        )

    def ready(self):
        if self.play is None and self.buf and self.level() >= self.target:
            # startup backlog is stale
            self.play = max(min(self.buf), self.last_rx - self.target + 1)
        return self.play is not None

    def frame(self):
        """(192, len(chans)) int16 for the playback position, which then advances."""
        # hold the mean level at the target
        self.acc, self.nacc = self.acc + self.level(), self.nacc + 1
        if self.nacc == WINDOW:
            e = self.acc / WINDOW - self.target  # > 0: the bar's clock is faster than the output's
            # whole frames to insert (> 0); drop only buffered frames (not those in the output)
            d = max(-round(e), self.play - self.last_rx + 1)
            self.acc = self.nacc = 0
            self.ti = min(max(self.ti + KI * e, -TRIM), TRIM)  # held at the limit
            self.trim = min(max(KP * e + self.ti, -TRIM), TRIM)
            # whole frames: an error over 4 frames (a startup excess, at once) or, with the integral at its limit, an
            # offset beyond the trim's range (deadband 1 frame)
            if abs(d) > 4 or abs(d) > 1 and abs(self.ti) == TRIM:
                self.ti = self.ti if abs(d) <= 4 else 0.0
                self.trim = self.ti
                # inserted: concealed
                self.buf = {f + d: r for f, r in self.buf.items() if f + d >= self.play}
                self.last_rx, self.off, self.fill = self.last_rx + d, self.off + d, [{}, {}]
                self.drift += d
                self.cuts += 1
                if d < 0:  # one frame more: the join is concealed, not a step
                    self.buf.pop(self.play, None)
        if self.last_rx - self.play >= self.target + round(100000 / FRAME_US):
            k = self.last_rx - self.target + 1
            self.skipped += k - self.play
            for f in [f for f in self.buf if f < k]:
                del self.buf[f]
            self.fill = [{}, {}]
            self.play = k
            self.cuts += 1
            self.trim = self.ti = 0.0
            self.buf.pop(k, None)  # the join is concealed, not a step
        k = self.play
        rec = self.buf.pop(k, None)
        out = np.zeros((192, len(self.chans)), '<i2')
        quiet = self.last_rx is None or k - self.last_rx > self.idle
        if rec and all(rec[1][c] for c in self.chans) and not rec[0][:, list(self.chans)].any():
            self.silence += 1
        for i, c in enumerate(self.chans):
            if rec and rec[1][c]:
                x = rec[0][:, c]
                self.prev[c] = x
                self.fill[c].pop(k, None)
            elif self.prev[c] is None or quiet:
                x = np.zeros(192, '<i2')
            elif k in self.fill[c]:
                x = self.fill[c].pop(k)
                self.concealed[c] += 1
            else:
                nxt = min((f for f, r in self.buf.items() if f > k and r[1][c]), default=None)
                gap = nxt - k if nxt is not None else UNDERRUN_RUN
                self.underruns += nxt is None and i == 0
                ref = self.buf[nxt][0][:, c] if nxt is not None else self.prev[c]
                fill = conceal(self.prev[c][:, None], ref[:, None], gap, self.gap)[:, 0].reshape(
                    gap, 192
                )
                x = fill[0]
                self.fill[c] = {k + m: fill[m] for m in range(1, gap)}
                self.concealed[c] += 1
            out[:, i] = x
        self.play += 1
        self.played += 1
        return out

    def status(self):
        cc = ' '.join(f'{"L0 L1".split()[c]} {self.concealed[c]}' for c in self.chans)
        return (
            f'# PLAY buffer={self.level() * FRAME_US / 1000 if self.play is not None else 0:.0f}ms '
            f'records={self.records} played={self.played} concealed {cc} silence={self.silence} '
            f'underruns={self.underruns} late={self.late} skipped={self.skipped} drift={self.drift:+d} cuts={self.cuts} '
            f'resync={self.resync}'
        )


class Pulse:
    """PulseAudio playback through libpulse-simple (no extra Python package). The server holds 120 ms: a write may come
    late by tens of ms while another Python thread (the tool's screen) holds the GIL."""

    def __init__(self, channels, latency_ms=120):
        class Spec(ctypes.Structure):
            _fields_ = [
                ('format', ctypes.c_int),
                ('rate', ctypes.c_uint32),
                ('channels', ctypes.c_uint8),
            ]

        class Attr(ctypes.Structure):
            _fields_ = [
                (n, ctypes.c_uint32)
                for n in ('maxlength', 'tlength', 'prebuf', 'minreq', 'fragsize')
            ]

        self.lib = lib = ctypes.CDLL('libpulse-simple.so.0')
        lib.pa_simple_new.restype = ctypes.c_void_p
        lib.pa_simple_write.argtypes = [
            ctypes.c_void_p,
            ctypes.c_char_p,
            ctypes.c_size_t,
            ctypes.POINTER(ctypes.c_int),
        ]
        lib.pa_simple_free.argtypes = [ctypes.c_void_p]
        self.err = ctypes.c_int()
        spec = Spec(3, RATE, channels)  # PA_SAMPLE_S16LE
        attr = Attr(
            0xFFFFFFFF, RATE * 2 * channels * latency_ms // 1000, 0xFFFFFFFF, 0xFFFFFFFF, 0xFFFFFFFF
        )
        self.s = lib.pa_simple_new(
            None,
            b'Open-Ensemble',
            1,
            None,
            b'Open-Ensemble PCM',
            ctypes.byref(spec),
            None,
            ctypes.byref(attr),
            ctypes.byref(self.err),
        )  # PA_STREAM_PLAYBACK
        if not self.s:
            raise OSError(f'PulseAudio: cannot connect (error {self.err.value}); try --pipe')

    def write(self, b):
        if self.lib.pa_simple_write(self.s, b, len(b), ctypes.byref(self.err)) < 0:
            raise OSError(f'PulseAudio write error {self.err.value}')

    def close(self):
        self.lib.pa_simple_free(self.s)


# WASAPI exclusive mode plays at 48000 Hz: 42480 Hz is resampled by UP / DOWN = 2000 / 1770 with a windowed-sinc
# lowpass at 21240 Hz (Kaiser, beta 9, 2 * HALF taps a phase, designed here once): flat to 19 kHz, images of 42480 Hz
# sampling (a 10 kHz tone's at 15520 Hz) below -80 dB
UP, DOWN, HALF = 2000, 1770, 28
# per phase, each tap's distance from the output instant, in input samples
_tau = (HALF - 1 - np.arange(2 * HALF)) + np.arange(UP)[:, None] / UP
TAPS = np.sinc(_tau) * np.i0(9 * np.sqrt(np.clip(1 - (_tau / HALF) ** 2, 0, None)))
TAPS /= TAPS.sum(1, keepdims=True)  # unit gain at DC in every phase


def resample(x, pos, n, ratio=1.0):
    """n samples at 48000 Hz from x (k, ch) at 42480 Hz and the position after them. pos counts 1/UP input samples
    from x[HALF - 1] (x keeps HALF - 1 samples of history before the first output and must reach HALF samples past
    the last one). ratio trims the step (clock following); 1 keeps it exact."""
    t = pos + DOWN * ratio * np.arange(n)
    # A trimmed step rounds each position to the nearest of the UP phases (within 1/4000 sample: a 10 kHz tone's
    # spurs at -79 dB, rising 6 dB an octave); interpolating between adjacent phases would remove them
    i, p = np.divmod(np.round(t).astype(np.int64), UP)
    # numpy gathers each block's windows, about 0.15 ms per 10 ms block on Windows (a C polyphase filter
    # such as scipy's upfirdn takes under 1 ms per second of audio)
    win = np.lib.stride_tricks.sliding_window_view(x, 2 * HALF, 0)[i]  # (n, ch, 2 * HALF)
    y = np.einsum('nk,nck->nc', TAPS[p], win)
    return y, pos + DOWN * ratio * n


class Wasapi:
    """Windows WASAPI shared mode through sounddevice (PortAudio): the stream's callback pulls one frame per call from
    `pull` (None: silence), so the device clock paces playback with nothing queued in between. The engine resamples
    42480 Hz to its mix rate (auto_convert, which PortAudio opens with the engine's better converter,
    SRC_DEFAULT_QUALITY); PortAudio reports about 23.5 ms of stream latency (two 10 ms engine periods). mode
    'exclusive' (WASAPI exclusive) opens the device itself at 48000 Hz, stereo, in 10 ms blocks, and resample()s the
    pulled frames to it: 12.7 ms on a Realtek laptop device (a device that does not take 48000 Hz raises OSError).
    Exclusive mode at 42480 Hz opens, but that device then plays at 48000 Hz; its blocks under 10 ms lose samples
    (256 at 48000 Hz plays 3.8 % slow, unflagged)."""

    buffer_ms, player = 25, None

    def __init__(self, channels, mode='shared', block=480):
        mac = sys.platform == 'darwin'  # macOS: the same stream on Core Audio's default output
        try:
            import sounddevice as sd
        except ImportError:
            if mac:
                raise
            raise SystemExit('--backend wasapi needs sounddevice: py -m pip install sounddevice')
        self.sd, self.pull, self.starved, self.chans = sd, None, 0, channels
        self.mode = mode != 'shared' and mode  # the tool's label
        dev = (
            None
            if mac
            else sd.query_hostapis(
                [h['name'] for h in sd.query_hostapis()].index('Windows WASAPI')
            )['default_output_device']
        )
        if mode == 'shared':
            self.rate = RATE
            self.s = sd.RawOutputStream(
                RATE,
                192,
                dev,
                channels,
                'int16',
                'low',
                None if mac else sd.WasapiSettings(auto_convert=True),
                callback=self.cb,
            )
        else:
            self.rate, self.src, self.pos = 48000, np.zeros((HALF - 1, channels)), 0
            try:
                self.s = sd.RawOutputStream(
                    self.rate,
                    block,
                    dev,
                    2,
                    'int16',
                    'low',
                    sd.WasapiSettings(exclusive=True),
                    callback=self.cb,
                )
            except sd.PortAudioError as e:
                raise OSError(e) from e
        self.lat, self.t_cb, self.late, self.gap = self.s.latency, None, 0, 0.0
        # a callback later than this left the device without samples: the device queue, at least two blocks
        self.limit = max(self.lat, 2 * block / self.rate) if mode != 'shared' else self.lat

    def cb(self, o, n, t, st):
        self.starved += st.output_underflow
        # a callback later than the device queue: the device ran dry (unflagged)
        now = time.perf_counter()
        if self.t_cb:
            self.late, self.gap = (
                self.late + (now - self.t_cb > self.limit),
                max(self.gap, now - self.t_cb),
            )
        if self.rate == RATE:
            x = self.pull and self.pull()
            o[:] = x or bytes(len(o))
            self.t_cb = x and now  # while playing
            return
        # the player's clock following (Live sets player; shared mode leaves the conversion to the engine)
        ratio = 1 + self.player.trim if self.player else 1.0
        # input samples the n output samples are filtered from
        need = int(round(self.pos + DOWN * ratio * (n - 1)) // UP) + 2 * HALF
        while len(self.src) < need and (x := self.pull and self.pull()):
            self.src = np.concatenate([self.src, np.frombuffer(x, '<i2').reshape(-1, self.chans)])
        if len(self.src) < need:
            # not playing (or the player stopped): silence, the resampler restarts
            o[:] = bytes(len(o))
            self.src, self.pos, self.t_cb = np.zeros((HALF - 1, self.chans)), 0, None
            return
        y, pos = resample(self.src, self.pos, n, ratio)
        k = int(pos // UP)  # input samples done with
        self.src, self.pos = self.src[k:], pos - k * UP
        # mono to both sides; the filter overshoots on sharp edges: saturate, a plain cast would wrap
        o[:] = np.clip(np.round(y[:, [0, -1]]), -32768, 32767).astype('<i2').tobytes()
        self.t_cb = now

    def start(self, pull):
        """The callback needs the interpreter lock within the device queue (23.5 ms): another thread holding it (the tool's
        screen) gives it up after the switch interval, 1 ms instead of 5 ms; on Windows the process runs above normal
        priority, so the port reader keeps up while other processes load every core."""
        self.pull = pull
        sys.setswitchinterval(0.001)
        if sys.platform == 'win32':
            k32 = ctypes.windll.kernel32
            k32.GetCurrentProcess.restype = ctypes.c_void_p
            k32.SetPriorityClass.argtypes = [ctypes.c_void_p, ctypes.c_uint32]
            k32.SetPriorityClass(k32.GetCurrentProcess(), 0x8000)  # ABOVE_NORMAL_PRIORITY_CLASS
        try:
            self.s.start()
        except self.sd.PortAudioError as e:  # an OSError, as for a device that does not open
            self.s.close()
            raise OSError(e) from e

    def status(self):
        return f' device={self.lat * 1000:.1f}ms{f"@{self.rate}" * (self.rate != RATE)} starved={self.starved} late={self.late} gap={self.gap * 1000:.0f}ms'

    def close(self):
        self.s.stop()
        self.s.close()


class Pipe:
    def __init__(self, cmd):
        self.p = subprocess.Popen(cmd, shell=True, stdin=subprocess.PIPE)

    def write(self, b):
        self.p.stdin.write(b)
        self.p.stdin.flush()

    def close(self):
        self.p.stdin.close()
        self.p.wait()


class Null:
    """No audio device: frames are taken at the frame rate and dropped."""

    def write(self, b):
        pass

    def close(self):
        pass


BACKEND = 'pulse' if sys.platform not in ('win32', 'darwin') else 'wasapi'

# --ipc (the tool's Play on PC): the standalone player's default. --backend wasapi-exclusive (46 ms chain instead of
# 57 ms, held under load in its own process) takes the output device while playing; when the device does not open
# exclusively, the child falls back to WASAPI shared.
IPC_BACKEND = BACKEND

BACKENDS = ('pulse', 'wasapi', 'wasapi-exclusive')


def open_out(chans=1, backend=BACKEND, pipe=None):
    return (
        Pipe(pipe)
        if pipe
        else Wasapi(chans)
        if backend == 'wasapi'
        else Wasapi(chans, 'exclusive')
        if backend == 'wasapi-exclusive'
        else Pulse(chans)
    )


class Live:
    """Jitter buffer and audio output, the output in a thread: feed it the records of any reader with add(), end it
    with close(). A pulled output (wasapi) is started here, in the creating thread: WASAPI fails to start from a
    thread that has not initialised COM, and a failed start raises to the caller. Usable from other tools (open_ensemble_tool.py plays through it on the port it already reads)."""

    def __init__(self, out, chans=(0,), buffer_ms=None, idle_ms=500, gap='reverse'):
        self.out = out or Null()
        self.player = Player(chans, buffer_ms or getattr(self.out, 'buffer_ms', 100), idle_ms, gap)
        self.lock, self.done, self.rt, self.rr = (
            threading.Lock(),
            threading.Event(),
            (time.monotonic(), 0),
            0.0,
        )
        # tap(frame): each played frame, called under the lock (the tool's spectrum)
        self.tap = None
        # the last second's arrivals: PC time less the burst's timestamp, s (their spread is the jitter to buffer)
        self.arr = collections.deque(maxlen=WINDOW)
        self.out.player = self.player  # wasapi-exclusive resamples by its ratio trim
        if hasattr(self.out, 'start'):  # wasapi pulls frames from its callback
            self.out.start(self.pull)
        self.th = threading.Thread(target=self.run, daemon=True)
        self.th.start()

    def add(self, h, p):
        if h.get('pcm') and h['crc_ok']:  # dropped-burst records carry no audio
            self.arr.append(time.perf_counter() - h['t_us'] / 1e6)
            with self.lock:
                self.player.add(
                    h['t_us'], h['nseg'], h['present'], np.frombuffer(p, '<i2').reshape(2, 192)
                )

    def next(self):
        x = self.player.frame()
        if self.tap:
            self.tap(x)
        return x

    def pull(self):
        """The next frame, None before playback."""
        with self.lock:
            return self.next().tobytes() if self.player.ready() else None

    def run(self):
        if hasattr(self.out, 'start'):
            return
        t_start, n = None, 0
        while not self.done.is_set():
            with self.lock:
                go = self.player.ready()
            if not go:
                time.sleep(0.005)
                continue
            now = time.monotonic()
            if t_start is None:
                t_start = now
            time.sleep(max(0, t_start + n * FRAME_US / 1e6 - now))
            with self.lock:
                x = self.next()
            self.out.write(x.tobytes())
            n += 1

    def rate(self):
        """Records a second, over the last second or more."""
        now, k = time.monotonic(), self.player.records
        if now - self.rt[0] >= 1:
            self.rr, self.rt = (k - self.rt[1]) / (now - self.rt[0]), (now, k)
        return self.rr

    def status(self):
        with self.lock:
            return self.player.status() + getattr(self.out, 'status', str)()

    def fields(self):
        """The figures Play on PC shows: the tool's panel, and the `# PLAY` line of --ipc (ms, frames, records/s)."""
        with self.lock:
            p, o = self.player, self.out
            return dict(
                backend=getattr(o, 'mode', None) or type(o).__name__,
                device=round(getattr(o, 'lat', 0) * 1000, 1),
                buffer=round(p.level() * FRAME_US / 1000 if p.play is not None else 0),
                rate=round(self.rate()),
                records=p.records,
                late=p.late,
                underruns=p.underruns,
                dry=p.underruns
                + getattr(o, 'late', 0),  # a late output callback: the device ran dry
                concealed=p.concealed[p.chans[0]],
                cuts=p.cuts,
                gap=round(getattr(o, 'gap', 0) * 1000),
                # ms from the 1st to the 99th percentile of the last second's arrivals
                spread=round((a[len(a) * 99 // 100] - a[len(a) // 100]) * 1000, 1)
                if (a := sorted(self.arr))
                else 0,
            )

    def close(self):
        self.done.set()
        self.th.join(1)
        self.out.close()


def acq_fix(s):
    """The commands for the reply to `chan` (`# OK acq ...`) of a board that is not locked or not hopping (it hears the
    bar on one channel only, every other burst): `lock` unless an acquisition already runs (req=2), `hop on` unless
    on. `lock` rather than `auto`, which stores auto=1: the board's stored settings stay as they are."""
    f = dict(w.split('=', 1) for w in s.split() if '=' in w)
    lock = f.get('lock') == '0' and f.get('req') != '2'
    return ['lock'] * lock + ['hop on'] * (f.get('hop') == '0')


def setup(a):
    """Commands sent at port open: tuning, then the PCM stream with records on (the receiver may hold records off);
    the board's carriers stay as they are unless --car is given, after the feed, since a feed sets the carriers."""
    return (
        [
            f'{k} {v}'
            for k, v in (('freq', a.freq), ('gain', a.gain), ('cen', a.cen))
            if v is not None
        ]
        + ['stats', 'chan', 'mode pcm', 'records on']
        + (feed_cmds(a.feed, True) if a.feed else [])
        + ([f'car {a.car}'] if a.car is not None else [])
        + a.cmd
        + ['start']
    )


def ask_feed():
    """Numbered feed prompt; Enter keeps the feed the board has."""
    for i, k in enumerate(FEEDS, 1):
        print(f'{i}: {FEEDS[k][0]}')
    n = input("feed number (Enter: keep the board's feed): ").strip()
    return list(FEEDS)[int(n) - 1] if n else None


def selftest():
    from open_ensemble_serial import PCM_HDR, PCM_MAGIC
    import zlib

    ramp = np.arange(192, dtype='<i2')
    raw = b'# t=1 busy=90\n'
    sent = []

    def rec(f, nseg, present, pcm):
        pay = pcm.tobytes()
        h = (PCM_MAGIC, f, 1000 + round(f * FRAME_US), 3000, nseg, present, 0, bytes(9), 20, 5773)
        return PCM_HDR.pack(*h, zlib.crc32(pay)) + pay

    # frames 0-59 L0 L1, frame 10 lost, frame 20 without L1, frames 30-32 silence (N = 0), frame 70 after a gap;
    # frame 7 followed and frame 8 preceded by a record of the other carrier without the stream (present 0)
    for f in [f for f in range(60) if f != 10] + [70]:
        pcm = np.stack([ramp + 100 * f, -ramp - 100 * f]).astype('<i2')
        nseg, present = (0, 0) if 30 <= f <= 32 else (14, 1 if f == 20 else 3)
        other = rec(f, 14, 0, -pcm)
        raw += other * (f == 8) + rec(f, nseg, present, pcm) + other * (f == 7)
        sent.append(pcm)
    c = setup(argparse.Namespace(freq=None, gain=None, cen=None, car=None, cmd=['lock'], feed=None))
    assert c.index('chan') < c.index('lock'), c
    acq = '# OK acq chan=right side=R by=header order=L alias=0 hop={} lead=500 blank=0 req={} lock={} auto=1 nvs=ok'
    assert acq_fix(acq.format(0, 0, 0)) == ['lock', 'hop on']
    assert acq_fix(acq.format(0, 0, 5773)) == ['hop on'] and acq_fix(acq.format(1, 0, 0)) == [
        'lock'
    ]
    assert acq_fix(acq.format(1, 0, 5773)) == []
    assert acq_fix(acq.format(1, 2, 0)) == []  # an acquisition already runs
    assert c.index('records on') < c.index('lock') < c.index('start') == len(c) - 1, c
    c = setup(argparse.Namespace(freq=None, gain=None, cen=None, car=None, cmd=[], feed='centre'))
    # carriers kept
    assert c.index('feed centre') < c.index('start') and not [
        x for x in c if x.startswith('car')
    ], c
    c = setup(argparse.Namespace(freq=None, gain=None, cen=None, car=4, cmd=[], feed='centre'))
    assert c.index('feed centre') < c.index('car 4') < c.index('start'), c
    p = Player((0, 1), buffer_ms=150)
    out, recs = [], list(records(bytearray(raw), lambda s: None, pcm=True))
    assert len(recs) == 62
    for h, pay in recs[:34]:
        p.add(h['t_us'], h['nseg'], h['present'], np.frombuffer(pay, '<i2').reshape(2, 192))
    assert p.ready() and p.play == 0 and p.level() == 33
    out += [p.frame() for _ in range(25)]
    for h, pay in recs[34:]:
        p.add(h['t_us'], h['nseg'], h['present'], np.frombuffer(pay, '<i2').reshape(2, 192))
    p.add(1000 + round(3 * FRAME_US), 14, 3, sent[3])  # late: frame 3 was played
    out += [p.frame() for _ in range(71 - 25 + UNDERRUN_RUN + 120)]
    y = np.concatenate(out)
    assert y.shape == (192 * len(out), 2) and p.played == len(out)
    fr = y.reshape(-1, 192, 2)
    # index 10 = frame 11
    assert np.array_equal(fr[5, :, 0], sent[5][0]) and np.array_equal(fr[11, :, 1], sent[10][1])
    assert np.array_equal(fr[7], sent[7].T) and np.array_equal(fr[8], sent[8].T) and p.records == 63
    # lost frame: frame 9 mirrored, then a crossfade
    assert np.array_equal(fr[10, :144, 0], (ramp + 900)[::-1][:144])
    assert np.array_equal(fr[20, :, 0], sent[19][0]) and not np.array_equal(
        fr[20, :, 1], sent[19][1]
    )
    assert not fr[30:33].any() and p.silence == 3  # N = 0: silence
    # 60-69 concealed into 70
    assert np.abs(fr[60:70, :, 0]).max() > 0 and np.array_equal(fr[70, :, 0], sent[59][0])
    # after the last frame: concealment, then silence
    assert p.underruns >= 1 and not fr[-10:].any()
    assert (
        p.late == 1 and p.concealed[0] == 1 + 10 + p.idle and p.concealed[1] == 2 + 10 + p.idle
    ), p.concealed
    # startup backlog: playback starts at the newest frames; a later backlog is skipped down to the buffer
    q = Player((0,), buffer_ms=100)
    for f in range(200):
        q.add(round(f * FRAME_US), 14, 1, sent[0])
        if f == 50:
            assert q.ready() and q.play == 51 - q.target
    q.frame()
    assert q.skipped == 200 - 51 and q.level() == q.target - 1
    for _ in range(q.level() + 5):  # the device clock overtakes the bar's
        q.frame()
    q.add(round(203 * FRAME_US), 14, 1, sent[1])  # newest frame, behind playback: re-anchored
    assert q.resync == 1 and q.late == 0 and q.level() == q.target
    # the output clock 0.5 % faster than the bar's (beyond the ratio trim's range), after a startup excess of 5 frames
    # (dropped at the first window): the level is held at the target by inserted frames; without them it runs dry
    # after 9 windows
    q = Player((0,), buffer_ms=20)
    for f in range(10 * WINDOW):
        q.add(round(f * FRAME_US), 14, 1, sent[0])
        if f == 9:
            assert q.ready() and q.level() == q.target == 4
        if f >= 14:
            q.frame()
            if f % 200 == 0:
                q.frame()
    assert q.underruns == 0 and q.late == 0 and q.level() >= 1 and q.drift > 0, (q.drift, q.level())
    # the bar's clock 0.5 % faster than the output (beyond the trim): dropped frames join through a concealed frame,
    # never a step
    sine = (
        (10000 * np.sin(2 * np.pi * 200 / RATE * np.arange(192 * 10 * WINDOW)))
        .astype('<i2')
        .reshape(-1, 192)
    )
    q, y = Player((0,), buffer_ms=20), []
    for f in range(10 * WINDOW):
        q.add(round(f * FRAME_US), 14, 1, np.stack([sine[f], sine[f]]))
        if q.ready() and f % 200:
            y.append(q.frame())
    d = np.abs(np.diff(np.concatenate(y)[:, 0].astype(int)))
    # 296: the sine's slope
    assert q.drift < 0 and q.cuts > 0 and d.max() < 2 * 296, (q.drift, q.cuts, d.max())
    full = np.full((192, 1), 32767, '<i2')
    # no wrap
    assert (
        conceal(full, full, 2, 'interp').min() > 0 and conceal(-full, -full, 2, 'reverse').max() < 0
    )

    # resample(): 1 kHz and 10 kHz sines keep their frequency, the 10 kHz tone's image (15520 Hz) is below -70 dB, the
    # passband is flat at 16 kHz; frame by frame (192 in, 480 out, as the exclusive callback) it equals one call on
    # the whole signal, after the filter's warm-up
    def sine(f, k=2 * RATE):
        return (10000 * np.sin(2 * np.pi * f / RATE * np.arange(k)))[:, None]

    def whole(x, ratio=1.0):
        n = int((len(x) - 2 * HALF) * UP / (DOWN * ratio))
        return resample(np.concatenate([np.zeros((HALF - 1, 1)), x]), 0, n, ratio)[0][:, 0]

    def db(y, f):  # level at f, dB re 10000 amplitude (Blackman window)
        w = np.blackman(len(y))
        a = np.abs(np.exp(-2j * np.pi * f / 48000 * np.arange(len(y))) @ (y * w)) / w.sum() * 2
        return 20 * np.log10(a / 1e4)

    for f in (1000, 10000):
        y = whole(sine(f))[HALF * 2 :]
        z = np.flatnonzero((y[:-1] < 0) & (y[1:] >= 0))
        z = z + y[z] / (y[z] - y[z + 1])  # rising zero crossings, interpolated
        hz = (len(z) - 1) * 48000 / (z[-1] - z[0])
        assert abs(hz - f) < 0.1, (f, hz)
    y = whole(sine(10000))[HALF * 2 :]
    assert db(y, 15520) < -70 and abs(db(y, 10000)) < 0.1, (db(y, 15520), db(y, 10000))
    assert abs(db(whole(sine(16000))[HALF * 2 :], 16000)) < 0.5
    # a trimmed ratio (clock following) rounds each position to one of the UP phases: no spur of the 10 kHz tone
    # (at 10002 Hz) above -70 dB (-79 dB; UP 200: -59 dB)
    y = whole(sine(10000), 1.0002)[HALF * 2 :]
    win = np.blackman(len(y))
    spec = 20 * np.log10(np.abs(np.fft.rfft(y * win)) / win.sum() * 2 / 1e4 + 1e-12)
    spur = spec[np.abs(np.fft.rfftfreq(len(y), 1 / 48000) - 10002) > 50].max()
    assert spur < -70, spur
    x = sine(1000, 192 * 221).astype('<i2')
    w = Wasapi.__new__(Wasapi)  # the exclusive callback without a device
    w.rate, w.chans, w.src, w.pos, w.t_cb = 48000, 1, np.zeros((HALF - 1, 1)), 0, None
    w.starved = w.late = w.gap = 0
    w.limit, frames = 1, iter(x.reshape(-1, 192))
    w.pull = lambda: (f := next(frames, None)) is not None and f.tobytes() or None
    blk, o, st = [], bytearray(480 * 4), argparse.Namespace(output_underflow=0)
    while w.cb(o, 480, None, st) or w.t_cb:
        blk.append(np.frombuffer(o, '<i2')[::2].copy())
    blk = np.concatenate(blk).astype(float)
    ref = np.round(whole(x.astype(float)))[: len(blk)]
    assert len(blk) > 47000 and np.abs(blk - ref)[2 * HALF :].max() <= 1, np.abs(blk - ref).max()
    # clock following through the exclusive callback: the bar's clock 150 ppm faster than the output's, then slower;
    # the ratio trim holds the level within 1 frame of the target, no frame inserted or dropped
    for off in (1.5e-4, -1.5e-4):
        q, f, lv = Player((0,), buffer_ms=18), 0, []
        w.src, w.pos, w.t_cb, w.player = np.zeros((HALF - 1, 1)), 0, None, q
        w.pull = lambda: q.ready() and q.frame().tobytes() or None
        for j in range(4000):  # 40 s of 10 ms callbacks
            while f * FRAME_US <= j * 1e4 * (1 + off):
                q.add(round(f * FRAME_US), 14, 1, sent[0])
                f += 1
            w.cb(o, 480, None, st)
            lv += [q.acc / q.nacc] if q.nacc == WINDOW - 1 else []
        assert q.cuts == q.drift == q.underruns == 0 and abs(lv[-1] - q.target) < 1, (
            off,
            q.cuts,
            lv,
        )
        assert q.ti * off > 0, (off, q.ti)
    # a pulled output is started in the thread that creates Live (WASAPI does not start from a thread without COM)
    pulled = Null()
    pulled.start = lambda pull: setattr(pulled, 'th', threading.get_ident())
    lv = Live(pulled)
    assert pulled.th == threading.get_ident()
    # arrival spread: 100 records read at the same instant whose bursts span 99 frames (the 1st to the 99th
    # percentile: 98); the clock is held so the adds' own duration does not enter
    h = dict(pcm=True, crc_ok=True, nseg=14, present=1)
    clock, time.perf_counter = time.perf_counter, lambda: 0.0
    try:
        for f in range(100):
            lv.add({**h, 't_us': round(f * FRAME_US)}, bytes(768))
    finally:
        time.perf_counter = clock
    lv.close()
    assert abs(lv.fields()['spread'] - 98 * FRAME_US / 1000) < 2, lv.fields()
    selftest_ipc(0, 0, [b'lock', b'hop on'])
    selftest_ipc(1, 5773, [])
    print(
        f'open_ensemble_play selftest OK ({len(out)} frames, {p.concealed} concealed, {p.silence} silence, '
        f'{p.underruns} underruns, {p.late} late; ipc)'
    )


def selftest_ipc(hop, lock, sent):
    """--ipc on a fake port and pipes for stdin and stdout: the setup commands reach the board, the board's lines and a
    record reach stdout with a `# PLAY` line, a stdin line reaches the board as a command after the setup, and stdin
    EOF ends the run at once with `records off`, the mode back and the port closed (the one record never started
    playback: its frame does not hold the run open); the cycle collector is off."""
    import io
    import os
    import zlib

    from open_ensemble_serial import PCM_HDR, PCM_MAGIC

    pay = bytes(768)
    acq = f'# OK acq chan=right hop={hop} req=0 lock={lock} auto=0 nvs=empty\n'.encode()
    rec = PCM_HDR.pack(PCM_MAGIC, 1, 1000, 3000, 14, 3, 0, bytes(9), 20, 5773, zlib.crc32(pay))
    rec += pay

    class Port:
        def __init__(self):
            self.rx, self.tx, self.closed = (
                bytearray(b'# OK dump=1 rec=0 mode=2\n# hello\n' + acq + rec),
                b'',
                False,
            )

        @property
        def in_waiting(self):
            return len(self.rx)

        def read(self, n):
            b = bytes(self.rx[:n])
            del self.rx[:n]
            time.sleep(0 if b else 0.01)
            return b

        def write(self, b):
            self.tx += b

        def close(self):
            self.closed = True

    port, (r, w), g = Port(), os.pipe(), globals()
    saved = g['open_port'], g['open_out'], sys.stdin, sys.stdout
    g['open_port'], g['open_out'] = lambda path: port, lambda *a: Null()
    stdin, stdout = io.TextIOWrapper(open(r, 'rb')), io.TextIOWrapper(io.BytesIO())
    sys.stdin, sys.stdout = stdin, stdout
    os.write(w, b'gain 60\n')
    threading.Timer(1.2, os.close, (w,)).start()  # EOF after the first status line
    t = time.monotonic()
    try:
        main(['--ipc', '--port', 'fake', '--backend', 'pulse', '--seconds', '5'])
    finally:
        g['open_port'], g['open_out'], sys.stdin, sys.stdout = saved
    o = stdout.buffer.getvalue()
    assert time.monotonic() - t < 3, time.monotonic() - t
    assert o.startswith(
        b'# OK dump=1 rec=0 mode=2\n# hello\n' + acq + rec + b'# PLAY backend=Null '
    ), o
    assert b' records=1 ' in o and b' dropped=0\n' in o, o
    setup = b'\nstats\n\nchan\n\nmode pcm\n\nrecords on\n\nstart\n'
    # the stdin command, and lock, hop on for an unlocked receiver (in either order: two threads)
    assert (
        port.tx.startswith(setup) and port.tx.endswith(b'records off\nmode sym\n') and port.closed
    ), port.tx
    assert sorted(port.tx[len(setup) : -len(b'records off\nmode sym\n')].splitlines()) == sorted(
        [b'gain 60'] + sent
    ), port.tx
    assert not gc.isenabled()  # the child runs without the cycle collector
    gc.enable()


def main(argv=None):
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument('--port', help='serial port (default: the ESP32-C5 USB-Serial-JTAG port)')
    ap.add_argument(
        '--feed',
        choices=FEEDS,
        help='feed to play, sent with `feed` (stored on the board); interactive '
        'without it: a numbered prompt',
    )
    ap.add_argument(
        '--file', help='replay a raw stream saved with --raw, at the pace of its timestamps'
    )
    ap.add_argument('--freq', type=int, help='tune (whole MHz)')
    ap.add_argument('--cen', type=int, help='channel centre above the LO, kHz')
    ap.add_argument('--gain', type=int)
    ap.add_argument(
        '--car',
        type=int,
        help='send `car N` (carrier setting, stored on the board); default: leave it',
    )
    ap.add_argument(
        '--cmd', action='append', default=[], help='extra firmware command (repeatable), e.g. lock'
    )
    ap.add_argument(
        '--seconds', type=float, default=0, help='stop after this long (0: until Ctrl-C)'
    )
    ap.add_argument('--raw', help='also save the raw byte stream')
    ap.add_argument(
        '--buffer',
        type=float,
        help='jitter buffer (mean level), ms (default 100, wasapi 25)',
    )
    ap.add_argument(
        '--idle', type=float, default=500, help='silence after this long without frames, ms'
    )
    ap.add_argument('--gap', choices=('repeat', 'zeros', 'reverse', 'interp'), default='reverse')
    ap.add_argument('--l1', action='store_true', help='play L1 instead of L0')
    ap.add_argument('--stereo', action='store_true', help='play L0 and L1')
    ap.add_argument(
        '--pipe',
        help='shell command that plays raw s16le 42480 Hz from stdin, instead of PulseAudio',
    )
    ap.add_argument(
        '--backend',
        choices=BACKENDS,
        help=f'audio output (default {BACKEND}); wasapi-exclusive takes the output device '
        'exclusively while playing: other programs are not heard',
    )
    ap.add_argument(
        '--tone',
        type=float,
        nargs='?',
        const=2,
        help='play 440 Hz for this long (default 2 s) and exit',
    )
    ap.add_argument(
        '--ipc',
        action='store_true',
        help="Play on PC's child: the board's stream and status to stdout, commands from stdin",
    )
    ap.add_argument('--selftest', action='store_true')
    a = ap.parse_args(argv)
    if a.selftest:
        return selftest()
    if not a.file and not a.tone:
        a.port = a.port or pick_port()
        a.feed = a.feed or (ask_feed() if sys.stdin.isatty() else None)
    chans = (0, 1) if a.stereo else (1,) if a.l1 else (0,)
    a.backend = a.backend or (IPC_BACKEND if a.ipc else BACKEND)
    fallback = a.ipc and a.backend == 'wasapi-exclusive' and BACKEND == 'wasapi'
    try:
        try:
            out = open_out(len(chans), a.backend, a.pipe)
            live = None if a.tone else Live(out, chans, a.buffer, a.idle, a.gap)
        except OSError:
            if not fallback:
                raise
            a.backend = BACKEND  # the device is held exclusively by another program: WASAPI shared
            out = open_out(len(chans), a.backend, a.pipe)
            live = None if a.tone else Live(out, chans, a.buffer, a.idle, a.gap)
    except (ImportError, OSError, SystemExit) as e:
        if not a.ipc:
            raise
        why = f'. Run: pip install {e.name}' if isinstance(e, ImportError) else f' ({e}).'
        sys.stdout.write(f'# PLAY WARN No sound output on this PC{why}\n')
        return 1
    # wasapi pulls frames from its callback
    status, pulled = getattr(out, 'status', str), hasattr(out, 'start')
    if a.tone:
        x = (
            8000 * np.sin(2 * np.pi * 440 / RATE * np.arange(192 * round(a.tone * 1e6 / FRAME_US)))
        ).astype('<i2')
        tone = [np.repeat(f[:, None], len(chans), 1).tobytes() for f in x.reshape(-1, 192)]
        if pulled:
            it = iter(tone)
            out.start(lambda: next(it, None))
            time.sleep(a.tone + 0.1)
        for f in tone * (not pulled):
            out.write(f)
        print(
            f'# TONE 440 Hz {len(x) / RATE:.2f} s via {a.pipe and "pipe" or a.backend}{status()}',
            file=sys.stderr,
        )
        return out.close()
    stop = threading.Event()
    raw = open(a.raw, 'wb') if a.raw else None
    acq0 = []  # the first `# OK acq` reply (to `chan`)
    rec0 = []  # the first `# OK` reply's fields (to `stats`): the settings before `mode pcm`, `records on`, `start`
    # --ipc: stdout chunks for the writer thread (bounded: a stalled reader of stdout costs output, never audio),
    # console commands from stdin
    outq, dropped, cmds = queue.Queue(4096), [0], queue.Queue()

    def emit(b):
        try:
            outq.put_nowait(b)
        except queue.Full:
            dropped[0] += 1

    def writer():
        try:
            for b in iter(outq.get, None):
                sys.stdout.buffer.write(b)
                sys.stdout.buffer.flush()
        except OSError:  # the tool is gone
            stop.set()

    def commands():
        for ln in sys.stdin.buffer:
            if ln.strip():
                cmds.put(ln.strip())
        stop.set()  # EOF: the tool ends Play on PC

    if a.ipc:
        # Python's cycle collector stops every thread for 12-27 ms at a time, longer than the output allows: the
        # objects made at start-up are moved out of its reach and it is switched off. The child makes no reference
        # cycles per record; any it makes stay in memory until it exits.
        gc.freeze()
        gc.disable()
        wt = threading.Thread(target=writer, daemon=True)
        wt.start()
        threading.Thread(target=commands, daemon=True).start()
        signal.signal(signal.SIGTERM, lambda *_: stop.set())

    def text(s):
        if not rec0 and s.startswith('# OK') and ' rec=' in s:
            rec0.append(dict(w.split('=', 1) for w in s.split() if '=' in w))
        if not acq0 and s.startswith('# OK acq'):
            acq0.append(s)
            for c in acq_fix(s):
                cmds.put(c.encode())
            if acq_fix(s):
                print(
                    '# WARN receiver was not locked and hopping; requested acquisition',
                    file=sys.stderr,
                    flush=True,
                )
        if not a.ipc and not s.startswith(('# t=', '# PROF')):
            print(s, file=sys.stderr, flush=True)

    def feed(chunk, buf, pace=None):
        if raw:
            raw.write(chunk)
        buf.extend(chunk)
        whole = bytes(buf) if a.ipc else b''
        for h, p in records(buf, text, pcm=True):
            if pace and h.get('pcm'):
                pace(h['t_us'])
            live.add(h, p)
        if len(whole) > len(buf):  # what records() consumed: whole lines and records
            emit(whole[: len(whole) - len(buf)])

    def send_cmds(ser):
        while not cmds.empty():
            ser.write(cmds.get() + b'\n')

    def reader():
        buf = bytearray()
        if a.ipc and sys.platform == 'win32':
            # the child reads the port at the highest priority short of real time, ahead of every busy process
            k32 = ctypes.windll.kernel32
            k32.GetCurrentThread.restype = ctypes.c_void_p
            k32.SetThreadPriority.argtypes = [ctypes.c_void_p, ctypes.c_int]
            k32.SetThreadPriority(k32.GetCurrentThread(), 15)  # THREAD_PRIORITY_TIME_CRITICAL
        if a.file:
            t0 = []

            def pace(t_us):  # replay at the recorded pace
                if not t0:
                    t0.append((t_us, time.monotonic()))
                time.sleep(max(0, t0[0][1] + (t_us - t0[0][0]) / 1e6 - time.monotonic()))

            with open(a.file, 'rb') as f:
                for chunk in iter(lambda: f.read(65536), b''):
                    # whole-file input makes records() quadratic
                    feed(chunk, buf, pace)
            return
        # the setup commands go out 50 ms apart while the port is read: unread, the host's buffer is full about 70 ms
        # after `records on` (13 kB) and the board drops writes, cutting records short
        ser, todo, t_cmd = open_port(a.port), setup(a), 0
        while not stop.is_set():
            if not todo:
                send_cmds(ser)
            elif time.monotonic() >= t_cmd:
                ser.write(b'\n' + todo.pop(0).encode() + b'\n')
                t_cmd = time.monotonic() + 0.05
            # read what is there: read(n) waits for n bytes or the timeout (100 ms chunks)
            feed(ser.read(ser.in_waiting or 1), buf)
        send_cmds(ser)
        f = rec0[0] if rec0 else {}  # `stop` would also end the board's own I2S playout (autoplay)
        mode = {'1': 'iq', '2': 'sym', '3': 'both', '6': 'sympcm'}.get(f.get('mode'))
        ser.write(
            b'stop\n' * (f.get('dump') == '0')
            + b'records off\n' * (f.get('rec') == '0')
            + (f'mode {mode}\n'.encode() if mode else b'')
        )
        ser.close()

    th = threading.Thread(target=reader, daemon=True)
    th.start()
    next_status, end = time.monotonic() + 1, time.monotonic() + a.seconds if a.seconds else None
    try:
        # after the reader: until the buffer has played out (a player that never started holds its frames)
        while not (end and time.monotonic() > end) and (
            th.is_alive() or live.player.play is not None and live.player.buf
        ):
            if time.monotonic() >= next_status:
                if a.ipc:
                    f = {**live.fields(), 'dropped': dropped[0]}
                    emit(('# PLAY ' + ' '.join(f'{k}={v}' for k, v in f.items()) + '\n').encode())
                else:
                    print(live.status(), file=sys.stderr, flush=True)
                next_status += 1
            time.sleep(0.01)
    except KeyboardInterrupt:
        pass
    stop.set()
    th.join(1)
    live.close()
    if a.ipc:
        emit(None)
        wt.join(1)
    else:
        print(live.status(), file=sys.stderr)


if __name__ == '__main__':
    main()
