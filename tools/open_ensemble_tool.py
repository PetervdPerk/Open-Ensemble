#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""Setup and status screen for an Open-Ensemble receiver on its USB serial port (Textual).

One screen: the feed this board plays, the bar it follows with a one-line link verdict (GOOD, WEAK, BAD), the
reception per channel, the board's DAC and playback on this PC with its level and spectrum. Find bar (f), Store (s),
Forget bar (c) and Play on PC (p) are buttons that show their state; a, i, h, + -, v, t, r, d, ? and q are in the
footer (h: output mode, 12-bit low latency or 16-bit with full layers two frames later, `hq on|off`; + or = or ] and
- or _ or [: the DAC's gain in 1 dB steps, `i2s gain <dB>`, -40 to +12; Store keeps both).

At connect it sends `records off` and `start` (status reports on, no packets), then polls `stats`, `chan` and `i2s`
every 5 s. Without --port it picks the ESP32-C5 USB serial port (303a:1001), asks if there are several, and waits
for one to be plugged in if there is none.

  open_ensemble_tool.py [--port PORT] [--log FILE]
  open_ensemble_tool.py --sim [normal|weak|nobar|lost|noboard|oldfw|hq]   (simulated board, no hardware)
  open_ensemble_tool.py --screenshot docs/img/tool-80x24.svg [--size 80x24] [--sim SCENARIO]
  open_ensemble_tool.py --selftest
--log FILE appends every line from the board and every command sent (`> cmd`) with the PC time, and turns on the
board's per-burst trace (`trace on`, `trace off` on quit).
Needs textual and pyserial; Play on PC and the spectrum need numpy (see tools/README.md).
"""

import argparse
import datetime
import gc
import math
import os
import queue
import random
import re
import subprocess
import sys
import threading
import time
import zlib
from collections import deque
from dataclasses import dataclass, field, replace

from open_ensemble_serial import (
    FEEDS,
    PCM_BYTES,
    PCM_HDR,
    PCM_MAGIC,
    c5_ports,
    feed_cmds,
    open_port,
    pick_port,
    records,
)

try:
    import numpy as np
except ImportError:
    np = None


def load_player():
    """The player module, or None and the status line saying what to install (it needs numpy)."""
    try:
        import open_ensemble_play

        return open_ensemble_play, None
    except ImportError as e:
        return None, f'ERROR Play on PC needs {e.name}. Run: pip install {e.name}'


play, PLAY_ERR = load_player()

INIT = ['records off', 'start', 'feed list', 'stats', 'chan', 'i2s']
# forget bar: erase the stored header and channel pair, then search again and store
CLEAR = ['forget', 'auto']
# `# OK acq chan=` -> feed key
CHAN_FEED = {'left': 'left-front', 'right': 'right-front', 'bass': 'sub'}
POLL_S, REPLY_S, HOP_STALE_S, HIST_S = 5, 2, 3, 120
# spectrum bar rate (30 Hz cost about 7 % of a core here, 20 Hz about 2 % more than 10 Hz)
SPEC_HZ = 20
BLOCKS = ' ▁▂▃▄▅▆▇█'
SHORT = {
    'centre': 'Centre (mono)',
    'left-front': 'Left front',
    'left-side': 'Left side',
    'left-top': 'Left top (ceiling)',
    'sub': 'Subwoofer',
    'right-front': 'Right front',
    'right-side': 'Right side',
    'right-top': 'Right top (ceiling)',
}
BY = {
    'header': 'from the header',
    'order': 'from the learned order',
    'learned': 'set by hand',
    'none': 'no sound yet',
    'undecided': 'not decided yet',
}
# the verdicts that get better only after 10 s
RANK = {'GOOD': 0, 'WEAK': 1, 'DISTURBED': 2, 'BAD': 3}
NEVER = re.compile(
    r'(?i:acquisition|\bacq\b|\bhwm\b|\bNVS\b|\breq\b|alias|conceal|underrun|resync)|# [A-Z]'
)

# ---- parser (pure functions) ----


def kv(line):
    return dict(re.findall(r'(\w+)=(\S+)', line))


def delta(new, old):
    """Counter difference; a counter that went back restarted (new hop schedule, reboot)."""
    return None if old is None else new - old if new >= old else new


def spark(values, width):
    v = list(values)[-width:] if width > 0 else []
    top = max(v, default=0) or 1
    return ''.join(BLOCKS[min(8, round(x * 8 / top))] for x in v)


def mhz(m):
    return f'{m}.35' if m else '-'


def last(d, n):
    return list(d)[-n:]


# ---- model ----


@dataclass
class State:
    req: int = None  # 0 not searching, 1 or 2 searching (from `# OK acq`)
    lock: int = 0  # MHz of the channel the bar was found on, 0 none
    pair: tuple = (0, 0)  # MHz of the two channels
    hop_t: float = None  # time of the last `# HOP` line
    search_t: float = None  # the current search started
    found_t: float = None
    lost_t: float = None  # `# LOST`, until the next `# LOCK`
    nolock: bool = False
    alias_n: int = None  # reflections corrected so far, and one since the bar was found
    alias_seen: bool = False
    side: str = '-'
    side_by: str = ''
    chan: str = ''
    feed: str = ''  # the board's feed (`# OK feed=`, `stats feed=`)
    feed_ok: bool = None  # firmware answered `feed list`
    have: int = 0  # halves of the constant header bits known: bit 0 L, bit 1 U
    ids: dict = field(default_factory=dict)
    auto: bool = None  # search at boot and store a verified pair
    count: int = None  # stores so far (`count=`)
    stored: tuple = None  # pair at the last store seen
    # `store` sent: its reply shows the stored pair (an unchanged pair keeps the count)
    storing: bool = False
    clear_t: float = None  # Forget bar sent
    clear_pair: bool = False  # a `# PAIR` since
    clear_s: float = None  # seconds from it to the first hop after that `# PAIR`
    cen: str = ''
    off: str = ''
    pc: str = ''  # PC playback: the status line when there is no sound
    uptime: int = None
    gain: tuple = (None, None)
    # per channel % busy with Wi-Fi, from a `busy=` field in `# HOP` (not yet sent by the firmware)
    busy: tuple = None
    i2s: bool = None
    fps: int = None
    dump: bool = None
    autoplay: bool = None  # from `stats` (autoplay=), else what this tool last sent
    # full-layer mode, from `stats` or `# OK hq=` (hq=), else what this tool last sent
    hq: bool = None
    dac_gain: int = None  # the board DAC's gain, dB, from `# OK i2s=` (gain=)
    gone: bool = False  # no board on the port
    event: str = ''  # the last event in plain words
    # fmt: off
    raw: dict = field(default_factory=lambda: dict(
        hit=(None, None), hops=None, frames=None, conceal=None, under=None, late=None, resync=None,
        silence=None, interp=None, hdrok=None, hdrfix=None, hdrfail=None, hqdue=None, hq2=None))
    hist: dict = field(default_factory=lambda: {k: deque(maxlen=HIST_S) for k in (
        'a', 'b', 'hops', 'conceal', 'under', 'pcmiss', 'pcdry', 'hdrfail', 'hqdue', 'hq2')})
    total: dict = field(default_factory=lambda: dict(
        a=0, b=0, conceal=0, frames=0, under=0, late=0, resync=0, silence=0, interp=0, hdrok=0,
        hdrfix=0, hdrfail=0, hqdue=0, hq2=0))
    # fmt: on

    def restart_counts(self):
        """A new audio source: the error counts and their windows start from zero, and the board's next report of each
        running counter is its new baseline (the board counts since boot)."""
        new = State()
        self.raw, self.hist, self.total = new.raw, new.hist, new.total

    def state(self, now):
        """The state word on screen."""
        if self.gone:
            return 'NO BOARD'
        if self.hop_t is not None and now - self.hop_t < HOP_STALE_S:
            return 'FOLLOWING'
        if self.lock:
            return 'FOUND THE BAR'
        if self.lost_t is not None:
            return 'LOST THE BAR'
        if self.req in (1, 2):
            return 'NO BAR HEARD' if self.nolock or self.searching(now) >= 30 else 'SEARCHING'
        return 'NOT SEARCHING'

    def searching(self, now):
        return now - self.search_t if self.search_t is not None else 0

    def bar(self):
        """The constant header bits the board learned, per carrier."""
        h = [self.ids[k] for i, k in enumerate('LU') if self.have >> i & 1 and k in self.ids]
        return ' / '.join(h) or 'none yet'

    def saved(self):
        if not self.count or self.pair == (0, 0):
            return False
        if self.stored is None:
            # What is stored when the tool connects is unknown until the next store; a board set to store
            # by itself stores each verified pair within seconds, so it counts as saved (exact only with a firmware field)
            return bool(self.auto)
        return self.stored == self.pair

    def missed(self, i, n=10):
        """Share of channel i's bursts missed over the last n seconds: hops cover both channels, half each."""
        hops, hits = sum(last(self.hist['hops'], n)), sum(last(self.hist['ab'[i]], n))
        return None if not hops else max(0.0, 1 - hits / (hops / 2))

    def word(self, i, now):
        """OK, WEAK, BAD or - for channel i."""
        if self.state(now) != 'FOLLOWING' or not self.pair[i] or not self.hist['hops']:
            return '-'
        m = self.missed(i)
        return (
            'BAD'
            if m is None or m > 0.05 or not self.hist['ab'[i]][-1]
            else 'WEAK'
            if m >= 0.01
            else 'OK'
        )

    def missed_min(self):
        """Missed frames in the last minute: the board DAC's when it is on, else this PC's."""
        return sum(last(self.hist['conceal' if self.i2s else 'pcmiss'], 60))

    def hdr_min(self, now):
        """Burst headers that failed their check in the last minute (from the `stats` poll, every 5 s), None before
        the board reported them twice (firmware without the header checks never does)."""
        h = self.hist['hdrfail']
        return sum(d for t, d in h if now - t < 60) if h else None

    def refined(self, now):
        """Full-layer mode: % of the frames with layer 2 due in the last minute that layer 2 refined (`# I2S` hqdue,
        hq2), None before any was due."""
        due = sum(d for t, d in self.hist['hqdue'] if now - t < 60)
        return (
            round(100 * sum(d for t, d in self.hist['hq2'] if now - t < 60) / due) if due else None
        )

    def mode(self, now):
        """The output mode on screen and its style class: 12-bit (default), 16-bit (full layers), or unknown."""
        if self.gone or self.hq is None:
            return '-' if self.gone else 'unknown yet', '-unknown'
        if not self.hq:
            return '12-bit, low latency', '-lo'
        r = self.refined(now)
        return f'16-bit, +9 ms, refined {"-" if r is None else r} %', '-hq'

    def dry_min(self):
        return sum(last(self.hist['under'], 60)) + sum(last(self.hist['pcdry'], 60))


def verdict(st, now):
    """(word, reason) for `Link:`, before the hysteresis."""
    s = st.state(now)
    if s == 'NO BOARD':
        return 'NO BOARD', 'nothing on USB'
    if s == 'LOST THE BAR':
        ago = now - st.lost_t
        return ('BAD' if ago >= 5 else 'SEARCHING'), f'lost the bar {ago:.0f} s ago'
    if s == 'NO BAR HEARD':
        return 'BAD', f'no bar found for {st.searching(now):.0f} s'
    if s == 'SEARCHING':
        return 'SEARCHING', f'{st.searching(now):.0f} s'
    if s == 'NOT SEARCHING':
        return 'OFF', 'press f to find the bar'
    dry = st.dry_min()
    if dry:
        return 'BAD', f'audio ran dry {dry} time{"s" if dry != 1 else ""} this minute'
    ch = [
        (i, st.missed(i))
        for i in (0, 1)
        if s == 'FOLLOWING' and st.pair[i] and st.missed(i) is not None
    ]
    bad = [(i, m) for i, m in ch if m > 0.05]
    weak = [(i, m) for i, m in ch if 0.01 <= m <= 0.05]
    # the firmware has no per-channel Wi-Fi busy figure yet: DISTURBED shows only once `# HOP` carries busy=
    busy = [
        (i, st.busy[i]) for i, m in bad + weak if st.busy and i < len(st.busy) and st.busy[i] >= 10
    ]
    if busy:
        i, b = busy[0]
        return 'DISTURBED', f'{mhz(st.pair[i])} MHz busy with Wi-Fi {b} %'
    if bad:
        i, m = bad[0]
        return 'BAD', f'{mhz(st.pair[i])} MHz misses {m * 100:.1f} % of bursts'
    if weak:
        i, m = weak[0]
        return 'WEAK', f'{mhz(st.pair[i])} MHz misses {m * 100:.1f} % of bursts'
    mm = st.missed_min()
    if mm > 1:
        return 'WEAK', f'{mm} missed frames per minute'
    if s == 'FOUND THE BAR':
        if not st.pair[1] and st.found_t is not None and now - st.found_t >= 10:
            return 'WEAK', 'second channel missing'
        return 'SEARCHING', (
            'found the bar, second channel next' if not st.pair[1] else 'found the bar'
        )
    return 'GOOD', ''


class Verdict:
    """Gets worse at once, better only after 10 s at the better level."""

    def __init__(self):
        self.word, self.reason, self.better_t = None, '', None

    def update(self, word, reason, now):
        """The previous word when the shown word changed, else None."""
        old = self.word
        if old in RANK and word in RANK and RANK[word] < RANK[old]:
            self.better_t = now if self.better_t is None else self.better_t
            if now - self.better_t < 10:
                return None
        self.better_t = None
        self.word, self.reason = word, reason
        return old if old != word else None

    def line(self):
        return f'Link: {self.word}' + (f', {self.reason}' if self.reason else '')


def event_words(tag, w, f):
    """The last event in plain words (Bar `Last`)."""
    side = {'L': 'left', 'R': 'right'}.get(f.get('side'), 'not decided yet')
    return {
        'LOCK': f'found the bar on {w[2] if len(w) > 2 else "-"} MHz',
        'PAIR': f'channels {" + ".join(w[2:4])} MHz',
        'SIDE': f'side decided: {side}',
        'REPAIR': 'a weak channel, checking it' if 'held' in w else 'replaced a weak channel',
        'LOST': 'lost the bar',
        'NOLOCK': 'no bar heard',
        'LEARN': 'learned the header bits',
        'CONFIRM': 'confirmed the channels',
        'ALIAS': 'found a reflection, corrected',
    }.get(tag, '')


def parse(st, line, now):
    """Fold one status line into st."""
    w, f = line.split(), kv(line)
    if len(w) < 2 or w[0] != '#':
        return
    tag = w[1]
    if f.get('alias', '').isdigit():
        n = int(f['alias'])
        st.alias_seen |= st.alias_n is not None and n > st.alias_n and bool(st.lock)
        st.alias_n = n
    if tag == 'OK' and len(w) > 2 and w[2] == 'acq':
        st.chan, st.side, st.req, lock = f['chan'], f['side'], int(f['req']), int(f['lock'])
        st.found_t = st.found_t if st.lock or not lock else now
        st.lock = lock
        st.hop_t = st.hop_t if st.lock else None
        st.search_t = (
            None if st.req == 0 or st.lock else st.search_t if st.search_t is not None else now
        )
        st.have, st.pair = int(f['have']), tuple(int(x) for x in f['pair'].split(','))
        st.ids, st.auto, st.side_by = (
            {k: f[k] for k in 'LU'},
            f['auto'] == '1',
            f.get('by', st.side_by),
        )
        st.cen, st.off = f.get('cen', ''), f.get('off', '')
        count = int(f['count'])
        # A store writes the pair the board has then, so a higher count marks the current pair stored; what
        # is stored when the tool connects is unknown until the next store (exact only with a firmware field)
        if st.count is not None and count > st.count or not count or st.storing:
            st.stored, st.storing = st.pair if count else (0, 0), False
        st.count = count
    elif tag == 'OK' and 'i2s' in f:
        st.i2s = f['i2s'] == '1'
        st.hq = f['hq'] == '1' if 'hq' in f else st.hq
        st.dac_gain = int(f['gain']) if 'gain' in f else st.dac_gain
        st.fps = st.fps if st.i2s else None
    elif tag == 'OK' and 'dump' in f:
        st.dump = f['dump'] == '1'
        st.feed = f['feed'] if f.get('feed') in FEEDS else st.feed
        st.autoplay = f['autoplay'] == '1' if 'autoplay' in f else st.autoplay
        st.hq = f['hq'] == '1' if 'hq' in f else st.hq
        for k in ('hdrok', 'hdrfix', 'hdrfail'):
            # header checks: passed as received, corrected, failed
            if k in f:
                d = delta(int(f[k]), st.raw[k])
                st.raw[k] = int(f[k])
                if d is not None:
                    st.total[k] += d
                    if k == 'hdrfail':
                        st.hist[k].append((now, d))
    elif tag == 'OK' and 'autoplay' in f:
        st.autoplay = f['autoplay'] == '1'
    elif tag == 'OK' and 'hq' in f:
        st.hq = f['hq'] == '1'
    elif tag == 'OK' and len(w) > 2 and w[2].startswith('feed'):
        st.feed_ok = True
        st.feed = f['feed'] if f.get('feed') in FEEDS else st.feed
    elif tag == 'ERR' and len(w) > 2 and w[2] == 'feed':
        st.feed_ok = False if w[3:4] == ['list'] else st.feed_ok
    elif tag.startswith('t='):
        st.uptime = int(f['t'])
        st.gain = (int(f['gaina']), int(f['gainb']))
    elif tag == 'HOP' and 'hit' in f:
        st.hop_t = now
        hit = tuple(int(x) for x in f['hit'].split(','))
        for k, n, o in zip('ab', hit, st.raw['hit']):
            d = delta(n, o)
            if d is not None:
                st.hist[k].append(d)
                st.total[k] += d
        st.raw['hit'] = hit
        d = delta(int(f.get('hops', 0)), st.raw['hops'])
        st.raw['hops'] = int(f.get('hops', 0))
        if d is not None:
            st.hist['hops'].append(d)
        st.busy = tuple(int(x) for x in f['busy'].split(',')) if 'busy' in f else st.busy
    elif tag == 'I2S' and 'frames' in f:
        st.i2s = True
        st.hq = f['hq'] == '1' if 'hq' in f else st.hq
        for k in (
            'frames',
            'conceal',
            'under',
            'late',
            'resync',
            'silence',
            'interp',
            'hqdue',
            'hq2',
        ):
            if k not in f:
                continue
            d = delta(int(f[k]), st.raw[k])
            st.raw[k] = int(f[k])
            if d is not None:
                st.total[k] += d
                if k == 'frames':
                    st.fps = d
                if k in ('conceal', 'under'):
                    st.hist[k].append(d)
                if k in ('hqdue', 'hq2'):
                    st.hist[k].append((now, d))
    elif tag in ('LOCK', 'PAIR', 'SIDE', 'REPAIR', 'LOST', 'NOLOCK', 'LEARN', 'CONFIRM', 'ALIAS'):
        st.event = event_words(tag, w, f) or st.event
        if tag in ('LOCK', 'PAIR'):
            st.found_t = now if not st.lock else st.found_t
            st.lock, st.lost_t, st.search_t, st.nolock = int(float(w[2])), None, None, False
            st.alias_seen = st.alias_seen and tag == 'PAIR'
            if tag == 'PAIR':
                st.pair = (int(float(w[2])), int(float(w[3])))
        elif tag == 'SIDE':
            st.side = f.get('side', st.side)
            st.side_by = f.get('by', st.side_by)
        elif tag == 'LOST':
            st.lock, st.hop_t, st.lost_t, st.search_t = 0, None, now, now
        elif tag == 'NOLOCK':
            st.nolock = True
        elif tag == 'ALIAS':
            st.alias_seen = bool(st.lock)
        elif tag == 'LEARN':
            st.ids[w[2]], st.have = w[3], st.have | 1 << 'LU'.index(w[2])
    if st.clear_t is not None and st.clear_s is None:
        st.clear_pair |= tag == 'PAIR'
        st.clear_s = now - st.clear_t if st.clear_pair and tag == 'HOP' else None


# ---- simulated board ----


class SimPort:
    """Fake serial port: a board that boots into autoplay, finds the bar, stores the bar's channel pair and header,
    finds its side and follows both channels; after `forget` and `auto` it learns the header bits again and stores the new
    pair 6 s after finding it.
    Scenarios: normal, weak (one channel misses 2 %, then 8 % of bursts
    and a burst header fails its check about once in 3 s), nobar (never finds the bar), lost (loses it
    every 30 s, finds it 3 s later), noboard (unplugged 5 s after start for 10 s), oldfw (no `feed`), hq (boots in the
    full-layer mode, layer 2 refines 45 % of the frames it is due for)."""

    SCENARIOS = ('normal', 'weak', 'nobar', 'lost', 'noboard', 'oldfw', 'hq')

    def __init__(self, scenario='normal', clock=time.monotonic):
        self.scen, self.clock = scenario, clock
        self.rnd, self.out, self.t0 = random.Random(1), bytearray(), clock()
        self.nrnd = np.random.default_rng(1) if np is not None else None
        self.chan, self.i2s, self.have, self.last, self.auto, self.count, self.pend = 'left', True, 3, 0, 1, 4, False  # fmt: skip
        self.feed, self.autoplay, self.rec, self.rec_t, self.pcm_n = 'left-front', 1, False, 0, 0
        self.hq, self.hqc = int(scenario == 'hq'), [0, 0, 0]  # hqdue, hq2, hq3
        self.gain = 0
        self.boot()

    def boot(self):
        self.lock_t, self.req, self.started, self.nolock = self.clock(), 2, True, False
        self.ev, self.hops, self.hit, self.frames, self.conceal, self.hop0 = 0, 0, [0, 0], 0, 0, None  # fmt: skip
        # headers passed as received, corrected, failed
        self.hdr, self.hrnd = [0, 0, 0], random.Random(2)
        self.say(
            '# Open-Ensemble ready: rate=20 MS/s ring=262144 slot=65536 heap=120000 lp=12000 dma=40000 pcm=1 i2s=0'
        )

    def unplugged(self):
        return self.scen == 'noboard' and 5 <= self.clock() - self.t0 < 15

    def say(self, s):
        self.out += (s + '\n').encode()

    def acq(self):
        side = '-LR'[self.ev >= 3 and 1 + (self.chan == 'right')]
        pair = (
            ((5773, 5849) if self.chan != 'right' else (5809, 5801))
            if self.ev >= 2 or self.have == 3 and not self.pend
            else (0, 0)
        )
        lock = pair[0] if self.ev >= 1 else 0
        by = 'header' if self.ev >= 3 else '-'
        self.say(
            f'# OK acq chan={self.chan} side={side} by={by} order=- alias=0 hop=1 lead=600 blank=50 req={self.req} '
            f'lock={lock} auto={self.auto} have={self.have} L={"a1b2c3d4e5" if self.have & 1 else "0" * 10} '
            f'U={"a1b2c3d4e6" if self.have & 2 else "0" * 10} pair={pair[0]},{pair[1]} cen=349,351 off=-1200 count={self.count}'
        )

    def stats(self):
        feed = '' if self.scen == 'oldfw' else f' feed={self.feed} autoplay={self.autoplay}'
        feed += '' if self.scen == 'oldfw' else f' hq={self.hq}'
        self.say(
            f'# OK freq=5773 gain=58 lane=0 thr=8 rate=20 nf=12 seen={self.hops} dumped={self.hops} dropped=0 '
            f'overruns=0 cut=0 usb_Bps=900 dump={int(self.started)} rec=0 mode=4 car=1 cen=350 heap=120000 '
            'agc=1 target=54 gmax=82 cal=1 cal_us=900 dcgen=3 restale=0 tf=0 lp=12000 dmafree=40000 '
            f'dmabig=30000 nvs=400 norec=0 rshort=0 rstruct=0 offgrid=0 alias=0 repair=0{feed} layers=1 lay=0 '
            f'nolay=0 layskip=0 hdrok={self.hdr[0]} hdrfix={self.hdr[1]} hdrfail={self.hdr[2]}'
        )

    def i2s_line(self):
        self.say(
            f'# OK i2s={int(self.i2s)} src={"l1" if self.chan == "bass" else "l0"} cap=8 target=1 auto=1 trim=12 '
            f'mclk=10874880 err=3 frames={self.frames} conceal={self.conceal} silence=0 under=0 late=0 '
            f'resync=1 outl=0 patched=0 gain={self.gain} pins=4,5,6'
        )

    def group(self, chan):
        """Move to the left or right group's channels: a new group is found again."""
        if (chan == 'right') != (self.chan == 'right') and self.ev >= 3:
            self.lock_t, self.ev = self.clock() - 1, 0
        self.chan = chan

    def write(self, b):
        for c in b.decode().split('\n'):
            c = c.strip()
            if c in ('hq', 'hq on', 'hq off') and self.scen != 'oldfw':
                self.hq = {'hq on': 1, 'hq off': 0}.get(c, self.hq)
                self.say(f'# OK hq={self.hq}')
            elif c in (
                'stats',
                'start',
                'stop',
                'records off',
                'records on',
                'autoplay on',
                'autoplay off',
                'mode pcm',
            ):
                self.started = {'start': True, 'stop': False}.get(c, self.started)
                self.rec = {'records on': True, 'records off': False}.get(c, self.rec)
                self.rec_t = self.clock() if c == 'records on' else self.rec_t
                self.autoplay = {'autoplay on': 1, 'autoplay off': 0}.get(c, self.autoplay)
                self.stats()
            elif c in ('chan', 'store', 'lock', 'forget', 'auto') or c in (
                'chan left',
                'chan right',
                'chan bass',
            ):
                if c.startswith('chan '):
                    self.group(c[5:])
                elif c in ('lock', 'auto'):
                    self.lock_t, self.req, self.ev = self.clock(), 2, 0
                    if c == 'auto':
                        self.auto, self.count, self.pend = 1, self.count + 1, not self.have
                elif c == 'forget':
                    self.req, self.ev, self.have, self.auto, self.count = 0, 0, 0, 0, 0
                elif c == 'store':
                    self.count += 1
                self.acq()
            elif c.startswith('feed ') and self.scen != 'oldfw':
                k = c[5:]
                if k == 'list':
                    self.say(
                        f'# OK feed list={",".join(list(FEEDS)[1:] + ["centre"])} default=centre'
                    )
                elif k in FEEDS:
                    self.feed = k
                    self.group(
                        'bass'
                        if k == 'sub'
                        else 'right'
                        if k == 'centre' or k.startswith('right')
                        else 'left'
                    )
                    self.say(f'# OK feed={k} stream=L car=1')
                else:
                    self.say(f'# ERR {c}')
            elif c in ('i2s', 'i2s on', 'i2s off'):
                self.i2s = c != 'i2s off' if c != 'i2s' else self.i2s
                self.i2s_line()
            elif c.startswith('i2s gain ') and -40 <= int(c[9:]) <= 12:
                self.gain = int(c[9:])
                self.i2s_line()
            elif c == 'restart':
                self.boot()
            elif c and c != 'download':
                self.say(f'# ERR {c}')
        return len(b)

    def pcm(self):
        """One PCM record: 100 Hz and 1 kHz over noise, about -20 dBFS (zeros without numpy)."""
        self.pcm_n += 1
        if np is not None:
            t = (self.pcm_n * 192 + np.arange(192)) / 42480
            x = (
                3000 * np.sin(2 * np.pi * 100 * t)
                + 3000 * np.sin(2 * np.pi * 1000 * t)
                + self.nrnd.normal(0, 600, 192)
            )
            p = np.tile(x.astype('<i2'), 2).tobytes()
        else:
            p = bytes(PCM_BYTES)
        self.out += (
            PCM_HDR.pack(
                PCM_MAGIC,
                self.pcm_n,
                round(self.pcm_n * 4520),
                3000,
                14,
                3,
                0,
                bytes(9),
                20,
                5773,
                zlib.crc32(p),
            )
            + p
        )

    def read(self, n=4096):
        if self.unplugged():
            raise OSError('simulated board unplugged')
        now = self.clock()
        dt = now - self.lock_t
        r = self.chan == 'right'
        a, b, o, sd = (5809, 5801, 5773, 'R') if r else (5773, 5849, 5809, 'L')
        steps = [
            (1.5, f'# LOCK {a}.35 ms=1500 stream=L audio=1 off=-1200'),
            (2.5, f'# PAIR {a}.35 {b}.35 ms=2500 cen=349,351'),
            (
                3.5,
                f'# SIDE {a}.35 other={o}.35 dt=-118 side={sd} order=- want={sd} audio=6,0 hdr={sd} by=header',
            ),
        ]
        while self.scen != 'nobar' and self.req == 2 and self.ev < 3 and dt >= steps[self.ev][0]:
            self.say(steps[self.ev][1])
            if self.ev < 2 and not self.have >> self.ev & 1:
                self.say(f'# LEARN {"LU"[self.ev]} a1b2c3d4e{5 + self.ev}')
                self.have |= 1 << self.ev
            self.ev += 1
            self.hop0 = now if self.ev == 3 else self.hop0
        if self.scen == 'nobar' and self.req == 2 and not self.nolock and dt >= 30:
            self.say('# NOLOCK ms=30000')
            self.nolock = True
        if self.scen == 'lost' and self.ev >= 3 and now - self.hop0 >= 30:
            self.say(f'# LOST {a}.35')
            self.ev, self.lock_t = 0, now + 1.5  # found again 3 s later
        if self.pend and self.ev >= 3 and dt >= 6:
            self.count, self.pend = self.count + 1, False
        hop = self.ev >= 3
        while self.started and now - self.last >= 1:
            self.last = now if now - self.last > 2 else self.last + 1
            ga, gb = 58 + self.rnd.randint(-1, 1), 61 + self.rnd.randint(-1, 1)
            self.say(
                f'# t={int(now - self.t0)} freq=5773 gain={ga} lane=0 thr=8 nf=12 seen={self.hops} '
                f'dumped={self.hops} dropped=0 overruns=0 cut=0 usb_Bps=900 mode=4 car=1 sym=0 busy=41 dem=30 '
                f'gate=5 agc=1 agcs=0 pk=5 rms=54 dc=1,-2 tf=0 hopb={5849 * hop} gaina={ga} gainb={gb} '
                'lanea=0 laneb=0 norec=0 nol0=0 rshort=0 rstruct=0 offgrid=0 alias=0 recskip=0 sayskip=0 heap=120000'
            )
            if hop:
                self.hops += 221
                hb = 110 if self.scen != 'weak' else 108 if now - self.hop0 < 20 else 101
                self.hit = [self.hit[0] + 110 - self.rnd.choice((0, 0, 0, 0, 1)), self.hit[1] + hb]
                fail = self.scen == 'weak' and now - self.hop0 >= 20 and self.hrnd.random() < 0.3
                fix = self.hrnd.random() < 0.1
                self.hdr = [self.hdr[0] + 110 - fix - fail, self.hdr[1] + fix, self.hdr[2] + fail]
                self.say(
                    f'# HOP hops={self.hops} hit={self.hit[0]},{self.hit[1]} miss={self.hops - sum(self.hit)} '
                    'late=0 lo_us=41 max=88 lead=600 blank=50'
                )
                if self.i2s:
                    self.frames += 221
                    if self.hq:
                        self.hqc = [self.hqc[0] + 120, self.hqc[1] + 54, self.hqc[2] + 40]
                    hq = (
                        ''
                        if self.scen == 'oldfw'
                        else (
                            f' hq={self.hq} hqdue={self.hqc[0]} hq2={self.hqc[1]} '
                            f'hq3={self.hqc[2]} hqlate=0'
                        )
                    )
                    self.say(
                        f'# I2S err={self.rnd.randint(-4, 4)} tgt=1 trim=12 mclk=10874880 frames={self.frames} '
                        f'conceal={self.conceal} silence=0 under=0 late=0 resync=1 outl=0 smin=900 patched=0{hq}'
                    )
        if self.rec and hop:  # PCM records at the frame rate
            k = int((now - self.rec_t) / 0.00452)
            self.rec_t = self.rec_t + k * 0.00452 if k <= 221 else now
            for _ in range(min(k, 221)):
                self.pcm()
        b, self.out = bytes(self.out[:n]), self.out[n:]
        if not b:
            time.sleep(0.02)
        return b

    def close(self):
        pass


class Clock:
    """time.monotonic() that tests and screenshots move forward without sleeping; frozen, only skip() moves it (the
    selftest: what the screen shows then does not depend on how fast this PC runs it)."""

    def __init__(self, frozen=False):
        self.off, self.frozen = (time.monotonic() if frozen else 0.0), frozen

    def __call__(self):
        return self.off if self.frozen else time.monotonic() + self.off

    def skip(self, s):
        self.off += s


# ---- port ----


class Drain:
    """The port read in a thread: the kernel's tty buffer (4 KiB) holds 25 ms of PCM records, and once it is full
    the board's USB writes stall and it skips records. read() returns what came since the last call."""

    def __init__(self, ser, get=None):
        self.ser, self.buf, self.lock, self.err = ser, bytearray(), threading.Lock(), None
        if get is None:
            ser.timeout = 0.05
        self.get = get or (lambda: ser.read(ser.in_waiting or 1))
        threading.Thread(target=self.run, daemon=True).start()

    def run(self):
        try:
            while True:
                b = self.get()
                with self.lock:
                    self.buf += b
        except Exception as e:
            # port closed or gone: read() raises it once the data before it is taken
            self.err = e

    def read(self, n=0):
        with self.lock:
            b, self.buf = bytes(self.buf), bytearray()
        if not b and self.err:
            raise self.err
        if not b:
            time.sleep(0.01)
        return b

    def write(self, b):
        return self.ser.write(b)

    def close(self):
        self.ser.close()


class Child(Drain):
    """Play on PC in a process of its own (open_ensemble_play.py --ipc), which owns the port while it plays: the
    screen's interpreter stalls (25 to 30 ms) are then not the audio's. As the port, read() returns the board's byte
    stream it passes on, with its `# PLAY` status lines, and write() sends console commands to its stdin; as the
    player, fields() holds the last `# PLAY` line and add() feeds the spectrum the received L0 frames. Its last line
    that is not `#` text is `said` (Drain's `err` is the exception that ended the read)."""

    def __init__(self, argv):
        self.p = subprocess.Popen(
            argv,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            bufsize=0,
        )
        self.f, self.tap, self.said = {}, None, ''
        super().__init__(self.p.stdin, self.pipe)

    def pipe(self):
        b = self.p.stdout.read(1 << 16)
        if not b:
            raise EOFError('the player ended')
        return b

    def add(self, h, p):
        if self.tap and h.get('pcm') and h['crc_ok']:
            with self.lock:
                self.tap(np.frombuffer(p, '<i2').reshape(2, 192).T)

    def fields(self):
        return self.f

    def close(self):
        """stdin EOF: the player sends `records off`, closes the port and exits."""
        try:
            self.p.stdin.close()
        except OSError:
            pass
        try:
            self.p.wait(3)
        except subprocess.TimeoutExpired:
            self.p.kill()
            self.p.wait()


def pump(ser, buf, text, live):
    """Read what the port has: text lines to text(), PCM records to the PC player when it runs. Returns the number of
    damaged packets."""
    buf += ser.read(1 << 16)
    bad = 0
    for h, p in records(buf, text, pcm=True):
        bad += not h['crc_ok']
        if live:
            live.add(h, p)
    return bad


def pc_play(live, send, st, open_out=None):
    """p: play on this PC from the port this tool already reads (`mode pcm`, `records on`, the board's feed), or stop
    (`records off`). Returns the running player or None; st.pc is the status line when there is no sound."""
    if live:
        send('records off', user=True)
        live.close()
        st.pc = ''
        return None
    if play is None:
        st.pc = PLAY_ERR
        return None
    try:
        # Live starts a pulled output (wasapi)
        live, st.pc = play.Live((open_out or play.open_out)()), ''
    except ImportError as e:
        live, st.pc = play.Live(None), f'WARN No sound output on this PC. Run: pip install {e.name}'
    except (OSError, SystemExit) as e:
        live, st.pc = play.Live(None), f'WARN No sound output on this PC ({e}). Packets still flow.'
    send('mode pcm', 'records on', *(feed_cmds(st.feed, True) if st.feed else []), user=True)
    return live


def sim_connect(sim):
    def connect():
        if sim.unplugged():
            raise OSError('simulated board unplugged')
        sim.write(''.join(c + '\n' for c in INIT).encode())
        return sim, 'simulated board'

    return connect


def port_connect(port):
    """Opens --port, or the one ESP32-C5 port (none or several: OSError, the screen shows NO BOARD)."""

    def connect():
        name = port
        if not name:
            c5 = c5_ports()[1]
            if len(c5) != 1:
                raise OSError('no single board')
            name = c5[0].device
        return Drain(open_port(name, INIT, timeout=0)), name

    return connect


# ---- screen ----


ACT = {
    'f': 'f Find bar',
    's': 's Store',
    'c': 'c Forget bar',
    'p': 'p Play on PC',
    'a': 'a Autoplay',
    'i': 'i DAC',
    'h': 'h Output mode',
    'g': '+/- DAC gain',
    'v': 'v Spectrum',
    't': 't Theme',
    'r': 'r Restart',
    'd': 'd Flash mode',
    'feed': '⏎ Feed',
}
EXPECT = {
    'f': (' acq ',),
    's': (' acq ',),
    'c': (' acq ',),
    'a': ('autoplay=',),
    'i': ('i2s=',),
    'p': ('dump=',),
    'h': ('# OK hq=',),
    'g': ('i2s=',),
    'feed': ('feed=', ' acq '),
}  # the reply that completes each action
STATE_SAY = {
    'SEARCHING': 'Searching for the bar. The TV must be playing sound.',
    'NO BAR HEARD': "WARN No bar heard. Play sound on the TV and keep the board in the bar's room.",
    'LOST THE BAR': 'WARN Lost the bar. Searching again; check that the TV is on.',
}
NO_BOARD = 'ERROR No board found on USB. Plug it in or pass --port.'
BACKENDS = {
    'Pulse': 'PulseAudio',
    'Wasapi': 'Core Audio' if sys.platform == 'darwin' else 'WASAPI',
    'Pipe': 'pipe',
    'exclusive': 'WASAPI exclusive',
}

CSS = """
Screen { layout: vertical; }
#actions { height: 1; }
Screen.-wide #actions { padding-left: 1; }
#actions Button { margin-right: 1; min-width: 0; width: auto; }
Screen.-wide #actions Button { margin-right: 3; }
#body { layout: grid; grid-size: 2; grid-columns: 31 1fr; grid-rows: 9 1fr; height: 1fr; }
Screen.-wide #body { grid-size: 3; grid-columns: 44 1fr 1fr; grid-rows: 11 1fr; }
Screen.-wide #lower { column-span: 3; }
.panel { border-top: solid $primary; border-title-color: $primary; border-title-style: bold; height: 1fr; }
#feed { height: auto; background: $surface; }
#feed ListItem { height: 1; }
#feedsaved { display: none; color: $foreground-muted; }
Screen.-wide #feedsaved { display: block; }
#recbox { height: 4; }
Screen.-wide #recbox { height: 6; }
#verdict { text-style: bold; }
#verdict.-good { color: $success; }
#verdict.-weak { color: $warning; }
#verdict.-bad { color: $error; }
#mode { text-style: bold; color: $foreground-muted; }
#mode.-lo { color: $text-primary; }
#mode.-hq { color: $accent; text-style: bold reverse; }
#level { height: 1; margin-left: 2; }
#spec { height: 1fr; }
#spec Horizontal { height: 1fr; }
#dbax { width: 4; height: 1fr; }
#plot { width: 1fr; height: 1fr; color: $primary; }
#fax { height: 1; text-wrap: nowrap; }
#status { height: 1; padding: 0 1; }
#status.-error { color: $error; }
#status.-warn { color: $warning; }
Confirm { align: center middle; }
Confirm > Vertical { width: 56; height: auto; border: round $primary; padding: 0 1; background: $panel; }
Confirm Horizontal { height: auto; align: center middle; margin-top: 1; }
Confirm Button { margin: 0 2; }
"""


def ui():
    """The Textual app class (imports textual, which the parser checks and the simulator do not need)."""
    from textual import work
    from textual.app import App
    from textual.binding import Binding
    from textual.containers import Horizontal, Vertical
    from textual.message import Message
    from rich.segment import Segment
    from textual.geometry import Region
    from textual.screen import ModalScreen
    from textual.strip import Strip
    from textual.widget import Widget
    from textual.widgets import Button, Footer, Header, Label, ListItem, ListView, Sparkline, Static

    class Lines(Message, namespace='board'):
        def __init__(self, lines, bad):
            super().__init__()
            self.lines, self.bad = lines, bad

    class Gone(Message, namespace='board'):
        def __init__(self, err):
            super().__init__()
            self.err = err

    class Action(Button):
        """A compact button as wide as its label: the four fit in 80 columns."""

        def on_mount(self):
            self.styles.line_pad = 0  # CSS takes no line-pad 0

        def get_content_width(self, container, viewport):
            return self.label.cell_length

    class Confirm(ModalScreen):
        """Forget bar: the one confirm. Focus starts on Keep, so Enter keeps the stored bar."""

        BINDINGS = [
            Binding('y,Y', 'answer(True)', 'Clear'),
            Binding('n,N,escape', 'answer(False)', 'Keep'),
        ]

        def __init__(self, text):
            super().__init__()
            self.text = text

        def compose(self):
            with Vertical() as v:
                v.border_title = ' Forget bar '
                yield Static(self.text, markup=False)
                with Horizontal():
                    yield Button('y Clear', id='yes', compact=True, action='screen.answer(True)')
                    yield Button('n Keep', id='keep', compact=True, action='screen.answer(False)')
                    yield Label('(Esc = keep)')

        def on_mount(self):
            self.query_one('#keep').focus()

        def action_answer(self, yes):
            self.dismiss(yes)

    class Bars(Widget):
        """The spectrum bars, one string per row: show() redraws only the rows that changed, without layout or markup
        (a Static re-parses and re-renders its whole text on each update)."""

        rows, style = (), None

        def show(self, rows):
            old, self.rows = self.rows, rows
            if len(old) != len(rows):
                return self.refresh()
            changed = [y for y, (a, b) in enumerate(zip(old, rows)) if a != b]
            if changed:
                self.refresh(Region(0, changed[0], self.size.width, changed[-1] - changed[0] + 1))

        def notify_style_update(self):
            super().notify_style_update()
            self.style = None  # the theme changed

        def render_line(self, y):
            # rich_style costs about 0.3 ms: once per theme
            st = self.style = self.style or self.rich_style
            return Strip(
                [Segment(self.rows[y] if y < len(self.rows) else '', st)]
            ).extend_cell_length(self.size.width, st)

    def put(w, text):
        """Redraw a Static only when its text changed, and lay the screen out again only when its height may change
        (a line more or less, or a line that could wrap)."""
        old = w.content
        if old != text:
            w.update(
                text,
                layout=text.count('\n') != str(old).count('\n')
                or max(map(len, text.split('\n'))) >= w.size.width,
            )

    class ToolApp(App):
        CSS = globals()['CSS']
        TITLE = 'Open-Ensemble'
        ENABLE_COMMAND_PALETTE = False
        HORIZONTAL_BREAKPOINTS = [(0, '-narrow'), (120, '-wide')]
        BINDINGS = [
            Binding('f,F', 'find', 'Find bar', show=False),
            Binding('s,S', 'store', 'Store', show=False),
            Binding('c,C', 'clear', 'Forget bar', show=False),
            Binding('p,P', 'play', 'Play on PC', show=False),
            Binding('a,A', 'autoplay', 'Auto'),
            Binding('i,I', 'dac', 'DAC'),
            Binding(
                'h,H', 'hq', 'mode', tooltip='12-bit (low latency) or 16-bit (full layers, +9 ms)'
            ),
            Binding(
                'plus,equals_sign,right_square_bracket',
                'gain(1)',
                'gain',
                key_display='+/-',
                tooltip='DAC gain 1 dB up with + = ], down with - _ [',
            ),
            Binding('minus,underscore,left_square_bracket', 'gain(-1)', 'gain down', show=False),
            Binding('v,V', 'spectrum', 'Spectrum'),
            Binding('t,T', 'theme', 'Theme'),
            Binding('r,R', 'twice("r")', 'Reboot'),
            Binding('d,D', 'twice("d")', 'Flash'),
            Binding('question_mark', 'help', 'Help'),
            Binding('q,Q', 'quit', 'Quit'),
        ]

        def __init__(
            self,
            connect,
            ser=None,
            name='',
            clock=time.monotonic,
            open_out=None,
            logf=None,
            child=None,
        ):
            super().__init__()
            # child(port, feed): the player's command line for Play on PC (Child); None: in this process (--sim)
            self.child, self.pc_base = child, {}
            self.connect, self.ser, self.port, self.clock, self.open_out = connect, ser, name, clock, open_out  # fmt: skip
            # log: a line-buffered text file
            self.logf, self.extra = logf, ['trace on'] if logf else []
            self.st, self.vd, self.cmds, self.quitting = State(gone=ser is None), Verdict(), queue.Queue(), threading.Event()  # fmt: skip
            self.live = self.pending = self.armed = self.feed_req = None
            self.pend_t = self.armed_t = 0
            self.status, self.last_state, self.said, self.announced, self.damaged = '', None, set(), False, 0  # fmt: skip
            self.pc_prev, self.levels, self.lvl = (0, 0), deque(maxlen=120), None
            self.ring = np.zeros(4096, '<i2') if np is not None else None
            self.clipped, self.spec, self.spec_t, self.n_view = 0, None, time.monotonic(), 0

        def compose(self):
            yield Header(show_clock=False)
            with Horizontal(id='actions'):
                for k, act in (('f', 'find'), ('s', 'store'), ('c', 'clear'), ('p', 'play')):
                    yield Action(ACT[k], id=act, compact=True, action=f'app.{act}')
            with Vertical(id='body'):
                with Vertical(id='feedbox', classes='panel') as v:
                    v.border_title = ' Feed  ↑↓ Enter '
                    yield ListView(
                        *[ListItem(Label('', markup=False)) for _ in FEEDS],
                        id='feed',
                        initial_index=0,
                    )
                    yield Static('', id='feedsaved', markup=False)
                with Vertical(id='barbox', classes='panel') as v:
                    v.border_title = ' Bar '
                    yield Static('', id='verdict', markup=False)
                    yield Static('', id='mode', markup=False)
                    yield Static('', id='bar', markup=False)
                with Vertical(id='playbox', classes='panel') as v:
                    v.border_title = ' Playback '
                    yield Static('', id='pcinfo', markup=False)
                    yield Sparkline([], id='level', summary_function=max)
                with Vertical(id='lower'):
                    with Vertical(id='recbox', classes='panel') as v:
                        v.border_title = ' Reception '
                        yield Static('', id='rec', markup=False)
                    with Vertical(id='specbox', classes='panel') as v:
                        v.border_title = ' Spectrum of PC audio, dBFS, ▔ = peak '
                        yield Static('', id='spechint', markup=False)
                        with Vertical(id='spec'):  # dB column and bars, then the frequency line
                            with Horizontal():
                                yield Static('', id='dbax', markup=False)
                                yield Bars(id='plot')
                            yield Static('', id='fax', markup=False)
            yield Static('', id='status', markup=False)
            yield Footer(compact=True)

        def on_mount(self):
            self.home = self.screen  # the dashboard, also while the confirm is on top
            self.plot, self.specbox = (
                self.home.query_one('#plot', Bars),
                self.home.query_one('#specbox'),
            )
            self.home.query_one('#feed').focus()
            if self.ser is not None:
                self.reader(self.ser)
            else:
                self.say(NO_BOARD, True)
            # the dashboard owns the timers: Textual stops them before it prunes the widgets they update, the app's own
            # timers only after that, so one could fire on a torn-down screen at exit
            self.home.set_interval(1, self.tick)
            self.home.set_interval(1 / SPEC_HZ, self.pc_view)
            self.home.set_interval(POLL_S, self.poll)
            self.home.set_interval(2, self.retry)
            self.view()
            # a full collection over Textual's objects holds the GIL ~50 ms, a gap in Play on PC
            self.call_after_refresh(gc.freeze)

        def on_unmount(self):
            self.quitting.set()
            if self.live:
                self.live.close()

        # -- port thread --

        @work(thread=True, exclusive=True, group='port')
        def reader(self, ser):
            buf = bytearray()

            def log(lines, pre=''):
                if self.logf:
                    t = datetime.datetime.now().isoformat(sep=' ', timespec='milliseconds')
                    for ln in lines:
                        self.logf.write(f'{t} {pre}{ln}\n')

            def write():
                while not self.cmds.empty():
                    c = self.cmds.get()
                    ser.write((c + '\n').encode())
                    log([c], '> ')

            log(INIT, '> ')  # sent by connect()
            for c in self.extra:
                self.cmds.put(c)
            try:
                # ends when the port moves to Play on PC's child or back
                while not self.quitting.is_set() and ser is self.ser:
                    write()
                    lines = []
                    bad = pump(ser, buf, lines.append, self.live)
                    log(lines)
                    if lines or bad:
                        self.post_message(Lines(lines, bad))
                write()  # `records off` and `trace off` on quit
            except Exception as e:
                if ser is self.ser:
                    self.post_message(Gone(str(e)))

        def send(self, *cmds, user=False, kind=None):
            for c in cmds:
                self.cmds.put(c)
            if kind:
                self.pending, self.pend_t = kind, self.clock()

        def on_board_lines(self, m):
            now = self.clock()
            self.damaged += m.bad
            child = self.live if isinstance(self.live, Child) else None
            for ln in m.lines:
                ln = ln.strip()
                if child and ln.startswith('# PLAY WARN '):
                    self.st.pc = ln[7:]
                elif child and ln.startswith('# PLAY '):
                    child.f = {k: v if k == 'backend' else float(v) for k, v in kv(ln).items()}
                elif child and not ln.startswith('#'):
                    child.said = ln  # the player's own output, such as an error before it exits
                parse(self.st, ln, now)
                if self.pending and (
                    ln.startswith('# ERR') or any(e in ln for e in EXPECT[self.pending])
                ):
                    self.done(ln)

        def on_board_gone(self, m):
            if isinstance(self.live, Child) and self.ser is self.live:
                # the player ended by itself: no sound output, the port did not open, or the board went away
                warn = self.st.pc or f'WARN Play on PC stopped ({self.live.said or m.err}).'
                self.unchild()
                self.new_source()
                if not self.st.gone:
                    return self.say(warn, True)
            if self.ser is not None:
                try:
                    self.ser.close()
                except Exception:
                    pass
            self.ser, self.st.gone, self.pending = None, True, None
            if self.live:
                self.live.close()
                self.live = None
            self.say(
                'ERROR Board disconnected. Plug it back in; the tool reconnects by itself.', True
            )
            self.tick()

        def retry(self):
            if self.ser is not None or self.quitting.is_set():
                return
            try:
                self.ser, self.port = self.connect()
            except Exception:
                return
            self.st.gone, self.last_state = False, None
            self.reader(self.ser)
            self.say('Board connected.', True)

        def unchild(self):
            """Ends Play on PC's child (stdin EOF: it sends `records off` and closes the port), then opens the port
            here again; while that fails, the screen shows NO BOARD and retry() goes on trying."""
            child, self.live, self.ser, self.pending = self.live, None, None, None
            while not self.cmds.empty():  # commands not passed on yet, such as `trace off` at quit
                try:
                    child.write((self.cmds.get() + '\n').encode())
                except OSError:
                    break
            child.close()
            self.st.gone, self.st.pc = True, ''
            self.retry()

        def pcf(self, k):
            """A Play on PC figure (Live.fields()); the counters from new_source() on."""
            return self.live.fields().get(k, 0) - self.pc_base.get(k, 0)

        def poll(self):
            if self.ser is not None and self.clock() - self.pend_t >= REPLY_S:
                self.send('stats', 'chan', 'i2s')

        # -- status line --

        def say(self, msg, action=False):
            """One status line; an ERROR stays until the next action."""
            if not action and self.status.startswith('ERROR') and not msg.startswith('ERROR'):
                return
            self.status = msg
            w = self.home.query_one('#status', Static)
            w.update(f'{time.strftime("%H:%M:%S")}  {msg}')
            w.set_class(msg.startswith('ERROR'), '-error')
            w.set_class(msg.startswith('WARN'), '-warn')
            if action:  # a key or a reply to one: the panels follow now, not at the next tick
                self.view()

        def done(self, line):
            k, st, self.pending = self.pending, self.st, None
            if line.startswith('# ERR'):
                cmd = line[6:].strip()
                return self.say(
                    'ERROR This firmware does not know that feed. Flash the current firmware.'
                    if cmd.startswith('feed')
                    else f'ERROR The board refused "{cmd}". Flash the current firmware.',
                    True,
                )
            res = {
                'f': 'searching for the bar. The TV must be playing sound.',
                's': f'channels {mhz(st.pair[0])} + {mhz(st.pair[1])} MHz saved on the board',
                'c': 'bar forgotten. Searching for a bar.',
                'a': f'autoplay {"on" if st.autoplay else "off"}',
                'h': '16-bit, full layers, 9 ms more delay' if st.hq else '12-bit, low latency',
                'i': f'board DAC {"on" if st.i2s else "off"}',
                'g': f'{st.dac_gain} dB',
                'p': 'on',
                'feed': f'now playing {FEEDS[self.feed_req][0] if self.feed_req else "the feed"}',
            }[k]
            self.say(st.pc if k == 'p' and st.pc else f'{ACT[k]}: {res}', True)

        def new_source(self):
            """The audio source changed (feed, Play on PC, board DAC): the error counts and the verdict start over."""
            self.st.restart_counts()
            self.vd, self.damaged, self.clipped, self.pc_prev = Verdict(), 0, 0, (0, 0)
            self.pc_base = {}
            if self.live:
                self.pc_base = {k: self.pcf(k) for k in ('concealed', 'dry')}

        def tick(self):
            """Once a second: verdict, state changes, reply timeouts."""
            now, st = self.clock(), self.st
            if self.live:
                cur = (self.pcf('concealed'), self.pcf('dry'))
                st.hist['pcmiss'].append(cur[0] - self.pc_prev[0])
                st.hist['pcdry'].append(cur[1] - self.pc_prev[1])
                self.pc_prev = cur
                if not self.announced and not st.pc and self.pcf('rate') > 0:
                    self.announced = True
                    self.say(f'Playing on this PC: {self.pcf("rate"):.0f} packets per second.')
            old = self.vd.update(*verdict(st, now), now)
            if old:
                self.say(f'{self.vd.line()} (was {old})')
            s = st.state(now)
            if s != self.last_state and self.last_state is not None:
                if s == 'FOUND THE BAR':
                    self.say(f'Found the bar on {mhz(st.lock)} MHz.')
                elif s == 'FOLLOWING':
                    self.say(f'Following both channels: {mhz(st.pair[0])} + {mhz(st.pair[1])} MHz.')
                elif s in STATE_SAY:
                    self.say(STATE_SAY[s])
            self.last_state = s
            if st.clear_s is not None and 'clear' not in self.said:
                self.said.add('clear')
                self.say(f'Found again in {st.clear_s:.0f} s: header bits {st.bar()}.')
            for key, cond, msg in (
                (
                    'side',
                    st.side_by == 'undecided' and s == 'FOLLOWING',
                    'WARN Left or right not decided yet. Play sound.',
                ),
                (
                    'dump',
                    st.dump is False,
                    "WARN The board's status reports are off. Press r twice to restart it.",
                ),
            ):
                if cond and key not in self.said:
                    self.said.add(key)
                    self.say(msg)
            if self.pending and now - self.pend_t >= REPLY_S:
                k, self.pending = self.pending, None
                self.say(
                    f'WARN The board did not answer {ACT[k].partition(" ")[2]}. Check the USB cable, or press r twice to restart it.'
                )
            self.view()

        # -- panels --

        def labels(self, now, wide):
            """Button labels and whether each is disabled; at 80 columns the four fit in one row."""
            st, s = self.st, self.st.state(now)
            gone = st.gone
            find = {
                'NO BOARD': ': no board',
                'FOLLOWING': ': following',
                'FOUND THE BAR': ': found',
                'LOST THE BAR': ': lost, searching',
                'NOT SEARCHING': '',
            }.get(s, f': searching {st.searching(now):.0f} s')
            if gone:
                store = clear = ': no board'
            else:
                store = (
                    ': nothing yet'
                    if st.pair == (0, 0)
                    else ': saved'
                    if st.saved()
                    else ': not saved'
                )
                if st.clear_t is not None and st.clear_s is None:
                    clear = f': searching {now - st.clear_t:.0f} s'
                elif st.clear_s is not None and now - st.clear_t - st.clear_s < 10:
                    clear = f': found again in {st.clear_s:.0f} s'
                elif wide:
                    clear = f': {st.ids["L"]}' if st.have & 1 and 'L' in st.ids else ': none'
                else:
                    clear = ''
            playl = (
                ': no board'
                if gone
                else (': needs numpy' if wide else ': no numpy')
                if play is None
                else ': off'
                if not self.live
                else (': on, no sound output' if wide else ': no sound')
                if st.pc
                else ': on'
            )
            return {
                'find': (ACT['f'] + find, gone),
                'store': (ACT['s'] + store, gone or st.pair == (0, 0)),
                'clear': (ACT['c'] + clear, gone),
                'play': (ACT['p'] + playl, gone or play is None),
            }

        def view(self):
            """Buttons, header and the status panels: once a second (tick), on a key and on a feed highlight; a widget is
            redrawn only when its text changed (Static.update lays out the whole screen again)."""
            now, st, wide = self.clock(), self.st, self.size.width >= 120
            s = st.state(now)
            for bid, (label, dis) in self.labels(now, wide).items():
                b = self.home.query_one(f'#{bid}', Button)
                if str(b.label) != label:
                    b.label = label
                    b.refresh(layout=True)
                b.disabled = dis
            up = (
                '-'
                if st.uptime is None
                else f'{st.uptime // 3600}h{st.uptime // 60 % 60:02d}m{st.uptime % 60:02d}s'
            )
            # no sub_title: Header joins it with a dash
            self.title = f'Open-Ensemble   {self.port or "no board"}   up {up}' + (
                f'   log: {os.path.basename(self.logf.name)}' if self.logf else ''
            )
            lv = self.home.query_one('#feed', ListView)
            playing = st.feed or CHAN_FEED.get(st.chan)
            for i, (k, item) in enumerate(zip(FEEDS, lv.children)):
                na = st.feed_ok is False and FEEDS[k][2] is None
                name = FEEDS[k][0] if wide else SHORT[k]
                mark = 'n/a' if na else 'playing' if k == playing and not st.gone else ''
                put(
                    item.query_one(Label),
                    f'{"›" if i == lv.index else " "} {name:{32 if wide else 19}} {mark}',
                )
                item.disabled = na
            put(self.home.query_one('#feedsaved', Static), f' saved on the board: {st.feed or "-"}')
            vd = self.home.query_one('#verdict', Static)
            if self.vd.word is None:
                self.vd.update(*verdict(st, now), now)
            put(vd, self.vd.line())
            for c, ws in (
                ('-good', ('GOOD',)),
                ('-weak', ('WEAK', 'DISTURBED', 'SEARCHING')),
                ('-bad', ('BAD', 'NO BOARD')),
            ):
                vd.set_class(self.vd.word in ws, c)
            mode, cls = st.mode(now)
            mw = self.home.query_one('#mode', Static)
            put(mw, f'{"Mode":10}{mode}')
            for c in ('-lo', '-hq', '-unknown'):
                mw.set_class(c == cls, c)
            word = mode.split(',')[0] if cls != '-unknown' else 'mode'
            hb = self._bindings.key_to_bindings
            if hb['h'][0].description != word:  # the footer shows the current mode
                for k in ('h', 'H'):
                    hb[k] = [replace(b, description=word) for b in hb[k]]
                self.refresh_bindings()
            put(self.home.query_one('#bar', Static), '\n'.join(self.bar_rows(now, s, wide)))
            put(self.home.query_one('#pcinfo', Static), '\n'.join(self.play_rows(wide)))
            put(self.home.query_one('#rec', Static), '\n'.join(self.rec_rows(now, wide)))

        def bar_rows(self, now, s, wide):
            st = self.st
            if st.gone:
                return [f'{k:10}-' for k in ('State', 'Channels', 'Side', 'Header', 'Saved')]
            state = {
                'FOLLOWING': 'FOLLOWING, both channels',
                'SEARCHING': f'SEARCHING, {st.searching(now):.0f} s',
                'LOST THE BAR': f'LOST THE BAR, {now - (st.lost_t or now):.0f} s ago',
            }.get(s, s)
            if st.pair[0]:
                how = (
                    'found a reflection, corrected'
                    if st.alias_seen
                    else 'second channel missing'
                    if not st.pair[1]
                    else 'both found'
                )
                chans = (
                    f'{mhz(st.pair[0])}'
                    + (f' + {mhz(st.pair[1])}' if st.pair[1] else '')
                    + f' MHz, {how}'
                )
            else:
                chans = 'none yet'
            side = {'L': 'left', 'R': 'right'}.get(st.side)
            side = f'{side} ({BY.get(st.side_by, "as saved")})' if side else 'not decided yet'
            saved = (
                '-'
                if st.count is None
                else f'{"yes" if st.saved() else "no"} ({st.count} save{"s" if st.count != 1 else ""})'
            )
            if st.autoplay is not None:
                saved += f', autoplay {"on" if st.autoplay else "off"}'
            rows = [('State', state)]
            if wide:
                rows.append(('Found on', f'{mhz(st.lock)} MHz' if st.lock else '-'))
            rows.append(('Channels', chans))
            if wide and st.cen:
                rows.append(('Tuning', f'{st.cen.replace(",", ", ")} kHz, offset {st.off} Hz'))
            rows += [('Side', side), ('Header', st.bar()), ('Saved', saved)]
            if wide:
                rows.append(('Last', st.event or '-'))
            out = [f'{k:10}{v}' for k, v in rows]
            if st.feed_ok is False:  # right after State: the rows below give way in the wide layout
                out.insert(
                    1, 'This firmware has no feed list. Flash the current firmware for all feeds.'
                )
            if st.dump is False:
                out.insert(1, "The board's status reports are off. Press r to restart it.")
            return out

        def play_rows(self, wide):
            st, live = self.st, self.live
            if st.gone:
                return ['Board DAC  -', 'PC         -']
            following = st.state(self.clock()) == 'FOLLOWING'
            dac = (
                '-'
                if st.i2s is None
                else 'off'
                if not st.i2s
                else f'on, {"playing" if following else "silence"}'
            )
            fps = '-' if st.fps is None else st.fps
            dry = sum(last(st.hist['under'], 60))
            gain = '' if st.dac_gain is None else f', gain {st.dac_gain} dB'
            rows = [f'Board DAC  {dac}' + (gain if wide else '')]
            if wide:
                rows += [
                    f'  {fps} frames/s   missed {st.missed_min()}/min',
                    f'  ran dry {dry}/min   arrived late {st.total["late"]}',
                    f'  restarted the clock {st.total["resync"]}   silence {st.total["silence"]}',
                    f'  filled in {st.total["interp"]}',
                ]
            else:
                # at 80 columns the gain does not fit after the playing state
                rows += [
                    f'  {fps} frames/s{gain}',
                    f'  missed {st.missed_min()}/min  ran dry {dry}/min',
                ]
            if live:
                be = BACKENDS.get(live.fields().get('backend'))
                pc = 'playing' + (
                    f' ({be})'
                    if be
                    else (', no sound output' if wide else ', no sound')
                    if st.pc
                    else ''
                )
                pc = pc if self.pcf('rate') > 0 else 'playing, no packets'
                rate, pdry, cuts = (self.pcf(k) for k in ('rate', 'dry', 'cuts'))
                rows += [
                    f'PC         {pc}',
                    f'  {rate:.0f} packets/s   ran dry {pdry:.0f}' + f'   cuts {cuts:.0f}' * wide,
                    f'  buffer {self.pcf("buffer"):.0f} ms'
                    + (f'   damaged packets {self.damaged}' if wide else f'   cuts {cuts:.0f}'),
                ]
                if self.lvl:
                    rms, peak = self.lvl
                    if wide:
                        rows.append(
                            f'Level  {rms:.1f} dBFS  peak {peak:.1f}  clipped {self.clipped}'
                        )
                    else:
                        rows += [
                            f'Level  {rms:.1f} dBFS',
                            f'  peak {peak:.1f}   clipped {self.clipped}',
                        ]
            else:
                rows.append(f'PC         {"off" if play else "needs numpy"}')
            return rows

        def rec_rows(self, now, wide):
            st = self.st
            width = self.home.query_one('#rec').size.width

            def row(pre, values, post=''):
                n = max(0, width - len(pre) - len(post) - 1)
                return pre + spark(values, n).ljust(n) + post

            if st.gone:
                return []
            rows = []
            for i, k in enumerate('ab'):
                word, h, m = st.word(i, now), st.hist[k], st.missed(i)
                rate = f'{h[-1]}' if h and word != '-' else '-'
                pct = f'{m * 100:.1f}' if m is not None and word != '-' else '-'
                if wide:
                    g = st.gain[i] if st.gain[i] is not None else '-'
                    rows.append(
                        row(
                            f'{mhz(st.pair[i]):>8} MHz  {word:5} {rate:>3} bursts/s  {pct:>4} % missed  gain {g:>2}  ',
                            h if word != '-' else [],
                            f' total {st.total[k]}',
                        )
                    )
                else:
                    rows.append(
                        row(
                            f'{mhz(st.pair[i]):>8} MHz {word:4} {rate:>3}/s {pct:>4}% ',
                            h if word != '-' else [],
                        )
                    )
            mm, k = st.missed_min(), 'conceal' if st.i2s else 'pcmiss'
            hm = st.hdr_min(now)
            hm = '-' if hm is None else hm
            if wide:
                rows.append(
                    row(
                        f'   missed frames  {mm:>3} per minute, filled in            ',
                        st.hist[k],
                        f' total {st.total["conceal"]}',
                    )
                )
                dry = [a + b for a, b in zip(st.hist['under'], st.hist['pcdry'])] or st.hist[
                    'under'
                ]
                rows.append(
                    row(
                        f'   audio ran dry  {st.dry_min():>3} in the last minute              ',
                        dry,
                        f' total {st.total["under"] + (self.pc_prev[1] if self.live else 0)}',
                    )
                )
                t = st.total
                rows.append(
                    row(
                        f'   burst headers  {hm:>3} failed per minute                   ',
                        [],
                        f' total {t["hdrok"]} passed, {t["hdrfix"]} corrected, {t["hdrfail"]} failed',
                    )
                )
            else:
                rows.append(
                    row(f'missed frames {mm}/min ', st.hist[k], f' headers failed {hm}/min')
                )
            return rows

        def tap(self, x):
            """Each frame the PC plays (output thread, under the player lock)."""
            a = x[:, 0]
            self.ring[:-192] = self.ring[192:]
            self.ring[-192:] = a
            self.clipped += int(np.count_nonzero(np.abs(a.astype(np.int32)) >= 32767))

        def pc_view(self):
            """SPEC_HZ: the spectrum, and at 10 Hz the level history, of what this PC plays (the level figures go out with
            view()). One call, so a level update shares the screen update of a spectrum one."""
            spec, hint = self.home.query_one('#spec'), self.home.query_one('#spechint', Static)
            if np is None:  # the panel collapses to the install hint
                put(hint, 'Spectrum needs numpy. Run: pip install numpy')
                self.specbox.styles.height = 'auto'
                spec.display = False
            else:
                put(hint, 'Press p to play on this PC; the spectrum shows its sound.')
                hint.display, spec.display = not self.live, bool(self.live)
            if not self.live or np is None:
                return
            with self.live.lock:
                r = self.ring.astype(np.float64)
            self.n_view += 1
            if self.n_view % round(SPEC_HZ / 10) == 0:
                rms = 20 * math.log10(max(math.sqrt(float(np.mean(r * r))), 1) / 32768)
                peak = 20 * math.log10(max(float(np.abs(r).max()), 1) / 32768)
                self.lvl = (rms, peak)
                self.levels.append(max(0.0, rms + 72))
                self.home.query_one('#level', Sparkline).data = list(self.levels)
            if self.specbox.display:
                self.spectrum(self.plot, r)

        def spectrum(self, plot, r):
            """Log-binned bars of eighth blocks (one per column, each the loudest FFT line in it) with a 1 s peak hold
            (▔). Plain strings: the dB and frequency labels are redrawn only when the panel size changes."""
            now = time.monotonic()
            nb, h = plot.size
            if nb < 16 or h < 2:
                return plot.show(())
            if self.spec is None or self.spec[0] != (nb, h):
                e = np.geomspace(20, 21240, nb + 1) / (42480 / 4096)
                # first FFT line per bar
                first = np.minimum(np.ceil(e[:-1]), np.round((e[:-1] + e[1:]) / 2)).astype(int)
                self.spec = (
                    (nb, h),
                    first,
                    int(e[-1]),
                    np.full(nb, -72.0),
                    np.zeros(nb),
                    np.hanning(4096),
                    np.array([ord(c) for c in BLOCKS + '▔'], np.uint32),
                    np.arange(h - 1, -1, -1)[:, None],
                )
                lab = {}
                for v in (0, -72, -36, -18, -54):
                    lab.setdefault(round(-v * (h - 1) / 72), f'{v:>3}')
                self.home.query_one('#dbax', Static).update(
                    '\n'.join(lab.get(i, '') for i in range(h))
                )
                fs = (
                    [20, 50, 100, 200, 500, 1000, 2000, 5000, 10000, 20000]
                    if nb >= 60
                    else [20, 100, 1000, 10000]
                )
                ax = [' '] * (nb + 4)
                for f in fs:
                    t = f'{f // 1000}k' if f >= 1000 else str(f)
                    x = min(
                        4 + round(nb * math.log(f / 20) / math.log(21240 / 20)), nb + 4 - len(t)
                    )
                    if ''.join(ax[x - 1 : x + len(t) + 1]).strip() == '':
                        ax[x : x + len(t)] = t
                self.home.query_one('#fax', Static).update(''.join(ax))
            _, first, end, pk, pk_t, hann, glyph, k = self.spec
            db = 20 * np.log10(
                np.maximum(np.abs(np.fft.rfft(r * hann)[: end + 1]) / (32768 * 4096 / 4), 1e-6)
            )
            # a bar narrower than one line takes its first line
            y = np.clip(np.maximum.reduceat(db, first), -72, 0)
            up = y >= pk
            pk_t[up], pk[up] = now, y[up]
            fall = ~up & (now - pk_t >= 1)
            pk[fall] = np.maximum(y[fall], pk[fall] - 20 * (now - self.spec_t))
            self.spec_t = now
            # eighths per cell
            cell = np.clip(np.round((y + 72) * 8 * h / 72).astype(int) - 8 * k, 0, 8)
            cell[
                (np.minimum(((pk + 72) * h / 72).astype(int), h - 1) == k)
                & (cell == 0)
                & (pk > -72)
            ] = 9
            # code points to one string per row
            plot.show(glyph[cell].view(f'U{nb}').ravel().tolist())

        # -- actions --

        def on_list_view_selected(self, ev):
            k = list(FEEDS)[ev.list_view.index]
            if self.st.gone:
                return self.say(NO_BOARD, True)
            self.feed_req = k
            self.new_source()
            self.send(*feed_cmds(k, self.st.feed_ok), kind='feed')
            self.send('chan')
            self.say(
                f'{ACT["feed"]}: {FEEDS[k][0]} asked; the playing mark moves once the board plays it',
                True,
            )

        def on_list_view_highlighted(self, ev):
            if self.is_mounted:
                self.view()

        def action_find(self):
            if self.st.gone:
                return self.say(NO_BOARD, True)
            self.send('lock', kind='f')
            self.say(f'{ACT["f"]}: sent', True)

        def action_store(self):
            if self.st.gone:
                return self.say(NO_BOARD, True)
            if self.st.pair == (0, 0):
                return self.say(
                    'Nothing to store yet. Press f and wait until the bar is found.', True
                )
            self.st.storing = True
            self.send('store', kind='s')

        def action_clear(self):
            st = self.st
            if st.gone:
                return self.say(NO_BOARD, True)
            text = (
                f'The board clears the stored bar\nheader {st.bar()} and channel pair\n'
                f'{mhz(st.pair[0])} + {mhz(st.pair[1])} MHz, then searches\nfor a bar again.'
            )

            def answer(yes):
                if not yes:
                    return self.say(f'{ACT["c"]}: kept', True)
                st.clear_t, st.clear_pair, st.clear_s = self.clock(), False, None
                self.said.discard('clear')
                self.send(*CLEAR, kind='c')

            self.push_screen(Confirm(text), answer)

        def action_play(self):
            if self.st.gone:
                return self.say(NO_BOARD, True)
            if play is None:
                return self.say(PLAY_ERR, True)
            if self.child:
                self.child_play()
            else:
                self.live = pc_play(self.live, self.send, self.st, self.open_out)
            self.new_source()
            if self.live:
                self.live.tap = self.tap if np is not None else None
                self.announced, self.lvl = False, None
                self.send(kind='p')
                # the child's first reply comes after its start: on Windows the interpreter and imports take about
                # 2 s, opening WASAPI shared mode another 3 s (6 s measured from p to the reply)
                self.pend_t += 8 if self.child else 0
            else:
                self.pending = None
                self.say(self.st.pc or f'{ACT["p"]}: off', True)
                self.st.pc = ''

        def child_play(self):
            """p with the player in a child process: the port moves to it and back (one process per port); it sends
            `mode pcm`, `records on` and the feed itself."""
            if self.live:
                return self.unchild()
            old, self.ser, self.st.pc = self.ser, None, ''
            old.close()
            try:
                self.live = self.ser = Child(self.child(self.port, self.st.feed))
            except OSError as e:
                self.st.gone = True
                self.retry()
                self.st.pc = f'WARN Play on PC did not start ({e}).'
                return
            self.reader(self.ser)

        def action_autoplay(self):
            if self.st.gone:
                return self.say(NO_BOARD, True)
            self.st.autoplay = not self.st.autoplay
            self.send(f'autoplay {"on" if self.st.autoplay else "off"}', kind='a')

        def action_hq(self):
            if self.st.gone:
                return self.say(NO_BOARD, True)
            self.st.hq = not self.st.hq
            self.send(f'hq {"on" if self.st.hq else "off"}', kind='h')

        def action_gain(self, step):
            if self.st.gone:
                return self.say(NO_BOARD, True)
            cur = self.st.dac_gain or 0
            new = min(12, max(-40, cur + step))
            if new == cur:
                return self.say(f'{ACT["g"]}: gain at limit, {cur} dB', True)
            self.send(f'i2s gain {new}', kind='g')

        def action_dac(self):
            if self.st.gone:
                return self.say(NO_BOARD, True)
            self.new_source()
            self.send('i2s off' if self.st.i2s else 'i2s on', kind='i')
            self.send('i2s')

        def action_spectrum(self):
            box = self.home.query_one('#specbox')
            box.display = not box.display
            self.say(f'{ACT["v"]}: {"shown" if box.display else "hidden"}', True)

        def action_theme(self):
            self.theme = 'textual-dark' if self.theme == 'textual-light' else 'textual-light'
            self.say(f'{ACT["t"]}: {"light" if self.theme == "textual-light" else "dark"}', True)

        def action_twice(self, k):
            """r and d: a second press within 3 s instead of a confirm."""
            if self.st.gone:
                return self.say(NO_BOARD, True)
            now = time.monotonic()
            if self.armed == k and now - self.armed_t < 3:
                self.armed = None
                self.send({'r': 'restart', 'd': 'download'}[k])
                if k == 'r':  # a new boot: forget what the old one said, ask again once it is up
                    self.st, self.vd, self.last_state = State(), Verdict(), None
                    self.set_timer(3, lambda: self.send(*INIT, *self.extra))
                return self.say(
                    f'{ACT[k]}: '
                    + (
                        'the board restarts'
                        if k == 'r'
                        else 'the board is in flash mode. Replug it or flash it to leave.'
                    ),
                    True,
                )
            self.armed, self.armed_t = k, now
            self.say(
                f'{ACT[k]}: press {k} again within 3 s to '
                + ('restart the board' if k == 'r' else 'put the board in flash mode'),
                True,
            )

        def action_help(self):
            if self.screen.query('HelpPanel'):
                self.action_hide_help_panel()
            else:
                self.action_show_help_panel()

        async def action_quit(self):
            if self.logf:
                self.send('trace off')
            if isinstance(self.live, Child):
                self.quitting.set()  # the port is not opened again
                self.unchild()
            elif self.live:
                self.live = pc_play(self.live, self.send, self.st)
            self.quitting.set()
            await self.workers.wait_for_complete()
            self.exit()

    return ToolApp


def ubuntu_window(svg):
    """Rich draws a macOS window around the screenshot; this one is an Ubuntu (Yaru dark) window instead: a header
    bar with the title in Ubuntu and minimize, maximize and close (orange) on the right. The text stays in a font
    with Fira Code's width (DejaVu Sans Mono, as on Ubuntu), so the block characters keep touching."""
    m = re.search(
        r'<rect fill="[^"]+" stroke="[^"]+" stroke-width="1" x="1" y="1" width="([\d.]+)" height="[\d.]+" rx="8"/>',
        svg,
    )
    w = float(m.group(1))
    bar = (
        f'<rect fill="#303030" x="1" y="1" width="{w:g}" height="38" rx="8"/>'
        f'<rect fill="#303030" x="1" y="20" width="{w:g}" height="19"/>'
    )
    buttons = (
        f'<g transform="translate({w - 76:g},20)" stroke="#ffffff" stroke-width="1.5" fill="none">'
        '<circle r="11" fill="#454545" stroke="none"/><path d="M-4 0.5h8"/>'
        '<circle cx="30" r="11" fill="#454545" stroke="none"/><rect x="26" y="-4" width="8" height="8"/>'
        '<circle cx="60" r="11" fill="#E95420" stroke="none"/><path d="M56 -4l8 8M64 -4l-8 8"/></g>'
    )
    svg = svg.replace(m.group(0), m.group(0) + bar, 1)
    svg = re.sub(r'<g transform="translate\(26,22\)">.*?</g>', buttons, svg, count=1, flags=re.S)
    svg = svg.replace(
        'font-family: Fira Code, monospace;',
        'font-family: "DejaVu Sans Mono", "Fira Code", monospace;',
    )
    return svg.replace(
        'font-family: arial;', 'font-family: Ubuntu, "Noto Sans", sans-serif; font-weight: 500;'
    )


def screen_text(app):
    return '\n'.join(s.text for s in app.screen._compositor.render_strips())


async def screenshot(App, scen, path, size):
    """Sim board, following, PC playback on for a second and a half, then the screen as SVG."""
    clock = Clock()
    sim = SimPort(scen, clock)
    app = App(sim_connect(sim), *sim_connect(sim)(), clock=clock, open_out=lambda: None)
    async with app.run_test(size=size) as pilot:
        for _ in range(8):
            clock.skip(1)
            await pilot.pause(0.05)
            app.tick()
        await pilot.press('p')
        for i in range(15):
            await pilot.pause(0.1)
            app.tick() if i % 10 == 9 else app.view()
        with open(path, 'w', encoding='utf-8') as f:
            f.write(ubuntu_window(app.export_screenshot()))


# ---- checks ----


def selftest_parser():
    st, t = State(), 100.0
    lines = [
        '# OK acq chan=left side=- by=- order=- alias=0 hop=1 lead=600 blank=50 req=2 lock=0 auto=1 have=0 L=0000000000 '
        'U=0000000000 pair=0,0 cen=0,0 off=0 count=0',
        '# LOCK 5773.35 ms=812 stream=L audio=1 off=-1200',
        '# PAIR 5773.35 5849.35 ms=1650 cen=349,351',
        '# SIDE 5773.35 other=5809.35 dt=-118 side=L order=- want=L audio=6,0 hdr=L by=header',
        '# LEARN L a1b2c3d4e5',
        '# t=42 freq=5773 gain=58 lane=0 thr=8 nf=12 hopb=5849 gaina=58 gainb=61 lanea=0 laneb=0 heap=1',
        '# HOP hops=1000 hit=500,498 miss=2 late=0 lo_us=41 max=88 lead=600 blank=50',
        '# I2S err=3 tgt=1 trim=12 mclk=10874880 frames=10000 conceal=10 silence=0 under=0 late=0 resync=1 outl=0 interp=4',
    ]
    assert st.state(t) == 'NOT SEARCHING'
    for i, ln in enumerate(lines):
        parse(st, ln, t)
        if i == 0:
            assert (
                st.state(t) == 'SEARCHING'
                and st.chan == 'left'
                and verdict(st, t) == ('SEARCHING', '0 s')
            )
            assert (
                verdict(st, t + 31) == ('BAD', 'no bar found for 31 s')
                and st.state(t + 31) == 'NO BAR HEARD'
            )
        if i == 1:
            assert (
                st.state(t) == 'FOUND THE BAR'
                and st.lock == 5773
                and verdict(st, t)[0] == 'SEARCHING'
            )
    assert (
        st.pair == (5773, 5849)
        and st.side == 'L'
        and st.side_by == 'header'
        and st.ids['L'] == 'a1b2c3d4e5'
    )
    assert (
        st.uptime == 42
        and st.gain == (58, 61)
        and st.state(t) == 'FOLLOWING'
        and st.event == 'learned the header bits'
    )
    for d, (h, a, b, f, c) in enumerate(
        [(1221, 610, 608, 10221, 10), (1442, 720, 718, 10442, 10)], 1
    ):
        parse(st, f'# HOP hops={h} hit={a},{b} miss=0', t + d)
        parse(
            st,
            f'# I2S err=0 tgt=1 frames={f} conceal={c} silence=0 under=0 late=0 interp={4 + 3 * d}',
            t + d,
        )
    assert (
        [st.hist[k][-1] for k in ('a', 'b', 'hops')] == [110, 110, 221]
        and st.fps == 221
        and st.missed_min() == 0
    )
    assert st.total['interp'] == 6
    assert (
        st.word(0, t + 2) == 'OK'
        and verdict(st, t + 2) == ('GOOD', '')
        and round(st.missed(0) * 1000) == 5
    )
    parse(st, '# HOP hops=1663 hit=830,815 miss=0', t + 3)  # B: 97 of 110.5
    assert (
        st.word(1, t + 3) == 'WEAK'
        and verdict(st, t + 3)[0] == 'WEAK'
        and '5849.35 MHz misses' in verdict(st, t + 3)[1]
    )
    parse(st, '# HOP hops=1884 hit=940,880 miss=0', t + 4)  # B: 65 of 110.5
    assert st.word(1, t + 4) == 'BAD' and verdict(st, t + 4)[0] == 'BAD'
    parse(st, '# HOP hops=2105 hit=1050,985 miss=0 busy=0,36', t + 5)
    assert verdict(st, t + 5) == ('DISTURBED', '5849.35 MHz busy with Wi-Fi 36 %'), verdict(
        st, t + 5
    )
    v = Verdict()
    assert (
        v.update('GOOD', '', 0) is None
        and v.update('BAD', 'x', 1) == 'GOOD'
        and v.update('GOOD', '', 2) is None
    )
    assert v.word == 'BAD' and v.update('GOOD', '', 12) == 'BAD' and v.line() == 'Link: GOOD'
    parse(st, '# HOP hops=0 hit=5,7 miss=0', t + 6)  # restarted hop schedule
    assert st.hist['a'][-1] == 5 and st.state(t + 6 + HOP_STALE_S) == 'FOUND THE BAR'
    parse(st, '# LOST 5773.35', t + 7)
    assert st.state(t + 7) == 'LOST THE BAR' and verdict(st, t + 13) == (
        'BAD',
        'lost the bar 6 s ago',
    )
    parse(st, '# I2S err=0 tgt=1 frames=20000 conceal=20 silence=0 under=3 late=0', t + 8)
    parse(st, '# I2S err=0 tgt=1 frames=20221 conceal=20 silence=0 under=5 late=0', t + 9)
    assert st.dry_min() == 5
    parse(st, '# ERR feed list', t + 5)
    assert st.feed_ok is False and feed_cmds('sub', False) == ['chan bass']
    parse(
        st,
        '# OK feed list=left-front,left-side,left-top,sub,right-front,right-side,right-top,centre default=centre',
        t + 6,
    )
    assert st.feed_ok and feed_cmds('sub', True) == ['feed sub'] and list(FEEDS)[0] == 'centre'
    assert feed_cmds('centre', False) == ['chan right', 'i2s src l1'] and feed_cmds(
        'centre', True
    ) == ['feed centre']
    parse(st, '# OK freq=5773 dump=1 feed=centre autoplay=1', t + 7)
    assert st.feed == 'centre' and st.autoplay is True
    parse(st, '# OK feed=sub stream=L car=1', t + 7)
    assert st.feed == 'sub' and st.hdr_min(t + 7) is None  # no header counts from this firmware
    parse(st, '# OK freq=5773 dump=1 hdrok=1000 hdrfix=2 hdrfail=1', t + 7)
    parse(st, '# OK freq=5773 dump=1 hdrok=1550 hdrfix=3 hdrfail=4', t + 12)
    assert [st.total[k] for k in ('hdrok', 'hdrfix', 'hdrfail')] == [550, 1, 3]
    assert st.hdr_min(t + 12) == 3 and st.hdr_min(t + 80) == 0
    assert spark([0, 4, 8], 3) == ' ▄█'
    sim, sst = SimPort('oldfw'), State()
    sim.write(b'stats\nchan\ni2s\nfeed list\n')
    for ln in sim.read(1 << 16).decode().splitlines():
        parse(sst, ln, t)
    assert sst.dump and sst.chan == 'left' and sst.i2s and sst.feed_ok is False

    def step(cmds=(), back=0, at=t):  # commands, then the sim's clock moved on by `back` s
        sim.write(''.join(c + '\n' for c in cmds).encode())
        sim.lock_t, sim.last = sim.lock_t - back, 0
        for ln in sim.read(1 << 16).decode().splitlines():
            parse(sst, ln, at)

    step(['chan'], 10)  # following from the stored pair
    step(['chan'])
    assert (
        sst.pair == (5773, 5849)
        and sst.bar() == 'a1b2c3d4e5 / a1b2c3d4e6'
        and sst.side_by == 'header'
    )
    assert sst.saved() and sst.stored is None and sst.state(t) == 'FOLLOWING'
    sst.storing = True  # s on an unchanged pair: stored, count as it was
    sim.count -= 1
    step(['store'])
    assert sst.stored == sst.pair and sst.count == 4
    sst.clear_t = t  # Forget bar: forget, then auto
    step(CLEAR)
    assert sst.have == 0 and sst.bar() == 'none yet' and not sst.saved() and sst.req == 2
    step(['chan'], 4, t + 4)  # learned, found, pair stored, side, following
    assert sst.clear_s == 4 and sst.bar() == 'a1b2c3d4e5 / a1b2c3d4e6' and sst.side == 'L'
    assert not sst.saved() and sst.count == 1
    step([], 3)  # verified: stored
    step(['chan'])
    assert sst.saved() and sst.count == 2
    # p: play on this PC from the same port, records on; without an audio device it still takes the records
    live, buf = None, bytearray()

    def send(*cmds, user=False):
        sim.write(''.join(c + '\n' for c in cmds).encode())

    text = lambda s: parse(sst, s.strip(), t)
    nodev = lambda: (_ for _ in ()).throw(OSError('PulseAudio: cannot connect'))
    live = pc_play(live, send, sst, nodev)
    sim.rec_t -= 1
    for _ in range(4):  # a second of records is about 180 kB
        pump(sim, buf, text, live)
    assert (
        live
        and sim.rec
        and 221 <= live.player.records < 240
        and sst.pc.startswith('WARN No sound output')
        and sst.dump
    )
    live = pc_play(live, send, sst)
    pump(sim, buf, text, live)
    assert live is None and not sim.rec and sst.pc == '' and sst.uptime is not None
    nosd = lambda: (_ for _ in ()).throw(ImportError('no sounddevice', name='sounddevice'))
    live = pc_play(None, send, sst, nosd)
    assert sst.pc == 'WARN No sound output on this PC. Run: pip install sounddevice'
    pc_play(live, send, sst)
    nostart = play.Null()  # a pulled output whose start fails (a WASAPI host error) plays to Null
    nostart.start = lambda pull: (_ for _ in ()).throw(OSError('Unanticipated host error'))
    live = pc_play(None, send, sst, lambda: nostart)
    assert (
        sst.pc == 'WARN No sound output on this PC (Unanticipated host error). Packets still flow.'
    )
    assert isinstance(live.out, play.Null) and not hasattr(live.out, 'start')
    pc_play(live, send, sst)
    # a missing package disables p only
    saved, player = hide_modules('numpy'), sys.modules.pop('open_ensemble_play')
    try:
        mod, err = load_player()
    finally:
        restore_modules(saved, 'numpy')
        sys.modules['open_ensemble_play'] = player
    assert mod is None and err == 'ERROR Play on PC needs numpy. Run: pip install numpy', err


def hide_modules(*names):
    """Make `import name` fail, for name and its submodules; returns what restore_modules() puts back."""
    saved = {k: sys.modules.pop(k) for k in list(sys.modules) if k.split('.')[0] in names}
    for n in names:
        sys.modules[n] = None
    return saved


def restore_modules(saved, *names):
    for n in names:
        sys.modules.pop(n, None)
    sys.modules.update(saved)


async def selftest_ui(App):
    """Every sim scenario at 80x24 and 132x30 through Pilot: verdict words, button states, status lines, and none of
    the never-shown words on screen; then the missing-package paths. Returns the number of scenario runs."""
    global play, PLAY_ERR
    nodev = lambda: (_ for _ in ()).throw(OSError('no audio device'))
    nosd = lambda: (_ for _ in ()).throw(ImportError('no sounddevice', name='sounddevice'))
    runs = [0]

    async def run(scen, size, body, open_out=nodev, app_cls=App):
        clock = Clock(frozen=True)
        sim = SimPort(scen, clock)
        app = app_cls(sim_connect(sim), *sim_connect(sim)(), clock=clock, open_out=open_out)
        async with app.run_test(size=size) as pilot:

            async def go(secs):
                for _ in range(secs):
                    clock.skip(1)
                    await pilot.pause(0.02)
                    app.tick()
                await pilot.pause(0.05)
                app.tick()

            def check(*words):
                text = screen_text(app)
                for w in words:
                    assert w in text, f'{scen} {size}: {w!r} not on screen\n{text}'
                bad = NEVER.search(text)
                assert not bad, f'{scen} {size}: never-shown {bad.group()!r} on screen\n{text}'
                return text

            await go(1)
            await body(pilot, go, check, app)
            await pilot.press('q')
        runs[0] += 1

    async def normal(pilot, go, check, app):
        check('Link: SEARCHING', 'f Find bar: searching', '› Centre')
        await go(6)
        check(
            'Link: GOOD',
            'f Find bar: following',
            's Store: saved',
            'c Forget bar',
            'playing',
            'p Play on PC: off',
            'a1b2c3d4e5 / a1b2c3d4e6',
            'left (from the header)',
            'Following both channels',
            '5773.35 + 5849.35 MHz, both found',
            ' OK ',
        )
        await pilot.press('s')
        await go(1)
        check('s Store: channels 5773.35 + 5849.35 MHz saved on the board')
        await pilot.press('down', 'enter')
        await go(1)
        check('now playing')
        await pilot.press('c')
        await pilot.pause(0.05)
        check('header a1b2c3d4e5 / a1b2c3d4e6 and channel pair', 'y Clear', 'n Keep')
        await pilot.press('y')
        await go(1)
        check('c Forget bar: searching', 'Header    none yet')
        await go(6)
        check('Found again in', 'c Forget bar: found again in', 'f Find bar: following')
        await go(10)
        await pilot.press('p')
        await go(2)
        check('p Play on PC: ', 'no sound', 'packets/s', '-72', ' 1k ')  # the spectrum's axes
        await pilot.press('p')
        await go(1)
        check('p Play on PC: off')
        await pilot.press('a')
        await go(1)
        check('a Autoplay: autoplay off')
        await pilot.press('h')
        await go(1)
        check('h Output mode: 16-bit, full layers, 9 ms more delay', 'Mode      16-bit, +9 ms')
        await pilot.press('equals_sign')
        await go(1)
        check('+/- DAC gain: 1 dB', 'gain 1 dB', '+/- gain')
        app.ser.gain = 12
        app.ser.i2s_line()
        await go(1)
        await pilot.press('plus')
        check('+/- DAC gain: gain at limit, 12 dB')
        await pilot.press('v')
        check('v Spectrum: hidden')
        await pilot.press('r')
        check('press r again within 3 s')
        await pilot.press('r')
        check('r Restart: the board restarts', 'Link: OFF')

    async def mode12(pilot, go, check, app):
        """The default mode on screen and in the footer; h switches to 16-bit and the refinement rate follows."""
        await go(3)
        check('Mode      12-bit, low latency', 'h 12-bit')
        assert app.home.query_one('#mode').has_class('-lo')
        await pilot.press('h')
        await go(3)
        check('Mode      16-bit, +9 ms, refined 45 %', 'h 16-bit')
        assert app.home.query_one('#mode').has_class('-hq')

    async def mode16(pilot, go, check, app):
        """A board in the full-layer mode: 16-bit with the share of frames layer 2 refined; h goes back to 12-bit."""
        await go(1)
        check('h 16-bit')
        await go(4)
        check('Mode      16-bit, +9 ms, refined 45 %')
        app.ser.hqc[0] += 120  # a second whose layers did not come: 54 of 120 + 120 + ...
        await go(2)
        assert 0 < app.st.refined(app.clock()) < 45, app.st.refined(app.clock())
        await pilot.press('h')
        await go(1)
        check('h Output mode: 12-bit, low latency', 'Mode      12-bit, low latency', 'h 12-bit')

    async def weak(pilot, go, check, app):
        await go(12)
        check('Link: WEAK, 5849.35 MHz misses', 'WEAK')
        await go(20)
        check('Link: BAD, 5849.35 MHz misses', 'BAD')

    async def nobar(pilot, go, check, app):
        await go(3)
        check('Link: SEARCHING', 'f Find bar: searching')
        await go(28)
        check('Link: BAD, no bar found for', 'No bar heard')

    async def lost(pilot, go, check, app):
        await go(10)
        check('Link: GOOD')
        await go(24)
        check('f Find bar: lost, searching', 'Lost the bar', 'LOST THE BAR')
        await go(5)
        check('f Find bar: following')

    async def noboard(pilot, go, check, app):
        await go(5)
        check('Link: NO BOARD', 'f Find bar: no board', 'Board disconnected')
        await pilot.press('f')
        check('No board found on USB')
        await go(10)
        app.retry()
        await go(4)
        check('Link: GOOD', 'f Find bar: following')

    async def oldfw(pilot, go, check, app):
        await go(6)
        check(
            'n/a', 'This firmware has no feed list', 'Link: GOOD', 'Mode      unknown yet', 'h mode'
        )
        assert app.home.query_one('#mode').has_class('-unknown')

    async def switch(pilot, go, check, app):
        """Missed frames make the link WEAK; another feed starts its counts and the verdict from zero."""
        await go(6)
        app.ser.conceal += 30  # the board's running counter, since boot
        await go(2)
        check('Link: WEAK, 30 missed frames per minute', 'missed 30/min')
        await pilot.press('down', 'down', 'enter')  # left-side: same channels, another stream
        await go(3)
        check('Link: GOOD', 'missed 0/min', 'now playing')
        assert app.st.total['conceal'] == 0 and app.st.missed_min() == 0 and app.st.total['a'] > 0

    async def headers(pilot, go, check, app):
        """Failed burst headers per minute from the 5 s stats poll; another feed starts them from zero."""
        await go(6)
        app.ser.hdr[2] += 5
        app.poll()
        await go(2)
        assert app.st.total['hdrfail'] == 5 and app.st.total['hdrok'] > 0
        await pilot.press('down', 'down', 'enter')
        await go(3)
        assert app.st.total['hdrfail'] == 0 and app.st.hdr_min(app.clock()) is None
        for n in (0, 3):  # the first poll after the switch is the new baseline
            app.ser.hdr[2] += n
            app.poll()
            await go(2)
        assert app.st.total['hdrfail'] == 3 and app.st.hdr_min(app.clock()) == 3
        check(
            '3 failed per minute' if app.size.width >= 120 else 'headers failed 3/min', 'Link: GOOD'
        )

    for size in ((80, 24), (132, 30)):
        for scen, body in (
            ('normal', normal),
            ('weak', weak),
            ('nobar', nobar),
            ('lost', lost),
            ('noboard', noboard),
            ('oldfw', oldfw),
            ('normal', switch),
            ('normal', headers),
            ('normal', mode12),
            ('hq', mode16),
        ):
            await run(scen, size, body, nosd if size[0] == 80 and scen == 'normal' else nodev)
    n = runs[0]

    # Play on PC through a child process (a stand-in for open_ensemble_play.py --ipc): the port moves to it, its
    # `# PLAY` line fills the panel, a command goes to its stdin and its reply comes back, p stops it and the port is
    # opened again; a child that has no sound output says so and the port is opened again
    child = (
        'import sys\n'
        "print('# OK dump=1 rec=1 mode=4 feed=centre autoplay=1', flush=True)\n"
        "print('# PLAY backend=Wasapi device=23.5 buffer=25 rate=221 records=221 late=0 underruns=0 dry=2 '\n"
        "      'concealed=3 cuts=1 gap=11 dropped=0', flush=True)\n"
        'for ln in sys.stdin:\n'
        "    if ln.strip() == 'autoplay off':\n"
        "        print('# OK dump=1 autoplay=0', flush=True)\n"
    )
    nosound = "print('# PLAY WARN No sound output on this PC (no audio device).')"

    async def until(pilot, cond):  # the child runs on the real clock
        for _ in range(200):
            if cond():
                return
            await pilot.pause(0.05)
        raise AssertionError('child: timed out')

    async def childplay(pilot, go, check, app):
        await go(6)
        sim = app.ser
        await pilot.press('p')
        c = app.live
        assert isinstance(c, Child) and app.ser is c, app.ser
        await until(pilot, lambda: c.f and app.pending is None)
        await go(1)
        check('p Play on PC: on', 'playing (WASAPI)', '221 packets/s', 'ran dry 2', 'buffer 25 ms')
        await pilot.press('a')
        await until(pilot, lambda: 'autoplay off' in app.status)
        await pilot.press('p')
        await go(1)
        check('p Play on PC: off')
        assert c.p.returncode == 0 and app.ser is sim and app.live is None and not app.st.gone

    # a child slow to answer (WASAPI shared mode opens in about 3 s): no reply timeout meanwhile; its stream then
    # starts with a line of its own that is not `#` text, a record the board cut short (a header without its payload)
    # and a record split across two reads, whose payload holds newlines: the line is the child's `said` (not the end
    # of its stream), no payload byte reaches the screen as text, and the child plays on
    pay = bytes([10, 65] * (PCM_BYTES // 2))
    rec = PCM_HDR.pack(PCM_MAGIC, 2, 9040, 3000, 14, 3, 0, bytes(9), 20, 5773, zlib.crc32(pay))
    rec += pay
    slow = (
        'import sys, time\n'
        'o = sys.stdout.buffer\n'
        'time.sleep(1.5)\n'
        f'r = {rec!r}\n'
        f"o.write(b'# OK dump=1 rec=1 mode=4\\nplayer note\\n' + {rec[:40]!r} + r[:400])\n"
        'o.flush()\n'
        'time.sleep(0.3)\n'
        "o.write(r[400:] + b'# PLAY backend=Wasapi device=23.5 buffer=25 rate=221 records=1 late=0 underruns=0 '\n"
        "        b'dry=0 concealed=0 cuts=0 gap=11 dropped=0\\n')\n"
        'o.flush()\n'
        'sys.stdin.read()\n'
    )

    async def childslow(pilot, go, check, app):
        await go(6)
        await pilot.press('p')
        c = app.live
        await go(6)  # the reply allowance on the screen's clock, before the child's first byte
        assert c.p.poll() is None and not c.f and 'did not answer' not in app.status, app.status
        await until(pilot, lambda: c.f)
        await go(1)
        assert app.live is c and app.ser is c and c.p.poll() is None, app.live
        assert c.said == 'player note', c.said
        assert 'did not answer' not in app.status and 'stopped' not in app.status, app.status
        await pilot.press('p')
        await go(1)
        assert c.p.returncode == 0 and app.live is None

    async def childfail(pilot, go, check, app):
        await go(6)
        sim = app.ser
        await pilot.press('p')
        await until(pilot, lambda: app.live is None)
        await go(1)
        check('p Play on PC: off', 'No sound output on this PC (no audio device)')
        assert app.ser is sim and not app.st.gone

    for body, code in ((childplay, child), (childslow, slow), (childfail, nosound)):
        await run(
            'normal',
            (80, 24),
            body,
            app_cls=lambda *a, code=code, **k: App(
                *a, child=lambda port, feed: [sys.executable, '-c', code], **k
            ),
        )

    async def numpy_missing(pilot, go, check, app):
        check('p Play on PC: no numpy')
        await pilot.press('p')
        check('Play on PC needs numpy')

    saved_play = play, PLAY_ERR
    play, PLAY_ERR = None, 'ERROR Play on PC needs numpy. Run: pip install numpy'
    try:
        await run('normal', (80, 24), numpy_missing)
    finally:
        play, PLAY_ERR = saved_play

    import tempfile

    with tempfile.TemporaryDirectory() as d:
        # --log: board lines and sent commands, with the PC time
        with open(os.path.join(d, 'walk.log'), 'a', buffering=1) as f:

            async def logged(pilot, go, check, app):
                await go(3)
                check('log: walk.log')

            await run('normal', (80, 24), logged, app_cls=lambda *a, **k: App(*a, logf=f, **k))
        log = open(f.name).read().splitlines()
    assert re.match(r'\d{4}-\d\d-\d\d \d\d:\d\d:\d\d\.\d{3} > records off$', log[0]), log[:3]
    assert any(ln.endswith('> trace on') for ln in log) and log[-1].endswith('> trace off'), log[
        -3:
    ]
    assert any(' # OK acq ' in ln for ln in log) and any(' # HOP ' in ln for ln in log), log

    return n


def selftest():
    import asyncio

    selftest_parser()
    saved = hide_modules('textual')
    try:
        main(['--sim'])
        raise AssertionError('runs without textual')
    except SystemExit as e:
        assert e.code == 'The tool needs Textual. Run: pip install textual', e.code
    finally:
        restore_modules(saved, 'textual')
    try:
        App = ui()
    except ImportError:
        print('selftest ok (textual not installed: screen checks skipped)')
        return
    n = asyncio.run(selftest_ui(App))
    print(f'selftest ok ({n} scenario runs)')


def main(argv=None):
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument('--port', help='serial port (default: the ESP32-C5 USB-Serial-JTAG port)')
    ap.add_argument(
        '--sim',
        nargs='?',
        const='normal',
        choices=SimPort.SCENARIOS,
        help='simulated board, no hardware',
    )
    ap.add_argument(
        '--screenshot',
        metavar='SVG',
        help='save the simulated screen, following with PC playback on',
    )
    ap.add_argument(
        '--size', default='80x24', help='screenshot size, columns x rows (default 80x24)'
    )
    ap.add_argument(
        '--log',
        metavar='FILE',
        help='append board lines and sent commands with PC time; turns on the trace',
    )
    ap.add_argument(
        '--backend',
        choices=getattr(play, 'BACKENDS', None),
        help='Play on PC audio output (default as open_ensemble_play.py)',
    )
    ap.add_argument('--selftest', action='store_true')
    a = ap.parse_args(argv)
    if a.selftest:
        return selftest()
    try:
        App = ui()
    except ImportError:
        sys.exit('The tool needs Textual. Run: pip install textual')
    if a.screenshot:
        import asyncio

        return asyncio.run(
            screenshot(
                App, a.sim or 'normal', a.screenshot, tuple(int(x) for x in a.size.split('x'))
            )
        )
    if a.sim:
        connect = sim_connect(SimPort(a.sim))
        ser, name = connect()
    else:
        try:
            import serial  # noqa: F401
        except ImportError:
            sys.exit('The tool needs pyserial. Run: pip install pyserial')
        if not a.port and len(c5_ports()[1]) > 1:
            print('Several boards found. Pick one, or pass --port.')
            a.port = pick_port()
        connect = port_connect(a.port)
        try:
            ser, name = connect()
        except Exception:
            ser, name = None, a.port or ''
    player = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'open_ensemble_play.py')
    app = App(
        connect,
        ser,
        name,
        open_out=a.backend and (lambda: play.open_out(backend=a.backend)),
        logf=a.log and open(a.log, 'a', buffering=1),
        # Play on PC: the player as a child process on the board's port; on the simulated board in this process
        child=None
        if a.sim
        else lambda port, feed: (
            [sys.executable, player, '--ipc', '--port', port]
            + (['--feed', feed] if feed else [])
            + (['--backend', a.backend] if a.backend else [])
        ),
    )
    try:
        app.run()
    finally:
        if app.ser is not None:
            app.ser.close()
        if app.logf:
            app.logf.close()


if __name__ == '__main__':
    main()
