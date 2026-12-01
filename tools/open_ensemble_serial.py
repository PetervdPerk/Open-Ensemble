#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""Serial link to the Open-Ensemble receiver: port discovery and opening without line toggles, the feed table, and the
parser of the record stream the firmware sends over USB-Serial-JTAG. open_ensemble_tool.py and open_ensemble_play.py
import it; run it with --selftest to check the record parser.

Record (little endian): magic "OQRX", u32 seq, u64 t_us (first sample, free-running
us clock), u32 len (bytes = complex samples), u32 crc32 of the payload, u16 MHz,
u8 MS/s, u8 lane, u8 gain, u8 flags (1 = burst dropped because the slot was still busy
with the previous burst after the cut had waited in the ring about 4.5 ms: header only,
crc field = burst length; 2 = cut at the slot size; 4 = early cut in the PCM modes, ending
a short tail after the plain L0/L1 set), then len payload bytes.
Text lines from the firmware start with '#'. Symbol records ("OQSY", mode sym) carry 'carrier' in the header dict;
PCM records ("OQPC", mode pcm) are returned only with records(..., pcm=True).

Payload byte: low nibble Q, high nibble I, each a 4-bit two's complement code v
(the ADC sign bit plus three ADC bits below it, truncated). unpack() maps it to (v + 0.5) / 8,
so full scale is 1.0 and the truncation offset is removed; conj=True negates Q.
"""

import struct
import sys
import time
import zlib

try:
    import numpy as np
except ImportError:  # open_ensemble_tool.py shares this module and needs only pyserial
    np = None

MAGIC, SYM_MAGIC, PCM_MAGIC = b'OQRX', b'OQSY', b'OQPC'
HDR = struct.Struct('<4sIQIIHBBBB')
SYM_HDR = struct.Struct('<4sIQHBBhHI')  # magic, seq, t_us, n, carrier, q, cfo_10hz, freq_mhz, crc
# magic, seq, t_us, n, nseg, present, seg, header, q, freq_mhz, crc
PCM_HDR = struct.Struct('<4sIQHBBI9sBHI')
PCM_BYTES = 2 * 192 * 2  # L0, L1: 192 int16 each


# Feeds in the selector, in order: key -> (label, `feed <name>` argument, fallback commands for firmware without
# `feed`). `chan bass` also sets `i2s src l1`, `chan left|right` set `i2s src l0`. Feeds without a fallback (None)
# are offered only when the firmware answers `feed list` with `# OK`. The first one, `centre`, is the firmware's
# default feed (nothing stored) and the selector's start.
FEEDS = {
    'centre': ('Centre channel (mono)', 'centre', ['chan right', 'i2s src l1']),  # right group L1
    'left-front': ('Left rear, front driver', 'left-front', ['chan left']),  # left group L0
    'left-side': ('Left rear, side driver', 'left-side', None),  # left group U1
    'left-top': ('Left rear, top driver (ceiling)', 'left-top', None),  # left group U0
    'sub': ('Subwoofer feed', 'sub', ['chan bass']),  # left group L1
    'right-front': ('Right rear, front driver', 'right-front', ['chan right']),  # right group L0
    'right-side': ('Right rear, side driver', 'right-side', None),  # right group U1
    'right-top': ('Right rear, top driver (ceiling)', 'right-top', None),  # right group U0
}


def feed_cmds(key, feed_ok):
    label, name, fallback = FEEDS[key]
    return [f'feed {name}'] if feed_ok or fallback is None else fallback


def c5_ports():
    """All serial ports, and those of an ESP32-C5 USB-Serial-JTAG unit (303a:1001)."""
    from serial.tools import list_ports

    ports = list(list_ports.comports())
    return ports, [
        p for p in ports if (p.vid, p.pid) == (0x303A, 0x1001) or 'JTAG' in (p.description or '')
    ]


def pick_port():
    """The single ESP32-C5 USB-Serial-JTAG port (303a:1001); several: list them and ask."""
    ports, c5 = c5_ports()
    if len(c5) == 1:
        return c5[0].device
    for i, p in enumerate(c5 or ports):
        print(f'{i}: {p.device}  {p.description}  {p.hwid}')
    if not (c5 or ports):
        sys.exit('no serial ports found; plug in the board or use --port')
    if not c5:
        sys.exit('no ESP32-C5 USB-Serial-JTAG port (303a:1001) found; use --port')
    return c5[int(input('port number: '))].device


def open_port(path, cmds=(), timeout=0.1):
    """Open the receiver's port without moving DTR or RTS (on the C5 a line toggle resets the chip into a ROM hang,
    ESP-IDF #18089) and send cmds. Each command goes after a newline, which ends any echo junk the port open left in
    the receiver's line buffer."""
    import serial

    if sys.platform == 'win32':
        # serialwin32 applies DTR/RTS through the DCB in its open: handshake modes would assert both lines and
        # block writes on DSR/CTS, so open with both released (DTR_/RTS_CONTROL_DISABLE, no flow control)
        ser = serial.Serial(None, 115200, timeout=timeout)
        ser.dtr = ser.rts = False
        ser.port = path
        ser.open()
    else:  # with both handshakes on, pyserial leaves both lines as they are
        ser = serial.Serial(path, 115200, timeout=timeout, dsrdtr=True, rtscts=True)
    for c in cmds:
        ser.write(b'\n' + c.encode() + b'\n')
        time.sleep(0.05)
    return ser


def unpack(payload, conj=False):
    b = np.frombuffer(payload, np.uint8).astype(np.int16)
    q = ((b & 15) ^ 8) - 8
    i = ((b >> 4) ^ 8) - 8
    return ((i + 0.5) + (-1j if conj else 1j) * (q + 0.5)).astype(np.complex64) / 8


def resync(buf, end):
    """Where the next record starts inside buf[4:end + 3] (-1: nowhere). A record whose CRC fails while it holds the
    start of another record was cut short: the board drops USB writes while the host does not read the port (a header
    without its payload, or part of one), and the parser goes on from that record rather than reading its bytes as
    text."""
    return min(
        (j for j in (buf.find(m, 4, end + 3) for m in (MAGIC, SYM_MAGIC, PCM_MAGIC)) if j >= 0),
        default=-1,
    )


def records(buf, text, pcm=False):
    """Parse as many records as possible from bytearray buf (consumed in place).
    Yields (header dict, payload bytes or None); text lines go to text(). Symbol records
    have 'carrier' in the header dict and the packed symbols as payload."""
    while True:
        k = min(
            (j for j in (buf.find(MAGIC), buf.find(SYM_MAGIC), buf.find(PCM_MAGIC)) if j >= 0),
            default=-1,
        )
        pre = buf if k < 0 else buf[:k]
        nl = pre.rfind(b'\n')
        if nl >= 0:
            for line in bytes(pre[:nl]).decode(errors='replace').splitlines():
                if line.strip():
                    text(line)
            del buf[: nl + 1]
            continue
        if k < 0:
            if len(buf) > 4096:  # garbage without newline: keep the tail only
                del buf[:-3]
            return
        if k:
            del buf[:k]
        if buf[:4] == PCM_MAGIC:
            if len(buf) < PCM_HDR.size + PCM_BYTES:
                return
            m, seq, t, n, nseg, present, seg, hdr, q, mhz, crc = PCM_HDR.unpack_from(buf)
            end = PCM_HDR.size + PCM_BYTES
            payload = bytes(buf[PCM_HDR.size : end])
            if nseg > 16 or present > 3:
                del buf[:1]
                continue
            crc_ok = zlib.crc32(payload) == crc
            j = -1 if crc_ok else resync(buf, end)
            del buf[: j if j > 0 else end]
            if pcm:
                yield (
                    dict(
                        pcm=True,
                        seq=seq,
                        t_us=t,
                        n=n,
                        nseg=nseg,
                        present=present,
                        seg=seg,
                        header=hdr.hex(),
                        q_deg=q / 4,
                        freq_mhz=mhz,
                        crc_ok=crc_ok,
                    ),
                    payload,
                )
            continue
        if buf[:4] == SYM_MAGIC:
            if len(buf) < SYM_HDR.size:
                return
            m, seq, t, n, car, q, cfo, mhz, crc = SYM_HDR.unpack_from(buf)
            nb = (n + 3) // 4
            if car > 1 or n > 8192:
                del buf[:1]
                continue
            if len(buf) < SYM_HDR.size + nb:
                return
            end = SYM_HDR.size + nb
            payload = bytes(buf[SYM_HDR.size : end])
            crc_ok = zlib.crc32(payload) == crc
            j = -1 if crc_ok else resync(buf, end)
            del buf[: j if j > 0 else end]
            yield (
                dict(
                    seq=seq,
                    t_us=t,
                    n=n,
                    carrier=car,
                    q_deg=q / 4,
                    cfo_hz=cfo * 10,
                    freq_mhz=mhz,
                    crc_ok=crc_ok,
                ),
                payload,
            )
            continue
        if len(buf) < HDR.size:
            return
        m, seq, t, n, crc, mhz, rate, lane, gain, flags = HDR.unpack_from(buf)
        if n > 1 << 17 or rate not in (4, 8, 10, 20, 40):
            del buf[:1]  # false magic: resync
            continue
        if len(buf) < HDR.size + n:
            return
        payload = bytes(buf[HDR.size : HDR.size + n]) if not flags & 1 else None
        del buf[: HDR.size + n]
        yield (
            dict(
                seq=seq,
                t_us=t,
                n=n if not flags & 1 else crc,
                freq_mhz=mhz,
                rate=rate,
                lane=lane,
                gain=gain,
                flags=flags,
                crc_ok=payload is None or zlib.crc32(payload) == crc,
            ),
            payload,
        )


def selftest():
    iq = unpack(bytes([0x00, 0x7F, 0x88, 0xF1]))
    assert np.allclose(iq * 8, [0.5 + 0.5j, 7.5 - 0.5j, -7.5 - 7.5j, -0.5 + 1.5j])
    pay = bytes(range(10))
    rec = HDR.pack(MAGIC, 7, 123456, len(pay), zlib.crc32(pay), 5773, 4, 1, 54, 0) + pay
    drop = HDR.pack(MAGIC, 8, 130000, 0, 9000, 5773, 4, 1, 54, 1)
    sym = (
        SYM_HDR.pack(SYM_MAGIC, 9, 130100, 5, 1, 20, -300, 5773, zlib.crc32(b'\x1b\xc0'))
        + b'\x1b\xc0'
    )
    buf = bytearray(b'# hello\nxxOQRXjunk' + rec + b'# status\n' + drop + sym + rec[:5])
    lines = []
    got = list(records(buf, lines.append))
    assert lines == ['# hello', '# status'], lines
    assert [h['seq'] for h, _ in got] == [7, 8, 9] and got[0][1] == pay and got[0][0]['crc_ok']
    assert got[1][1] is None and got[1][0]['n'] == 9000 and buf == bytearray(rec[:5])
    assert got[2][0]['carrier'] == 1 and got[2][0]['cfo_hz'] == -3000 and got[2][0]['crc_ok']
    # records the board cut short (a PCM header alone, a symbol record without its last bytes) before whole ones
    # whose payloads hold newlines: each cut one comes out damaged, the whole ones intact, no payload byte as text
    pp = bytes([10, 65] * (PCM_BYTES // 2))
    pcm = PCM_HDR.pack(PCM_MAGIC, 5, 1000, 3000, 14, 3, 0, bytes(9), 20, 5773, zlib.crc32(pp)) + pp
    sp = b'\n#\nA' * 25
    sym = SYM_HDR.pack(SYM_MAGIC, 6, 2000, 400, 0, 20, 0, 5773, zlib.crc32(sp)) + sp
    buf, lines = bytearray(pcm[:40] + pcm + b'# t=1\n' + sym[:-30] + sym + b'# t=2\n'), []
    got = [(h['seq'], h['crc_ok']) for h, _ in records(buf, lines.append, pcm=True)]
    assert got == [(5, False), (5, True), (6, False), (6, True)], got
    assert lines == ['# t=1', '# t=2'], lines
    print('open_ensemble_serial selftest OK')


if __name__ == '__main__':
    if sys.argv[1:] != ['--selftest']:
        sys.exit(__doc__)
    if np is None:
        sys.exit('needs numpy: pip install numpy')
    selftest()
