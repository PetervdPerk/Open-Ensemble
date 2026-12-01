# Contributing

Open-Ensemble is a hobby project: open firmware for an ESP32-C5 that receives RSL-SRD, the stream a Samsung soundbar sends to its rear speakers and subwoofer, and plays one channel of it on an I2S DAC. The PC tools set the board up and show what it receives. How RSL-SRD works is in [docs/PROTOCOL.md](docs/PROTOCOL.md), the firmware in [docs/CODE.md](docs/CODE.md).

It is a receiver and stays one. The firmware calls no transmit routine and holds the transmitter off. Contributions that keep it that way are welcome.

## Boards

The Seeed Studio XIAO ESP32-C5 is the focus: it is the board the author tests on, with a HW-Q990F. Other ESP32-C5 boards get minimal support. A section for another board in [docs/HARDWARE.md](docs/HARDWARE.md) (pins, antenna, the loopback pads to leave free) is welcome, but it is tested only by whoever wrote it.

## How work is organised

- **Issues** for faults, questions, antenna and range reports, and ideas. [docs/DIAGNOSIS.md](docs/DIAGNOSIS.md) shows how to find the cause of a dropout or audio fault yourself first.
- **Pull requests** for changes. A fix comes with a test that fails without it; a new feature comes with a test of its logic. Keep a pull request to one change.
- **The host suite** runs the firmware's own sources on the PC and must pass.
- **Firmware builds** must build cleanly with ESP-IDF 6.0.1. Parts the host suite does not cover (the capture ring, the radio and PHY calls, the I2S driver, USB) need a check on a board; say in the pull request what you ran.

## Build and test

The firmware builds with ESP-IDF 6.0.1 (README, "Build and flash"):

```
cd firmware && idf.py set-target esp32c5 && idf.py build
```

The host tests need pytest, pytest-xdist, numpy, a C compiler and ESP-IDF for its copy of Unity:

```
python3 -m pytest -n auto tests
```

Expected result: `23 passed`. How the tests work and how to add one is in [tests/README.md](tests/README.md). The fixtures are one short recording of header-only bursts during silence; everything else is synthetic ([tests/testdata/README.md](tests/testdata/README.md)). A new test case builds its input with `tests/enc.h` and `tests/mod.h` from a fixed seed; recordings are not added.

`tests/enc.h` and `tests/mod.h` are test instruments that build vectors for the decoder; no RF path; work that drives a radio with them is out of scope.

## Reporting a reception or audio bug

Open an issue with:

- the bar model and the speakers connected to it;
- the board, the antenna and where the board stands relative to the bar;
- the firmware commit (`git rev-parse --short HEAD`);
- a board log: `./tools/open_ensemble_tool.py --log board.log` while the problem happens;
- for a decode or audio fault, a recording of the decoded frames with each carrier's symbols: `./tools/open_ensemble_play.py --feed <feed> --cmd 'mode sympcm' --raw run.bin` for 30 to 60 s; the board keeps playing; send `mode pcm` afterwards;
- what was playing (source, sound mode, music, film or test tones).

Attach the files to the issue; do not commit them. The recording holds the audio your bar was sending, so share what you are comfortable with.

**An open question.** The fixed pattern in the burst header is not understood ([docs/PROTOCOL.md](docs/PROTOCOL.md#47-what-the-fixed-pattern-could-be), 4.7 What the fixed pattern could be). The setup tool's Header row from another bar of the family, with the bar's model name, helps settle it; an issue with just that is welcome.

## What the project accepts

- Fixes, each with a test that fails without it.
- Support for another ESP32-C5 board, with a section in [docs/HARDWARE.md](docs/HARDWARE.md).
- Player backends for the PC tools.
- Documentation corrections, docs/PROTOCOL.md included, as for any other file.
- Antenna and range reports: the board, the antenna, the distance to the bar and the miss rate the tool shows.

## What it does not take

- Anything that sends on RSL-SRD: transmit features, pairing with or impersonation of a speaker or the bar, replies to the bar, radio configuration that enables the transmitter.
- Features whose source is vendor firmware, documentation or filings.
- Citations of vendor manuals, datasheets or filings.

## Code style

C follows the repository's [.clang-format](.clang-format) (LLVM-based, 4 spaces, 100 columns), formatted with clang-format 23.1.5; run `clang-format -i` on the C files you change. Python in `tools/` and `tests/` is formatted with ruff format 0.17.6, configured in [pyproject.toml](pyproject.toml) (100 columns, single quotes); run `ruff format` on the Python files you change. Install both and run the check:

```
python3 -m pip install --user clang-format==23.1.5 ruff==0.17.6
sh tests/format.sh
```

Pull requests are expected to pass that check; the test suite runs it as `test_format`.

Writing: plain words, short sentences. A statement about RSL-SRD is tagged with what it rests on: measured, inferred or open. Comments and documentation describe the system as it is.

## Licence

GPL-3.0-only. New source files start with `SPDX-License-Identifier: GPL-3.0-only` in a comment. Commits carry a Signed-off-by line (`git commit -s`), the Developer Certificate of Origin 1.1 (https://developercertificate.org/): the contribution is your own work or properly licensed, and no vendor firmware, documentation or filing was used as a source.
