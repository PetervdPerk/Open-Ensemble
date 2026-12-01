# Host tests

Each C test `#include`s the firmware sources it covers, so the code under test is the code that runs on the board; a few empty ESP-IDF header stubs stand in for the rest. The C tests use Unity from ESP-IDF's `components/unity`; pytest runs them.

## Run

Prerequisites: Linux (the sanitizer builds run under `setarch -R`), python3, pytest, pytest-xdist, numpy, `cc`, and an ESP-IDF checkout in `IDF_PATH` (default `~/esp/esp-idf`). From the repository root:

```
python3 -m pytest -n auto tests
```

Expected result: `23 passed` (9 C tests, each built with `-O2` and with AddressSanitizer and UndefinedBehaviorSanitizer, the three tools' `--selftest`, `test_say_fits` and `test_format`). `-k acq` selects one test. To see Unity's line per case, build one by hand from `tests/` (`acq_test.c` also needs the stub headers that `test_host.py` writes):

```
U=${IDF_PATH:-$HOME/esp/esp-idf}/components/unity/unity/src
cc -O2 -Wall -DUNITY_INCLUDE_DOUBLE -I$U -o /tmp/demod_test demod_test.c $U/unity.c -lm && /tmp/demod_test
```

## Tests

| Test | Checks |
|---|---|
| `acq_test.c` | the acquisition on a simulated radio and clock: header decode and the constant header bits, sync search, AGC and lanes, gain search, scan, partner sweep, alias and repair, hop grid, side check and mute, third-group rejection, lock loop scenarios, NVS store and load (never while audio plays) |
| `demod_test.c` | the demodulator on synthetic bursts and on `iq.bin`: timing, carrier offset, `q`, rejects, decoding in pieces equal to one call, clipped and shifted bursts, any record length |
| `demod_bench.c` | every symbol of 300 synthetic audio bursts against a pinned hash, so an optimisation of the demodulator changes no output |
| `sym_test.c` | symbol records (`syn.h`'s synthetic stream, or a `run.bin` given as argument): the test encoder reproduces every passing segment and carrier, every decoded sample follows the rule, padding copies, header checks against the stream's known header errors |
| `gate_test.c` | the gate on 600 synthetic IQ records (onset, close, floor, DC, AGC input; statistics against `gate_golden.txt`) and on edge cases of block powers, hops and lane switches |
| `i2s_test.c` | playout ring, concealment, underruns, late frames, restore from the padding copy, clock trim, the anchor, the full-layer mode, the divider rule, a stalled DMA |
| `pcm_test.c` | the audio decode on encoded bursts: round trip of every shift, layer set and stream mix; full scale at every exponent through layers 0-3 without a wrap; bit errors corrected or rejected; cut, foreign and random bursts; the layer reach; the whole-burst rule; the header code |
| `replay_test.c` | the IQ records of `iq.bin` and `syn.h`'s symbol records through the demodulator and decoders, line by line against `golden.txt`; quiet blocks, padding copy, refinement layers 0-3 against the encoded samples, the other carrier's head |
| `usb_test.c` | the send task never waits for USB: lines and records are skipped and counted instead |
| `test_say_fits` | every `say()` format at its widest fits `SAY_MAX` |
| `test_selftest` | each tool's `--selftest` |
| `test_format` | `format.sh`: the C sources as clang-format 23.1.5 leaves them and the Python as ruff format 0.17.6 leaves them; a tool that is not installed at that version is skipped, the test when both are |

`enc.h` (the test encoder), `mod.h` (symbols to the receiver's 4-bit IQ) and `syn.h` (a stream of symbol records built with `enc.h`) are test instruments that build vectors for the decoder; no RF path; work that drives a radio with them is out of scope.

## Fixtures

`testdata/` holds one short recording of header-only bursts during silence (`iq.bin`); everything else is synthetic, built by the tests from fixed seeds with `enc.h` and `mod.h`. [testdata/README.md](testdata/README.md) lists each file and its content.

A reporter's `run.bin` (CONTRIBUTING.md, "Reporting a reception or audio bug") runs through `sym_test run.bin` (every segment re-encoded and checked) and plays with `tools/open_ensemble_play.py --file run.bin`. It stays out of the tree: a fault it shows becomes a synthetic case built with `enc.h` (and `mod.h` for IQ) in the test that covers it.

After an intended change to the demodulator or a decoder, regenerate `golden.txt` with `cd tests && /tmp/replay_test --write` (after a gate change, `gate_golden.txt` with `/tmp/gate_test --write`) and review the diff; an unexplained change is a bug.

## Adding a test

1. Write `tests/<name>_test.c` with `#include "../firmware/main/<module>.c"` and at least one Unity case.
2. Add it to `C_TESTS` in `test_host.py`, with its input files as arguments.

Keep testable logic in pure files such as `acq_rules.c` or inline headers such as `gate_rules.h`, and the suite under about 30 s. Not covered here: the capture ring, the radio and PHY calls, the I2S driver and USB; those need the board.
