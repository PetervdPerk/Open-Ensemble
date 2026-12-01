# Test fixtures

One recording and the references the tests compare against, in the firmware's own record format where they hold records (docs/CODE.md, "Record formats"; `records()` in `tools/open_ensemble_serial.py` reads them).

**Provenance.** `iq.bin` holds 300 IQ records of header-only bursts, recorded from the author's own bar during silence; the only recording in the tree. It was received passively at home with this receiver, nothing was transmitted, and no audio was playing: the bursts carry the header alone, no audio segments. Every other input of the tests is synthetic, built at test start from a fixed seed by the test encoder (`tests/enc.h`) and the modulator (`tests/mod.h`); no file holds it.

| File | Content | Used by |
|---|---|---|
| `iq.bin` | 300 IQ records of header-only bursts, recorded from the author's own bar during silence; the only recording in the tree. 5773 MHz, 8 MS/s, gain 60 | `replay_test`, `demod_test` |
| `golden.txt` | the expected output, one line per IQ carrier of `iq.bin` and per symbol record of the tone part of `tests/syn.h` (130 bursts, seed `0x9E3779B9`) | `replay_test` |
| `gate_golden.txt` | the gate's burst counts and timing statistics on the 600 synthetic IQ records of `gate_test`'s `make()` (seed 7) | `gate_test` |

The synthetic inputs, all built in memory:

| Test | Input | Seed |
|---|---|---|
| `gate_test` | 600 IQ records with their 100 us pads: header-only bursts, audio bursts of 8-14 segments per carrier, at rms 3 to 5.5 LSB, noise with a DC offset, and short single-carrier replies | `srand48(7)` |
| `replay_test`, `sym_test` | `tests/syn.h`: 130 tone bursts (L0 and L1 at shifts 1-8 with refinement layers 0-3, padding copies, BCH-corrected and lost segments, a cut record, wrong header check bits) and 110 quiet bursts (all four streams as quiet blocks, padding copies), each as both carriers' symbol records; the reference frames and the header reference are the encoder's input | `0x9E3779B9` |
| `acq_test` | two bursts as symbol listings, both carriers with the constant header bits and 9 segments | `0x2545F491` |
| `demod_test`, `demod_bench`, `pcm_test` | encoded and modulated bursts of their own | in each test |

The IQ records are demodulated with `cen 350` (the firmware default) and DC 0. Regenerate `golden.txt` (`replay_test --write`) or `gate_golden.txt` (`gate_test --write`) only after an intended change, and review the diff.
