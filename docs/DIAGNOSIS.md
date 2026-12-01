# Diagnosing a dropout or audio fault

This page is for analysing a reception or audio problem yourself, with the tool's counters, the per-burst trace, a
recording and the host tests. You hear gaps or wrong audio. Either the bar's RSL-SRD bursts do not reach the board
strongly enough (the air: distance, walls, a person in the path, Wi-Fi), or they arrive and the board loses them (the
software: gain control, timing, USB, a decode). The fixes differ, so find out which one it is first.

## 1. Read the counters

Run `./tools/open_ensemble_tool.py` and watch it for a few minutes while the TV plays.

| Where | What it counts | What it means |
|---|---|---|
| `Link:` | the verdict and its reason | `GOOD`, `WEAK` or `BAD`, with the channel or counter that set it ([tools/README.md](../tools/README.md)) |
| Reception, per channel | `% missed`: slots with no accepted burst, over 10 s | `OK` under 1 %, `WEAK` 1 to 5 %, `BAD` above 5 % |
| missed frames | frames played as concealment (`conceal`) | a lost frame filled in from its neighbours; short ones are inaudible |
| audio ran dry | underruns (`under`) | the concealment ran out: the audible gap |

- **Misses on one channel only**: that channel is weak at this position.
- **Misses on both channels in runs of a second or two**: something crossing the path, or a gain problem.
- **Missed frames but no missed bursts**: the bursts arrived and the decode failed. That is software.

The wide layout (120 terminal columns) shows each channel's gain index, your level meter: the AGC holds the reading at its
target, so a weaker signal shows as a higher index, about 1 dB per step, up to 82; past it the board moves to a fine
lane, and below that the bursts sink under the gate. Index 60-72 on the coarse lane is strong; 75-82 is getting weak;
a fine lane at 82 with misses is at the edge, and losses there are reception. Compare the `# B` gain and `q` values
of a log (step 2) across board positions: move the board a few centimetres, raise it above head height, give it a
line of sight to the bar, keep it away from metal, or fit an external antenna. A body in the path costs 15 to 25 dB.

## 2. Log and record

- **Per-burst trace**: `./tools/open_ensemble_tool.py --log board.log`. Every board line goes to the file with the
  PC time, and the trace is on: one `# B` line per decoded burst (gain, rms, phase error `q`, `ok` 0 no frame, 1 a
  frame without the played stream, 2 a full frame, lane) and one `# MISS` line per empty slot. `gate=0` in a
  `# MISS` means the gate saw nothing; otherwise it lists each burst as `offset:length:peak:rms`, and a full-length
  burst at a good peak in a missed slot was there and was lost.
- **Decoded frames with each carrier's symbols** (a decode or audio bug): `./tools/open_ensemble_play.py --feed
  <feed> --cmd 'mode sympcm' --raw run.bin` for 30 to 60 s. The board keeps playing; send `mode pcm` afterwards.

Keep the PC responsive while it logs: a port read too late makes the board skip lines and records.

## 3. Reception or software

| What you see | Cause | Where to read on |
|---|---|---|
| `# MISS gate=0`, the gain at 82 on a fine lane | reception: the bursts are under the gate; move the board | [CODE.md](CODE.md), "Gate, capture slot and live slot" |
| failures on a fine lane right after a level jump, or clipped bursts after a quiet passage | software: gain control | CODE.md "Samples, lanes and AGC"; trade-offs "Fine-lane exit", "Fold memory", "AGC step size" |
| a run of `# MISS` with `gate=0` and the gain index not moving | software: the empty-slot ramp | trade-off "Empty-slot ramp" |
| `offgrid` rising, `alias` moves | software: acquisition on the wrong grid or an 8 MHz image | trade-offs "Finding and keeping the pair" |
| `dropped` with `sayskip` or `recskip` in the same seconds | USB back-pressure while logging | trade-off "One capture slot" |
| `conceal` rising with no missed bursts | the decode failed or the stream was missing from the carrier read (`cfsw`) | trade-off "Stream split across carriers" |

Wi-Fi on channels 149 to 173 covers the bar's channels; move the router off them.

## 4. When to stop

The samples are 4 bits for I and 4 for Q; the best effective SNR is 21 to 22 dB and the decode needs about 12 dB, so
a channel has about 10 dB of margin at best. When a channel sits at index 82 on a fine lane and its `# MISS` lines
show `gate=0` or weak bursts, no software change brings them back. Move the board, add an antenna, or play a feed
whose channels are stronger at that position.

## 5. From a finding to a fix

A software cause can be reproduced on the PC:

1. **Replay the recording.** `tools/open_ensemble_play.py --file run.bin` plays it again; `sym_test run.bin` (built as
   in [tests/README.md](../tests/README.md)) re-encodes every passing segment and carrier with the test encoder and checks
   the decoded samples against it.
2. **Find the code.** The rows of the table in step 3 point to the section of [CODE.md](CODE.md) and the trade-off that covers the
   cause; the host test of that module is listed in [tests/README.md](../tests/README.md), "Tests".
3. **Write the failing case first.** Rebuild the fault as a synthetic input with `tests/enc.h` (and `tests/mod.h` for
   IQ) from a fixed seed, in the test that covers the module, and check that it fails. The recording itself stays out
   of the tree.
4. **Fix and run the suite.** `python3 -m pytest -n auto tests`; the new case passes and nothing else changes. If a
   golden file changes, review the diff ([tests/README.md](../tests/README.md)).
5. **Check on the board.** Flash the fix and watch the same counters as in step 1 at the same position.

A fix with its test is welcome as a pull request ([CONTRIBUTING.md](../CONTRIBUTING.md)). If you cannot fix it, open
an issue with the log and the recording.
