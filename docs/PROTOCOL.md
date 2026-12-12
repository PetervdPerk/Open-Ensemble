# Remote Speaker Link in the 5.8 GHz SRD band (RSL-SRD)

This document explains the wireless link used in the Samsung soundbar (the HW-Q990F in this case) to reach its rear speakers and subwoofer. For simplicity the link is called the Remote Speaker Link in the 5.8 GHz SRD band, RSL-SRD. The text is written for a reader who knows a little about radio and audio, but not about this link. Open-Ensemble builds its own receiver from it.



> [!WARNING]
> Everything here was found by receiving and recording the author's own bar in the author's home with receive-only equipment and decoding the recordings; nothing was transmitted, no Samsung firmware or documentation was used, and the purpose is an interoperable receiver. Most of it was measured and decoded, some of it is inferred from the measurements, and some is still unknown. An inference can be wrong. The text says what each statement rests on (measured, inferred, or open), so you can judge it. Corrections, and recordings from other bars, are welcome as issues on the project.



<a name="what-rsl-is"></a>
## 1. What RSL-SRD is

This chapter says what the link is, what it carries, what it can do and how well it sounds, each with a pointer to the chapter that settles the details. The numbers here are summaries; the statements behind them, each tagged measured, inferred or open, are in the later chapters.

### 1.1 What it is

**RSL-SRD** (Remote Speaker Link in the 5.8 GHz SRD band) is the radio link between a soundbar and its wireless rear speakers and subwoofer. It was measured on one bar, the HW-Q990F named above, whose rear speakers and subwoofer use it; the name RSL-SRD is this document's, not the maker's. It carries eight audio streams, one of them a full-band centre channel that no speaker of the set plays, and a receiver can take any of them off the air (1.3 What it carries).

The bar and its speakers talk over their own radio link in the 5.8 GHz band, 5725 to 5875 MHz (2.1 Channels). 5725-5875 MHz is designated for ISM applications (ITU Radio Regulations No. 5.150); in the EU it is a harmonised non-specific SRD (Short Range Devices) band (ERC Recommendation 70-03, Annex 1; ETSI EN 300 440); in the US 47 CFR 15.247 and 15.249 apply. The link's power was not measured. Open-Ensemble only receives in this band.

The link is **not Wi-Fi** and **not Bluetooth**. A Wi-Fi sniffer saw nothing, while a raw radio receiver saw the link clearly (measured). It is a vendor-specific link. Which radio chip sits in the bar and the speakers is not known (open). The link was recorded first with a small radio receiver and then with an ESP32-C5 whose radio streamed raw samples, and the audio was finally decoded on that chip (chapter 7).

The roles are simple:

- The **bar sends**. It is the master.
- The **speakers answer**. Each one sends a very short reply now and then.

What a receiver gets out of it in the end is plain digital audio: 16-bit samples at 42.48 kHz for each stream, the rate the bar sends (1.5 Sound quality; chapter 6). That is an unusual rate, neither 44.1 nor 48 kHz, so a receiver plays it as is or resamples, and either way follows the bar's clock (6.5 Clock following).

### 1.2 Words used

This document uses one name for each thing. The nine words every chapter needs:

- **Bar**: the soundbar. It sends.
- **Speaker**: a rear speaker or the subwoofer. Each one answers the bar.
- **Channel**: a 4 MHz radio channel on the grid (2.1 Channels). The audio channels of the source (centre, LFE, side L, ...) are called **source channels**.
- **Group**: the two radio channels and the four streams for one rear speaker. The **left group** feeds the left rear speaker and the subwoofer, the **right group** the right rear speaker.
- **Carrier**: one of the two carriers inside a channel, the lower or the upper one.
- **Frame**: one tick of the link's clock, 4.520 ms, 192 samples per stream.
- **Burst**: one transmission of the bar on one channel; one per group per frame.
- **Stream**: one of a group's four audio signals, L0, L1, U0 and U1.
- **Segment**: 48 bytes of audio (or of a refinement layer, 1.5 Sound quality) plus a 72-bit trailer that holds the segment's ID, scale and check bits (4.6 The segment trailer).

The other terms are explained in their chapters and collected in the Glossary at the end.

### 1.3 What it carries

The bar serves two **groups** (1.2 Words used). Each group carries four audio **streams**: one for each of the speaker's three drivers (front, side and up-firing), and a fourth one. On the left group the fourth stream is the subwoofer feed. The subwoofer has no radio channel of its own; it listens to the left group as a third speaker. On the right group the fourth stream is the centre channel, full band. No speaker of the measured set plays it (the centre driver sits in the bar). So it is a ready-made mono feed for a receiver like Open-Ensemble.

Left and right are physical (1.2 Words used). Every burst names the speaker it is for in two header bits, the group bits, and so its group.

![The soundbar sends the left group (front, side, top and the subwoofer feed) to the left rear speaker and the right group (front, side, top and centre) to the right rear speaker; the subwoofer listens to the left group too, as a third speaker, and the right group's centre stream, unused by the set, can feed any mono speaker with an Open-Ensemble receiver](img/system.svg)

*Who listens to what: one group per rear speaker, the subwoofer on the left group, and the unused centre stream free for a mono receiver.*

- Two groups, one per rear speaker. Test files that put sound in one source channel at a time show this, and show which stream feeds which driver (measured).
- The subwoofer's reply on the left group appears and disappears when it is plugged in and out (measured).
- A receiver can take any of the eight streams: a rear driver feed, the subwoofer feed, or the centre channel as a mono feed. Open-Ensemble plays the centre feed by default.
- Home Wi-Fi, Chromecast and HDMI eARC feed only the bar. They do not appear to touch this link (inferred).

### 1.4 Features

- **A fixed frame clock.** One frame every 4.520 ms, carrying 192 samples of each stream, so 42.48 kHz audio (3.1 The frame clock).
- **Two-channel hopping.** Each group switches between its two channels A and B on every frame, so one channel carries a burst every 9.04 ms. Both groups hop at the same moment, in lockstep, on different channels (3.2 Hop pattern and the two groups).
- **Two carriers per channel.** Each 4 MHz channel holds two pi/4-DQPSK carriers (each symbol turns the phase by one of four angles, 2 bits per symbol; 2.3 pi/4-DQPSK in three sentences), 1 MHz below and above its centre, at 1.5 Msym/s (million symbols per second) each: 6 Mbit/s raw per channel. It is not OFDM, the many-subcarrier scheme of Wi-Fi (2.2 Two carriers in one channel).
- **Bursts as long as the audio needs.** A burst lasts (89 + 228 N) / 1.5 us for N segments per carrier (89 symbols of preamble, sync, cycle symbols and header, 228 symbols per segment with its trailer, at 1.5 Msym/s): 1.28 to 2.19 ms for the usual 8 to 14, 2.49 ms for 16 in loud passages, about 60 us with no segments at all (3.3 The burst).
- **Silence suppression.** The bar does not send silence: a silent stream's segments are left out, and a silent frame is a header-only burst that keeps the clock on the air.
- **Error control in five mechanisms**, from single bits to whole segments:

  | Mechanism | What it protects against |
  |---|---|
  | A CRC (a checksum) on every segment and every header | wrong bits going unnoticed: it detects errors |
  | A BCH code (an error-correcting code) on every segment and every header | a few wrong bits: it corrects up to 4 |
  | Interleaving: a stream's samples spread over four segments | a lost segment taking a block of sound: it costs every fourth sample, which is easy to interpolate |
  | A padding copy that repeats part of the previous frame | a lost segment of the previous frame: the copy is a second chance |
  | Re-sends: a segment a speaker reports missing is sent again one frame later | a lost segment the speaker noticed |

  Where each is described: 4.6 The segment trailer (CRC and BCH, the padding copy and re-sends) and 5.1 Four streams (interleaving).
  Losses at the speakers are rare.
- **Pairing by button.** Speakers are joined to the bar by a pairing procedure the user starts on the bar and the speakers. The receiver applies no pairing information and only listens.
- **Channels chosen by the bar.** The bar picks each group's two channels itself, anywhere on the grid, re-plans several times after power-up and sometimes in between; there is no fixed channel table, and in the changes observed no adaptive selection was visible. So a receiver searches the grid for the bar rather than tuning a known channel (6.2 The receiver's steps).
- **Power-up.** The bar boots in roughly 20 to 40 s, then sends header-only bursts until the sound starts, 22 to 36 s after its first burst depending on the source.
- **Sound modes.** In Standard sound mode, the bar's mode whenever it is not in a surround mode, only the fourth stream (L1) is sent and the rear streams are not sent; the subwoofer feed and the centre stream, the two L1 streams, keep flowing (6.6 What a listener's actions look like on the link).
- **Announcements and header messages.** When bitstream audio (a compressed multichannel bitstream passed to the bar instead of plain samples, PCM, 1.5 Sound quality) stops or starts, the bar announces it in the header. While the remote control is used, mute, volume and the subwoofer level send short coded messages in the header; the sound mode and the rear level menus send none. The volume itself is applied to the samples (5.4 Volume and speaker levels; 4.8 Messages in the status field).

### 1.5 Sound quality

In short, read from the numbers since no listening test was done: quiet passages lose nothing; in loud ones a receiver that decodes only the 8-bit base would hear a faint hiss above 10 kHz, mostly masked, which the first two refinement layers push about 25 dB further down (5.3 Refinement layers (bit 2 set)). The bar sends the layers, so this says nothing about the set's own speakers.

**PCM, DAC, dBFS.** Digital audio is a row of whole numbers, the *samples*; with 16 bits each, from -32 768 to 32 767, this is *16-bit PCM* (pulse-code modulation), what a DAC (digital-to-analogue converter) or a WAV file takes. The bar's samples run at 42.48 kHz per stream, 192 samples per 4.520 ms frame (3.1 The frame clock; chapter 7). Levels are given in dBFS, dB below digital full scale (the largest 16-bit sample).

**8 bits plus a shared scale.** The bar uses block floating point: each sample is an 8-bit mantissa, and the 192 samples of a stream in a frame share one shift (a power of two), coded in a 4-bit exponent field. A loud block loses its lowest bits, one bit of shift for every 6 dB of level, while a block whose peak is below -48 dBFS is sent exact (5.2 Block floating point).

**12 bits at once, 16 bits two frames later.** Refinement layers are extra segments that each add the next 2 cut bits to every sample of a stream. Layers 0 and 1 ride in the frame's own burst and give 12 bits at no delay; layers 2 and 3 come two frames (9.04 ms) later and complete the 16 bits (5.3 Refinement layers (bit 2 set)). The split lets a receiver choose low delay at 12 bits or 9.04 ms more delay for the full 16; layers 2 and 3 are not re-sent if lost (6.4 Latency choices).

Error power below the signal on music (signal-to-noise ratio), by block peak; "exact" means the receiver rebuilds the bar's 16-bit sample (5.3 Refinement layers (bit 2 set), for the full table):

| Block peak | Base (half a unit added) | Base + layers 0-1 | Base + layers 0-3 |
|---|---|---|---|
| below -48 dBFS | exact | (not sent) | (not sent) |
| -48 to -24 dBFS | 43-45 dB | exact 16-bit | (not sent) |
| -24 to -12 dBFS | 40-43 dB | 60-65 dB | exact 16-bit |
| above -12 dBFS | 46-47 dB | 65-66 dB | exact 16-bit |

"Half a unit added": the receiver adds half a step of the cut bits, which centres its rounding error (5.3 Refinement layers (bit 2 set)).

The base layer's error is white and rides on the signal: 6 dB louder audio means 6 dB more noise (5.3 Refinement layers (bit 2 set)). The blocks above -12 dBFS are mostly the bass stream (5.3 Refinement layers (bit 2 set)).

**Band.** There is no upsampling: the band runs to about 21 kHz, the Nyquist limit of 42.48 kHz (5.3 Refinement layers (bit 2 set)).

**Latency.** When the parts of a frame are in, counted from the start of the frame's own burst (6.4 Latency choices):

| What arrives | When |
|---|---|
| its base and layers 0 and 1 | within about 2 ms |
| repairs from the next burst | 4.7 to 7 ms |
| layers 2 and 3 | 10.5 to 11.5 ms |

Open-Ensemble's receiver takes 8.8 to 9.9 ms from the air to the DAC by default (12 bits), and 17.8 to 18.9 ms in its full-layer mode, which waits for layers 2 and 3 (6.4 Latency choices). How much delay the bar's own speakers run is not known (6.4 Latency choices).

**Volume.** The master volume is a digital gain applied in the stream, about 2.98 dB per step and the same on all four streams, so a receiver needs only a fixed output level (5.4 Volume and speaker levels).

**Bass alignment.** The bar mixes the bass of every source channel into the subwoofer feed with a crossover near 140-145 Hz, and the subwoofer feed lags the rear streams by about 4 ms, so a receiver that plays it beside the rear streams of the same frame reproduces the bar's own alignment.

### 1.6 What the speakers send back

Each reply is short and carries no audio; it acknowledges the burst's segments.


## 2. Radio layer

This chapter describes what goes on the air: the channel grid, the two carriers in each channel and the modulation.
When the hop happens and what a burst holds is chapter 3.

### 2.1 Channels

A channel is the slice of the band one burst is sent in; each group's transmitter sends a burst on one channel, then the next burst on another. The band and its SRD class are given in 1.1 What it is. All channels sit on one grid, with 2 MHz between grid points (this is a channel raster):

```
f(n) = 5727.35 + 2n MHz
```

The radio tunes in 1 MHz steps, and each channel is 4 MHz wide. Every channel seen fits the grid, from 5773 to 5871 MHz (measured).

| Item | Value |
|---|---|
| Band | 5725 to 5875 MHz |
| Channel grid | f(n) = 5727.35 + 2n MHz, a grid point every 2 MHz |
| Grid points in the band | 74: n = 0 (5727.35 MHz) to n = 73 (5873.35 MHz) |
| Channel width | 4 MHz, two grid steps |
| Carriers per channel | 2, at f - 1 MHz and f + 1 MHz (2.2 Two carriers in one channel) |
| Tuning step | 1 MHz |
| Channels seen on air | 5773 to 5871 MHz, n = 23 to 72 |

A channel is twice as wide as the grid step, so the channels of two neighbouring grid points overlap by half a channel. Of the 74 grid points, 73 (n = 0 to 72) hold a whole channel inside the band; at n = 73 the channel would end at 5875.35 MHz. A channel's two carriers sit 1 MHz either side of its centre, so the carriers fall on a second 2 MHz grid offset by 1 MHz from the channel grid, and channel centres and carriers together lie on a 1 MHz raster, the radio's tuning step (2.2 Two carriers in one channel).

Each group uses two channels, A and B, and hops between them on every frame (3.2 Hop pattern and the two groups). The bar picks both itself, and a group's two channels can be anywhere on the grid: pairs 4, 32 and 76 MHz apart were seen, 4 MHz the most common. A pair 4 MHz apart is two grid steps, one channel width, so its two channels touch but do not overlap. One channel, 5773 MHz, has been in every set so far and is always the lowest.


Since the plan changes and there is no fixed channel table, a receiver cannot tune a known channel: it searches the grid for a bar burst and then for that burst's partner channel, up to the top of the band (6.2 The receiver's steps). The Open-Ensemble receiver's partner sweep tunes every grid point from 5729 to 5875 MHz.

### 2.2 Two carriers in one channel

One 4 MHz channel is really **two independent carriers**: the lower carrier at the channel centre minus 1 MHz and the upper carrier at the centre plus 1 MHz. They carry different data. Sending two independently modulated carriers side by side is frequency-division multiplexing (FDM).

![The channel grid and the two carriers in one channel. Top: the band from 5725 to 5875 MHz with the 74 points of the 2 MHz channel grid, the 4 MHz channel width, the range 5773 to 5871 MHz where channels were seen on air shaded, one group's pair A 5773 and B 5849 MHz. Bottom: channel A zoomed, centre f, two root-raised-cosine carriers at f - 1 MHz and f + 1 MHz, each 1.5 MHz wide, roll-off about 0.35 to 0.5, each pi/4-DQPSK at 1.5 Msym/s, 2 bits per symbol, 3 Mbit/s raw; the lower carrier takes segments 1, 3, 5 of the burst's row (L0 and L1 when all four streams are sent), the upper segments 2, 4, 6 (U0 and U1); 6 Mbit/s raw per channel, not OFDM](img/channel-carriers.svg)

*The channel grid with one group's pair, and one channel zoomed to its two carriers.*

Each carrier is modulated with pi/4-DQPSK (2.3 pi/4-DQPSK in three sentences), differential phase-shift keying. Each carrier runs at 1.5 Msym/s, 2 bits per symbol. The raw rate is 6 Mbit/s per channel (2 carriers x 1.5 Msym/s x 2 bits), the gross bit rate before any coding. The link is not OFDM: there is no cyclic prefix, and the amplitude is steady. The pulse shape is root-raised-cosine, roll-off about 0.35 to 0.5 (inferred from the spectrum). Root-raised-cosine is the square-root form of the raised-cosine Nyquist pulse. With all four streams sent, the lower carrier holds L0 and L1 and the upper carrier U0 and U1; the bar deals a burst's segments out alternately, lower first, so which carrier holds a stream changes with the set of streams sent.

The measured raw rate is 6 Mbit/s per channel, 3 Mbit/s per carrier. The carriers sit on a second 2 MHz grid, offset by 1 MHz from the channel grid: 5726.35 + 2n MHz. The two carriers of channel n are two neighbouring points of it, n and n + 1.

So a single-carrier channel is one point of that grid and a dual-carrier channel, this bar's, is a pair of them. A single-carrier link then carries 3 Mbit/s raw, one carrier at 1.5 Msym/s and 2 bits per symbol (inferred from the grid and the measured rate; no single-carrier link was recorded).

### 2.3 pi/4-DQPSK in three sentences

Each symbol turns the phase of the carrier by one of four angles: +45, +135, -135 or -45 degrees. The information is in the **change** of phase between two symbols, not in the phase itself. So the receiver needs no absolute phase reference. It only compares each symbol with the one before (this is differential detection).

## 3. Timing and framing

This chapter describes the time structure of the link and the layout of a burst: the frame clock, the hop pattern and the bar's burst with its header and segments.
What the header holds and how a receiver reads it is chapter 4.
How the segments hold audio is chapter 5.

### 3.1 The frame clock

The link runs on a fixed clock. One **frame** is one tick of that clock.

| Item | Value |
|---|---|
| Frame length | 4.520 ms (4519.973 to 4519.974 us on one receiver's crystal) |
| Audio per frame | 192 samples per stream |
| Audio sample rate | 42.48 kHz (192 samples / 4.520 ms; 42 478 samples per second on one receiver's clock) |
| Bursts per group per frame | 1 |

### 3.2 Hop pattern and the two groups

Each group switches between its two channels A and B on every frame: A, B, A, B, and so on. This is frequency hopping, with a fixed two-channel pattern and one hop per frame. So one channel carries a burst every two frames, every 9.04 ms. The spacing was stable to 0.07 us over thousands of bursts (measured).

Both groups hop at the same moment, in lockstep. Their bursts overlap in time on different channels. The time offset between the two groups inside a frame changes from one recording to the next, from a few us to about 1.1 ms (measured). So a receiver that follows both groups finds each group's bursts on their own; the offset of one recording does not carry over to the next.

One frame of one group:

![One frame of one group on a time line: a bar burst of about 1.9 to 2.2 ms on channel A, then the gap with the speaker replies (68 us each), one frame = 4.520 ms; the hop to channel B for the next frame, the same burst and gap there; the next frame back on channel A, two frames or 9.04 ms after the first burst](img/hop-frame.svg)

*One frame of one group: a burst and its reply gap on channel A, the next frame on channel B, then back to channel A.*

### 3.3 The burst

A **burst** is one transmission of the bar on one channel (in radio terms, a packet).

In words: a burst opens with a preamble of alternating symbols, from which a receiver finds the start, the symbol timing and the frequency error, then a fixed sync word that marks where the rest begins, then five cycle symbols that carry the frame's step in a short cycle and its group, then one header of 72 bits on each carrier, which names the burst's group and its segment count and ends in check bits, and then N segments. Each segment carries 48 bytes of one stream's audio, or of a refinement layer, and closes with a 72-bit trailer: an 8-bit label that says which stream and which part, a 4-bit scale, and check bits (a CRC that detects errors and a BCH code that corrects up to four wrong bits). From the cycle symbols to the end of the burst every bit is XORed with one fixed sequence that does not depend on the data (whitening, not encryption): it is the link's data-independent line code, identical for every burst, with or without audio; only the preamble and the sync word are sent plain. Both carriers send this layout at the same time, each with its own header and segments (measured).



So a burst has 28 + 20 + 5 + 36 = 89 symbols before its segments, and 89 + 228 N symbols per carrier, where N is the segment count; N = 0 is a header-only burst of 89 symbols. The figure in 4.2 The layout draws the burst in proportion, with its header nibble by nibble.


## 4. The burst header and the segment trailer

This chapter says what the header at the start of every burst holds and how a receiver reads it, before any audio, and what the trailer at the end of every segment holds (4.6 The segment trailer). Where the header sits in the burst is 3.3 The burst; how the segments after it hold audio is chapter 5.

### 4.1 What the header is for

Each carrier of a burst sends 72 header bits (36 symbols), after the five cycle symbols and before the first segment. The two carriers' headers are one word: each header symbol time gives one nibble (4 bits), the upper carrier's two bits on top, the lower carrier's two below, 36 nibbles in all. The word ends in check bits over both carriers. A receiver reads it before any audio and decides three things from it:

- **Is this a burst of a bar of this family?** The fixed-pattern nibbles match.
- **Which group is it for?** The group bits name the left or the right group (1.3 What it carries).
- **How many segments follow?** The length byte gives 2N, the segments of both carriers; N per carrier is 0 for a header-only burst.

Apart from the segment count, the volume, the sound mode and the content change none of these bits (measured).

**Fixed and variable parts.** Every burst has the same parts in the same order (the figure in 4.2 The layout). The preamble (28 symbols) and the sync word (20 symbols) are fixed in length and content. The five cycle symbols are fixed in length; their value steps through a short cycle from frame to frame. The header is the same length in every burst, 72 bits on each carrier, header-only bursts included; most of its nibbles are a fixed pattern, and the group bits, the length byte and the status word change from burst to burst (4.2 The layout). The number of segments is the one part that varies in length: N, from 0 to 16, is half the length byte, so only N changes the burst's length, 89 + 228 N symbols. Each segment is fixed in length, 48 bytes and a 72-bit trailer. The 48 bytes are the audio and change with it; the trailer's label and scale change from segment to segment, and its check bits are computed from the rest.

### 4.2 The layout

The nibbles are numbered in sending order from 0, the first header symbol, with the whitening removed (4.4 Check bits and whitening); a field of several nibbles is sent most significant nibble first.

![Top: one carrier's burst in order, in proportion to its symbols up to the end of segment 1: preamble 28 symbols, sync word 20, 5 cycle symbols and header 36 symbols (72 bits), all of fixed length; segment 1, 48 bytes of audio in 192 symbols, and its trailer of 36 symbols (72 bits: label, scale, CRC, BCH); then segments 2 to N, 228 symbols each; the burst is 89 + 228 N symbols, N = 0 to 16 from the length byte. Bottom: the headers of both carriers as one word of 36 nibbles, each fixed, per burst or check: the fixed pattern 8000400 at nibbles 0-6, the status word at 7-10 (type at 7-8, value at 9-10), the fixed pattern ff1212f at 11-17, the group nibble at 18, the length byte 2N at 19-20, CRC-24 at 21-26 and BCH-36 at 27-35. Inset: one nibble is one header symbol of both carriers, the upper carrier's two bits on top. Third level, led from the trailer box: the segment trailer of 72 bits in proportion, segment ID at trailer bits 0-7 and exponent field e at 8-11, both per segment, CRC-24 at 12-35 and BCH-36 at 36-71](img/header-layout.svg)

*One carrier's burst in proportion, the header word nibble by nibble, and the segment trailer bit by bit: fixed, per-burst or per-segment, and check fields.*

The header word, nibble by nibble (hex). "Fixed pattern" is the same in every burst measured, with a meaning that is not known, "per burst" can change from one burst to the next, "check" is computed from the other nibbles. The receiver verifies the check first, then matches the fixed-pattern nibbles and reads the group bits and the length (4.5 How the receiver uses it):

| Nibbles | Field | From the bar | Varies? | A receiver |
|---|---|---|---|---|
| 0-6 | fixed pattern | `8000400` | the same in every burst seen (measured); meaning unknown | matches |
| 7-10 | status word: type (7-8) and value (9-10) | `2000` playing, `2001` paused; other types for a few frames at a time (4.8 Messages in the status field) | per burst | may read `2001` |
| 11-17 | fixed pattern | `ff1212f` | the same in every burst seen (measured); meaning unknown | matches |
| 18 | group nibble | `3` right group; `2` left group, `1` on some of its frames | per burst | reads its low two bits, the group bits, while it decides the side |
| 19-20 | length byte | 2N, `00` to `20` | per burst | reads N = length / 2 |
| 21-26 | CRC-24 | | check | verifies first |
| 27-35 | BCH-36 | | check | verifies first |

The status words a receiver meets (type and value; all types in 4.8 Messages in the status field):

| Status word | Meaning |
|---|---|
| `2000` | playing |
| `2001` | paused (measured) |
| `0d4b`, `0d59` | bitstream input stops, starts: first announcement form, to the subwoofer, 4 frames; `0d59` also as a run of 16 |
| `26ee`, `26fc` | the same, second form, to the rear speakers, 4 frames; 8 normal frames after the first form, or without it |
| `0c01`, `0c00` | mute on, off, to the rear speakers, 4 frames; the audio goes on |

The bar sends header-only bursts both while paused and in silence inside a track. `2001` is the only indication of a pause in the header, and it is not sent on every pause (both groups have kept `2000` through a pause), so a receiver may show it but should not rely on it. Every type other than `20` is a short message, a run of four or five frames, which a receiver ignores.

- **The fixed-pattern nibbles** were the same in every normal header of the bar (measured). A second model of the family, the HW-Q930F, sends the same fixed pattern, the same check codes and the same whitening, so these are constants of the family, not of one set (measured). What they encode is not known (4.7 What the fixed pattern could be); a receiver treats them as a fixed pattern to match, nothing more. Open-Ensemble matches them against a copy it learns from the air (4.5 How the receiver uses it).
- **The status word** changes in pauses (`2001`), in the announcements when bitstream input stops or starts, and in the short messages during playback; the audio of these frames is unaffected (measured). So a receiver leaves it out of its match.
- **The group bits** read 11 on the right group in every frame and 10 on the left group; with a subwoofer the left group sends 01 on some frames between (measured). A receiver counts only 10 and 11.
- **The length byte** is 2N, the segments of the whole burst; both carriers carry N, so it is always even (measured). N runs from 0 to 16, and N = 16, length `20`, occurs only in loud passages (measured).

### 4.3 The two carriers

Nibble k of the word is header bits 2k and 2k+1 of the upper carrier, then the same two bits of the lower carrier. So each carrier's 72 bits are half of every nibble: its half of nibbles 0-20 in bits 0-41 and its half of the check in bits 42-71. The group bits are lower bits 36-37 and the length byte is bits 38-41 of both carriers. A receiver that demodulates the carriers separately sees a different fixed pattern on each, the two halves of the fixed-pattern nibbles; on the lower carrier bits 0-7 read 0 and bits 24-35 read `d9b`, the low halves of `f1212f`, in every burst measured, with a meaning that is not known. A match also tells which carrier it is on: a receiver tuned 2 MHz off a channel sees the neighbouring carrier's header in its place (measured).

### 4.4 Check bits and whitening

From the first cycle symbol to the end of the burst every bit is XORed with the link's fixed whitening sequence (3.3 The burst); a receiver removes it before it reads any field. The sequence is the same for every burst and is a constant in the receiver.

The last 15 nibbles of the word are a CRC-24 (6 nibbles) and a BCH-36 part (9), the same two codes as in the segment trailers (4.6 The segment trailer), over the five cycle symbols, read as nibbles in the same way, and the 36 header nibbles, all with the whitening removed: 164 bits. The CRC covers the first 128 bits and the BCH part all 164; it corrects up to 4 wrong bits over both carriers, fixed-pattern and group bits included. This is the **header code**. Practically every header with the fixed-pattern nibbles passes (measured).

When the check passes, at once or after the correction, the receiver uses the corrected bits for the match, the group bits and N. When it fails, the burst is not dropped for that: its segments carry their own check bits. The receiver then uses each carrier's header bits as received, accepts the burst only if they match the fixed pattern, and takes N from the burst's length on the air, held against the length bits as received. Open-Ensemble counts the three outcomes, passed, corrected and failed (docs/CODE.md).

### 4.5 How the receiver uses it

For every burst, after the sync word:

1. **Descramble** the five cycle symbols and the 36 header symbols of the demodulated carrier, and of the other carrier on the same timing.
2. **Check** the header code over both carriers and correct up to 4 wrong bits.
3. **Gate on the fixed pattern.** The header must match the receiver's copy of the fixed-pattern nibbles, which it learns from a burst whose first segment passes its own checks. It keeps the copy as the two carriers' halves of one mask, so the match also works on one carrier's bits as received. Leaving the status word out of the match keeps the audio of the frames that change them (inferred).
4. **Read the group bits** of a header whose lower carrier reads 0 in bits 0-7 and `d9b` in bits 24-35, and decide the side once four headers in a row read 10, or four read 11; 01 counts for neither, and header-only bursts count too (measured).
5. **Read N**, half the length byte, and hand the burst to the segment parser. The parser reads segments as far as the symbols reach; N says whether the burst came whole. A burst that holds fewer segments than N was cut short, not silent (inferred), and N = 0 is a header-only burst, which keeps the frame clock but carries no audio. A receiver that reads only nibble 20 takes a burst of 16 segments for a header-only one.

### 4.6 The segment trailer

Every segment ends in a trailer: its last 36 symbols, 72 bits, after the 48 payload bytes (the figure in 4.2 The layout). The length is fixed, the same in every segment of every burst; the content is the segment's own. The trailer says what the segment holds and lets a receiver check it on its own, apart from the header and from the other segments.

| Trailer bits | Size | Field | What it is for |
|---|---|---|---|
| 0-7 | 8 | segment ID | which stream the segment belongs to, and which quarter of its samples or which refinement layer it holds (5.3 Refinement layers (bit 2 set)) |
| 8-11 | 4 | exponent field e | the scale of the block: the shift the receiver applies to the segment's mantissas, read together with the ID (5.2 Block floating point) |
| 12-35 | 24 | CRC-24 | detects errors in the segment's 420 preceding bits: the payload, the ID and e |
| 36-71 | 36 | BCH-36 | corrects up to 4 wrong bits per segment, check bits included |

The segment ID and e change from segment to segment; the check bits are computed from the rest. A segment ID names one of the four streams (5.1 Four streams), and for an audio segment also the quarter of the stream's samples it holds, so a receiver needs no fixed position to place a segment. In 53 clean bursts all 1450 segments passed both checks (measured).

A segment ID can also mark a segment that is not current audio but a copy of a segment of the previous frame. The padding copy: whenever the other segments are odd in number, the bar adds one last segment on the upper carrier so that both carriers end equally long, and it repeats the previous frame's L0 segment of phase group 0 (every fourth sample, 5.1 Four streams) unchanged, a second chance for that frame (measured). A re-send: a copy of a segment a speaker reported missing in its reply, sent in the bar's next burst, one frame (4.52 ms) later on the other channel, a retransmission scheme (ARQ, automatic repeat request) (measured). A receiver must not play either as current audio; it may use them to repair the previous frame.

What a receiver does with each segment:

1. **Check** it: verify the CRC-24 and the BCH-36 part; if either fails, correct up to 4 wrong bits with the BCH-36 part and verify again.
2. **Read** the segment ID and e from the checked bits.
3. **Sort** the segment into its stream by ID, across both carriers (6.3 Assembling and playing a frame).

A segment that fails its check is dropped on its own; the burst is not, and its header and other segments are used as usual. The header's check bits are the trailer's code, over the cycle symbols and the header word instead of a segment (4.4 Check bits and whitening).

### 4.7 What the fixed pattern could be

The fixed-pattern nibbles, `8000400` at nibbles 0-6 and `ff1212f` at 11-17, are 56 bits that never changed. This section gives what the recordings show about them, the readings that fit them, and what would decide between them. The facts are measured; the readings and the verdicts are inferred from them.

**What the recordings show.**

- The pattern is the same in every header that passes the header code, across channel plans, power cycles, the subwoofer unplugged and joined to the bar again, Standard and Surround modes, PCM and bitstream input, two volumes, N from 0 to 16, both groups (measured).
- It never changed between two consecutive headers (measured).
- The 56 bits hold 18 ones, where a random word would hold about 28 (P = 5.2e-3 for 18 or fewer). `12 12` is two identical bytes, which two random bytes are 1 time in 256, with 4 ones in 16 bits (measured).
- Read as bytes, the header code's data (4.4 Check bits and whitening: the five cycle symbols, then the header word, 13 bytes) is byte aligned from its byte 2 on: `c8 | 00 04 00 | tt vv | ff | 12 12 | fg | LL`, with c the last cycle symbol, tt and vv the type and value of the status word, g the group nibble and LL the length byte. Nibble 0 is the low half of a byte whose high half is the last cycle symbol. In no other alignment tried (bytes from nibble 0, 16-bit words from either end, each carrier alone) do all the fields fall on byte boundaries (measured).

**What it could be.** The readings below fit the data. Structure only: the data fit it, and nothing names the fields. Undecidable: one set cannot tell the readings apart.

| Reading | Verdict | Why |
|---|---|---|
| `00 04 00` as a flags field with one device-state bit | structure only | the ones of nibbles 0-6 are two single bits; nibble 7 beside them is the high half of the status word's type (4.8 Messages in the status field); the speakers set the nibble 4 bit in their own replies on some devices and not on others |
| `12 12` as two one-byte identifiers of the two ends, or a model or version constant | structure only | two equal bytes (1 in 256 by chance), each on a byte boundary, unchanged in the speakers' replies and the same on a second model of the family |
| a layered word: control bits, status, type, identifiers, addresses and length | structure only | in the byte view every field that changes falls on a byte or nibble boundary |
| constants of the family, not a per-set value written when the speakers are joined | measured | a second model of the family, the HW-Q930F, sends the same pattern; the subwoofer joined again left it unchanged |
| a version or profile byte (`04`, `12`) | undecidable | a version is constant per firmware; one firmware measured |
| a key index | undecidable | constant either way; the link shows no encryption: the whitening is fixed and the payload decodes to PCM |

**Against public framing structures.** No public framing structure matches the field order and sizes. The nearest in shape is the Bluetooth Low Energy packet: type and flags first, an 8-bit length as the last header byte, a CRC-24 after it. The nearest in behaviour are DECT's dummy bearer, a downlink transmission in every frame without traffic, as the header-only bursts are, and FlexRay's frame, with a header that has a check of its own and a CRC-24 over the frame. None has two identical one-byte fields before the length.

**What would decide it.** A receiver needs no answer: it matches the pattern it learns from the air (4.5 How the receiver uses it). A second model sends the same bits; the open question is which of the bytes `04` and `12 12` can move. The measurements that would decide, in order:

1. **A second bar, received passively (done).** A second model of the family, the HW-Q930F, sends the same fixed pattern, `12 12` included, so the pattern is a constant of the family, not of one set (measured); its status word and cycle symbols differ. Further sets can be reported as in CONTRIBUTING.md (Reporting a reception or audio bug), with the setup tool's Header row and the bar's model name; only the `04` bit different would mark a state flag.
2. **A factory reset of the bar and joining all speakers again**, headers recorded before and after: a change proves a value written when the speakers are joined; no change leaves both readings open, since a value fixed at manufacture would not move either.
3. **A firmware update of the bar**, headers recorded before and after: `04` or `12 12` moving marks a version field.
4. **The device-state bit (nibble 4) over power-ups, on different days and in standby**, with the bar's state noted: what the bit tracks.
5. **The left group's reply slots around volume presses:** whether the speakers treat a message run as a regular frame of its receiver.
6. **A census of the segment IDs split by the group nibble** over every segment of the burst: whether any segment kind prefers one receiver's frames (over the first eight segments of each carrier none does, measured).


### 4.8 Messages in the status field

While the audio goes on, the bar also sends short coded messages in the status word (nibbles 7-10, 4.2 The layout), from buttons of its remote control: mute, volume and the subwoofer level. This section gives their codes, whom they address and what is known of their values.

- **Form.** A message is a status word with a type other than `20`, on a run of 4 consecutive frames (5 in a few runs), then `20` again. The frames carry audio as usual; only the header differs (measured). Each run is one block of four consecutive frames whose group nibble is the message's receiver; it is inserted into the group nibble's regular alternation, so on the left group a run addressed to the subwoofer can follow frames with group nibble 2 directly, and the next message comes twelve frames later (measured).
- **Runs in bursts.** The runs come singly or in bursts, about 0.2 s apart within a burst (measured). Consecutive runs of one command differ in the value: for mute the value is the state, on or off, not a press counter (inferred).
- **Not every button.** Volume up and down send a message on both groups, and the subwoofer level on the left group. The sound mode and the rear level menus send none (measured).

**Code table.** Nibbles 7-10 are one 16-bit word over both carriers (4.3 The two carriers): a type byte (nibbles 7-8) and a value byte (nibbles 9-10), the type byte read as a class nibble (7) and a sub-type nibble (8) (inferred). The type names the message; the group nibble (nibble 18) names its receiver.

| Type | To (group nibble) | Value | Meaning | Run |
|---|---|---|---|---|
| `20` | all | `00` playing, `01` paused | the ordinary header (4.2 The layout) | every frame |
| `0d` | subwoofer (1) | `4b` stop, `59` start | bitstream announcement, first form | 4 frames; `59` also 16 |
| `26` | rears (2, 3) | `ee` stop, `fc` start | bitstream announcement, second form | 4 frames |
| `0c` | rears (3) | `01` on, `00` off | mute | 4 frames; 5 on header-only frames |
| `0a`, `0b` | `0a` subwoofer (1), `0b` rears (2, 3) | signed byte (`a8` ... `ff`), the new volume: -64 at volume 14, -60, -56 at 15, 16, then rising by 2 to -36, then by 1 to -1, the highest; -88 the lowest seen | volume; on the left group the `0a` word 0.05 s before the `0b` word | 4 frames |
| `12` | subwoofer (1) | signed byte, 4 times the level in dB | subwoofer level | 4 frames |
| `9b` | subwoofer (1) | `01` on, `00` off | sent once each way as the volume passed about -50: on going up, off going down; meaning open | 4 frames |
| `0e`, `0f` | `0e` subwoofer (1), `0f` rears (2, 3) | `0e` 0 to 3, `0f` twice that | sent over and over, a few a second, while the volume code was above about -21; meaning open | 4 frames |
| none | | | sound mode, rear level menus | |

- **The type bits.** Only `20` and `26` have type bit 5 set (nibble 7 value 2); every other type has it cleared (measured). Where one command goes to both receivers with the same value, the two types are adjacent, the even one to the subwoofer and the odd one to the rears (`0a`/`0b`, `0e`/`0f`); this is no general receiver bit: `0c` and `26` go to the rears, `0d` and `9b` to the subwoofer (measured). The two announcement forms differ between stop and start in the same value bits, `12` (measured; meaning open).
- **Addressing.** The right group, with no subwoofer, never carries the subwoofer's types (`0a`, `0d`, `0e`, `12`, `9b`), and the left group carries each volume change twice (measured). Whether mute reaches the left group is open.
- **Not a reply schedule.** The group nibble does not poll the reply slot: on the left group the subwoofer and the left rear both reply after bursts with group nibble 1 and after bursts with 2 alike (measured).
- **Volume and subwoofer level values.** The signed value byte is in units of 0.25 dB (inferred): the subwoofer level menu is in dB and its code is 4 times the level. Read the same way, the volume codes -64, -60, -56, -54 for volume 14 to 17 are -16, -15, -14 and -13.5 dB, a volume curve with 1 dB steps around 14 to 16 that shrinks to 0.5 dB at 17, the usual shape of a volume curve. One level measurement of a steady source at two volumes would confirm it (open). Every change of the code is one step (4, 2 or 1 units, at the bottom once 8), never a skipped step; not every press changes the code, and a press that leaves it unchanged sends nothing (inferred). The highest code is -1 (-0.25 dB under this reading) and the lowest seen -88 (-22 dB); 22 dB over the whole scale does not fit the 9 dB measured in the samples from volume 4 to 1 (5.4 Volume and speaker levels), so the quarter-dB reading holds at most for the upper part of the scale (open).
- **Announcements.** The stop and start announcements (4.2 The layout) were seen only with bitstream input, never with PCM input (measured).

A receiver ignores all of these and plays the frames (4.5 How the receiver uses it). What the messages and announcements look like next to the audio is in 6.6 What a listener's actions look like on the link.



<a name="audio-coding"></a>
## 5. Audio coding

This chapter says how the audio rides in the segments of a burst: the four streams, and how a 16-bit sample is sent as an 8-bit mantissa with a shared shift and up to four refinement layers.
What a receiver does with the rebuilt samples is chapter 6.

### 5.1 Four streams

Each group carries four audio streams for one rear speaker. Each driver of the speaker gets its own stream.

| Stream | Carrier (usual) | What it feeds |
|---|---|---|
| L0 | lower | the speaker's front-firing driver |
| U1 | upper | the side-firing driver |
| U0 | upper | the up-firing (height) driver |
| L1 | lower | left group: the subwoofer feed; right group: the centre channel |

**Sample order.** Each stream has 192 samples per frame, spread over four segments of 48. The segment with phase group p holds samples 4i + (0, 2, 1, 3)[p], i = 0 to 47: p = 0 has samples 0, 4, 8, ..., p = 1 has 2, 6, 10, ..., p = 2 has 1, 5, 9, ... and p = 3 has 3, 7, 11, ... (measured). So a lost segment costs every fourth sample of the stream, not a block of 48, and every fourth sample is easy to interpolate from its neighbours. Spreading neighbouring samples over different segments is interleaving; filling in lost samples from the ones around them is packet loss concealment (PLC).

![The sample order of one stream. Top: the first 16 of a frame's 192 samples, numbered 0 to 15 and coloured by phase group. Middle: the four segments of 48 samples, p = 0 with samples 0, 4, 8, 12, ..., p = 1 with 2, 6, 10, 14, ..., p = 2 with 1, 5, 9, 13, ... and p = 3 with 3, 7, 11, 15, ..., each sample 4i + (0, 2, 1, 3)[p]. Bottom: segment p = 1 lost, and the same 16 samples with every fourth one (2, 6, 10, 14) missing and interpolated from its neighbours](img/sample-order.svg)

### 5.2 Block floating point


**A PCM sample.** Digital audio is a row of whole numbers, here 42 480 per second for each stream. Each number, a *sample*, is the loudspeaker position at that instant. It has 16 bits, from -32 768 to 32 767; a step of one is one PCM unit, the least significant bit (LSB): this is *16-bit PCM*, what a DAC (digital-to-analogue converter) or a WAV file takes. The running example: a loud instant with the value 4269, and a quiet one with 37.

**The format.** The link sends 8 bits per sample plus one shared scale per block of samples; 16 bits for every sample would need twice the segments. The receiver rebuilds 16-bit PCM from that.

**The trick.** 4269 does not fit in 8 bits, which hold at most 127. So the bar shifts it right by 6 bits and keeps the top part, 66. It sends 66, the *mantissa* m, and the *shift* s = 6, coded in the 4-bit exponent field e (here e = 6). The receiver shifts back: 66 x 2^6 = 66 x 64 = 4224. The last 6 bits, worth 45, were cut off. The quiet 37 fits as it is: shift 0, sent exactly, nothing cut.

**Why "block".** One shift serves a whole *block*: the 192 samples of one stream in one frame (its four segments of 48). The bar picks the smallest shift at which the block's loudest sample still fits in 8 bits. A loud block loses its lowest bits on every sample; a quiet block loses nothing. So the shift follows the loudness of the music, frame by frame. One bit of shift is a factor of 2, or 6 dB. This is block floating point, the same idea as the scale factors of MPEG-1 Layer II, the near-instantaneous companding of NICAM and the exponents of AC-3.


**Louder than 16 bits.** The field codes the shift as s = 12 - v, where v is the field under a plain segment ID and the field + 16 under a quiet ID (ID bits 5 and 6 set, the form the bar gives its quietest blocks). Plain IDs may carry fields 0 to 2 (s = 12, 11, 10); quiet IDs carry fields 0 to 2 for s = -4 to -6. The loudest blocks, in loud dialogue on the centre stream, take shifts 9 and 10 and reach about 91 000, 9 dB over 16-bit full scale. So the stream carries about 17 bits, and a receiver with a 16-bit output keeps about 2 bits (12 dB) of headroom or clips those peaks.

**Cut, not rounded.** The bar drops the low bits instead of rounding (truncation; adding half a unit is the usual midpoint reconstruction). So the rebuilt sample is always a little low, by up to one mantissa unit. On loud blocks the receiver adds half a unit back: 4224 + 32 = 4256. Quiet blocks (shift 0 or less) are exact and get nothing.

![One 16-bit sample as bits: the 8-bit mantissa window at shift 6 with layers 0 to 2 below it, and at shift 0](img/bfp-window.svg)

On loud blocks the 8 bits leave noise 40 to 48 dB below the music (this is quantisation noise). The [refinement layers](#53-refinement-layers-bit-2-set) send the cut bits back, 2 bits per layer: 4269 = 4224 + 32 + 12 + 1.

| Part | Field | Adds | Sample so far |
|---|---|---|---|
| Base (e = 6, s = 6, one unit = 64) | m = 66 | 66 x 64 = 4224 | 4224 |
| Layer 0 | 2 | 2 x 16 = 32 | 4256 |
| Layer 1 | 3 | 3 x 4 = 12 | 4268 |
| Layer 2 | 1 | 1 x 1 = 1 | 4269 |

![The decode path: e = 6 and m = 66 from the burst, shift 6, 66 x 64 = 4224, layers 0 and 1 make 4268, half the cut unit makes 4270, one 16-bit sample to the DAC](img/bfp-to-pcm.svg)

**Back to PCM.** What the receiver does with the rebuilt samples is chapter 6.

### 5.3 Refinement layers (bit 2 set)

A refinement layer is a segment with ID bit 2 set; bits 3-4 name the stream and bits 0-1 the layer number k (0 to 3). Each layer adds the next 2 cut bits to all 192 samples of its stream, so the base plus four layers is a 16-bit mantissa. This is bit-plane coding, also called embedded or successive-refinement quantisation: the most significant bits go first and later planes refine them (the MPEG-4 BSAC audio coder used it).


**What the layers buy.** Each layer lowers the noise by about 12 dB. Signal power against error power per frame, on music, is the signal-to-noise ratio (SNR). dBFS is dB below digital full scale.

| Shift s (block peak) | Base, cut | Base + half unit | + layers 0-1 | + layers 2-3 |
|---|---|---|---|---|
| 0 and below (below -48 dBFS) | exact | exact (add nothing) | not sent | not sent |
| 1 to 4 (-48 to -24 dBFS) | 37-44 dB | 43-45 dB | exact 16-bit | not sent |
| 5, 6 (-24 to -12 dBFS) | 34-37 dB | 40-43 dB | 60-65 dB | exact 16-bit |
| 7, 8 (above -12 dBFS, mostly the bass stream) | 40-41 dB | 46-47 dB | 65-66 dB | exact 16-bit |

When each part of a frame arrives, and what holding the output for layers 2 and 3 costs, is in 6.4 Latency choices.

**Can you hear the difference?** No listening test was done, so this is a reading of the numbers. Quiet passages lose nothing. In loud passages, for a receiver that decodes only the base layer, the base layer's noise is white and sits 35 to 48 dB below the music overall, but above 10 kHz, where music has little energy, it comes close to the music: a faint hiss at the top of the band, mostly masked. Layers 0 and 1 push it about 25 dB further down at no cost in delay. Layers 2 and 3 work below that, so nobody is likely to hear them (inferred). The bar sends the layers, so this says nothing about the set's own speakers.


### 5.4 Volume and speaker levels

The master volume is applied in the stream, as a digital gain on the samples before sending. A receiver follows the bar's volume by itself and needs only a fixed output level.

| Volume change | L0 | U0 | U1 | L1 | Per step |
|---|---|---|---|---|---|
| 4 to 1 | -8.95 dB | -8.93 dB | -8.93 dB | -9.02 dB | 2.98 dB on average |

- Measured on the same music track at both volumes, about 2.98 dB per step between the two low settings. All four streams scale alike within 0.1 dB.
- The gain comes before the block floating point. The shift drops by 1 or 2 steps (1.5 on average, 9 dB), and the block peak |m| stays between 64 and 128 in every frame at both volumes. The bar rescales the samples and picks a new shift; it does not just scale the mantissas.
- The size of each single step, the curve above volume 4, volume 0 and mute are not known (open). The volume message carries a value that reads as the new gain in quarter dB (4.8 Messages in the status field); a level check against the message's value byte is open. The menu's rear, rear top and rear side levels change nothing in the bursts; the speaker applies them. The subwoofer level setting does not change the subwoofer feed (left group L1) either; the subwoofer applies it.

## 6. Application: the PCM wave

This chapter follows the samples of the four streams (5.1 Four streams) out of a receiver: how a receiver finds and follows its group, and how it assembles, plays and times a frame.

### 6.1 Left and right

Left and right are two groups, each with its own channel pair, hopping at the same moment (3.2 Hop pattern and the two groups). Each group carries the complete set L0, L1, U0, U1 for one speaker. Both send in the same frame, each with its own source channels. A receiver tunes to one group and gets one speaker, so a stereo rear pair needs two receivers. The burst says left or right in its group bits.

### 6.2 The receiver's steps

A receiver for one speaker has to find a bar burst, find both channels of the right group, and follow the hops. Six steps:

1. **Find a bar burst with the constant bits.** Tune to a grid channel and look for a burst whose descrambled header carries the constant header bits, matched against the receiver's stored copy. They recognise a bar of this family, not one bar; the receiver keeps to its own bar by its stored channel pair (step 5) and carrier offset. Search the receiver gain first (a one-time form of automatic gain control, AGC): a too-weak signal decodes badly, and a clipped one looks worse than it is. Only count bursts with the constant bits, so a foreign burst does not set the gain. The header's own checks over both carriers confirm a header and correct up to 4 wrong bits in it, constant and group bits included; a receiver that demodulates one carrier can read the other carrier's header on the same symbol timing.

2. **Reject aliases 8 MHz away.** A receiver that samples at 8 MS/s sees a channel 8 MHz away fold onto the tuned one. This "alias" looks like a weaker copy of the real channel, with the same constant bits. Compare the level of the channel with its neighbours: on the Open-Ensemble receiver an alias's real channel reads 12-16 dB stronger (measured). Do not use the phase error alone, because a weak real channel has the same high phase error as an alias.

3. **Find the partner channel one frame away.** First measure the bar's burst period on the found channel (it differs from nominal by tens of ppm). Then sweep the whole grid up to 5875 MHz and look for bursts that come exactly one frame after the found channel's bursts. Prefer the candidate with audio, then level, then the lowest phase error.

4. **Hop inside the gap.** Switch the local oscillator (LO, the receiver's tuning frequency) to the other channel during the gap after each burst. On the Open-Ensemble receiver an LO-only switch takes about 460 us, well inside the gap of about 2.2 ms.

5. **Verify before storing.** Store the pair only after a few seconds (Open-Ensemble uses 5 s) in which both channels deliver audio bursts at a similar rate and neither looks like an alias. Never store a pair without a partner or one seen only through header-only bursts.

6. **Repair when one channel starves.** Compare the two channels once a second. If one delivers far fewer bursts than the other, or looks like an alias, keep the healthy one and search the partner again. Limit how often this can happen, so a noisy room does not cause endless searching.

The side comes from the group bits.

![The receiver's steps: gain search; the stored pair, else a scan of the grid, until a burst with the constant bits and audio is found (if not, back to the scan); alias check by level; lock; measure the period and sweep for the partner; hop the pair; a health check each second, which stores the pair after a few seconds good and starts a repair at a limited rate, back to measuring the period and sweeping for the partner, when one channel starves](img/receiver-steps.svg)

*The receiver's steps as a loop: find a burst and lock, find the partner and hop; the health check stores the pair, or repairs it when one channel starves.*

### 6.3 Assembling and playing a frame

A receiver assembles each stream **by ID, across both carriers**.


The receiver does the steps of 5.2 Block floating point, for every sample of every block. It puts the samples back in order and hands them to the DAC, 42 480 per second. The loudspeaker then follows the row of numbers. Nothing else is needed: the bar already sends the DAC's rate, so there is no filter and no resampling. How a receiver keeps its own 42 480 in step with the bar is in 6.5 Clock following.

### 6.4 Latency choices

Layers 0 and 1 ride in the same burst and cost no delay; layers 2 and 3 arrive two bursts later and delay the output by two frames (9.04 ms) (5.3 Refinement layers (bit 2 set)).

Open-Ensemble has two modes. By default (low latency) it plays the base plus layers 0 and 1, then adds half the unit still cut, and leaves out layers 2 and 3, which arrive two frames later. In the full-layer mode (console command `hq on`, docs/CODE.md) it plays every frame two frames later and adds layers 2 and 3 from the burst two frames on when they arrive in time, which gives the full 16 bits; a frame whose layers do not arrive plays as in the default mode. From the air to the DAC the Open-Ensemble receiver takes 8.8 to 9.9 ms by default and 17.8 to 18.9 ms in the full-layer mode (docs/CODE.md).

**When a frame is complete.** Counted from the start of a frame's own burst, its base and layers 0 and 1 are in within about 2 ms, a re-send and the padding copy, both in the next burst, at 4.7 to 7 ms, and layers 2 and 3 at 10.5 to 11.5 ms (measured). The receive map covers only the base and layers 0 and 1, so layers 2 and 3 are best effort.
A receiver that holds about 12 ms of output can therefore take every repair in place and play 12-bit samples for a frame whose layers do not come (inferred). Whether the bar's own speakers do this, or run a lead of one frame and leave layers 2 and 3 to the subwoofer, is not known (open); an acoustic latency measurement at a real rear speaker would tell the two apart. Open-Ensemble's full-layer mode (above) works the first way.

### 6.5 Clock following

The frame clock sets the sample rate: each stream carries 192 samples per frame. Timed on one receiver's crystal the bar sends 42 478.1 samples per second, 44 ppm below 42 480, so a receiver that plays at exactly 42 480 on such a crystal runs fast, and its own crystal error adds to that. A receiver has to follow the bar's clock instead.

The Open-Ensemble receiver trims its audio clock to the bar, and the trim settles at -44.7 ppm against 42 480 Hz on the same board (mean over 4 minutes), matching the -44 ppm of the burst time stamps (measured). This needs the receiver to leave its clock divider's integer part alone: each rewrite of the whole divider clocks out extra samples, which the trim then hides by sitting off the bar's clock (measured).

### 6.6 What a listener's actions look like on the link

Volume, the rear level settings, the sound mode, the content, the digital level and the presence of the subwoofer leave the fixed header bits and the group bits the same, apart from the group bits 01 on some of the left group's frames with the subwoofer. A volume press and a subwoofer level change send a short status message of 4 frames (4.8 Messages in the status field); the level step itself comes with no other header change. The master volume reaches a receiver through the samples (5.4 Volume and speaker levels).

- **Sound mode.** In its surround modes the bar sends all four streams. In Standard sound mode the rear streams are not sent: L0, U0 and U1 are left out, and only L1 keeps flowing.
- **Level steps.** A step in the audio level comes with no header change of its own; the volume press that causes it sends a 4-frame status message (4.8 Messages in the status field).
- **Bitstream stop and start.** When bitstream audio stops or starts, the bar sends announcements in the header (4.2 The layout). The stop announcement comes a fraction of a second after the last audio segment. The start announcement can come a few frames before the first audio segment, but it also comes with or after the first audio frames, so a receiver cannot count on it before the audio (measured).
- **Header messages.** Some remote-control buttons send header messages (4.8 Messages in the status field). The frames are normal audio frames. A receiver that requires the status word `2000` drops their audio; one that ignores it plays them (inferred).



## 7. The methods

**Method and purpose.** Everything in this document comes from receiving the radio emissions of one HW-Q990F set, the author's own, in the author's home, with receive-only equipment (first a small SDR receiver taking band sweeps and IQ snapshots, then an ESP32-C5 streaming raw samples), and from decoding those recordings with software written for this project. The set was operated only through its normal controls (sources, remote, the user's pairing procedure) and test files played over HDMI. Nothing was transmitted on the link, and the bar and its speakers were not opened, modified or read out; which radio chip they use is not known. No Samsung firmware was read or decompiled, and no Samsung documentation, filing or confidential material served as a source. The purpose is interoperability: an independent receiver that plays audio the user's own soundbar already sends to its rear speakers, beside the maker's speakers, which it neither replaces nor alters. The receiver stores only what it observed on the air: the link's fixed, data-independent whitening sequence and the constant header fields that identify the format.

Only standard measurement methods, applied step by step:

- **Band sweeps and IQ captures.** A small radio receiver swept the 5.8 GHz band and took short IQ snapshots (raw complex samples) of every busy channel. This gave the channel grid, the burst timing, and the first demodulated symbols. Later the ESP32-C5's radio streamed raw samples continuously; with that the exact frame period, the hop pattern and the speaker replies were measured, and finally the audio was decoded on the chip itself.
- **Tagged multichannel test files over HDMI.** 5.1 and 7.1 test files with one tone per channel (1 kHz, 60 Hz for LFE) played from a PC to the TV, which passed multichannel audio to the bar. Which tone appears in which stream maps the streams.
- **A 1 kHz tone checked acoustically.** The decoded tone showed 4.52 cycles per 192 samples. A phone spectrum analyser showed the tone really is 1000 Hz, which fixes the sample rate at 42.48 kHz.
- **Level steps for the exponent.** A test file with known level steps of 6 dB showed how the exponent moves, which gave the block floating point formula.
- **Whitening.** The whitening sequence was recovered from the recordings.

The driver each stream feeds (5.1 Four streams) is inferred from the stream's content and equalisation, such as the height filter on U0, not measured at the drivers (inferred).

**References.** The standards that pin a parameter or a rule in this document:

- 47 CFR 15.247 and 15.249, US rules for intentional radiators in 5725-5850 and 5725-5875 MHz.
- ERC Recommendation 70-03, Relating to the use of Short Range Devices, Annex 1 (non-specific SRDs).
- ETSI EN 300 440, Short Range Devices; Radio equipment to be used in the 1 GHz to 40 GHz frequency range.
- ITU Radio Regulations, No. 5.150 (ISM designation of 5725-5875 MHz).



<a name="glossary"></a>
## Glossary

- **Channel A, channel B**: the two channels of a group. The group hops between them every frame.
- **Reply**: a speaker's short transmission back to the bar.
- **Segment count N**: the number of segments per carrier in a burst.
- **Segment ID**: the 8-bit label that says what a segment holds.
- **Refinement layer**: a segment that adds the next 2 bits of every sample of a stream, layer 0 to 3. Layers 0 and 1 ride in the frame's own burst; layers 2 and 3 come two frames later and are best effort: the receive map has no bit for them, so a lost one is not re-sent (5.3 Refinement layers (bit 2 set)).
- **Padding copy**: the extra segment that makes both carriers equally long.
- **Re-send**: a copy of a segment that a speaker reported missing, sent one frame later.
- **Block floating point**: 8-bit samples with one shared scale per block of 192 samples.
- **Mantissa m**: the 8-bit sample value as sent.
- **Shift s**: the power of two that scales the mantissas of one block.
- **Exponent field e**: the 4-bit field in each segment trailer that codes the shift (5.2 Block floating point).
- **Header**: the 72 bits per carrier after the cycle symbols, before the first segment.
- **Header word**: the headers of both carriers read as one word of 36 nibbles, one nibble per header symbol, the upper carrier's two bits on top: nibbles 0-20 the fields, 21-35 the check bits (4.2 The layout).
- **Constant header bits** (constant bits): the header bits that never changed on this bar, the fixed pattern of header nibbles 0-6 and 11-17 among them. What they encode is not known; a receiver matches them as a fixed pattern to recognise a bar of this family.
- **Group bits**: the low two bits of header nibble 18, which tell the left group from the right group.
- **Length byte**: header nibbles 19-20, 2N, the segments of the whole burst; on each carrier header bits 38-41 (4.2 The layout).
- **Status word**: header nibbles 7-10, a type byte (nibbles 7-8) and a value byte (nibbles 9-10): `2000` playing, `2001` paused, other types for a few frames at a time in announcements and header messages; a receiver ignores it except perhaps `2001` (4.2 The layout; 4.8 Messages in the status field).
- **Header message**: a run of 4 frames with a type other than `20` in the status word, sent while the audio goes on, for example mute on (`0c01`) and off (`0c00`) (4.8 Messages in the status field).
- **Segment trailer**: the last 72 bits of every segment: segment ID, exponent field e, CRC-24 and BCH-36 (4.6 The segment trailer).
- **Check bits**: the CRC and BCH bits that end every segment trailer and header (4.4 Check bits and whitening; 4.6 The segment trailer).
- **Header code**: the code word formed by the cycle symbols and the header bits of both carriers with their check bits; it corrects up to 4 wrong bits (4.4 Check bits and whitening).
- **Cycle symbols**: the five whitened symbols just before the header; they carry the frame's cycle step and group.
- **Receive map**: the part of a reply that says which segments of the answered burst arrived.
- **Grid point**: a frequency f(n) = 5727.35 + 2n MHz of the channel grid. The carriers sit on a second grid offset by 1 MHz, 5726.35 + 2n MHz (2.1 Channels).
- **Side**: left or right, the group a burst is for, read from its group bits.
- **Alias** (also image): a channel 8 MHz away that a receiver sampling at 8 MS/s sees folded onto the tuned one, a weaker copy with the same constant bits (6.2 The receiver's steps, step 2).
- **LSB**: least significant bit; as a unit, one step of the lowest bit of a 16-bit sample (5.2 Block floating point).
- **MS/s**: megasamples per second, the receiver's sampling rate, here that of its raw IQ capture.
- **Header-only burst**: a burst with N = 0: preamble, sync, cycle symbols and header, 89 symbols, about 60 us on air (3.3 The burst).
- **Source channel**: one audio channel of the source the bar plays (centre, LFE, side L, ...), as against a radio channel (1.2 Words used).
- **Standard sound mode**: the bar's sound mode whenever it is not in a surround mode; only L1 is sent and the rear streams are not sent (6.6 What a listener's actions look like on the link).
- **Full-layer mode**: Open-Ensemble's mode (console command `hq on`, docs/CODE.md) that plays every frame two frames later and adds refinement layers 2 and 3, the full 16 bits (6.4 Latency choices).
- **Carrier offset**: the difference between a carrier's received frequency and its grid value, as this receiver measures it; the sender's oscillator sets it, and it is steady for each device.
- **PCM**: pulse-code modulation, audio as a row of whole-number samples; here 16 bits at 42.48 kHz per stream (1.5 Sound quality).
- **DAC**: digital-to-analogue converter, which turns PCM samples into the signal a loudspeaker follows.
- **dBFS**: dB below digital full scale; 0 dBFS is the largest 16-bit sample, 32 767.



Samsung and the product names are trademarks of Samsung Electronics, used only to identify the products concerned; ESP32 is a trademark of Espressif Systems. Open-Ensemble is an independent project: it is not affiliated with, endorsed by or connected to Samsung or any other soundbar maker, and nothing here is a Samsung product or service. This document describes RSL-SRD for interoperability and research.
