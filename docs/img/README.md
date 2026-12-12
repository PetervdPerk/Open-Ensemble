# Logo assets

The wordmark in `logo-wordmark.svg` (838.5 x 220) is set in Outfit (v1.100), Bold 700 for the title and Regular 400 for the subtitle, licensed under the SIL Open Font License 1.1: https://github.com/google/fonts/tree/main/ofl/outfit
The mark is Outfit Bold's O with three speaker cabinets in a row in its counter: small, large (woofer and tweeter), small, the small ones slightly lower.
All text is converted to outlines (SVG paths), so no font needs to be installed to render the logo.
Light palette: ink `#2B3440`, accent teal `#13866F` (cabinets, the title's O), light teal `#7FBFB0` (woofer and tweeter dots), subtitle grey `#5B6573`.
Dark mode (`prefers-color-scheme: dark`): ink `#E6EAEF`, subtitle grey `#A9B1BC`; the teal colours are unchanged.

# Figures

`header-layout.svg` (940 x 556): one carrier's burst in proportion to its symbols, each part marked fixed or variable, and below it the headers of both carriers as one word of 36 nibbles (21 of fields, each labelled with its hex value or field name, and 15 of check bits), with an inset showing one nibble as one symbol of each carrier, the upper carrier's two bits on top; below that, led from the trailer box, the 72-bit segment trailer in proportion (segment ID 8 bits, exponent field 4, CRC-24 24, BCH-36 36); for docs/PROTOCOL.md "The burst header and the segment trailer". Same fonts, stroke widths and colours as the other figures: teal for constant nibbles, amber for fields that change from burst to burst or from segment to segment, blue for the check bits.

`wiring.svg` (960 x 290): two panels, each a Seeed Studio XIAO ESP32-C5 (USB-C at the top, right-hand pin row) wired to one output board: left the geediy PCM5102 MK2.0 DAC board, right the Adafruit 6513 amplifier board (two MAX98357A, terminals LEFT and RIGHT); five wires per panel, one colour per signal (5V red, GND ink, bit clock blue, word clock amber, data teal), unconnected pins drawn hollow; for docs/HARDWARE.md "Seeed Studio XIAO ESP32-C5 (tested)". Same fonts, stroke widths and colours as the other figures.

`bfp-to-pcm.svg` (720 x 340): from the burst back to a PCM sample in six steps, from the exponent 6 and the mantissa 66 through the shift, the refinement layers and half the cut unit to one 16-bit sample for the DAC at 42 480 samples per second; for docs/PROTOCOL.md "Block floating point".

`bfp-window.svg` (720 x 322): one 16-bit sample drawn as bits 15 to 0, with the 8-bit mantissa window and refinement layers 0 to 2 in a loud block (shift 6) and the mantissa as the whole sample in a quiet block (shift 0); for docs/PROTOCOL.md "Block floating point".

`channel-carriers.svg` (960 x 520): top, the band from 5725 to 5875 MHz with the 74 points of the 2 MHz channel grid, the range where channels were seen on air and one group's channel pair; bottom, one channel zoomed with its two pi/4-DQPSK carriers at f - 1 MHz and f + 1 MHz and the segments each carries; for docs/PROTOCOL.md "Two carriers in one channel".

`hop-frame.svg` (940 x 256): one frame of one group on two lanes, channel A and channel B: the bar burst, the gap with the speaker replies, and the hop to the other channel each 4.520 ms frame; for docs/PROTOCOL.md "Hop pattern and the two groups".

`sample-order.svg` (940 x 428): the first 16 samples of one stream coloured by phase group, the four segments of 48 samples that take every fourth sample (segment p holds 4i + (0, 2, 1, 3)[p]), and segment p = 1 lost, the stream then missing every fourth sample, each interpolated from its neighbours; for docs/PROTOCOL.md "Four streams". Same fonts, stroke widths and colours as the other figures, plus blue and purple for the third and fourth phase group.

`receiver-steps.svg` (960 x 340): the receiver's steps from gain search, stored pair or grid scan, alias check and lock to period measurement, partner sweep and hopping, with the health check each second that stores the pair or starts a repair; for docs/PROTOCOL.md "The receiver's steps".

`signal-chain.svg` (1000 x 320): the receiver signal chain, antenna into the ESP32-C5 radio, the IQ debug tap past the Wi-Fi modem, radio decoder and frame decode on the chip, then the I2S DAC output and a USB serial test path; for README.md "How it works".

`system.svg` (830 x 300): what the bar sends to whom: the left group to the left rear speaker and the subwoofer, the right group to the right rear speaker, and the right group's unused centre stream to a mono speaker with an Open-Ensemble receiver; for docs/PROTOCOL.md "What it carries".

`tool-80x24.svg` (994 x 635.6): a screenshot of the setup tool in an 80x24 terminal (feed list, Bar panel with Link: GOOD, playback and spectrum), written by `tools/open_ensemble_tool.py --screenshot`; for README.md "Set up" and tools/README.md "Host tools".
`setup.jpg` (900 x 554 pixels): the Seeed Studio XIAO ESP32-C5 and the PCM5102 MK2.0 DAC board side by side; for README.md "Why".
