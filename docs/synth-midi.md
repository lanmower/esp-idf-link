# Synth CC/NRPN facts

The firmware has no synth driver: it sends only clock/transport and the bass loop's CCs.
The MiniNova and microKORG drivers were removed (never instantiated, so they never sent
anything; see them with `git show 8d5a78d:main/synth_mininova.cpp`).

## Sending

- NRPN write: CC99 = MSB, CC98 = LSB, CC6 = value, CC38 = 0, then CC101 = 127 and CC100 = 127.
  The null reset is mandatory: without it a later CC6 is read as NRPN data (MicroKorg, Micron,
  RC-505).
- Note-off velocity is 0: note-on velocity in a note-off sticks notes on RC-505 MK2 and KO2.
- A burst of NRPNs needs the 256-byte UART TX ring; 1 ms between NRPNs was used for patch setup.

## MiniNova

Source of truth: `mininova-nrpn-chart.txt` (Novation MiniNova Extended CC & NRPN Map).

| What | Address | Values |
|---|---|---|
| Filter 1 frequency / resonance | CC 74 / CC 71 | 0..127 |
| Filter 1 type | CC 68 | 3 = LP24 |
| Mixer post-FX level (was used for sidechain level) | CC 59 | 52..82 = -12..+18 dB |
| FX1 level | CC 91 | for the Gator this is wetness: 127 = full (Manual v1.01) |
| FX routing | NRPN 0:97 | 0..7 |
| FX1 select | NRPN 0:99 | 6 = Delay 1, 8 = Reverb 1, 14 = Gator |
| Delay 1 time / sync / feedback | NRPN 1:6 / 1:7 / 1:8 | sync 0..35, 0 = off |
| Reverb 1 decay / damping | NRPN 1:19 / 1:20 | |
| Gator rate sync / edge slew / hold | NRPN 1:49 / 1:52 / 1:53 | |
| LFO2 waveform / rate sync | NRPN 0:79 / 0:86 | rate sync 0..35, 0 = off |
| Mod matrix 1 source / depth / destination | NRPN 1:83 / 1:86 / 1:87 | source 8 = LFO2+, destination 21 = Filter 1 frequency, depth 64 = zero |

The removed driver disagreed with this chart. Do not reuse its numbers: it sent 0:98 for FX
routing (that is FX feedback), 0:97 to select the Gator, 1:1..1:17 for Gator parameters (those
are Distortion and Delay), 0:68 for filter type, 0:40 for LFO2 shape, 1:40 for LFO2 sync enable
and 0:56..0:58 for the mod matrix (envelope 6).

## microKORG

As the removed driver had them; not checked against a manual or a unit.

| CC | Use | CC | Use |
|---|---|---|---|
| 12 | delay on | 74 | filter cutoff |
| 13 | delay sync, 0 = off, 1..32 | 75 | LFO2 shape |
| 14 | delay time | 76 | LFO2 rate |
| 15 | delay depth / feedback | 77 | LFO2 depth, 64 = zero |
| 7 | volume (was used for sidechain level) | 78 | LFO2 to filter, 64 = zero |
| 71 | filter resonance | 79 | LFO2 sync |
| 91 | effect depth | 123 | all notes off |

The microKORG has no reverb; CC 16..19 were placeholders for it, not real parameters.
