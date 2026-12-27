# Bassline controls: the eight-beat loop, four pads, two dials

Status: **implemented in firmware** (`main/bass_engine.cpp`, `main/state_machine.cpp`, `main/control_model.{h,cpp}`)
and host-witnessed in CI (`tools/control-model-witness.sh`, `tools/bass-loop-witness.sh`). The approach-based engine,
the 64-bar phrase and the grooves were removed.

## The control map

Pads are numbered 0 to 3. Dial 0 is the first pot, dial 1 the second.

| Pad | Gesture | Dial 0 | Dial 1 |
|---|---|---|---|
| 0 | single tap | scale (friendly list only) | width: held pitch to arp, higher and lower |
| 0 | double tap, held | gate width, 0 to 100 percent | arp speed: half, quarter, double, triplet, quad |
| 1 | single tap | pitch offset, -1 to +1 octave along the scale | rhythm: one of 32 step patterns |
| 1 | double tap, held | random octave up and down, by intensity | random note drop-out, by intensity |
| 2 | single tap | LFO type (mod wheel, CC 1) | LFO speed |
| 2 | double tap, held | LFO width, -100 to +100 percent | filter shift, -100 to +100 percent (CC 74) |
| 3 | single tap | sidechain gate (33 levels, full to silent) | octave, -3 to +3 |
| 3 | double tap, held | loop window, 1-2 bars (4-8 beats) | chromatic aberration, by intensity |

A single tap selects the pad's single settings and starts the sequencer. A double tap, while held, sends the dials to
that pad's double settings. Releasing the pad returns them to the single settings.

## The loop and the recorder

- The loop is **at most eight beats: two bars**. The window dial (pad 3 double-tap, dial 0) sets it to 1 bar
  (4 beats) or 2 bars (8 beats), and no control lengthens it past eight beats. A shortened window takes effect
  at the next turnaround of the *new* length.
- The window is **structural, not automation**: unlike the other settings it is not recorded to the loop and it
  does not revert at the turnaround. A recorded loop length would snap back to the default at the very
  boundary it was meant to apply at, so the loop never actually shortened.
- Every setting is recorded through `ctl::LoopTrack`:
  - dials act only while a pad is held; a touch lasts for the whole hold and ends on release;
  - starting a touch replaces that setting's old recording with a clean line;
  - while the pads are held, the dial settings record and override the track at each step, still positions included;
  - the last value stays as the fallback for steps never recorded, so an adjusted setting stays where it was left.

## Defaults I chose where the request was open

1. **Approach names** (ROLL, ACID and the rest) are removed. Their pads now carry the new settings.
2. **The loop replaces the 64-bar phrase.** The loop is the phrase.
3. **Adjustment period** means the whole pad hold: a dial move starts a clean line and
   releasing the pad ends the touch. Every step passed while held records the live value,
   still positions included.
4. **Fill and reset.** Two pads held record fill, marking each step the loop passes while held. Three pads held
   unfill, removing each step passed. Four pads reset: they clear every recording and fill, and return every setting
   to its default. Nothing is copied from the rhythm; steps never held keep following it.
5. **Sidechain** is the volume-modulation dial: at its minimum every sixteenth sounds, at its maximum the beat is silent.
6. **Sidechain levels:** the dial has 33 levels (`floor(v * 33)`, capped at 32). Each level removes exactly one
   sixteenth and never adds one, in an order that keeps the downbeat longest: level 16 is every eighth, level 24 every
   quarter, level 31 only the downbeat, level 32 silent.
7. **Random octave, drop-out and aberration patterns** are seeded when a setting is touched, so each new change gives a new pattern, and the same
   entry gives the same pattern.
8. **Defaults at boot:** scale 0, width 0, pitch offset 0, rhythm 31 (every sixteenth), LFO sine with the speed dial
   at 0.25 (`lfoCyclesPerBarForDial(0.25)` = 1.1875 cycles per bar), sidechain at 0 (fully open),
   octave 0, gate width 50 percent, arp 16ths, no random octave
   or drop-out, LFO width 0, filter centred, loop 2 bars (8 beats), no aberration. Those defaults are a gated
   sixteenth-note roll, because the rhythm is every sixteenth and the gate is fully open.

## Still open

- Hardware check of the new control map on the board. The host witnesses cover the model and the engine's output,
  not the synths.
- Closed: the old synth drivers (`synth_mininova.cpp`, `synth_microkorg.cpp`) are no longer in the build.
  No instance of either was ever created (`g_current_synth` stayed null), so they sent no patch or CC traffic.
- Whether the Pi's aloop should also carry the loop; the port-4447 phrase message was withdrawn.
