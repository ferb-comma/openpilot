# Handoff: comma four speaker correction (`c4-speaker-correction`)

**Status:** the saved baseline Shane asked for (Nov 28 2026). No PR, not wired into soundd. Later experiments build on top of it.

**What it is:** `openpilot/selfdrive/ui/speaker_correction.py`, numpy only. `correct(x)` takes float samples at the level they will be played.
- **EQ:** cuts the housing 5-9 kHz peak and other bumps above ~1.2 kHz, never boosts below 1 kHz. In the music measurements the error against the file went from ~5 dB to ~1.5 dB (630 Hz-10 kHz). Unit 2 response is within 0.9 dB of unit 1, so the EQ carries between units.
- **Limiter:** smooth, at 0.85 FS (`MAX_LEVEL`). At 1.0 the chain hard clips, with odd harmonics up to the 13th.
- **Distortion cancellation (pre-distortion):**
  - cone excursion e = 2nd-order lowpass (850 Hz, Q 1.5) of x;
  - for h = 2 and 3, a Chebyshev T_h(e/A), with A the Hilbert envelope, makes exactly harmonic h;
  - it is scaled by A^growth (H2 grows with level^2, H3 with level^1.7);
  - then filtered by a fitted G2_h, from iPhone recordings of tones with a small injected harmonic at 4 phases;
  - the fit is a compromise over 2 units. Per-unit fits up to H5 cut more on their own unit but made the other unit worse.
  - Result: THD 2-4x lower at 315 Hz-1 kHz on both units, 1.5-2.5x in the bass. Music ~4 dB cleaner, mostly from the EQ.

**Checked:** matches the prototype it came from to -68 dB on music and alerts, and exactly on tones.

**Next:**
- soundd integration. The distortion terms depend on final level, so precompute each sound at a few volume steps and play the nearest. The EQ alone is level independent.
- More units, for the unit-to-unit spread.
- An in-car measurement at the driver head.
- `limit()` is a per-sample Python loop (slow on device); vectorize it first.
- The "airy" hiss on low tones is broadband 5-15 kHz pulsing at 2f with the cone, likely grille air or rub. It is not cancellable; it is a hardware item.

## Background: the comma four speaker

- **Chain:** Same Sky CMS-181345-18S-X8 (18x13 mm, 8 ohm) on a TI TPA2011D1 class-D amp, fed by the panda's STM32H7 12-bit DAC over I2S.
- **Measured response,** iPhone 10 cm in front of the grille, on two desk units:
  - flat within ±2 dB from 850 Hz to 3 kHz;
  - +10 to +20 dB peak at 5-9 kHz, most likely the housing front cavity or grille, since it isn't in the datasheet;
  - below 700 Hz it falls ~12 dB/oct: -11 dB at 600 Hz, -19 at 400, -27 at 300, about -40 at 150.
- **Distortion (THD) at 0.9 FS:** 20-30% at 150-380 Hz, 12-16% at 420-750 Hz, 6-10% at 850-1500 Hz, 2-4% above. At 1.0 FS the chain hard clips.
- **Why it sounds tinny and harsh:** the harmonics of low and mid notes land in the 5-9 kHz peak and get boosted.
- **Don't measure with the device's own mic:** it underreads the lows, and its highs differ a lot between units.
- **The goal (Shane):** device playback as close to the file as possible. That way alerts designed on good headphones sound as intended on the device.
- **How it was tuned:** in a loop, with iPhone recordings plus Shane's ears on a blind A/B page served from the device, never a blind edit.
- **What Shane's ears rejected:**
  - a static high-pass below 500 Hz;
  - transposing alerts to suit the speaker;
  - harmonic stacks on alerts;
  - virtual bass from harmonics. On this speaker it can only use the 7th-16th harmonic of real bass, which sounds like a "distant trumpet", not bass.
- **Related branches on ferb-comma/openpilot,** none with a PR yet:
  - `c4-speaker-correction`: EQ + 0.85 cap + distortion cancellation;
  - `c4-speaker-lowmid-fill`: the above plus a dynamic 250-600 Hz fill;
  - `soundd-output-level`: soundd volume capped at 0.85 on comma four;
  - `soundd-fade`: fade a sound cut off by a new alert;
  - `soundd-sound-edges`: fade the hard edges of the sound files;
  - `soundd-speaker-eq`: the EQ alone, applied at load.
- **Delete this file before opening a PR.**
