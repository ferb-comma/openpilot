# Handoff: soundd speaker EQ (`soundd-speaker-eq`)

**Status:** an experiment; no PR yet.

**What it is:** only the EQ part of `c4-speaker-correction` (it cuts the housing 5-9 kHz peak, nothing below 1 kHz). It is applied to each sound at load on mici, keeping each sound original peak level. It is level independent, so soundd volume steps do not matter.

**Next:** decide between this and the full correction. In listening, the EQ made Get Lucky clearly better, Porter "not worse", and the alerts mostly the same.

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
