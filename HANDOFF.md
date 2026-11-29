# Handoff: soundd fade on cut (`soundd-fade`)

**Status:** works; Shane heard it fixed on a device (Nov 28 2026). No PR yet.

**What it is:** when a new alert replaces the playing sound, soundd used to switch instantly (`update_alert`), mid waveform. That clicks: for example, brake and then RES 0.2 s later chops disengage. The same happens when a looping sound stops and when critical switches to critical_max. The fix mixes a 10 ms ramp-down of the cut sound over the new one (`start_fade_out`).

**Checked:** rendered exactly what soundd outputs, with its own class, for the cut cases, and listened to them on the device.

**Next:**
- Open a PR (it stands alone).
- Not covered: the clicks Shane hears at each ding inside critical_max on the device but not on headphones. Those are the square wave harmonics switching on by ~25 dB in 4-6 ms, boosted by the housing 5-9 kHz peak; the file has no discontinuity there. Fades and silence at the dings did not help.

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
