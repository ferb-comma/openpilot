# Handoff: comma four speaker, music branch (`c4-speaker-music`)

**Status:** where the "sound good for music" experiments go (Shane, Nov 29 2026). Everything from the speaker work is here except the click fixes: `soundd-fade` and `soundd-sound-edges` stay separate. No PR yet. The correction is not wired into soundd yet; only the volume cap is.

**Direction:** first, as close to the file as possible (`c4-speaker-correction`). Shane is now fine going further, toward "pleasant, like Apple does".

**Contents:**
- `c4-speaker-correction`: EQ, smooth limiter at 0.85, H2/H3 distortion cancellation.
- `c4-speaker-lowmid-fill`: a dynamic 180-700 Hz fill of at most 5 dB, and a look-ahead peak limiter at 0.85. Details below.
- `soundd-output-level`: soundd volume capped at 0.85 on comma four.

**What it is:** `openpilot/selfdrive/ui/speaker_correction.py` from `c4-speaker-correction`, plus two changes.
- `fill_low_mids()` lifts 180-700 Hz by up to `LOW_MID_FILL_DB` (5 dB, Shane: halfway between the +4 and +6 he heard).
  - Full lift at 250-300 Hz, tapering to nothing by 700 Hz, so low vocals stay as they are.
  - It lifts less when that band is already loud: band peak kept under `LOW_MID_PEAK` (0.35), with a ±10 ms look-ahead.
  - It also drops everything under ~150 Hz, which the speaker can't play and which only eats headroom.
- `peak_limit()` replaces the old final `np.clip(.., -0.95, 0.95)`. It's a look-ahead limiter, so no sample passes 0.85.

**Why:** with only the neutral correction, the low end stays as the speaker plays it (-10 to -25 dB at 250-600 Hz). Filling part of that gap brought songs much closer to the iPhone reference by ear. Fast Car was "super close". A fixed boost of +8 to +12 dB made Do I Wanna Know crackle and click: its peaks reached 2.6x the cap, and the limiter clamped them in milliseconds. The dynamic version keeps that song at peak 0.91, with no gain reduction over 3 dB.

**Checked:**
- `correct()` here is bit-identical to the "bass 2" files Shane listened to, before their loudness matching.
- On the A/B page, every version was scaled as a whole to the same A-weighted loudness through the measured speaker response. This branch does no loudness matching, so it plays a bit louder than `c4-speaker-correction`.
- Listened to on one desk unit, from iPhone references of 8 songs and 10 alerts.
- Not recorded with the iPhone yet, so its distortion is unmeasured.

**Next:**
- Record it with the iPhone to check that the fill adds no audible distortion. The speaker distorts most where the fill works.
- Amount: 5 dB, Shane's pick: halfway between the +4 and +6 he heard (+6 "too much").
- Next tries, toward "pleasant":
  - a gentle treble tilt;
  - a vocal presence boost at 1.5-4 kHz (Shane: "all vocals sound like they need a vocal boost"). It's the safest band to boost: 2-4% THD, above the cone resonance so little excursion, and stop before the 5-9 kHz housing peak;
  - more fill at low volume than at high (loudness compensation).
- soundd integration: the distortion part depends on final level, so precompute each sound at a few volume steps.
- `limit()` is a per-sample Python loop: ~140 s per 20 s of audio on the device. Vectorize it like `peak_limit()` before running anything at soundd startup.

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
