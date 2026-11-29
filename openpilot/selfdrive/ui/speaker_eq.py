"""Static EQ for the comma four speaker: cut the housing's 5-9 kHz peak and other bumps above ~1.2 kHz so sounds play closer
to the source. Measured with an iPhone 10 cm in front of the grille, the same within ~1 dB on two comma fours."""
import numpy as np

SAMPLE_RATE = 48000

# speaker response, dB re 1 kHz
RESPONSE_HZ = [150, 168, 189, 212, 238, 267, 300, 337, 378, 424, 476, 535, 600, 673, 756, 849, 952, 1069, 1200, 1347, 1512, 1697,
               1905, 2138, 2400, 2694, 3024, 3394, 3810, 4276, 4800, 5388, 6048, 6788, 7620, 8553, 9600, 10776]
RESPONSE_DB = [-40.1, -38.8, -36.5, -34.1, -32.3, -30.0, -27.2, -24.5, -20.8, -16.7, -14.4, -12.8, -10.4, -6.8, -3.1, -0.9, 0.2, -0.2,
               -1.5, -0.5, 1.2, 1.6, 1.4, 0.8, 0.2, -0.4, -2.3, -3.7, -1.6, 3.4, 8.3, 11.1, 13.0, 16.4, 18.9, 16.5, 10.8, 6.2]


def eq_gain(f):
  # never boost the lows the speaker can't play
  r = np.interp(np.log2(np.maximum(f, 1)), np.log2(RESPONSE_HZ), RESPONSE_DB)
  t = np.clip((f - 1000) / 500, 0, 1)
  db = np.clip(-r, -18, 3) * t * t * (3 - 2 * t)
  db = np.where(db < 0, 0.85 * db, db)
  return 10 ** (db / 20)


def apply(x):
  n = len(x) + SAMPLE_RATE // 10
  f = np.fft.rfftfreq(n, 1 / SAMPLE_RATE)
  y = np.fft.irfft(np.fft.rfft(x, n) * eq_gain(f), n)[:len(x)]
  # keep the original peak so a sound that already reaches full scale doesn't clip
  return (y * min(1., np.abs(x).max() / max(np.abs(y).max(), 1e-9))).astype(x.dtype)
