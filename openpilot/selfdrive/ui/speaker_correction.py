"""Make sound played on the comma four speaker closer to the source: flatten the speaker's response and cancel the
harmonics it adds. Fitted from iPhone recordings 10 cm in front of the grille, checked on two comma fours."""
import numpy as np

SAMPLE_RATE = 48000
MAX_LEVEL = 0.85  # the output hard clips at full scale

# speaker response, dB re 1 kHz
RESPONSE_HZ = [150, 168, 189, 212, 238, 267, 300, 337, 378, 424, 476, 535, 600, 673, 756, 849, 952, 1069, 1200, 1347, 1512, 1697,
               1905, 2138, 2400, 2694, 3024, 3394, 3810, 4276, 4800, 5388, 6048, 6788, 7620, 8553, 9600, 10776]
RESPONSE_DB = [-40.1, -38.8, -36.5, -34.1, -32.3, -30.0, -27.2, -24.5, -20.8, -16.7, -14.4, -12.8, -10.4, -6.8, -3.1, -0.9, 0.2, -0.2,
               -1.5, -0.5, 1.2, 1.6, 1.4, 0.8, 0.2, -0.4, -2.3, -3.7, -1.6, 3.4, 8.3, 11.1, 13.0, 16.4, 18.9, 16.5, 10.8, 6.2]

# low-mid fill: the speaker is 10-25 dB down at 250-600 Hz; lift that band, but keep its peaks under LOW_MID_PEAK
LOW_MID_FILL_DB = 6.
LOW_MID_PEAK = 0.35

# cone excursion model: 2nd order lowpass around the speaker's resonance
EXCURSION_HZ, EXCURSION_Q = 850., 1.5

# for a tone of FIT_LEVEL at f Hz, adding -FIT_LEVEL * |m| * sin(h*w*t + angle(m)) cancels the speaker's own harmonic h
FIT_LEVEL = 0.6
HARMONIC_FITS = {
  2: {140: 0.01509+0.00984j, 160: 0.01864+0.01037j, 200: 0.01421+0.00704j, 250: 0.01175+0.00516j, 315: 0.00979+0.00416j,
      400: 0.00748+0.00241j, 500: 0.00428+0.00196j, 630: 0.00249+0.00298j, 800: 0.00418+0.00614j, 1000: 0.01656+0.00523j},
  3: {140: -0.00111-0.00333j, 160: -0.00153-0.00415j, 200: -0.00221-0.00324j, 250: -0.00364-0.00361j, 315: -0.00641-0.00304j,
      400: -0.01155+0j, 500: -0.01507+0.00953j, 630: -0.00259+0.03174j, 800: 0.05211-0.00115j, 1000: -0.027-0.04446j,
      1250: -0.02224+0.02837j, 1600: 0.00931-0.00397j},
}
HARMONIC_GROWTH = {2: 2.0, 3: 1.7}  # the speaker's harmonic grows with level**growth
CHEBYSHEV = {2: lambda u: 2 * u**2 - 1, 3: lambda u: 4 * u**3 - 3 * u}  # T_h(cos) is exactly harmonic h


def smoothstep(f, a, b):
  t = np.clip((f - a) / (b - a), 0, 1)
  return t * t * (3 - 2 * t)


def eq_gain(f):
  # cut the housing's 5-9 kHz peak and other bumps above ~1.2 kHz, never boost the lows
  r = np.interp(np.log2(np.maximum(f, 1)), np.log2(RESPONSE_HZ), RESPONSE_DB)
  db = np.clip(-r, -18, 3) * smoothstep(f, 1000, 1500)
  db = np.where(db < 0, 0.85 * db, db)
  return 10 ** (db / 20)


def excursion(f):
  s = 1j * f / EXCURSION_HZ
  return 1 / (s * s + s / EXCURSION_Q + 1)


def apply_filter(x, response):
  n = len(x) + SAMPLE_RATE // 10
  f = np.fft.rfftfreq(n, 1 / SAMPLE_RATE)
  return np.fft.irfft(np.fft.rfft(x, n) * response(f), n)[:len(x)]


def envelope(x):
  n = len(x) + SAMPLE_RATE // 10
  h = np.zeros(n)
  h[0] = 1
  h[1:(n + 1) // 2] = 2
  if n % 2 == 0:
    h[n // 2] = 1
  return np.abs(np.fft.ifft(np.fft.fft(x, n) * h))[:len(x)]


def harmonic_filter(h):
  # filter that turns the Chebyshev term of the excursion into the fitted cancelling harmonic, interpolated between fit tones
  t = np.linspace(0, 2 * np.pi, 4096, endpoint=False)
  coef = 2j * np.mean(CHEBYSHEV[h](np.sin(t)) * np.exp(-1j * h * t))
  tones = np.array(sorted(HARMONIC_FITS[h]))
  g = excursion(tones)
  points = np.array([-FIT_LEVEL * HARMONIC_FITS[h][f] for f in tones])
  points /= coef * (FIT_LEVEL * np.abs(g)) ** HARMONIC_GROWTH[h] * np.exp(1j * h * np.angle(g))
  mag, phase = np.log(np.abs(points)), np.unwrap(np.angle(points))

  def response(f):
    lf = np.log2(np.maximum(f, 1))
    taper = smoothstep(f, 0.75 * h * tones[0], h * tones[0]) * (1 - smoothstep(f, h * tones[-1], 1.35 * h * tones[-1]))
    return np.exp(np.interp(lf, np.log2(h * tones), mag) + 1j * np.interp(lf, np.log2(h * tones), phase)) * taper
  return response


def cancel_distortion(x):
  e = apply_filter(x, excursion)
  a = np.maximum(envelope(e), 1e-4)
  u = np.clip(e / a, -1, 1)
  y = x.copy()
  for h in HARMONIC_FITS:
    y += apply_filter(a ** HARMONIC_GROWTH[h] * CHEBYSHEV[h](u) * (a > 2e-4), harmonic_filter(h))
  return y


def low_mid_band(f):
  # the part of the speaker's low-end loss worth filling: full at 250-300 Hz, nothing by 700 Hz (low vocals stay as they are)
  return smoothstep(f, 180, 250) * (1 - smoothstep(np.log2(np.maximum(f, 1)), np.log2(300), np.log2(700)))


def fill_low_mids(x, max_db=LOW_MID_FILL_DB):
  # lift the band by up to max_db, less where it is already loud so the cone and the limiter aren't pushed
  band = apply_filter(x, low_mid_band)
  k = int(0.01 * SAMPLE_RATE)
  env = np.lib.stride_tricks.sliding_window_view(np.pad(envelope(band), k, mode='edge'), 2 * k + 1).max(axis=1)
  gain = np.clip(LOW_MID_PEAK / np.maximum(env, 1e-6), 1, 10 ** (max_db / 20))
  w = np.hanning(2 * k + 1)
  gain = np.convolve(np.pad(gain, k, mode='edge'), w / w.sum(), mode='valid')
  below_speaker = apply_filter(x, lambda f: 1 - smoothstep(f, 110, 180))  # the speaker can't play it, it only eats headroom
  return x - below_speaker + (gain - 1) * band


def peak_limit(x, level=MAX_LEVEL):
  # look-ahead: the gain is the min over +-3 ms, smoothed over +-1.5 ms, so no sample passes level
  k = int(0.003 * SAMPLE_RATE)
  gain = np.minimum(1, level / np.maximum(np.abs(x), 1e-9))
  gain = np.lib.stride_tricks.sliding_window_view(np.pad(gain, k, mode='edge'), 2 * k + 1).min(axis=1)
  k = int(0.0015 * SAMPLE_RATE)
  w = np.hanning(2 * k + 1)
  return x * np.convolve(np.pad(gain, k, mode='edge'), w / w.sum(), mode='valid')


def limit(x, level=MAX_LEVEL):
  attack, release = np.exp(-1 / (0.0005 * SAMPLE_RATE)), np.exp(-1 / (0.05 * SAMPLE_RATE))
  peak = np.empty_like(x)
  p = 0.
  for i, s in enumerate(np.abs(x)):
    p = attack * p + (1 - attack) * s if s > p else release * p + (1 - release) * s
    peak[i] = p
  k = int(0.0015 * SAMPLE_RATE)
  w = np.hanning(2 * k + 1)
  gain = np.convolve(np.pad(np.minimum(1, level / np.maximum(peak, 1e-9)), k, mode='edge'), w / w.sum(), mode='valid')
  return x * gain


def correct(x):
  # x: float samples at the level they will be played
  y = limit(apply_filter(fill_low_mids(x), eq_gain))
  return peak_limit(cancel_distortion(y))
