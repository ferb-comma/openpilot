"""Make sound played on the comma four speaker closer to the source: flatten the speaker's response and cancel the
harmonics it adds. Fitted from iPhone recordings 10 cm in front of the grille, checked on two comma fours."""
import json
import os
import numpy as np

SAMPLE_RATE = 48000
MAX_LEVEL = 0.85  # the output hard clips at full scale

# speaker response, dB re 1 kHz
RESPONSE_HZ = [150, 168, 189, 212, 238, 267, 300, 337, 378, 424, 476, 535, 600, 673, 756, 849, 952, 1069, 1200, 1347, 1512, 1697,
               1905, 2138, 2400, 2694, 3024, 3394, 3810, 4276, 4800, 5388, 6048, 6788, 7620, 8553, 9600, 10776]
RESPONSE_DB = [-39.3, -37.0, -33.9, -30.3, -29.3, -27.2, -24.5, -23.8, -21.8, -17.6, -16.2, -14.8, -10.7, -7.8, -3.4, -0.3, 0.0, 0.6, -1.3,
               -0.8, 0.4, 0.7, 0.1, -0.9, -2.9, -4.8, -4.1, -8.0, -3.8, 2.2, 10.0, 10.3, 13.0, 16.4, 17.9, 15.5, 9.8, 5.2]

# low-mid fill: the speaker is 10-25 dB down at 250-600 Hz; lift that band, but keep its peaks under LOW_MID_PEAK
LOW_MID_FILL_DB = 5.
LOW_MID_PEAK = 0.35

# cone excursion model: 2nd order lowpass around the speaker's resonance
EXCURSION_HZ, EXCURSION_Q = 850., 1.5

# fitted filters that turn each Chebyshev term into the input that cancels the speaker's own harmonic (speaker_fit.json):
# terms x1-x3 scale with the cone excursion's envelope (^1-3), i1-i2 with the input's (amp/DAC), xo is a fixed error at
# zero crossings (amp/DAC crossover)
FIT = json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'speaker_fit.json')))
CHEBYSHEV = {2: lambda u: 2 * u**2 - 1, 3: lambda u: 4 * u**3 - 3 * u, 4: lambda u: 8 * u**4 - 8 * u**2 + 1,
             5: lambda u: 16 * u**5 - 20 * u**3 + 5 * u}  # T_h(cos) is exactly harmonic h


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


def harmonic_filter(h, term):
  nodes = np.log(FIT['nodes'])
  g = np.array(FIT['filters'][str(h)][term])

  def response(f):
    lf = np.log(np.maximum(f, 1))
    taper = smoothstep(f, 0.75 * h * 140, h * 140) * (1 - smoothstep(f, 8000, 9500))  # fitted for notes over 140 Hz, harmonics up to 8 kHz
    return (np.interp(lf, nodes, g[:, 0]) + 1j * np.interp(lf, nodes, g[:, 1])) * taper
  return response


def few_notes(e, frame=2048, hop=512):
  # 1 when most of the cone's motion is in a few strong notes (alerts, tones), 0 on dense sound like music, where the
  # single-note fit overcorrects (measured on 31-note multitones) and the distortion is masked anyway
  n = len(e)
  if n < frame:
    return np.ones(n)
  starts = np.arange(0, n - frame + 1, hop)
  spec = np.abs(np.fft.rfft(np.stack([e[i:i + frame] for i in starts]) * np.hanning(frame), axis=1)) ** 2
  top = np.sort(spec, axis=1)[:, -12:].sum(1)  # ~3 notes, each spread over a few bins by the window
  w = smoothstep(top / np.maximum(spec.sum(1), 1e-12), 0.6, 0.85)
  return np.interp(np.arange(n), starts + frame // 2, w)


def cancel_distortion(x):
  e = apply_filter(x, excursion)
  a = np.maximum(envelope(e), 1e-4)
  u = np.clip(e / a, -1, 1)
  a_in = np.maximum(envelope(x), 1e-4)
  u_in = np.clip(x / a_in, -1, 1)
  cone, amp = np.zeros_like(x), np.zeros_like(x)
  for h, terms in FIT['filters'].items():
    for term in terms:
      if term == 'xo':
        amp += apply_filter(np.tanh(a_in / FIT['eps']) * CHEBYSHEV[int(h)](u_in) * (a_in > 2e-4), harmonic_filter(int(h), term))
      elif term[0] == 'i':
        amp += apply_filter(a_in ** int(term[1]) * CHEBYSHEV[int(h)](u_in) * (a_in > 2e-4), harmonic_filter(int(h), term))
      else:
        cone += apply_filter(a ** int(term[1]) * CHEBYSHEV[int(h)](u) * (a > 2e-4), harmonic_filter(int(h), term))
  return x + cone * few_notes(e) + amp * few_notes(x)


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
