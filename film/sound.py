"""A quiet bed and small mechanical sounds, all made from numpy; every sound sits on the frame it belongs to."""
import wave
import numpy as np
from scipy.signal import butter, fftconvolve, sosfilt

SR = 48000
rng = np.random.default_rng(11)
T = lambda s: np.arange(int(s * SR)) / SR


def band(x, lo, hi, n=2): return sosfilt(butter(n, [lo, hi], "band", fs=SR, output="sos"), x)
def low(x, f, n=2): return sosfilt(butter(n, f, "low", fs=SR, output="sos"), x)


def servo(g):
    t = T(0.55); f = 310 * rng.uniform(0.93, 1.07) * (1 + 0.45 * np.sin(np.pi * t / t[-1]) ** 0.8) * (1 + 0.012 * np.sin(2 * np.pi * 31 * t)); ph = 2 * np.pi * np.cumsum(f) / SR
    x = 0.5 * np.sin(ph) + 0.3 * np.sin(2 * ph + 0.4) + 0.22 * np.sin(5 * ph) + 0.12 * np.sin(9 * ph) + 0.25 * band(rng.standard_normal(len(t)), 2200, 5200)
    return 0.05 * g * band(x, 350, 6000) * np.sin(np.pi * t / t[-1]) ** 0.45


def snap(g):
    t = T(0.16); f = (1 + 0.5 * (1 - g)) * rng.uniform(0.86, 1.16); g *= rng.uniform(0.6, 1.0); x = 0.8 * np.sin(2 * np.pi * 640 * f * t) * np.exp(-t * 60) + 0.5 * np.sin(2 * np.pi * 1730 * f * t) * np.exp(-t * 95) + 0.7 * band(rng.standard_normal(len(t)), 1200, 7000) * np.exp(-t * 170) + 0.9 * g * np.sin(2 * np.pi * 120 * t) * np.exp(-t * 38)
    return 0.20 * (0.4 + 0.6 * g) * x


def tick(g): t = T(0.09); f = rng.uniform(0.9, 1.15); return 0.045 * g * (np.sin(2 * np.pi * 4200 * f * t) + 0.6 * np.sin(2 * np.pi * 6750 * f * t)) * np.exp(-t * 85)
def step(g): t = T(0.09); return 0.10 * g * (low(rng.standard_normal(len(t)), 900) * np.exp(-t * 90) * 2 + np.sin(2 * np.pi * 170 * t) * np.exp(-t * 70))
def thud(g): t = T(0.4); return 0.34 * g * (np.sin(2 * np.pi * (75 + 60 * np.exp(-t * 40)) * t) * np.exp(-t * 14) + 0.3 * low(rng.standard_normal(len(t)), 1500) * np.exp(-t * 60))


def chirp(g):
    out = np.zeros(int(0.34 * SR))
    for t0, f in ((0, 1175), (0.09, 1760)): t = T(0.22); x = (np.sin(2 * np.pi * f * t) + 0.25 * np.sin(6 * np.pi * f * t)) * np.exp(-t * 20) * np.clip(t * 400, 0, 1); i = int(t0 * SR); out[i:i + len(x)] += x
    return 0.05 * g * out


def whoosh(g): t = T(1.6); e = np.sin(np.pi * t / 1.6) ** 2; n = rng.standard_normal(len(t)); return 0.10 * g * e * (band(n, 200, 900) + 0.35 * e * band(n, 900, 3500))
def swell(g): t = T(2.4); e = (t / 2.4) ** 2 * np.clip((2.4 - t) * 6, 0, 1); return 0.09 * g * e * (np.sin(2 * np.pi * 73.4 * t) + 0.5 * np.sin(2 * np.pi * 146.8 * t) + 0.5 * band(rng.standard_normal(len(t)), 300, 2500))


KINDS = dict(servo=servo, snap=snap, tick=tick, step=step, thud=thud, chirp=chirp, whoosh=whoosh, swell=swell)


def bed(s, cuts):
    """Warm slow chords, a soft pulse which enters with the second shot."""
    n = int(s * SR); t = np.arange(n) / SR; out = np.zeros((n, 2)); chords = [(38, 50, 57, 60, 65), (34, 46, 53, 57, 62), (41, 48, 53, 57, 64), (36, 48, 55, 58, 62)]; bar = 60 / 92 * 8
    for i in range(int(s / bar) + 1):
        a, b = i * bar - 0.8, (i + 1) * bar + 0.8; k = np.clip((t - a) / 1.6, 0, 1) * np.clip((b - t) / 1.6, 0, 1); k = k * k * (3 - 2 * k); m = k > 0
        for j, p in enumerate(chords[i % 4]):
            f = 440 * 2 ** ((p - 69) / 12)
            for ch, det in ((0, 0.9985), (1, 1.0015)): ph = 2 * np.pi * f * det * t[m]; out[m, ch] += k[m] * (np.sin(ph) + 0.35 * np.sin(2 * ph + j) + 0.12 * np.sin(3 * ph)) * (0.5 if j == 0 else 0.22) * (1 + 0.25 * np.sin(2 * np.pi * 0.13 * t[m] + j * 1.7 + ch))
    beat = 60 / 92; t2 = cuts[1] if len(cuts) > 1 else 0
    for i in range(int(s / beat)):
        x = i * beat
        if x < t2 or x > s - 3.5: continue
        q = T(0.3); y = 0.55 * np.sin(2 * np.pi * (46 + 38 * np.exp(-q * 45)) * q) * np.exp(-q * 13); a = int(x * SR); y = y[: n - a]; out[a:a + len(y)] += y[:, None] * 0.9
        h = 0.05 * band(rng.standard_normal(int(0.05 * SR)), 6000, 12000) * np.exp(-T(0.05) * 90); a = int((x + beat / 2) * SR); h = h[: max(0, n - a)]; out[a:a + len(h)] += h[:, None]
    return np.stack([low(out[:, c], 1500) for c in (0, 1)], 1) * 0.055 * (np.clip(t / 1.5, 0, 1) * np.clip((s - t) / 2.0, 0, 1))[:, None]


def mix(path, seconds, events, cuts):
    n = int(seconds * SR); dry = np.zeros((n, 2)); near = {}
    for t, kind, g in sorted(events):
        if t - near.get(kind, -9) < {"tick": 0.055, "snap": 0.085}.get(kind, 0): continue
        near[kind] = t; x = KINDS[kind](g); a = int(max(t, 0) * SR); x = x[: max(0, n - a)]; pan = rng.uniform(0.35, 0.65); dry[a:a + len(x)] += x[:, None] * [np.cos(pan * np.pi / 2) * 1.4, np.sin(pan * np.pi / 2) * 1.4]
    tt = T(1.1); ir = rng.standard_normal((len(tt), 2)) * np.exp(-tt * 6.5)[:, None]; ir = np.stack([band(ir[:, c], 250, 5000) for c in (0, 1)], 1); ir /= np.sqrt((ir ** 2).sum(0))
    wet = np.stack([fftconvolve(dry[:, c], ir[:, c])[:n] for c in (0, 1)], 1); y = bed(seconds, cuts) + dry + 0.22 * wet; y = np.tanh(y * 1.7) / 1.4; y *= min(1.0, 0.7 / np.abs(y).max())
    with wave.open(str(path), "wb") as w: w.setnchannels(2); w.setsampwidth(2); w.setframerate(SR); w.writeframes((y * 32767).astype("<i2").tobytes())
