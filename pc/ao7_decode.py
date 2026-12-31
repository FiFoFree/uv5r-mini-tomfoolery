#!/usr/bin/env python3
"""AO-7 beacon decoder: Morse telemetry from an audio recording.

    py -m pip install numpy
    py ao7_decode.py recording.wav            (other formats too, if ffmpeg is installed)
    py ao7_decode.py recording.wav --csv out.csv

Record the radio in USB with the beacon as a tone between 300 and 2500 Hz. The tone may drift: it is followed.
"""
import argparse, csv, shutil, subprocess, sys, wave
import numpy as np

CODE = {"-----": "0", ".----": "1", "..---": "2", "...--": "3", "....-": "4", ".....": "5", "-....": "6",
        "--...": "7", "---..": "8", "----.": "9", "....": "H", "..": "I"}
T = lambda n: (95.8 - 1.48 * n, "C")
I = lambda n: (1970 - 20 * n, "mA")
# AMSAT's preliminary calibration
CH = [("1A", "Solar array current", lambda n: (29.5 * n, "mA")), ("1B", "+X panel current", I), ("1C", "-X panel current", I),
      ("1D", "+Y panel current", I), ("2A", "-Y panel current", I), ("2B", "RF out 70cm/2m", lambda n: (8 * (1 - .01 * n) ** 2, "W")),
      ("2C", "24-hour clock", lambda n: (15.16 * n, "min")), ("2D", "Battery charge current", lambda n: (40 * (n - 50), "mA")),
      ("3A", "Battery voltage", lambda n: (.1 * n + 6.4, "V")), ("3B", "Half-battery voltage", lambda n: (.1 * n, "V")),
      ("3C", "Charge regulator 1", lambda n: (.15 * n, "V")), ("3D", "Battery temperature", T), ("4A", "Baseplate temperature", T),
      ("4B", "PA temperature 2m/10m", T), ("4C", "+X facet temperature", T), ("4D", "+Z facet temperature", T),
      ("5A", "PA temperature 70cm/2m", T), ("5B", "PA emitter current 2m/10m", lambda n: (11.67 * n, "mA")),
      ("5C", "Module temperature 70cm/2m", T), ("5D", "Switching regulator input", lambda n: (11 + .82 * n, "mA")),
      ("6A", "RF out 2m/10m", lambda n: (n * n / 1.56, "mW")), ("6B", "RF out 435 MHz", lambda n: (.1 * n * n + 35, "mW")),
      ("6C", "RF out 2304 MHz", lambda n: (.041 * n * n, "mW")), ("6D", "Calibration (0.50 = good)", lambda n: (.01 * n, "V"))]
RATE, HOP, NFFT = 8000, 80, 1024          # 10 ms steps


def load(path):
    try:
        with wave.open(path) as w:
            r, c, b, raw = w.getframerate(), w.getnchannels(), w.getsampwidth(), w.readframes(w.getnframes())
        if b == 1:
            x = np.frombuffer(raw, np.uint8).astype(np.float32) - 128
        elif b == 2:
            x = np.frombuffer(raw, "<i2").astype(np.float32)
        elif b == 3:
            q = np.frombuffer(raw, np.uint8).reshape(-1, 3).astype(np.int32)
            x = (((q[:, 0] << 8 | q[:, 1] << 16 | q[:, 2] << 24) >> 8)).astype(np.float32)
        else:
            x = np.frombuffer(raw, "<i4").astype(np.float32)
        x = x.reshape(-1, c).mean(1)
    except (wave.Error, EOFError):
        if not shutil.which("ffmpeg"):
            sys.exit("Not a plain WAV file. Save it as a WAV (PCM), or install ffmpeg.")
        raw = subprocess.run(["ffmpeg", "-v", "error", "-i", path, "-ac", "1", "-ar", str(RATE), "-f", "f32le", "-"],
                             capture_output=True, check=True).stdout
        return np.frombuffer(raw, np.float32)
    if r != RATE:                          # low-pass, then the new rate
        f = min(1.0, RATE / r) * .46
        n = np.arange(-64, 65)
        h = 2 * f * np.sinc(2 * f * n) * np.hamming(129)
        x = np.convolve(x, h / h.sum(), "same")
        x = np.interp(np.arange(int(len(x) * RATE / r)) * r / RATE, np.arange(len(x)), x).astype(np.float32)
    return x


def spectrum(x, win):
    h = np.hanning(win)
    pad = np.concatenate([np.zeros(win // 2, np.float32), x, np.zeros(win, np.float32)])
    n = len(x) // HOP
    out = np.empty((n, NFFT // 2), np.float32)
    for a in range(0, n, 2000):
        i = np.arange(a, min(n, a + 2000))[:, None] * HOP + np.arange(win)
        out[a:a + 2000] = np.abs(np.fft.rfft(pad[i] * h, NFFT))[:, :NFFT // 2] ** 2
    return out


def follow(S, lo, hi):
    """The keyed tone's bin over time: strong at times and gone at others, which a steady whistle is not."""
    df, step, half = RATE / NFFT, 25, 100
    a, b = int(lo / df), int(hi / df)
    ts = np.arange(0, len(S), step)
    E = []
    for t in ts:
        w = S[max(0, t - half):t + half, a:b]
        top, low, floor = np.percentile(w, 85, axis=0), np.percentile(w, 20, axis=0), np.median(w) + 1e-9
        E.append(np.log(top / floor + 1) - .7 * np.log(low / floor + 1))
    E = np.array(E)
    score, back = E[0].copy(), np.zeros(E.shape, int)
    k = np.arange(-8, 9)                   # up to 60 Hz a quarter second
    for t in range(1, len(E)):
        c = np.full((len(k), len(score)), -np.inf)
        for j, d in enumerate(k):
            s = np.roll(score, d) - .06 * abs(d)
            if d > 0: s[:d] = -np.inf
            if d < 0: s[d:] = -np.inf
            c[j] = s
        m = c.argmax(0)
        back[t] = np.arange(len(score)) - k[m]
        score = c.max(0) + E[t]
    p = [int(score.argmax())]
    for t in range(len(E) - 1, 0, -1):
        p.append(int(back[t][p[-1]]))
    return np.interp(np.arange(len(S)), ts, np.array(p[::-1]) + a).round().astype(int)


def rolling(x, q, half=150, step=20):
    ts = np.arange(0, len(x), step)
    return np.interp(np.arange(len(x)), ts, [np.percentile(x[max(0, t - half):t + half], q) for t in ts])


def runs(down):
    e = np.flatnonzero(np.diff(down.astype(int))) + 1
    e = np.concatenate([[0], e, [len(down)]])
    return [[bool(down[s]), int(s), int(t - s)] for s, t in zip(e[:-1], e[1:])]


def clean(r, least):
    """Runs shorter than least go into their neighbours, the shortest first."""
    while len(r) > 2:
        i = min(range(1, len(r) - 1), key=lambda j: r[j][2])
        if r[i][2] >= least:
            break
        r[i - 1:i + 2] = [[r[i - 1][0], r[i - 1][1], r[i - 1][2] + r[i][2] + r[i + 1][2]]]
    return r


def keying(S, path, wide):
    i = np.clip(path[:, None] + np.arange(-wide, wide + 1), 0, S.shape[1] - 1)
    e = np.sqrt(S[np.arange(len(S))[:, None], i].max(1))
    hi, lo = rolling(e, 88), rolling(e, 15)
    n = (e - lo) / np.maximum(hi - lo, 1e-9)
    out, d = np.zeros(len(n), bool), False
    for t, v in enumerate(n):
        d = v > (.42 if d else .55)
        out[t] = d
    return out


def words(r, dot):
    """[(start, text)]: figures and H I, ? for what is not one."""
    out, el, w, at = [], "", "", None

    def letter():
        nonlocal el, w
        if el and len(el) > 1:
            w += CODE.get(el, "?")
        el = ""

    def end():
        nonlocal w, at
        letter()
        if w:
            out.append((at, w))
        w, at = "", None

    for d, s, n in r:
        if d:
            at = s if at is None else at
            el += "-" if n > 2 * dot else "."
        elif n > 5 * dot:
            end()
        elif n > 2 * dot:
            letter()
            if len(w) == 3 and w != "HIH":
                end()
    end()
    return out


def frames(ws, dot):
    """Each word's place from its row number, the HI HI before it and the time."""
    out, cur, pos, last, prev = [], {}, -2, 0, 0

    def close():
        nonlocal cur
        if cur:
            out.append((min(v[1] for v in cur.values()), {k: v[0] for k, v in cur.items()}))
        cur = {}

    for t, w in ws:
        if "HI" in w or w in ("H?", "?I"):
            if pos != -1:
                close()
            pos, last, prev = -1, t, 0
            continue
        if len(w) != 3 or "H" in w or "I" in w:
            continue
        step = max(1, round((t - last) / (55 * dot)))
        row = int(w[0]) if w[0] in "123456" else 0
        if not row:
            if w[0] != "?" or pos < -1 or step != 1 or pos >= 23:
                continue
            p = pos + 1
        elif pos == -2:
            if not (prev and row == prev + 1 and step == 1):
                prev, last = row, t
                continue
            p = (row - 1) * 4
        else:
            d = pos + step - (row - 1) * 4
            if not -2 <= d <= 5:
                close()
                pos, prev, last = -2, row, t
                continue
            p = (row - 1) * 4 + min(3, max(0, d))
        pos, prev, last = p, p // 4 + 1, t
        if "?" not in w[1:]:
            cur[p] = (int(w[1:]), t)
        if p == 23:
            close()
            pos, prev = -2, 0
    close()
    return out


def decode(x, lo=300, hi=2500):
    """The best of several keying speeds."""
    path = follow(spectrum(x, 800), lo, hi)
    best = None
    for win, dots in ((800, range(9, 19)), (512, range(5, 11))):
        k = keying(spectrum(x, win), path, 8)
        raw = runs(k)
        for dot in dots:
            r = clean([list(a) for a in raw], dot * .45)
            ws = words(r, dot)
            text = "".join(w for _, w in ws)
            # the figures, less what is not one; the marks' own length settles a tie
            m = np.array([n for d, _, n in r if d] or [0])
            fit = np.mean(np.minimum(abs(m - dot), abs(m - 3 * dot)) / dot)
            score = sum(c != "?" for c in text) - 1.5 * text.count("?") - 60 * fit
            if best is None or score > best[0]:
                best = (score, dot, ws, path)
    _, dot, ws, path = best
    return dot, ws, frames(ws, dot), path


def main():
    p = argparse.ArgumentParser(description="Decode AO-7's Morse telemetry from a recording")
    p.add_argument("file")
    p.add_argument("--low", type=float, default=300, help="lowest tone, Hz (300)")
    p.add_argument("--high", type=float, default=2500, help="highest tone, Hz (2500)")
    p.add_argument("--csv", help="write the frames here too")
    a = p.parse_args()
    x = load(a.file)
    if len(x) < RATE * 5:
        sys.exit("Too short: at least 5 seconds.")
    dot, ws, fr, path = decode(x, a.low, a.high)
    print(f"{len(x) / RATE:.0f} s, about {120 / dot:.0f} WPM, tone {path.min() * RATE / NFFT:.0f} to {path.max() * RATE / NFFT:.0f} Hz")
    print("\nHeard:", " ".join(w for _, w in ws) or "nothing", "\n")
    fr = [f for f in fr if len(f[1]) >= 3]
    if not fr:
        print("No telemetry frame found.")
    for t, v in fr:
        cal = v.get(23)
        state = "not received" if cal is None else f"{cal}, " + ("values good" if 49 <= cal <= 51 else "VALUES NOT TO BE TRUSTED")
        print(f"Frame at {t / 6000:.0f}:{t / 100 % 60:02.0f}, {len(v)} of 24 values. Calibration 6D: {state}")
        for i, (c, name, f) in enumerate(CH):
            if i in v:
                y, u = f(v[i])
                print(f"  {c}  {v[i]:02d}  {name:28s} {y:8.2f} {u}")
        print()
    if a.csv:
        with open(a.csv, "w", newline="") as h:
            w = csv.writer(h)
            w.writerow(["seconds"] + [c for c, _, _ in CH])
            for t, v in fr:
                w.writerow([round(t / 100, 1)] + [v.get(i, "") for i in range(24)])
        print("Written:", a.csv)


if __name__ == "__main__":
    main()
