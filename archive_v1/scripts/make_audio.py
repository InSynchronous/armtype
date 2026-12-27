#!/usr/bin/env python3
"""Procedural sound bed for the AHSAN.FOO robot-sort render.

Everything is synthesized from the trajectory: two quiet servo voices follow
joint speed, gripper clicks mark grasps/releases, a low room/pad bed keeps the
mix from sounding like a test tone, and a short D-major chime lands once
AHSAN.FOO is on the table. No samples, no stock music.
"""
import json, math, os, sys, wave
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SR = 48000
DUR = 14.0
rng = np.random.default_rng(20261226)


def smoothstep(a, b, x):
    t = np.clip((x - a) / (b - a), 0.0, 1.0)
    return t * t * (3 - 2 * t)


def pan_gains(pan):
    # equal-power pan, pan in [-1, 1]
    ang = (pan + 1) * math.pi / 4
    return math.cos(ang), math.sin(ang)


def add_stereo(mix, sig, t0, pan=0.0, gain=1.0):
    i0 = int(round(t0 * SR))
    if i0 >= mix.shape[1] or i0 + len(sig) <= 0:
        return
    s0 = max(0, -i0)
    i0 = max(0, i0)
    n = min(len(sig) - s0, mix.shape[1] - i0)
    if n <= 0:
        return
    gl, gr = pan_gains(pan)
    mix[0, i0:i0 + n] += sig[s0:s0 + n] * gl * gain
    mix[1, i0:i0 + n] += sig[s0:s0 + n] * gr * gain


def fft_convolve_same(x, h):
    n = len(x) + len(h) - 1
    nfft = 1 << int(math.ceil(math.log2(n)))
    y = np.fft.irfft(np.fft.rfft(x, nfft) * np.fft.rfft(h, nfft), nfft)[:n]
    start = (len(h) - 1) // 2
    return y[start:start + len(x)]


def env_ar(n, attack, decay, sr=SR):
    t = np.arange(n) / sr
    a = np.minimum(1.0, t / max(attack, 1e-4))
    d = np.exp(-np.maximum(0.0, t - attack) / decay)
    return a * d


def make_click(kind='grip', amp=1.0):
    """Short tactile tick: filtered noise burst + damped resonant ping."""
    dur = 0.10
    n = int(dur * SR)
    t = np.arange(n) / SR
    noise = rng.standard_normal(n)
    # cheap high-pass: first difference
    hp = np.diff(noise, prepend=noise[0])
    if kind == 'grip':
        env = env_ar(n, 0.0015, 0.010) * 0.55 + env_ar(n, 0.001, 0.035) * 0.12
        f1, f2 = 1900.0, 3150.0
        body = 0.35 * np.sin(2 * math.pi * 520 * t) * env_ar(n, 0.002, 0.018)
    elif kind == 'release':
        env = env_ar(n, 0.002, 0.014) * 0.5 + env_ar(n, 0.002, 0.05) * 0.15
        f1, f2 = 1500.0, 2600.0
        body = 0.55 * np.sin(2 * math.pi * 235 * t) * env_ar(n, 0.003, 0.030) + 0.25 * np.sin(2 * math.pi * 390 * t) * env_ar(n, 0.003, 0.022)
    else:  # place: table tok
        env = env_ar(n, 0.002, 0.018) * 0.55 + env_ar(n, 0.002, 0.06) * 0.10
        f1, f2 = 1250.0, 2200.0
        body = 0.75 * np.sin(2 * math.pi * 190 * t) * env_ar(n, 0.004, 0.042) + 0.32 * np.sin(2 * math.pi * 310 * t) * env_ar(n, 0.003, 0.030)
    ping = (0.5 * np.sin(2 * math.pi * f1 * t) + 0.3 * np.sin(2 * math.pi * f2 * t) + 0.2 * np.sin(2 * math.pi * f2 * 1.47 * t)) * env
    sig = 0.55 * hp * env + ping * 0.45 + body
    sig *= np.minimum(1.0, (n - np.arange(n)) / (0.015 * SR))  # tail fade
    return sig * amp


def bell(freq, dur=2.6, amp=1.0, bright=1.0):
    n = int(dur * SR)
    t = np.arange(n) / SR
    # simple FM/additive mallet-ish bell
    env = env_ar(n, 0.004, dur * 0.23) * (1 - smoothstep(dur - 0.25, dur, t))
    partials = [(1.0, 1.0), (2.0, 0.34 * bright), (3.01, 0.16 * bright), (4.18, 0.08 * bright), (5.43, 0.035 * bright)]
    sig = np.zeros(n)
    for mult, a in partials:
        detune = 1.0 + 0.0007 * (mult - 1)
        sig += a * np.sin(2 * math.pi * freq * mult * detune * t + 0.2 * np.sin(2 * math.pi * 5.2 * t))
    # soft mallet transient
    sig += 0.18 * np.sin(2 * math.pi * freq * 3.5 * t) * np.exp(-t / 0.02)
    return sig * env * amp * 0.62


def trajectory_events(traj):
    events = []
    cycles = traj.get('cycles', {})
    for side, lst in cycles.items():
        for c in lst:
            starts = c.get('phaseStarts', {})
            end = c.get('end', max(starts.values()) if starts else 0)
            keys = sorted(starts.items(), key=lambda kv: kv[1])
            for i, (name, st) in enumerate(keys):
                en = keys[i + 1][1] if i + 1 < len(keys) else end
                events.append({'side': side, 'id': c.get('id'), 'phase': name, 'start': st, 'end': en})
    return events


def build_servo(mix, traj, side, pan, gain):
    frames = traj['frames']
    N = mix.shape[1]
    fps = traj['fps']
    q = np.array([f['arms'][side]['q'] for f in frames], dtype=float)
    # pad trajectory to fill duration
    total_frames = int(round(DUR * fps))
    if len(q) < total_frames:
        q = np.vstack([q, np.repeat(q[-1:], total_frames - len(q), axis=0)])
    dq = np.diff(q, axis=0, prepend=q[:1]) * fps
    weights = np.array([1.0, 1.0, 0.85, 0.7, 0.55])
    speed = np.sqrt(np.sum((dq * weights) ** 2, axis=1))
    # interpolate to audio rate
    tf = np.arange(len(speed)) / fps
    ta = np.arange(N) / SR
    sp = np.interp(ta, tf, speed)
    # smooth with hann window (~90 ms)
    win = np.hanning(int(0.11 * SR)); win /= win.sum()
    sp_s = fft_convolve_same(sp, win)
    p95 = np.percentile(sp_s[sp_s > 0.02], 92) if np.any(sp_s > 0.02) else 1.0
    e = np.clip(sp_s / max(p95, 1e-3), 0.0, 1.35)
    # soft gate, leaving a tiny idle hum while energised
    gate = smoothstep(0.035, 0.22, e)
    amp = gate * (0.25 + 0.75 * np.clip(e, 0, 1.2) ** 0.8)
    # servo pitch follows speed
    f0 = 152.0 + 88.0 * np.clip(e, 0, 1.2) + 8.0 * np.sin(2 * math.pi * 0.23 * ta + (0.7 if side == 'R' else 0.0))
    # small pitch jitter (motor cogging)
    f0 = f0 * (1.0 + 0.012 * np.sin(2 * math.pi * 11.0 * ta + (1.3 if side == 'R' else 0.0)))
    phase = 2 * math.pi * np.cumsum(f0) / SR
    # PWM-ish saw: weighted harmonics, higher harmonics rolled off
    tone = np.zeros(N)
    for k, a in [(1, 1.0), (2, 0.48), (3, 0.28), (4, 0.17), (5, 0.11), (6, 0.075), (7, 0.05)]:
        tone += a * np.sin(k * phase + 0.13 * k) / (1.0 + 0.06 * (k - 1))
    # gear whine follows pitch, quieter
    whine = 0.10 * np.sin(5.02 * phase + 0.5) + 0.06 * np.sin(8.05 * phase) + 0.025 * np.sin(13.1 * phase + 0.9)
    # airy friction noise, amplitude-modulated at pitch
    noise = rng.standard_normal(N)
    # gently high-pass and low-pass via differences/moving average
    noise = np.diff(noise, prepend=noise[0])
    k = int(0.003 * SR); kern = np.ones(k) / k
    noise = fft_convolve_same(noise, kern)
    friction = 0.5 * noise * (0.55 + 0.45 * np.sin(phase * 0.5) ** 2)
    # normalise tone level a bit
    sig = (tone * 0.24 + whine * 0.20 + friction * 0.30) * amp
    # fade in/out
    sig *= smoothstep(0.0, 0.25, ta) * (1 - smoothstep(DUR - 0.9, DUR, ta))
    # subtle stereo width: same mono signal panned, with tiny delay on slave channel
    gl, gr = pan_gains(pan)
    mix[0] += sig * gl * gain
    mix[1] += sig * gr * gain
    return sp_s


def main():
    traj_path = sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, 'src', 'trajectory.json')
    global DUR
    traj = json.load(open(traj_path))
    DUR = float(traj.get('duration', DUR))
    N = int(round(DUR * SR))
    ta = np.arange(N) / SR
    mix = np.zeros((2, N))

    # ---------- ambient bed ----------
    # warm D-major-ish chord, slow detuned filtered additive pad
    chord = [(73.42, 0.55), (110.0, 0.48), (146.83, 0.26), (185.0, 0.24), (220.0, 0.22), (293.66, 0.16), (329.63, 0.10)]
    pad = np.zeros(N)
    for f, a in chord:
        for det, ph in [(-0.0018, 0.2), (0.0, 1.1), (0.0021, 2.4)]:
            lfo = 0.72 + 0.28 * np.sin(2 * math.pi * (0.055 + 0.019 * (f % 7)) * ta + ph * 1.7)
            # soften harmonics: mostly sine, a little 2nd/3rd
            s = np.sin(2 * math.pi * f * (1 + det) * ta + ph) + 0.16 * np.sin(2 * math.pi * 2 * f * (1 + det) * ta + ph * 2)
            pad += a * lfo * s
    pad *= 0.035
    padL = pad.copy()
    padR = np.roll(pad, int(0.011 * SR)) * 0.97
    # slow filter-ish amplitude swell on pad
    swell = smoothstep(0.0, 1.8, ta) * (1 - smoothstep(DUR - 1.7, DUR - 0.1, ta))
    swell *= 0.82 + 0.18 * np.sin(2 * math.pi * 0.07 * ta + 0.4)
    mix[0] += padL * swell
    mix[1] += padR * swell

    # room tone: low-passed noise + faint 60 Hz-ish hum
    room = rng.standard_normal(N)
    # two cascaded moving averages -> dark noise
    for kwin in (int(0.012 * SR), int(0.006 * SR)):
        kern = np.ones(kwin) / kwin
        room = fft_convolve_same(room, kern)
    room /= max(1e-9, np.std(room))
    roomL = room * 0.014
    roomR = np.roll(room, 311) * 0.013
    hum = 0.006 * np.sin(2 * math.pi * 60.0 * ta) + 0.0025 * np.sin(2 * math.pi * 120.0 * ta + 0.4)
    swell_room = smoothstep(0.0, 0.9, ta) * (1 - smoothstep(DUR - 1.2, DUR, ta))
    mix[0] += (roomL + hum) * swell_room
    mix[1] += (roomR + hum * 0.9) * swell_room

    # ---------- servo voices ----------
    build_servo(mix, traj, 'L', pan=-0.34, gain=0.24)
    build_servo(mix, traj, 'R', pan=0.34, gain=0.24)

    # ---------- mechanical events ----------
    events = trajectory_events(traj)
    layout = json.load(open(os.path.join(ROOT, 'out', 'letter_layout.json')))
    release_times = []
    for ev in events:
        t = ev['start']
        side = ev['side']; ph = ev['phase']; lid = ev['id']
        x_guess = 0.0
        if lid in layout:
            x_guess = layout[lid]['place']['x'] if ph in ('lower', 'open', 'retract', 'settle') else layout[lid]['pick']['x']
        pan = max(-0.65, min(0.65, x_guess * 0.6))
        if ph == 'close':
            # close begins with a soft grip tick and ends gripping; click at end
            add_stereo(mix, make_click('grip', amp=0.55), ev['end'] - 0.01, pan=pan, gain=0.46)
        elif ph == 'open':
            # letter touches down; release click at start of open, tiny spring on end
            add_stereo(mix, make_click('place', amp=0.75), ev['start'] + 0.005, pan=pan, gain=0.55)
            release_times.append((ev['start'], ev['id'], pan))
        elif ph == 'retract':
            add_stereo(mix, make_click('grip', amp=0.32), ev['start'] + 0.01, pan=pan, gain=0.38)
        elif ph == 'lift':
            # subtle servo gear engagement tick
            add_stereo(mix, make_click('grip', amp=0.22), ev['start'], pan=pan, gain=0.30)

    # small endpoint ticks when arms start/stop moving (derive from q speed)
    cycles = traj.get('cycles', {})
    for side, lst in cycles.items():
        for c in lst:
            pan = -0.34 if side == 'L' else 0.34
            add_stereo(mix, make_click('grip', amp=0.18), c['start'], pan=pan, gain=0.26)

    # ---------- completion chime ----------
    if release_times:
        t_last = max(t for t, _, _ in release_times)
        t_chime = min(DUR - 2.25, t_last + 0.14)
        notes = [(587.33, 0.0, -0.25, 0.65), (880.0, 0.13, 0.25, 0.56), (1174.66, 0.27, 0.05, 0.44), (1479.98, 0.42, -0.18, 0.27)]
        for f, dt, p, a in notes:
            add_stereo(mix, bell(f, dur=2.8, amp=a, bright=0.85), t_chime + dt, pan=p, gain=0.27)
        # soft low warm swell under the chime
        n2 = int(1.9 * SR); t2 = np.arange(n2) / SR
        swell2 = smoothstep(0.0, 0.45, t2) * np.exp(-np.maximum(0, t2 - 0.5) / 0.75)
        low = (np.sin(2 * math.pi * 146.83 * t2) + 0.5 * np.sin(2 * math.pi * 220.0 * t2 + 0.3) + 0.25 * np.sin(2 * math.pi * 293.66 * t2 + 0.8)) * swell2
        add_stereo(mix, low, t_chime - 0.03, pan=0.0, gain=0.040)

    # ---------- master ----------
    # gentle fade in/out
    master = smoothstep(0.0, 0.35, ta) * (1 - smoothstep(DUR - 0.85, DUR - 0.03, ta))
    mix *= master
    # soft clip safety, then peak normalize to -3 dBFS before ffmpeg loudnorm stage
    peak = float(np.max(np.abs(mix)))
    target_peak = 10 ** (-3.0 / 20)
    mix *= target_peak / max(peak, 1e-9)
    # write WAV
    out_dir = os.path.join(ROOT, 'out')
    os.makedirs(out_dir, exist_ok=True)
    wav_path = os.path.join(out_dir, 'audio.wav')
    pcm = np.int16(np.clip(mix.T, -1.0, 1.0) * 32767.0)
    with wave.open(wav_path, 'wb') as w:
        w.setnchannels(2); w.setsampwidth(2); w.setframerate(SR); w.writeframes(pcm.tobytes())
    rms = float(np.sqrt(np.mean(mix ** 2)))
    print(f'wrote {wav_path}  duration={N / SR:.2f}s  peak={20 * math.log10(max(peak, 1e-9)):.2f} dBFS (pre-norm)  rms={20 * math.log10(rms):.2f} dBFS')
    print('release times:', [(round(t, 2), i) for t, i, _ in release_times])


if __name__ == '__main__':
    main()
