"""Narrow the simulator to the real robot, from logs of it balancing on the PID.

    python fit.py log1.csv [log2.csv ...]        -> ../out/fit.json (env.py then trains inside these ranges)

Each log is the web page's "Download last 20 s (CSV)" (or http://tailwhip.local/log.csv) taken while the robot stands
on the PID, left alone. Its first line carries the gains it ran with. The script measures three things in the log:
how much the pitch wobbles, how hard the motor command works, and how fast the back-and-forth is. It then runs the
same PID, same gains, on a few thousand random simulated robots and keeps the 5 % whose three numbers come closest.
The spread of those robots becomes the training range for each motor and body parameter.

This narrows ranges; it does not identify the robot. Three numbers cannot pin down seven parameters, so a parameter
the logs say nothing about keeps most of its range. More logs (different gains, a push) narrow more.
"""
import sys, os, json, re
import numpy as np
from multiprocessing import Pool
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
from plant import Plant, SNAP, TICK, FALL, S
from env import RANGES, FIT

KEYS = ('mass', 'com_dz', 'stall', 'w0', 'deadzone', 'backlash_deg', 'motor_tau', 'v_full')      # what a standing log can speak to


def stats(t, pitch_deg, u):
    """wobble (deg rms about the mean), command rms, dominant period of the pitch (s)."""
    p = np.asarray(pitch_deg) - np.mean(pitch_deg); dt = float(np.median(np.diff(t)))
    F = np.abs(np.fft.rfft(p * np.hanning(len(p)))); f = np.fft.rfftfreq(len(p), dt); k = 1 + int(np.argmax(F[1:]))
    return np.array([p.std(), np.std(u), 1.0 / f[k]])


def read_log(path):
    head = open(path).readline()
    g = {k: float(v) for k, v in re.findall(r'(kp|kd|ki|kv|kx|dz|trim|wnl) (-?[\d.]+)', head)}
    d = np.genfromtxt(path, delimiter=',', skip_header=2)
    t, pitch, u = d[:, 0] / 1000.0, d[:, 1] - g.get('trim', 0.0), d[:, 3]
    on = np.abs(u) > 1e-4; standing = (np.abs(pitch) < 15) & (np.convolve(on, np.ones(25), 'same') > 0)      # armed stretches only
    if standing.sum() < 250:
        raise SystemExit(f'{path}: less than 5 s of balancing in it (pitch now {pitch[-1]:.0f} deg). Take the log while it stands.')
    i = np.flatnonzero(standing); i = np.arange(i[0], i[-1] + 1)
    gains = dict(w_noload=g.get('wnl', 21.0), dz=g.get('dz', 0.1), imu={k: g[k] for k in ('kp', 'kd', 'ki', 'kv', 'kx')})
    gains['ir'] = dict(gains['imu'], tc=0.0)
    return dict(path=path, gains=gains, T=float(t[i[-1]] - t[i[0]]), stats=stats(t[i], pitch[i], u[i]))


def simulate(a):
    """The PID with the log's gains on robot p, sampled at 50 Hz like the log. None if it falls."""
    p, gains, T = a; pl = Plant(SNAP); th = pl.reset(p, 0.0); ctl = S.Controller(gains, ir_off=True); ctl.pitch = th
    prev = None; P = []; U = []
    for k in range(int((T + 3.0) / TICK)):
        meas = pl.imu(); prev = prev or meas; u = ctl.step(*prev, k * TICK); prev = meas; pl.tick(u)
        if abs(pl.pitch) > FALL: return None
        if k % 8 == 0 and k * TICK >= 3.0: P.append(np.degrees(ctl.pitch)); U.append(u)          # the filter's pitch, as logged
    return stats(np.arange(len(P)) * 8 * TICK, P, U)


def fit(logs, n=3000, keep=0.05, seed=0, write=True):
    rng = np.random.default_rng(seed)
    robots = [dict(S.NOM, seed=int(rng.integers(1 << 30)), vbat=7.6, **{k: float(rng.uniform(*v)) for k, v in RANGES.items()}) for _ in range(n)]
    err = np.zeros(n); alive = np.ones(n, bool)
    with Pool() as pool:
        for L in logs:
            res = pool.map(simulate, [(p, L['gains'], min(L['T'], 15.0)) for p in robots], chunksize=20)
            for i, r in enumerate(res):
                if r is None: alive[i] = False
                else: err[i] += float(np.sum(np.log(np.maximum(r, 1e-3) / np.maximum(L['stats'], 1e-3)) ** 2))
    idx = np.flatnonzero(alive); best = idx[np.argsort(err[idx])][:max(20, int(keep * n))]
    out = dict(logs=[dict(path=os.path.basename(L['path']), wobble_deg=L['stats'][0], u_rms=L['stats'][1], period_s=L['stats'][2]) for L in logs],
               stayed_up=int(alive.sum()), of=n, kept=len(best), ranges={})
    print(f'{alive.sum()} of {n} simulated robots stay up with these gains; keeping the closest {len(best)}')
    for k in KEYS:
        v = np.array([robots[i][k] for i in best]); lo, hi = np.percentile(v, [5, 95]); a, b = RANGES[k]
        pad = 0.10 * (b - a); lo, hi = max(a, lo - pad), min(b, hi + pad)
        out['ranges'][k] = [float(lo), float(hi)]
        print(f'  {k:13s} {a:7.3f} .. {b:7.3f}   ->   {lo:7.3f} .. {hi:7.3f}   ({(hi - lo) / (b - a) * 100:3.0f} % of the range left)')
    if write:
        json.dump(out, open(FIT, 'w'), indent=1); print('wrote', FIT)
    return out, robots, best


if __name__ == '__main__':
    if len(sys.argv) < 2:
        raise SystemExit(__doc__)
    logs = [read_log(p) for p in sys.argv[1:]]
    for L in logs:
        print(f"{L['path']}: {L['T']:.0f} s standing, wobble {L['stats'][0]:.2f} deg rms, command {L['stats'][1]:.3f} rms, period {L['stats'][2]:.2f} s")
    fit(logs)
