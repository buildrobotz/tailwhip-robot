"""The policy against the PID, on the same simulated robots.

    python evaluate.py [--policy policies/stage1.zip] [--n 60]        -> out/eval.json and a table

The policy runs through export_policy.forward(), the float32 arithmetic the ESP32 does. Two PIDs for comparison:
'sim' (out/gains.json, tuned in sim.py) and 'robot' (the gains tuned by hand on the real robot, ROBOT_GAINS below).
Robots are env.rand_robot() draws: the same wide ranges the policy trained on.
"""
import argparse, os, json, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
from plant import Plant, SNAP, TICK, S, run_pid
from env import Stage1Env, rand_robot, DECIM
from export_policy import weights, forward

# Tuned on the robot through the web page, 2026-12-04 (kp, kd, ki, kv, kx; dz 0.005).
_g = dict(kp=1.6, kd=0.19, ki=0.21, kv=2.01, kx=0.1372)
ROBOT_GAINS = dict(w_noload=21.0, dz=0.005, imu=_g, ir=dict(_g, tc=0.0))


def run_policy(env, Ws, p, init_deg, script, T):
    o, _ = env.reset(options=dict(robot=p, init_deg=init_deg, script=script)); P = []; V = []; info = dict(fell=False)
    for k in range(int(T / (DECIM * TICK))):
        o, r, term, trunc, info = env.step(forward(Ws, o)); P.append(info['pitch']); V.append(info['v'])
        if term: break
    P = np.degrees(P); n = int(T / TICK)
    return dict(ok=not info['fell'], wobble_deg=float(P.std()), drift=float(info['x']), du=float(np.sqrt(info['du'] / n)), v=V)


def table(rows):
    f = lambda r: f"{sum(x['ok'] for x in r):3d} of {len(r)}   wobble {np.median([x['wobble_deg'] for x in r if x['ok']] or [np.nan]):5.2f} deg   " \
                  f"drift {np.median([abs(x['drift']) for x in r if x['ok']] or [np.nan]) * 100:5.0f} cm   command change {np.median([x['du'] for x in r]):.3f}"
    return {k: f(v) for k, v in rows.items()}


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--policy', default=os.path.join(HERE, 'policies', 'stage1.zip'))
    ap.add_argument('--n', type=int, default=60)
    a = ap.parse_args()
    Ws, _ = weights(a.policy); env = Stage1Env(randomize=False); env.reset(seed=0); pl = Plant(SNAP); G = S.load_gains()
    rng = np.random.default_rng(42); robots = [dict(S.NOM, seed=0)] + [rand_robot(rng) for _ in range(a.n - 1)]
    out = {}
    tests = (('standing still, 20 s', 0.0, (), 20.0),
             ('released at 5 deg, shoved twice (30 mN s), 12 s', 5.0, ((4.0, 0.03), (8.0, -0.03)), 12.0))
    for name, deg, sh, T in tests:
        rows = dict(policy=[], pid_sim=[], pid_robot=[])
        for i, p in enumerate(robots):
            sg = 1 if i % 2 == 0 else -1; shs = tuple((t, J * sg) for t, J in sh)
            rows['policy'].append({k: v for k, v in run_policy(env, Ws, p, deg * sg, dict(shoves=shs), T).items() if k != 'v'})
            rows['pid_sim'].append(run_pid(pl, p, G, T, deg * sg, shs)); rows['pid_robot'].append(run_pid(pl, p, ROBOT_GAINS, T, deg * sg, shs))
        out[name] = table(rows); print(name); [print(f'   {k:10s} {v}') for k, v in out[name].items()]
    # driving: 0.15 m/s forward from 2 s to 7 s, then stop. Policy only (sim.py's PID has no drive target).
    sp = []; ok = 0; end = []
    for p in robots:
        r = run_policy(env, Ws, p, 0.0, dict(drive=((2.0, 0.15), (7.0, 0.0))), 11.0); ok += r['ok']
        if r['ok']:
            v = np.array(r['v']); sp.append(v[450:700].mean()); end.append(abs(v[-100:].mean()))
    out['drive 0.15 m/s for 5 s, then stop'] = f"policy  {ok} of {len(robots)} stay up   speed while driving {np.median(sp):.2f} m/s (asked 0.15)   speed 3 s after stopping {np.median(end):.2f} m/s"
    print('drive 0.15 m/s for 5 s, then stop\n   ' + out['drive 0.15 m/s for 5 s, then stop'])
    json.dump(out, open(os.path.join(HERE, '..', 'out', 'rl_eval.json'), 'w'), indent=1)
