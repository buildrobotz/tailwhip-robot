"""Stage 1 balancer as a gymnasium environment: a policy takes the PID's place, 100 times a second.

The policy sees only what the firmware already has, computed by the same lines (stage1_web.ino, "policy" section):
  th      pitch from the complementary filter, minus trim (rad)
  rate    pitch rate from the gyro (rad/s)
  pv      wheel speed from the motor model: the applied command x 21 rad/s x wheel radius, lagged 80 ms (m/s)
  px      position: the integral of pv minus the drive target, clipped to +-0.5 m. Without it nothing stops a slow runaway
  vref    the drive target after its ramp (m/s)
  u       the command applied over the last step
Three steps stacked, newest first: 3 x 6 = 18 inputs. One output: the motor command, -1..1, straight to drive()
(no dead-zone step added: the policy learns the dead zone).

No wheel sensor (milestone A). Physics, motor, gearbox slack and IMU noise: plant.py, which is sim.py's rollout().
Every episode is a different robot (rand_robot). Until the robot has been measured the ranges are wide on purpose;
fit.py narrows them from logs (out/fit.json).
"""
import os, json
import numpy as np
import gymnasium as gym
from gymnasium import spaces
from plant import Plant, TICK, FALL, SNAP, STAGE1, S

DECIM = 4                                   # policy every 4 ticks: 100 Hz
FRAME, STACK = 6, 3
FILTER_TAU, ACC_GATE, V_EST_TAU = 0.5, 0.25, 0.08
W_MODEL, R_WHEEL = 21.0, 0.0325             # the policy's motor model is fixed: it does not follow the page's "wnl"
DRIVE_ACC, DRIVE_MAX = 0.30, 0.40
W_SMOOTH = 3.0                              # reward lost per (change in command)^2: bang-bang survives in sim and hammers the gearbox
SCALE = np.array([1.0, 1 / 5.0, 1 / 0.5, 1 / 0.25, 1 / 0.3, 1.0], np.float32)
FIT = os.path.join(STAGE1, 'out', 'fit.json')

# [lo, hi] per episode. Mass and centre of mass span the snap body as designed (208 g) up to the core body (306 g):
# the robot as built has not been weighed. v_full: volts at u = 1; 6 with the battery divider, 6 / 7.4 x pack without.
RANGES = dict(mass=(0.75, 1.50), com_dz=(-0.020, 0.020), com_dx=(-0.005, 0.005), mu=(0.4, 1.0), stall=(0.045, 0.140),
              w0=(15.0, 30.0), deadzone=(0.0, 0.14), backlash_deg=(2.0, 9.0), motor_tau=(0.008, 0.030),
              v_full=(5.3, 6.9), pitch_bias_deg=(-2.0, 2.0), gyro_bias=(-0.01, 0.01), floor_tilt_deg=(-1.5, 1.5))


def ranges():
    r = dict(RANGES)
    if os.path.exists(FIT):
        r.update({k: tuple(v) for k, v in json.load(open(FIT)).get('ranges', {}).items() if k in r})
    return r


def rand_robot(rng, R=None):
    R = R or ranges()
    p = {k: float(rng.uniform(*v)) for k, v in R.items()}
    p['seed'] = int(rng.integers(1 << 30)); p['vbat'] = 7.6
    return dict(S.NOM, **p)


class Firmware:
    """The firmware's filter and the policy's inputs, tick by tick. Mirrors stage1_web.ino line for line."""
    def reset(self, pitch0):
        self.pitch = pitch0; self.rate = 0.0; self.pv = 0.0; self.px = 0.0; self.vref = 0.0; self.vtarget = 0.0
        self.frames = None
    def tick(self, acc, gyr, u_applied):
        an = np.sqrt(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]) / 9.81
        self.rate = gyr[1]; self.pitch += self.rate * TICK
        if abs(an - 1.0) < ACC_GATE:
            self.pitch += (np.arctan2(-acc[0], acc[2]) - self.pitch) * TICK / FILTER_TAU
        self.vref += float(np.clip(self.vtarget - self.vref, -DRIVE_ACC * TICK, DRIVE_ACC * TICK))
        self.pv += (u_applied * W_MODEL * R_WHEEL - self.pv) * TICK / V_EST_TAU
        self.px = float(np.clip(self.px + (self.pv - self.vref) * TICK, -0.5, 0.5))
    def observe(self, u_applied):
        f = np.array([self.pitch, self.rate, self.pv, self.px, self.vref, u_applied], np.float32) * SCALE
        self.frames = [f] * STACK if self.frames is None else [f] + self.frames[:-1]
        return np.concatenate(self.frames)


class Stage1Env(gym.Env):
    metadata = {'render_modes': []}

    def __init__(self, randomize=True, seed=None, horizon=1000, model_path=SNAP, drive=True, shoves=True):
        self.plant = Plant(model_path); self.fw = Firmware(); self.randomize = randomize; self.horizon = horizon
        self.drive = drive; self.shoves = shoves; self.R = ranges()
        self.action_space = spaces.Box(-1, 1, (1,), np.float32)
        self.observation_space = spaces.Box(-10, 10, (FRAME * STACK,), np.float32)
        self._seed = seed

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed if seed is not None else self._seed); self._seed = None
        rng = self.np_random; o = options or {}
        p = o.get('robot') or (rand_robot(rng, self.R) if self.randomize else dict(S.NOM, seed=0))
        lean = o.get('init_deg', float(rng.uniform(-7, 7)) if self.randomize else 0.0)
        th = self.plant.reset(p, lean, rate=float(rng.uniform(-0.3, 0.3)) if self.randomize else 0.0)
        self.fw.reset(th); self.prev_meas = self.plant.imu(); self.u = 0.0; self.k = 0; self.x_ref = 0.0
        self.driving = self.drive and self.randomize and rng.random() < 0.45
        self.next_cmd = 0.0; self.next_shove = float(rng.uniform(1.0, 3.0)) if (self.shoves and self.randomize) else 1e9
        self.script = o.get('script')                       # evaluate.py: {'shoves': ((t, J), ...), 'drive': ((t, v), ...)}
        self.stats = dict(up_time=0.0, du=0.0, x_err=0.0)
        return self.fw.observe(0.0), {}

    def step(self, action):
        a = float(np.clip(np.asarray(action, float).ravel()[0], -1, 1)); rng = self.np_random
        da = a - self.u; self.u = a; pl, fw = self.plant, self.fw
        t = self.k * DECIM * TICK
        if self.script:
            for ts, J in self.script.get('shoves', ()):
                if abs(t - ts) < DECIM * TICK / 2: pl.shove(J)
            for ts, v in self.script.get('drive', ()):
                if abs(t - ts) < DECIM * TICK / 2: fw.vtarget = v
        else:
            if t >= self.next_shove:
                pl.shove(float(rng.uniform(0.01, 0.05) * rng.choice([-1, 1]))); self.next_shove = t + float(rng.uniform(2.0, 4.5))
            if self.driving and t >= self.next_cmd:
                fw.vtarget = 0.0 if rng.random() < 0.3 else float(rng.uniform(0.05, 0.25) * rng.choice([-1, 1]))
                self.next_cmd = t + float(rng.uniform(1.5, 4.0))
        for _ in range(DECIM):
            pl.tick(a)
            meas = pl.imu(); fw.tick(*self.prev_meas, a); self.prev_meas = meas       # one tick of sensor delay, as sim.py
            self.x_ref += fw.vref * TICK
        self.k += 1
        pitch = pl.pitch; x_err = pl.x - self.x_ref
        up = np.exp(-(pitch / 0.12) ** 2)
        r = (0.6 * up + 0.4 * up * np.exp(-((pl.v - fw.vref) / 0.10) ** 2)
             - 0.3 * min(abs(x_err), 1.0) - 0.02 * a * a - W_SMOOTH * da * da - 0.01 * pl.pitch_rate ** 2)
        fell = abs(pitch) > FALL
        if fell:
            r -= 10.0
        s = self.stats; s['up_time'] += DECIM * TICK * float(abs(pitch) < np.radians(10)); s['du'] += da * da; s['x_err'] = float(x_err)
        info = dict(pitch=pitch, fell=fell, x=pl.x, v=pl.v, vref=fw.vref, **s)
        return fw.observe(a), float(r), bool(fell), bool(self.k >= self.horizon), info
