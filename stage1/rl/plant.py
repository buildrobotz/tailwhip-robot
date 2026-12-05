"""The stage 1 robot as a 400 Hz plant: MuJoCo body, wheels, TT motor, gearbox slack, IMU. One call = one firmware tick.

This is the physics of ../sim.py's rollout() (same motor, dead zone, lag, slack, tyre contact and sensor noise), cut
loose from the PID so a learned policy can drive it, and built from any body's model.json: the snap-together body by
default (out/snap/model.json), or the core body sim.py uses. `python plant.py` checks it against sim.py's rollout().
"""
import os, sys, json
import numpy as np
import mujoco

HERE = os.path.dirname(os.path.abspath(__file__))
STAGE1 = os.path.dirname(HERE)
sys.path.insert(0, STAGE1)
import sim as S                                    # constants, the PID (Controller), nominal and random robots

TICK, SUB, V_MAX, FALL = S.TICK, S.SUB, S.V_MAX, S.FALL
SNAP = os.path.join(STAGE1, 'out', 'snap', 'model.json')
CORE = os.path.join(STAGE1, 'out', 'model.json')


def xml(M):
    c = M['body_com']; I = np.array(M['body_inertia']); Iw = np.array(M['wheel_inertia']); b = M['battery']; r = M['r_wheel']
    y0, y1 = M['wheel_in'], M['wheel_in'] + M['wheel_w']
    fi = lambda A: f'{A[0,0]:.6e} {A[1,1]:.6e} {A[2,2]:.6e} {A[0,1]:.6e} {A[0,2]:.6e} {A[1,2]:.6e}'
    skid = ''
    if 'skid' in M:
        sx, sz, sr, shw = M['skid']
        skid = (f'<geom name="skid_f" type="capsule" fromto="{sx} {-shw} {sz} {sx} {shw} {sz}" size="{sr}" friction="0.4 0.02 0.001"/>'
                f'<geom name="skid_b" type="capsule" fromto="{-sx} {-shw} {sz} {-sx} {shw} {sz}" size="{sr}" friction="0.4 0.02 0.001"/>')
    return f'''<mujoco model="stage1">
  <compiler angle="radian" autolimits="true"/>
  <option timestep="{TICK / SUB}" integrator="implicitfast" cone="elliptic"/>
  <visual><global offwidth="1280" offheight="720"/></visual>
  <default><geom contype="1" conaffinity="1" condim="3" friction="0.8 0.02 0.001" solref="0.004 1" solimp="0.9 0.95 0.001"/></default>
  <worldbody>
    <light pos="0.3 -0.5 1.2" dir="-0.3 0.5 -1.2"/>
    <geom name="floor" type="plane" size="4 4 0.01" rgba="0.9 0.9 0.87 1"/>
    <body name="chassis" pos="0 0 {r}">
      <freejoint name="root"/>
      <inertial pos="{c[0]} {c[1]} {c[2]}" mass="{M['body_mass']}" fullinertia="{fi(I)}"/>
      {skid}
      <geom name="batt" type="box" pos="{b[0]} {b[1]} {b[2]}" size="{b[3]} {b[4]} {b[5]}" friction="0.4 0.02 0.001" rgba="0.96 0.62 0.2 1"/>
      <site name="imu" pos="{M['imu'][0]} {M['imu'][1]} {M['imu'][2]}"/>
      <site name="push" pos="0 0 {b[2]}"/>
      <body name="gear">
        <joint name="motor" type="hinge" axis="0 1 0" armature="{S.ARMATURE}" damping="0.0004" frictionloss="0.002"/>
        <inertial pos="0 0 0" mass="0.001" diaginertia="1e-8 1e-8 1e-8"/>
        <body name="wheels">
          <joint name="slop" type="hinge" axis="0 1 0" range="-0.04 0.04" damping="0.0002"/>
          <inertial pos="0 0 0" mass="{M['wheel_mass']}" fullinertia="{fi(Iw)}"/>
          <geom name="tyre_l" type="cylinder" fromto="0 {y0} 0 0 {y1} 0" size="{r}" rgba="0.15 0.15 0.16 1"/>
          <geom name="tyre_r" type="cylinder" fromto="0 {-y1} 0 0 {-y0} 0" size="{r}" rgba="0.15 0.15 0.16 1"/>
        </body>
      </body>
    </body>
    <camera name="track" mode="trackcom" pos="0.25 -0.75 0.28" xyaxes="1 0.33 0 -0.08 0.25 1" fovy="34"/>
  </worldbody>
  <sensor><accelerometer name="acc" site="imu"/><gyro name="gyr" site="imu"/></sensor>
</mujoco>'''


class Plant:
    """reset(p, init_deg) then, every 2.5 ms: imu() -> (acc, gyr) as the chip would read them in the body frame,
    tick(u) -> two physics steps with motor command u (-1..1, what the firmware hands to drive()).
    p is a dict like sim.NOM / sim.randomised(); extra key 'v_full': motor volts at u = 1 (default min(6, vbat),
    the firmware with the battery divider; without one it is 6 / 7.4 x the pack voltage)."""

    def __init__(self, model_path=SNAP):
        self.M = json.load(open(model_path))
        self.m = mujoco.MjModel.from_xml_string(xml(self.M))
        m = self.m
        self.nom = dict(mass=m.body_mass.copy(), inertia=m.body_inertia.copy(), ipos=m.body_ipos.copy())
        self.b = m.body('chassis').id; self.push = m.site('push').id
        self.va = m.joint('motor').dofadr[0]; self.vs = m.joint('slop').dofadr[0]
        self.tyres = [m.geom('tyre_l').id, m.geom('tyre_r').id]; self.slop = m.joint('slop').id
        self.d = mujoco.MjData(m)

    def reset(self, p=None, init_deg=0.0, rate=0.0):
        p = dict(S.NOM, **(p or {})); self.p = p; m, n, b = self.m, self.nom, self.b
        m.body_mass[b] = n['mass'][b] * p['mass']; m.body_inertia[b] = n['inertia'][b] * p['mass']
        m.body_ipos[b] = n['ipos'][b] + np.array([p['com_dx'], 0, p['com_dz']])
        for g in self.tyres:
            m.geom_friction[g, 0] = p['mu']
        bl = np.radians(p['backlash_deg']) / 2; m.jnt_range[self.slop] = (-bl, bl)
        ft = np.radians(p['floor_tilt_deg']); m.opt.gravity[:] = 9.81 * np.array([np.sin(ft), 0, -np.cos(ft)])
        mujoco.mj_resetData(m, self.d); d = self.d
        th0 = np.radians(init_deg); d.qpos[3:7] = [np.cos(th0 / 2), 0, np.sin(th0 / 2), 0]
        d.qvel[4] = rate
        mujoco.mj_forward(m, d)
        self.rng = np.random.default_rng(p['seed'] + 1000)
        bias = np.radians(p['pitch_bias_deg']); self.cb, self.sb = np.cos(bias), np.sin(bias)
        self.v_motor = 0.0; self.t = 0.0; self.shove_until = -1.0
        self.v_full = p.get('v_full', min(V_MAX, p['vbat']))
        return th0 + bias                                   # what the filter starts from, held still

    def imu(self):
        d, p = self.d, self.p
        acc = d.sensordata[0:3] + self.rng.normal(0, 0.15, 3); gyr = d.sensordata[3:6] + self.rng.normal(0, 0.01, 3) + p['gyro_bias']
        acc = np.array([self.cb * acc[0] - self.sb * acc[2], acc[1], self.sb * acc[0] + self.cb * acc[2]])
        return acc, gyr

    def shove(self, J, dur=0.05):                           # impulse N s at battery height, + = forward
        self.shove_F = np.array([J / dur, 0, 0]); self.shove_until = self.t + dur

    def tick(self, u):
        d, p, m = self.d, self.p, self.m
        if self.t < self.shove_until - 1e-9:
            d.xfrc_applied[self.b, :3] = self.shove_F
            d.xfrc_applied[self.b, 3:] = np.cross(d.site_xpos[self.push] - d.xipos[self.b], self.shove_F)
        else:
            d.xfrc_applied[self.b] = 0
        for _ in range(SUB):
            v_cmd = (0.0 if abs(u) < p['deadzone'] else u) * self.v_full
            self.v_motor += (v_cmd - self.v_motor) * min(1.0, (TICK / SUB) / p['motor_tau'])
            d.qfrc_applied[self.va] = p['stall'] * (self.v_motor / 6.0) - p['stall'] / p['w0'] * d.qvel[self.va]
            mujoco.mj_step(m, d)
        self.t += TICK

    @property
    def pitch(self):
        R = self.d.xmat[self.b].reshape(3, 3); return float(np.arctan2(R[0, 2], R[2, 2]))
    @property
    def x(self): return float(self.d.qpos[0])
    @property
    def v(self): return float(self.d.qvel[0])
    @property
    def pitch_rate(self): return float(self.d.qvel[4])


def run_pid(plant, p, gains, T=10.0, init_deg=0.0, shoves=()):
    """sim.rollout()'s loop on this plant, IMU only: the parity check, and the PID baseline for evaluate.py."""
    th = plant.reset(p, init_deg); ctl = S.Controller(gains, ir_off=True); ctl.pitch = th
    prev = None; N = int(round(T / TICK)); p1 = p2 = du = 0.0; u = 0.0; sat = 0; fell = None; n = 0
    for k in range(N):
        t = k * TICK; meas = plant.imu()
        if prev is None: prev = meas
        un = ctl.step(*prev, t); prev = meas
        du += (un - u) ** 2; u = un
        for ts, J in shoves:
            if abs(t - ts) < TICK / 2: plant.shove(J)
        plant.tick(u); pt = plant.pitch; p1 += pt; p2 += pt * pt; sat += abs(u) >= 0.999; n += 1
        if abs(pt) > FALL: fell = t; break
    return dict(ok=fell is None, fell_at=fell, wobble_deg=float(np.degrees(np.sqrt(max(0.0, p2 / N - (p1 / N) ** 2)))),
                rms_deg=float(np.degrees(np.sqrt(p2 / N))), drift=plant.x, sat=sat / N, du=float(np.sqrt(du / N)))


if __name__ == '__main__':
    G = S.load_gains(); core = Plant(CORE); worst = 0.0
    print('parity with sim.rollout() on the core body (IMU only): wobble deg, drift m, saturation')
    for seed, deg, sh in ((0, 0.0, ()), (0, 8.0, ((3.0, 0.05), (6.0, -0.05))), (101, 5.0, ((3.0, 0.03),)), (107, -5.0, ((3.0, -0.03),))):
        p = S.NOM if seed == 0 else S.randomised(seed)
        a = S.rollout(p, G, T=8.0, init_deg=deg, shoves=sh); b = run_pid(core, p, G, T=8.0, init_deg=deg, shoves=sh)
        print(f"  seed {seed:3d}: sim.py ok {a['ok']} {a['wobble_deg']:.3f} {a['drift']:+.3f} {a['sat']:.3f} | plant ok {b['ok']} {b['wobble_deg']:.3f} {b['drift']:+.3f} {b['sat']:.3f}")
        worst = max(worst, abs(a['wobble_deg'] - b['wobble_deg']), abs(a['drift'] - b['drift']) * 10)
    print('PARITY OK' if worst < 0.05 else f'PARITY OFF by {worst:.3f}')
    snap = Plant(SNAP)
    print('snap body, default sim gains:', {k: (round(v, 3) if isinstance(v, float) else v) for k, v in run_pid(snap, S.NOM, G, T=10.0, init_deg=5.0).items()})
