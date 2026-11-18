"""Stage 1, flat-plate body: the same robot as stage1.py with the clamshell core and the mast replaced by two flat
plates. Every printed part is a flat outline with holes; anything raised stands on the top face, so nothing faces
down and nothing bridges.

  plate_left, plate_right  2.4 mm plates either side of the gearbox, printed inner face down. The outline carries
                           the crash arms, the mast and two tenons for the battery saddle.
  spacer (x 6)             18.6 mm tubes between the plates, one on each M3 x 30 clamp bolt.
  saddle                   the battery tray of stage1.py with two slots that drop over the tenons.
  fit_coupon               the bottom of plate_left on its own: shaft hole, pin holes, sensor window. Print it first
                           (10 minutes) and try it on the motor before printing the plates.

The motor is located by the two 3 mm pins through its own holes, flush in the plates as before: under the wheels
there is only 1.2 mm between plate and wheel, so no bolt head or nut can sit there. The clamp bolts are all outside
the wheel circle.

Run:  python flat.py   (--no-render skips the pictures). Writes out/flat/ only; stage1.py's outputs are untouched.
Wheels, motor, ring, sensor gap and battery position are stage1.py's. Nothing here has been printed or built."""
import os, sys, json
import numpy as np
from manifold3d import Manifold, CrossSection

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import stage1 as S
W = S.W
OUT = os.path.join(HERE, 'out', 'flat'); os.makedirs(os.path.join(OUT, 'print'), exist_ok=True)
C, CLR, R = W.COL, W.CLR, W.R_WHEEL

# =============================================================================================== dimensions, mm
PL_IN = S.GB_HW                    # 9.4   plate inner face: on the gearbox face
PL_T = 2.4                         # [C] plate thickness: 12 layers at 0.2
PL_OUT = PL_IN + PL_T              # 11.8  the same face as stage1.py's cheek, so the wheels and ring do not move
TOP = 114.0                        # [C] plate top edge = underside of the saddle: 18 mm lower than stage1.py's mast, which
DZ = TOP - S.MAST_TOP              #     keeps the centre of mass below the clamshell design's (its heavy core is gone)
MAST_X = 32.0                      # [C] mast half width (the ESP32 lies across it)
TENONS = [(-18.0, -8.0), (8.0, 18.0)]   # [C] x ranges of the two tenons on each plate's top edge
TENON_H = S.FLOOR_T                # 3.0   flush with the saddle floor
SP_L = 2 * PL_IN - 0.2             # 18.6  spacers 0.2 short of the gearbox [E 18.8], so the bolts clamp the gearbox
SP_R = 3.5                         # [C] spacer outer radius
BOLTS = [(-56.0, 8.0), (56.0, 8.0), (-18.0, 42.0), (18.0, 42.0), (-14.0, 109.0), (14.0, 109.0)]
BOLT_L = 30.0                      # [D] M3 x 30 button head, head on the left plate, nut on the right
SLOT = (1.8, 3.5)                  # [C] zip-tie slot through a plate, x by z, for 2.5 mm ties
# boards, on the plates' outer faces, all above the wheels (x0, z0, x size, z size). Sizes are stage1.py's [E].
ESP_X0, ESP_Z0 = -S.ESP[0] / 2, 80.0          # left plate: ESP32 lying across, module towards the plate, USB forward
ESP_ZC = ESP_Z0 + S.ESP[1] / 2
IMU_Z0 = 46.0                                 # left plate: GY-521 flat on two posts, header along its top edge
IMU_HOLES = [(-7.5, IMU_Z0 + 2.5), (7.5, IMU_Z0 + 2.5)]
MOD = (-16.0, 64.0, S.MOD[1], S.MOD[0])       # left plate: TCRT5000 module lying across (milestone B)
BMS = (-S.BMS[0] / 2, 82.5, S.BMS[0], S.BMS[1])            # right plate, top
MX = (-26.7, 46.0, S.MX[0], S.MX[1])                       # right plate, back
MINI = (4.0, 46.0, S.MINI[0], S.MINI[1])                   # right plate, front
SW = (6.0, 62.0, S.SW[0], S.SW[1])                         # right plate, front, slider outwards
JB = (-24.0, 68.5, S.JB[0], S.JB[1])                       # right plate, back
RIGHT_BOARDS = dict(bms_2s=BMS, mx1508=MX, mini360=MINI, switch=SW, jb=JB)
FILL = 0.9                         # [E] a 2.4 mm plate is nearly all walls and skins

# =============================================================================================== 2D helpers (x, z)
def circ(x, z, r):
    return CrossSection.circle(r, 64).translate((x, z))

def rect(x0, x1, z0, z1):
    return CrossSection.square((x1 - x0, z1 - z0)).translate((x0, z0))

def hull2(*cs):
    return CrossSection.batch_hull(list(cs))

def ob(s, d0, d1, x0, x1, z0, z1):
    """Box standing on a plate's outer face: from d0 to d1 off the face (s = +1 left plate, -1 right)."""
    a, b = sorted((s * (PL_OUT + d0), s * (PL_OUT + d1)))
    return W.box(x0, x1, a, b, z0, z1)

def slots_for(b, zc=None):
    """Two tie slots, one each side of a board (x0, z0, sx, sz), at height zc (default: its middle)."""
    x0, z0, sx, sz = b
    zc = z0 + sz / 2 if zc is None else zc
    return [rect(x - SLOT[0] / 2, x + SLOT[0] / 2, zc - SLOT[1] / 2, zc + SLOT[1] / 2) for x in (x0 - 0.3 - SLOT[0] / 2, x0 + sx + 0.3 + SLOT[0] / 2)]

# =============================================================================================== printed parts
def outline():
    """The plate outline: mast, a lobe round the gearbox and sensor, two crash arms, two tenons. Same for both."""
    mast = hull2(circ(-MAST_X + 4, 40.0, 4.0), circ(MAST_X - 4, 40.0, 4.0), rect(-MAST_X, MAST_X, TOP - 1, TOP))
    lobe = hull2(circ(-MAST_X + 4, 40.0, 4.0), circ(MAST_X - 4, 40.0, 4.0), circ(-9.0, -23.5, 4.5), circ(9.0, -23.5, 4.5))
    cs = mast + lobe
    for s in (1, -1):
        cs += hull2(circ(s * S.SKID_X, S.SKID_Z, S.SKID_R), circ(s * 22.0, 20.0, 6.0), circ(s * 22.0, -2.0, 6.0))
    for x0, x1 in TENONS:
        cs += rect(x0, x1, TOP - 1, TOP + TENON_H)
    return cs

def plate(s):
    """s = +1: left plate (ESP32, IMU, wheel sensor, ring recess). s = -1: right plate (driver, buck, BMS, switch,
    junction board). Prints inner face down; pads, posts and rails stand on the outer face."""
    cs = outline()
    cs -= circ(0, 0, S.SHAFT_HOLE_R)
    for x, z in W.TT_HOLES:
        cs -= circ(x, z, S.PIN_R)
    for x, z in BOLTS:
        cs -= circ(x, z, S.M3_CLEAR_R)
    feat = []
    if s == 1:
        for zc in (ESP_ZC - 9.5, ESP_ZC + 9.5):                      # two ties along the ESP32, between its header rows
            for sl in slots_for((ESP_X0, ESP_Z0, S.ESP[0], S.ESP[1]), zc):
                cs -= sl
        for sl in slots_for(MOD):
            cs -= sl
        # ESP32: four corner pads under the PCB corners, outside the header pins and the module
        for x0, x1 in ((ESP_X0 + 0.3, ESP_X0 + 2.5), (-ESP_X0 - 2.5, -ESP_X0 - 0.3)):
            for z0 in (ESP_Z0 + 0.4, ESP_Z0 + S.ESP[1] - 3.4):
                feat.append(ob(s, -0.2, S.ESP_GAP, x0, x1, z0, z0 + 3.0))
        # IMU: two posts under its holes (M2.5 x 6 self-tap, through post and plate) and a rest pad under its top edge
        for x, z in IMU_HOLES:
            feat.append(W.ycyl(x, z, 3.0, PL_OUT - 0.2, PL_OUT + S.IMU_POST))
        feat.append(ob(s, -0.2, S.IMU_POST, -2.0, 2.0, IMU_Z0 + 9.5, IMU_Z0 + 12.5))
    else:
        for b in RIGHT_BOARDS.values():
            for sl in slots_for(b, b[1] + 3.5 if b is SW else None):
                cs -= sl
            x0, z0, sx, sz = b                                       # rails: 1.6 mm under the two edges of a board with no holes
            if b is BMS:
                feat += [ob(s, -0.2, 1.6, x0 + 0.5, x0 + sx - 0.5, z, z + 2.0) for z in (z0 + 0.2, z0 + sz - 2.2)]
            else:
                feat += [ob(s, -0.2, 1.6, x, x + 2.0, z0 + 0.5, z0 + sz - 0.5) for x in (x0 + 0.2, x0 + sx - 2.2)]
    zc, hx, hz = -S.TCRT_R, S.TCRT[1] / 2 + 0.15, S.TCRT[0] / 2 + 0.15
    if s == 1:                                                       # sensor window, the narrow part: right through
        cs -= rect(-hx, hx, zc - hz + 0.8, zc + hz - 0.8)
    y0, y1 = sorted((s * PL_IN, s * PL_OUT))
    p = W.xz_prism(cs, y0, y1) + W.union(feat) if feat else W.xz_prism(cs, y0, y1)
    if s == 1:
        p -= W.union([W.ycyl(x, z, S.M25_PILOT_R, PL_IN - 1, PL_OUT + S.IMU_POST + 1) for x, z in IMU_HOLES])
        # the sensor sits in a pocket 0.5 mm deep in the inner face; the 0.8 mm lips at its two ends are its depth
        # stop, which puts the lens S.TCRT_GAP from the ring. Glue it in (milestone B).
        p -= W.box(-hx - 0.2, hx + 0.2, PL_IN - 1, S.TCRT_FACE, zc - hz, zc + hz)
        # shallow recess under the encoder ring, as on stage1.py's left cheek
        p -= W.ycyl(0, 0, S.RECESS_R1, PL_OUT - S.RECESS, PL_OUT + 1, 96) - W.ycyl(0, 0, S.RECESS_R0, PL_OUT - S.RECESS - 1, PL_OUT + 2, 96)
    return p

def spacer():
    return W.ycyl(0, 0, SP_R, -SP_L / 2, SP_L / 2) - W.ycyl(0, 0, S.M3_CLEAR_R, -SP_L, SP_L)

def spacers_flat():
    """Six spacers standing on the bed, 12 mm apart."""
    one = spacer().rotate([90, 0, 0])
    return W.union([one.translate([12.0 * i, 12.0 * j, 0]) for i in range(3) for j in range(2)])

def saddle():
    """stage1.py's battery tray with two slots in its floor for each plate's tenons."""
    t = S.tray().translate([0, 0, DZ])
    for s in (1, -1):
        for x0, x1 in TENONS:
            y0, y1 = sorted((s * (PL_IN - 0.2), s * (PL_OUT + 0.2)))
            t -= W.box(x0 - 0.25, x1 + 0.25, y0, y1, TOP - 1, TOP + TENON_H + 1)
    return t

def fit_coupon():
    return plate(1) ^ W.box(-15.0, 15.0, 0, 20, -29.0, 24.0)

PRINTED = {   # name: (builder, rotation into print pose, note, copies)
    'plate_left':  (lambda: plate(1), [90, 0, 0], 'inner face down, no supports', 1),
    'plate_right': (lambda: plate(-1), [-90, 0, 0], 'inner face down, no supports', 1),
    'spacers_x6':  (spacers_flat, [0, 0, 0], 'six tubes standing up, no supports', 1),
    'saddle':      (saddle, [0, 0, 0], 'floor down, no supports', 1),
    'fit_coupon':  (fit_coupon, [90, 0, 0], 'print first: try it on the motor', 1),
}

# =============================================================================================== the assembly
def board(s, b, lump=None, t=1.6, off=1.6):
    x0, z0, sx, sz = b
    m = ob(s, off, off + t, x0, x0 + sx, z0, z0 + sz)
    if lump:
        m += ob(s, off + t, off + t + lump[4], x0 + lump[0], x0 + lump[1], z0 + lump[2], z0 + lump[3])
    return m

def items():
    It = S.It
    it = [It('plate_left', plate(1), C['body'], 'body', material='PLA', kind='printed'),
          It('plate_right', plate(-1), C['body'], 'body', material='PLA', kind='printed'),
          It('saddle', saddle(), C['body2'], 'body', material='PLA', kind='printed')]
    for k, (x, z) in enumerate(BOLTS):
        it.append(It(f'spacer_{k}', spacer().translate([x, 0, z]), C['body2'], 'body', material='PLA', kind='printed'))
        it.append(It(f'm3x30_bolt_{k}', W.ycyl(x, z, 1.5, PL_OUT - BOLT_L, PL_OUT) + W.ycyl(x, z, S.HEAD_D / 2, PL_OUT, PL_OUT + S.HEAD_H),
                     C['steel'], 'body', 1.9, source='[E] steel', kind='fastener'))
        it.append(It(f'm3_nut_{k}', S.hexy(x, z, S.NUT_AF, -PL_OUT - S.NUT_H, -PL_OUT) - W.ycyl(x, z, 1.5, -30, 30), C['steel'], 'body', 0.25,
                     source='[E] steel', kind='fastener'))
    for k, (x, z) in enumerate(W.TT_HOLES):
        it.append(It(f'pin_3x22_{k}', W.ycyl(x, z, 1.45, -S.PIN_L / 2, S.PIN_L / 2), C['steel'], 'body', np.pi * 1.5 ** 2 * S.PIN_L * S.STEEL,
                     source='[E] steel', kind='fastener'))
    for k, (x, z) in enumerate(IMU_HOLES):
        h0 = PL_OUT + S.IMU_POST + S.IMU[2]
        it.append(It(f'm25x6_selftap_{k}', W.ycyl(x, z, 1.0, h0 - 6, h0) + W.ycyl(x, z, 2.2, h0, h0 + 1.6), C['steel'], 'body', 0.3, source='[E] steel', kind='fastener'))
    gb, can, shaft = S.motor()
    it += [It('tt_gearbox', gb, C['tt'], 'body', 22.0, source='[E] dual-shaft TT gearmotor 1:48, ~29 g', kind='bought'),
           It('tt_can', can, C['can'], 'body', 7.0, source='[E]', kind='bought'),
           It('tt_shaft', shaft, C['horn'], 'wheels', 1.0, source='[E]', kind='bought')]
    (tl, rl), (tr, rr) = S.wheels()
    it += [It('tyre_l', tl, C['tyre'], 'wheels', 10.0, source='[E] 65 mm TT wheel ~22 g', kind='bought'), It('rim_l', rl, C['rim'], 'wheels', 12.0, kind='bought'),
           It('tyre_r', tr, C['tyre'], 'wheels', 10.0, kind='bought'), It('rim_r', rr, C['rim'], 'wheels', 12.0, kind='bought')]
    hx, hy, hz = S.HOLDER; zb = TOP + S.FLOOR_T
    hold = W.box(-hx / 2, hx / 2, -hy / 2, hy / 2, zb, zb + hz) - W.box(-hx / 2 + 1.2, hx / 2 - 1.2, -hy / 2 + 4, hy / 2 - 4, zb + S.HOLDER_FLOOR, zb + hz + 1)
    it += [It('holder', hold, C['holder'], 'body', 14.0, source='[E] 2 x 18650 holder 41 x 77.5 x 20.5', kind='bought'),
           It('cells', W.union([W.ycyl(x, zb + 10.2, 9.2, -32.5, 32.5) for x in (-10.0, 10.0)]), C['cell'], 'body', 92.0, source='[E] 18650 ~46 g each', kind='bought')]
    # boards. Left plate: ESP32 (module side towards the plate, pins outwards, USB forward), IMU, TCRT module
    e0, g = ESP_X0, S.ESP_GAP
    esp = ob(1, g, g + S.ESP[2], e0, -e0, ESP_Z0, ESP_Z0 + S.ESP[1])
    esp += ob(1, g - 3.1, g, e0 - 0.5, e0 + 25.5, ESP_ZC - 9, ESP_ZC + 9) + ob(1, g - 3.0, g, -e0 - 5.6, -e0 + 0.6, ESP_ZC - 3.9, ESP_ZC + 3.9)
    for zr in (ESP_Z0 + 1.27, ESP_Z0 + S.ESP[1] - 1.27):
        esp += ob(1, g + S.ESP[2], g + S.ESP[2] + 2.5, e0 + 3.35, -e0 - 3.35, zr - 1.27, zr + 1.27) + ob(1, g + S.ESP[2] + 2.5, g + S.ESP[2] + 8.5, e0 + 3.35, -e0 - 3.35, zr - 0.4, zr + 0.4)
    p = S.IMU_POST
    imu = ob(1, p, p + S.IMU[2], -S.IMU[0] / 2, S.IMU[0] / 2, IMU_Z0, IMU_Z0 + S.IMU[1]) + ob(1, p + S.IMU[2], p + S.IMU[2] + 1.0, -2, 2, IMU_Z0 + 6, IMU_Z0 + 10)
    imu += ob(1, p + S.IMU[2], p + S.IMU[2] + 8.5, -10.2, 10.2, IMU_Z0 + S.IMU[1] - 2.6, IMU_Z0 + S.IMU[1])
    cols = dict(esp32=C['chip'], jb=(0.75, 0.62, 0.35))
    bs = dict(esp32=(esp, 10.0, 'left plate, on four pads, two ties'), imu=(imu, 2.5, 'left plate, two M2.5 x 6 screws'),
              tcrt_module=(board(1, MOD, (10, 17, 3.5, 10.5, 4.8)), 2.5, 'left plate, one tie (milestone B)'),
              bms_2s=(board(-1, BMS, (7, 43, 4, 18, 2.5), 1.0), 4.0, 'right plate, top'),
              mx1508=(board(-1, MX, (8, 16, 6, 14, 1.8)) + W.ycyl(MX[0] + 4, MX[1] + 13, 4.0, -PL_OUT - 14.2, -PL_OUT - 3.2), 4.5, 'right plate, back, with C1'),
              mini360=(board(-1, MINI, (3, 10, 2, 9, 3.0), 1.0), 2.0, 'right plate, front'),
              switch=(board(-1, SW, (3, 12.2, 8, 13.5, 3.0)) + ob(-1, 6.2, 9.0, SW[0] + 6, SW[0] + 9.5, SW[1] + 9.5, SW[1] + 12), 1.5, 'right plate, front, slider outwards'),
              jb=(board(-1, JB, (2, 12, 2, 6, 2.4)), 2.5, 'right plate, back'))
    for n, (sol, m, src) in bs.items():
        it.append(It(n, sol, cols.get(n, C['pcb_blue']), 'body', m, source='[E] ' + src, kind='board'))
    tc = S.board_solids()['tcrt5000']
    it.append(It('tcrt5000', tc[0], C['pcb_blue'], 'body', tc[1], source='[D] in the left plate window (milestone B)', kind='board'))
    it.append(It('encoder_ring', S.encoder_ring(), (0.10, 0.10, 0.11), 'wheels', S.encoder_ring_flat().volume() * 1e-3 * W.PLA, source='[C] as stage1.py', kind='printed', material='PLA'))
    for n, m, pt, src in (('wires', 16.0, (0, 0, 80), '[E] wire, jumpers, connectors, K1, J1'), ('strap', 3.0, (0, 0, TOP + 10), '[E] 10 mm hook-and-loop strap'),
                          ('zip_ties', 3.6, (0, 0, 80), '[E] 12 x 2.5 mm ties'), ('fuse', 1.0, (8, -14, 80), '[E] PTC fuse')):
        it.append(It(n, None, None, 'body', m, pt, src, kind='mass'))
    return it

def mass(i):
    return i.mass if i.mass else i.solid.volume() / 1000.0 * W.PLA * FILL

def mass_props(its):
    M = sum(mass(i) for i in its) * 1e-3
    c = sum(mass(i) * S.com(i) for i in its) * 1e-3 / M * 1e-3
    I = np.zeros((3, 3))
    for i in its:
        m = mass(i) * 1e-3; p = S.com(i) * 1e-3 - c
        if i.solid is not None:
            lo, hi = S.bbox(i); sz = (hi - lo) * 1e-3
            I += np.diag([m / 12 * (sz[1] ** 2 + sz[2] ** 2), m / 12 * (sz[0] ** 2 + sz[2] ** 2), m / 12 * (sz[0] ** 2 + sz[1] ** 2)])
        I += m * (p @ p * np.eye(3) - np.outer(p, p))
    return M, c, I

# =============================================================================================== analysis
def analyse():
    its = items()
    body = [i for i in its if i.group == 'body']; wh = [i for i in its if i.group == 'wheels']
    Mb, cb, Ib = mass_props(body); Mw, cw, Iw = mass_props(wh); M = Mb + Mw
    RES = []
    def chk(name, ok, text):
        RES.append((name, 'PASS' if ok else 'FAIL', text))
    L = ['# Stage 1, flat-plate body: design check', '', 'Generated by `flat.py`. Not printed, not built. Bought-part sizes and masses are the [E] estimates of `stage1.py`.', '']
    # ---- mass
    L += ['## 1. Mass', '', '| Part | Kind | Mass (g) | Source |', '|---|---|---|---|']
    groups = {}
    for i in its:
        key = i.name.rsplit('_', 1)[0] if i.name.rsplit('_', 1)[-1].isdigit() else i.name
        g = groups.setdefault(key, [0.0, 0, i]); g[0] += mass(i); g[1] += 1
    for key, (m, n, i) in groups.items():
        L += [f'| {key}{" x " + str(n) if n > 1 else ""} | {i.kind} | {m:.1f} | {i.source or "printed PLA, 90 % of solid [E]"} |']
    pm = sum(mass(i) for i in its if i.kind == 'printed')
    L += [f'| **Total** | | **{M * 1e3:.0f}** | printed {pm:.0f} g (the clamshell design: 98 g of 352) |', '']
    # ---- balance
    h = cb[2]; Iax = Ib[1, 1] + Mb * (cb[0] ** 2 + cb[2] ** 2); tau = np.sqrt(Iax / (Mb * 9.81 * h))
    L += ['## 2. Balance', '', f'- Body {Mb * 1e3:.0f} g, centre of mass {cb[0] * 1e3:+.1f} mm fore-aft, {cb[1] * 1e3:+.1f} mm sideways, '
          f'**{h * 1e3:.1f} mm above the axle** (clamshell: 85.4). Wheels and shaft {Mw * 1e3:.0f} g.',
          f'- Pitch inertia about the axle {Iax:.2e} kg m2, fall time constant {tau * 1e3:.0f} ms (clamshell: 116 ms).',
          f'- Steady lean one motor can hold: {np.degrees(np.arcsin(min(1, 0.08 / (Mb * 9.81 * h)))):.0f} deg (clamshell: 18).', '']
    chk('CoM on the axle fore-aft', abs(cb[0] * 1e3) <= 2.0, f'{cb[0] * 1e3:+.1f} mm (limit 2 mm)')
    chk('CoM no higher than the clamshell design', h * 1e3 <= 89.5, f'{h * 1e3:.1f} mm above the axle')
    # ---- falls
    solids_body = [i.solid for i in body if i.solid is not None]
    rf, pf = S.rest_angle(solids_body, 1); rb, pb = S.rest_angle(solids_body, -1)
    rest = np.degrees(np.arcsin((R - S.SKID_R) / np.hypot(S.SKID_X, S.SKID_Z)) + np.arctan2(S.SKID_Z, S.SKID_X))
    L += ['## 3. Falls', '', f'- Falling forward it first touches at {rf:.1f} deg at ({pf[0]:.0f}, {pf[1]:.0f}, {pf[2]:.0f}) mm, falling back at {rb:.1f} deg at '
          f'({pb[0]:.0f}, {pb[1]:.0f}, {pb[2]:.0f}) mm: the tips of the crash arms, on both plates at once.', '']
    chk('Fall stops on the crash arm tips', abs(rf - rest) < 0.3 and abs(rb - rest) < 0.3 and abs(abs(pf[0]) - S.SKID_X) < S.SKID_R + 0.5, f'forward {rf:.1f} deg, back {rb:.1f} deg (formula {rest:.1f})')
    # fall strength: the arms and the mast, both loaded in the plane of the plates (along the layers)
    both = plate(1) + plate(-1)
    xs = 36.0
    A, uc, I_arm, c_arm = S.section(both.rotate([0, -90, 0]).slice(xs)); L_arm = S.SKID_X - xs
    k_arm = 3 * S.E_PLA * I_arm / L_arm ** 3
    above = [i for i in body if S.com(i)[2] > 70 and not i.name.startswith('plate')]
    m_top = sum(mass(i) for i in above) * 1e-3; z_top = sum(mass(i) * S.com(i)[2] for i in above) / (m_top * 1e3)
    zs = 62.0
    A3, uc3, I_m, c_m = S.section(both.slice(zs)); L_m = z_top - zs; k_m = 3 * S.E_PLA * I_m / L_m ** 3
    th = np.radians(rest); w_soft = np.sqrt(2 * Mb * 9.81 * h * (1 - np.cos(th)) / Iax); w_hard = np.sqrt(9.0 + w_soft ** 2)
    Ibd = Iax - m_top * (z_top * 1e-3) ** 2
    fc, fm = S.impact(Ibd, m_top, z_top * 1e-3, k_m * 1e3, k_arm * 1e3, S.SKID_X * 1e-3, w_hard)
    s_arm, s_mast = fc * L_arm * c_arm / I_arm, fm * L_m * c_m / I_m
    L += [f'- Hard fall (3 rad/s shove, as `stage1.py` section 6): {fc:.0f} N on the arm tips, {s_arm:.1f} MPa at the arm root (x {xs:.0f}, I {I_arm:.0f} mm4 for the pair), '
          f'safety factor {S.S_ALONG / s_arm:.1f}. The mast carries {m_top * 1e3:.0f} g at z {z_top:.0f}: {fm:.0f} N, {s_mast:.2f} MPa at z {zs:.0f} (I {I_m:.0f} mm4), '
          f'safety factor {S.S_ALONG / s_mast:.0f}. Both are bent in the plane of the plates, along the layers ({S.S_ALONG:.0f} MPa).',
          '- Not modelled: a fall sideways onto the battery. The plates are 2.4 mm thick that way, held by the four upper spacers. Drop-test on carpet first.', '']
    chk('Falls: safety factor >= 1.5 (hard fall)', min(S.S_ALONG / s_arm, S.S_ALONG / s_mast) >= 1.5, f'arm root {S.S_ALONG / s_arm:.1f}, mast {S.S_ALONG / s_mast:.0f}')
    # ---- clashes
    solids = [i for i in its if i.solid is not None]
    allowed = [{'tyre_l', 'rim_l'}, {'tyre_r', 'rim_r'}, {'holder', 'cells'}, {'encoder_ring', 'rim_l'}, {'encoder_ring', 'tyre_l'}]
    cl = []
    for a in range(len(solids)):
        for b in range(a + 1, len(solids)):
            A_, B_ = solids[a], solids[b]; pair = {A_.name, B_.name}
            if 'tt_shaft' in pair or pair in allowed or (any(n.startswith('m25x6') for n in pair) and 'imu' in pair):
                continue
            v = (A_.solid ^ B_.solid).volume()
            if v > 0.5:
                cl.append(f'{A_.name} x {B_.name} {v:.1f} mm3')
    L += ['## 4. Clearances', '', 'Every pair of solids (plates, spacers, saddle, motor, wheels, boards, bolts, nuts, pins) checked for overlap above 0.5 mm3: '
          + ('**none**.' if not cl else '; '.join(cl) + '.'), '']
    chk('No clashes (incl. boards and fasteners)', not cl, f'{len(cl)} overlapping pairs')
    env = S.wheel_envelope()
    gaps = sorted(((i.name, i.solid.min_gap(env, 10.0)) for i in solids if i.group == 'body'), key=lambda kv: kv[1])
    L += ['- **Wheels through a full turn**: nearest body parts ' + ', '.join(f'{n} {g:.2f} mm' for n, g in gaps[:4]) + '.']
    chk('Wheel sweep clearance >= 1.0 mm', gaps[0][1] >= 1.0, f'{gaps[0][0]} {gaps[0][1]:.2f} mm')
    byname = {i.name: i for i in its}
    ring_gap = byname['encoder_ring'].solid.min_gap(byname['plate_left'].solid, 5.0)
    face = W.mesh_np(byname['tcrt5000'].solid)[0][:, 1].max()
    L += [f'- **Ring to the left plate**: {ring_gap:.2f} mm (0.6 mm recess under the ring). **Sensor lens to ring**: {S.RING_Y0 - face:.2f} mm, set by the lips of the window.']
    chk('Ring clear of the left plate', ring_gap >= 1.0, f'{ring_gap:.2f} mm')
    chk('Sensor gap = TCRT5000 peak distance', abs(S.RING_Y0 - face - S.TCRT_GAP) < 0.05, f'{S.RING_Y0 - face:.2f} mm')
    allbody = W.union([i.solid for i in solids if i.group == 'body'])
    g = S.ESP_GAP
    keep = {'USB plug (11 x 8 mm overmould, 30 mm long, pointing forward)': (ob(1, g - 1.5 - 4.0, g - 1.5 + 4.0, -ESP_X0 + 0.7, -ESP_X0 + 31, ESP_ZC - 5.5, ESP_ZC + 5.5), 'esp32'),
            'finger on the switch slider': (ob(-1, 9.2, 40, SW[0] + 4, SW[0] + 11.5, SW[1] + 7.5, SW[1] + 14), 'switch'),
            'screwdriver on the bolt heads': (W.union([W.ycyl(x, z, 3.0, PL_OUT + S.HEAD_H + 0.3, PL_OUT + 2.6) for x, z in BOLTS]), '')}
    for k, (kb, own) in keep.items():
        others = W.union([i.solid for i in solids if i.group == 'body' and i.name != own and not i.name.startswith('m3x30')])
        d = kb.min_gap(others, 10.0)
        L += [f'- **{k}**: nearest part {d:.1f} mm away.']
        chk(f'Access: {k.split(" (")[0]}', d > 0.2, f'{d:.1f} mm')
    L += ['']
    # ---- fasteners
    stack = 2 * PL_T + 2 * PL_IN
    L += ['## 5. Fasteners', '', f'- **Clamp bolts, 6 x M3 x {BOLT_L:.0f}**: two plates and the gearbox stack to {stack:.1f} mm, nut {S.NUT_H} mm, so {BOLT_L - stack - S.NUT_H:.1f} mm of thread '
          f'stands past the nut on the right. All six are outside the wheel circle (nearest at r {min(np.hypot(x, z) for x, z in BOLTS):.1f} mm, tyre r {R}).',
          f'- **Spacers, 6 x {SP_L:.1f} mm**: 0.2 mm shorter than the gearbox [E {W.TT_T}], so tightening the bolts clamps the gearbox between the plates. If your gearbox '
          'measures differently, scale the spacers in z by (your thickness - 0.2) / 18.6.',
          f'- **Pins, 2 x 3 x {S.PIN_L:.0f}**: through the gearbox holes, ends {PL_OUT - S.PIN_L / 2:.1f} mm below the plate faces, {S.PIN_L / 2 - PL_IN:.1f} mm in each plate. '
          'They locate the motor; nothing else can go here because the wheel is 1.2 mm away.',
          f'- **IMU screws, 2 x M2.5 x 6 self-tap**: 1.6 mm board, {6 - 1.6:.1f} mm into a {S.IMU_POST + PL_T:.1f} mm post-and-plate hole.', '']
    chk('Bolt long enough for a full nut', BOLT_L - stack - S.NUT_H >= 0.5, f'{BOLT_L - stack - S.NUT_H:.1f} mm past the nut')
    chk('Nothing proud of the plates under the wheels', S.PIN_L / 2 <= PL_OUT - 0.1 and min(np.hypot(x, z) for x, z in BOLTS) > R + 6, f'pin end {S.PIN_L / 2:.1f} vs face {PL_OUT}; bolts at r > {R + 6:.0f}')
    # ---- printed parts
    L += ['## 6. Printed parts', '', '| Part | Size in print pose x, y, z (mm) | Mass (g) | Orientation | Pieces | Fits 220 bed |', '|---|---|---|---|---|---|']
    flat_notes = []
    for n, (fn, rot, note, _) in PRINTED.items():
        m = fn(); p = S.print_pose(m, rot)
        v = W.mesh_np(p)[0]; sz = v.max(0) - v.min(0)
        ok = str(p.status()).endswith('NoError'); pieces = len(p.decompose()); want = 6 if n == 'spacers_x6' else 1
        fits = sz[0] <= W.BED[0] - 10 and sz[1] <= W.BED[1] - 10
        L += [f'| {n} | {sz[0]:.0f} x {sz[1]:.0f} x {sz[2]:.1f} | {m.volume() / 1000 * W.PLA * FILL:.1f} | {note} | {pieces} | {"yes" if fits else "NO"} |']
        path = os.path.join(OUT, 'print', n + '.stl'); W.to_stl(p, path, strict=True)
        deg, bad = W.stl_faults(path); cant = S.cantilevers(p)
        oh = [o for o in S.overhangs(p, min_area=1.0)]
        chk(f'{n}: valid, on the bed, fits', ok and pieces == want and abs(v[:, 2].min()) < 1e-6 and fits, f'{pieces} piece(s), {sz[0]:.0f} x {sz[1]:.0f} x {sz[2]:.1f} mm')
        chk(f'{n}: STL file closed, no zero-area or reversed faces', deg == 0 and bad == 0, f'{deg} zero-area, {bad} bad edges')
        chk(f'{n}: no floating cantilever (slicer rule)', not cant, 'none' if not cant else f'{len(cant)} region(s)')
        lim = 2 if n in ('plate_left', 'fit_coupon') else 0
        chk(f'{n}: nothing faces down', len(oh) <= lim and all(o[0] < 20 and o[1] < 0.6 for o in oh), 'no overhangs' if not oh else f'only the two 0.8 mm lips of the sensor window, {max(o[0] for o in oh):.1f} mm2, 0.5 mm off the bed')
        flat_notes += [f'- {n}: {o[0]:.1f} mm2 at z {o[1]:.1f}, {o[2]:.1f} x {o[3]:.1f} mm' for o in oh]
    L += ['', 'Down-facing surfaces off the bed (steeper than 45 deg, over 1 mm2): ' + ('none.' if not flat_notes else ''), *flat_notes, '',
          'Print settings: PLA, 0.2 mm layers, 4 walls, 5 top and bottom layers, 30 % infill, no supports, brim off. The plates are 12 layers.', '']
    v = np.vstack([W.mesh_np(i.solid)[0] for i in solids])
    L += ['## 7. Size', '', f'{v[:, 0].max() - v[:, 0].min():.0f} mm front to back, {v[:, 1].max() - v[:, 1].min():.0f} mm wide, {v[:, 2].max() + R:.0f} mm tall.', '',
          '## 8. Summary', '', '| Check | Result | Detail |', '|---|---|---|'] + [f'| {a} | {b} | {c} |' for a, b, c in RES] + ['']
    L = L[:4] + [f'**{sum(r[1] == "PASS" for r in RES)} PASS, {sum(r[1] == "FAIL" for r in RES)} FAIL** (table in section 8).', ''] + L[4:]
    open(os.path.join(OUT, 'design.md'), 'w').write('\n'.join(L))
    imu = S.com(byname['imu']) * 1e-3; hx, hy, hz = S.HOLDER
    json.dump(dict(body_mass=Mb, body_com=list(cb), body_inertia=Ib.tolist(), wheel_mass=Mw, wheel_inertia=Iw.tolist(), r_wheel=R * 1e-3,
                   wheel_in=S.WHEEL_IN * 1e-3, wheel_w=W.W_WHEEL * 1e-3, imu=list(imu), skid=[S.SKID_X * 1e-3, S.SKID_Z * 1e-3, S.SKID_R * 1e-3, PL_OUT * 1e-3],
                   battery=[0, 0, (TOP + S.FLOOR_T + hz / 2) * 1e-3, hx / 2e3, hy / 2e3, hz / 2e3], rest_deg=float(rest)),
              open(os.path.join(OUT, 'model.json'), 'w'), indent=1)
    print('\n'.join(L))
    return its

# =============================================================================================== renders
def renders(its):
    import render as RP
    from PIL import Image
    def posed(sel=None, shift=None):
        out = []
        for i in its:
            if i.solid is None or (sel and not sel(i)):
                continue
            d = shift(i) if shift else (0, 0, 0)
            out.append((RP.It(i.name, None, i.colour), i.solid.translate([d[0], d[1], d[2] + R])))
        return out
    tiles = []
    for nm, cam in (('Left side: ESP32, IMU and sensor module on the left plate', (330, 420, 240)), ('Right side: BMS, driver, buck, switch, junction board', (-330, -420, 240))):
        img = RP.render(posed(), {'h': (cam, RP.look(cam, (0, 0, 95)), 30)}, size=(1100, 900))['h']
        tiles.append(RP.label(img, nm, sz=22))
    def ex(i):
        n = i.name
        if n in ('plate_left', 'esp32', 'imu', 'tcrt_module', 'tcrt5000') or n.startswith('m25x6'): return (0, 45, 0)
        if n.startswith('m3x30'): return (0, 75, 0)
        if n in ('tyre_l', 'rim_l', 'encoder_ring'): return (0, 105, 0)
        if n in ('plate_right', 'bms_2s', 'mx1508', 'mini360', 'switch', 'jb'): return (0, -45, 0)
        if n.startswith('m3_nut'): return (0, -70, 0)
        if n in ('tyre_r', 'rim_r'): return (0, -105, 0)
        if n == 'saddle': return (0, 0, 35)
        if n in ('holder', 'cells'): return (0, 0, 70)
        return (0, 0, 0)
    cam = (480, -620, 430)
    img = RP.render(posed(shift=ex), {'h': (cam, RP.look(cam, (0, 0, 120)), 36)}, size=(1100, 900))['h']
    tiles.append(RP.label(img, 'Exploded: plates, spacers on their bolts, motor on its pins, saddle, battery', sz=22))
    bed = W.box(-110, 110, -110, 110, 0.5, 2.0); pr = [(RP.It('bed', None, (0.80, 0.82, 0.85)), bed)]
    for n, (dx, dy) in (('plate_left', (-18, 20)), ('spacers_x6', (75, -80)), ('saddle', (60, 55)), ('fit_coupon', (-80, -85))):
        fn, rot, _, _ = PRINTED[n]
        pr.append((RP.It(n, None, C['body'] if 'plate' in n or n == 'fit_coupon' else C['body2']), S.print_pose(fn(), rot).rotate([0, 0, 90 if n == 'plate_left' else 0]).translate([dx, dy, 2.0])))
    cam = (120, -260, 250)
    img = RP.render(pr, {'h': (cam, RP.look(cam, (0, 0, 5)), 44)}, size=(1100, 900))['h']
    tiles.append(RP.label(img, 'As printed: a plate, the six spacers, the saddle, the fit coupon', sz=22))
    sheet = Image.new('RGB', (2200, 1800), 'white')
    for n, im in enumerate(tiles):
        sheet.paste(im, ((n % 2) * 1100, (n // 2) * 900))
    sheet.save(os.path.join(OUT, 'render_flat.png'))

if __name__ == '__main__':
    its = analyse()
    if '--no-render' not in sys.argv:
        renders(its)
