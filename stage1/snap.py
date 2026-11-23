"""Stage 1, snap-together body: five flat pieces in three prints and no screws, nuts or bolts.

  spine      one flat plate. Its lower end lies on the right face of the gearbox; above the motor the battery case
             is strapped to one face and the ESP32 and IMU sit on the other. Printed gearbox face down.
  cheek      a small plate on the left face of the gearbox with two pegs that go into the motor's two mounting
             holes. Printed outer face down, pegs up. Print this first: it is the fit test for the motor.
  shelf      a small flat piece across the top of the motor with a wide tab into each plate. It stops the spine sliding
             fore-aft on the motor, and the battery case stands on it.
  rung (x 2) flat cross-pieces in front of and behind the motor can. Each end passes through a slot in a plate and
             latches behind it with a spring arm, so the two plates are held 18.9 mm apart around the gearbox.

No crash arms, no battery tray, no encoder ring or wheel sensor in this version. The motor numbers below are from
the Adafruit 3777 drawing, not from a measured motor: check the MEASURE block against yours.

Run:  python snap.py   (--no-render skips the pictures). Writes out/snap/ only. Nothing here has been printed."""
import os, sys, json
import numpy as np
from manifold3d import Manifold, CrossSection

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import stage1 as S
W = S.W
OUT = os.path.join(HERE, 'out', 'snap'); os.makedirs(os.path.join(OUT, 'print'), exist_ok=True)
C, R = W.COL, W.R_WHEEL

# =============================================================================================== MEASURE: the motor
# [D] = Adafruit 3777 drawing (yellow TT gearmotor). z is along the motor from the output shaft towards the can,
# x across the gearbox, y along the output shaft. Change these to your calipers' numbers and run again.
GB_T = 18.6                        # [D] gearbox thickness along the shaft (was 18.8)
GB_W = 22.44                       # [D] gearbox width
GB_FRONT = 11.5                    # [D, scaled off the drawing, +-0.3] shaft centre to the rounded end of the gearbox
GB_LEN = 37.0                      # [D] gearbox length
HOLE_DX = 17.6                     # [D] distance between the two mounting holes (was 16.0)
HOLE_Z = 19.85                     # [D] shaft centre to the line of the two holes: 11.25 + 8.60 (was 18.0)
HOLE_D = 3.0                       # [D] mounting hole diameter
NUB_Z, NUB_D, NUB_H = 11.25, 4.0, 1.92   # [D] the pin on one face, on the centre line between shaft and holes
STUB = (8.7, 9.3)                  # [D] shaft beyond each gearbox face
CAN_END, MOTOR_END = 45.9, 53.7    # [D] end of the can, end of the strap clip, from the shaft centre (62.2 and 70 from the tab tip)
CAN_D = 20.4                       # [D] can diameter (seen along the shaft)
BAND = (12.73, 19.0)               # [D] the clear band over the can's flats: width, total thickness along the shaft
CASE = (41.0, 77.5, 20.5)          # [E] battery case: width, height, thickness. Only the straps touch it; any size up to 43 wide fits

# =============================================================================================== design, mm
PL_T = 2.4                         # [C] plate thickness: 12 layers at 0.2
Y_PLAY = 0.15                      # [C] gap between each plate and its gearbox face
PL_IN = GB_T / 2 + Y_PLAY          # 9.45  plate inner faces
PL_OUT = PL_IN + PL_T              # 11.85 plate outer faces; the wheels start at S.WHEEL_IN = 13.0
HOLES = [(-HOLE_DX / 2, HOLE_Z), (HOLE_DX / 2, HOLE_Z)]
PEG_R, PEG_L = 1.4, 7.0            # [C] cheek pegs: 2.8 mm in a 3.0 hole, 7 mm into the gearbox
PEG_FLAT = 2.2                     # [C] the second peg is this wide across the gearbox, so a hole spacing 0.3 mm off still goes on
SHAFT_R = 4.7                      # [C] open notch round the shaft (5.4 shaft, room for a boss up to 9 mm)
NUB_R = 2.7                        # [C] hole for the gearbox pin, in both plates: it can be on either side
WIN = (7.2, 25.0, 54.5)            # [C] window beside the can in both plates: half width, z0, z1. Clears the band, passes the motor wires
LOW_X, LOW_Z0 = 18.5, -6.0         # [C] half width and bottom edge of the plates round the gearbox
LEDGE = 59.5                       # [C] top of the cheek and the rungs: the battery case stands here
CASE_Z0 = LEDGE + 0.5
SP_X, SP_TOP = 21.5, 138.0         # [C] spine half width above the motor, top edge
RUNG_X, RUNG_T = 15.0, 2.4         # [C] rungs at x = +-15, in front of and behind the can
RUNG_Z0, TAB_ZC, TAB_H = 35.0, 45.0, 12.0   # [C] rung bottom edge; tab centre and height
SLOT_PLAY = 0.15                   # [C] slot is this much bigger than the tab all round
ARM_H, ARM_GAP, ARM_L = 2.6, 2.4, 15.0     # [C] spring arm: depth, room to bend, length inside the rung
BARB = 1.2                         # [C] latch height; the arm bends this far going in
BARB_L = 3.0                       # [C] latch ramp length: how far the arm stands out of the plate
STRAPS = [(60.5, 72.5), (125.0, 137.0)]    # [C] notches in the spine edges for two straps up to 12 mm wide
ESP_Z0 = 75.5                      # [C] ESP32 lying across the spine, z 75.5..103.5, USB forward
ESP_X0, ESP_ZC = -S.ESP[0] / 2, ESP_Z0 + S.ESP[1] / 2
WING_X = 32.0                      # [C] the spine is this wide behind the ESP32, so a fall lands on plastic, not on the board
IMU_Z0 = 107.0                     # [C] GY-521 flat on two posts with pegs in its holes, one tie across
IMU_HOLES = [(-7.5, IMU_Z0 + 2.5), (7.5, IMU_Z0 + 2.5)]
IMU_PEG_R = 1.3                    # [C] 2.6 mm pegs in the board's 3 mm holes
IMU_TIE_Z = IMU_Z0 + 11.2          # between the chip and the header
SHELF_T, SHELF_X, SHELF_TAB = 2.4, 13.4, 6.0   # [C] shelf thickness, half length, tab half width (fore-aft)
SLOT = (1.8, 3.5)                  # [C] zip-tie slot, x by z, for 2.5 mm ties
FILL = 0.9

# =============================================================================================== 2D helpers
def circ(x, z, r):
    return CrossSection.circle(r, 64).translate((x, z))

def rect(x0, x1, z0, z1):
    return CrossSection.square((x1 - x0, z1 - z0)).translate((x0, z0))

def rrect(x0, x1, z0, z1, r=2.0):
    return CrossSection.batch_hull([circ(x, z, r) for x in (x0 + r, x1 - r) for z in (z0 + r, z1 - r)])

def poly(pts):
    return CrossSection([pts])

def ob(d0, d1, x0, x1, z0, z1):
    """Box standing on the spine's outer face (the right-hand side of the robot), from d0 to d1 off the face."""
    return W.box(x0, x1, -PL_OUT - d1, -PL_OUT - d0, z0, z1)

def yz_prism(cs, x0, x1):
    """Extrude a CrossSection drawn in (y, z) along x."""
    return cs.extrude(x1 - x0).transform(np.array([[0, 0, 1, x0], [1, 0, 0, 0], [0, 1, 0, 0]], float))

def tie_slots(x0, x1, zc):
    return [rect(x - SLOT[0] / 2, x + SLOT[0] / 2, zc - SLOT[1] / 2, zc + SLOT[1] / 2) for x in (x0 - 0.3 - SLOT[0] / 2, x1 + 0.3 + SLOT[0] / 2)]

def motor_cuts(cs, open_top=False):
    """What both plates share round the gearbox: shaft notch, pin hole, can window, rung slots, shelf slot."""
    w = SHELF_TAB + SLOT_PLAY
    cs -= rect(-w, w, LEDGE - SHELF_T - SLOT_PLAY, LEDGE + (2.0 if open_top else SLOT_PLAY))
    cs -= circ(0, 0, SHAFT_R) + rect(-SHAFT_R, SHAFT_R, LOW_Z0 - 1, 0)
    cs -= circ(0, NUB_Z, NUB_R)
    cs -= rrect(-WIN[0], WIN[0], WIN[1], WIN[2], 0.6)
    h = TAB_H / 2 + SLOT_PLAY; w = RUNG_T / 2 + SLOT_PLAY
    for s in (1, -1):
        cs -= rect(s * RUNG_X - w, s * RUNG_X + w, TAB_ZC - h, TAB_ZC + h)
    return cs

# =============================================================================================== printed parts
def cheek():
    """Left of the gearbox. Two pegs into the motor's holes: one round, one flattened across the gearbox."""
    cs = motor_cuts(rrect(-LOW_X, LOW_X, LOW_Z0, LEDGE), open_top=True)
    p = W.xz_prism(cs, PL_IN, PL_OUT)
    y0, y1 = PL_IN - PEG_L, PL_IN + 0.2
    for k, (x, z) in enumerate(HOLES):
        peg = W.ycyl(x, z, PEG_R, y0 + 0.5, y1) + Manifold.cylinder(0.5, PEG_R - 0.4, PEG_R, 56).rotate([-90, 0, 0]).translate([x, y0, z])
        if k == 1:
            peg ^= W.box(x - PEG_FLAT / 2, x + PEG_FLAT / 2, y0 - 1, y1 + 1, z - 5, z + 5)
        p += peg
    return p

def spine():
    """Right of the gearbox and up: battery case on the inner face (towards the motor side), ESP32 and IMU on the
    outer face. Prints inner face down; pads, posts and pegs stand on the outer face."""
    cs = rrect(-LOW_X, LOW_X, LOW_Z0, CASE_Z0 + 4) + rrect(-SP_X, SP_X, CASE_Z0 - 2, SP_TOP) + rrect(-WING_X, WING_X, ESP_Z0 - 2.5, ESP_Z0 + S.ESP[1] + 2.5, 2.5)
    cs = motor_cuts(cs)
    for x, z in HOLES:                                               # open holes opposite the pegs: a 3 mm pin or screw can go in if wanted
        cs -= circ(x, z, HOLE_D / 2 + 0.1)
    for z0, z1 in STRAPS:
        for s in (1, -1):
            cs -= rrect(s * SP_X - 1.5, s * SP_X + 1.5, z0, z1, 0.7)
    for zc in (ESP_ZC - 9.5, ESP_ZC + 9.5):                          # two ties along the ESP32, between its header rows
        for sl in tie_slots(ESP_X0, -ESP_X0, zc):
            cs -= sl
    for sl in tie_slots(-S.IMU[0] / 2, S.IMU[0] / 2, IMU_TIE_Z):
        cs -= sl
    p = W.xz_prism(cs, -PL_OUT, -PL_IN)
    feat = []
    for x0, x1 in ((ESP_X0 + 0.3, ESP_X0 + 2.5), (-ESP_X0 - 2.5, -ESP_X0 - 0.3)):      # ESP32: four corner pads, module side towards the plate
        for z0 in (ESP_Z0 + 0.4, ESP_Z0 + S.ESP[1] - 3.4):
            feat.append(ob(-0.2, S.ESP_GAP, x0, x1, z0, z0 + 3.0))
    for x, z in IMU_HOLES:                                           # IMU: post under each hole, peg through it
        feat.append(W.ycyl(x, z, 3.0, -PL_OUT - S.IMU_POST, -PL_OUT + 0.2))
        feat.append(W.ycyl(x, z, IMU_PEG_R, -PL_OUT - S.IMU_POST - S.IMU[2] - 0.8, -PL_OUT - S.IMU_POST + 0.2))
    feat.append(ob(-0.2, S.IMU_POST, -2.0, 2.0, IMU_Z0 + 12.6, IMU_Z0 + 15.6))        # rest pad under the header edge
    return p + W.union(feat)

def rung_profile():
    """Drawn in (y, z). Each end: a fixed tongue that fills most of the slot, and a spring arm cut out of the rung
    with a latch on its outer edge. The arm of one end bends down, the other up, so both can be long."""
    cs = rect(-PL_IN, PL_IN, RUNG_Z0, LEDGE)
    h = TAB_H / 2
    yb = PL_OUT + 0.2                                                # latch face: 0.2 behind the plate
    for s, d in ((1, 1), (-1, -1)):                                  # s: which end (y sign); d: +1 arm on top, -1 arm underneath
        def Y(y): return s * y
        def Z(dz): return TAB_ZC + d * dz
        def box2(ya, yb_, za, zb):
            y0, y1 = sorted((Y(ya), Y(yb_))); z0, z1 = sorted((Z(za), Z(zb)))
            return rect(y0, y1, z0, z1)
        a0, a1 = h - ARM_H, h                                        # the arm, measured from the tab centre
        cs -= box2(PL_IN - ARM_L, PL_IN + 0.01, a0 - ARM_GAP, a0)    # room for the arm to bend
        cs -= box2(PL_IN - ARM_L, PL_IN + 0.01, a1, a1 + 0.7)        # slit that frees its outer edge
        cs += box2(PL_IN - 0.01, PL_OUT, -h, a0 - ARM_GAP)           # tongue, flush with the plate's outer face
        cs += box2(PL_IN - 0.01, yb + BARB_L, a0, a1)                # arm through the slot
        pts = [(Y(yb), Z(a1 - 0.01)), (Y(yb), Z(a1 + BARB)), (Y(yb + 0.6), Z(a1 + BARB)), (Y(yb + BARB_L), Z(a1 - 0.01))]
        cs += poly(pts if s * d < 0 else pts[::-1])
        cs -= poly([(Y(yb + BARB_L + 0.01), Z(a0 - 0.01)), (Y(yb + BARB_L + 0.01), Z(a0 + 1.2)), (Y(yb + BARB_L - 1.2), Z(a0 - 0.01))][::(1 if s * d > 0 else -1)])
    return cs

def rung(sx=1):
    return yz_prism(rung_profile(), sx * RUNG_X - RUNG_T / 2, sx * RUNG_X + RUNG_T / 2)

def shelf():
    z0, z1 = LEDGE - SHELF_T, LEDGE
    return W.box(-SHELF_X, SHELF_X, -PL_IN + 0.05, PL_IN - 0.05, z0, z1) + W.box(-SHELF_TAB, SHELF_TAB, -PL_OUT, PL_OUT, z0, z1)

def rungs_flat():
    one = S.print_pose(rung(1), [0, -90, 0])
    return one.translate([-16, 0, 0]) + one.translate([16, 0, 0]) + S.print_pose(shelf(), [0, 0, 0]).translate([0, 32, 0])

PRINTED = {   # name: (builder, rotation into print pose, note, pieces)
    'cheek':    (cheek, [-90, 0, 0], 'outer face down, pegs up, no supports. Print first', 1),
    'spine':    (spine, [-90, 0, 0], 'gearbox face down, no supports', 1),
    'rungs_shelf': (rungs_flat, [0, 0, 0], 'two rungs and the shelf, flat, no supports', 3),
}

# =============================================================================================== bought parts
def motor():
    hw, ht = GB_W / 2, GB_T / 2
    gb = W.box(-hw, hw, -ht, ht, -GB_FRONT, GB_LEN - GB_FRONT) - W.union([W.ycyl(x, z, HOLE_D / 2, -ht - 1, ht + 1) for x, z in HOLES])
    gb += W.ycyl(0, NUB_Z, NUB_D / 2, ht - 0.1, ht + NUB_H)                         # pin drawn on the left face; it may be on the right
    gb += W.box(-2.5, 2.5, -2.5, 2.5, -GB_FRONT - 4.8, -GB_FRONT + 0.1)             # front tab
    z0 = GB_LEN - GB_FRONT
    can = (W.zcyl(0, 0, CAN_D / 2, z0, CAN_END) ^ W.box(-20, 20, -7.5, 7.5, 0, 200)) + W.box(-BAND[0] / 2, BAND[0] / 2, -BAND[1] / 2, BAND[1] / 2, z0, MOTOR_END)
    shaft = W.ycyl(0, 0, W.TT_SHAFT_D / 2, -ht - STUB[1], ht + STUB[0])
    return gb, can, shaft

def items():
    It = S.It
    it = [It('spine', spine(), C['body'], 'body', material='PLA', kind='printed'),
          It('cheek', cheek(), C['body2'], 'body', material='PLA', kind='printed'),
          It('rung_0', rung(1), C['body2'], 'body', material='PLA', kind='printed'),
          It('rung_1', rung(-1), C['body2'], 'body', material='PLA', kind='printed'),
          It('shelf', shelf(), C['body2'], 'body', material='PLA', kind='printed')]
    gb, can, shaft = motor()
    it += [It('tt_gearbox', gb, C['tt'], 'body', 22.0, source='[E] dual-shaft TT gearmotor 1:48, ~29 g', kind='bought'),
           It('tt_can', can, C['can'], 'body', 7.0, source='[E]', kind='bought'),
           It('tt_shaft', shaft, C['horn'], 'wheels', 1.0, source='[E]', kind='bought')]
    (tl, rl), (tr, rr) = S.wheels()
    it += [It('tyre_l', tl, C['tyre'], 'wheels', 10.0, source='[E] 65 mm TT wheel ~22 g', kind='bought'), It('rim_l', rl, C['rim'], 'wheels', 12.0, kind='bought'),
           It('tyre_r', tr, C['tyre'], 'wheels', 10.0, kind='bought'), It('rim_r', rr, C['rim'], 'wheels', 12.0, kind='bought')]
    cx, cz, cy = CASE; y0 = -PL_IN; z0 = CASE_Z0
    case = W.box(-cx / 2, cx / 2, y0, y0 + cy, z0, z0 + cz) - W.box(-cx / 2 + 1.2, cx / 2 - 1.2, y0 + S.HOLDER_FLOOR, y0 + cy + 1, z0 + 4, z0 + cz - 4)
    it += [It('battery_case', case, C['holder'], 'body', 14.0, source='[E] 2 x 18650 case, back against the spine, two straps', kind='bought'),
           It('cells', W.union([W.zcyl(x, y0 + 10.2, 9.2, z0 + 6.25, z0 + 71.25) for x in (-10.0, 10.0)]), C['cell'], 'body', 92.0, source='[E] 18650 ~46 g each', kind='bought')]
    e0, g = ESP_X0, S.ESP_GAP
    esp = ob(g, g + S.ESP[2], e0, -e0, ESP_Z0, ESP_Z0 + S.ESP[1])
    esp += ob(g - 3.1, g, e0 - 0.5, e0 + 25.5, ESP_ZC - 9, ESP_ZC + 9) + ob(g - 3.0, g, -e0 - 5.6, -e0 + 0.6, ESP_ZC - 3.9, ESP_ZC + 3.9)
    for zr in (ESP_Z0 + 1.27, ESP_Z0 + S.ESP[1] - 1.27):
        esp += ob(g + S.ESP[2], g + S.ESP[2] + 2.5, e0 + 3.35, -e0 - 3.35, zr - 1.27, zr + 1.27) + ob(g + S.ESP[2] + 2.5, g + S.ESP[2] + 8.5, e0 + 3.35, -e0 - 3.35, zr - 0.4, zr + 0.4)
    p = S.IMU_POST
    imu = ob(p, p + S.IMU[2], -S.IMU[0] / 2, S.IMU[0] / 2, IMU_Z0, IMU_Z0 + S.IMU[1]) + ob(p + S.IMU[2], p + S.IMU[2] + 1.0, -2, 2, IMU_Z0 + 6, IMU_Z0 + 10)
    imu += ob(p + S.IMU[2], p + S.IMU[2] + 8.5, -10.2, 10.2, IMU_Z0 + S.IMU[1] - 2.6, IMU_Z0 + S.IMU[1])
    it += [It('esp32', esp, C['chip'], 'body', 10.0, source='[E] spine outer face, four pads, two ties', kind='board'),
           It('imu', imu, C['pcb_blue'], 'body', 2.5, source='[E] spine outer face, two pegs, one tie', kind='board')]
    front = (0.0, -PL_IN + cy + 2.5, z0 + cz / 2)                    # the small boards ride on the front of the battery case
    for n, m, pt, src in (('small_boards', 14.5, front, '[E] BMS, MX1508, Mini360, switch, junction board: foam tape or ties on the case front'),
                          ('wires', 16.0, (0, 0, 80), '[E] wire, jumpers, connectors'), ('straps', 4.0, (0, 0, 100), '[E] two hook-and-loop straps'),
                          ('zip_ties', 1.0, (0, -14, 100), '[E] 3 x 2.5 mm ties'), ('fuse', 1.0, front, '[E] PTC fuse')):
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
    L = ['# Stage 1, snap-together body: design check', '',
         'Generated by `snap.py`. Not printed, not built. Motor sizes are from the Adafruit 3777 drawing [D]; the battery case, boards and masses are estimates [E].', '']
    L += ['## 1. Mass', '', '| Part | Kind | Mass (g) | Source |', '|---|---|---|---|']
    groups = {}
    for i in its:
        key = i.name.rsplit('_', 1)[0] if i.name.rsplit('_', 1)[-1].isdigit() else i.name
        g = groups.setdefault(key, [0.0, 0, i]); g[0] += mass(i); g[1] += 1
    for key, (m, n, i) in groups.items():
        L += [f'| {key}{" x " + str(n) if n > 1 else ""} | {i.kind} | {m:.1f} | {i.source or "printed PLA, 90 % of solid [E]"} |']
    pm = sum(mass(i) for i in its if i.kind == 'printed')
    L += [f'| **Total** | | **{M * 1e3:.0f}** | printed {pm:.0f} g (flat-plate body: 76 g, clamshell: 98 g) |', '']
    # ---- balance
    h = cb[2]; Iax = Ib[1, 1] + Mb * (cb[0] ** 2 + cb[2] ** 2); tau = np.sqrt(Iax / (Mb * 9.81 * h))
    lean = np.degrees(np.arcsin(min(1, 0.08 / (Mb * 9.81 * h))))
    L += ['## 2. Balance', '', f'- Body {Mb * 1e3:.0f} g, centre of mass {cb[0] * 1e3:+.1f} mm fore-aft, {cb[1] * 1e3:+.1f} mm sideways, '
          f'**{h * 1e3:.1f} mm above the axle** (flat-plate: 83.8, clamshell: 85.4). Wheels and shaft {Mw * 1e3:.0f} g.',
          f'- Pitch inertia about the axle {Iax:.2e} kg m2, fall time constant {tau * 1e3:.0f} ms (clamshell: 116 ms).',
          f'- Steady lean one motor can hold: {lean:.0f} deg (flat-plate: 20, clamshell: 18).', '']
    chk('CoM on the axle fore-aft', abs(cb[0] * 1e3) <= 2.0, f'{cb[0] * 1e3:+.1f} mm (limit 2 mm)')
    chk('CoM sideways within 3 mm of the centre', abs(cb[1] * 1e3) <= 3.0, f'{cb[1] * 1e3:+.1f} mm')
    chk('CoM no higher than 5 mm above the clamshell design', h * 1e3 <= 90.4, f'{h * 1e3:.1f} mm above the axle')
    # ---- falls
    sb = [i.solid for i in body if i.solid is not None]
    xp = max(np.abs(W.mesh_np(i.solid)[0][:, 0]).max() for i in body if i.kind == 'printed')
    xb = max(np.abs(W.mesh_np(i.solid)[0][:, 0]).max() for i in body if i.kind != 'printed' and i.solid is not None)
    L += ['## 3. Falls', '', f'- There are no crash arms, and the body is narrower fore-aft ({2 * xp:.0f} mm) than the wheels ({2 * R:.0f} mm), so a fall goes all the way down: '
          f'it ends lying on the wheels and the edge of the spine behind the ESP32. Nothing stops it part-way, so it cannot get back up on its own.',
          f'- The spine edges stand {xp - xb:.1f} mm further out than any board or the battery case, so with the USB cable unplugged a board does not take the hit. '
          'Catch it by hand or run it over carpet until it balances.']
    chk('Fore-aft, the spine stands proud of every board', xp - xb >= 3.0, f'spine +-{xp:.1f} mm, boards and case +-{xb:.1f} mm')
    above = [i for i in body if S.com(i)[2] > CASE_Z0 and i.kind != 'printed']
    m_top = sum(mass(i) for i in above) * 1e-3; z_top = sum(mass(i) * S.com(i)[2] for i in above) / (m_top * 1e3)
    zs = CASE_Z0 - 1.0
    wsec = 2 * LOW_X; Zs = wsec * PL_T ** 2 / 6; Fs = m_top * 9.81 * 5; sg = Fs * (z_top - zs) / Zs
    L += [f'- Sideways the spine is only {PL_T} mm thick. With 5 g sideways on the {m_top * 1e3:.0f} g above the motor (centre at z {z_top:.0f}): {Fs:.1f} N, {sg:.1f} MPa at z {zs:.0f} '
          f'({wsec:.0f} x {PL_T} mm section), safety factor {S.S_ALONG / sg:.1f}. A hard sideways fall is not modelled.', '']
    chk('Spine sideways, 5 g: safety factor >= 2', S.S_ALONG / sg >= 2.0, f'{S.S_ALONG / sg:.1f}')
    # ---- clashes
    solids = [i for i in its if i.solid is not None]
    allowed = [{'tyre_l', 'rim_l'}, {'tyre_r', 'rim_r'}, {'battery_case', 'cells'}, {'imu', 'spine'}]
    cl = []
    for a in range(len(solids)):
        for b in range(a + 1, len(solids)):
            A_, B_ = solids[a], solids[b]; pair = {A_.name, B_.name}
            if 'tt_shaft' in pair or pair in allowed or pair == {'cheek', 'tt_gearbox'}:
                continue
            v = (A_.solid ^ B_.solid).volume()
            if v > 0.5:
                cl.append(f'{A_.name} x {B_.name} {v:.1f} mm3')
    byname = {i.name: i for i in its}
    pegs_only = (cheek() ^ W.box(-30, 30, -PL_IN + 0.3, PL_IN - 0.05, -30, 80))
    gbsolid = W.box(-GB_W / 2, GB_W / 2, -GB_T / 2, GB_T / 2, -GB_FRONT, GB_LEN - GB_FRONT) - W.union([W.ycyl(x, z, HOLE_D / 2, -20, 20) for x, z in HOLES])
    vpeg = (pegs_only ^ gbsolid).volume(); vface = (W.xz_prism(motor_cuts(rrect(-LOW_X, LOW_X, LOW_Z0, LEDGE), True), PL_IN, PL_OUT) ^ byname['tt_gearbox'].solid).volume()
    L += ['## 4. Clearances', '', 'Every pair of solids (plates, rungs, motor, wheels, battery case, boards) checked for overlap above 0.5 mm3: ' + ('**none**.' if not cl else '; '.join(cl) + '.'),
          f'- **Pegs in the motor holes**: {2 * PEG_R} mm pegs in {HOLE_D} mm holes, {vpeg:.2f} mm3 of overlap with the gearbox. The cheek plate itself overlaps the motor by {vface:.2f} mm3 '
          f'(the gearbox pin sits in its {2 * NUB_R} mm hole).']
    chk('No clashes (incl. boards and battery case)', not cl, f'{len(cl)} overlapping pairs')
    chk('Pegs and pin hole clear the gearbox', vpeg < 0.05 and vface < 0.05, f'pegs {vpeg:.2f} mm3, plate {vface:.2f} mm3')
    env = W.union([W.ycyl(0, 0, R, *sorted((s * S.WHEEL_IN, s * (S.WHEEL_IN + W.W_WHEEL))), 96) for s in (1, -1)])
    gaps = sorted(((i.name, i.solid.min_gap(env, 10.0)) for i in solids if i.group == 'body'), key=lambda kv: kv[1])
    L += ['- **Wheels through a full turn** (inner faces 13.0 mm from the centre): nearest parts ' + ', '.join(f'{n} {g:.2f} mm' for n, g in gaps[:4]) + '.']
    chk('Wheel sweep clearance >= 1.0 mm', gaps[0][1] >= 1.0, f'{gaps[0][0]} {gaps[0][1]:.2f} mm')
    mot = byname['tt_gearbox'].solid + byname['tt_can'].solid
    rg = min(byname['rung_0'].solid.min_gap(mot, 10.0), byname['rung_1'].solid.min_gap(mot, 10.0))
    L += [f'- **Rungs to the motor**: {rg:.2f} mm. **Can band in the plate windows**: band {BAND[0]} mm wide in a {2 * WIN[0]} mm window.']
    chk('Rungs clear the gearbox and can by >= 1 mm', rg >= 1.0, f'{rg:.2f} mm')
    g = S.ESP_GAP
    others = W.union([i.solid for i in solids if i.group == 'body' and i.name != 'esp32'])
    usb = ob(g - 1.5 - 4.0, g - 1.5 + 4.0, -ESP_X0 + 0.7, -ESP_X0 + 31, ESP_ZC - 5.5, ESP_ZC + 5.5)
    d = usb.min_gap(others, 10.0)
    L += [f'- **USB plug** (11 x 8 mm overmould, 30 mm long, pointing forward): nearest part {d:.1f} mm away.', '']
    chk('Access: USB plug', d > 0.2, f'{d:.1f} mm')
    # ---- the snap joints
    Lb = ARM_L + PL_T + 0.2                                           # arm root to latch face
    strain = 1.5 * ARM_H * BARB / Lb ** 2
    force = 3 * S.E_PLA * (RUNG_T * ARM_H ** 3 / 12) * BARB / Lb ** 3
    hold = BARB - 2 * SLOT_PLAY                                       # worst case: tab hard against the far side of the slot
    xplay = 2 * SLOT_PLAY + (HOLE_D / 2 - PEG_R)                      # spine to shelf, shelf to cheek, cheek peg in its hole
    tongue = TAB_H - ARM_H - ARM_GAP
    L += ['## 5. Snap joints', '', f'- **Rungs**: each end is a {tongue:.1f} mm tongue plus a spring arm {ARM_H} mm deep and {Lb:.1f} mm long from its root to the latch. '
          f'Pushing it through the slot bends the arm {BARB} mm: {strain * 100:.1f} % strain at the root (PLA takes about 2 %), {force:.1f} N per arm. '
          f'The arm bends in the plane of its layers. Once through, the latch overlaps the plate by at least {hold:.2f} mm. To take it apart, squeeze the arm tip towards the tongue.',
          f'- **Between the plates** the rungs are {2 * PL_IN:.1f} mm long, the gearbox {GB_T} mm [D]: {2 * Y_PLAY:.1f} mm of play, so a gearbox up to {2 * PL_IN:.1f} mm fits. The plates can '
          f'slide {0.2:.1f} mm on the rungs, which leaves at least {S.WHEEL_IN - PL_OUT - 0.2:.2f} mm to a wheel.',
          f'- **Motor**: held in x and z by the two cheek pegs, {PEG_L} mm into the holes, and in y by the two plates. Motor stall torque 0.08 N m over the {HOLE_DX} mm between the pegs is '
          f'{0.08 / (HOLE_DX * 1e-3):.1f} N per peg; a {2 * PEG_R} mm peg sheared across its layers holds about {np.pi * PEG_R ** 2 * S.S_ACROSS:.0f} N.',
          f'- **Spine on the motor, fore-aft**: the rungs alone could lean like a parallelogram, so the shelf does this job: its {2 * SHELF_TAB:.0f} mm tabs sit in a slot in the spine and a notch in the '
          f'cheek with {SLOT_PLAY} mm each side. Worst-case play between spine and motor: +-{xplay:.2f} mm. Up-down the rungs\' {LEDGE - RUNG_Z0:.1f} mm shoulders do it.',
          f'- **Battery case**: stands on the shelf, the rungs and the cheek (z {LEDGE}), back against the spine, two straps round case and spine in the edge notches '
          f'(z {STRAPS[0][0]:.0f}-{STRAPS[0][1]:.0f} and {STRAPS[1][0]:.0f}-{STRAPS[1][1]:.0f}). The lower strap sits just below the ESP32, the upper one just above the IMU.',
          f'- **ESP32**: four pads, two 2.5 mm ties. **IMU**: {2 * IMU_PEG_R} mm pegs in its two holes, one tie. No screws anywhere.', '']
    chk('Snap arm strain <= 2 %', strain <= 0.02, f'{strain * 100:.1f} %')
    chk('Spine located fore-aft on the motor within 0.5 mm', xplay <= 0.5, f'+-{xplay:.2f} mm')
    chk('Latch overlap >= 0.5 mm and room to bend', hold >= 0.5 and ARM_GAP >= BARB + 0.5, f'overlap {hold:.2f} mm, gap {ARM_GAP} mm for {BARB} mm')
    chk('Peg shear: safety factor >= 5 at stall', np.pi * PEG_R ** 2 * S.S_ACROSS / (0.08 / (HOLE_DX * 1e-3)) >= 5, f'{np.pi * PEG_R ** 2 * S.S_ACROSS / (0.08 / (HOLE_DX * 1e-3)):.0f}')
    ok_fit = True; fit_txt = []
    for nm, pl in (('cheek', byname['cheek'].solid), ('spine', byname['spine'].solid)):
        for k in ('rung_0', 'rung_1', 'shelf'):
            v = (byname[k].solid ^ pl).volume(); ok_fit &= v < 0.01; fit_txt.append(f'{nm}/{k} {v:.3f}')
    chk('Rung and shelf tabs pass the slots with no overlap', ok_fit, ', '.join(fit_txt) + ' mm3')
    # ---- printed parts
    L += ['## 6. Printed parts', '', '| Part | Size in print pose x, y, z (mm) | Mass (g) | Orientation | Pieces |', '|---|---|---|---|---|']
    notes = []
    for n, (fn, rot, note, want) in PRINTED.items():
        m = fn(); p = S.print_pose(m, rot)
        v = W.mesh_np(p)[0]; sz = v.max(0) - v.min(0)
        ok = str(p.status()).endswith('NoError'); pieces = len(p.decompose())
        fits = sz[0] <= 246 and sz[1] <= 246
        L += [f'| {n} | {sz[0]:.0f} x {sz[1]:.0f} x {sz[2]:.1f} | {m.volume() / 1000 * W.PLA * FILL:.1f} | {note} | {pieces} |']
        path = os.path.join(OUT, 'print', n + '.stl'); W.to_stl(p, path, strict=True)
        deg, bad = W.stl_faults(path); cant = S.cantilevers(p); oh = S.overhangs(p, min_area=0.3)
        chk(f'{n}: valid, on the bed, fits', ok and pieces == want and abs(v[:, 2].min()) < 1e-6 and fits, f'{pieces} piece(s), {sz[0]:.0f} x {sz[1]:.0f} x {sz[2]:.1f} mm')
        chk(f'{n}: STL file closed, no zero-area or reversed faces', deg == 0 and bad == 0, f'{deg} zero-area, {bad} bad edges')
        chk(f'{n}: no floating cantilever (slicer rule)', not cant, 'none' if not cant else f'{len(cant)} region(s)')
        chk(f'{n}: nothing faces down', not oh, 'no overhangs' if not oh else f'{len(oh)} region(s), largest {max(o[0] for o in oh):.1f} mm2')
        notes += [f'- {n}: {o[0]:.1f} mm2 at z {o[1]:.1f}' for o in oh]
    L += ['', 'Down-facing surfaces off the bed: ' + ('none.' if not notes else ''), *notes, '',
          'Print settings: PLA, 0.2 mm layers, 4 walls, 5 top and bottom layers, 30 % infill, no supports, brim off.', '']
    v = np.vstack([W.mesh_np(i.solid)[0] for i in solids])
    L += ['## 7. Size', '', f'{v[:, 0].max() - v[:, 0].min():.0f} mm front to back, {v[:, 1].max() - v[:, 1].min():.0f} mm wide, {v[:, 2].max() + R:.0f} mm tall.', '',
          '## 8. Summary', '', '| Check | Result | Detail |', '|---|---|---|'] + [f'| {a} | {b} | {c} |' for a, b, c in RES] + ['']
    L = L[:4] + [f'**{sum(r[1] == "PASS" for r in RES)} PASS, {sum(r[1] == "FAIL" for r in RES)} FAIL** (table in section 8).', ''] + L[4:]
    open(os.path.join(OUT, 'design.md'), 'w').write('\n'.join(L))
    imu = S.com(byname['imu']) * 1e-3; cc = S.com(byname['battery_case']) * 1e-3
    json.dump(dict(body_mass=Mb, body_com=list(cb), body_inertia=Ib.tolist(), wheel_mass=Mw, wheel_inertia=Iw.tolist(), r_wheel=R * 1e-3,
                   wheel_in=S.WHEEL_IN * 1e-3, wheel_w=W.W_WHEEL * 1e-3, imu=list(imu),
                   battery=[float(cc[0]), float(cc[1]), float(cc[2]), CASE[0] / 2e3, CASE[2] / 2e3, CASE[1] / 2e3], rest_deg=90.0),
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
    for nm, cam in (('Left: battery case on the spine, cheek on the motor', (300, 400, 230)), ('Right: ESP32 and IMU on the back of the spine', (-300, -400, 230))):
        img = RP.render(posed(), {'h': (cam, RP.look(cam, (0, 0, 95)), 30)}, size=(1100, 900))['h']
        tiles.append(RP.label(img, nm, sz=22))
    def ex(i):
        n = i.name
        if n == 'cheek': return (0, 40, 0)
        if n in ('tyre_l', 'rim_l'): return (0, 85, 0)
        if n in ('battery_case', 'cells'): return (0, 55, 30)
        if n in ('spine',): return (0, -30, 0)
        if n in ('esp32', 'imu'): return (0, -60, 0)
        if n in ('tyre_r', 'rim_r'): return (0, -100, 0)
        if n.startswith('rung'): return (0, 0, 0)
        if n == 'shelf': return (0, 0, 12)
        return (0, 5, 0)
    cam = (460, 560, 330)
    img = RP.render(posed(shift=ex), {'h': (cam, RP.look(cam, (0, 0, 95)), 34)}, size=(1100, 900))['h']
    tiles.append(RP.label(img, 'Exploded: cheek, motor with the rungs and shelf, spine, boards', sz=22))
    bed = W.box(-128, 128, -128, 128, 0.5, 2.0); pr = [(RP.It('bed', None, (0.80, 0.82, 0.85)), bed)]
    for n, (dx, dy, rz) in (('spine', (-40, 0, 0)), ('cheek', (45, 40, 0)), ('rungs_shelf', (50, -55, 0))):
        fn, rot, _, _ = PRINTED[n]
        pr.append((RP.It(n, None, C['body'] if n == 'spine' else C['body2']), S.print_pose(fn(), rot).rotate([0, 0, rz]).translate([dx, dy, 2.0])))
    cam = (150, -230, 230)
    img = RP.render(pr, {'h': (cam, RP.look(cam, (0, 0, 5)), 44)}, size=(1100, 900))['h']
    tiles.append(RP.label(img, 'As printed: spine, cheek (pegs up), two rungs and the shelf', sz=22))
    sheet = Image.new('RGB', (2200, 1800), 'white')
    for n, im in enumerate(tiles):
        sheet.paste(im, ((n % 2) * 1100, (n // 2) * 900))
    sheet.save(os.path.join(OUT, 'render_snap.png'))

if __name__ == '__main__':
    its = analyse()
    if '--no-render' not in sys.argv:
        renders(its)
