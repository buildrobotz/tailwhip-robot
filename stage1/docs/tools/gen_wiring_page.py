"""One printable page (US Letter, landscape) with every stage 1 connection: milestone A, no wheel sensor.

    python docs/tools/gen_wiring_page.py        -> docs/wiring_page.pdf, .svg, .png

The circuit is the one in docs/electronics.md (wire ids W1..W27 are the same). This page only redraws it so it
can be followed with a soldering iron in one hand. Nothing here has been built."""
import os
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, Circle
import matplotlib.patheffects as pe

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, '..', 'wiring_page')
PW, PH = 279.4, 215.9                      # mm
COL = dict(red='#d02a1e', black='#111111', orange='#f08a00', violet='#7b3fb0', white='#ffffff', grey='#8a8a8a',
           yellow='#e6c200', blue='#1f5fd0')

# id: (from, to, colour, gauge, note)
WIRES = {
    'W1': ('Battery + (red lead)', 'BMS B+', 'red', '22', ''),
    'W2': ('Battery - (black lead)', 'BMS B-', 'black', '22', ''),
    'W3': ('Battery middle (link between cells)', 'BMS BM', 'orange', '26', ''),
    'W4': ('BMS P+', 'F1 fuse, lead 1', 'red', '22', ''),
    'W5': ('F1 fuse, lead 2', 'SW1 VIN', 'red', '22', ''),
    'W6': ('BMS P-', 'SW1 GND', 'black', '26', ''),
    'W7': ('SW1 VOUT', 'K2 pin 1 (+)', 'red', '22', ''),
    'W8': ('BMS P-', 'K2 pin 2 (-)', 'black', '22', ''),
    'W9': ('J1 centre (+)', 'BMS P+', 'red', '22', ''),
    'W10': ('J1 sleeve (-)', 'BMS P-', 'black', '22', ''),
    'W11': ('JB VB', 'MX1508 +', 'red', '22', ''),
    'W12': ('JB GND', 'MX1508 -', 'black', '22', ''),
    'W13': ('MX1508 +', 'Mini360 IN+', 'red', '26', ''),
    'W14': ('MX1508 -', 'Mini360 IN-', 'black', '26', ''),
    'W15': ('Mini360 OUT+', 'ESP32 5V (VIN)', 'red', '26', 'after 5.00 V is set'),
    'W16': ('Mini360 OUT-', 'ESP32 GND', 'black', '26', ''),
    'W17': ('JB VS', 'ESP32 VP (SVP, GPIO36)', 'violet', 'jumper', ''),
    'W18': ('ESP32 D25 (IO25)', 'MX1508 IN1', 'white', 'jumper', ''),
    'W19': ('ESP32 D26 (IO26)', 'MX1508 IN2', 'grey', 'jumper', ''),
    'W20': ('MX1508 MOTOR-A, pad 1', 'K1 pin 1', 'red', '22', ''),
    'W21': ('MX1508 MOTOR-A, pad 2', 'K1 pin 2', 'black', '22', ''),
    'W22': ('K1 pin 1', 'Motor tab 1', 'red', '22', ''),
    'W23': ('K1 pin 2', 'Motor tab 2', 'black', '22', ''),
    'W24': ('ESP32 3V3', 'GY-521 VCC', 'red', 'jumper', ''),
    'W25': ('ESP32 GND', 'GY-521 GND', 'black', 'jumper', ''),
    'W26': ('ESP32 D22 (IO22)', 'GY-521 SCL', 'yellow', 'jumper', ''),
    'W27': ('ESP32 D21 (IO21)', 'GY-521 SDA', 'blue', 'jumper', ''),
}
# id: (points, where the tag goes as a fraction index of the longest segment or an explicit (x, y))
ROUTES = {
    'W1': [(42, 186), (58, 186)], 'W3': [(42, 170), (58, 170)], 'W2': [(42, 154), (58, 154)],
    'W4': [(90, 182), (106, 182)], 'W5': [(120, 182), (138, 182)],
    'W9': [(94, 182), (94, 169), (101, 169)], 'W10': [(94, 146), (94, 162), (101, 162)],
    'W6': [(90, 146), (133, 146), (133, 164), (138, 164)],
    'W8': [(94, 146), (94, 142), (169, 142), (169, 168), (177, 168)],
    'W7': [(164, 182), (177, 182)],
    'W11': [(229, 184), (241, 184), (241, 134)], 'W12': [(229, 172), (233, 172), (233, 134)],
    'W17': [(110, 134), (110, 138.5), (199, 138.5), (199, 150)],
    'W15': [(140, 128), (120, 128)], 'W16': [(140, 120), (120, 120)],
    'W13': [(196, 128), (172, 128)], 'W14': [(196, 120), (172, 120)],
    'W18': [(120, 108), (196, 108)], 'W19': [(120, 100), (196, 100)],
    'W20': [(246, 116), (252, 116)], 'W21': [(246, 104), (252, 104)],
    'W22': [(260, 116), (265, 116)], 'W23': [(260, 104), (265, 104)],
    'W24': [(60, 122), (40, 122)], 'W25': [(60, 114), (40, 114)], 'W26': [(60, 106), (40, 106)], 'W27': [(60, 98), (40, 98)],
}
TAGS = {'W9': (94, 175.5), 'W10': (94, 155), 'W6': (116, 146), 'W8': (140, 142), 'W11': (241, 160), 'W12': (233, 153),
        'W17': (150, 138.5), 'W18': (156, 108), 'W19': (156, 100), 'W20': (249, 119.3), 'W21': (249, 100.7),
        'W22': (262.5, 119.3), 'W23': (262.5, 100.7)}
DOTS = [(94, 182), (94, 146)]

# name: (x0, y0, w, h, title, subtitle lines, pins [(side, pos, label)])
BLOCKS = {
    'bat': (10, 146, 32, 48, 'BATTERY', ['2 x 18650 in', 'the case'], [('R', 186, '+'), ('R', 170, 'MID'), ('R', 154, '-')]),
    'bms': (58, 140, 32, 54, 'U3  2S BMS', [], [('L', 186, 'B+'), ('L', 170, 'BM'), ('L', 154, 'B-'), ('R', 182, 'P+'), ('R', 146, 'P-')]),
    'f1': (106, 177.5, 14, 9, 'F1', ['PTC 3 A'], []),
    'j1': (101, 157.5, 27.5, 15, 'J1 charge jack', ['8.4 V charger only'], [('L', 169, '+'), ('L', 162, '-')]),
    'sw': (138, 156, 26, 34, 'SW1', ['power', 'switch'], [('L', 182, 'VIN'), ('L', 164, 'GND'), ('R', 182, 'VOUT')]),
    'k2': (177, 162, 13, 26, 'K2', ['plug'], [('L', 182, '1'), ('L', 168, '2')]),
    'jb': (190, 150, 39, 42, 'JB junction board', ['R1 100k: VB to VS', 'R2 33k + C2 100 nF:', 'VS to GND'],
           [('R', 184, 'VB'), ('R', 172, 'GND'), ('B', 199, 'VS')]),
    'imu': (10, 90, 30, 40, 'U6  GY-521', ['IMU. Other four', 'pins: not used'], [('R', 122, 'VCC'), ('R', 114, 'GND'), ('R', 106, 'SCL'), ('R', 98, 'SDA')]),
    'esp': (60, 84, 60, 50, 'U5  ESP32 DevKit', ['Wire by the label printed on the', 'board. D25 may read IO25, VP may', 'read SVP, 5V may read VIN.'],
            [('L', 122, '3V3'), ('L', 114, 'GND'), ('L', 106, 'D22'), ('L', 98, 'D21'),
             ('R', 128, '5V'), ('R', 120, 'GND'), ('R', 108, 'D25'), ('R', 100, 'D26'), ('T', 110, 'VP')]),
    'buck': (140, 113, 32, 21, 'U1 Mini360', ['SET 5.00 V FIRST'], [('L', 128, 'OUT+'), ('L', 120, 'OUT-'), ('R', 128, 'IN+'), ('R', 120, 'IN-')]),
    'mx': (196, 84, 50, 50, 'U4  MX1508', ['C1 470 uF on + and -', '(stripe to -)', 'R3, R4 100k:', 'IN1, IN2 to -'],
           [('L', 128, '+'), ('L', 120, '-'), ('L', 108, 'IN1'), ('L', 100, 'IN2'), ('T', 241, '+'), ('T', 233, '-'), ('R', 116, 'A'), ('R', 104, 'A')]),
    'k1': (252, 98, 8, 24, 'K1', [], []),
    'm1': (265, 92, 9.5, 36, 'M1', [], []),
}
STEPS = [
    ('0', 'ESP32 alone on USB', '3V3: 3.3 V. 5V pin 4.6-4.8 V: fine. 5.0 V: never USB with SW1 on.'),
    ('1', 'Each cell, out of the case', '3.0-4.2 V, within 0.05 V of each other.'),
    ('2', 'W1, W2, W3 to the BMS', 'B+ to B- = both cells. P+ to P- the same (0 V: plug the charger in 1 s).'),
    ('3', 'F1, SW1, J1, K2 housing (W4-W10). K2 unplugged', 'Switch on: pack voltage at K2, pin 1 positive. Switch off: 0 V.'),
    ('4', 'JB, MX1508, Mini360 (W11-W14). Ohms across K2, JB side', 'Climbs to kilohms. Under 100 ohm is a short: stop.'),
    ('5', 'Plug K2, switch on', 'MX1508 + to -: pack. VS: 0.248 x pack. Now set the Mini360 to 5.00 V.'),
    ('6', 'W15-W19, W24-W27 onto the ESP32. Motor unplugged', '5V pin 5.0 V, 3V3 3.3 V. Serial show: tilt forward, pitch must go POSITIVE.'),
    ('7', 'Plug K1, wheels off the ground (USB rule: step 0)', 'motor 0.3 1000: wheels turn 1 s. Wrong way: dir -1, save.'),
]

def draw():
    fig = plt.figure(figsize=(PW / 25.4, PH / 25.4))
    ax = fig.add_axes([0, 0, 1, 1]); ax.set_xlim(0, PW); ax.set_ylim(0, PH); ax.axis('off')
    T = lambda x, y, s, **k: ax.text(x, y, s, **{**dict(ha='left', va='center', fontsize=7, color='#111', family='DejaVu Sans'), **k})
    T(10, 207.5, 'Tailwhip stage 1: every connection on one page', fontsize=15, weight='bold')
    T(10, 200.6, 'Milestone A (balance on the IMU). Wire ids match docs/electronics.md. Thick line = 22 AWG, thin = 26 AWG, dashed = Dupont jumper. '
      'Solder in the order of the wire list; test in the order of the checklist.', fontsize=7.2, color='#444')
    T(PW - 10, 207.5, 'tailwhip.buildrobotz.com/stage1', fontsize=8, ha='right', color='#666')
    # wires first, blocks on top
    for wid, pts in ROUTES.items():
        f, t, c, g, _ = WIRES[wid]
        lw = 2.4 if g == '22' else 1.3
        ls = (0, (4, 1.6)) if g == 'jumper' else 'solid'
        xs, ys = zip(*pts)
        ln, = ax.plot(xs, ys, color=COL[c], lw=lw, ls=ls, solid_capstyle='round', solid_joinstyle='round', zorder=2)
        if c in ('white', 'yellow'):
            ln.set_path_effects([pe.Stroke(linewidth=lw + 1.3, foreground='#333'), pe.Normal()])
        if wid in TAGS:
            tx, ty = TAGS[wid]
        else:
            tx, ty = (pts[0][0] + pts[1][0]) / 2, pts[0][1]
        ax.text(tx, ty, wid, ha='center', va='center', fontsize=5.8, weight='bold', color='#111', zorder=6,
                bbox=dict(boxstyle='round,pad=0.18', fc='white', ec='#555', lw=0.4))
    for x, y in DOTS:
        ax.add_patch(Circle((x, y), 1.1, fc='#111', ec='none', zorder=5))
    for key, (x, y, w, h, title, sub, pins) in BLOCKS.items():
        ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle='round,pad=0,rounding_size=1.6', fc='#f4f1ea', ec='#222', lw=1.0, zorder=3))
        small = key in ('f1', 'k1', 'm1', 'k2')
        if key in ('k1', 'm1'):
            T(x + w / 2, y + h / 2, title + ('\nplug' if key == 'k1' else '\nmotor'), ha='center', fontsize=6.2, weight='bold', zorder=4, linespacing=1.3)
        else:
            cy = y + h - (3.2 if not small else 2.8)
            T(x + w / 2 + (2.5 if key == 'j1' else 0), cy, title, ha='center', fontsize=(6.6 if key == 'j1' else 7.4) if not small else 6.4, weight='bold', zorder=4)
            mid = key in ('esp', 'mx', 'jb', 'bms', 'bat', 'imu', 'sw')
            for i, s in enumerate(sub):
                yy = cy - 3.6 - 3.0 * i if not mid else y + h / 2 + 1.5 * (len(sub) - 1) - 3.0 * i - (5 if key in ('esp',) else 0)
                xx = x + w / 2 + (4 if key == 'mx' else -3 if key in ('bat', 'imu') else 0)
                if key == 'jb': yy -= 6
                if key == 'sw': yy -= 9
                if key == 'buck': yy = y + 3.0
                if key == 'j1': xx += 2.5
                T(xx, yy, s, ha='center', fontsize=5.7, color='#b00020' if 'SET' in s else '#444', weight='bold' if 'SET' in s else 'normal', zorder=4)
        for side, pos, lab in pins:
            if side in 'LR':
                px = x if side == 'L' else x + w
                ax.add_patch(Circle((px, pos), 0.9, fc='white', ec='#222', lw=0.7, zorder=5))
                T(px + (1.8 if side == 'L' else -1.8), pos, lab, ha='left' if side == 'L' else 'right', fontsize=6.2, weight='bold', zorder=4)
            else:
                py = y + h if side == 'T' else y
                ax.add_patch(Circle((pos, py), 0.9, fc='white', ec='#222', lw=0.7, zorder=5))
                T(pos, py + (-2.6 if side == 'T' else 2.6), lab, ha='center', fontsize=6.2, weight='bold', zorder=4)
    T(269.7, 88.5, 'C3 100 nF\nacross the\nmotor tabs', ha='center', fontsize=5.3, color='#444', linespacing=1.2)
    T(20, 142.5, 'MID = the metal link that\njoins the two cells', ha='center', fontsize=5.3, color='#444', linespacing=1.2, va='center')
    T(113, 190.5, 'in heat-shrink', ha='center', fontsize=5.3, color='#444')
    T(250, 196, 'K2 unplugged = every board is off the battery', ha='center', fontsize=5.6, color='#444', linespacing=1.2)
    T(259, 150, 'battery rail\n6.0-8.4 V', ha='center', fontsize=5.6, color='#444', linespacing=1.2)
    # ---- wire list, two columns
    ax.plot([8, PW - 8], [79.5, 79.5], color='#999', lw=0.5)
    T(10, 75.5, 'Wire list', fontsize=9, weight='bold')
    ids = list(WIRES); half = 14
    for col, chunk in enumerate((ids[:half], ids[half:])):
        x0 = 10 + col * 91
        for cx, hd in ((0, 'Wire'), (11, 'From'), (47, 'To'), (73, 'Colour')):
            T(x0 + cx, 70.6, hd, fontsize=6.2, weight='bold', color='#555')
        for r, wid in enumerate(chunk):
            f, t, c, g, note = WIRES[wid]; yy = 66.2 - r * 4.25
            if r % 2 == 0:
                ax.add_patch(plt.Rectangle((x0 - 1, yy - 2.1), 89, 4.25, fc='#f1f1ee', ec='none', zorder=0))
            ax.add_patch(plt.Rectangle((x0 - 0.4, yy - 1.3), 2.6, 2.6, fc='white', ec='#111', lw=0.5))   # tick box
            T(x0 + 3.2, yy, wid, fontsize=6.2, weight='bold')
            T(x0 + 11, yy, f, fontsize=5.9); T(x0 + 47, yy, t, fontsize=5.9)
            ax.plot([x0 + 73, x0 + 76.2], [yy, yy], color=COL[c], lw=2.4, solid_capstyle='butt',
                    path_effects=[pe.Stroke(linewidth=3.2, foreground='#333'), pe.Normal()] if c in ('white', 'yellow') else None)
            T(x0 + 77.2, yy, f'{c} {g}', fontsize=5.6)
    T(101, 9.6, 'No wire: K2 header on JB (pin 1 = VB, pin 2 = GND); C1 on MX1508 + and -; R3, R4 under it; C3 on the motor tabs; R1, R2, C2 on JB.', fontsize=5.6, color='#444')
    # ---- checklist
    x0 = 194
    T(x0, 75.5, 'Power-up checklist (stop if a reading is wrong)', fontsize=7.6, weight='bold')
    yy = 70.4
    for n, what, expect in STEPS:
        ax.add_patch(plt.Rectangle((x0 - 0.4, yy - 1.3), 2.6, 2.6, fc='white', ec='#111', lw=0.5))
        T(x0 + 3.4, yy, f'{n}  {what}', fontsize=5.9, weight='bold')
        T(x0 + 6.1, yy - 3.1, expect, fontsize=5.5, color='#333')
        yy -= 7.45
    T(10, 4.6, 'Snap-together body: ESP32 and GY-521 go on the back of the spine; BMS, fuse, switch, JB, MX1508 and Mini360 ride on the battery case. '
      'Designed and simulated, not built: check every step with a meter. Never short the cells.', fontsize=5.8, color='#444')
    for ext in ('pdf', 'svg', 'png'):
        fig.savefig(f'{OUT}.{ext}', dpi=200)
    print('wrote', os.path.normpath(OUT) + '.{pdf,svg,png}')

if __name__ == '__main__':
    draw()
