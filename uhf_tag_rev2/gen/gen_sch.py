#!/usr/bin/env python3
"""Builds uhf_tag_rev2.kicad_sch from gen/design.py (parts + nets) and the placement below.
Run with any Python 3:  python gen/gen_sch.py

Layout: one A2 sheet, signal flow left to right in framed blocks
  1 RF input -> 2 detector + bias          (top row)
  3 backscatter switch, 4 MOD buffer       (middle row)
  5 video amplifier -> 6 AGC               (bottom row)
  7 core board sockets, power, mechanical  (right column)
Connections: pins of one net that sit on one horizontal or vertical line are joined by a wire that
carries the net label; every other pin gets a short stub with the label (or a GND symbol). Labels are
local labels, so KiCad names the nets "/NAME" (GND stays "GND"); gen_pcb.py uses the same names and
gen/check_netlist.py compares an exported netlist with the table.
"""
import os, sys, math, uuid
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import design, sx
from sx import Q, f, f1
PRJ = os.path.dirname(HERE)
KSYM = os.environ.get('KICAD10_SYMBOL_DIR') or os.path.expandvars(r'%LOCALAPPDATA%/Programs/KiCad/10.0/share/kicad/symbols')

def uid(*key):
    return str(uuid.uuid5(uuid.NAMESPACE_DNS, 'uhf_tag_rev2/sch/' + '/'.join(str(k) for k in key)))

# ---------------- placement: ref -> (x, y, rot) or for multi-unit {unit: (x, y, rot)}; 1.27 mm grid ----------------
PLACE = {
 # 1 RF input
 'J4': (35.56, 66.04, 180), 'Lm1': (58.42, 66.04, 90), 'Cm1': (72.39, 69.85, 0), 'Lm2': (86.36, 66.04, 90),
 # 2 detector + bias
 'Cd1': (165.1, 69.85, 0), 'Cc1': (180.34, 66.04, 90), 'Ld1': (203.2, 66.04, 90), 'D1': (228.6, 66.04, 0),
 'Cb1': (246.38, 72.39, 0), 'C2': (256.54, 67.31, 0), 'R1': (271.78, 67.31, 0),
 'Rb1': (302.26, 62.23, 0), 'D2': (330.2, 71.12, 0), 'D4': (375.92, 71.12, 0),
 # 3 backscatter switch
 'C1': (66.04, 162.56, 90), 'Rv2': (66.04, 170.18, 90), 'Rv1': (66.04, 177.8, 90), 'U1': (99.06, 170.18, 0),
 'Ropen1': (132.08, 162.56, 90), 'C_rf1': (132.08, 170.18, 90),
 # 4 MOD buffer
 'Rmod1': (236.22, 162.56, 270), 'R2': (251.46, 158.75, 0),
 'U2': {2: (279.4, 162.56, 0), 1: (279.4, 187.96, 0), 3: (332.74, 172.72, 0)}, 'C3': (373.38, 172.72, 0),
 'TP5': (388.62, 170.18, 0),
 # 5 video amplifier
 'TP1': (40.64, 251.46, 0), 'R3': (53.34, 264.16, 90), 'U3': (88.9, 266.7, 0), 'R5': (60.96, 292.1, 0),
 'R4': (88.9, 293.37, 270), 'C5': (88.9, 307.34, 270), 'C4': (187.96, 292.1, 0),
 'Ramp1': (124.46, 266.7, 90), 'TP2': (138.43, 266.7, 0), 'Rdet1': (152.4, 266.7, 90),
 # 6 AGC
 'R7': (273.05, 266.7, 90), 'D3': (294.64, 266.7, 180), 'C6': (307.34, 270.51, 0), 'R10': (317.5, 270.51, 0),
 'TP4': (322.58, 266.7, 0), 'R8': (334.01, 266.7, 90), 'Q1': (355.6, 266.7, 0), 'Ragc1': (358.14, 250.19, 180),
 # 7 core board, power, mechanical
 'J1': (469.9, 116.84, 0), 'J2': (533.4, 116.84, 0),
 'U4': (502.92, 297.18, 0), 'R9': (530.86, 294.64, 0), 'R6': (543.56, 294.64, 0), 'C8': (556.26, 294.64, 0), 'J5': (469.9, 180.34, 0),
 'Lv1': (469.9, 217.17, 90), 'C7': (495.3, 223.52, 0), 'TP3': (469.9, 257.81, 0),
 'TP6': (469.9, 275.59, 0), 'TP7': (482.6, 275.59, 0), 'TP8': (495.3, 275.59, 0), 'TP9': (508.0, 275.59, 0),
 'H1': (495.3, 257.81, 0), 'H2': (508.0, 257.81, 0), 'H3': (520.7, 257.81, 0), 'H4': (533.4, 257.81, 0),
}
FLAGS = [('P3V3', 519.43, 218.44), ('GND', 541.02, 218.44), ('P3V3_J', 556.26, 218.44)]
BLOCKS = [  # x0, y0, x1, y1, title, notes
 (20, 32, 130, 105, '1  RF INPUT', [
     'Edge SMA for an external 50 ohm antenna on coax.',
     '50 ohm grounded CPW: 1.5 mm wide, 0.25 mm gaps, 1.6 mm FR-4.',
     'Lm1 / Cm1 / Lm2: 0R / DNP / 0R until tuned on a VNA.']),
 (140, 32, 420, 105, '2  DETECTOR + BIAS', [
     'BAT54S voltage doubler D1. L-match from 50 ohm: shunt Cd1, series Cc1 (+ Ld1 if the tracks are too short).',
     'Bias: D2 (two diodes, 21 uA through Rb1) holds DET_A at 2 x Vf; D1 idles at 9 uA through R1. D4 carries the current at large signal.',
     'Zero-bias diode instead (SMS7630-005LF): Rb1, D2, D4, Cd1 out, Cb1 = 0R, Cc1 100 pF, Ld1 33 nH, C2 22 pF, R1 39k.']),
 (20, 120, 200, 215, '3  BACKSCATTER SWITCH', [
     'Pin wiring as on the rev1 PCB.',
     'MOD high: V2 high, J1-J2 = open (receive / idle).   MOD low: V1 high, J1-J3 = 100 pF to GND (reflect).']),
 (210, 120, 420, 215, '4  MOD BUFFER', [
     'Both gates used: PA8 only sees a CMOS input behind 1k. R2 keeps the switch open with no core board.']),
 (20, 225, 240, 330, '5  VIDEO AMPLIFIER', [
     'G = 1 + R4/R5 = 11 (R4 = 100k, fitted 2026-11-22; 39k = G 4.9).',
     'C5 2pF compensates the input capacitance. Bypass: Ramp1 and R7 out, wire TP1 to TP2.']),
 (250, 225, 420, 330, '6  AGC', [
     'Slow shunt load on DET_RAW: keeps DET_OUT below clipping at high power (starts at 1.2 V).',
     'Fed from DET_OUT. Attack about 100 us (R7 100R), release about 10 ms. Remove R7 to disable.']),
 (430, 32, 575, 312, '7  CORE BOARD, POWER, MECHANICAL', [
     'J1 / J2: 1x20 sockets for the DevEBox STM32G431C (pin 1 = USB end).',
     'DET_IN -> PA1, MOD <- PA8, console on PA9 / PA10 (J5).',
     '3V3 from the core board through Lv1; grounds joined directly.',
     'U4: W25Q64 or W25Q128 SPI flash for logging, under the core board (SPI1: PA4 CS, PA5 SCK, PA6 MISO, PA7 MOSI).']),
]
# reference / value text offsets where the default position collides with pins or labels
TEXT_POS = {('U3', 1): (5.08, -7.62, 5.08, 7.62), ('Q1', 1): (6.35, -1.27, 6.35, 1.27), ('U2', 3): (6.35, -1.27, 6.35, 1.27),
            ('D3', 1): (-2.54, -3.2, -3.81, 3.4)}
GND_STUB = {('D2', '2'): 12.7, ('J5', '1'): 15.24, ('J1', '3'): 15.24, ('J2', '4'): 15.24}       # longer ground stub where the pin below carries a label
PIN_NOTES = {'J1': design.CORE_L_NAMES, 'J2': design.CORE_R_NAMES,
             'J5': ['GND', 'PA9 (MCU TX)', 'PA10 (MCU RX)']}

# ---------------- library symbols ----------------
_libcache = {}
def lib_symbol(lib_id):
    """Returns the symbol s-expression renamed to 'Lib:Name' (parents of 'extends' are flattened)."""
    lib, name = lib_id.split(':')
    path = os.path.join(PRJ, 'uhf_tag_rev2.kicad_sym') if lib == 'uhf_tag_rev2' else os.path.join(KSYM, lib + '.kicad_sym')
    if path not in _libcache:
        _libcache[path] = sx.parse(open(path, encoding='utf8').read())
    syms = {s[1]: s for s in f(_libcache[path], 'symbol')}
    s = syms[name]
    ext = f1(s, 'extends')
    if ext:
        parent = syms[ext[1]]
        out = [e for e in parent if not (isinstance(e, list) and e[0] == 'property')]
        props = {p[1]: p for p in f(parent, 'property')}
        props.update({p[1]: p for p in f(s, 'property')})
        out = out[:2] + [e for e in out[2:] if not (isinstance(e, list) and e[0] == 'symbol')] + list(props.values()) + \
              [e for e in out[2:] if isinstance(e, list) and e[0] == 'symbol']
        for e in out:
            if isinstance(e, list) and e[0] == 'symbol':
                e[1] = Q(e[1].replace(ext[1], name, 1))
        s = out
    else:
        s = list(s)
    s = [s[0], Q(lib_id)] + s[2:]
    return s, name

def pins_of(symdef, name, unit):
    out = {}
    for sub in f(symdef, 'symbol'):
        u = int(sub[1][len(name) + 1:].split('_')[0])
        if u in (0, unit):
            for p in f(sub, 'pin'):
                a = f1(p, 'at')
                out[str(f1(p, 'number')[1])] = (float(a[1]), float(a[2]), float(a[3]) if len(a) > 3 else 0.0)
    return out

def xform(x, y, rot):
    xs, ys = x, -y
    t = math.radians(rot)
    return (round(xs * math.cos(t) + ys * math.sin(t), 4), round(-xs * math.sin(t) + ys * math.cos(t), 4))

def main():
    items = []
    libsyms = {}
    pinpos = {}         # (ref, pin) -> (x, y, outward dx, dy)

    def prop(name, val, x, y, hide=False, ang=0, just=None):
        e = ['effects', ['font', ['size', 1.27, 1.27]]]
        if just:
            e.append(['justify', just])
        p = ['property', Q(name), Q(val), ['at', x, y, ang], ['show_name', 'no'], ['do_not_autoplace', 'no']]
        if hide:
            p.insert(4, ['hide', 'yes'])
        p.append(e)
        return p

    def place(ref, lib_id, x, y, rot, unit, part, power=False):
        if lib_id not in libsyms:
            libsyms[lib_id] = lib_symbol(lib_id)
        symdef, name = libsyms[lib_id]
        pins = pins_of(symdef, name, unit)
        horiz = rot in (90, 270)
        npins = len(design.PARTS.get(ref, {}).get('pins', {}))
        two = npins == 2 and not power and not ref.startswith('J')
        just = None
        if power:
            rp = vp = (x, y + 3.81)
        elif ref.startswith('TP'):
            rp = (x + 1.9, y - 4.4); vp = (x + 1.9, y - 2.5); just = 'left'
        elif ref[0] == 'H' and ref[1:].isdigit():
            rp = (x, y - 4.4); vp = (x, y + 4.4)
        elif ref.startswith('J') and npins > 2:
            top = min(-p[1] for p in pins.values())
            bot = max(-p[1] for p in pins.values())
            rp = (x, y + top - 3.6); vp = (x, y + bot + 3.6)
        elif two and horiz:
            rp = (x, y - 2.6); vp = (x, y + 2.6)
        elif two:
            rp = (x + 2.6, y - 1.27); vp = (x + 2.6, y + 1.27); just = 'left'
        else:
            bb = max(abs(p[1]) for p in pins.values()) if pins else 5
            rp = (x, y - bb - 3.9); vp = (x, y + bb + 3.9)
        if (ref, unit) in TEXT_POS:
            o = TEXT_POS[(ref, unit)]
            rp = (x + o[0], y + o[1]); vp = (x + o[2], y + o[3]); just = 'left'
        fa = 90 if horiz else 0
        nobom = power or design.no_bom(ref)
        s = ['symbol', ['lib_id', Q(lib_id)], ['at', x, y, rot], ['unit', unit], ['body_style', 1],
             ['exclude_from_sim', 'no'], ['in_bom', 'no' if nobom else 'yes'], ['on_board', 'yes'], ['in_pos_files', 'yes'],
             ['dnp', 'yes' if part.get('dnp') else 'no'],
             ['uuid', Q(design.sym_uuid(ref, unit))],
             prop('Reference', ref, rp[0], rp[1], hide=ref.startswith('#'), just=just, ang=fa),
             prop('Value', part['val'], vp[0], vp[1], just=just, hide=ref.startswith('#FLG'), ang=fa),
             prop('Footprint', part.get('fp', ''), x, y, hide=True),
             prop('Datasheet', '', x, y, hide=True),
             prop('Description', part.get('note', ''), x, y, hide=True)]
        if not power:
            s += [prop('MPN', part.get('mpn', ''), x, y, hide=True), prop('LCSC', part.get('lcsc', ''), x, y, hide=True),
                  prop('Source', part.get('src', ''), x, y, hide=True)]
        for num in sorted(pins):
            s.append(['pin', Q(num), ['uuid', Q(uid(ref, unit, num))]])
        s.append(['instances', ['project', Q('uhf_tag_rev2'), ['path', Q('/' + design.ROOT_UUID), ['reference', Q(ref)], ['unit', unit]]]])
        items.append(s)
        for num, (px, py, pa) in pins.items():
            dx, dy = xform(px, py, rot)
            ox, oy = xform(-math.cos(math.radians(pa)), -math.sin(math.radians(pa)), rot)
            ax, ay = round(x + dx, 2), round(y + dy, 2)
            if design.PARTS.get(ref, {}).get('pins', {}).get(num) == 'NC':
                items.append(['no_connect', ['at', ax, ay], ['uuid', Q(uid('nc', ref, num))]])
            pinpos[(ref, num)] = (ax, ay, round(ox), round(oy))
        if ref in PIN_NOTES:                      # signal names next to the connector pins
            for num, (px, py, pa) in pins.items():
                dx, dy = xform(px, py, rot)
                text(PIN_NOTES[ref][int(num) - 1], x + dx + 8.0, y + dy + 0.6, 1.1)

    def text(txt, x, y, size, bold=False):
        font = ['font', ['size', size, size]]
        if bold:
            font.append(['bold', 'yes'])
        items.append(['text', Q(txt), ['exclude_from_sim', 'no'], ['at', round(x, 2), round(y, 2), 0],
                      ['effects', font, ['justify', 'left', 'bottom']], ['uuid', Q(uid('t', txt, x, y))]])

    for ref, part in design.PARTS.items():
        pl = PLACE[ref]
        if isinstance(pl, dict):
            for unit, (x, y, rot) in pl.items():
                place(ref, part['sym'], x, y, rot, unit, part)
        else:
            place(ref, part['sym'], pl[0], pl[1], pl[2], 1, part)

    # ---------------- connections ----------------
    npwr = [0]
    def wire(a, b):
        items.append(['wire', ['pts', ['xy', a[0], a[1]], ['xy', b[0], b[1]]], ['stroke', ['width', 0], ['type', 'default']],
                      ['uuid', Q(uid('w', a, b))]])
    def junction(p):
        items.append(['junction', ['at', p[0], p[1]], ['diameter', 0], ['color', 0, 0, 0, 0], ['uuid', Q(uid('j', p))]])
    def label(net, x, y, ang):
        just = 'left' if ang in (0, 90) else 'right'
        items.append(['label', Q(net), ['at', round(x, 2), round(y, 2), ang],
                      ['effects', ['font', ['size', 1.27, 1.27]], ['justify', just, 'bottom']], ['uuid', Q(uid('l', net, x, y))]])
    def gnd(x, y):
        npwr[0] += 1
        place('#PWR%02d' % npwr[0], 'power:GND', x, y, 0, 1, dict(val='GND'), power=True)
    def terminal(net, x, y, dx, dy, key=None):
        L = 2.54
        if net == 'GND' and dx:
            L = GND_STUB.get(key, 5.08)   # keep the ground jog clear of the label of the pin below
        ex, ey = round(x + dx * L, 2), round(y + dy * L, 2)
        wire((x, y), (ex, ey))
        if net == 'GND':
            if dy == -1:              # pin points up: bring the ground symbol to the side
                wire((ex, ey), (ex + 2.54, ey)); wire((ex + 2.54, ey), (ex + 2.54, ey + 2.54)); gnd(ex + 2.54, ey + 2.54)
            else:
                if dx:
                    wire((ex, ey), (ex, ey + 2.54)); ey += 2.54
                gnd(ex, ey)
        else:
            label(net, ex, ey, {(1, 0): 0, (-1, 0): 180, (0, -1): 90, (0, 1): 270}[(dx, dy)])

    for net, plist in design.nets().items():
        pts = {k: pinpos[k] for k in plist if k in pinpos}
        done = set()
        if net != 'GND':
            for axis in (1, 0):            # 1: same y (horizontal runs), 0: same x (vertical runs)
                groups = {}
                for k, p in pts.items():
                    if k not in done and not (axis == 0 and p[2] != 0):   # no vertical runs through side pins
                        groups.setdefault(p[axis], []).append(k)
                for _, ks in groups.items():
                    ks = sorted(ks, key=lambda k: pts[k][1 - axis])
                    runs, run = [], [ks[0]]
                    for k in ks[1:]:
                        if pts[k][1 - axis] - pts[run[-1]][1 - axis] <= 40:
                            run.append(k)
                        else:
                            runs.append(run); run = [k]
                    runs.append(run)
                    for run in runs:
                        if len(run) < 2:
                            continue
                        ok = True          # end pins must point into the run (or across it)
                        for i, k in enumerate(run):
                            d = pts[k][2 + (1 - axis)]
                            if d and ((i == 0 and d < 0) or (i == len(run) - 1 and d > 0)):
                                ok = False
                        if not ok:
                            continue
                        segs = list(zip(run[:-1], run[1:]))
                        for a, b in segs:
                            wire(pts[a][:2], pts[b][:2])
                        for k in run[1:-1]:
                            junction(pts[k][:2])
                        done.update(run)
                        # the net label sits on the longest segment of the run
                        a, b = max(segs, key=lambda s: abs(pts[s[1]][1 - axis] - pts[s[0]][1 - axis]))
                        if axis == 1:
                            mid = (pts[a][0] + pts[b][0]) / 2
                            label(net, mid - min(len(net) * 0.55, (pts[b][0] - pts[a][0]) / 2 - 0.6), pts[a][1], 0)
                        else:
                            label(net, pts[a][0], (pts[a][1] + pts[b][1]) / 2 + 0.6, 180)
        for k, (x, y, dx, dy) in pts.items():
            if k not in done:
                terminal(net, x, y, dx, dy, k)

    # power flags
    for i, (net, x, y) in enumerate(FLAGS):
        place('#FLG%02d' % (i + 1), 'power:PWR_FLAG', x, y, 0, 1, dict(val='PWR_FLAG'), power=True)
        wire((x, y), (x, y + 2.54))
        if net == 'GND':
            gnd(x, y + 2.54)
        else:
            label(net, x, y + 2.54, 270)

    # block frames, titles and notes
    for x0, y0, x1, y1, title, notes in BLOCKS:
        items.append(['rectangle', ['start', x0, y0], ['end', x1, y1], ['stroke', ['width', 0.2], ['type', 'dash']],
                      ['fill', ['type', 'none']], ['uuid', Q(uid('frame', title))]])
        text(title, x0 + 3, y0 + 6.5, 2.5, bold=True)
        for i, n in enumerate(notes):
            text(n, x0 + 3, y0 + 11.0 + 3.2 * i, 1.4)

    root = ['kicad_sch', ['version', 20260306], ['generator', Q('eeschema')], ['generator_version', Q('10.0')],
            ['uuid', Q(design.ROOT_UUID)], ['paper', Q('A2')],
            ['title_block', ['title', Q('UHF Gen2 tag emulator front end, rev2')], ['rev', Q('2.0')],
             ['comment', 1, Q('SMA input, biased BAT54S detector + video amp + AGC, AS179 backscatter switch, sockets for the STM32G431 core board')],
             ['comment', 2, Q('Generated by gen/gen_sch.py from gen/design.py.')]],
            ['lib_symbols'] + [v[0] for v in libsyms.values()]] + items + \
           [['sheet_instances', ['path', Q('/'), ['page', Q('1')]]], ['embedded_fonts', 'no']]
    out = os.path.join(PRJ, 'uhf_tag_rev2.kicad_sch')
    open(out, 'w', encoding='utf8', newline=chr(10)).write(sx.dump(root) + chr(10))
    print('saved', out, 'symbols', sum(1 for i in items if i[0] == 'symbol'))

if __name__ == '__main__':
    main()
