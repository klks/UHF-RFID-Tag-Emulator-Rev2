#!/usr/bin/env python3
"""Builds uhf_pcb_antenna.kicad_sch from gen/params.py (parts + nets) and the placement below.
Run with any Python 3:  python gen/gen_sch.py      (adapted from uhf_tag_rev2/gen/gen_sch.py)

Connections: pins of one net that sit on one horizontal line are joined by a wire that carries the net
label; every other pin gets a short stub with the label (or a GND symbol). Labels are local labels, so
KiCad names the nets "/NAME" (GND stays "GND"); gen_pcb.py uses the same names.
The antenna itself is copper, not a part: AE1 is a symbol without a footprint (not on the board, not in
the BOM) so that the schematic shows where the line ends.
"""
import os, sys, math, uuid
sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import params as design, sx
from sx import Q, f, f1
PRJ = os.path.dirname(HERE)
KSYM = os.environ.get('KICAD10_SYMBOL_DIR') or os.path.expandvars(r'%LOCALAPPDATA%/Programs/KiCad/10.0/share/kicad/symbols')

def uid(*key):
    return str(uuid.uuid5(uuid.NAMESPACE_DNS, 'uhf_pcb_antenna/sch/' + '/'.join(str(k) for k in key)))

# ---------------- placement: ref -> (x, y, rot) or for multi-unit {unit: (x, y, rot)}; 1.27 mm grid ----------------
PLACE = {
 'J1': (50.8, 88.9, 180), 'C1': (76.2, 92.71, 0), 'L1': (101.6, 88.9, 90), 'C2': (127.0, 92.71, 0), 'AE1': (162.56, 91.44, 0), 'TP1': (139.7, 88.9, 0),
 'H1': (210.82, 88.9, 0), 'H2': (223.52, 88.9, 0), 'H3': (236.22, 88.9, 0), 'H4': (248.92, 88.9, 0),
}
FLAGS = [('GND', 261.62, 86.36)]
BLOCKS = [  # x0, y0, x1, y1, title, notes
 (20, 40, 192, 122, '1  SMA - PI MATCH - PRINTED DIPOLE WITH BALUN', [
     'J1: edge SMA, 50 ohm. Line: grounded CPW 1.5 mm wide, 0.25 mm gaps, 1.6 mm FR-4 (as uhf_tag_rev2).',
     'C1 / L1 / C2: pi match in 0805, default not fitted / 0R / not fitted. Trim on a VNA.',
     'AE1 is the copper: bent half-wave dipole for 902-928 MHz, quarter-wave slot balun, open stub.']),
 (198, 40, 277, 122, '2  MECHANICAL', [
     'H1-H4: M3 holes. Use nylon screws and',
     'spacers: metal near the arms detunes.']),
 (20, 128, 277, 186, 'NOTES', [
     'The dipole arms and both balun legs are ground copper (net GND): the balun legs are joined at the SMA end, a quarter wave from the feed gap.',
     'The line (net FEED) runs up leg A, crosses the slot at the dipole gap and ends as an open quarter-wave stub on leg B. No DC path from the',
     'centre pin to ground on this board (uhf_tag_rev2 has its own 100 nH DC return, Cm1).',
     'Trimming of the resonance is on the copper, not in the schematic: cut marks and solder-bridge pads at both ends of the dipole.',
     'Nothing here is measured yet. Dimensions come from formulas and a free-space wire model, see calc/.']),
]
TEXT_POS = {}
GND_STUB = {}
PIN_NOTES = {}

# ---------------- library symbols ----------------
_libcache = {}
def lib_symbol(lib_id):
    """Returns the symbol s-expression renamed to 'Lib:Name' (parents of 'extends' are flattened)."""
    lib, name = lib_id.split(':')
    path = os.path.join(PRJ, 'uhf_pcb_antenna.kicad_sym') if lib == 'uhf_pcb_antenna' else os.path.join(KSYM, lib + '.kicad_sym')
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
        nobom = power or not part.get('bom', True)
        onb = 'yes' if part.get('board', True) else 'no'
        s = ['symbol', ['lib_id', Q(lib_id)], ['at', x, y, rot], ['unit', unit], ['body_style', 1],
             ['exclude_from_sim', 'no'], ['in_bom', 'no' if nobom else 'yes'], ['on_board', onb], ['in_pos_files', onb],
             ['dnp', 'yes' if part.get('dnp') else 'no'],
             ['uuid', Q(design.sym_uuid(ref, unit))],
             prop('Reference', ref, rp[0], rp[1], hide=ref.startswith('#'), just=just, ang=fa),
             prop('Value', part['val'], vp[0], vp[1], just=just, hide=ref.startswith('#FLG'), ang=fa),
             prop('Footprint', part.get('fp', ''), x, y, hide=True),
             prop('Datasheet', '', x, y, hide=True),
             prop('Description', part.get('note', ''), x, y, hide=True)]
        if not power:
            s += [prop('MPN', part.get('mpn', ''), x, y, hide=True),                   prop('Source', part.get('src', ''), x, y, hide=True)]
        for num in sorted(pins):
            s.append(['pin', Q(num), ['uuid', Q(uid(ref, unit, num))]])
        s.append(['instances', ['project', Q('uhf_pcb_antenna'), ['path', Q('/' + design.ROOT_UUID), ['reference', Q(ref)], ['unit', unit]]]])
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
            ['uuid', Q(design.ROOT_UUID)], ['paper', Q('A4')],
            ['title_block', ['title', Q('Printed UHF RFID antenna 902-928 MHz, 50 ohm SMA')], ['rev', Q('A-draft')],
             ['comment', 1, Q('Bent half-wave dipole, printed quarter-wave balun, pi match pads; for uhf_tag_rev2')],
             ['comment', 2, Q('Generated by gen/gen_sch.py from gen/params.py.')]],
            ['lib_symbols'] + [v[0] for v in libsyms.values()]] + items + \
           [['sheet_instances', ['path', Q('/'), ['page', Q('1')]]], ['embedded_fonts', 'no']]
    out = os.path.join(PRJ, 'uhf_pcb_antenna.kicad_sch')
    open(out, 'w', encoding='utf8', newline=chr(10)).write(sx.dump(root) + chr(10))
    print('saved', out, 'symbols', sum(1 for i in items if i[0] == 'symbol'))

if __name__ == '__main__':
    main()
