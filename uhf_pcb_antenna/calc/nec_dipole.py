#!/usr/bin/env python3
"""Thin-wire NEC-2 model of the radiator of uhf_pcb_antenna (the bent dipole of gen/params.py),
IN FREE SPACE: no FR-4, flat strips replaced by round wires of radius w/4.
The balun legs are NOT in the model (a wire pair across a wide source gap gave results that depended on
the source wire, not on the stub); the balun is added as transmission lines in antenna_calc.py.
Writes calc/nec_results.json (read by antenna_calc.py) and prints a summary.

Needs PyNEC (necpp). It is not installed system-wide; a wheel can be put in any folder:
  python -m pip install --target <dir> --only-binary :all: --no-deps PyNEC
  set PYTHONPATH=<dir>   then   python calc/nec_dipole.py > calc/nec_dipole_output.txt
"""
import os, sys, json, math
sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), 'gen'))
import params as p
from PyNEC import nec_context

SEG = 4.0e-3            # target segment length, m (extended thin-wire kernel on)
def run(freqs, droop=None, arm_w=None, pattern=False, straight_half=None):
    """[(f MHz, Z)] or [(f, Z, max gain dBi)]. A fresh NEC context per frequency."""
    arm_w = p.ARM_W if arm_w is None else arm_w
    droop = p.DROOP if droop is None else droop
    xh = (p.BRD_W / 2 - p.EDGE - arm_w / 2) * 1e-3          # centre line of the drooped end
    zt = -(arm_w / 2 + droop) * 1e-3                       # end of the drooped part (z = -y)
    a = arm_w / 4 * 1e-3                                    # equivalent radius of a flat strip
    out = []
    for f in freqs:
        c = nec_context()
        g = c.get_geometry()
        if straight_half is not None:                       # validation: straight dipole
            n = 2 * int(round(straight_half / SEG)) + 1
            g.wire(1, n, -straight_half, 0, 0, straight_half, 0, 0, a, 1.0, 1.0)
        else:
            n = 2 * int(round(xh / SEG)) + 1                # odd: the source sits on the centre segment
            g.wire(1, n, -xh, 0, 0, xh, 0, 0, a, 1.0, 1.0)
            m = max(1, int(round(-zt / SEG)))
            g.wire(2, m, -xh, 0, 0, -xh, 0, zt, a, 1.0, 1.0)
            g.wire(3, m, xh, 0, 0, xh, 0, zt, a, 1.0, 1.0)
        c.geometry_complete(0)
        c.set_extended_thin_wire_kernel(True)
        c.fr_card(0, 1, f, 0)
        c.ex_card(0, 1, (n + 1) // 2, 0, 1.0, 0, 0, 0, 0, 0)
        if pattern:
            c.rp_card(0, 37, 73, 0, 5, 0, 0, 0.0, 0.0, 5.0, 5.0, 0.0, 0.0)
            z = c.get_input_parameters(0).get_impedance()[0]
            out.append((f, z, float(c.get_radiation_pattern(0).get_gain_tot().max())))
        else:
            c.xq_card(0)
            out.append((f, c.get_input_parameters(0).get_impedance()[0]))
    return out

def resonance(rows):
    """Frequency where X crosses zero going up (series resonance), linear interpolation."""
    for (f1, z1), (f2, z2) in zip(rows[:-1], rows[1:]):
        if z1.imag < 0 <= z2.imag:
            t = -z1.imag / (z2.imag - z1.imag)
            return f1 + t * (f2 - f1), z1.real + t * (z2.real - z1.real)
    return None, None

if __name__ == '__main__':
    lam = 299.792458 / p.F0
    print('NEC-2 (PyNEC) wire model, FREE SPACE. Strip width %.1f mm -> wire radius %.2f mm.' % (p.ARM_W, p.ARM_W / 4))
    print('\nValidation, straight dipole at %.0f MHz:' % p.F0)
    z = run([p.F0], arm_w=0.2, straight_half=0.5 * lam / 2)[0][1]
    print('  thin wire (radius 0.05 mm), L = 0.50 lambda: Z = %.1f %+.1fj ohm   (sinusoidal-current textbook value 73.1 + j42.5)' % (z.real, z.imag))
    for frac in (0.50, 0.47, 0.45):
        z = run([p.F0], straight_half=frac * lam / 2)[0][1]
        print('  radius %.1f mm, L = %.2f lambda: Z = %6.1f %+6.1fj ohm' % (p.ARM_W / 4, frac, z.real, z.imag))
    freqs = [700 + 5 * i for i in range(121)]               # 700 ... 1300 MHz (free-space frequency)
    # ---- model A ----
    rows = run(freqs)
    f_res, r_res = resonance(rows)
    print('\nBent dipole alone: span %.0f mm, strip %.0f mm, drooped ends %.1f mm' % (p.BRD_W - 2 * p.EDGE, p.ARM_W, p.DROOP))
    print('  free-space resonance %.1f MHz, R = %.1f ohm' % (f_res, r_res))
    keep = SEG
    for seg in (6e-3, 4e-3, 3e-3):
        SEG = seg
        fr, rr = resonance(run(freqs))
        print('  segment length %.0f mm: resonance %.1f MHz, R %.1f ohm' % (seg * 1e3, fr, rr))
    SEG = keep
    print('\nDroop length -> free-space resonance (trimming sensitivity):')
    sens = []
    d = p.DROOP - 10
    while d <= p.DROOP + 8.01:
        fr, rr = resonance(run(freqs, droop=d))
        sens.append((d, fr, rr))
        print('  droop %4.1f mm: %7.1f MHz, R %.1f ohm' % (d, fr, rr))
        d += 2
    slope = (sens[-1][1] - sens[0][1]) / (sens[-1][0] - sens[0][0])
    print('  mean slope %.1f MHz per mm (both ends changed together)' % slope)
    g = run([round(f_res)], pattern=True)[0]
    print('\nMaximum directivity at %.0f MHz (lossless): %.2f dBi' % (g[0], g[2]))
    res = dict(arm_w=p.ARM_W, droop=p.DROOP, slot_len=p.SLOT_LEN, span=p.BRD_W - 2 * p.EDGE, f_res_free=f_res, r_res=r_res,
               gain_dbi=g[2], slope=slope, z=[(f, z.real, z.imag) for f, z in rows], droop_sens=sens)
    json.dump(res, open(os.path.join(HERE, 'nec_results.json'), 'w'))
    print('\nsaved nec_results.json')
