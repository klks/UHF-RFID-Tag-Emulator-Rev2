#!/usr/bin/env python3
"""uhf_pcb_antenna - dimensions and expected behaviour from formulas plus the free-space wire model.

  python calc/antenna_calc.py > calc/antenna_calc_output.txt
Reads gen/params.py (geometry) and calc/nec_results.json (written by calc/nec_dipole.py: impedance of the
bent dipole as a wire in free space). Nothing here is a full-wave simulation of the board: the FR-4 is
represented by one frequency scale factor K_DIEL for the radiator and by the line formulas for the balun.

Model of the feed (Roberts / Edward-Rees printed balun):
    Zin = -j Zb cot(theta_b) + j w Lx + ( Zd || j Zs tan(theta_s) )
  Zd       dipole impedance: wire model at f * K_DIEL
  Zs, theta_s   the slot between the legs, a shorted balanced line across the dipole terminals
  Zb, theta_b   the open stub on leg B (50 ohm grounded CPW), in series
  Lx       the short piece of line that crosses the slot
The 50 ohm line from the pi network to the crossing only rotates the phase; it is included (with loss)
where component values are chosen.
"""
import os, sys, json, math, cmath
sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(os.path.dirname(HERE), 'gen'))
import params as p
from cpwg import K, cpwg, microstrip

C0 = 299.792458          # mm * GHz

def cps_air(w, s):
    """Coplanar strips (two strips of width w, gap s) in air: Z0 = 120 pi K(k) / K(k'), k = s / (s + 2 w)."""
    k = s / (s + 2 * w)
    return 120 * math.pi * K(k) / K(math.sqrt(1 - k * k))

def cps_eeff_thin(w, s, h, er):
    """eps_eff of coplanar strips on one side of a substrate of thickness h (Wadell 3.4.4 / Ghione)."""
    k = s / (s + 2 * w)
    k1 = math.sinh(math.pi * s / (4 * h)) / math.sinh(math.pi * (s + 2 * w) / (4 * h))
    kp, k1p = math.sqrt(1 - k * k), math.sqrt(1 - k1 * k1)
    return 1 + (er - 1) / 2 * K(kp) / K(k) * K(k1) / K(k1p)

NEC = json.load(open(os.path.join(HERE, 'nec_results.json')))
assert abs(NEC['droop'] - p.DROOP) < 1e-6 and abs(NEC['arm_w'] - p.ARM_W) < 1e-6, 'run calc/nec_dipole.py again: geometry changed'
_F = [r[0] for r in NEC['z']]
def z_free(f):
    """Dipole impedance of the wire model at free-space frequency f (MHz), linear interpolation."""
    f = min(max(f, _F[0]), _F[-1] - 1e-6)
    i = int((f - _F[0]) // 5)
    a, b = NEC['z'][i], NEC['z'][i + 1]
    t = (f - a[0]) / 5.0
    return complex(a[1] + t * (b[1] - a[1]), a[2] + t * (b[2] - a[2]))

ZB, EE_B = cpwg(p.CPW_W, p.CPW_GAP, p.H_SUB, p.ER)
ZS_AIR = cps_air(p.LEG_W, p.SLOT_W)
EE_S_LO = cps_eeff_thin(p.LEG_W, p.SLOT_W, p.H_SUB, p.ER)      # copper on one side only: lower bound
EE_S_HI = (1 + p.ER) / 2                                       # slot between thick conductors, half filled: upper bound
EE_S_NOM = (EE_S_LO + EE_S_HI) / 2

def z_feed(f, k_diel=p.K_DIEL_NOM, ee_s=EE_S_NOM, stub=p.STUB_LEN, d_free=0.0, r_scale=1.0):
    """Impedance at the slot crossing, looking into the balun + dipole. f in MHz on the board.
    d_free shifts the dipole's free-space frequency (MHz) to represent trimming."""
    zd = z_free(f * k_diel - d_free)
    zd = complex(zd.real * r_scale, zd.imag)          # r_scale: pessimistic cases of output section 8
    th_s = 2 * math.pi * f * 1e-3 * math.sqrt(ee_s) * p.SLOT_LEN / C0
    zs = 1j * ZS_AIR / math.sqrt(ee_s) * math.tan(th_s)
    th_b = 2 * math.pi * f * 1e-3 * math.sqrt(EE_B) * stub / C0
    return -1j * ZB / math.tan(th_b) + 2j * math.pi * f * 1e6 * p.L_CROSS_NH * 1e-9 + zd * zs / (zd + zs)

def s11(z, z0=50.0):
    return (z - z0) / (z + z0)
def db(g):
    return 20 * math.log10(max(abs(g), 1e-6))

LINE_DB_PER_MM = 0.0035          # 50 ohm line on FR-4 at 915 MHz, tan d 0.02 (about 0.09 dB / inch)
def through_line(z, f, length=p.LINE_LEN):
    """Impedance z seen through `length` mm of the 50 ohm CPW (lossy)."""
    g = s11(z) * cmath.exp(-2j * 2 * math.pi * f * 1e-3 * math.sqrt(EE_B) * length / C0) * 10 ** (-2 * LINE_DB_PER_MM * length / 20)
    return 50 * (1 + g) / (1 - g)

def band(fn, lim=-10.0):
    """Lowest |S11| between 780 and 1050 MHz and the band around it below lim dB: (f_min, dB, f_lo, f_hi)."""
    fs = [780 + 0.5 * i for i in range(541)]
    v = [db(s11(fn(f))) for f in fs]
    i0 = min(range(len(fs)), key=lambda i: v[i])
    if v[i0] > lim:
        return fs[i0], v[i0], None, None
    lo = hi = i0
    while lo > 0 and v[lo - 1] <= lim: lo -= 1
    while hi < len(fs) - 1 and v[hi + 1] <= lim: hi += 1
    return fs[i0], v[i0], fs[lo], fs[hi]

def z_part(kind, val, f):
    w = 2 * math.pi * f * 1e6
    return 1 / (1j * w * val * 1e-12) if kind == 'C' else 1j * w * val * 1e-9

def pi_net(zl, f, sh1, ser, sh2):
    """zl = load on the antenna side of C2. Returns the impedance at the SMA side of C1.
    Each element is None (shunt open / series 0R) or ('C' | 'L', value)."""
    z = zl
    if sh2: z = z * z_part(sh2[0], sh2[1], f) / (z + z_part(sh2[0], sh2[1], f))
    if ser: z = z + z_part(ser[0], ser[1], f)
    if sh1: z = z * z_part(sh1[0], sh1[1], f) / (z + z_part(sh1[0], sh1[1], f))
    return z

def best_pi(zload, band_f=(902, 915, 928)):
    """Brute force over the on-hand values, at most two fitted parts: minimises the worst |S11| in the band."""
    parts = [None] + [('C', c) for c in p.C_ON_HAND_PF if c <= 25] + [('L', l) for l in p.L_ON_HAND_NH if l <= 100]
    best = None
    for sh1 in parts:
        for ser in parts:
            for sh2 in parts:
                if sum(x is not None for x in (sh1, ser, sh2)) > 2:
                    continue
                worst = max(abs(s11(pi_net(zload(f), f, sh1, ser, sh2))) for f in band_f)
                n = sum(x is not None for x in (sh1, ser, sh2))
                key = (round(db(worst) / 1.0), n)          # prefer fewer parts within 1 dB
                if best is None or key < best[0]:
                    best = (key, worst, sh1, ser, sh2)
    return best[1:]

def pname(x, series=False):
    if x is None:
        return '0R' if series else 'open'
    return '%g %s' % (x[1], 'pF' if x[0] == 'C' else 'nH')

if __name__ == '__main__':
    lam0 = C0 / (p.F0 * 1e-3)
    print('uhf_pcb_antenna - calculation (gen/params.py + calc/nec_results.json)')
    print('=' * 78)
    print('\n1. Wavelengths at %.0f MHz' % p.F0)
    print('   free space lambda0 = %.1f mm, lambda0/2 = %.1f mm' % (lam0, lam0 / 2))
    print('\n2. Feed line: grounded CPW %.2f mm wide, %.2f mm gaps, %.1f mm FR-4 (same as uhf_tag_rev2)' % (p.CPW_W, p.CPW_GAP, p.H_SUB))
    for er in (4.2, 4.4, 4.6):
        z, ee = cpwg(p.CPW_W, p.CPW_GAP, p.H_SUB, er)
        print('   er %.1f: Z0 = %.1f ohm, eps_eff = %.2f, quarter wave = %.1f mm' % (er, z, ee, lam0 / 4 / math.sqrt(ee)))
    print('   (zero copper thickness, infinite ground; 35 um copper lowers Z0 by 1-2 ohm, the 4 mm ground strips of the leg raise it slightly)')
    print('   open stub on leg B as drawn: %.1f mm = %.1f deg at %.0f MHz -> series reactance %+.1fj ohm' % (
        p.STUB_LEN, 360 * p.STUB_LEN * math.sqrt(EE_B) / lam0, p.F0, (-ZB / math.tan(2 * math.pi * p.STUB_LEN * math.sqrt(EE_B) / lam0))))
    print('\n3. Balun slot: two legs %.1f mm wide, slot %.1f mm, length %.1f mm, shorted at the SMA end' % (p.LEG_W, p.SLOT_W, p.SLOT_LEN))
    print('   coplanar strips in air: Z0 = %.0f ohm' % ZS_AIR)
    print('   eps_eff bracket: %.2f (copper on one side of the board only, formula) ... %.2f ((1 + er) / 2: thick conductors)' % (EE_S_LO, EE_S_HI))
    print('   the legs have copper on both sides joined by vias, so the truth lies between; nominal %.2f' % EE_S_NOM)
    for name, ee in (('low', EE_S_LO), ('nominal', EE_S_NOM), ('high', EE_S_HI)):
        th = 360 * p.SLOT_LEN * math.sqrt(ee) / lam0
        x = ZS_AIR / math.sqrt(ee) * math.tan(math.radians(th))
        print('   eps_eff %.2f (%s): Z0 = %3.0f ohm, %.0f deg at %.0f MHz, quarter wave at %4.0f MHz, shunt reactance %+.0fj ohm' % (
            ee, name, ZS_AIR / math.sqrt(ee), th, p.F0, C0 / (4 * p.SLOT_LEN * math.sqrt(ee)) * 1e3, x))
    print('\n4. Radiator: bent ("inverted U") half-wave dipole, strip %.1f mm, span %.1f mm, drooped ends %.1f mm' % (p.ARM_W, p.BRD_W - 2 * p.EDGE, p.DROOP))
    arm = (p.BRD_W / 2 - p.EDGE - p.ARM_W / 2) + p.ARM_W / 2 + p.DROOP
    print('   centre-line length of one arm from the symmetry axis: %.1f mm (%.3f lambda0); both arms %.1f mm = %.3f lambda0' % (arm, arm / lam0, 2 * arm, 2 * arm / lam0))
    print('   wire model in free space (NEC-2): resonance %.1f MHz, R = %.1f ohm, directivity %.2f dBi' % (NEC['f_res_free'], NEC['r_res'], NEC['gain_dbi']))
    print('   on FR-4: f = f_free / K_DIEL, K_DIEL = %.2f (%.2f ... %.2f) -> dipole alone %.0f MHz (%.0f ... %.0f)' % (
        p.K_DIEL_NOM, p.K_DIEL_MIN, p.K_DIEL_MAX, NEC['f_res_free'] / p.K_DIEL_NOM, NEC['f_res_free'] / p.K_DIEL_MAX, NEC['f_res_free'] / p.K_DIEL_MIN))
    print('   trimming: %.1f MHz per mm in free space = about %.1f MHz per mm on the board (both ends cut or extended by 1 mm)' % (NEC['slope'], NEC['slope'] / p.K_DIEL_NOM))
    print('\n5. Expected match at the SMA with the pi network at 0R / not fitted (|S11| does not depend on the 50 ohm line length)')
    print('   K_DIEL  slot eps   best match          |S11| at 866 / 902 / 915 / 928 MHz     band below -10 dB')
    cases = []
    for kd in (p.K_DIEL_MIN, p.K_DIEL_NOM, p.K_DIEL_MAX):
        for ee in (EE_S_LO, EE_S_NOM, EE_S_HI):
            fn = lambda f, kd=kd, ee=ee: z_feed(f, kd, ee)
            f0, v0, lo, hi = band(fn)
            cases.append((kd, ee, fn, f0))
            print('   %.2f    %.2f       %5.1f MHz %5.1f dB   %5.1f / %5.1f / %5.1f / %5.1f dB           %s' % (
                kd, ee, f0, v0, db(s11(fn(866))), db(s11(fn(902))), db(s11(fn(915))), db(s11(fn(928))),
                '%.0f - %.0f MHz (%.0f MHz)' % (lo, hi, hi - lo) if lo else 'none'))
    zf = z_feed(p.F0)
    print('   nominal case, impedance at the crossing at %.0f MHz: %.1f %+.1fj ohm' % (p.F0, zf.real, zf.imag))
    print('\n6. The same cases after trimming the drooped ends so that the best match is at %.0f MHz' % p.F0)
    print('   K_DIEL  slot eps   change of each end      |S11| at 866 / 902 / 915 / 928 MHz     band below -10 dB')
    trimmed = []
    for kd, ee, fn, f0 in cases:
        lo_d, hi_d = -150.0, 150.0                       # shift of the dipole's free-space frequency, bisection
        for _ in range(40):
            mid = (lo_d + hi_d) / 2
            fm = band(lambda f: z_feed(f, kd, ee, d_free=mid))[0]
            if fm < p.F0: lo_d = mid
            else: hi_d = mid
        d = (lo_d + hi_d) / 2
        fn2 = lambda f, kd=kd, ee=ee, d=d: z_feed(f, kd, ee, d_free=d)
        f0, v0, lo, hi = band(fn2)
        mm = d / NEC['slope']                            # + = longer, - = cut
        trimmed.append((kd, ee, fn2, mm))
        print('   %.2f    %.2f       %s   %5.1f / %5.1f / %5.1f / %5.1f dB           %s' % (
            kd, ee, ('cut %.1f mm     ' % -mm) if mm < 0 else ('extend %.1f mm  ' % mm),
            db(s11(fn2(866))), db(s11(fn2(902))), db(s11(fn2(915))), db(s11(fn2(928))),
            '%.0f - %.0f MHz (%.0f MHz)' % (lo, hi, hi - lo) if lo else 'none'))
    print('   extension available: %d pads x %.1f mm per end; cut marks over %d mm' % (p.EXT_N, p.EXT_LEN + p.EXT_GAP, p.TRIM_MARKS))
    print('\n7. Pi network (C1 shunt - L1 series - C2 shunt) from the on-hand values, at most two parts fitted,')
    print('   chosen for the worst |S11| over 902-928 MHz. Load = the feed impedance through %.1f mm of line.' % p.LINE_LEN)
    print('   case (untrimmed)        C1        L1        C2        worst |S11| 902-928: before -> after')
    for kd, ee, fn, f0 in cases:
        zl = lambda f, fn=fn: through_line(fn(f), f)
        before = max(db(s11(zl(f))) for f in (902, 915, 928))
        worst, sh1, ser, sh2 = best_pi(zl)
        print('   K %.2f slot %.2f        %-9s %-9s %-9s %6.1f -> %5.1f dB' % (kd, ee, pname(sh1), pname(ser, True), pname(sh2), before, db(worst)))
    print('   Illustration only: on the real board the values come from the VNA reading')
    print('\n8. Pessimistic cases: feed resistance higher than the model (legs / slot interacting with the bent dipole).')
    print('   Wire-pair trials of the legs in NEC gave 1.2 to 1.7 times the resistance of the dipole alone; not settled, so both are shown.')
    print('   Nominal K_DIEL and slot, ends trimmed for the best match at 915 MHz, dipole resistance multiplied by the factor:')
    print('   factor  R at 915    |S11| 902 / 915 / 928, 0R     band below -10 dB        best on-hand pi C1 / L1 / C2      worst 902-928 after')
    for rs in (1.0, 1.3, 1.7):
        lo_d, hi_d = -150.0, 150.0
        for _ in range(40):
            mid = (lo_d + hi_d) / 2
            if band(lambda f: z_feed(f, d_free=mid, r_scale=rs), lim=0.0)[0] < p.F0: lo_d = mid
            else: hi_d = mid
        d = (lo_d + hi_d) / 2
        fn = lambda f, d=d, rs=rs: z_feed(f, d_free=d, r_scale=rs)
        f0, v0, lo, hi = band(fn)
        zl = lambda f, fn=fn: through_line(fn(f), f)
        worst, sh1, ser, sh2 = best_pi(zl)
        zp = zl(p.F0)
        print('   x %.1f   %5.1f ohm   %5.1f / %5.1f / %5.1f dB      %-24s %-6s / %-6s / %-6s          %5.1f dB   (at the pads: %.0f %+.0fj ohm)' % (
            rs, fn(p.F0).real, db(s11(fn(902))), db(s11(fn(915))), db(s11(fn(928))),
            '%.0f - %.0f MHz (%.0f)' % (lo, hi, hi - lo) if lo else 'none',
            pname(sh1), pname(ser, True), pname(sh2), db(worst), zp.real, zp.imag))
    print('\n9. Gain estimate')
    print('   directivity of the bent dipole (wire model, lossless): %.1f dBi (a straight half-wave dipole: 2.15 dBi)' % NEC['gain_dbi'])
    print('   feed line %.0f mm of CPW on FR-4: about %.1f dB; radiator on FR-4 (dielectric + copper): 0.2-0.5 dB assumed' % (p.LINE_LEN + 12, LINE_DB_PER_MM * (p.LINE_LEN + 12)))
    print('   expected realised gain: about +1 dBi (range 0 ... +1.5 dBi), linear polarisation along the long side of the board')
