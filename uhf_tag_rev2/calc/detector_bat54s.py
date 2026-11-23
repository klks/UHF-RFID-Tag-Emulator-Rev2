#!/usr/bin/env python3
"""Detector output ESTIMATE for rev2 with the on-hand BAT54S (and the SMS7630 for comparison).
Same first-order method as detector_estimate.py (describing-function diode, voltage doubler),
extended by
  * an L-match: shunt Cd1 at RFNODE, series Cc1 + stray / added inductance;
  * the DC bias. The doubler stack is  DET_A (pin 1, anode) - D1a - RF - D1b - DET_RAW - R1 - GND.
    Three ways to hold DET_A are modelled:
      'gnd'    : DET_A = 0 V (zero-bias diode, or BAT54S unbiased)
      'series' : DET_A fed from 3V3 through a large resistor only. Shown because it is the obvious
                 circuit and it does NOT work: the resistor is in series with the rectified
                 voltage, so almost none of it reaches R1.
      'mirror' : DET_A held by a second BAT54S (D2, both diodes in series to GND) that carries its
                 own bias current from 3V3 through Rb1. D1 then idles at a current set by the
                 ratio (like a current mirror with R1 as degeneration) and the node is stiff for
                 the rectified signal. D4 (a third BAT54S used as one diode, GND -> DET_A)
                 supplies the current at large signal, where Rb1 alone would limit the output.

Not a measurement, not SPICE. Diode values are typical model values recalled from memory
(BAT54: IS 0.21 uA, N 1.02, RS 2.6 ohm, CJO 11 pF) - check the data sheet.
"""
import math, sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from detector_estimate import bessel_ratio, W, counts

V3 = 3.3
GAIN = 1 + 39.0 / 10.0
LOSS_FM5XX = 12.8            # dB, reader -> tag port, fitted to rev1 with the tag on the FM-5XX antenna

class Diode:
    def __init__(self, isat, n, cj, rs, temp_c=25.0):
        t = temp_c + 273.15
        self.nvt = n * 0.02585 * t / 300.0
        self.isat = isat * 2 ** ((temp_c - 25.0) / 12.0)     # (assumed) doubles every 12 K
        self.cj, self.rs = cj, rs

def bat54(temp_c=25.0):
    return Diode(2.1e-7, 1.02, 11e-12, 2.6, temp_c)
SMS7630 = Diode(5e-6, 1.05, 0.14e-12, 20.0)

def network(cd, cc, lser, rloss):
    """(voltage factor, source impedance) seen by the diode pair behind
    50 ohm -> shunt cd -> series cc + lser + rloss."""
    if cd:
        zc = 1 / (1j * W * cd)
        k, zth = abs(zc / (50 + zc)), 50 * zc / (50 + zc)
    else:
        k, zth = 1.0, 50.0
    return k, zth + 1 / (1j * W * cc) + 1j * W * lser + rloss

def top_gnd(i):
    return 0.0

def top_series(rb, v3=None):
    return lambda i: (v3 or V3) - i * rb

def top_mirror(rb1, d2, clamp=(2.1e-7, 1.02 * 0.02585), v3=None):
    """DET_A voltage when the detector draws i: Rb1 from 3V3, D2 (two diodes in series) to GND,
    D4 clamp from GND."""
    def va(i):
        lo, hi = -3.0, (v3 or V3)
        for _ in range(50):
            v = 0.5 * (lo + hi)
            e = min(60.0, v / (2 * d2.nvt))
            f = ((v3 or V3) - v) / rb1 - d2.isat * (math.exp(e) - 1) - i
            if clamp:
                f += clamp[0] * (math.exp(min(60.0, -v / clamp[1])) - 1)
            if f > 0:
                lo = v
            else:
                hi = v
        return v
    return va

def solve(p_dbm, net, d, pkg_c, r1, top=top_gnd, iextra=None, loss_db=1.0):
    """returns (Vj peak, DET_RAW dc, diode dc current). d: Diode, pkg_c: package + pad capacitance."""
    k, zs = net
    p = 1e-3 * 10 ** ((p_dbm - loss_db) / 10)
    voc = 2 * math.sqrt(2 * 50 * p) * k
    cj_tot, rs_tot = 2 * d.cj + pkg_c, d.rs / 2
    vj, g, vout, i = 0.0, 0.0, 0.0, 0.0
    for it in range(60):
        zj = 1 / (2 * g + 1j * W * cj_tot)
        vj = 0.5 * vj + 0.5 * abs(voc * zj / (zs + rs_tot + zj))
        lnI0, r10 = bessel_ratio(vj / d.nvt, 48)
        lo, hi = 0.0, V3 + 2 * vj + 1e-9
        for _ in range(40):
            vout = 0.5 * (lo + hi)
            i = vout / r1 + (iextra(vout) if iextra else 0.0)
            vd = d.nvt * (math.log(1 + i / d.isat) - lnI0)
            if top(i) - 2 * vd - vout > 0:
                lo = vout
            else:
                hi = vout
        g1 = (i + d.isat) / d.nvt if vj < 1e-6 else 2 * (i + d.isat) * r10 / vj
        g = 0.5 * g + 0.5 * g1
    return vj, vout, i

def agc(v_raw, hfe=100.0, r8=4.7e3, vd3=0.55, vbe=0.65, rsat=30.0):
    vamp = min(3.25, v_raw * GAIN)
    return min(hfe * max(0.0, (vamp - vd3 - vbe) / r8), v_raw / rsat)

def sens(net, d, pkg_c, r1, top, gain=GAIN):
    """P_av where DET_IN is 200 counts above its no-carrier baseline"""
    base = solve(-99, net, d, pkg_c, r1, top)[1]
    lo, hi = -60.0, 25.0
    for _ in range(14):
        mid = 0.5 * (lo + hi)
        if counts(min(3.25, solve(mid, net, d, pkg_c, r1, top)[1] * gain)) - counts(base * gain) >= 200:
            hi = mid
        else:
            lo = mid
    return hi

ONHAND_C = [2e-12, 3e-12, 3.3e-12, 8e-12, 10e-12, 12e-12, 20e-12, 22e-12, 24e-12, 25e-12, 100e-12]
RB1, R1 = 100e3, 4.7e3        # chosen values (on hand)
SMS_NET = network(None, 100e-12, 33e-9, W * 33e-9 / 40)

def best_match(lstray, d, i_bias):
    rloss = 0.5 + W * lstray / 60.0          # (assumed) capacitor ESR + copper
    zj = 1 / (2 * (i_bias + d.isat) / d.nvt + 1j * W * 2 * d.cj)
    rank = []
    for cd in [None] + ONHAND_C[:-1]:
        for cc in ONHAND_C:
            k, zs = network(cd, cc, lstray, rloss)
            rank.append((-k * abs(zj / (zs + d.rs / 2 + zj)), cd, cc))
    rank.sort(key=lambda r: r[0])
    return rank, rloss

def pf(c):
    return ('%.3g pF' % (c * 1e12)) if c else 'DNP'

if __name__ == '__main__':
    d = bat54()
    top = top_mirror(RB1, d)
    flat = (1.0, 50.0)
    _, base, i0 = solve(-99, flat, d, 0, R1, top)
    va0 = top(i0)
    print('BAT54S with mirror bias, Rb1 %.0fk, R1 %.1fk:' % (RB1 / 1e3, R1 / 1e3))
    print('  D2 current %.1f uA, DET_A %.0f mV, D1 current %.1f uA (Vf %.0f mV, video resistance %.2f k per diode)'
          % (((V3 - va0) / RB1 - i0) * 1e6, va0 * 1e3, i0 * 1e6, 1e3 * d.nvt * math.log(1 + i0 / d.isat), d.nvt / (i0 + d.isat) / 1e3))
    print('  baseline: DET_RAW %.1f mV, DET_IN %.0f mV = %.0f counts' % (base * 1e3, base * GAIN * 1e3, counts(base * GAIN)))
    for label, v3 in (('3.3 V - 5 %', 3.135), ('3.3 V + 5 %', 3.465)):
        b2 = solve(-99, flat, d, 0, R1, top_mirror(RB1, d, v3=v3))[1]
        print('  supply %s: baseline %.0f counts' % (label, counts(b2 * GAIN)))
    zd = d.rs / 2 + 1 / (2 * (i0 + d.isat) / d.nvt + 1j * W * 2 * d.cj)
    print('  pair impedance at 915 MHz (small signal): %.2f %+.2fj ohm' % (zd.real, zd.imag))
    print()
    print('match from on-hand 0805 NP0 values; stray series inductance (tracks + SOT-23 + 0805 parts) assumed:')
    chosen = None
    for lstray in (3e-9, 5e-9, 8e-9):
        rank, rloss = best_match(lstray, d, i0)
        res = sorted((sens(network(cd, cc, lstray, rloss), d, 0, R1, top), cd, cc) for _, cd, cc in rank[:4])
        un = sens(network(None, 100e-12, lstray, rloss), d, 0, R1, top)
        print('  stray %.0f nH: best Cd1 %s, Cc1 %s -> 200 counts above baseline at %+.1f dBm   (untuned: Cd1 DNP, Cc1 100 pF: %+.1f dBm)'
              % (lstray * 1e9, pf(res[0][1]), pf(res[0][2]), res[0][0], un))
        for s, cd, cc in res[1:3]:
            print('        next: Cd1 %s, Cc1 %s -> %+.1f dBm' % (pf(cd), pf(cc), s))
        if lstray == 5e-9:
            chosen = (res[0][1], res[0][2], rloss)
    NET = network(chosen[0], chosen[1], 5e-9, chosen[2])
    k, zs = NET
    zj = 1 / (2 * (i0 + d.isat) / d.nvt + 1j * W * 2 * d.cj)
    print('  junction voltage / open-circuit source voltage, tuned (5 nH case): %.2f   (rev1 0.18, SMS7630 + 33 nH 2.5)'
          % (k * abs(zj / (zs + d.rs / 2 + zj))))
    print()
    s_bias = sens(NET, d, 0, R1, top)
    s_sms = sens(SMS_NET, SMS7630, 0.55e-12, 39e3, top_gnd)
    print('200 counts above baseline (amplifier gain %.1f), all estimates:' % GAIN)
    print('  SMS7630-005LF, no bias (Cb1 0R, Rb1/D2/D4 out, R1 39k, Ld1 33 nH, Cc1 100 pF, C2 22 pF): %+.1f dBm' % s_sms)
    print('  BAT54S, mirror bias, tuned match                                                      : %+.1f dBm  (%.0f dB less sensitive)' % (s_bias, s_bias - s_sms))
    print('  BAT54S, same match, no bias (DET_A grounded), R1 4.7k                                 : %+.1f dBm' % sens(NET, d, 0, R1, top_gnd))
    print('  BAT54S, same match, no bias (DET_A grounded), R1 39k                                  : %+.1f dBm' % sens(NET, d, 0, 39e3, top_gnd))
    print('  BAT54S, same match, 220k from 3V3 straight to DET_A (series bias, the wrong circuit)  : %+.1f dBm' % sens(NET, d, 0, R1, top_series(220e3)))
    print('  rev1 as built (detector_estimate.py)                                                  : +5.1 dBm')
    for t in (0.0, 50.0):
        dt = bat54(t)
        tt = top_mirror(RB1, dt)
        bt = solve(-99, flat, dt, 0, R1, tt)[1]
        print('  BAT54S mirror bias at %2.0f C: baseline %.0f counts, 200 counts above it at %+.1f dBm'
              % (t, counts(bt * GAIN), sens(NET, dt, 0, R1, tt)))
    print()
    print('BAT54S, mirror bias, tuned (5 nH case), AGC with R8 4.7k, hFE 100:')
    print('  P_av    reader(FM-5XX)  DET_RAW  DET_IN  counts  above base  Q1 mA  low-20dB  low-14dB |  AGC removed: DET_RAW  DET_IN  counts')
    basec = counts(base * GAIN)
    for pav in (-25, -20, -15, -12.8, -10, -5, 0, 2.2, 5, 8.2, 12.7, 15, 18):
        vj, vo, i = solve(pav, NET, d, 0, R1, top, iextra=agc)
        iq = agc(vo)
        hold = lambda v, iq=iq: min(iq, v / 30.0)
        va = min(3.25, vo * GAIN)
        rel = lambda v: 100 * (min(3.25, v * GAIN) - base * GAIN) / max(1e-9, va - base * GAIN)
        l20 = solve(pav - 20, NET, d, 0, R1, top, iextra=hold)[1]
        l14 = solve(pav - 14, NET, d, 0, R1, top, iextra=hold)[1]
        vn = solve(pav, NET, d, 0, R1, top)[1]
        print('  %+5.1f      %+5.1f      %5.0f mV %5.0f mV  %5.0f    %5.0f   %6.2f   %5.1f %%   %5.1f %% |            %6.0f mV %5.0f mV  %5.0f'
              % (pav, pav + LOSS_FM5XX, vo * 1e3, va * 1e3, counts(va), counts(va) - basec, iq * 1e3, rel(l20), rel(l14),
                 vn * 1e3, min(3.25, vn * GAIN) * 1e3, counts(min(3.25, vn * GAIN))))
    print('  (lows: level during a PIE low as a percentage of the carrier level, both above the baseline, AGC holding)')
    print()
    print('AGC removed: highest P_av at which a PIE low still falls below 40 % of the (possibly clipped) peak:')
    for depth in (14, 20):
        last = None
        for p10 in range(-150, 260, 10):
            pav = p10 / 10
            pk = min(3.25, solve(pav, NET, d, 0, R1, top)[1] * GAIN) - base * GAIN
            lw = min(3.25, solve(pav - depth, NET, d, 0, R1, top)[1] * GAIN) - base * GAIN
            if pk > 0.16 and lw < 0.4 * pk:
                last = pav
        print('  low %d dB below the carrier: up to %+.0f dBm available (reader %+.0f dBm in the FM-5XX placement)' % (depth, last, last + LOSS_FM5XX))
    vj, vo, i = solve(18, NET, d, 0, R1, top)
    print('AGC removed at +18 dBm available: DET_RAW %.2f V, diode DC current %.2f mA, junction RF voltage %.2f V peak (BAT54S: 30 V, 200 mA)'
          % (vo, i * 1e3, vj))
