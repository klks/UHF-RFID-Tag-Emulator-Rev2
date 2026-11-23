#!/usr/bin/env python3
"""Detector output ESTIMATE for the rev1 (BAT854S) and rev2 (SMS7630) front ends.

This is a first-order model, not a measurement and not a SPICE run:
  * the antenna is a 50 ohm source with available power P_av;
  * the diode pair is a Greinacher doubler: at RF the two junctions are in
    parallel, at DC the output is 2 x the per-diode rectified voltage;
  * each junction is the ideal exponential diode; its RF loading is the
    fundamental-frequency (describing function) conductance, so the
    collapse of the match at large signal is included;
  * DC:  I0(Vj/nVt) * Is * exp(-Vo/nVt) - Is = I_load   (per diode, Vo = Vout/2).
Diode parameters marked (assumed) are typical values recalled from data
sheets, NOT verified against the current data sheets.
"""
import math, cmath

F = 915e6
W = 2 * math.pi * F
VT = 0.02585

def bessel_ratio(x, n=400):
    """returns ln(I0(x)), I1(x)/I0(x) by numerical integration (exp-scaled)."""
    s0 = s1 = 0.0
    for k in range(n):
        th = math.pi * (k + 0.5) / n
        e = math.exp(x * (math.cos(th) - 1.0))
        s0 += e
        s1 += e * math.cos(th)
    return x + math.log(s0 / n), s1 / s0

def solve(p_av_dbm, zs, cj_tot, rs_tot, isat, n, rl, extra_loss_db=0.0, iextra=None):
    """zs: source impedance seen by the diode pair (50 ohm + series parts).
    cj_tot: both junctions + package + pads in parallel. rs_tot: series R of the pair.
    Returns (Vj_pk, Vout_dc)."""
    p = 1e-3 * 10 ** ((p_av_dbm - extra_loss_db) / 10)
    voc = 2 * math.sqrt(2 * 50 * p)            # open-circuit peak voltage of the 50 ohm source
    nvt = n * VT
    vj, vout = 0.0, 0.0
    g = 2 * isat / nvt                          # small-signal conductance of the pair
    for _ in range(400):
        zd = rs_tot + 1 / (g + 1j * W * cj_tot)
        vj_new = abs(voc * (1 / (g + 1j * W * cj_tot)) / (zs + zd))
        vj = 0.7 * vj + 0.3 * vj_new
        x = vj / nvt
        lnI0, r10 = bessel_ratio(x)
        # per-diode DC: lnI0 - Vo/nvt = ln(1 + IL/Is), IL = 2*Vo/RL  -> solve Vo by bisection
        lo, hi = 0.0, max(vj, 1e-9)
        for _ in range(60):
            vo = 0.5 * (lo + hi)
            il = 2 * vo / rl + (iextra(2 * vo) if iextra else 0.0)
            if lnI0 - vo / nvt > math.log(1 + il / isat):
                lo = vo
            else:
                hi = vo
        il = 2 * vo / rl + (iextra(2 * vo) if iextra else 0.0)
        g1 = 2 * (il + isat) * r10 / max(vj, 1e-12)   # fundamental conductance, one diode
        g = 0.7 * g + 0.3 * (2 * g1)
        vout = 2 * vo
    return vj, vout

def counts(v):
    return min(4095, v / 3.3 * 4095)

# ---------------- rev1 as built (reworked): Cc1 10 pF, BAT854S doubler, R1 100k ----------
REV1 = dict(zs=50 + 1 / (1j * W * 10e-12),      # 50 ohm source + Cc1 10 pF
            cj_tot=2 * 8e-12,                   # (assumed) ~8 pF per junction at 0 V
            rs_tot=2.0,                         # (assumed)
            isat=1e-7, n=1.05,                  # (assumed) Is ~0.1 uA
            rl=100e3)

# ---------------- rev2: Cc1 100 pF + Ld1 33 nH (0805), SMS7630-005LF doubler, R1 39k ------------
LD = 33e-9
REV2 = dict(zs=50 + 1j * W * LD + W * LD / 40 + 1 / (1j * W * 100e-12),   # inductor Q ~40 (assumed)
            cj_tot=2 * 0.14e-12 + 0.55e-12,     # (assumed) 2 x Cj0 0.14 pF + package/0805 pads ~0.55 pF
            rs_tot=10.0,                        # (assumed) Rs 20 ohm each, in parallel
            isat=5e-6, n=1.05,                  # (assumed) data sheet SPICE values
            rl=39e3)
AMP_GAIN = 1 + 39.0 / 10.0

def agc_current(v_raw, hfe=100.0, r8=22e3, vd3=0.55, vbe=0.65, rsat=30.0):
    """Static AGC law (assumed): D3 peak-holds AMP_OUT on C6, R8 feeds the base of Q1,
    Q1 sinks hfe*Ib from DET_RAW (limited by saturation: not more than v_raw/rsat)."""
    vamp = min(3.25, v_raw * AMP_GAIN)
    ib = max(0.0, (vamp - vd3 - vbe) / r8)
    return min(hfe * ib, v_raw / rsat)

if __name__ == '__main__':
    print('rev1 fit: coupling loss reader -> tag antenna port, tag lying on the reader antenna')
    meas = {21: 408, 25: 668, 0: None}
    best = None
    for l10 in range(60, 200):
        loss = l10 / 10
        err = 0
        for pr, c in meas.items():
            if c:
                err += (math.log(counts(solve(pr - loss, **REV1)[1]) / c)) ** 2
        if best is None or err < best[0]:
            best = (err, loss)
    loss = best[1]
    print('  best-fit coupling loss %.1f dB (Is 0.1 uA, Cj 8 pF assumed)' % loss)
    for pr in (0, 15, 21, 25, 26, 30):
        vj, vo = solve(pr - loss, **REV1)
        print('  reader %2d dBm -> P_av %+6.1f dBm: Vj %.3f V, DET_IN %.3f V = %4.0f counts  (measured: %s)'
              % (pr, pr - loss, vj, vo, counts(vo), meas.get(pr, '-')))
    print()
    print('rev2 estimate (detector matched with Ld1, no AGC action, amp gain %.1f):' % AMP_GAIN)
    print('  P_av dBm   Vj pk    DET_RAW      DET_IN (amp)   counts   reader dBm at the fitted coupling loss')
    for pav in (-40, -35, -30, -27, -25, -22, -20, -18, -15, -12, -10, -5, 0, 5, 10, 15):
        vj, vo = solve(pav, **REV2, extra_loss_db=1.0)   # 1 dB: switch + 0R links (assumed)
        vamp = min(3.25, vo * AMP_GAIN)
        print('  %+5d     %.3f V  %7.1f mV   %7.1f mV    %5.0f   %+6.1f'
              % (pav, vj, vo * 1e3, vamp * 1e3, counts(vamp), pav + loss))
    print()
    print('rev2 with the AGC (Q1, static law, hFE 100 assumed): carrier level and a PIE low at 10 % / 20 % amplitude')
    print('  P_av dBm   DET_RAW     DET_IN    counts   Q1 current   low(-20 dB)/peak  low(-14 dB)/peak   reader dBm')
    for pav in (-25, -20, -15, -10, -5, 0, 5, 10, 15, 18):
        vj, vo = solve(pav, **REV2, extra_loss_db=1.0, iextra=agc_current)
        iq = agc_current(vo)
        # during a PIE low the AGC holds (C6): Q1 keeps sinking the same current (or saturates)
        hold = lambda v, iq=iq: min(iq, v / 30.0)
        lo20 = solve(pav - 20, **REV2, extra_loss_db=1.0, iextra=hold)[1]
        lo14 = solve(pav - 14, **REV2, extra_loss_db=1.0, iextra=hold)[1]
        vamp = min(3.25, vo * AMP_GAIN)
        print('  %+5d    %7.1f mV  %7.1f mV  %5.0f   %8.3f mA      %5.1f %%          %5.1f %%        %+6.1f'
              % (pav, vo * 1e3, vamp * 1e3, counts(vamp), iq * 1e3, 100 * lo20 / vo, 100 * lo14 / vo, pav + loss))
    # sensitivity = P_av where DET_IN reaches 200 counts
    for name, gain in (('with amp', AMP_GAIN), ('amp bypassed', 1.0)):
        lo, hi = -60.0, 0.0
        for _ in range(40):
            mid = 0.5 * (lo + hi)
            if counts(min(3.25, solve(mid, **REV2, extra_loss_db=1.0)[1] * gain)) >= 200:
                hi = mid
            else:
                lo = mid
        print('  200 counts reached at P_av = %.1f dBm (%s) -> reader %.1f dBm at the fitted coupling'
              % (hi, name, hi + loss))
    lo, hi = -40.0, 30.0
    for _ in range(40):
        mid = 0.5 * (lo + hi)
        if counts(solve(mid, **REV1)[1]) >= 200:
            hi = mid
        else:
            lo = mid
    print('  rev1 model: 200 counts at P_av = %.1f dBm -> reader %.1f dBm' % (hi, hi + loss))
    print()
    print('small-signal step-up Vj / Voc(source):  rev1 %.3f   rev2 %.2f'
          % (solve(-50, **REV1)[0] / (2 * math.sqrt(2 * 50 * 1e-8)),
             solve(-50, **REV2)[0] / (2 * math.sqrt(2 * 50 * 1e-8))))
    zd = REV2['rs_tot'] + 1 / (2 * REV2['isat'] / (1.05 * VT) + 1j * W * REV2['cj_tot'])
    print('rev2 small-signal diode-pair impedance at 915 MHz: %.1f %+.1fj ohm; Ld1 reactance +%.0fj' % (zd.real, zd.imag, W * LD))
    zin = zd + 1j * W * LD + W * LD / 40 + 1 / (1j * W * 100e-12)
    gam = (zin - 50) / (zin + 50)
    print('rev2 detector input impedance (small signal) %.1f %+.1fj ohm, |S11| %.2f (%.1f dB)' % (zin.real, zin.imag, abs(gam), 20 * math.log10(abs(gam))))
    for f in (902e6, 928e6):
        w = 2 * math.pi * f
        zd = REV2['rs_tot'] + 1 / (2 * REV2['isat'] / (1.05 * VT) + 1j * w * REV2['cj_tot'])
        zin = zd + 1j * w * LD + w * LD / 40 + 1 / (1j * w * 100e-12)
        gam = (zin - 50) / (zin + 50)
        print('   at %.0f MHz: %.1f %+.1fj ohm, |S11| %.1f dB' % (f / 1e6, zin.real, zin.imag, 20 * math.log10(abs(gam))))
