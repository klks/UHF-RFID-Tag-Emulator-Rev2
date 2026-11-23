#!/usr/bin/env python3
"""Grounded coplanar waveguide (conductor-backed CPW) impedance, quasi-static closed form
(Wadell, Transmission Line Design Handbook, sec. 3.4.3; same formula as the common online calculators):
  k  = w / (w + 2 s),  k1 = tanh(pi w / 4h) / tanh(pi (w + 2 s) / 4h)
  eps_eff = (1 + er * A) / (1 + A),  A = K(k')/K(k) * K(k1)/K(k1')
  Z0 = 60 pi / sqrt(eps_eff) / (K(k)/K(k') + K(k1)/K(k1'))
Zero copper thickness; 35 um copper lowers Z0 by roughly 1-2 ohm. er of FR-4 assumed 4.4 +- 0.2."""
import math

def K(k):
    a, b = 1.0, math.sqrt(1 - k * k)
    for _ in range(40):
        a, b = (a + b) / 2, math.sqrt(a * b)
    return math.pi / (2 * a)

def cpwg(w, s, h, er):
    k = w / (w + 2 * s)
    k1 = math.tanh(math.pi * w / (4 * h)) / math.tanh(math.pi * (w + 2 * s) / (4 * h))
    kp, k1p = math.sqrt(1 - k * k), math.sqrt(1 - k1 * k1)
    A = K(kp) / K(k) * K(k1) / K(k1p)
    ee = (1 + er * A) / (1 + A)
    return 60 * math.pi / math.sqrt(ee) / (K(k) / K(kp) + K(k1) / K(k1p)), ee

def microstrip(w, h, er):
    u = w / h
    ee = (er + 1) / 2 + (er - 1) / 2 / math.sqrt(1 + 12 / u)
    if u < 1:
        return 60 / math.sqrt(ee) * math.log(8 / u + u / 4), ee
    return 120 * math.pi / math.sqrt(ee) / (u + 1.393 + 0.667 * math.log(u + 1.444)), ee

if __name__ == '__main__':
    h = 1.6
    print('grounded CPW on 1.6 mm FR-4 (2 layers), Z0 in ohm:')
    print('  w mm   gap mm   er 4.2   er 4.4   er 4.6   eps_eff(4.4)')
    for w, s in ((1.0, 0.15), (1.0, 0.2), (1.2, 0.2), (1.4, 0.2), (1.2, 0.25), (1.4, 0.25), (1.5, 0.25), (1.4, 0.3), (1.6, 0.3), (1.8, 0.35), (2.0, 0.35)):
        z = [cpwg(w, s, h, er)[0] for er in (4.2, 4.4, 4.6)]
        print('  %.2f   %.2f     %5.1f    %5.1f    %5.1f     %.2f' % (w, s, z[0], z[1], z[2], cpwg(w, s, h, 4.4)[1]))
    print('plain microstrip on 1.6 mm FR-4 for comparison: w 3.0 mm -> %.1f ohm, w 1.4 mm -> %.1f ohm' % (microstrip(3.0, h, 4.4)[0], microstrip(1.4, h, 4.4)[0]))
    lam = 299.79 / 0.915 / math.sqrt(cpwg(1.4, 0.25, h, 4.4)[1])
    print('guided wavelength at 915 MHz: %.0f mm' % lam)
