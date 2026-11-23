"""ht008.py - HTOOL HT008 signal generator (MAX2871, 23.5-6000 MHz) and the tag's detector level.

For tuning the rev2 detector match: generator on the tag's SMA, detector level read from the MCU.

    python ht008.py                          generator identity and state
    python ht008.py set 915 [-4] [--ch 1]    frequency in MHz, level in dBm, output on
    python ht008.py off                      output off (do this before connecting or soldering)
    python ht008.py level                    detector level now (ADC counts on PA1)
    python ht008.py levels [915]             detector level above idle at each level of the channel
    python ht008.py sweep 860 960 5 [-4]     detector level above idle against frequency
    options: --port COMxx (default: the CH340 found by USB ID 1A86:7523), --ch 1|2

Generator (manual: SCPI, 115200 8N1, lines end CR LF; needs firmware V6.0.0, older firmware did
not answer): the first command must be *IDN?. Channel 1 (its own SMA) has four levels,
-4 / -1 / 2 / 5 dBm; channel 2 (the other SMA) -25 ... -15 dBm in 1 dB steps. The level is not
calibrated and the output has harmonics, which add to the detector reading below about 300 MHz:
trust changes, not absolute values. Set commands return nothing.

Detector level: ADC1->DR (0x50000040) read with J-Link Commander, MCU not halted. The firmware
keeps the ADC free-running on PA1 (DET_IN). Idle is the bias pedestal, about 258 counts on rev2.
"""
import os
import re
import statistics
import subprocess
import sys
import tempfile
import time

import serial
from serial.tools import list_ports

JLINK = os.environ.get('JLINK', 'JLink')                                  # J-Link Commander (AGENTS.md)
CH1_LEVELS = (-4, -1, 2, 5)
CH2_LEVELS = tuple(range(-25, -14))


def find_port():
    ports = [p.device for p in list_ports.comports() if p.vid == 0x1A86 and p.pid == 0x7523]
    if not ports:
        raise RuntimeError('no CH340 serial port (1A86:7523) - is the HT008 plugged in?')
    return ports[0]


class HT008:
    def __init__(self, port=None):
        self.s = serial.Serial(port or find_port(), 115200, timeout=0.3)
        time.sleep(0.4)
        self.idn = self.q('*IDN?', 1.0) or self.q('*IDN?', 1.0)      # must come first: enters SCPI mode
        if not self.idn:
            name = self.s.port
            self.s.close()
            raise RuntimeError('HT008 does not answer *IDN? on %s (switched on? firmware older than V6.0.0? '
                               'power-cycle it if the vendor PC program was used)' % name)

    def q(self, line, wait=0.5):
        self.s.reset_input_buffer()
        self.s.write((line + '\r\n').encode())
        time.sleep(wait)
        return self.s.read(400).decode('ascii', 'replace').strip()

    def set(self, mhz=None, dbm=None, ch=1, on=None):
        if dbm is not None:
            self.q('GENErator:AMPL %d,%d' % (ch, dbm))
        if mhz is not None:
            self.q('GENErator:POINt %g' % mhz)
        if on is not None:
            self.q('GENErator:STATus %s' % ('ON' if on else 'OFF'))

    def state(self):
        """(output 'ON' / 'OFF', frequency in MHz, 'channel, dBm') as the generator reports them."""
        return (self.q('GENErator:STATus?').strip('"'), self.q('GENErator:POINt?'),
                self.q('GENErator:AMPL?').strip('"'))

    def close(self):
        self.s.close()


def detector(n=30, gap_ms=5):
    """(mean, min, max) of n ADC readings of DET_IN, taken over SWD without halting the MCU."""
    fd, scr = tempfile.mkstemp(suffix='.jlink')
    try:
        with os.fdopen(fd, 'w') as fh:
            fh.write('connect\n' + ('mem32 0x50000040 1\nsleep %d\n' % gap_ms) * n + 'exit\n')
        out = subprocess.run([JLINK, '-device', 'STM32G431CB', '-if', 'SWD', '-speed', '4000', '-autoconnect', '1',
                              '-NoGui', '1', '-CommanderScript', scr], capture_output=True, text=True).stdout
    finally:
        os.remove(scr)
    v = [int(m, 16) for m in re.findall(r'^50000040 = ([0-9A-Fa-f]+)', out, re.M)]
    if not v:
        raise RuntimeError('no ADC readings over the J-Link (connected? tag powered?)')
    return round(statistics.mean(v), 1), min(v), max(v)


def run_points(g, points, ch):
    """Detector level above idle for each (MHz, dBm); the output is switched off again afterwards."""
    g.set(mhz=points[0][0], dbm=points[0][1], ch=ch, on=False)
    time.sleep(0.5)
    idle = detector()[0]
    print('output off: %.1f counts (idle)' % idle)
    best = None
    try:
        g.set(on=True)
        for mhz, dbm in points:
            g.set(mhz=mhz, dbm=dbm, ch=ch)
            time.sleep(0.4)
            up = detector(15)[0] - idle
            if best is None or up > best[2]:
                best = (mhz, dbm, up)
            print('%7.1f MHz %+3d dBm  %+7.1f  %s' % (mhz, dbm, up, '#' * int(max(0.0, up) / 4)))
    finally:
        g.set(on=False)
    print('highest: %+.1f counts at %.1f MHz, %+d dBm; output %s' % (best[2], best[0], best[1], g.state()[0]))


def main(argv):
    opts = {}
    for k in ('--port', '--ch'):
        if k in argv:
            i = argv.index(k)
            opts[k] = argv[i + 1]
            del argv[i:i + 2]
    ch = int(opts.get('--ch', 1))
    levels = CH1_LEVELS if ch == 1 else CH2_LEVELS
    cmd = argv[0] if argv else 'state'
    if cmd not in ('state', 'off', 'set', 'level', 'levels', 'sweep'):
        print(__doc__)
        return
    if cmd == 'level':
        print('detector %.1f counts (%d-%d)' % detector())
        return
    g = HT008(opts.get('--port'))
    try:
        if cmd == 'state':
            print(g.idn)
            print('output %s, %s MHz, channel/level %s' % g.state())
        elif cmd == 'off':
            g.set(on=False)
            print('output %s' % g.state()[0])
        elif cmd == 'set':
            g.set(mhz=float(argv[1]), dbm=int(argv[2]) if len(argv) > 2 else None, ch=ch, on=True)
            print('output %s, %s MHz, channel/level %s' % g.state())
        elif cmd == 'levels':
            mhz = float(argv[1]) if len(argv) > 1 else 915.0
            run_points(g, [(mhz, d) for d in levels], ch)
        else:
            a, b, step = float(argv[1]), float(argv[2]), float(argv[3])
            dbm = int(argv[4]) if len(argv) > 4 else levels[0 if ch == 1 else -1]
            run_points(g, [(a + i * step, dbm) for i in range(int(round((b - a) / step)) + 1)], ch)
    finally:
        g.close()


if __name__ == '__main__':
    main(sys.argv[1:])
