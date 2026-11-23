"""tagser.py - talk to the tag MCU (diag / tag firmware).
Replies come back on the MCU's UART (COM52).  Commands are sent either over the UART or, when
the PC->MCU serial wire is not working, by writing the firmware's `g_cmd` mailbox byte over SWD
with J-Link Commander (via_swd=True, the default since 2026-11-11)."""
import os
import subprocess
import time
import serial

HERE = os.path.dirname(os.path.abspath(__file__))
BUILD = os.path.normpath(os.path.join(HERE, '..', 'build'))
JLINK = os.environ.get('JLINK', 'JLink')                                  # J-Link Commander (AGENTS.md)
NM = os.environ.get('ARM_GCC_PREFIX', 'arm-none-eabi') + '-nm'


def symbol(app, name):
    out = subprocess.run([NM, os.path.join(BUILD, app + '.elf')], capture_output=True, text=True).stdout
    for line in out.splitlines():
        f = line.split()
        if len(f) == 3 and f[2] == name:
            return int(f[0], 16)
    raise KeyError(name)


def jlink(script, timeout=60):
    path = os.path.join(BUILD, 'cmd.jlink')
    with open(path, 'w') as f:
        f.write(script)
    return subprocess.run([JLINK, '-device', 'STM32G431CB', '-if', 'SWD', '-speed', '4000', '-autoconnect', '1',
                           '-NoGui', '1', '-CommanderScript', path], capture_output=True, text=True, timeout=timeout).stdout


class Tag:
    def __init__(self, port='COM52', baud=115200, app="diag", via_swd=False):
        self.s = serial.Serial(port, baud, timeout=0.2)
        self.via_swd = via_swd
        self.cmd_addr = symbol(app, 'g_cmd') if via_swd else None
        time.sleep(0.05)
        self.s.reset_input_buffer()

    def close(self):
        self.s.close()

    def send(self, ch):
        if self.via_swd:
            jlink('connect\nw1 0x%08X 0x%02X\nexit\n' % (self.cmd_addr, ord(ch)))
        else:
            self.s.write(ch.encode())

    def ask(self, ch, wait=0.25):
        self.s.reset_input_buffer()
        self.send(ch)
        time.sleep(wait)
        return self.s.read(4000).decode('ascii', 'replace').strip()

    def stats(self):
        """Return dict(min, max, mean, mod) from the diag firmware's 's' command."""
        t = self.ask('s')
        try:
            return {k: int(v) for k, v in (kv.split('=') for kv in t.split()[1:])}
        except ValueError:
            return {'raw': t}

    def arm_capture(self, ch='c'):
        self.s.reset_input_buffer()
        self.send(ch)

    def read_capture(self, timeout=20.0):
        """After arm_capture(): returns (samples bytes, header value) or (None, text)."""
        end = time.time() + timeout
        buf = b''
        while time.time() < end:
            buf += self.s.read(8192)
            if b'END' in buf or b'TIMEOUT' in buf:
                break
        text = buf.decode('ascii', 'replace')
        if 'CAP TIMEOUT' in text or 'END' not in text:
            return None, text.strip()[:200]
        head, _, rest = text[text.index('CAP '):].partition('\n')
        val = int(head.split()[2])
        hexs = ''.join(rest[:rest.index('END')].split())
        return bytes.fromhex(hexs), val
