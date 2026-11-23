"""fwupdate.py - install new tag firmware over the USB console (app/fwimg.h, "U" commands).

    python fwupdate.py [build/tag.bin] [--port COMxx] [--no-install]
    python fwupdate.py --info               what runs and what the update slots hold
    python fwupdate.py --rollback           go back to the firmware before the last install
    python fwupdate.py --dfu                reset into the ST system bootloader (USB DFU)

Sends the image (made by build.sh via fwimage.py) into the SPI flash's slot NEW, 64 bytes per
line, each acknowledged; the tag checks the whole image's CRC, then resets and the bootloader
installs it, keeping the old firmware in slot PREV. The new firmware runs on trial and confirms
itself after 3 s; this tool waits for that and prints the result. A firmware that does not get
that far is replaced by the old one after 3 tries (or at once with --rollback).
Needs a board with an SPI flash (rev2); the image must be built for the board it is sent to.
"""
import argparse
import os
import sys
import time

import serial

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import fwimage   # noqa: E402
import tagport   # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
CHUNK = 64


class Console:
    def __init__(self, port):
        self.port = port
        self.s = serial.Serial(port, 115200, timeout=0.05)
        time.sleep(0.2)
        self.s.reset_input_buffer()
        self.buf = b''

    def close(self):
        try:
            self.s.close()
        except serial.SerialException:
            pass

    def lines(self, timeout):
        end = time.time() + timeout
        while time.time() < end:
            self.buf += self.s.read(max(1, self.s.in_waiting))
            while b'\n' in self.buf:
                ln, self.buf = self.buf.split(b'\n', 1)
                yield ln.decode(errors='replace').strip()

    def ask(self, cmd, until, timeout=3.0):
        """Send cmd; return the lines up to and including the first starting with one of `until`."""
        self.s.write((cmd + '\n').encode())
        got = []
        for ln in self.lines(timeout):
            got.append(ln)
            if ln.startswith(until):
                return got
        raise TimeoutError('no answer to %r (got %r)' % (cmd, got[-3:]))

    def reply(self, cmd, timeout=3.0):
        """The OK / ERR line answering a U command."""
        ln = self.ask(cmd, ('OK U', 'ERR U', 'ERR'), timeout)[-1]
        if not ln.startswith('OK'):
            raise RuntimeError(ln)
        return ln

    def info(self):
        return [ln for ln in self.ask('U i', ('FW slot PREV', 'FW slots none'))
                if ln.startswith('FW ')]


def running_version(info):
    for ln in info:
        if ln.startswith('FW running'):
            return int(ln.split('version=')[1].split()[0])
    return None


def slot_state(info, name):
    for ln in info:
        if ln.startswith('FW slot ' + name):
            return ln.split('state=')[1].split()[0] if 'state=' in ln else 'empty'
    return None


def reconnect(port, timeout=20.0):
    """Wait for the tag's console to come back after a reset (an install takes a few seconds)."""
    end = time.time() + timeout
    time.sleep(1.0)
    while time.time() < end:
        p = tagport.usb_ports()
        if p:
            try:
                return Console(p[0])
            except serial.SerialException:
                pass
        time.sleep(0.3)
    raise TimeoutError('the tag console did not come back within %.0f s' % timeout)


def reset(con, cmd):
    """A command that resets the tag: its port may vanish before (or while) the reply is read."""
    try:
        print(con.reply(cmd))
    except (serial.SerialException, TimeoutError):
        pass
    con.close()


def send(con, img):
    magic, size, c, version, board = fwimage.info(img)[:5]
    con.reply('U b %X %X %X %X' % (size, c, version, board), timeout=5.0)
    t0 = time.time()
    o, retries = 0, 0
    while o < size:
        try:
            con.reply('U w %X %s' % (o, img[o:o + CHUNK].hex().upper()), timeout=3.0)
            o += CHUNK
        except (RuntimeError, TimeoutError) as e:
            # A line garbled on the way (seen once in ~10 transfers, 2026-11-23): end whatever the
            # tag holds, then go on from the offset it expects. U e checks the whole image's CRC.
            retries += 1
            if retries > 20:
                raise
            con.s.write(b'\n')
            time.sleep(0.2)
            con.s.reset_input_buffer()
            con.buf = b''
            print('\n  resending (%s)' % str(e)[:70])
            if 'expect' in str(e):
                o = int(str(e).split('expect')[1].split()[0], 16)
            continue
        if (o // CHUNK) % 128 == 0:
            print('\r  sent %3d %%' % (100 * o // size), end='', flush=True)
    print('\r  sent 100 %% (%d bytes in %.1f s%s)' % (size, time.time() - t0,
                                                   ', %d lines resent' % retries if retries else ''))
    con.reply('U e', timeout=10.0)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('image', nargs='?', default=os.path.join(HERE, '..', 'build', 'tag.bin'))
    ap.add_argument('--port')
    ap.add_argument('--info', action='store_true')
    ap.add_argument('--rollback', action='store_true')
    ap.add_argument('--dfu', action='store_true')
    ap.add_argument('--no-install', action='store_true', help='send and check only; installs at the next reset')
    a = ap.parse_args()
    port = a.port or tagport.find()
    con = Console(port)
    if a.info:
        print('\n'.join(con.info()))
        return
    if a.dfu:
        print(con.reply('U d'))
        print('The tag is now the ST USB DFU device ("STM32 BOOTLOADER"); a power cycle or an SWD reset ends it.')
        return
    if a.rollback:
        before = running_version(con.info())
        reset(con, 'U p')
        con = reconnect(port)
        info = con.info()
        print('\n'.join(info))
        print('rolled back' if running_version(info) != before else 'NOT rolled back (no previous firmware?)')
        return
    img = open(a.image, 'rb').read()
    probs = fwimage.check(img)
    if probs:
        raise SystemExit('%s: %s' % (a.image, '; '.join(probs)))
    version = fwimage.info(img)[3]
    print('image:', fwimage.describe(img))
    print('\n'.join(con.info()))
    try:
        send(con, img)
    except BaseException:                            # also Ctrl-C: let the tag resume its log now
        try:
            con.s.write(b'\nU a\n')
        except serial.SerialException:
            pass
        raise
    print('received and checked by the tag')
    if a.no_install:
        return
    reset(con, 'U r')
    print('installing ...')
    con = reconnect(port)
    try:
        info = con.info()
    except TimeoutError:
        raise SystemExit('FAILED: the new firmware does not answer (hung?). It runs on trial: after 3 '
                         'watchdog resets (~100 s) the bootloader puts the old one back; check with --info.')
    if running_version(info) != version:
        print('\n'.join(info))
        raise SystemExit('FAILED: the tag runs version %s, not %d' % (running_version(info), version))
    time.sleep(3.5)                                  # FW_CONFIRM_MS
    info = con.info()
    print('\n'.join(info))
    st = slot_state(info, 'NEW')
    print('OK: version %d installed and confirmed' % version if st == 'ok'
          else 'installed, but slot NEW is "%s" (not confirmed yet?)' % st)


if __name__ == '__main__':
    main()
