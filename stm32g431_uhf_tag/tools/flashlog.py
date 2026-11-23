"""flashlog.py - read (or clear) the event log the tag keeps in its flash.

    python flashlog.py [COMxx] [out.txt]      dump the log, oldest first, into out.txt (default: stdout)
    python flashlog.py [COMxx] [out.txt] --all  rev2 (SPI flash): everything since the last clear,
                                              not only the last 64 KB
    python flashlog.py [COMxx] --clear        erase it (rev2: a clear marker, nothing older is shown)
    (default port: the tag's USB console, found by USB ID 0483:5740; else COM52)

The tag answers console commands only while no reader is talking to it, so stop the reader first.
Firmware side: tag.c "persistent event log" (console L, L c, L 0|1, L v 0-2, L t N; rev2 also
L a, L k N, L i). On rev2 the log is in the 16 MB SPI flash and plain `L` shows the last 64 KB.
"""
import sys
import time

import serial

import tagport


def main():
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    port = args[0] if args and args[0].upper().startswith('COM') else tagport.find()
    out = next((a for a in args if not a.upper().startswith('COM')), None)
    s = serial.Serial(port, 115200, timeout=0.05)
    time.sleep(0.3)
    s.reset_input_buffer()
    if '--clear' in sys.argv:
        s.write(b'L c\n')
        until, timeout = (b'OK L c', b'ERR L c'), 10.0
    else:
        s.write(b'L a\n' if '--all' in sys.argv else b'L\n')
        until, timeout = (b'FLOG END', b'FLOG ABORTED'), (600.0 if '--all' in sys.argv else 60.0)
    end = time.time() + timeout
    buf, lines, inside, last = b'', [], False, None
    while time.time() < end and last is None:
        buf += s.read(65536)
        while b'\n' in buf:
            raw, buf = buf.split(b'\n', 1)
            raw = raw.strip()
            if any(u in raw for u in until):        # older firmware could append it to a cut-off line
                last = raw.decode('ascii', 'replace')
                break
            if raw.startswith(b'FLOG BEGIN'):
                inside = True
            elif inside and raw:
                lines.append(raw.decode('ascii', 'replace'))
    s.close()
    if last is None:
        sys.exit('no answer from the tag (is a reader still talking to it?)')
    if '--clear' in sys.argv:
        print(last)
        return
    text = '\n'.join(lines) + ('\n' if lines else '')
    if out:
        with open(out, 'w') as f:
            f.write(text)
        print('%s: %d lines -> %s' % (last, len(lines), out))
    else:
        sys.stdout.write(text)
        print(last, file=sys.stderr)


if __name__ == '__main__':
    main()
