"""tag_gui.py - control panel for the UHF Gen2 tag emulator (STM32G431, app/tag.c).

Talks to the tag's line console on its serial port (115200 8N1). Shows what the tag currently
holds - i.e. what the reader under test has done to it - lets you set or reset it, arm fault
injection, and watch a timestamped log of every command the reader sends (passwords included):

    python tag_gui.py [COMxx]            open the window (default: the tag's USB console,
                                         found by USB ID 0483:5740; else COM52)
    python tag_gui.py COMxx --selftest   connect, round-trip values through the console, exit

Console commands used (see the comment above console_line() in tag.c):
    d  r  w B A HHHH..  l DDDDD  k  f  h  z  p  y  e  x  v  t  s  save
"""
import json
import os
import queue
import random
import sys
import threading
import time
import tkinter as tk

import tagport
import sniff_decode
from tkinter import ttk, messagebox, filedialog

import serial
from serial.tools import list_ports

LOCK_NAMES = ['open', 'permanently open', 'locked (password)', 'permalocked']
LOCK_FIELDS = ['Kill password', 'Access password', 'EPC', 'TID', 'User']
PROTO_CMD = {'gen2': 'M gen2', '6b': 'M 6b', 'sniff': 'M gen2 sniff'}
SNIFF_KINDS = [('RN16 (slots the reader ACKed)', 'q'), ('EPC (reply to ACK)', 'a'), ('RN16 incl. empty slots', 'Q'),
               ('Access replies (Req_RN / Read / Access)', 'r'), ('Any kind', '')]
CHATTER = ('TX RN16', 'ACK RN16', 'CAL ', 'STAT ', 'REQ_RN', 'RX QREP', 'RX QADJ', 'RX QUERY', 'RX ACK', 'NV saved',
           '6B RX ', '6B TX ', '6B store saved')
FLOOR_MIN, FLOOR_MAX = 20, 3000      # console 'g N' accepts this range (tag.c)
FAULT_KINDS = ['rn16', 'epc', 'reqrn', 'read', 'write', 'lock', 'kill', 'access']
FAULT_ACTIONS = ['silent', 'badcrc', 'error', 'late', 'wrongdata', 'nostore']
FAULT_HELP = {
    'silent': 'no reply at all',
    'badcrc': 'reply with a wrong CRC-16 (not for rn16, which has none)',
    'error': 'answer with the Gen2 error reply; param = error code (03 overrun, 04 locked, 0B power, 0F other)',
    'late': 'start the reply late; param = microseconds (hex)',
    'wrongdata': 'read: first word XOR param; write: store data XOR param but report success; epc: flip a bit',
    'nostore': 'write / lock / kill: report success but change nothing',
}
# Starting points that look like common chips: TID class / vendor / model as far as I know
# them, made-up serial numbers, and the chip's memory sizes (EPC capped at the emulator's 128 bits).
# Check a datasheet before relying on any of them.
PRESETS = {
    'Emulator default (C0FFEE)': dict(tid='E2FFF001C0FFEE42', epc='000000000C0FFEEBABE31337', user_words=8),
    'Impinj Monza R6 style': dict(tid='E2801160200012345678ABCD', epc='E28011602000000000001234', user_words=0),
    'Impinj Monza 4QT style': dict(tid='E28011052000123456789ABC', epc='E28011052000000000000000000012AB', user_words=32),
    'NXP UCODE 7 style': dict(tid='E2806810200000001234ABCD', epc='E2806810200000000000000000001234', user_words=0),
    'NXP UCODE 8 style': dict(tid='E2806894200000001234ABCD', epc='E2806894200000000000000000001234', user_words=0),
    'Alien Higgs-3 style': dict(tid='E200341200001234', epc='E20034120000000000001234', user_words=32),
}


# GS1 mask-designer / chip list (published by Digits, see "version" inside), used to name a TID and
# to build TIDs for real chip models: TID bits 0-7 = E2h, 8 = XTID, 9 = security, 10 = file,
# 11-19 = MDID, 20-31 = TMN (tag model number). Checked against a real Impinj Monza 4E: E280110C.
MDID_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'mdid_list.json')


def load_mdid_list(path=MDID_FILE):
    """Returns {manufacturer: [(model, mdid, tmn), ...]} for chips with a model number, and an
    index {(mdid, tmn): (manufacturer, 'model / model')} - a few chips share a model number (e.g.
    Monza R6-A and R6-B). Empty if the file is missing or unreadable."""
    by_maker, index = {}, {}
    try:
        with open(path, encoding='utf-8-sig') as f:
            data = json.load(f)
    except (OSError, ValueError):
        return by_maker, index
    for md in data.get('registeredMaskDesigners', []):
        try:
            mdid = int(md.get('mdid', ''), 2)
        except ValueError:
            continue
        maker = (md.get('manufacturer') or '').strip()
        for chip in md.get('chips', []):
            h = (chip.get('tmnHex') or '').strip()
            b = (chip.get('tmnBinary') or '').strip()
            try:
                tmn = int(h, 16) if h else int(b, 2) if b else None
            except ValueError:
                tmn = None
            if tmn is None:
                continue                        # listed without a model number: no TID can be built
            model = (chip.get('modelName') or '?').strip()
            by_maker.setdefault(maker, []).append((model, mdid, tmn))
            if (mdid, tmn) in index:
                index[(mdid, tmn)] = (maker, index[(mdid, tmn)][1] + ' / ' + model)
            else:
                index[(mdid, tmn)] = (maker, model)
    return by_maker, index


def tid_header(mdid, tmn, xtid=1):
    """First two TID words for a chip (E2h class)."""
    return '%04X%04X' % ((0xE2 << 8) | (xtid << 7) | (mdid >> 4), ((mdid & 0xF) << 12) | (tmn & 0xFFF))


def describe_tid(tid_hex, index):
    t = clean_hex(tid_hex)
    if len(t) < 8:
        return ''
    w = int(t[:8], 16)
    if (w >> 24) != 0xE2:
        return 'TID class %02X (not an E2 / EPCglobal TID)' % (w >> 24)
    mdid, tmn, xtid = (w >> 12) & 0x1FF, w & 0xFFF, (w >> 23) & 1
    maker, model = index.get((mdid, tmn), (None, None))
    what = '%s %s' % (maker, model) if maker else 'chip not in the GS1 list'
    return 'TID: %s  (MDID %03X, TMN %03X%s)' % (what, mdid, tmn, ', XTID' if xtid else '')


def describe_pc(pc_hex):
    """Gen2 PC word: bits 10h-14h EPC length in words, 15h UMI, 16h XI, 17h T (toggle), 18h-1Fh
    attribute bits (T=0, EPCglobal) or ISO AFI (T=1)."""
    try:
        pc = int(pc_hex, 16)
    except ValueError:
        return ''
    words_, umi, xi, t = pc >> 11, (pc >> 10) & 1, (pc >> 9) & 1, (pc >> 8) & 1
    return 'PC %04X = EPC %d words (%d bits), UMI %d, XI %d, %s %02X' % (
        pc, words_, 16 * words_, umi, xi, 'ISO AFI' if t else 'EPCglobal attributes', pc & 0xFF)


def decode_trace(vals):
    """Text lines for a raw edge trace from the tag ("a" console command): intervals between the
    falling edges the comparator captured, in 0.1 us, with markers 65535 = we sent an RN16,
    65534 = we sent an EPC, 65533 = receiver resynchronised after our reply (next value = time from
    the end of our reply to the reader's next edge, i.e. T2)."""
    frames, cur, after_rs = [], {'gap': None, 'iv': [], 'marks': []}, False
    for v in vals:
        if v in (65535, 65534):                             # the tag replied to the frame so far
            cur['marks'].append('-> tag sent %s' % ('RN16' if v == 65535 else 'EPC'))
            continue
        if v == 65533:                                      # what follows is the reader's next command
            frames.append(cur)
            cur = {'gap': None, 'iv': [], 'marks': []}
            after_rs = True
            continue
        if after_rs:
            cur['gap'] = 'T2 %.0f' % (v / 10.0)             # end of our reply -> reader's next edge
            after_rs = False
            continue
        us = v / 10.0
        if us > 120.0:                                      # longer than any in-frame interval: new frame
            frames.append(cur)
            cur = {'gap': '%.0f' % us, 'iv': [], 'marks': []}
        else:
            cur['iv'].append(us)
    frames.append(cur)
    names = {'1000': 'Query', '1001': 'QueryAdjust', '1010': 'Select'}
    access = {0xC0: 'NAK', 0xC1: 'Req_RN', 0xC2: 'Read', 0xC3: 'Write', 0xC4: 'Kill', 0xC5: 'Lock',
              0xC6: 'Access', 0xC7: 'BlockWrite', 0xC8: 'BlockErase', 0xE0: 'custom (E0xx)'}
    out = ['gap(us)   n  command        bits (hex)                          tag reply / intervals (us)']
    frames = [f for f in frames if f['iv'] or f['marks']]
    for f in frames:
        iv = f['iv']
        name, hexbits = '', ''
        if len(iv) >= 3:
            rtcal = 0.78 * (iv[0] + iv[1] - 12.5)
            trcal = iv[2] > iv[1]
            bits = ''.join('1' if x > rtcal / 2 else '0' for x in iv[3 if trcal else 2:])
            if bits:
                hexbits = '%X' % int(bits, 2) if len(bits) % 4 == 0 else bits
            if trcal and bits.startswith('1000'):
                name = 'Query'
            elif bits[:2] == '00' and len(bits) == 4:
                name = 'QueryRep'
            elif bits[:2] == '01' and len(bits) == 18:
                name = 'ACK'
            elif len(bits) >= 8 and int(bits[:8], 2) in access:
                name = access[int(bits[:8], 2)]
            else:
                name = names.get(bits[:4], '?')
            if len(hexbits) > 34:
                hexbits = hexbits[:31] + '...'
        detail = ' '.join(f['marks']) or ' '.join('%.0f' % x for x in iv[:12])
        out.append('%8s %3d  %-13s  %-34s  %s' % (f['gap'] or '-', len(iv), name, hexbits, detail))
    return out


def resize_words(text, words):
    """Hex text cut or zero-extended (at the end) to exactly `words` 16-bit words."""
    h = clean_hex(text)
    want = 4 * max(0, words)
    return h[:want] if len(h) >= want else h + '0' * (want - len(h))


def words_in(text):
    """16-bit words a hex text occupies, counting a partly typed last word."""
    return (len(clean_hex(text)) + 3) // 4


def clean_hex(text):
    return ''.join(c for c in text if c in '0123456789abcdefABCDEF').upper()


def words(hexstr):
    return [hexstr[i:i + 4] for i in range(0, len(hexstr), 4)]


class TagLink:
    """Serial link: a reader thread turns the port into a queue of text lines."""

    def __init__(self):
        self.ser = None
        self.lines = queue.Queue()
        self._stop = False
        self._thread = None

    def open(self, port):
        self.close()
        self.ser = serial.Serial(port, 115200, timeout=0.05)
        self._stop = False
        self._thread = threading.Thread(target=self._pump, daemon=True)
        self._thread.start()

    def close(self):
        self._stop = True
        if self._thread:
            self._thread.join(timeout=1.0)
            self._thread = None
        if self.ser:
            try:
                self.ser.close()
            except serial.SerialException:
                pass
            self.ser = None

    def _pump(self):
        buf = b''
        while not self._stop:
            try:
                buf += self.ser.read(4096)
            except (serial.SerialException, OSError, AttributeError):
                self.lines.put('!! serial port lost')
                return
            while b'\n' in buf:
                line, buf = buf.split(b'\n', 1)
                text = line.decode('ascii', 'replace').strip()
                if text:
                    self.lines.put(text)

    def send(self, line):
        self.ser.write((line + '\n').encode('ascii'))


class TagState:
    """The tag image as last reported by a dump."""

    def __init__(self):
        self.res = ['0000'] * 4
        self.epc_bank = []
        self.tid = []
        self.user = []
        self.lock = '00000'
        self.flags = {}
        self.vendor = {}
        self.board = {}
        self.faults = []
        self._faults_new = []
        self.complete = False

    def feed(self, line):
        """Returns True when `line` finished a dump."""
        p = line.split()
        if line.startswith('MEM RES'):
            self.res = p[2:]
            self._faults_new = []
        elif line.startswith('MEM EPC'):
            self.epc_bank = p[2:]
        elif line.startswith('MEM TID'):
            self.tid = p[2:]
        elif line.startswith('MEM USER'):
            self.user = p[2:]
        elif line.startswith('LOCK ') and len(p) == 2:
            self.lock = p[1]
        elif line.startswith('FLAGS '):
            self.flags = dict(kv.split('=', 1) for kv in p[1:] if '=' in kv)
        elif line.startswith('VENDOR '):
            self.vendor = dict(kv.split('=', 1) for kv in p[1:] if '=' in kv)
        elif line.startswith('BOARD '):                   # BOARD build=rev2 flash=EF4017 (or none)
            self.board = dict(kv.split('=', 1) for kv in p[1:] if '=' in kv)
        elif line.startswith('FAULT ') and not line.startswith('FAULT injected'):
            self._faults_new.append(line[6:])
        elif line.startswith('DUMP END'):
            self.faults = self._faults_new
            self.complete = True
            return True
        return False

    @property
    def pc(self):
        return self.epc_bank[1] if len(self.epc_bank) > 1 else '3000'

    @property
    def epc(self):
        """The EPC as its PC describes it (PC bits 15-11 = length in words)."""
        n = (int(self.pc, 16) >> 11) if self.pc else len(self.epc_bank[2:])
        return ''.join(self.epc_bank[2:2 + n])

    @property
    def epc_extra(self):
        """EPC bank words after the EPC (memory longer than the PC says; firmware from 2026-11-22)."""
        n = (int(self.pc, 16) >> 11) if self.pc else len(self.epc_bank[2:])
        return ''.join(self.epc_bank[2 + n:])

    def image(self):
        """Everything needed to recreate this tag, for saving to a file. "res_extra" (Reserved words 4 and
        up) and "epc_extra" (EPC memory after the EPC) only when the tag has them, so other images stay as before."""
        img = dict(format='uhf-tag-emulator image 1', epc=self.epc, pc_low='%03X' % (int(self.pc, 16) & 0x7FF),
                   kill=''.join(self.res[0:2]), access=''.join(self.res[2:4]), tid=''.join(self.tid),
                   user=''.join(self.user), lock=self.lock, killed=self.flags.get('killed') == '1',
                   nxp_config=self.vendor.get('nxpcfg', '0000'), psf=self.vendor.get('psf') == '1',
                   readprotect=self.vendor.get('readprotect') == '1', qt=self.vendor.get('qt', '0000'))
        if len(self.res) > 4:
            img['res_extra'] = ''.join(self.res[4:])
        if self.epc_extra:
            img['epc_extra'] = self.epc_extra
        return img


class B6State:
    """The ISO 18000-6B image as last reported by "B d" (firmware from 2026-11-23)."""
    SIZE = 224

    def __init__(self):
        self.mem = '00' * self.SIZE
        self.locks = set()
        self.state = {}
        self.complete = False
        self._mem = ''

    def feed(self, line):
        """Returns True when `line` finished a 6B dump."""
        p = line.split()
        if line.startswith('B6MEM ') and len(p) > 2:
            if p[1] == '0000':
                self._mem = ''
            self._mem += ''.join(p[2:])
        elif line.startswith('B6LOCK'):
            bits = bytes.fromhex(''.join(p[1:]))
            self.locks = {a for a in range(self.SIZE) if bits[a >> 3] & (0x80 >> (a & 7))}
        elif line.startswith('B6STATE'):
            self.state = dict(kv.split('=', 1) for kv in p[1:] if '=' in kv)
        elif line.startswith('B6 END'):
            if len(self._mem) == 2 * self.SIZE:
                self.mem = self._mem.upper()
            self.complete = True
            return True
        return False

    @property
    def uid(self):
        return self.mem[:16]

    def image(self):
        return dict(mem=self.mem, locked=sorted(self.locks))


def b6_apply_lines(mem, locks, old_mem=None, old_locks=None):
    """Console lines that make the tag's 6B image `mem` (448 hex digits) with byte locks `locks`;
    with old_* only what differs. Lines carry at most 32 bytes (the console takes 95 characters).
    Without old_locks (image load, tag state unknown) it starts with "B r", so locks the image does not
    have are cleared too (before 2026-11-23 a lock at byte 8 or above survived the load)."""
    mem = clean_hex(mem).upper()
    if len(mem) != 2 * B6State.SIZE:
        raise ValueError('6B memory: exactly %d bytes (%d hex digits), got %d digits' % (B6State.SIZE, 2 * B6State.SIZE, len(mem)))
    out = ['B r'] if old_locks is None else []          # factory: locks 0-7 only, set / cleared below
    a = 0
    while a < B6State.SIZE:
        if old_mem and mem[2 * a:2 * a + 2] == old_mem[2 * a:2 * a + 2]:
            a += 1
            continue
        b = a
        while b < B6State.SIZE and b - a < 32 and not (old_mem and mem[2 * b:2 * b + 2] == old_mem[2 * b:2 * b + 2]):
            b += 1
        out.append('B w %X %s' % (a, mem[2 * a:2 * b]))
        a = b
    for x in range(B6State.SIZE):
        want = x in locks
        if old_locks is None:
            if want or x < 8:
                out.append('B l %X %d' % (x, 1 if want else 0))
        elif want != (x in old_locks):
            out.append('B l %X %d' % (x, 1 if want else 0))
    return out


def parse_addr_list(text):
    """'0-7, 30, 40-43' (hex) -> set of addresses."""
    out = set()
    for part in text.replace(' ', '').split(','):
        if not part:
            continue
        if '-' in part:
            lo, hi = (int(x, 16) for x in part.split('-', 1))
            out.update(range(lo, hi + 1))
        else:
            out.add(int(part, 16))
    if any(not 0 <= a < B6State.SIZE for a in out):
        raise ValueError('lock addresses must be 00-DF')
    return out


def format_addr_list(addrs):
    out, s = [], sorted(addrs)
    i = 0
    while i < len(s):
        j = i
        while j + 1 < len(s) and s[j + 1] == s[j] + 1:
            j += 1
        out.append('%02X' % s[i] if i == j else '%02X-%02X' % (s[i], s[j]))
        i = j + 1
    return ', '.join(out)


def build_apply(v):
    """Console lines that make the tag hold exactly the values in dict `v`. Raises ValueError."""
    epc = resize_words(v['epc'], words_in(v['epc']))       # a partly typed last word is zero-filled
    if len(epc) > 124:
        raise ValueError('EPC: at most 31 words (124 hex digits, 496 bits)')
    kill, access = clean_hex(v['kill']), clean_hex(v['access'])
    if len(kill) != 8 or len(access) != 8:
        raise ValueError('Passwords are 8 hex digits each')
    epcx = clean_hex(v.get('epc_extra', ''))
    if len(epcx) % 4:
        raise ValueError('EPC memory after the EPC: whole words')
    if (len(epc) + len(epcx)) // 4 > 31:
        raise ValueError('EPC + the memory after it: at most 31 words')
    resx = clean_hex(v.get('res_extra', ''))
    if len(resx) % 4 or len(resx) // 4 > 8:
        raise ValueError('Reserved words 4+: 0 to 8 whole words (0 to 32 hex digits)')
    tid = clean_hex(v['tid'])
    if len(tid) % 4 or not 2 <= len(tid) // 4 <= 32:
        raise ValueError('TID: 2 to 32 whole words (8 to 128 hex digits)')
    uw = int(v['user_words'])
    if not 0 <= uw <= 32:
        raise ValueError('User memory: 0 to 32 words')
    user = resize_words(v['user'], words_in(v['user']))
    if len(user) // 4 > uw:
        raise ValueError('User data is %d words, more than the chosen User size (%d words)' % (len(user) // 4, uw))
    user = user + '0' * (uw * 4 - len(user))
    lock = v['lock']
    if len(lock) != 5 or any(c not in '0123' for c in lock):
        raise ValueError('lock state must be 5 digits 0-3')
    extra = int(clean_hex(v.get('pc_low', '0')) or '0', 16) & 0x07FF
    pc = ((len(epc) // 4) << 11) | extra            # PC bits 15..11 = EPC length in words
    cfg = int(clean_hex(v.get('nxp_config', '0')) or '0', 16)
    qt = int(clean_hex(v.get('qt', '0')) or '0', 16)
    if cfg > 0xFFFF or qt > 0xFFFF:
        raise ValueError('NXP config and QT words are 4 hex digits')
    # z: Reserved words / EPC memory words only when there are extra ones - firmware before 2026-11-22 takes two
    z = 'z %d %d' % (len(tid) // 4, uw)
    if resx or epcx:
        z += ' %d' % (4 + len(resx) // 4)
    if epcx:
        z += ' %d' % ((len(epc) + len(epcx)) // 4)
    out = [z, 'w 1 1 %04X' % pc]
    if epc:
        for i in range(0, len(epc) // 4, 16):           # keep console lines short
            out.append('w 1 %X ' % (2 + i) + ' '.join(words(epc)[i:i + 16]))
    for i in range(0, len(epcx) // 4, 16):
        out.append('w 1 %X ' % (2 + len(epc) // 4 + i) + ' '.join(words(epcx)[i:i + 16]))
    out.append('w 0 0 ' + ' '.join(words(kill + access)))
    if resx:
        out.append('w 0 4 ' + ' '.join(words(resx)))
    for i in range(0, len(tid) // 4, 16):            # keep console lines short
        out.append('w 2 %X ' % i + ' '.join(words(tid)[i:i + 16]))
    if uw:
        for i in range(0, uw, 16):                   # keep console lines short
            out.append('w 3 %X ' % i + ' '.join(words(user)[i:i + 16]))
    out.append('e %X %X %d %d' % (cfg, qt, 1 if v.get('psf') else 0, 1 if v.get('readprotect') else 0))
    out.append('l ' + lock)
    out.append('k %d' % (1 if v.get('killed') else 0))
    return out


class App:
    def __init__(self, root, port):
        self.root = root
        self.link = TagLink()
        self.state = TagState()
        self.b6 = B6State()
        self.pending = []            # console lines waiting to go out, one at a time
        self.waiting = None          # (line, deadline) of the command awaiting its answer
        self.on_idle = None          # called once when the pending queue has drained
        root.title('UHF Gen2 tag emulator')
        self._build(port)
        root.protocol('WM_DELETE_WINDOW', self.quit)
        root.after(50, self.tick)

    # ---------------- layout
    def _build(self, port):
        root = self.root
        top = ttk.Frame(root, padding=6)
        top.pack(fill='x')
        ttk.Label(top, text='Port').pack(side='left')
        ports = [p.device for p in list_ports.comports()]
        self.port = tk.StringVar(value=port)
        ttk.Combobox(top, textvariable=self.port, values=ports, width=10).pack(side='left', padx=4)
        self.btn_conn = ttk.Button(top, text='Connect', command=self.toggle_connect)
        self.btn_conn.pack(side='left')
        ttk.Label(top, text='   Protocol').pack(side='left')
        self.proto = tk.StringVar(value='gen2')
        for val, text in (('gen2', 'EPC Gen2'), ('6b', 'ISO 18000-6B'), ('sniff', 'Gen2 sniffer (listen only)')):
            ttk.Radiobutton(top, text=text, value=val, variable=self.proto,
                            command=lambda: self.queue([PROTO_CMD[self.proto.get()], 'd', 'B d'])).pack(side='left', padx=2)
        self.status = tk.StringVar(value='not connected')
        ttk.Label(top, textvariable=self.status).pack(side='left', padx=10)
        self.nv_state = tk.StringVar(value='')
        self.nv_label = ttk.Label(top, textvariable=self.nv_state)
        self.nv_label.pack(side='right', padx=6)
        self.trace_vals = None                       # collecting an edge trace when not None
        self.flog = None                             # collecting the flash log (L) when not None
        self.snif = None                             # collecting a SNIFFCAP block when not None
        self.snif_caps = []                          # (result line, raw block) of the captures received

        nb = ttk.Notebook(root)
        nb.pack(fill='x', padx=6)
        self._tab_contents(nb)
        self._tab_behaviour(nb)
        self._tab_faults(nb)
        self._tab_6b(nb)
        self._tab_sniff(nb)

        bt = ttk.Frame(root, padding=6)
        bt.pack(fill='x')
        for text, cmd in [('Read from tag', self.refresh), ('Write to tag', self.apply),
                          ('Un-kill', lambda: self.queue(['k 0', 'd'])), ('Unlock all', lambda: self.queue(['l 00000', 'd'])),
                          ('Factory reset', self.factory), ('Save now', lambda: self.queue(['save'])),
                          ('Edge trace...', self.arm_trace), ('Self-test', lambda: self.queue(['t'])),
                          ('Statistics', lambda: self.queue(['s'])),
                          ('Save image...', self.save_image), ('Load image...', self.load_image)]:
            ttk.Button(bt, text=text, command=cmd).pack(side='left', padx=2)

        lg = ttk.LabelFrame(root, text='Tag log (what the reader did; @ = ms since the tag started)', padding=4)
        lg.pack(fill='both', expand=True, padx=6, pady=(0, 6))
        bar = ttk.Frame(lg)
        bar.pack(fill='x')
        ttk.Label(bar, text='Detail:').pack(side='left')
        self.verbose = tk.IntVar(value=1)
        for val, text in ((0, 'access & security only'), (1, '+ our replies'), (2, '+ every command heard')):
            ttk.Radiobutton(bar, text=text, value=val, variable=self.verbose,
                            command=lambda: self.queue(['v %d' % self.verbose.get()])).pack(side='left', padx=3)
        self.quiet = tk.BooleanVar(value=False)
        ttk.Checkbutton(bar, text='Hide inventory chatter', variable=self.quiet).pack(side='left', padx=10)
        ttk.Button(bar, text='Clear', command=lambda: self.log.delete('1.0', 'end')).pack(side='right')
        ttk.Button(bar, text='Save log...', command=self.save_log).pack(side='right', padx=4)
        ttk.Button(bar, text='Clear flash log', command=self.clear_flash_log).pack(side='right', padx=4)
        ttk.Button(bar, text='Flash log...', command=lambda: self.queue(['L'])).pack(side='right', padx=4)
        self.log = tk.Text(lg, height=16, width=120, font=('Consolas', 9), wrap='none')
        sb = ttk.Scrollbar(lg, command=self.log.yview)
        self.log.configure(yscrollcommand=sb.set)
        sb.pack(side='right', fill='y')
        self.log.pack(fill='both', expand=True)
        self.log.tag_configure('bad', foreground='#b00020')
        self.log.tag_configure('cmd', foreground='#0b5394')
        self.log.tag_configure('dim', foreground='#888888')
        self.log.tag_configure('pwd', foreground='#6a1b9a', font=('Consolas', 9, 'bold'))
        self.log.tag_configure('fault', foreground='#c55a00')
        self.log.tag_configure('reader', foreground='#00796b', font=('Consolas', 9, 'bold'))

    def _tab_contents(self, nb):
        mem = ttk.Frame(nb, padding=6)
        nb.add(mem, text='Tag contents')
        self.v = {k: tk.StringVar() for k in ('epc', 'pcx', 'epcx', 'kill', 'access', 'resx', 'tid', 'user')}
        self.pc_shown = tk.StringVar()
        rows = [('EPC (hex, up to 124 digits)', 'epc', 70), ('PC low bits (hex; tag sets UMI 400)', 'pcx', 6),
                ('Kill password', 'kill', 10), ('Access password', 'access', 10),
                ('TID (2-32 words)', 'tid', 70), ('User memory', 'user', 70)]
        self.epc_words = tk.IntVar(value=6)
        self.epc_info = tk.StringVar()
        for i, (label, key, width) in enumerate(rows):
            ttk.Label(mem, text=label).grid(row=i, column=0, sticky='w', pady=1)
            if key == 'epc':                         # EPC field + word count + what the PC will be
                ef = ttk.Frame(mem)
                ef.grid(row=i, column=1, columnspan=3, sticky='w', padx=6)
                ttk.Entry(ef, textvariable=self.v[key], width=width, font=('Consolas', 10)).pack(side='left')
                ttk.Label(ef, text='words').pack(side='left', padx=(8, 2))
                ttk.Spinbox(ef, from_=0, to=31, textvariable=self.epc_words, width=4).pack(side='left')
                ttk.Label(ef, textvariable=self.epc_info, foreground='#0b5394').pack(side='left', padx=8)
                continue
            if key == 'pcx':                         # PC low bits + the EPC memory after the EPC + the PC shown
                pf = ttk.Frame(mem)
                pf.grid(row=i, column=1, columnspan=3, sticky='w', padx=6)
                ttk.Entry(pf, textvariable=self.v[key], width=width, font=('Consolas', 10)).pack(side='left')
                ttk.Label(pf, text='EPC memory after the EPC').pack(side='left', padx=(12, 4))
                ttk.Entry(pf, textvariable=self.v['epcx'], width=24, font=('Consolas', 10)).pack(side='left')
                ttk.Label(pf, textvariable=self.pc_shown, foreground='#555').pack(side='left', padx=8)
                continue
            if key == 'access':                      # access password + the Reserved words after it
                af = ttk.Frame(mem)
                af.grid(row=i, column=1, columnspan=3, sticky='w', padx=6)
                ttk.Entry(af, textvariable=self.v[key], width=width, font=('Consolas', 10)).pack(side='left')
                ttk.Label(af, text='Reserved words 4+ (0-8 words)').pack(side='left', padx=(12, 4))
                ttk.Entry(af, textvariable=self.v['resx'], width=40, font=('Consolas', 10)).pack(side='left')
                continue
            ttk.Entry(mem, textvariable=self.v[key], width=width, font=('Consolas', 10)).grid(
                row=i, column=1, columnspan=3, sticky='w', padx=6)
        ttk.Label(mem, text='User size (words)').grid(row=6, column=0, sticky='w')
        self.user_words = tk.IntVar(value=8)
        ttk.Spinbox(mem, from_=0, to=32, textvariable=self.user_words, width=5).grid(row=6, column=1, sticky='w', padx=6)
        # EPC length follows what is typed, and the spinner adds / removes words at the end
        self._syncing = False
        self.v['epc'].trace_add('write', lambda *a: self._field_changed('epc', self.epc_words))
        self.epc_words.trace_add('write', lambda *a: self._count_changed('epc', self.epc_words, 31))
        self.v['user'].trace_add('write', lambda *a: self._field_changed('user', self.user_words))
        self.user_words.trace_add('write', lambda *a: self._count_changed('user', self.user_words, 32))
        self.v['pcx'].trace_add('write', lambda *a: self._update_epc_info())
        self.mdid_by_maker, self.mdid_index = load_mdid_list()
        self.tid_name = tk.StringVar()
        ttk.Label(mem, textvariable=self.tid_name, foreground='#0b5394').grid(row=6, column=2, columnspan=2, sticky='w')
        self.v['tid'].trace_add('write', lambda *a: self.tid_name.set(describe_tid(self.v['tid'].get(), self.mdid_index)))
        ttk.Label(mem, text='Preset').grid(row=7, column=0, sticky='w', pady=(6, 0))
        self.preset = ttk.Combobox(mem, values=list(PRESETS), width=30, state='readonly')
        self.preset.grid(row=7, column=1, sticky='w', padx=6, pady=(6, 0))
        ttk.Button(mem, text='Fill in', command=self.use_preset).grid(row=7, column=2, sticky='w', pady=(6, 0))
        ttk.Label(mem, text='(TIDs checked against the GS1 list; memory sizes approximate)', foreground='#555').grid(
            row=7, column=3, sticky='w', pady=(6, 0))
        ttk.Label(mem, text='Chip (GS1 list)').grid(row=8, column=0, sticky='w')
        cf = ttk.Frame(mem)
        cf.grid(row=8, column=1, columnspan=3, sticky='w', padx=6)
        makers = sorted(self.mdid_by_maker, key=str.lower)
        self.maker = ttk.Combobox(cf, values=makers, width=30, state='readonly')
        self.maker.pack(side='left')
        self.chip = ttk.Combobox(cf, values=[], width=22, state='readonly')
        self.chip.pack(side='left', padx=4)
        self.maker.bind('<<ComboboxSelected>>', lambda e: self._chips_for_maker())
        ttk.Button(cf, text='Use this TID', command=self.use_chip).pack(side='left')
        if makers:
            note = '%d chips from %d makers - sets the TID only (the list has no memory sizes)' % (
                sum(len(v) for v in self.mdid_by_maker.values()), len(makers))
        else:
            note = 'mdid_list.json not found next to tag_gui.py'
        ttk.Label(cf, text=note, foreground='#555').pack(side='left', padx=6)

        lk = ttk.LabelFrame(mem, text='Lock state', padding=4)
        lk.grid(row=9, column=0, columnspan=4, sticky='we', pady=4)
        self.lock = []
        for i, name in enumerate(LOCK_FIELDS):
            ttk.Label(lk, text=name).grid(row=0, column=i, padx=4)
            cb = ttk.Combobox(lk, values=LOCK_NAMES, width=17, state='readonly')
            cb.current(0)
            cb.grid(row=1, column=i, padx=4)
            self.lock.append(cb)
        self.killed = tk.BooleanVar()
        ttk.Checkbutton(mem, text='Killed (tag ignores the reader)', variable=self.killed).grid(row=10, column=0, sticky='w')

        vd = ttk.LabelFrame(mem, text='Vendor state (NXP / Impinj custom commands)', padding=4)
        vd.grid(row=11, column=0, columnspan=4, sticky='we', pady=4)
        self.nxp_cfg = tk.StringVar(value='0000')
        self.qt = tk.StringVar(value='0000')
        self.psf = tk.BooleanVar()
        self.rp = tk.BooleanVar()
        ttk.Label(vd, text='NXP config word').pack(side='left')
        ttk.Entry(vd, textvariable=self.nxp_cfg, width=6, font=('Consolas', 10)).pack(side='left', padx=4)
        ttk.Checkbutton(vd, text='EAS (PSF) set', variable=self.psf).pack(side='left', padx=8)
        ttk.Checkbutton(vd, text='NXP ReadProtect', variable=self.rp).pack(side='left', padx=8)
        ttk.Label(vd, text='Monza QT word (bit15 SR, bit14 MEM)').pack(side='left', padx=(12, 0))
        ttk.Entry(vd, textvariable=self.qt, width=6, font=('Consolas', 10)).pack(side='left', padx=4)

    def _tab_behaviour(self, nb):
        bh = ttk.Frame(nb, padding=6)
        nb.add(bh, text='Behaviour')
        self.force = tk.BooleanVar()
        self.msb0 = tk.BooleanVar()
        self.persist = tk.BooleanVar(value=True)
        self.s1ms = tk.IntVar(value=2000)
        self.s23ms = tk.IntVar(value=3000)
        self.sectimeout = tk.IntVar(value=0)
        self.floor = tk.IntVar(value=0)              # 0 = not read from the tag yet: Apply leaves it alone
        ttk.Checkbutton(bh, text='Reply to every Query (ignore slots and flags - bring-up aid)', variable=self.force).grid(
            row=0, column=0, columnspan=4, sticky='w')
        ttk.Checkbutton(bh, text='Only issue handles below 0x8000 (works around the ES-F3105U dropping Lock)',
                        variable=self.msb0).grid(row=1, column=0, columnspan=4, sticky='w')
        ttk.Checkbutton(bh, text='Real flag persistence:', variable=self.persist).grid(row=2, column=0, sticky='w', pady=(8, 0))
        ttk.Label(bh, text='S1 reverts after (ms)').grid(row=2, column=1, sticky='e', pady=(8, 0))
        ttk.Spinbox(bh, from_=500, to=5000, increment=100, textvariable=self.s1ms, width=7).grid(row=2, column=2, sticky='w', pady=(8, 0))
        ttk.Label(bh, text='S2/S3/SL survive power loss up to (ms)').grid(row=3, column=1, sticky='e')
        ttk.Spinbox(bh, from_=2000, to=60000, increment=500, textvariable=self.s23ms, width=7).grid(row=3, column=2, sticky='w')
        ttk.Label(bh, text='(off: every flag clears on any power loss)', foreground='#555').grid(row=4, column=0, columnspan=3, sticky='w')
        ttk.Label(bh, text='Security timeout after a wrong password (ms, 0 = off)').grid(row=5, column=0, columnspan=2, sticky='w', pady=(8, 0))
        ttk.Spinbox(bh, from_=0, to=5000, increment=50, textvariable=self.sectimeout, width=7).grid(row=5, column=2, sticky='w', pady=(8, 0))
        ttk.Label(bh, text='Carrier floor (detector counts above idle, 20-3000)').grid(row=6, column=0, columnspan=2, sticky='w', pady=(8, 0))
        ttk.Spinbox(bh, from_=FLOOR_MIN, to=FLOOR_MAX, increment=10, textvariable=self.floor, width=7).grid(row=6, column=2, sticky='w', pady=(8, 0))
        ttk.Label(bh, text='(a weaker carrier is ignored and logged as "WEAK carrier"; lower = more sensitive)', foreground='#555').grid(
            row=7, column=0, columnspan=4, sticky='w')
        ttk.Button(bh, text='Apply behaviour', command=self.apply_behaviour).grid(row=8, column=0, sticky='w', pady=8)
        ttk.Label(bh, text='The handle option and the carrier floor are saved with the tag image; the rest live in RAM and '
                           'a tag reset restores their defaults.',
                  foreground='#555').grid(row=9, column=0, columnspan=4, sticky='w')

    def _tab_6b(self, nb):
        tb = ttk.Frame(nb, padding=6)
        nb.add(tb, text='ISO 18000-6B')
        ttk.Label(tb, text='224 bytes (hex, 16 per row; bytes 0-7 are the UID). The tag answers 6B readers only in '
                           'ISO 18000-6B mode (protocol above, or the board\'s button).', foreground='#555').grid(
            row=0, column=0, columnspan=4, sticky='w')
        self.b6_text = tk.Text(tb, width=60, height=14, font=('Consolas', 10), wrap='none')
        self.b6_text.grid(row=1, column=1, rowspan=6, sticky='w', padx=6, pady=4)
        rows = tk.Text(tb, width=4, height=14, font=('Consolas', 10), background='#f0f0f0', relief='flat')
        rows.grid(row=1, column=0, rowspan=6, sticky='ne', pady=4)
        rows.insert('1.0', '\n'.join('%02X' % (16 * i) for i in range(14)))
        rows.configure(state='disabled')
        ttk.Label(tb, text='Locked bytes (hex, e.g. 0-7, 30)').grid(row=1, column=2, sticky='nw')
        self.b6_locks = tk.StringVar(value='00-07')
        ttk.Entry(tb, textvariable=self.b6_locks, width=40, font=('Consolas', 10)).grid(row=2, column=2, sticky='nw')
        self.b6_info = tk.StringVar(value='not read yet')
        ttk.Label(tb, textvariable=self.b6_info, foreground='#0b5394', wraplength=420, justify='left').grid(
            row=3, column=2, sticky='nw', pady=4)
        bf = ttk.Frame(tb)
        bf.grid(row=4, column=2, sticky='nw')
        for text, cmd in (('Read 6B', lambda: self.queue(['B d'])), ('Write 6B', self.apply_6b),
                          ('Factory 6B image', self.factory_6b), ('6B self-test', lambda: self.queue(['B t']))):
            ttk.Button(bf, text=text, command=cmd).pack(side='left', padx=2)
        self.b6_text.insert('1.0', self.b6_rows(self.b6.mem))

    @staticmethod
    def b6_rows(mem):
        return '\n'.join(' '.join(mem[2 * a:2 * a + 2] for a in range(r, r + 16)) for r in range(0, B6State.SIZE, 16))

    def b6_form(self):
        mem = clean_hex(self.b6_text.get('1.0', 'end'))
        return mem, parse_addr_list(self.b6_locks.get())

    def show_6b(self):
        b = self.b6
        self.b6_text.delete('1.0', 'end')
        self.b6_text.insert('1.0', self.b6_rows(b.mem))
        self.b6_locks.set(format_addr_list(b.locks))
        st = b.state
        names = {'0': 'READY', '1': 'ID', '2': 'DATA_EXCHANGE'}
        self.b6_info.set('UID %s - state %s, DE_SB %s, WRITE_OK %s - %s frames heard, %s replies, %s bad CRC - %s' % (
            b.uid, names.get(st.get('state'), '?'), st.get('desb', '?'), st.get('write_ok', '?'), st.get('frames', '?'),
            st.get('tx', '?'), st.get('badcrc', '?'),
            'saved in flash' if st.get('unsaved') == '0' else 'change not yet saved'))

    def apply_6b(self):
        try:
            mem, locks = self.b6_form()
            lines = b6_apply_lines(mem, locks, self.b6.mem if self.b6.complete else None,
                                   self.b6.locks if self.b6.complete else None)
        except ValueError as e:
            messagebox.showerror('Cannot write 6B', str(e))
            return
        if locks != self.b6.locks and not messagebox.askyesno(
                'Locks', 'Change the lock bits?\n(On the emulator a lock can be undone here; on a real 6B tag Lock is permanent.)'):
            return
        self.queue(lines + ['B d'])

    def factory_6b(self):
        if messagebox.askyesno('Factory 6B image', 'Put the 6B memory back to the default (UID E0041337CAFEBABE, '
                                                   'UID bytes locked, the rest open)?'):
            self.queue(['B r', 'B d'])

    def _tab_sniff(self, nb):
        sf = ttk.Frame(nb, padding=6)
        nb.add(sf, text='Sniffer')
        ttk.Label(sf, text='EXPERIMENTAL. The list shows captures (decoded replies) and READER lines (what the reader '
                           'did: reads with their data, writes, passwords - verified values only). Put a real Gen2 tag on or near the board\'s antenna, choose "Gen2 sniffer" above '
                           '(the emulator then stays silent) and let a reader inventory it. After each command the board '
                           'records the real tag\'s reply; captures are decoded here. Some hop channels are blind to the '
                           'board\'s detector, so not every reply is seen; an RN16 has no CRC, an EPC is CRC-checked.',
                  foreground='#555', wraplength=900, justify='left').grid(row=0, column=0, columnspan=8, sticky='w')
        ttk.Label(sf, text='Capture').grid(row=1, column=0, sticky='w', pady=4)
        self.sn_kind = ttk.Combobox(sf, values=[k for k, _ in SNIFF_KINDS], width=30, state='readonly')
        self.sn_kind.current(0)
        self.sn_kind.grid(row=1, column=1, sticky='w')
        ttk.Label(sf, text='count').grid(row=1, column=2, sticky='e')
        self.sn_count = tk.IntVar(value=10)
        ttk.Spinbox(sf, from_=1, to=50, textvariable=self.sn_count, width=4).grid(row=1, column=3, sticky='w', padx=4)
        bf = ttk.Frame(sf)
        bf.grid(row=1, column=4, columnspan=4, sticky='w')
        for text, cmd in (('Capture', self.sniff_start), ('Stop', lambda: self.queue(['S a 0'])),
                          ('Last capture', lambda: self.queue(['S d'])), ('Counters', lambda: self.queue(['S i'])),
                          ('Clear list', self.sniff_clear), ('Save captures...', self.sniff_save)):
            ttk.Button(bf, text=text, command=cmd).pack(side='left', padx=2)
        ttk.Label(sf, text='Reply bits after ACK (PC+EPC+CRC)').grid(row=2, column=0, columnspan=2, sticky='w')
        self.sn_bits = tk.IntVar(value=128)
        ttk.Spinbox(sf, from_=16, to=528, increment=16, textvariable=self.sn_bits, width=5).grid(row=2, column=2, sticky='w')
        ttk.Button(sf, text='Set', command=lambda: self.queue(['S e %d' % self.sn_bits.get()])).grid(row=2, column=3, sticky='w')
        self.sn_info = tk.StringVar(value='no captures yet')
        ttk.Label(sf, textvariable=self.sn_info, foreground='#0b5394').grid(row=2, column=4, columnspan=4, sticky='w')
        self.sn_list = tk.Text(sf, height=10, width=130, font=('Consolas', 9), wrap='none')
        self.sn_list.grid(row=3, column=0, columnspan=8, sticky='we', pady=4)
        self.sn_list.tag_configure('good', foreground='#2e7d32')
        self.sn_list.tag_configure('bad', foreground='#b00020')
        self.sn_list.tag_configure('dim', foreground='#888888')
        self.sn_list.tag_configure('reader', foreground='#00796b', font=('Consolas', 9, 'bold'))
        self.sn_list.tag_configure('pwdl', foreground='#6a1b9a', font=('Consolas', 9, 'bold'))

    def sniff_start(self):
        letter = dict(SNIFF_KINDS)[self.sn_kind.get()]
        cmds = [] if self.proto.get() == 'sniff' else ['M gen2 sniff', 'd']
        self.queue(cmds + [('S a %d %s' % (self.sn_count.get(), letter)).strip()])

    def sniff_clear(self):
        self.snif_caps = []
        self.sn_list.delete('1.0', 'end')
        self.sn_info.set('no captures yet')

    def sniff_save(self):
        if not self.snif_caps:
            messagebox.showinfo('Save captures', 'No captures yet.')
            return
        d = filedialog.askdirectory(title='Folder for the captures (one SNIFFCAP file each, for tools/sniff_decode.py)')
        if not d:
            return
        stamp = time.strftime('%Y%m%d_%H%M%S')
        for i, (_, raw) in enumerate(self.snif_caps):
            with open(os.path.join(d, 'sniff_%s_%03d.txt' % (stamp, i)), 'w') as f:
                f.write(raw)
        self.put('saved %d captures to %s' % (len(self.snif_caps), d), 'cmd')

    def sniff_got(self, raw):
        """A complete SNIFFCAP block: decode it, list it, log one line."""
        meta = dict(kv.split('=', 1) for kv in raw.split('\n', 1)[0].split()[1:] if '=' in kv)
        try:
            res = sniff_decode.decode_text(raw, '').split(': ', 1)[-1]
        except (ValueError, KeyError, ZeroDivisionError) as e:
            res = 'could not decode (%s)' % e
        self.snif_caps.append((res, raw))
        link = ('Miller-%s' % meta.get('m') if meta.get('m', '0') != '0' else 'FM0') + \
            (' pilot' if meta.get('trext') == '1' else '')
        blf = int(1e6 / int(meta['tpri_ns'])) if meta.get('tpri_ns', '0').isdigit() and int(meta['tpri_ns']) else 0
        good = 'CRC ok' in res or ('RN16' in res and 'ACKed' in res and res.split()[1] == res.split()[-1])
        bad = 'CRC BAD' in res or ('RN16' in res and 'ACKed' in res and res.split()[1] != res.split()[-1]
                                   and len(res.split()[1]) == 4)
        line = '%s  #%-3d %-6s %-16s %3d kHz  %s' % (time.strftime('%H:%M:%S'), len(self.snif_caps), meta.get('kind', '?'),
                                                    link, blf, res)
        if bad:
            line += '   <- does not match'
        self.sn_list.insert('end', line + '\n', 'good' if good else 'bad' if bad else 'dim')
        self.sn_list.see('end')
        n = len(self.snif_caps)
        ok = sum(1 for r, _ in self.snif_caps if 'CRC ok' in r or ('ACKed' in r and r.split()[1] == r.split()[-1]))
        self.sn_info.set('%d captures, %d decoded and confirmed (RN16 = the reader\'s ACK, EPC = CRC ok)' % (n, ok))
        self.put('SNIFF %s: %s' % (meta.get('kind', '?'), res), 'cmd' if good else 'bad' if bad else 'dim')

    def _tab_faults(self, nb):
        ft = ttk.Frame(nb, padding=6)
        nb.add(ft, text='Fault injection')
        ttk.Label(ft, text='Reply').grid(row=0, column=0, sticky='w')
        self.f_kind = ttk.Combobox(ft, values=FAULT_KINDS, width=8, state='readonly')
        self.f_kind.current(3)
        self.f_kind.grid(row=0, column=1, sticky='w', padx=4)
        ttk.Label(ft, text='Action').grid(row=0, column=2, sticky='w')
        self.f_act = ttk.Combobox(ft, values=FAULT_ACTIONS, width=10, state='readonly')
        self.f_act.current(0)
        self.f_act.grid(row=0, column=3, sticky='w', padx=4)
        self.f_act.bind('<<ComboboxSelected>>', lambda e: self.f_help.set(FAULT_HELP[self.f_act.get()]))
        self.f_param = tk.StringVar(value='0')
        self.f_count = tk.IntVar(value=0)
        self.f_pct = tk.IntVar(value=0)
        ttk.Label(ft, text='Param (hex)').grid(row=0, column=4, sticky='w')
        ttk.Entry(ft, textvariable=self.f_param, width=6).grid(row=0, column=5, sticky='w', padx=4)
        ttk.Label(ft, text='Next N (0 = until cleared)').grid(row=0, column=6, sticky='w')
        ttk.Spinbox(ft, from_=0, to=65535, textvariable=self.f_count, width=6).grid(row=0, column=7, sticky='w', padx=4)
        ttk.Label(ft, text='Chance % (0 = always)').grid(row=0, column=8, sticky='w')
        ttk.Spinbox(ft, from_=0, to=100, textvariable=self.f_pct, width=5).grid(row=0, column=9, sticky='w', padx=4)
        self.f_help = tk.StringVar(value=FAULT_HELP['silent'])
        ttk.Label(ft, textvariable=self.f_help, foreground='#555').grid(row=1, column=0, columnspan=10, sticky='w', pady=2)
        ttk.Button(ft, text='Arm', command=self.arm_fault).grid(row=2, column=0, sticky='w', pady=4)
        ttk.Button(ft, text='Clear all', command=lambda: self.queue(['x clear', 'd'])).grid(row=2, column=1, sticky='w', pady=4)
        self.f_armed = tk.StringVar(value='No faults armed.')
        ttk.Label(ft, textvariable=self.f_armed, foreground='#c55a00').grid(row=3, column=0, columnspan=10, sticky='w')

    # ---------------- link
    def toggle_connect(self):
        if self.link.ser:
            self.link.close()
            self.status.set('not connected')
            self.btn_conn.configure(text='Connect')
            return
        try:
            self.link.open(self.port.get())
        except serial.SerialException as e:
            messagebox.showerror('Serial port', str(e))
            return
        self.status.set('connected to ' + self.port.get())
        self.btn_conn.configure(text='Disconnect')
        self.refresh()

    def queue(self, lines, then=None):
        if not self.link.ser:
            messagebox.showinfo('Not connected', 'Connect to the tag first.')
            return
        self.pending.extend(lines)
        self.on_idle = then

    def tick(self):
        """Drain incoming lines, then send the next queued command once the last one was answered."""
        try:
            while True:
                self.handle(self.link.lines.get_nowait())
        except queue.Empty:
            pass
        now = time.time()
        if self.waiting and now > self.waiting[1]:
            self.put('no answer to "%s" (the tag only listens while the reader is quiet)' % self.waiting[0], 'bad')
            self.waiting = None
        if not self.waiting and self.pending and self.link.ser:
            line = self.pending.pop(0)
            try:
                self.link.send(line)
            except (serial.SerialException, OSError) as e:
                self.put('send failed: %s' % e, 'bad')
                self.pending.clear()
            else:
                self.waiting = (line, now + (6.0 if line in ('t', 'B t') else 40.0 if line == 'L' else 2.0))
        if not self.waiting and not self.pending and self.on_idle:
            cb, self.on_idle = self.on_idle, None
            cb()
        self.root.after(30, self.tick)

    def set_saved(self, saved):
        """Image in the tag's flash matches what the tag holds (True), or a change is pending (False)."""
        if saved:
            self.nv_state.set('tag image: saved in flash')
            self.nv_label.configure(foreground='#2e7d32')
        else:
            self.nv_state.set('tag image: change not yet saved')
            self.nv_label.configure(foreground='#c55a00')

    def handle(self, line):
        # a sniffer capture (SNIFFCAP header, hex lines, SNIFFCAP_END): collected and decoded, not logged raw
        if line.startswith('SNIFFCAP none'):
            if self.waiting and self.waiting[0] == 'S d':
                self.waiting = None
            self.put('no sniffer capture yet', 'dim')
            return
        if line.startswith('SNIFFCAP '):
            self.snif = [line]
            return
        if self.snif is not None:
            if line.startswith('SNIFFCAP_END'):
                raw, self.snif = '\n'.join(self.snif) + '\nSNIFFCAP_END\n', None
                if self.waiting and self.waiting[0] == 'S d':
                    self.waiting = None
                self.sniff_got(raw)
                return
            if all(c in '0123456789ABCDEF' for c in line):
                self.snif.append(line)
                return
            self.snif = None                         # interrupted: drop the partial block, handle this line
        # the tag's flash log (console L): collected and saved, not shown or parsed as live events
        if line.startswith('FLOG BEGIN'):
            self.flog = []
            self.put(line, 'cmd')
            return
        if self.flog is not None:
            if line.startswith(('FLOG END', 'FLOG ABORTED')):
                lines, self.flog = self.flog, None
                if self.waiting and self.waiting[0] == 'L':
                    self.waiting = None
                ok = line.startswith('FLOG END')
                self.put('%s: %d lines from the flash log' % (line, len(lines)), 'cmd' if ok else 'bad')
                if lines:
                    self.save_flash_log(lines)
                return
            self.flog.append(line)
            return
        if self.trace_vals is not None:              # inside an edge-trace dump
            if line.startswith('TRACE_END'):
                vals, self.trace_vals = self.trace_vals, None
                self.put('edge trace received: %d values' % len(vals), 'cmd')
                self.show_trace(vals)
                return
            if line.startswith('TRACE'):
                line = line[5:]
            try:
                self.trace_vals.extend(int(x) for x in line.split())
                return
            except ValueError:
                pass                                 # not a trace line after all: handle normally
        if line.startswith('TRACE'):
            self.trace_vals = [int(x) for x in line[5:].split() if x.isdigit()]
            return
        text0 = line[line.index(' ') + 1:] if line.startswith('@') and ' ' in line else line
        if text0.startswith('NV saved'):
            self.set_saved(True)
        elif text0.startswith(('NV save interrupted', 'NV save FAILED', 'WRITE bank', 'BLOCKWRITE', 'BLOCKERASE',
                               'LOCK mask', 'KILLED', 'QT write', 'NXP ChangeConfig', 'NXP ChangeEAS',
                               'NXP ReadProtect', 'NXP ResetReadProtect')):
            self.set_saved(False)
        w = self.waiting
        if w:
            done = (line == 'OK ' + w[0] or line == 'ERR ' + w[0]
                    or (w[0] == 'd' and line.startswith('DUMP END'))
                    or (w[0] == 's' and line.startswith('STAT '))
                    or (w[0] == 't' and line.startswith(('SELFTEST PASS', 'SELFTEST FAIL')))
                    or (w[0] == 'B d' and line.startswith('B6 END'))
                    or (w[0] == 'S i' and text0.startswith('SNIFF on='))
                    or (w[0] == 'B t' and line.startswith(('6B COMMANDS PASS', '6B COMMANDS FAIL'))))
            if done:
                self.waiting = None
        if self.state.feed(line):
            self.show_state()
        if self.b6.feed(line):
            self.show_6b()
        if line.startswith(('B6MEM', 'B6LOCK', 'B6STATE', 'B6 END')):
            return
        if line.startswith(('MEM ', 'LOCK ', 'FLAGS ', 'VENDOR ', 'DUMP END')) or \
                (line.startswith('FAULT ') and not line.startswith('FAULT injected')):
            return
        text = line[line.index(' ') + 1:] if line.startswith('@') and ' ' in line else line
        if self.quiet.get() and text.startswith(CHATTER) and not (w and w[0] == 's'):
            return
        if text.startswith('READER '):               # sniffer: what a reader did to a real tag
            tag = 'bad' if ' -> tag error' in text else 'pwd' if 'password' in text else 'reader'
            self.put(line, tag)
            self.sn_list.insert('end', '%s  %s\n' % (time.strftime('%H:%M:%S'), text),
                                'bad' if tag == 'bad' else 'pwdl' if tag == 'pwd' else 'reader')
            self.sn_list.see('end')
            return
        if line.startswith(('ERR', '!!', 'SELFTEST FAIL', 'SELFTEST failed', '6B SELFTEST FAIL', '6B RECEIVER FAIL', '6B COMMANDS FAIL')) or \
                text.startswith(('NV save FAILED', 'BADCRC', 'NOREPLY', '6B NOREPLY', '6B store save FAILED')) or \
                'BAD CRC' in text or 'wrong' in text or 'refused' in text:
            tag = 'bad'
        elif 'password' in text or 'tried' in text or 'upper half' in text:
            tag = 'pwd'
        elif text.startswith('FAULT'):
            tag = 'fault'
        elif line.startswith(('OK ', 'SELFTEST PASS')):
            tag = 'cmd'
        elif text.startswith(CHATTER):
            tag = 'dim'
        else:
            tag = None
        self.put(line, tag)

    def put(self, text, tag=None):
        self.log.insert('end', time.strftime('%H:%M:%S ') + text + '\n', tag or ())
        self.log.see('end')

    # ---------------- actions
    def refresh(self):
        self.queue(['d', 'B d'])

    def show_state(self):
        st = self.state
        self.v['epc'].set(st.epc)
        self.v['epcx'].set(st.epc_extra)
        self.v['pcx'].set('%03X' % (int(st.pc, 16) & 0x07FF))
        self.pc_shown.set('%s;  StoredCRC %s' % (describe_pc(st.pc), st.epc_bank[0] if st.epc_bank else '?'))
        self.v['kill'].set(''.join(st.res[0:2]))
        self.v['access'].set(''.join(st.res[2:4]))
        self.v['resx'].set(''.join(st.res[4:]))
        self.v['tid'].set(''.join(st.tid))
        self.v['user'].set(''.join(st.user))
        self.user_words.set(len(st.user))
        for cb, d in zip(self.lock, st.lock):
            cb.current(int(d))
        f = st.flags
        if 'unsaved' in f:
            self.set_saved(f['unsaved'] == '0')
        self.killed.set(f.get('killed') == '1')
        self.force.set(f.get('force') == '1')
        self.msb0.set(f.get('msb0') == '1')
        self.persist.set(f.get('persist', '1') == '1')
        for var, key in ((self.s1ms, 's1ms'), (self.s23ms, 's23ms'), (self.sectimeout, 'sectimeout'), (self.verbose, 'verbose'),
                         (self.floor, 'floor')):
            if key in f:
                var.set(int(f[key]))
        vd = st.vendor
        self.nxp_cfg.set(vd.get('nxpcfg', '0000'))
        self.qt.set(vd.get('qt', '0000'))
        self.psf.set(vd.get('psf') == '1')
        self.rp.set(vd.get('readprotect') == '1')
        self.f_armed.set('Armed: ' + ' | '.join(st.faults) if st.faults else 'No faults armed.')
        b = st.board
        if b.get('proto') in ('gen2', '6b'):
            self.proto.set('sniff' if b.get('sniff') == '1' and b['proto'] == 'gen2' else b['proto'])
        brd = ' - board %s' % b['build'] if b.get('build') else ''
        if b and (b.get('flash', 'none') != 'none') != (b.get('build') == 'rev2'):
            brd += ' (IMAGE DOES NOT MATCH THE BOARD)'
        self.status.set('connected to %s - read %s - %s - flags %s%s%s%s' % (
            self.port.get(), time.strftime('%H:%M:%S'),
            'GEN2 SNIFFER (listen only, the emulator does not answer)' if b.get('sniff') == '1' else
            {'gen2': 'EPC Gen2', '6b': 'ISO 18000-6B MODE (Gen2 readers see nothing)'}.get(b.get('proto'), 'protocol ?'),
            f.get('flags', '?'), brd,
            ' - KILLED' if f.get('killed') == '1' else '', ' - FAULTS ARMED' if st.faults else ''))

    def form(self):
        return dict(epc=self.v['epc'].get(), epc_extra=self.v['epcx'].get(), pc_low=self.v['pcx'].get(), kill=self.v['kill'].get(),
                    access=self.v['access'].get(), res_extra=self.v['resx'].get(), tid=self.v['tid'].get(),
                    user=self.v['user'].get(),
                    user_words=self.user_words.get(), lock=''.join(str(cb.current()) for cb in self.lock),
                    killed=self.killed.get(), nxp_config=self.nxp_cfg.get(), qt=self.qt.get(),
                    psf=self.psf.get(), readprotect=self.rp.get())

    def apply(self):
        try:
            lines = build_apply(self.form())
        except ValueError as e:
            messagebox.showerror('Cannot write', str(e))
            return
        self.set_saved(False)
        self.queue(lines + ['d'])

    def arm_trace(self):
        self.queue(['a'])
        self.status.set('edge trace armed: run the reader - the tag sends 2000 intervals when full')

    def show_trace(self, vals):
        win = tk.Toplevel(self.root)
        win.title('Edge trace (%d values)' % len(vals))
        lines = decode_trace(vals)
        txt = tk.Text(win, width=130, height=40, font=('Consolas', 9), wrap='none')
        sb = ttk.Scrollbar(win, command=txt.yview)
        txt.configure(yscrollcommand=sb.set)
        bar = ttk.Frame(win, padding=4)
        bar.pack(fill='x')
        ttk.Label(bar, text='Frames split at gaps over 120 us; bits decoded with pivot = RTcal/2 '
                            '(RTcal estimated from the first two intervals).', foreground='#555').pack(side='left')

        def save():
            path = filedialog.asksaveasfilename(parent=win, defaultextension='.txt', filetypes=[('Text', '*.txt')])
            if path:
                with open(path, 'w') as fh:
                    fh.write('\n'.join(lines) + '\n\nraw: ' + ' '.join(map(str, vals)) + '\n')
        ttk.Button(bar, text='Save...', command=save).pack(side='right')
        sb.pack(side='right', fill='y')
        txt.pack(fill='both', expand=True)
        txt.insert('end', '\n'.join(lines))
        self.trace_window = win

    def apply_behaviour(self):
        try:
            floor = self.floor.get()
        except tk.TclError:                          # field emptied or not a number
            floor = 0
        if floor and not FLOOR_MIN <= floor <= FLOOR_MAX:
            messagebox.showerror('Carrier floor', 'The carrier floor must be %d to %d counts.' % (FLOOR_MIN, FLOOR_MAX))
            return
        self.queue(['f %d' % self.force.get(), 'h %d' % self.msb0.get(),
                    'p %d %d %d' % (self.persist.get(), self.s1ms.get(), self.s23ms.get()),
                    'y %d' % self.sectimeout.get()] + (['g %d' % floor] if floor else []) + ['d'])

    def use_preset(self):
        p = PRESETS.get(self.preset.get())
        if not p:
            return
        self.v['tid'].set(p['tid'])
        self.v['epc'].set(p['epc'])
        self.v['pcx'].set('000')
        self.user_words.set(p['user_words'])
        self.v['user'].set('0' * (4 * p['user_words']))
        self.status.set('preset "%s" filled in - press Write to tag to send it' % self.preset.get())

    def _field_changed(self, key, count_var):
        """Typing in a hex field: the word count follows it."""
        if self._syncing:
            return
        self._syncing = True
        try:
            count_var.set(words_in(self.v[key].get()))
        finally:
            self._syncing = False
        self._update_epc_info()

    def _count_changed(self, key, count_var, limit):
        """Word count changed (spinner): add 0000 words or remove words at the end of the field."""
        if self._syncing:
            return
        try:
            n = int(count_var.get())
        except (tk.TclError, ValueError):
            return                                   # spinner text half-typed
        n = max(0, min(limit, n))
        self._syncing = True
        try:
            self.v[key].set(resize_words(self.v[key].get(), n))
        finally:
            self._syncing = False
        self._update_epc_info()

    def _update_epc_info(self):
        n = words_in(self.v['epc'].get())
        try:
            low = int(clean_hex(self.v['pcx'].get()) or '0', 16) & 0x01FF
            umi = 1 if int(self.user_words.get()) > 0 else 0
        except (tk.TclError, ValueError):
            return
        if n > 31:
            self.epc_info.set('too long: %d words (max 31)' % n)
            return
        partial = len(clean_hex(self.v['epc'].get())) % 4
        self.epc_info.set('= %d bits, PC %04X after Write%s' % (
            16 * n, (n << 11) | (umi << 10) | low, ' (last word zero-filled)' if partial else ''))

    def _chips_for_maker(self):
        chips = self.mdid_by_maker.get(self.maker.get(), [])
        self.chip.configure(values=[m for m, _, _ in chips])
        if chips:
            self.chip.current(0)

    def chip_tid(self, maker, model):
        """96-bit TID for a listed chip: header with XTID set, XTID header 2000h (48-bit serial
        follows, as on real chips), random serial."""
        for m, mdid, tmn in self.mdid_by_maker.get(maker, []):
            if m == model:
                return tid_header(mdid, tmn) + '2000' + '%012X' % random.getrandbits(48)
        return None

    def use_chip(self):
        tid = self.chip_tid(self.maker.get(), self.chip.get())
        if not tid:
            return
        self.v['tid'].set(tid)
        self.status.set('TID for %s %s filled in (random serial) - set EPC / User size as needed, then Write'
                        % (self.maker.get(), self.chip.get()))

    def arm_fault(self):
        try:
            param = int(clean_hex(self.f_param.get()) or '0', 16)
        except ValueError:
            param = 0
        self.queue(['x %s %s %X %d %d' % (self.f_kind.get(), self.f_act.get(), param & 0xFFFF,
                                          self.f_count.get(), self.f_pct.get()), 'd'])

    def factory(self):
        if messagebox.askyesno('Factory reset', 'Put the tag back to its default EPC, zero passwords,\n'
                                                'empty user memory, nothing locked, not killed, no faults?'):
            self.set_saved(False)
            self.queue(['r', 'd'])

    def save_image(self):
        if not self.state.complete:
            messagebox.showinfo('Save image', 'Read from the tag first.')
            return
        path = filedialog.asksaveasfilename(defaultextension='.json', filetypes=[('Tag image', '*.json')])
        if path:
            img = self.state.image()
            if self.b6.complete:
                img['iso6b'] = self.b6.image()
            with open(path, 'w') as f:
                json.dump(img, f, indent=2)
            self.put('image saved to ' + path, 'cmd')

    def load_image(self):
        path = filedialog.askopenfilename(filetypes=[('Tag image', '*.json')])
        if not path:
            return
        try:
            with open(path) as f:
                img = json.load(f)
            img['user_words'] = len(clean_hex(img.get('user', ''))) // 4
            lines = build_apply(img)
            if 'iso6b' in img:                         # images saved from 2026-11-23 on
                lines += b6_apply_lines(img['iso6b']['mem'], set(img['iso6b'].get('locked', [])))
        except (OSError, ValueError, KeyError, TypeError) as e:
            messagebox.showerror('Load image', 'Not a usable tag image: %s' % e)
            return
        self.queue(lines + ['d', 'B d'])
        self.put('image loaded from ' + path, 'cmd')

    def save_flash_log(self, lines):
        path = filedialog.asksaveasfilename(defaultextension='.txt', initialfile='tag_flash_log.txt',
                                            filetypes=[('Text', '*.txt')], title='Save the tag flash log')
        if path:
            with open(path, 'w') as f:
                f.write('\n'.join(lines) + '\n')
            self.put('flash log saved to %s' % path, 'cmd')

    def clear_flash_log(self):
        if messagebox.askyesno('Clear flash log', 'Erase the event log kept in the tag\'s flash?'):
            self.queue(['L c'])

    def save_log(self):
        path = filedialog.asksaveasfilename(defaultextension='.txt', filetypes=[('Text', '*.txt')])
        if path:
            with open(path, 'w') as f:
                f.write(self.log.get('1.0', 'end'))

    def quit(self):
        self.link.close()
        self.root.destroy()


LONG_EPC = 'DEADBEEF' + ''.join('%04X' % (0x1100 + i) for i in range(29))     # 31 words = 496 bits


def _selftest_sniffcap():
    """An FM0 RN16 (BEEF, pilot) as the firmware would dump it: byte samples, scale 2, 12.3 us Tpri."""
    bits = [int(b) for b in '1011111011101111']
    lv, cur = [], 1                                           # FM0 half-bit levels, firmware-style

    def fbit(b):
        nonlocal cur
        cur ^= 1
        lv.append(cur)
        if b == 0:
            cur ^= 1
        lv.append(cur)
    for b in [0] * 12:
        fbit(b)
    for b in (1, 0, 1, 0):
        fbit(b)
    lv += [cur, cur]                                          # 'v': the violation (no boundary transition)
    cur ^= 1
    lv += [cur, cur]                                          # 1
    for b in bits + [1]:
        fbit(b)
    ns, hp = 447.0, 6150.0
    v = []
    for i in range(int((100000 + len(lv) * hp + 40000) / ns)):
        k = int((i * ns - 100000) // hp)
        v.append(128 + (20 if 0 <= k < len(lv) and lv[k] else -20 if 0 <= k < len(lv) else -20))
    body = ''.join('%02X' % x for x in v)
    return ('SNIFFCAP kind=rn16 cmd=1 n=%d dec=1 ns=447 ref=1200 idle=580 late_ns=0 real_ns=447 scale=2 m=0 trext=1 '
            'tpri_ns=12300 bits=16 ms=0 ack_rn16=BEEF acks=1\n' % len(v) +
            '\n'.join(body[i:i + 128] for i in range(0, len(body), 128)) + '\nSNIFFCAP_END\n')


SELFTEST_SNIFFCAP = _selftest_sniffcap()


def selftest(port):
    """Drive the same code paths without clicking: write values, read them back, restore."""
    root = tk.Tk()
    app = App(root, port)
    app.toggle_connect()
    result = {'ok': False, 'why': 'timed out'}
    saved = {}

    def step3():
        st = app.state
        good = st.image() == saved['img'] and not st.faults and st.flags.get('floor') == saved['floor']
        result.update(ok=result['ok'] and good, why=result['why'] + ('; restored' if good else '; restore mismatch'))
        # 6B: write bytes and a lock through the tab's own path, read back, put the image back
        b6 = app.b6
        if not b6.complete:
            result.update(ok=False, why=result['why'] + '; no 6B dump')
            root.after(100, app.quit)
            return
        saved['b6'] = (b6.mem, set(b6.locks))
        mem = b6.mem[:2 * 0x20] + 'A1B2C3D4' + b6.mem[2 * 0x24:]
        app.b6_text.delete('1.0', 'end'); app.b6_text.insert('1.0', app.b6_rows(mem))
        app.b6_locks.set(format_addr_list(b6.locks | {0x30}))
        m, lk = app.b6_form()
        app.queue(b6_apply_lines(m, lk, b6.mem, b6.locks) + ['B d'], then=step4)

    def step4():
        b6 = app.b6
        good = b6.mem[2 * 0x20:2 * 0x24] == 'A1B2C3D4' and 0x30 in b6.locks
        result.update(ok=result['ok'] and good, why=result['why'] + ('; 6B round trip' if good else '; 6B mismatch %s %s' % (
            b6.mem[2 * 0x20:2 * 0x24], sorted(b6.locks)[:12])))
        mem, locks = saved['b6']
        app.queue(b6_apply_lines(mem, locks, b6.mem, b6.locks) + ['B d'], then=step5)

    def step5():
        good = (app.b6.mem, app.b6.locks) == saved['b6']
        result.update(ok=result['ok'] and good, why=result['why'] + ('; 6B restored' if good else '; 6B restore mismatch'))
        # sniffer: a synthetic FM0 RN16 block through the tab's decoder, then the mode round trip
        app.sniff_got(SELFTEST_SNIFFCAP)
        good = app.snif_caps and app.snif_caps[-1][0].startswith('RN16 BEEF')
        result.update(ok=result['ok'] and bool(good), why=result['why'] + ('; sniff decode' if good else '; sniff decode %r' % (
            app.snif_caps[-1][0] if app.snif_caps else None)))
        # READER lines: into the log and the Sniffer list, password purple, a tag error red
        app.handle('@1 READER ACCESS password 12345678 handle=8E48')
        app.handle('@2 READER READ bank=user ptr=0 cnt=2 -> tag error 04')
        tags1 = app.sn_list.tag_names('end-3l linestart +12c')
        tags2 = app.sn_list.tag_names('end-2l linestart +12c')
        good = 'pwdl' in tags1 and 'bad' in tags2 and 'READER ACCESS password 12345678' in app.sn_list.get('1.0', 'end')
        result.update(ok=result['ok'] and good, why=result['why'] + ('; reader lines' if good else '; reader lines %r %r' % (tags1, tags2)))
        app.proto.set('sniff')
        app.queue([PROTO_CMD['sniff'], 'd', 'S i'], then=step6)

    def step6():
        good = app.state.board.get('sniff') == '1' and app.proto.get() == 'sniff'
        result.update(ok=result['ok'] and good, why=result['why'] + ('; sniff mode' if good else '; sniff mode not shown'))
        app.queue(['M gen2', 'd'], then=step7)

    def step7():
        good = app.state.board.get('sniff') != '1' and app.proto.get() == 'gen2'
        result.update(ok=result['ok'] and good, why=result['why'] + ('; back to gen2' if good else '; still sniffing'))
        root.after(100, app.quit)

    def step2():
        st = app.state
        img = st.image()
        good = (img['epc'] == LONG_EPC[:-8] and int(st.pc, 16) == (29 << 11) | 0x0400 and img['access'] == '33334444'
                and img.get('res_extra') == '0000ABCD1234' and img.get('epc_extra') == '5555AAAA'
                and img['tid'] == 'E28011602000AABBCCDDEEFF' and len(st.user) == 16 and img['user'].startswith('A5A5')
                and img['lock'] == '02030' and img['killed'] and img['nxp_config'] == '0101' and img['psf']
                and img['qt'] == '8000' and any(f.startswith('read silent') for f in st.faults)
                and st.flags.get('persist') == '0' and st.flags.get('s1ms') == '1500' and st.flags.get('sectimeout') == '500'
                and st.flags.get('floor') == '120')
        result.update(ok=good, why='values round-tripped' if good else 'mismatch: %s faults=%s pc=%s flags=%s' % (
            img, st.faults, st.pc, {k: st.flags.get(k) for k in ('persist', 's1ms', 'sectimeout', 'floor')}))
        restore = dict(saved['img'])
        restore['user_words'] = len(clean_hex(restore['user'])) // 4
        app.queue(['x clear', 'p 1 2000 3000', 'y 0', 'g %s' % saved['floor']] + build_apply(restore) + ['d'], then=step3)

    def step1():
        st = app.state
        if not st.complete:
            result['why'] = 'no dump from the tag'
            root.after(100, app.quit)
            return
        saved['img'] = st.image()
        saved['floor'] = st.flags.get('floor', '200')
        test = dict(epc=LONG_EPC[:-8], epc_extra='5555AAAA', pc_low='000', kill='11112222', access='33334444', res_extra='0000ABCD1234',
                    tid='E28011602000AABBCCDDEEFF', user='A5A5', user_words=16, lock='02030', killed=True,
                    nxp_config='0101', qt='8000', psf=True, readprotect=False)
        app.v['epc'].set('ABCD12')                   # 1.5 words typed -> 2 words, last one zero-filled on write
        assert app.epc_words.get() == 2 and 'last word zero-filled' in app.epc_info.get(), app.epc_info.get()
        app.epc_words.set(4)
        assert app.v['epc'].get() == 'ABCD12' + '0' * 10, app.v['epc'].get()
        app.epc_words.set(1)
        assert app.v['epc'].get() == 'ABCD', app.v['epc'].get()
        app.v['user'].set('1234' * 5)
        assert app.user_words.get() == 5
        app.user_words.set(2)
        assert app.v['user'].get() == '12341234'
        assert build_apply(dict(app.form(), epc='ABC'))[2].startswith('w 1 2 ABC0'), build_apply(dict(app.form(), epc='ABC'))
        assert describe_pc('3400').startswith('PC 3400 = EPC 6 words (96 bits), UMI 1, XI 0'), describe_pc('3400')
        # a Query (TRcal, 1000...) then a QueryRep, as the tag would trace them
        q = [65533, 0, 300, 625, 1060] + [380 if b == '1' else 250 for b in '1000' + '0' * 18] + [6000, 300, 625, 250, 250, 375, 250]
        tl = decode_trace(q)
        assert any(' Query ' in l for l in tl) and any('QueryRep' in l for l in tl), tl
        got = describe_tid('E280110C200012345678ABCD', app.mdid_index)
        assert got.startswith('TID: Impinj Monza 4E'), got
        for maker, chips in app.mdid_by_maker.items():   # every listed chip must give a usable TID
            for model, _, _ in chips:
                t = app.chip_tid(maker, model)
                got = describe_tid(t, app.mdid_index)
                assert got.startswith('TID: %s ' % maker) and model in got, (maker, model, t, got)
                build_apply(dict(app.form(), tid=t))
        for name in PRESETS:                         # every preset must produce valid console lines
            app.preset.set(name); app.use_preset()
            build_apply(app.form())
        app.f_kind.set('read'); app.f_act.set('silent'); app.f_param.set('0'); app.f_count.set(0); app.f_pct.set(0)
        def behaviour():
            # set just before Apply: a dump arriving in between refreshes these fields from the tag
            # (over USB one lands inside the 400 ms pause and put the old values back)
            app.persist.set(False); app.s1ms.set(1500); app.s23ms.set(4000); app.sectimeout.set(500); app.floor.set(120)
            app.force.set(False); app.msb0.set(False)
            app.apply_behaviour()
        app.queue(build_apply(test), then=lambda: (app.arm_fault(), app.root.after(400, lambda: (behaviour(), wait_then(step2)))))

    def wait_then(fn):
        if app.pending or app.waiting:
            root.after(100, lambda: wait_then(fn))
        else:
            fn()

    root.after(1500, step1)
    root.after(45000, app.quit)
    root.mainloop()
    print('selftest:', 'PASS' if result['ok'] else 'FAIL', '-', result['why'])
    return 0 if result['ok'] else 1


if __name__ == '__main__':
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    port = args[0] if args else tagport.find()
    if '--selftest' in sys.argv:
        sys.exit(selftest(port))
    root = tk.Tk()
    App(root, port)
    root.mainloop()
