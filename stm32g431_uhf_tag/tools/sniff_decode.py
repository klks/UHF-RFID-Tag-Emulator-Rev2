"""sniff_decode.py CAP.txt [CAP.txt ...] - decode tag replies from the tag board's sniffer captures.

EXPERIMENTAL (branch experimental/sniffer). A capture is the "SNIFFCAP ..." block the firmware dumps in
"M gen2 sniff" mode (S d / S a N): the detector, sample - carrier + 128, from the end of a reader command
through T1 and the reply, with the link the last Query set up (m = 0 FM0 / 2, 4, 8 Miller, trext, tpri_ns
= 1 / BLF). Edges are found on the derivative and the half-period levels rebuilt from the intervals.
Edges come from slicing against a centred moving average over ~2 bits (--method=deriv: derivative
peaks, the first version). An RN16 has no CRC: a bit error there goes unnoticed (1 of 16 on the
FM-5XX); EPC replies are checked by their CRC. FM0: the preamble (1 0 1 0 v 1) is located and the bits decoded (a transition at every bit boundary, one
more mid-bit for a 0). Miller-M: the subcarrier toggles every half-period except at a phase inversion -
mid-bit for a 1, at the boundary between two 0s - found after the pilot by the preamble 0 1 0 1 1 1.
Long Miller replies come as a 1-bit slice (fmt=bits: the sample against a running mean, 8 per byte). An EPC reply (PC + EPC + CRC-16) is checked by its CRC; an RN16 is shown with
the RN16 the reader echoed in its next ACK (ack_rn16=, when the dump came after that ACK).
"""
import re
import sys


def load(path):
    return load_text(open(path).read())


def load_text(txt):
    """One SNIFFCAP block (header line, hex lines, optional SNIFFCAP_END) -> (meta, samples)."""
    txt = txt[txt.find('SNIFFCAP'):] if 'SNIFFCAP' in txt else txt
    head = txt.split('\n', 1)[0]
    meta = dict(re.findall(r'(\w+)=(\w+)', head))
    hexs = ''.join(l.strip() for l in txt.split('\n')[1:] if re.fullmatch(r'[0-9A-F]+', l.strip()))
    if meta.get('fmt') == 'bits':
        n = int(meta['n'])
        raw = bytes.fromhex(hexs)
        return meta, [50 if (raw[i >> 3] >> (7 - (i & 7))) & 1 else -50 for i in range(min(n, 8 * len(raw)))]
    sc = int(meta.get('scale', '1'))                       # counts per stored step (2: +-256 counts)
    v = [(int(hexs[i:i + 2], 16) - 128) * sc for i in range(0, len(hexs), 2)]
    # the reader's next command (its dips clip at the bottom) ends the reply: cut there, or its steps
    # set the edge threshold far above the reply's own edges
    for i, x in enumerate(v):
        if x <= -110 * sc and i > 20:
            v = v[:i]
            break
    return meta, v


def crc16_ok(bits):
    c = 0xFFFF
    for b in bits:
        x = ((c >> 15) & 1) ^ b
        c = (c << 1) & 0xFFFF
        if x:
            c ^= 0x1021
    return c == 0x1D0F


def edges(v, hb):
    """Sample positions of transitions: peaks of |v[i+k] - v[i-k]| above 35 % of the largest."""
    k = max(1, int(hb / 4))
    d = [0.0] * len(v)
    for i in range(k, len(v) - k):
        d[i] = v[i + k] - v[i - k]
    big = sorted(abs(x) for x in d)[int(0.97 * (len(d) - 1))] or 1   # robust: a spike must not set it
    out, last = [], -10 ** 9
    for i in range(1, len(d) - 1):
        if abs(d[i]) >= 0.35 * big and abs(d[i]) >= abs(d[i - 1]) and abs(d[i]) >= abs(d[i + 1]) and i - last > 0.6 * hb:
            out.append(i)
            last = i
    return out


def slice_edges(v, hb):
    """Edges as sign changes against a centred moving average over ~2 bits (4 half-bits): robust on
    weak replies where derivative peaks miss or add edges. A change that reverts within 0.4 half-bit
    is a noise glitch and dropped."""
    W = max(4, int(round(4 * hb)))
    h = W // 2
    pre = [0]
    for x in v:
        pre.append(pre[-1] + x)
    sgn = []
    for i in range(len(v)):
        a, b = max(0, i - h), min(len(v), i + h + 1)
        sgn.append(v[i] * (b - a) > pre[b] - pre[a])
    ch = [i for i in range(1, len(sgn)) if sgn[i] != sgn[i - 1]]
    out = []
    for c in ch:
        if out and c - out[-1] < 0.4 * hb:
            out.pop()                                      # glitch: drop both changes
            continue
        out.append(c)
    return out


def halfbits(ed, hb):
    """Half-bit level string from the edge positions (levels alternate at every edge)."""
    lv, cur = [], 0
    for a, b in zip(ed, ed[1:]):
        n = max(1, round((b - a) / hb))
        lv += [cur] * n
        cur ^= 1
    lv.append(cur)
    return lv


def fm0_decode(L, maxbits):
    """Find the FM0 preamble in half-bit levels L; return (start, bits) of the longest clean decode."""
    best = (None, [])
    for s in range(0, len(L) - 12):
        P = [(L[s + 2 * j], L[s + 2 * j + 1]) for j in range(6)]
        if not (P[0][0] == P[0][1] and P[1][0] != P[1][1] and P[2][0] == P[2][1] and P[3][0] != P[3][1]
                and P[4][0] == P[4][1] and P[5][0] == P[5][1]):
            continue
        if not (P[0][1] != P[1][0] and P[1][1] != P[2][0] and P[2][1] != P[3][0] and P[3][1] == P[4][0]
                and P[4][1] != P[5][0]):
            continue                                       # boundaries: transitions except at v
        bits, i, prev = [], s + 12, P[5][1]
        while i + 1 < len(L) and len(bits) < maxbits:
            a, b = L[i], L[i + 1]
            if a == prev:
                break                                      # no boundary transition: end of data
            bits.append(1 if a == b else 0)
            prev, i = b, i + 2
        if len(bits) > len(best[1]):
            best = (s, bits)
    return best


def miller_decode(L, M, maxbits):
    """Miller-M from half-period levels L (2M per bit). An inversion at boundary p means L[p-1] == L[p].
    Returns (start, bits) of the longest decode after a pilot + preamble 0 1 0 1 1 1."""
    inv = [0] + [1 if L[p - 1] == L[p] else 0 for p in range(1, len(L))]
    B = 2 * M
    best = (None, [])
    for s in range(2 * B, len(L) - 6 * B):
        if any(inv[s - 2 * B:s]):
            continue                                       # two bits of plain pilot before the preamble
        def bit_at(j):
            b = s + B * j
            if b + B > len(L):
                return None, None
            mid = inv[b + M]
            others = sum(inv[b + 1:b + M]) + sum(inv[b + M + 1:b + B])
            return mid, (inv[b], others)
        pre = []
        ok = True
        for j in range(6):
            mid, (st, oth) = bit_at(j)
            if oth:
                ok = False
                break
            pre.append(mid)
        if not ok or pre != [0, 1, 0, 1, 1, 1]:
            continue
        bits, prev, j = [], 1, 6
        while len(bits) < maxbits:
            mid, info = bit_at(j)
            if mid is None:
                break
            st, oth = info
            if oth or st != (1 if (prev == 0 and mid == 0) else 0):
                break                                      # not Miller any more: the reply has ended
            bits.append(mid)
            prev, j = mid, j + 1
        if len(bits) > len(best[1]):
            best = (s, bits)
    return best


def decode(path):
    return decode_text(open(path).read(), path)


def decode_text(txt, path='capture'):
    """Decode one SNIFFCAP block held in memory; returns the same one-line result as the command line."""
    meta, v = load_text(txt)
    ns = float(meta['ns']); tpri = float(meta['tpri_ns'])
    hb = tpri / 2 / ns                                     # samples per half-bit
    M = int(meta.get('m', '0'))
    kind = meta.get('kind')
    method = 'slice' if METHOD == 'auto' else METHOD
    ed = slice_edges(v, hb) if method == 'slice' else edges(v, hb)
    L = halfbits(ed, hb)
    s, bits = miller_decode(L, M, 600) if M else fm0_decode(L, 600)
    if s is None:
        return '%s: %s - no %s preamble found (%d edges)' % (path, kind, 'Miller-%d' % M if M else 'FM0', len(ed))
    t0 = ed[0] * ns / 1000 if ed else 0
    if kind == 'rn16':
        rn = bits[:16]
        val = int(''.join(map(str, rn)), 2) if len(rn) == 16 else None
        return '%s: RN16 %s (reply from %.0f us)%s' % (path, '%04X' % val if val is not None else '?? (%d bits)' % len(rn), t0,
                                                     '  reader ACKed %s' % meta.get('ack_rn16') if meta.get('acks', '0') != '0' else '')
    if kind == 'epc':
        if len(bits) < 32:
            return '%s: EPC - only %d bits decoded' % (path, len(bits))
        pc = int(''.join(map(str, bits[:16])), 2)
        n = 16 + 16 * (pc >> 11) + 16
        body = bits[:n]
        ok = len(body) == n and crc16_ok(body)
        epc = ''.join('%04X' % int(''.join(map(str, body[16 + 16 * i:32 + 16 * i])), 2) for i in range(pc >> 11)) if len(body) == n else '?'
        return '%s: PC %04X EPC %s CRC %s (%d of %d bits decoded)' % (path, pc, epc, 'ok' if ok else 'BAD', len(body), n)
    return '%s: %s %d bits %s' % (path, kind, len(bits), ''.join(map(str, bits[:64])))


METHOD = 'auto'          # edge finder: slice (default; auto) or deriv (derivative peaks, --method=deriv).
# On the FM-5XX's weak 40 kHz FM0 slicing got 15/16 RN16 right vs 7/9 and 9/10 EPC vs 5/9; equal elsewhere.

if __name__ == '__main__':
    args = sys.argv[1:]
    if args and args[0].startswith('--method='):
        METHOD = args.pop(0).split('=', 1)[1]
    if not args:
        raise SystemExit(__doc__)
    for p in args:
        print(decode(p))
