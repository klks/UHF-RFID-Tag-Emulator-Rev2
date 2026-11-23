"""fwimage.py - finish a tag firmware image for the bootloader (app/fwimg.h).

    python fwimage.py IN.bin OUT.bin OUT.hex       pad, patch fw_info_t size + CRC, write both
    python fwimage.py --show FILE.bin             print the record of a finished image

IN.bin is `objcopy -O binary` of the firmware linked with tag_app.ld (starts at 0x08002000). The
image is padded with 0xFF to a multiple of 8 bytes (the G4 programs 64-bit words), fw_info_t.size
is set to its length and fw_info_t.crc to CRC-32 (zlib) of the image with the crc field read as 0.
OUT.bin is what tools/fwupdate.py sends over USB; OUT.hex (same bytes, at 0x08002000) is what
build.sh programs over SWD, so both ways install the identical, checkable image.
"""
import struct
import sys
import zlib

APP_BASE = 0x08002000
APP_MAX = 112 * 1024            # pages 4-59 (fwimg.h); 116 KB until 2026-11-23
INFO_OFF = 0x200
INFO_MAGIC = 0x49574655            # "UFWI"
INFO_FMT = '<8I'                   # magic size crc version board spare[3]


def crc(img):
    z = bytearray(img)
    z[INFO_OFF + 8:INFO_OFF + 12] = b'\0\0\0\0'
    return zlib.crc32(bytes(z)) & 0xFFFFFFFF


def info(img):
    return struct.unpack_from(INFO_FMT, img, INFO_OFF)


def finish(raw):
    img = bytearray(raw)
    img += b'\xff' * (-len(img) % 8)
    if len(img) > APP_MAX:
        raise SystemExit('image is %d bytes, more than the %d the firmware area holds' % (len(img), APP_MAX))
    f = list(info(img))
    if f[0] != INFO_MAGIC:
        raise SystemExit('no fw_info_t at offset 0x%X (linked with tag_app.ld?)' % INFO_OFF)
    f[1] = len(img)
    struct.pack_into(INFO_FMT, img, INFO_OFF, *f)
    struct.pack_into('<I', img, INFO_OFF + 8, crc(img))
    return bytes(img)


def check(img):
    """Problems with a finished image, as a list of strings (empty = good)."""
    p = []
    if len(img) < INFO_OFF + 32:
        return ['too short']
    magic, size, c, version, board = info(img)[:5]
    if magic != INFO_MAGIC:
        p.append('no fw_info_t record')
    if size != len(img) or size % 8 or size > APP_MAX:
        p.append('size %d does not match the file (%d)' % (size, len(img)))
    if c != crc(img):
        p.append('CRC %08X does not match the image (%08X)' % (c, crc(img)))
    sp, reset = struct.unpack_from('<2I', img, 0)
    if not 0x20000400 <= sp <= 0x20008000 or not reset & 1 or not APP_BASE <= reset < APP_BASE + size:
        p.append('vector table does not look like one linked at 0x%08X' % APP_BASE)
    return p


def hexfile(img, base=APP_BASE):
    out = [':02000004%04X%02X' % (base >> 16, (-(2 + 4 + (base >> 24) + ((base >> 16) & 0xFF))) & 0xFF)]
    hi = base >> 16
    for o in range(0, len(img), 16):
        a = base + o
        if a >> 16 != hi:
            hi = a >> 16
            rec = bytes([2, 0, 0, 4, hi >> 8, hi & 0xFF])
            out.append(':' + rec.hex().upper() + '%02X' % (-sum(rec) & 0xFF))
        d = img[o:o + 16]
        rec = bytes([len(d), (a >> 8) & 0xFF, a & 0xFF, 0]) + d
        out.append(':' + rec.hex().upper() + '%02X' % (-sum(rec) & 0xFF))
    out.append(':00000001FF')
    return '\n'.join(out) + '\n'


def describe(img):
    magic, size, c, version, board = info(img)[:5]
    import time
    return 'rev%d image, %d bytes, CRC %08X, version %d (%s)' % (
        board, size, c, version, time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(version)))


if __name__ == '__main__':
    if len(sys.argv) == 3 and sys.argv[1] == '--show':
        img = open(sys.argv[2], 'rb').read()
        print(describe(img))
        for x in check(img):
            print('PROBLEM:', x)
        sys.exit(1 if check(img) else 0)
    if len(sys.argv) != 4:
        raise SystemExit(__doc__)
    img = finish(open(sys.argv[1], 'rb').read())
    assert not check(img), check(img)
    open(sys.argv[2], 'wb').write(img)
    open(sys.argv[3], 'w').write(hexfile(img))
    print('fwimage:', describe(img))
