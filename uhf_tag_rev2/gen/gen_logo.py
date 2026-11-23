#!/usr/bin/env python3
"""Converts art/logo.png into the silkscreen footprint uhf_tag_rev2.pretty/Logo.kicad_mod.

Run with KiCad's Python (needs pcbnew, PIL, numpy):
  "C:/Users/<user>/AppData/Local/Programs/KiCad/10.0/bin/python.exe" gen/gen_logo.py
The footprint is drawn on F.SilkS (front view); gen_pcb.py flips it to the bottom, which mirrors it
so it reads correctly from below. Dark pixels become silkscreen ink.
"""
import os, sys
from collections import deque
import numpy as np
from PIL import Image
import pcbnew
from pcbnew import FromMM as MM, ToMM

HERE = os.path.dirname(os.path.abspath(__file__))
PRJ = os.path.dirname(HERE)
SRC = os.path.join(PRJ, 'art', 'logo.png')
OUT = os.path.join(PRJ, 'uhf_tag_rev2.pretty', 'Logo.kicad_mod')
WIDTH_MM = float(os.environ.get('LOGO_WIDTH_MM', '24.0'))   # printed width
PITCH = 0.05                 # mm per grid cell (silkscreen prints ~0.15 mm features, so this is plenty)
MIN_FEATURE_MM2 = 0.04       # ink blobs and holes smaller than this (0.2 x 0.2 mm) are dropped

def blobs(mask):
    """Connected components (4-neighbour) of a boolean array: list of index arrays."""
    h, w = mask.shape
    seen = np.zeros_like(mask, dtype=bool)
    out = []
    ys, xs = np.nonzero(mask)
    for y0, x0 in zip(ys, xs):
        if seen[y0, x0]:
            continue
        q = deque([(y0, x0)]); seen[y0, x0] = True; pix = []
        while q:
            y, x = q.popleft(); pix.append((y, x))
            for yy, xx in ((y - 1, x), (y + 1, x), (y, x - 1), (y, x + 1)):
                if 0 <= yy < h and 0 <= xx < w and mask[yy, xx] and not seen[yy, xx]:
                    seen[yy, xx] = True; q.append((yy, xx))
        out.append(pix)
    return out

def main():
    im = Image.open(SRC).convert('RGBA')
    bg = Image.new('RGBA', im.size, (255, 255, 255, 255))
    g = Image.alpha_composite(bg, im).convert('L')
    w = int(round(WIDTH_MM / PITCH)); h = int(round(g.height * w / g.width))
    g = g.resize((w, h), Image.BOX)                         # area average: halftone dots turn light grey
    ink = np.array(g) < 128
    min_px = int(MIN_FEATURE_MM2 / PITCH ** 2)
    # pad so the background is one connected region, then drop small ink blobs and fill small holes
    ink = np.pad(ink, 1)
    for pix in blobs(ink):
        if len(pix) < min_px:
            for y, x in pix: ink[y, x] = False
    for pix in blobs(~ink):
        if len(pix) < min_px:
            for y, x in pix: ink[y, x] = True
    ink = ink[1:-1, 1:-1]
    # rows of ink runs -> rectangles -> one union (slightly overlapping so neighbours merge)
    ps = pcbnew.SHAPE_POLY_SET()
    x0, y0 = -w * PITCH / 2, -h * PITCH / 2
    eps = 0.0005
    for r in range(h):
        row = ink[r]
        c = 0
        while c < w:
            if row[c]:
                s = c
                while c < w and row[c]: c += 1
                xa, xb = x0 + s * PITCH - eps, x0 + c * PITCH + eps
                ya, yb = y0 + r * PITCH - eps, y0 + (r + 1) * PITCH + eps
                ps.NewOutline()
                for x, y in ((xa, ya), (xb, ya), (xb, yb), (xa, yb)):
                    ps.Append(MM(x), MM(y))
            else:
                c += 1
    ps.Simplify()
    ps.Fracture()                                           # holes -> slit outlines (fp_poly has no holes)
    polys = []
    for i in range(ps.OutlineCount()):
        o = ps.Outline(i)
        polys.append([(round(ToMM(o.CPoint(j).x), 4), round(ToMM(o.CPoint(j).y), 4)) for j in range(o.PointCount())])
    L = ['(footprint "Logo"', '\t(version 20241229)', '\t(generator "gen_logo.py")', '\t(layer "F.Cu")',
         '\t(descr "Logo artwork, %.1f x %.1f mm, from art/logo.png by gen/gen_logo.py")' % (w * PITCH, h * PITCH),
         '\t(attr board_only exclude_from_pos_files exclude_from_bom)',
         '\t(property "Reference" "LOGO1" (at 0 0 0) (layer "F.SilkS") (hide yes) (effects (font (size 1 1) (thickness 0.15))))',
         '\t(property "Value" "Logo" (at 0 0 0) (layer "F.Fab") (hide yes) (effects (font (size 1 1) (thickness 0.15))))']
    for p in polys:
        pts = ' '.join('(xy %s %s)' % xy for xy in p)
        L.append('\t(fp_poly (pts %s) (stroke (width 0) (type solid)) (fill yes) (layer "F.SilkS"))' % pts)
    L.append(')')
    open(OUT, 'w', encoding='utf8', newline='\n').write('\n'.join(L) + '\n')
    print('saved %s: %.1f x %.1f mm, %d polygons, %d points' % (OUT, w * PITCH, h * PITCH, len(polys), sum(len(p) for p in polys)))

if __name__ == '__main__':
    main()
