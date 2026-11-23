#!/usr/bin/env python3
"""Compares a netlist exported from the schematic with gen/design.py.
  kicad-cli sch export netlist -o out.net uhf_tag_rev2.kicad_sch
  python gen/check_netlist.py out.net
"""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import design, sx
from sx import f, f1

root = sx.parse(open(sys.argv[1], encoding='utf8').read())
got = {}
for net in f(f1(root, 'nets'), 'net'):
    name = str(f1(net, 'name')[1])
    if name.startswith('/'):
        name = name[1:]          # local labels on the root sheet
    for node in f(net, 'node'):
        got[(str(f1(node, 'ref')[1]), str(f1(node, 'pin')[1]))] = name
want = {(ref, pin): net for net, pl in design.nets().items() for ref, pin in pl}
bad = 0
for k in sorted(set(got) | set(want)):
    if k[0].startswith('#'):
        continue
    if want.get(k) is None and str(got.get(k, '')).startswith('unconnected-'):
        continue          # pin marked NC in the table
    if got.get(k) != want.get(k):
        bad += 1
        print('MISMATCH %s.%s: schematic %r, design table %r' % (k[0], k[1], got.get(k), want.get(k)))
print('%d pins in the table, %d in the schematic netlist, %d mismatches' % (len(want), len([k for k in got if not k[0].startswith('#')]), bad))
sys.exit(1 if bad else 0)
