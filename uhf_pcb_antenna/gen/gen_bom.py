#!/usr/bin/env python3
"""Writes uhf_pcb_antenna_bom.csv from gen/params.py and prints the same table as Markdown."""
import os, sys, csv
sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import params
PK = {'R_0805_2012Metric_Pad1.20x1.40mm_HandSolder': '0805', 'SMA_Edge_6.3mm': 'SMA edge'}
groups = {}
for ref, p in params.PARTS.items():
    if not p['bom']:
        continue
    key = (p['val'], p['fp'].split(':')[1], p['mpn'], p['src'], p['dnp'], p['note'])
    groups.setdefault(key, []).append(ref)
rows = []
for (val, fp, mpn, src, dnp, note), refs in groups.items():
    rows.append([', '.join(refs), len(refs), 'DNP' if dnp else val, PK.get(fp, fp), '' if dnp else mpn,
                 'not fitted (tuning parts: on hand)' if dnp else src, note])
rows.append(['-', 1, 'PCB', '%.1f x %.1f mm' % (params.BRD_W, params.BRD_H), '2-layer FR-4 1.6 mm, 1 oz, HASL or ENIG', 'to order', 'uhf_pcb_antenna.kicad_pcb'])
rows.append(['-', 1, 'SMA cable or adapter', '', 'SMA male - SMA male, 50 ohm, short (<= 150 mm) or a male-male barrel', 'check stock', 'to the SMA of uhf_tag_rev2 (J4)'])
rows.append(['H1-H4', 4, 'M3 nylon screw + spacer', '', 'nylon, not metal', 'optional', 'only if the board is mounted'])
hdr = ['Ref', 'Qty', 'Value', 'Package', 'Part', 'On hand / to buy', 'Note']
with open(os.path.join(os.path.dirname(HERE), 'uhf_pcb_antenna_bom.csv'), 'w', newline='', encoding='utf8') as fh:
    w = csv.writer(fh); w.writerow(hdr); w.writerows(rows)
print('| ' + ' | '.join(hdr) + ' |'); print('|' + '---|' * len(hdr))
for r in rows:
    print('| ' + ' | '.join(str(c) for c in r) + ' |')
