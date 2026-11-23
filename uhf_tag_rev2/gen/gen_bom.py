#!/usr/bin/env python3
"""Writes uhf_tag_rev2_bom.csv from gen/design.py and prints the same table as Markdown."""
import os, sys, csv
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import design
groups = {}
for ref, p in design.PARTS.items():
    if design.no_bom(ref):
        continue
    key = (p['val'], p['fp'].split(':')[1], p['mpn'], p['src'], p['lcsc'], p['dnp'])
    groups.setdefault(key, []).append(ref)
PK = {'R_0603_1608Metric_Pad0.98x0.95mm_HandSolder': '0603', 'R_0805_2012Metric_Pad1.20x1.40mm_HandSolder': '0805',
      'C_0603_1608Metric_Pad1.08x0.95mm_HandSolder': '0603', 'C_0805_2012Metric_Pad1.18x1.45mm_HandSolder': '0805',
      'L_0805_2012Metric_Pad1.05x1.20mm_HandSolder': '0805', 'SOT-363_SC-70-6': 'SOT-363', 'SOT-23-6_Handsoldering': 'SOT-23-6',
      'D_SOD-123': 'SOD-123', 'SMA_Edge_6.3mm': 'SMA edge', 'PinSocket_1x20_P2.54mm_Vertical': '2.54 mm socket', 'PinHeader_1x03_P2.54mm_Vertical': '2.54 mm THT', 'SOT-23': 'SOT-23', 'SOT-23-5': 'SOT-23-5', 'U.FL_Hirose_U.FL-R-SMT-1_Vertical': 'U.FL SMD', 'PinHeader_1x04_P2.54mm_Vertical': '2.54 mm THT'}
rows = []
for (val, fp, mpn, src, lcsc, dnp), refs in groups.items():
    note = design.PARTS[refs[0]]['note'] if len(refs) == 1 else ''
    rows.append([', '.join(refs), len(refs), 'DNP' if dnp else val, PK.get(fp, fp), '' if dnp else mpn,
                 'not fitted' if dnp else src, lcsc, note])
hdr = ['Ref', 'Qty', 'Value', 'Package', 'Part', 'On hand / to buy', 'LCSC', 'Note']
with open(os.path.join(os.path.dirname(HERE), 'uhf_tag_rev2_bom.csv'), 'w', newline='', encoding='utf8') as fh:
    w = csv.writer(fh); w.writerow(hdr); w.writerows(rows)
print('| ' + ' | '.join(hdr) + ' |'); print('|' + '---|' * len(hdr))
for r in rows:
    print('| ' + ' | '.join(str(c) for c in r) + ' |')
