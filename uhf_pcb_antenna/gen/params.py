"""uhf_pcb_antenna - the single parameter table.
Read by calc/nec_dipole.py, calc/antenna_calc.py, gen/gen_sch.py, gen/gen_pcb.py and gen/gen_bom.py,
so the calculation, the schematic and the board cannot disagree.

Geometry is in mm in BOARD coordinates: origin = top left board corner, x to the right, y down,
top view, radiator along the top edge, SMA on the bottom edge. gen_pcb.py adds (OX, OY).
"""
import uuid as _uuid

# ---------------- band / material ----------------
F0 = 915.0                      # MHz, design centre (US / FCC 902-928)
BAND_US = (902.0, 928.0)
BAND_EU = (865.0, 868.0)        # nice to have
ER, H_SUB, T_CU = 4.4, 1.6, 0.035   # FR-4 (4.3-4.5 assumed), board and copper thickness
# Dielectric loading of the radiator: f(on FR-4) = f(same copper in free space) / K_DIEL.
# Not computed here (NEC-2 has no dielectric); bracketed from printed-dipole practice.
K_DIEL_NOM, K_DIEL_MIN, K_DIEL_MAX = 1.09, 1.04, 1.14

# ---------------- board ----------------
OX, OY = 100.0, 60.0            # position of the board origin on the KiCad page
BRD_W = 100.0
EDGE = 2.0                      # radiator copper to board edge
ARM_W = 8.0                     # width of the dipole strip (horizontal part and the drooped ends)
DROOP = 24.5                    # length of each drooped end below the horizontal strip, as drawn
LEG_W = 10.0                    # width of each balun leg (ground of the feed line, both layers)
SLOT_W = 2.0                    # slot between the legs = dipole feed gap
SLOT_LEN = 50.0                 # slot length from the feed crossing down to its shorted end (~ quarter wave)
BASE_H = 8.5                    # ground bridge below the slot: SMA pads and the jog of the line
CPW_W, CPW_GAP = 1.5, 0.25      # 50 ohm grounded CPW, same line as uhf_tag_rev2 (calc/cpwg.py)
STUB_LEN = 49.0                 # open stub on leg B, measured from the slot edge (quarter wave of the CPW)
FEED_Y = EDGE + ARM_W / 2       # y of the feed crossing (centre line of the dipole strip)
BRD_H = FEED_Y + SLOT_LEN + BASE_H
XC = BRD_W / 2                  # symmetry axis
LEGA_X = XC - SLOT_W / 2 - LEG_W / 2      # centre of leg A (feed line), left of the slot
LEGB_X = XC + SLOT_W / 2 + LEG_W / 2      # centre of leg B (open stub)
SMA_Y = BRD_H - 2.51            # SMA pad centre: pad end 0.51 mm from the edge, as on rev2
JOG_Y = BRD_H - 6.0             # the line runs sideways here from the SMA (x = XC) to leg A
PI_C1_Y, PI_L1_Y, PI_C2_Y = BRD_H - 11.0, BRD_H - 14.5, BRD_H - 18.0   # pi network on the line on leg A
LINE_LEN = (PI_C2_Y - FEED_Y) + (XC - SLOT_W / 2 - LEGA_X)             # C2 to the slot edge, mm
L_CROSS_NH = 1.5                # series inductance of the 2 mm of line across the slot (no ground under it), estimate

# tuning parts the author had on hand (0805; 10 pF also in 0603)
C_ON_HAND_PF = [2, 3, 3.3, 8, 10, 12, 20, 22, 24, 25, 100, 1000]      # NP0 0805
L_ON_HAND_NH = [3.3, 6.8, 8.2, 10, 12, 15, 18, 22, 24, 33, 47, 56, 68, 100, 220, 390]   # 0805

# trimming features on each drooped end
TRIM_MARKS = 10                 # silkscreen ticks every 1 mm over the last 10 mm (cut to raise the frequency)
EXT_N, EXT_LEN, EXT_GAP = 2, 3.0, 0.4     # solder-bridge extension pads below each end (lower the frequency)

HOLES = [(5.0, BRD_H - 5.0), (BRD_W - 5.0, BRD_H - 5.0), (31.0, 43.0), (BRD_W - 31.0, 43.0)]   # M3

# ---------------- parts / nets ----------------
R0805 = 'Resistor_SMD:R_0805_2012Metric_Pad1.20x1.40mm_HandSolder'

def P(sym, val, fp, pins, dnp=False, mpn='', src='-', note='', board=True, bom=True):
    return dict(sym=sym, val=val, fp=fp, pins=pins, dnp=dnp, mpn=mpn, src=src, note=note, board=board, bom=bom)

PARTS = {
 'J1':  P('Connector:Conn_Coaxial', 'SMA_Edge', 'uhf_pcb_antenna:SMA_Edge_6.3mm', {'1': 'SMA', '2': 'GND'},
          mpn='SMA edge-mount jack for 1.6 mm PCB', src='as uhf_tag_rev2 J4 (not in the inventory file)',
          note='same footprint as J4 of uhf_tag_rev2 (SparkFun SMA_Edge_6.3mm)'),
 'C1':  P('Device:C', 'DNP', R0805, {'1': 'SMA', '2': 'GND'}, dnp=True,
          note='pi match, shunt at the connector. Not fitted. Fit an NP0 capacitor 2-12 pF or an inductor 6.8-33 nH if the VNA asks for it'),
 'L1':  P('Device:L', '0R', R0805, {'1': 'SMA', '2': 'FEED'}, mpn='0R 0805 (or 3.3-15 nH / 3-25 pF NP0, tune)', src='on hand',
          note='pi match, series. 0R link by default'),
 'C2':  P('Device:C', 'DNP', R0805, {'1': 'FEED', '2': 'GND'}, dnp=True,
          note='pi match, shunt on the antenna side. Not fitted. Fit an NP0 capacitor 2-12 pF or an inductor 6.8-33 nH if the VNA asks for it'),
 'AE1': P('uhf_pcb_antenna:Printed_Dipole_Balun', 'Printed_Dipole_Balun', '', {'1': 'FEED', '2': 'GND'}, board=False, bom=False,
          note='copper of the PCB: bent half-wave dipole, quarter-wave slot balun, open stub. Not a part'),
 'TP1': P('Connector:TestPoint', 'STUB_END', 'TestPoint:TestPoint_Pad_1.5x1.5mm', {'1': 'FEED'}, bom=False,
          note='bare pad at the open end of the quarter-wave stub on leg B: the stub can be cut back here; do not connect anything'),
 'H1':  P('Mechanical:MountingHole', 'M3', 'MountingHole:MountingHole_3.2mm_M3', {}, bom=False),
 'H2':  P('Mechanical:MountingHole', 'M3', 'MountingHole:MountingHole_3.2mm_M3', {}, bom=False),
 'H3':  P('Mechanical:MountingHole', 'M3', 'MountingHole:MountingHole_3.2mm_M3', {}, bom=False),
 'H4':  P('Mechanical:MountingHole', 'M3', 'MountingHole:MountingHole_3.2mm_M3', {}, bom=False),
}

def pcb_net(name):
    """Net name as KiCad derives it from the schematic (local labels on the root sheet get a leading /)."""
    return name if name == 'GND' else '/' + name

def nets(board_only=False):
    n = {}
    for ref, p in PARTS.items():
        if board_only and not p['board']:
            continue
        for pin, net in p['pins'].items():
            n.setdefault(net, []).append((ref, pin))
    return n

def sym_uuid(ref, unit=1):
    return str(_uuid.uuid5(_uuid.NAMESPACE_DNS, 'uhf_pcb_antenna/%s/%d' % (ref, unit)))
ROOT_UUID = str(_uuid.uuid5(_uuid.NAMESPACE_DNS, 'uhf_pcb_antenna/root'))
