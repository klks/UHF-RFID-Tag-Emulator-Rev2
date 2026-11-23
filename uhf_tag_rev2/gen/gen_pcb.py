#!/usr/bin/env python3
"""Builds uhf_tag_rev2.kicad_pcb from gen/design.py (parts + nets) and the placement / routes below.

Run with KiCad's Python (needs pcbnew):
  "C:/Users/<user>/AppData/Local/Programs/KiCad/10.0/bin/python.exe" gen/gen_pcb.py
The board file is loaded (it started as a copy of uhf_tag/uhf_tag.kicad_pcb), emptied and rebuilt, so
the run is repeatable.
"""
import os, sys, math
import pcbnew
from pcbnew import FromMM as MM, ToMM, VECTOR2I

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import design
try:
    import labels                                         # hand-tuned reference positions / leaders
except ImportError:
    labels = None
PRJ = os.path.dirname(HERE)
PCB = os.path.join(PRJ, 'uhf_tag_rev2.kicad_pcb')
KICAD_FP = os.environ.get('KICAD10_FOOTPRINT_DIR') or os.path.expandvars(r'%LOCALAPPDATA%/Programs/KiCad/10.0/share/kicad/footprints')

X0 = 58.81          # x of the RF column (SMA centre pin, match, detector)
BRD_L, BRD_R, BRD_T, BRD_B = 41.5, 84.0, 43.0, 152.5     # board outline (42.5 x 109.5 mm)
# DevEBox core board: rows 27.94 mm apart, USB end (pin 1) towards the bottom edge of this board
CORE_XR, CORE_XL, CORE_Y1 = 75.22, 47.28, 141.26          # x of its left / right row as seen here, y of pin 1
TAB_L, TAB_R, TAB_B = BRD_L, BRD_R, BRD_B
J5_X = 81.0                                                # UART header on the right of J1
HOLE_INSET = 3.0                                           # M3 hole centres from the board edges
CPW_W, CPW_GAP = 1.5, 0.25                                 # 50 ohm grounded CPW on 1.6 mm FR-4 (calc/cpwg.py)
TP_GND_X = BRD_R - 2.5                                     # GND test loops in a row along the right edge
LOGO_POS = (62.3, 65.2)                                    # Logo artwork on the bottom silkscreen, behind the RF section
SMA_Y = BRD_T + 2.51                                       # SMA pad centre: pad end 0.51 mm from the edge

PLACE = {   # ref: (x, y, rotation); a 4th element 'A' = final coordinates (not spread by ym)
 'J4': (X0, SMA_Y, 0, 'A'),
 'Lm1': (X0, 51.5, 270), 'Cm1': (56.9, 54.4, 180), 'Lm2': (X0, 57.6, 270),
 'J1': (CORE_XR, CORE_Y1, 180, 'A'), 'J2': (CORE_XL, CORE_Y1, 180, 'A'), 'J5': (J5_X, CORE_Y1 - 7 * 2.54, 180, 'A'),
 'H1': (BRD_L + HOLE_INSET, BRD_T + HOLE_INSET, 0, 'A'), 'H2': (BRD_R - HOLE_INSET, BRD_T + HOLE_INSET, 0, 'A'),
 'H3': (BRD_L + HOLE_INSET, BRD_B - HOLE_INSET, 0, 'A'), 'H4': (BRD_R - HOLE_INSET, BRD_B - HOLE_INSET, 0, 'A'),
 'Cd1': (56.0, 60.6, 180), 'C1': (61.6, 60.6, 0),
 'Cc1': (X0, 63.25, 270), 'Ld1': (X0, 66.6, 270), 'D1': (X0, 69.9, 90),
 'C2': (62.5, 70.84, 0), 'R1': (61.4625, 75.5, 270, 'A'),
 'Cb1': (55.1, 72.44, 180, 'A'), 'Rb1': (55.1375, 70.35, 0, 'A'), 'D2': (53.2, 75.7, 0, 'A'), 'D4': (57.4, 75.7, 180, 'A'),
 'U1': (65.6, 60.6, 180), 'C_rf1': (66.9, 63.3, 270), 'Ropen1': (66.9, 57.6, 90),
 'Rv1': (64.2, 56.4, 270), 'Rv2': (64.2, 64.6, 90),
 'U2': (73.0, 60.6, 180), 'C3': (68.9625, 60.6, 90, 'A'),
 # video amplifier on the right of the detector (room for the silkscreen)
 'R3': (63.7, 69.4625, 0, 'A'), 'U3': (67.6, 70.6, 270, 'A'), 'R4': (71.4, 70.4625, 270, 'A'), 'R5': (71.4, 74.3, 270, 'A'),
 'C5': (73.45, 70.5, 270, 'A'), 'C4': (68.55, 74.62, 270, 'A'),
 'Ramp1': (75.3, 74.5, 270, 'A'), 'Rdet1': (75.3, 78.4, 270, 'A'), 'Rmod1': (76.6, 85.5, 270, 'A'),
 'Lv1': (64.62, 79.0, 270),
 'TP1': (64.9, 76.9, 0, 'A'), 'TP2': (71.7, 78.5, 0, 'A'),
 # AGC peak detector in the lower left, Q1 / R8 / Ragc1 stay at the detector
 'R7': (48.5, 81.5, 0, 'A'), 'D3': (52.8, 81.5, 180, 'A'), 'C6': (54.45, 84.7, 270, 'A'), 'R10': (51.9, 84.6625, 270, 'A'),
 'R8': (49.5, 67.65, 270, 'A'), 'Q1': (53.2, 66.6, 0), 'Ragc1': (56.2, 67.45, 270, 'A'), 'TP4': (43.9, 75.0, 0, 'A'),
 'R2': (74.6, 82.5, 0, 'A'), 'TP5': (TP_GND_X, 83.5, 0, 'A'), 'C7': (67.4, 79.0, 0),
 'TP3': (TP_GND_X, 64.5, 0, 'A'), 'TP7': (TP_GND_X, 69.0, 0, 'A'),   # GND loops at the right edge, TP5 (MOD_L) well below
 'TP6': (43.9, 69.0, 0, 'A'),                                        # GND loop on the left, next to TP4 (AGC)
 'TP8': (60.0, 85.5, 0, 'A'), 'TP9': (71.4, 85.6, 0, 'A'),           # DET_IN (PA1 side), front-end 3V3
 # log flash under the core board, between the socket rows
 'U4': (56.5, 114.6, 0, 'A'), 'R9': (50.9975, 108.9, 270, 'A'), 'C8': (62.4, 110.6, 90, 'A'), 'R6': (63.1, 113.965, 180, 'A'),
}

def nc_pin_name(ref, num):
    return 'COM' if ref == 'D2' else 'Pin_' + num        # pin names of the schematic symbols
RF, SIG, PWR = 0.8, 0.3, 0.4
F, B = 'F', 'B'
ROUTES = [  # (net, width, layer, [points]); a point is 'REF.pad', (x, y) or ('A', x, y) = final coordinates
 # ('A' points in NMOD, MOD_B, MOD_L, DET_OUT, AGC_B / AGC_C and P3V3 near U2 / Lv1: DET_A, MOD, P3V3_J: hand edits made in KiCad)
 # --- RF input: 50 ohm grounded CPW from the SMA through the match pads ---
 ('ANT', CPW_W, F, ['J4.1', 'Lm1.1']),
 ('ANT_M', CPW_W, F, ['Lm1.2', 'Lm2.1']),
 ('ANT_M', 1.0, F, ['Cm1.1', (X0, 54.4)]),
 # --- RF column ---
 ('RFNODE', RF, F, ['Lm2.2', 'Cc1.1']),
 ('RFNODE', RF, F, ['Cd1.1', 'C1.1']),
 ('DET_M', RF, F, ['Cc1.2', 'Ld1.1']),
 ('DET', 0.5, F, ['Ld1.2', 'D1.3']),
 # --- switch ---
 ('RFC', 0.35, F, ['C1.2', 'U1.5']),
 ('RF_SHORT', 0.35, F, ['U1.1', (66.9, 61.75), 'C_rf1.1']),
 ('RF_OPEN', 0.35, F, ['U1.3', ('A', 66.9, 59.4875), 'Ropen1.1']),
 ('GND', 0.35, F, ['U1.2', ('A', 67.925, 60.6), 'C3.2']),
 ('SW_V1', SIG, F, ['U1.4', ('A', 64.7625, 59.65), ('A', 64.2, 59.0875), 'Rv1.2']),
 ('SW_V2', SIG, F, ['U1.6', ('A', 64.7625, 61.7438), ('A', 64.2, 62.3062), 'Rv2.2']),
 ('NMOD', SIG, F, ['U2.4', (71.65, 58.6), ('A', 72.6, 58.6), ('A', 73.0, 59.0), ('A', 73.0, 62.4), ('A', 73.5, 62.9),
                   (74.35, 62.6), 'U2.1']),
 ('NMOD', SIG, F, [(71.65, 58.6), ('A', 71.65, 56.15), ('A', 71.0, 55.5), ('A', 64.2125, 55.5), 'Rv1.1']),
 ('MOD_B', SIG, F, ['U2.6', ('A', 71.65, 62.35), ('A', 69.3, 64.7), ('A', 69.3, 67.2), ('A', 69.0, 67.5), ('A', 64.5, 67.5),
                   ('A', 64.2, 67.2), 'Rv2.1']),
 ('P3V3', PWR, F, ['U2.5', ('A', 70.0, 60.6), ('A', 70.0, 62.0), ('A', 69.6375, 61.6375), 'C3.1']),
 ('MOD_L', SIG, F, ['U2.3', ('A', 77.45, 59.65), ('A', 77.8, 60.0), ('A', 77.8, 83.5), ('A', 76.8, 84.5), 'Rmod1.1']),   # pour between it and DET
 ('MOD_L', SIG, F, [('A', 77.8, 83.5), 'TP5.1']),
 ('MOD_L', SIG, F, ['R2.2', ('A', 77.8, 82.5)]),
 # --- header ---
 ('MOD', SIG, F, ['Rmod1.2', ('A', 77.85, 86.5)]),
 ('MOD', SIG, B, [('A', 77.85, 86.5), ('A', 77.85, 123.0), ('A', 77.37, 123.48), 'J1.8']),   # between the J1 and J7 rows
 # --- core board sockets (final coordinates) ---
 ('P3V3_J', 0.6, F, ['Lv1.2', ('A', 64.62, 137.12), ('A', 66.0, 138.5), ('A', 75.0, 138.5), 'J1.2']),   # core 3V3 -> Lv1
 ('PA9_TX', SIG, F, ['J1.9', 'J5.2']),
 ('PA10_RX', SIG, F, ['J1.10', 'J5.3']),
 ('DET_IN', SIG, F, ['Rdet1.2', ('A', 75.3, 80.0), ('A', 74.3, 81.0), ('A', 58.0, 81.0), ('A', 57.0, 82.0),
                     ('A', 57.0, 96.2), ('A', 50.04, 103.16), 'J2.16']),   # to PA1
 # --- 3V3 distribution (trunk on the bottom layer) ---
 ('P3V3', PWR, F, ['Lv1.1', ('A', 65.91, 83.45), (66.36, 77.4), ('A', 66.3625, 83.0025), 'C7.1']),
 ('P3V3', PWR, B, [(66.36, 77.4), ('A', 66.36, 79.14), ('A', 70.0, 75.5), ('A', 70.0, 62.0)]),
 ('P3V3', PWR, F, ['R2.1', ('A', 72.2, 82.5)]),
 ('P3V3', PWR, B, [('A', 72.2, 82.5), ('A', 66.36, 82.5)]),
 ('P3V3', PWR, B, [('A', 66.36, 81.55), ('A', 50.15, 81.55)]),
 ('P3V3', PWR, F, ['U3.5', 'C4.1', ('A', 70.0, 73.5825)]),
 ('GND', PWR, F, ['C4.2', ('A', 67.2, 75.6575)]),
 ('GND', SIG, F, ['U3.2', ('A', 67.6, 68.2)]),
 # --- detector video ---
 ('DET_RAW', SIG, F, ['D1.2', 'C2.1']),
 ('DET_RAW', SIG, F, ['C2.1', ('A', 61.4625, 70.7), 'R3.1']),
 ('DET_RAW', SIG, F, ['C2.1', 'R1.1']),
 ('DET_RAW', SIG, F, ['R1.1', ('A', 64.0, 74.5), ('A', 64.9, 75.4), 'TP1.1']),
 ('DET_IN', SIG, F, [('A', 57.0, 85.5), 'TP8.1']),
 ('P3V3', PWR, F, ['TP9.1', ('A', 71.4, 84.0)]),                     # pad -> via -> bottom 3V3 link to R2
 ('P3V3', PWR, B, [('A', 71.4, 84.0), ('A', 71.4, 82.5)]),
 # ground returns added after the layout review
 ('GND', SIG, F, ['Cb1.2', ('A', 52.85, 72.44)]),
 ('GND', SIG, F, [('A', 52.85, 71.95), ('A', 52.85, 72.95)]),
 ('GND', 0.35, F, ['C_rf1.2', ('A', 65.55, 64.6375)]),
 ('GND', 0.35, F, ['C_rf1.2', ('A', 68.2, 64.6375)]),
 ('GND', SIG, F, ['U2.2', ('A', 75.9, 60.6)]),
 ('GND', PWR, F, ['C7.2', ('A', 68.4375, 85.9)]),
 ('GND', SIG, F, ['Q1.2', ('A', 51.65, 68.45), ('A', 51.0, 69.1)]),    # Q1 emitter (AGC current)
 ('GND', SIG, F, ['Cd1.2', ('A', 53.85, 60.6)]),                         # detector match shunt
 ('GND', SIG, F, [('A', 53.85, 60.0), ('A', 53.85, 61.2)]),
 ('DET_RAW', SIG, F, ['Ragc1.2', ('A', 56.45, 68.45), ('A', 57.3, 69.3)]),                     # AGC load: under the RF column
 ('DET_RAW', SIG, B, [('A', 57.3, 69.3), ('A', 58.7, 70.7), ('A', 61.4625, 70.7)]),
 # --- detector bias (BAT54S): DET_A = anode end of the doubler ---
 ('DET_A', 0.5, F, ['D1.1', 'Cb1.1']),
 ('DET_A', SIG, F, ['Rb1.2', 'Cb1.1', ('A', 56.1375, 73.8775), ('A', 56.46, 74.2), ('A', 56.2, 74.46), ('A', 56.2, 75.4375), 'D4.3']),
 ('DET_A', SIG, F, [('A', 56.46, 74.2), ('A', 57.8, 74.2), 'D4.2']),
 ('DET_A', SIG, F, [('A', 56.46, 74.2), ('A', 52.8125, 74.2), 'D2.1']),
 ('P3V3', PWR, F, ['Rb1.1', ('A', 49.8, 70.35)]),
 ('P3V3', PWR, B, [('A', 49.8, 70.35), ('A', 49.8, 81.2), ('A', 50.15, 81.55)]),   # west of Cb1's ground vias
 ('GND', SIG, F, ['D2.2', ('A', 51.0, 76.65)]),
 ('GND', SIG, F, ['D4.1', ('A', 59.75, 76.65)]),   # via clear of the pad
 ('AMP_P', SIG, F, ['R3.2', 'U3.3']),
 ('AMP_N', SIG, F, ['U3.4', ('A', 66.65, 70.95), ('A', 67.0, 70.6), ('A', 70.5375, 70.6), 'R4.2', 'R5.1']),   # under U3, between its pad rows
 ('AMP_N', SIG, F, ['R4.2', ('A', 73.45, 71.4625)]),
 ('AMP_OUT', SIG, F, ['U3.1', 'R4.1', 'C5.1', ('A', 74.9625, 69.4625), ('A', 75.3, 69.8), 'Ramp1.1']),
 ('DET_OUT', SIG, F, ['Ramp1.2', 'Rdet1.1']),
 ('DET_OUT', SIG, F, ['Rdet1.1', ('A', 72.8, 77.4), 'TP2.1']),
 ('DET_OUT', SIG, F, ['TP2.1', ('A', 70.7, 79.5), ('A', 48.5, 79.5), ('A', 47.5, 80.5), 'R7.1']),   # AGC feed
 # --- AGC ---
 ('AGC_A', SIG, F, ['R7.2', 'D3.2']),
 ('AGC_C', SIG, F, ['D3.1', 'C6.1', 'R10.1', ('A', 47.4, 83.6625), ('A', 46.2, 82.4625), ('A', 46.2, 67.85), ('A', 47.4, 66.65), 'R8.1']),
 ('AGC_C', SIG, F, [('A', 46.2, 75.0), 'TP4.1']),
 ('AGC_B', SIG, F, ['R8.2', ('A', 50.1625, 68.65), 'Q1.1']),
 ('AGC_L', SIG, F, ['Q1.3', ('A', 55.15, 67.5), 'Ragc1.1']),
]
# log flash U4 (SPI1): CS / MISO straight from J2, SCK / MOSI under it on the bottom layer
ROUTES += [
 ('SPI_CS', SIG, F, ['J2.13', ('A', 50.9975, 110.78), 'U4.1']),
 ('SPI_CS', SIG, F, ['R9.2', ('A', 50.9975, 110.78)]),
 ('P3V3_J', PWR, F, ['R9.1', ('A', 64.62, 107.9)]),
 ('SPI_MISO', SIG, F, ['J2.11', ('A', 49.5, 115.86), ('A', 51.395, 113.965), 'U4.2']),
 ('SPI_SCK', SIG, B, ['J2.12', ('A', 60.32, 113.32), ('A', 62.6, 115.6)]),
 ('SPI_SCK', SIG, F, [('A', 62.6, 115.6), ('A', 62.235, 115.235), 'U4.6']),
 ('SPI_MOSI', SIG, B, ['J2.10', ('A', 61.72, 118.4), ('A', 62.6, 117.52)]),
 ('SPI_MOSI', SIG, F, [('A', 62.6, 117.52), ('A', 61.585, 116.505), 'U4.5']),
 ('SPI_WPHOLD', SIG, F, ['U4.3', ('A', 56.5, 115.235), ('A', 56.5, 113.965), 'U4.7', 'R6.2']),   # under U4
 ('P3V3_J', PWR, F, ['U4.8', ('A', 62.4, 112.695), ('A', 64.62, 112.695)]),
 ('P3V3_J', PWR, F, ['C8.1', ('A', 62.4, 112.695)]),
 ('P3V3_J', PWR, F, ['R6.1', ('A', 64.62, 113.965)]),
 ('GND', PWR, F, ['C8.2', ('A', 63.1625, 108.8), ('A', 63.75, 108.8)]),
 ('GND', PWR, F, ['U4.4', ('A', 51.3, 116.505)]),
]

VIAS = [('DET_RAW', 'A', 57.3, 69.3), ('DET_RAW', 'A', 61.4625, 70.7), ('P3V3', 'A', 49.8, 70.35),
        ('GND', 'A', 51.0, 76.65), ('GND', 'A', 59.75, 76.65), ('GND', 'A', 67.2, 75.6575), ('GND', 'A', 67.6, 68.2),
        ('P3V3', 'A', 70.0, 62.0), ('P3V3', 66.36, 77.4), ('P3V3', 'A', 70.0, 73.5825), ('P3V3', 'A', 72.2, 82.5),
        ('MOD', 'A', 77.85, 86.5), ('P3V3', 'A', 71.4, 84.0),
        ('GND', 'A', 52.85, 71.95), ('GND', 'A', 52.85, 72.95), ('GND', 'A', 65.55, 64.6375), ('GND', 'A', 68.2, 64.6375),
        ('GND', 'A', 75.9, 60.6), ('GND', 'A', 67.9, 60.6), ('GND', 'A', 68.4375, 85.9),
        ('GND', 'A', 51.0, 69.1), ('GND', 'A', 53.85, 60.0), ('GND', 'A', 53.85, 61.2), ('GND', 'A', 43.9, 72.0),
        ('SPI_SCK', 'A', 62.6, 115.6), ('SPI_MOSI', 'A', 62.6, 117.52), ('GND', 'A', 63.75, 108.8), ('GND', 'A', 51.3, 116.505),
        # ground vias at the RF returns
        # via fence along the CPW (1.6 mm from the centre line)
        ('GND', X0 - 1.6, 48.4), ('GND', X0 - 1.6, 49.8), ('GND', X0 - 1.6, 51.2), ('GND', X0 - 1.6, 52.5),
        ('GND', X0 + 1.6, 48.4), ('GND', X0 + 1.6, 49.8), ('GND', X0 + 1.6, 51.2), ('GND', X0 + 1.6, 52.6),
        ('GND', X0 + 1.6, 54.0), ('GND', X0 + 1.6, 55.4), ('GND', X0 + 1.6, 56.8),
        ('GND', 'A', 66.9, 65.9),    # C_rf1 return, close to its pad
        ('GND', 68.4, 57.0), ('GND', 54.0, 58.9), ('GND', 54.0, 56.6),
        ('GND', 64.9, 70.84), ('GND', 54.6, 62.0), ('GND', 63.0, 54.2), ('GND', 66.6, 54.2),
        ]

FAB_ONLY = ['J1', 'J2']      # references kept on F.Fab although a silkscreen spot exists (as on the hand-edited board)
NO_STITCH = [(69.5, 59.0), (77.0, 59.0), (72.2, 128.6)]  # automatic GND stitching spots left empty (not on the hand-edited board)

def ym(y):
    """Spreads the front end along y (keeps the order of everything): the placement and the routes
    above are written on a compact grid, this opens the gaps the courtyards need."""
    return y + (0.3 if y > 62.0 else 0) + (0.6 if y > 65.0 else 0) + (0.7 if y > 68.5 else 0) + (4.0 if y > 71.9 else 0)

def P(x, y):
    return VECTOR2I(MM(x), MM(y))

def main():
    # empty the board file first (text level): keep only the header, layer table and setup of the
    # rev1 file it was copied from, drop the 4-layer stackup and the two inner layers
    import sx
    root = sx.parse(open(PCB, encoding='utf8').read())
    keep = ('version', 'generator', 'generator_version', 'general', 'paper', 'layers', 'setup', 'embedded_fonts')
    root = [root[0]] + [e for e in root[1:] if isinstance(e, list) and e[0] in keep]
    for e in root[1:]:
        if e[0] == 'setup':
            e[:] = [c for c in e if not (isinstance(c, list) and c[0] == 'stackup')]
        if e[0] == 'layers':
            e[:] = [c for c in e if not (isinstance(c, list) and str(c[1]).startswith('In'))]
            for c in e[1:]:
                if c[1] == 'B.Cu':
                    c[:] = [c[0], c[1], 'signal']
    open(PCB, 'w', encoding='utf8', newline=chr(10)).write(sx.dump(root) + chr(10))
    board = pcbnew.LoadBoard(PCB)
    board.SetCopperLayerCount(2)
    tb = board.GetTitleBlock()
    tb.SetTitle('UHF Gen2 tag emulator front end, rev2 (SMA input, BAT54S detector)')
    tb.SetRevision('2.0')
    tb.SetComment(0, 'Generated by gen/gen_pcb.py from gen/design.py - not yet built or measured')

    # ---------------- nets ----------------
    nets = {}
    for name in design.nets():
        ni = pcbnew.NETINFO_ITEM(board, design.pcb_net(name))
        board.Add(ni)
        nets[name] = ni

    # ---------------- footprints ----------------
    fps = {}
    for ref, part in design.PARTS.items():
        lib, name = part['fp'].split(':')
        libdir = os.path.join(PRJ, lib + '.pretty') if lib == 'uhf_tag_rev2' else os.path.join(KICAD_FP, lib + '.pretty')
        fp = pcbnew.FootprintLoad(libdir, name)
        if fp is None:
            raise SystemExit('footprint not found: ' + part['fp'])
        fp.SetFPID(pcbnew.LIB_ID(lib, name))
        fp.SetReference(ref)
        fp.SetValue(part['val'])
        x, y, rot = PLACE[ref][:3]
        board.Add(fp)
        fp.SetPosition(P(x, y if len(PLACE[ref]) > 3 else ym(y)))
        fp.SetOrientationDegrees(rot)
        fp.SetPath(pcbnew.KIID_PATH('/' + design.sym_uuid(ref)))
        try:
            fp.SetSheetname('/'); fp.SetSheetfile('uhf_tag_rev2.kicad_sch')
        except Exception:
            pass
        if part['dnp']:
            fp.SetDNP(True)
        for fname, key in (('Description', 'note'), ('MPN', 'mpn'), ('LCSC', 'lcsc'), ('Source', 'src')):
            fp.SetField(fname, part[key])
            fld = fp.GetField(fname)
            if fld: fld.SetVisible(False)
        fp.SetExcludedFromBOM(design.no_bom(ref))
        fp.SetField('Datasheet', '')
        for pad in fp.Pads():
            net = part['pins'].get(pad.GetNumber())
            if net == 'NC':            # same name as the schematic gives an unconnected pin (parity)
                nc = 'unconnected-(%s-%s-Pad%s)' % (ref, nc_pin_name(ref, pad.GetNumber()), pad.GetNumber())
                ni = pcbnew.NETINFO_ITEM(board, nc); board.Add(ni); pad.SetNet(ni)
            elif net:
                pad.SetNet(nets[net])
                if net == 'GND' and (part['fp'] == design.TPL or ref in ('J1', 'J2', 'J5')):   # thermal spokes: THT into the pour
                    pad.SetLocalZoneConnection(pcbnew.ZONE_CONNECTION_THERMAL)
        # keep the silkscreen readable: small reference text, value only on Fab
        r = fp.Reference()
        r.SetTextSize(VECTOR2I(MM(1.0), MM(1.0))); r.SetTextThickness(MM(0.15))
        r.SetLayer(pcbnew.F_Fab)            # moved to the silkscreen further down where there is room
        r.SetPosition(fp.GetPosition())
        if ref[0] == 'H' and ref[1:].isdigit():
            r.SetVisible(False)
        fps[ref] = fp

    # ---------------- artwork: board-only footprint (no symbol), flipped to the bottom ----------------
    logo = pcbnew.FootprintLoad(os.path.join(PRJ, 'uhf_tag_rev2.pretty'), 'Logo')   # made by gen/gen_logo.py
    if logo is None:
        raise SystemExit('Logo footprint missing: run gen/gen_logo.py first')
    logo.SetFPID(pcbnew.LIB_ID('uhf_tag_rev2', 'Logo'))
    logo.SetReference('LOGO1'); logo.SetValue('Logo')
    logo.Reference().SetVisible(False); logo.Value().SetVisible(False)
    logo.SetBoardOnly(True); logo.SetExcludedFromBOM(True)
    board.Add(logo)
    logo.SetPosition(P(*LOGO_POS))
    logo.Flip(logo.GetPosition(), pcbnew.FLIP_DIRECTION_LEFT_RIGHT)     # B.SilkS, mirrored: reads right from below

    def pt(p):
        if isinstance(p, str):
            ref, num = p.split('.')
            for pad in fps[ref].Pads():
                if pad.GetNumber() == num:
                    return pad.GetPosition()
            raise SystemExit('no pad ' + p)
        if p[0] == 'A':
            return P(p[1], p[2])
        return P(p[0], ym(p[1]))

    layer = {F: pcbnew.F_Cu, B: pcbnew.B_Cu}
    for net, w, lay, pts in ROUTES:
        for a, b in zip(pts[:-1], pts[1:]):
            t = pcbnew.PCB_TRACK(board)
            t.SetStart(pt(a)); t.SetEnd(pt(b)); t.SetWidth(MM(w)); t.SetLayer(layer[lay]); t.SetNet(nets[net])
            board.Add(t)

    def via(net, x, y):
        v = pcbnew.PCB_VIA(board)
        v.SetPosition(P(x, y))
        v.SetLayerPair(pcbnew.F_Cu, pcbnew.B_Cu)
        try:
            v.SetWidth(pcbnew.F_Cu, MM(0.6))
        except TypeError:
            v.SetWidth(MM(0.6))
        v.SetDrill(MM(0.3))
        v.SetNet(nets[net])
        board.Add(v)
    for v in VIAS:
        if v[1] == 'A':
            via(v[0], v[2], v[3])
        else:
            via(v[0], v[1], ym(v[2]))

    # ---------------- outline: rectangle with 1.5 mm corner radius ----------------
    def line(a, b, lay=pcbnew.Edge_Cuts, w=0.05):
        s = pcbnew.PCB_SHAPE(board); s.SetShape(pcbnew.SHAPE_T_SEGMENT)
        s.SetStart(P(*a)); s.SetEnd(P(*b)); s.SetLayer(lay); s.SetWidth(MM(w)); board.Add(s)
    def arc(a, m, b):
        s = pcbnew.PCB_SHAPE(board); s.SetShape(pcbnew.SHAPE_T_ARC)
        s.SetArcGeometry(P(*a), P(*m), P(*b)); s.SetLayer(pcbnew.Edge_Cuts); s.SetWidth(MM(0.05)); board.Add(s)
    r, q = 1.5, 1.5 * (1 - 1 / math.sqrt(2))
    L, R, T, Bt = BRD_L, BRD_R, BRD_T, BRD_B
    line((L + r, T), (R - r, T)); arc((R - r, T), (R - q, T + q), (R, T + r))
    line((R, T + r), (R, Bt - r)); arc((R, Bt - r), (R - q, Bt - q), (R - r, Bt))
    line((R - r, Bt), (L + r, Bt)); arc((L + r, Bt), (L + q, Bt - q), (L, Bt - r))
    line((L, Bt - r), (L, T + r)); arc((L, T + r), (L + q, T + q), (L + r, T))

    # ---------------- zones ----------------
    def zone(net, lay, poly, clearance=CPW_GAP, name=''):
        z = pcbnew.ZONE(board)
        z.SetLayer(lay)
        if net:
            z.SetNet(nets[net])
        o = z.Outline(); o.NewOutline()
        for x, y in poly:
            o.Append(MM(x), MM(y))
        z.SetLocalClearance(MM(clearance)); z.SetMinThickness(MM(0.25))
        z.SetPadConnection(pcbnew.ZONE_CONNECTION_FULL)
        z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
        if name: z.SetZoneName(name)
        board.Add(z)
        return z
    island = [(BRD_L, BRD_T), (BRD_R, BRD_T), (BRD_R, BRD_B), (BRD_L, BRD_B)]
    zone('GND', pcbnew.F_Cu, island, name='GND_top')        # its clearance is the CPW gap
    zone('GND', pcbnew.B_Cu, island, name='GND_bottom')

    # ---------------- ground stitching vias (automatic, only where nothing is in the way) -------------
    obstacles = []
    for fp in board.GetFootprints():
        for pad in fp.Pads():
            bb = pad.GetBoundingBox()
            obstacles.append((ToMM(bb.GetLeft()), ToMM(bb.GetTop()), ToMM(bb.GetRight()), ToMM(bb.GetBottom())))
        bb = fp.GetCourtyard(pcbnew.F_CrtYd).BBox()
        if bb.GetWidth() > 0:
            obstacles.append((ToMM(bb.GetLeft()), ToMM(bb.GetTop()), ToMM(bb.GetRight()), ToMM(bb.GetBottom())))
    segs = [(ToMM(t.GetStart().x), ToMM(t.GetStart().y), ToMM(t.GetEnd().x), ToMM(t.GetEnd().y), ToMM(t.GetWidth()) if t.GetClass() == 'PCB_TRACK' else 0.6)
            for t in board.GetTracks()]
    def seg_dist(px, py, x1, y1, x2, y2):
        dx, dy = x2 - x1, y2 - y1
        l2 = dx * dx + dy * dy
        t = 0 if l2 == 0 else max(0, min(1, ((px - x1) * dx + (py - y1) * dy) / l2))
        return math.hypot(px - (x1 + t * dx), py - (y1 + t * dy))
    n = 0
    y = BRD_T + 1.6
    while y < TAB_B - 1.2:
        x = TAB_L + 1.5
        while x < TAB_R - 1.2:
            ok = all(not (l - 0.6 < x < r + 0.6 and t - 0.6 < y < b + 0.6) for l, t, r, b in obstacles)
            ok = ok and all(seg_dist(x, y, a, b_, c, d) > w / 2 + 0.75 for a, b_, c, d, w in segs)
            ok = ok and all(math.hypot(x - sx_, y - sy_) > 0.01 for sx_, sy_ in NO_STITCH)
            if ok:
                via('GND', x, y); segs.append((x, y, x, y, 0.6)); n += 1
            x += 2.4
        y += 2.4
    print('stitching vias:', n)

    # ---------------- silkscreen ----------------
    def box_of(item, grow=0.0):
        bb = item.GetBoundingBox()
        return (ToMM(bb.GetLeft()) - grow, ToMM(bb.GetTop()) - grow, ToMM(bb.GetRight()) + grow, ToMM(bb.GetBottom()) + grow)
    silk_boxes = []
    def text(s, x, y, size=1.0, lay=pcbnew.F_SilkS, just=None, ang=0):
        t = pcbnew.PCB_TEXT(board); t.SetText(s); t.SetPosition(P(x, y)); t.SetLayer(lay)
        if ang:
            t.SetTextAngleDegrees(ang)
        t.SetTextSize(VECTOR2I(MM(size), MM(size))); t.SetTextThickness(MM(size * 0.15))
        if lay == pcbnew.B_SilkS:
            t.SetMirrored(True)
        board.Add(t)
        if lay == pcbnew.F_SilkS:
            silk_boxes.append(box_of(t))
    text('uhf_tag rev2', 70.0, 51.5, 1.2)
    text('SMA 50R', 68.0, 45.2, 1.0)
    # core board: outline, orientation and pin names
    cl, cr = CORE_XL - 1.415, CORE_XR + 1.415                  # 30.77 mm wide
    ct, cb = CORE_Y1 - 53.485, CORE_Y1 + 5.225                  # 58.71 mm long
    for a, b_ in (((cl, ct), (cr, ct)), ((cr, ct), (cr, cb)), ((cr, cb), (cl, cb)), ((cl, cb), (cl, ct))):
        line(a, b_, pcbnew.F_Fab, 0.1)
    text('STM32G431', 57.0, 124.0, 1.0)
    text('CORE', 57.0, 126.0, 1.0)
    text('USB / SWD END', 61.25, 145.3, 1.0)
    text('KEY END', 60.6436, 93.5866, 1.0)
    for i in range(20):
        y = CORE_Y1 - 2.54 * i
        text(design.CORE_L_NAMES[i], CORE_XR - 3.6, y, 1.0, pcbnew.B_SilkS)     # pin names on the bottom
        text(design.CORE_R_NAMES[i], CORE_XL + 3.6, y, 1.0, pcbnew.B_SilkS)
    ux = CORE_XR + 3.0                                        # J5 pin names between J1 and J5
    text('G', ux, CORE_Y1 - 7 * 2.54, 1.0)
    text('TX', ux, CORE_Y1 - 8 * 2.54, 1.0)
    text('RX', ux, CORE_Y1 - 9 * 2.54, 1.0)
    text('UART', J5_X, CORE_Y1 - 9 * 2.54 - 2.6, 1.0)
    # supply pins of J1 (a bench supply goes into pin 2; pin 1 is the core board's 5V)
    for i_, name_ in enumerate(('5V', '3V3', 'GND')):
        text(name_, CORE_XR + 3.4, CORE_Y1 - 2.54 * i_, 1.0)

    # reference designators: put each one on the silkscreen next to its part if a free spot exists
    # (outside every courtyard, pad and other text), otherwise leave it on F.Fab (assembly drawing)
    solid = []
    for fp in board.GetFootprints():
        cb_ = fp.GetCourtyard(pcbnew.F_CrtYd).BBox()
        if cb_.GetWidth() > 0:
            solid.append((ToMM(cb_.GetLeft()), ToMM(cb_.GetTop()), ToMM(cb_.GetRight()), ToMM(cb_.GetBottom())))
        for pad in fp.Pads():
            solid.append(box_of(pad, 0.1))
    # vias are tented (board setup), so text may sit on the ground stitching vias; signal vias stay
    # visible (a label over one makes it look missing)
    for t in board.GetTracks():
        if t.GetClass() == 'PCB_VIA' and t.GetNetname() != 'GND':
            solid.append(box_of(t, 0.1))
    def hits(b, boxes, gap):
        return any(b[0] < o[2] + gap and b[2] > o[0] - gap and b[1] < o[3] + gap and b[3] > o[1] - gap for o in boxes)
    def box_gap(a, b):
        dx = max(a[0] - b[2], b[0] - a[2], 0); dy = max(a[1] - b[3], b[1] - a[3], 0)
        return math.hypot(dx, dy)
    crt = {}
    for f in board.GetFootprints():
        cbb = f.GetCourtyard(pcbnew.F_CrtYd).BBox()
        if cbb.GetWidth() > 0:
            crt[f.GetReference()] = (ToMM(cbb.GetLeft()), ToMM(cbb.GetTop()), ToMM(cbb.GetRight()), ToMM(cbb.GetBottom()))
    def unambiguous(lb, ref, margin=0.25):
        """A label without a leader must be clearly nearer its own part than any other part."""
        own = box_gap(lb, crt[ref])
        return all(box_gap(lb, b) > own + margin for k, b in crt.items() if k != ref)
    on_fab = []
    first_pass = {}                                             # ref -> label box placed next to its part
    for fp in sorted(board.GetFootprints(), key=lambda f: f.GetReference()):
        ref = fp.GetReference()
        r = fp.Reference()
        if not r.IsVisible():
            continue
        if labels and ref in labels.REF_LABELS:                 # placed by hand in KiCad
            x, y, ang, lay = labels.REF_LABELS[ref]
            r.SetLayer(pcbnew.F_SilkS if lay == 'silk' else pcbnew.F_Fab)
            r.SetPosition(P(x, y)); r.SetTextAngleDegrees(ang)
            if lay == 'silk':
                silk_boxes.append(box_of(r))
            else:
                on_fab.append(ref)
            continue
        if ref in FAB_ONLY:
            r.SetLayer(pcbnew.F_Fab); r.SetPosition(fp.GetPosition()); r.SetTextAngleDegrees(0)
            on_fab.append(ref)
            continue
        cb_ = fp.GetCourtyard(pcbnew.F_CrtYd).BBox()
        l, t_, rr, b_ = ToMM(cb_.GetLeft()), ToMM(cb_.GetTop()), ToMM(cb_.GetRight()), ToMM(cb_.GetBottom())
        r.SetLayer(pcbnew.F_SilkS); r.SetTextAngleDegrees(0); r.SetPosition(fp.GetPosition())
        mb = box_of(r); w, h = mb[2] - mb[0], mb[3] - mb[1]       # measured text box (taller than the font size)
        cx, cy = (l + rr) / 2, (t_ + b_) / 2
        cands = [(rr + w / 2 + 0.25, cy, 0), (l - w / 2 - 0.25, cy, 0), (cx, t_ - h / 2 - 0.25, 0), (cx, b_ + h / 2 + 0.25, 0),
                 (rr + h / 2 + 0.25, cy, 90), (l - h / 2 - 0.25, cy, 90),
                 (rr + w / 2 + 0.25, t_ + 0.5, 0), (rr + w / 2 + 0.25, b_ - 0.5, 0), (l - w / 2 - 0.25, t_ + 0.5, 0), (l - w / 2 - 0.25, b_ - 0.5, 0)]
        placed = False
        r.SetLayer(pcbnew.F_SilkS)
        for x, y, ang in cands:
            r.SetPosition(P(x, y)); r.SetTextAngleDegrees(ang)
            bx = box_of(r)
            if bx[0] < BRD_L + 0.8 or bx[2] > BRD_R - 0.8 or bx[1] < BRD_T + 0.8 or bx[3] > BRD_B - 0.8:
                continue
            if hits(bx, solid, 0.12) or hits(bx, silk_boxes, 0.2):
                continue
            if ref in crt and not unambiguous(bx, ref):
                continue
            silk_boxes.append(bx); first_pass[ref] = bx; placed = True
            break
        if not placed:
            r.SetLayer(pcbnew.F_Fab); r.SetPosition(fp.GetPosition()); r.SetTextAngleDegrees(0)
            on_fab.append(ref)

    # SMD parts without a spot next to them: the label goes to the nearest free spot further out,
    # with a thin silkscreen leader line to the part. Leaders stay clear of every other courtyard
    # (parts' bodies and their silkscreen), all pads, all text and the other leaders.
    import numpy as np
    fps_by_ref = {f.GetReference(): f for f in board.GetFootprints()}
    pads_all = [box_of(pad, 0.15) for f in board.GetFootprints() for pad in f.Pads()]
    leaders = []                                                # (x1, y1, x2, y2)
    LEADER_W = 0.15
    LEADER_MAX = 4.5                                            # longer leaders get confusing
    def seg_box(x1, y1, x2, y2, b):
        """Does segment (x1,y1)-(x2,y2) touch box b? (Liang-Barsky clip)"""
        t0, t1, dx, dy = 0.0, 1.0, x2 - x1, y2 - y1
        for p, q in ((-dx, x1 - b[0]), (dx, b[2] - x1), (-dy, y1 - b[1]), (dy, b[3] - y1)):
            if p == 0:
                if q < 0: return False
            else:
                t = q / p
                if p < 0:
                    if t > t1: return False
                    t0 = max(t0, t)
                else:
                    if t < t0: return False
                    t1 = min(t1, t)
        return True
    def seg_seg(a, b):
        """Minimum distance between two segments."""
        def pd(px, py, x1, y1, x2, y2):
            dx, dy = x2 - x1, y2 - y1; l2 = dx * dx + dy * dy
            t = 0 if l2 == 0 else max(0, min(1, ((px - x1) * dx + (py - y1) * dy) / l2))
            return math.hypot(px - x1 - t * dx, py - y1 - t * dy)
        def ccw(ax, ay, bx, by, cx, cy):
            return (cy - ay) * (bx - ax) - (by - ay) * (cx - ax)
        (ax, ay, bx, by), (cx, cy, dx, dy) = a, b
        d1, d2 = ccw(ax, ay, bx, by, cx, cy), ccw(ax, ay, bx, by, dx, dy)
        d3, d4 = ccw(cx, cy, dx, dy, ax, ay), ccw(cx, cy, dx, dy, bx, by)
        if d1 * d2 < 0 and d3 * d4 < 0:
            return 0.0
        return min(pd(ax, ay, cx, cy, dx, dy), pd(bx, by, cx, cy, dx, dy), pd(cx, cy, ax, ay, bx, by), pd(dx, dy, ax, ay, bx, by))
    def grow(b, g):
        return (b[0] - g, b[1] - g, b[2] + g, b[3] + g)
    def nearest_on_box(b, x, y):
        return (min(max(x, b[0]), b[2]), min(max(y, b[1]), b[3]))
    if labels:
        for a_, b_ in labels.LEADERS:
            line(a_, b_, pcbnew.F_SilkS, LEADER_W)
            leaders.append((a_[0], a_[1], b_[0], b_[1]))
    smd = [ref for ref in on_fab if ref not in FAB_ONLY and not (labels and ref in labels.REF_LABELS) and fps_by_ref[ref].Pads() and
           all(p.GetAttribute() == pcbnew.PAD_ATTRIB_SMD for p in fps_by_ref[ref].Pads())]
    solid_np = np.array(solid)
    geom = {}                                                   # ref -> (centre, text half sizes, leader end points)
    def add_geom(ref):
        fp = fps_by_ref[ref]; r = fp.Reference(); tb = crt[ref]
        keep = (r.GetLayer(), r.GetPosition(), r.GetTextAngleDegrees())
        tcx, tcy = (tb[0] + tb[2]) / 2, (tb[1] + tb[3]) / 2
        r.SetLayer(pcbnew.F_SilkS); r.SetPosition(P(tcx, tcy))
        size = {}
        for ang in (0, 90):
            r.SetTextAngleDegrees(ang); bx0 = box_of(r)
            size[ang] = ((bx0[2] - bx0[0]) / 2, (bx0[3] - bx0[1]) / 2)
        gb = grow(tb, 0.15); perim = []                         # leader ends 0.15 mm outside the courtyard
        n = max(1, int((gb[2] - gb[0]) / 0.25)); m = max(1, int((gb[3] - gb[1]) / 0.25))
        for i in range(n + 1):
            xx = gb[0] + (gb[2] - gb[0]) * i / n; perim += [(xx, gb[1]), (xx, gb[3])]
        for j in range(m + 1):
            yy = gb[1] + (gb[3] - gb[1]) * j / m; perim += [(gb[0], yy), (gb[2], yy)]
        geom[ref] = (tcx, tcy, size, perim)
        r.SetLayer(keep[0]); r.SetPosition(keep[1]); r.SetTextAngleDegrees(keep[2])
    for ref in smd:
        add_geom(ref)

    def plan(order):
        """Place the labels in this order: {ref: (x, y, angle, leader or None)}, refs that found no spot."""
        sboxes = list(silk_boxes)
        segs, out, failed = [], {}, []
        for ref in order:
            tb = crt[ref]; tcx, tcy, size, perim = geom[ref]
            others = [b for k, b in crt.items() if k != ref]
            sb_np = np.array(sboxes)
            cands = sorted([(math.hypot(ix * 0.25, iy * 0.25) + (0.5 if ang else 0), ang, tcx + ix * 0.25, tcy + iy * 0.25)
                            for ix in range(-28, 29) for iy in range(-28, 29) for ang in (0, 90)])
            hit = None
            for _, ang, x, y in cands:
                hw, hh = size[ang]
                lb = (x - hw, y - hh, x + hw, y + hh)
                if lb[0] < BRD_L + 0.8 or lb[2] > BRD_R - 0.8 or lb[1] < BRD_T + 0.8 or lb[3] > BRD_B - 0.8:
                    continue
                g = 0.12
                if np.any((lb[0] < solid_np[:, 2] + g) & (lb[2] > solid_np[:, 0] - g) & (lb[1] < solid_np[:, 3] + g) & (lb[3] > solid_np[:, 1] - g)):
                    continue
                g = 0.2
                if np.any((lb[0] < sb_np[:, 2] + g) & (lb[2] > sb_np[:, 0] - g) & (lb[1] < sb_np[:, 3] + g) & (lb[3] > sb_np[:, 1] - g)):
                    continue
                if any(seg_box(*s_, grow(lb, 0.2)) for s_ in segs):
                    continue
                if lb[0] < tb[2] + 0.6 and lb[2] > tb[0] - 0.6 and lb[1] < tb[3] + 0.6 and lb[3] > tb[1] - 0.6:
                    if unambiguous(lb, ref):
                        hit = (x, y, ang, None, lb); break       # next to the part: no leader needed
                    continue
                for ex, ey in sorted(perim, key=lambda q: math.hypot(q[0] - x, q[1] - y))[:16]:
                    sx, sy = nearest_on_box(grow(lb, 0.15), ex, ey)
                    cs = (sx, sy, ex, ey)
                    if math.hypot(ex - sx, ey - sy) > LEADER_MAX:
                        continue
                    if any(seg_box(*cs, grow(b, 0.05)) for b in others) or any(seg_box(*cs, b) for b in pads_all):
                        continue
                    if any(seg_box(*cs, grow(b, 0.15)) for b in sboxes) or any(seg_seg(cs, s_) < 0.3 for s_ in segs):
                        continue
                    hit = (x, y, ang, cs, lb); break
                if hit:
                    break
            if hit is None:
                failed.append(ref); continue
            out[ref] = hit[:4]; sboxes.append(hit[4])
            if hit[3]:
                segs.append(hit[3])
        return out, failed

    # greedy by position first; then retry with the parts that failed placed first, keep the best
    order = sorted(smd, key=lambda r_: crt[r_][1])
    best = None
    for _ in range(6):
        res, failed = plan(order)
        if best is None or len(failed) < len(best[1]):
            best = (res, failed)
        if not failed:
            break
        order = failed + [r_ for r_ in order if r_ not in failed]
    res, failed = best
    leadered = []
    for ref in smd:
        fp = fps_by_ref[ref]; r = fp.Reference()
        if ref in res:
            x, y, ang, seg = res[ref]
            r.SetLayer(pcbnew.F_SilkS); r.SetPosition(P(x, y)); r.SetTextAngleDegrees(ang)
            silk_boxes.append(box_of(r)); leadered.append(ref)
            if seg:
                line(seg[:2], seg[2:], pcbnew.F_SilkS, LEADER_W)
        else:
            r.SetLayer(pcbnew.F_Fab); r.SetPosition(fp.GetPosition()); r.SetTextAngleDegrees(0)
    on_fab = [x for x in on_fab if x not in leadered]
    # test points: their signal name (Value) on the silkscreen, next to the reference
    for fp in sorted(board.GetFootprints(), key=lambda f: f.GetReference()):
        if not fp.GetReference().startswith('TP'):
            continue
        v, r = fp.Value(), fp.Reference()
        v.SetLayer(pcbnew.F_SilkS); v.SetVisible(True); v.SetTextAngleDegrees(0)
        v.SetTextSize(VECTOR2I(MM(1.0), MM(1.0))); v.SetTextThickness(MM(0.15))
        if labels and fp.GetReference() in getattr(labels, 'TP_NAMES', {}):        # placed by hand
            x, y, ang = labels.TP_NAMES[fp.GetReference()]
            v.SetPosition(P(x, y)); v.SetTextAngleDegrees(ang); silk_boxes.append(box_of(v))
            continue
        rb = box_of(r) if r.GetLayer() == pcbnew.F_SilkS else box_of(fp)
        rcx, rcy = (rb[0] + rb[2]) / 2, (rb[1] + rb[3]) / 2
        v.SetPosition(P(rcx, rcy)); vb = box_of(v); vw, vh = vb[2] - vb[0], vb[3] - vb[1]
        done = False
        near = [(rcx, rb[3] + vh / 2 + 0.15), (rcx, rb[1] - vh / 2 - 0.15), (rb[2] + vw / 2 + 0.3, rcy), (rb[0] - vw / 2 - 0.3, rcy)]
        grid = sorted(((rcx + ix * 0.25, rcy + iy * 0.25) for ix in range(-16, 17) for iy in range(-16, 17)),
                      key=lambda q: math.hypot(q[0] - rcx, q[1] - rcy))
        for x, y in near + grid:
            v.SetPosition(P(x, y)); bx = box_of(v)
            if bx[0] < BRD_L + 0.8 or bx[2] > BRD_R - 0.8 or bx[1] < BRD_T + 0.8 or bx[3] > BRD_B - 0.8:
                continue
            if hits(bx, solid, 0.12) or hits(bx, silk_boxes, 0.15):
                continue
            silk_boxes.append(bx); done = True
            break
        if not done:
            v.SetLayer(pcbnew.F_Fab); v.SetPosition(fp.GetPosition())
            print('test point name left on F.Fab:', fp.GetReference())
    print('references with a leader line:', ' '.join(leadered) or 'none')
    print('references left on F.Fab only (no free silkscreen spot):', ' '.join(on_fab) or 'none')

    pcbnew.ZONE_FILLER(board).Fill(board.Zones())
    pcbnew.SaveBoard(PCB, board)
    print('saved', PCB, 'footprints', len(board.GetFootprints()), 'tracks', len(board.GetTracks()))

if __name__ == '__main__':
    main()
