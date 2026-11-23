"""uhf_tag_rev2 - the single component / net table.
Both generators read it: gen_sch.py (schematic) and gen_pcb.py (PCB), so the two cannot disagree.

Each part: ref -> dict(sym, val, fp, pins{pin: net}, dnp, mpn, src, lcsc, note)
src: 'on hand' (in the user's SMD_Parts inventory), 'to buy', or '-' (not fitted / generic).
"""
R0805 = 'Resistor_SMD:R_0805_2012Metric_Pad1.20x1.40mm_HandSolder'
C0805 = 'Capacitor_SMD:C_0805_2012Metric_Pad1.18x1.45mm_HandSolder'
L0805 = 'Inductor_SMD:L_0805_2012Metric_Pad1.05x1.20mm_HandSolder'
SOT23 = 'Package_TO_SOT_SMD:SOT-23'
TP = 'TestPoint:TestPoint_Pad_D1.5mm'
TPL = 'TestPoint:TestPoint_Loop_D2.54mm_Drill1.5mm_Beaded'   # wire loop: a scope probe hooks on

def P(sym, val, fp, pins, dnp=False, mpn='', src='-', lcsc='', note=''):
    return dict(sym=sym, val=val, fp=fp, pins=pins, dnp=dnp, mpn=mpn, src=src, lcsc=lcsc, note=note)

# DevEBox STM32G431C core board, pin 1 = square pad at the USB end of each row
CORE_L_NAMES = ['5V', '3V3', 'GND', 'PB12', 'PB13', 'PB14', 'PB15', 'PA8', 'PA9', 'PA10',
                'PA11', 'PA12', 'PA15', 'PB3', 'PB4', 'PB5', 'PB6', 'PB7', 'PB8', 'PB9']
CORE_R_NAMES = ['3V3', 'VDDA', 'VR+', 'GND', 'PB11', 'PB10', 'PB2', 'PB1', 'PB0', 'PA7',
                'PA6', 'PA5', 'PA4', 'PA3', 'PA2', 'PA1', 'PA0', 'PC15', 'PC14', 'PC13']
CORE_L_NETS = {str(i + 1): 'NC' for i in range(20)}
CORE_L_NETS.update({'2': 'P3V3_J', '3': 'GND', '8': 'MOD', '9': 'PA9_TX', '10': 'PA10_RX'})
CORE_R_NETS = {str(i + 1): 'NC' for i in range(20)}
CORE_R_NETS.update({'4': 'GND', '16': 'DET_IN',          # its 3V3 pin (1) is not used: 3V3 is taken from the left row
                    '10': 'SPI_MOSI', '11': 'SPI_MISO', '12': 'SPI_SCK', '13': 'SPI_CS'})   # PA7 / PA6 / PA5 / PA4: SPI1 to the log flash U4

PARTS = {
 # ---- RF input: edge SMA for an external 50 ohm antenna / coax, then a series - shunt - series match ----
 'J4':   P('Connector:Conn_Coaxial', 'SMA_Edge', 'uhf_tag_rev2:SMA_Edge_6.3mm', {'1': 'ANT', '2': 'GND'},
           mpn='SMA edge-mount jack for 1.6 mm PCB', src='as rev1',
           note='same footprint as J4 of rev1 (SparkFun SMA_Edge_6.3mm), copied into the project library'),
 'Lm1':  P('Device:L', '0R', L0805, {'1': 'ANT', '2': 'ANT_M'}, mpn='0R 0805 (or L/C, tune)', src='on hand',
           note='input match, series at the connector'),
 'Cm1':  P('Device:L', '100nH', L0805, {'1': 'ANT_M', '2': 'GND'}, mpn='100nH 0805', src='on hand',
           note='DC return / ESD path for the RF input and the switch (~j575 ohm at 915 MHz); input match shunt position'),
 'Lm2':  P('Device:L', '0R', L0805, {'1': 'ANT_M', '2': 'RFNODE'}, mpn='0R 0805 (or L/C, tune)', src='on hand',
           note='input match, series towards the switch / detector node'),
 # ---- backscatter switch ----
 'C1':   P('Device:C', '8pF', C0805, {'1': 'RFNODE', '2': 'RFC'}, mpn='8pF NP0 0805 (tuned on the bench; was 100pF)', src='on hand',
           note='DC block on the switch common port; with C_rf1 it series-tunes the switch path'),
 'U1':   P('uhf_tag_rev2:AS179-92LF', 'AS179-92LF', 'Package_TO_SOT_SMD:SOT-363_SC-70-6',
           {'1': 'RF_SHORT', '2': 'GND', '3': 'RF_OPEN', '4': 'SW_V1', '5': 'RFC', '6': 'SW_V2'},
           mpn='AS179-92LF', src='on hand', lcsc='C83422', note='pin wiring identical to the rev1 PCB'),
 'C_rf1': P('Device:C', '12pF', C0805, {'1': 'RF_SHORT', '2': 'GND'}, mpn='12pF NP0 0805 (tuned on the bench; was 100pF)', src='on hand',
            note='RF short of the "reflect" state; with C1 (8 pF, 4.8 pF in series) it cancels the switch path inductance - 100 pF gave a third of the depth'),
 'Ropen1': P('Device:R', 'DNP', R0805, {'1': 'RF_OPEN', '2': 'GND'}, dnp=True,
             note='optional load on the idle throw: a capacitor only (or R in series with C) - a plain resistor shorts the port DC bias'),
 'Rv1':  P('Device:R', '0R', R0805, {'1': 'NMOD', '2': 'SW_V1'}, mpn='0R 0805', src='on hand'),
 'Rv2':  P('Device:R', '0R', R0805, {'1': 'MOD_B', '2': 'SW_V2'}, mpn='0R 0805', src='on hand'),
 'U2':   P('74xGxx:74LVC2G04', 'SN74LVC2G04DBV', 'Package_TO_SOT_SMD:SOT-23-6_Handsoldering',
           {'1': 'NMOD', '2': 'GND', '3': 'MOD_L', '4': 'NMOD', '5': 'P3V3', '6': 'MOD_B'},
           mpn='SN74LVC2G04DBVR', src='on hand', note='gate 2: MOD -> /MOD, gate 1: /MOD -> buffered MOD'),
 'R2':   P('Device:R', '100k', R0805, {'1': 'P3V3', '2': 'MOD_L'}, mpn='100k 0805', src='to buy',
           note='MOD pull-up: switch open (receive) when the header is unplugged'),
 'Rmod1': P('Device:R', '1k', R0805, {'1': 'MOD_L', '2': 'MOD'}, mpn='1k 0805', src='on hand',
            note='series resistor towards the core board (0R = none)'),
 'C3':   P('Device:C', '100nF', C0805, {'1': 'P3V3', '2': 'GND'}, mpn='100nF 0805', src='on hand'),
 # ---- detector ----
 'Cd1':  P('Device:C', '12pF', C0805, {'1': 'RFNODE', '2': 'GND'}, mpn='12pF NP0 0805 (tune 8-25pF)', src='on hand',
           note='detector match, shunt: steps 50 ohm down to the ~1.5 ohm of the diode pair (DNP for a zero-bias diode)'),
 'Cc1':  P('Device:C', '8pF', C0805, {'1': 'RFNODE', '2': 'DET_M'}, mpn='8pF NP0 0805 (tuned on the bench; was 22pF)', src='on hand',
           note='detector match, series: DC block and tunes out the stray inductance, about 8 nH on the first board (100 pF for a zero-bias diode)'),
 'Ld1':  P('Device:L', '0R', L0805, {'1': 'DET_M', '2': 'DET'}, mpn='0R 0805 (or 3.3-8.2nH; 33nH for a zero-bias diode)', src='on hand',
           note='detector match, series inductance if the tracks alone are too short'),
 'D1':   P('uhf_tag_rev2:D_Schottky_Pair_AKC', 'BAT54S', SOT23, {'1': 'DET_A', '2': 'DET_RAW', '3': 'DET'},
           mpn='BAT54S (KL4)', src='on hand',
           note='detector, series pair as voltage doubler: 1 anode, 2 cathode, 3 common. Optional upgrade: SMS7630-005LF'),
 'D2':   P('uhf_tag_rev2:D_Schottky_Pair_AKC', 'BAT54S', SOT23, {'1': 'DET_A', '2': 'GND', '3': 'NC'},
           mpn='BAT54S (KL4)', src='on hand',
           note='bias reference: same diode pair as D1, sets the D1 idle current and tracks it over temperature (DNP for a zero-bias diode)'),
 'D4':   P('uhf_tag_rev2:D_Schottky_Pair_AKC', 'BAT54S', SOT23, {'1': 'GND', '2': 'DET_A', '3': 'DET_A'},
           mpn='BAT54S (KL4)', src='on hand',
           note='one diode used, GND -> DET_A: carries the detector current at large signal (DNP for a zero-bias diode)'),
 'Rb1':  P('Device:R', '100k', R0805, {'1': 'P3V3', '2': 'DET_A'}, mpn='100k 0805', src='to buy',
           note='bias: 21 uA into D2, 9 uA in D1 (DNP for a zero-bias diode)'),
 'Cb1':  P('Device:C', '24pF', C0805, {'1': 'DET_A', '2': 'GND'}, mpn='24pF NP0 0805 (tuned on the bench; was 100pF)', src='on hand',
           note='RF ground of the detector anode, part of the match tuning with C2 (fit 0R instead for a zero-bias diode)'),
 'C2':   P('Device:C', '24pF', C0805, {'1': 'DET_RAW', '2': 'GND'}, mpn='24pF NP0 0805 (tuned on the bench; was 100pF)', src='on hand',
           note='RF bypass / video capacitor, part of the match tuning with Cb1 (22 pF for a zero-bias diode)'),
 'R1':   P('Device:R', '4.7k', R0805, {'1': 'DET_RAW', '2': 'GND'}, mpn='4.7k 0805', src='on hand',
           note='video load and bias return (39k for a zero-bias diode)'),
 # ---- video amplifier ----
 'R3':   P('Device:R', '1k', R0805, {'1': 'DET_RAW', '2': 'AMP_P'}, mpn='1k 0805', src='on hand'),
 'U3':   P('Amplifier_Operational:TLV9061xDBV', 'TLV9061IDBV', 'Package_TO_SOT_SMD:SOT-23-5',
           {'1': 'AMP_OUT', '2': 'GND', '3': 'AMP_P', '4': 'AMP_N', '5': 'P3V3'},
           mpn='TLV9061IDBVR', src='to buy', lcsc='C398358',
           note='10 MHz RRIO op amp, pins 1 OUT, 2 V-, 3 IN+, 4 IN-, 5 V+ (the LMV321 on hand has a different pinout)'),
 'R4':   P('Device:R', '100k', R0805, {'1': 'AMP_OUT', '2': 'AMP_N'}, mpn='100k 0805 (was 39k)', src='on hand',
           note='gain = 1 + R4/R5 = 11 (39k = gain 4.9; changed on the bench 2026-11-22)'),
 'R5':   P('Device:R', '10k', R0805, {'1': 'AMP_N', '2': 'GND'}, mpn='10k 0805', src='on hand'),
 'C5':   P('Device:C', '2pF', C0805, {'1': 'AMP_OUT', '2': 'AMP_N'}, mpn='2pF NP0 0805', src='on hand',
           note='compensates the op amp input capacitance against R4 || R5 (less overshoot on DET_IN edges); with R4 100k about 0.6 pF would do, 2 pF slows the edges to about 0.6 us (fine)'),
 'C4':   P('Device:C', '100nF', C0805, {'1': 'P3V3', '2': 'GND'}, mpn='100nF 0805', src='on hand'),
 'Ramp1': P('Device:R', '0R', R0805, {'1': 'AMP_OUT', '2': 'DET_OUT'}, mpn='0R 0805', src='on hand',
            note='fit for the amplified output (default). Bypass the amplifier: remove Ramp1 and R7, wire TP1 to TP2'),
 'Rdet1': P('Device:R', '1k', R0805, {'1': 'DET_OUT', '2': 'DET_IN'}, mpn='1k 0805', src='on hand',
            note='series resistor towards the core board (0R = none)'),
 # ---- AGC: slow shunt load on the detector, keeps DET_IN in range at high power ----
 'R7':   P('Device:R', '100R', R0805, {'1': 'DET_OUT', '2': 'AGC_A'}, mpn='100R 0805', src='on hand',
           note='AGC peak detector feed (DET_OUT = AMP_OUT through Ramp1); 100R keeps the op amp linear on a carrier step. Remove R7 to disable the AGC'),
 'D3':   P('Device:D', '1N4148W', 'Diode_SMD:D_SOD-123', {'1': 'AGC_C', '2': 'AGC_A'}, mpn='1N4148W',
           src='on hand', note='peak detector (pin 1 = cathode)'),
 'C6':   P('Device:C', '1uF', C0805, {'1': 'AGC_C', '2': 'GND'}, mpn='1uF X7R 0805', src='on hand',
           note='AGC hold: attack ~100 us (R7), release ~10 ms (R10)'),
 'R10':  P('Device:R', '10k', R0805, {'1': 'AGC_C', '2': 'GND'}, mpn='10k 0805', src='on hand',
           note='AGC release: discharges C6 in about 10 ms so Q1 lets go of the detector after a strong carrier'),
 'R8':   P('Device:R', '4.7k', R0805, {'1': 'AGC_C', '2': 'AGC_B'}, mpn='4.7k 0805', src='on hand'),
 'Q1':   P('Transistor_BJT:MMBT3904', 'MMBT3904', SOT23, {'1': 'AGC_B', '2': 'GND', '3': 'AGC_L'},
           mpn='MMBT3904', src='on hand', note='AGC shunt on DET_RAW (remove R7 to disable the whole AGC, including its load on DET_OUT)'),
 'Ragc1': P('Device:R', '0R', R0805, {'1': 'AGC_L', '2': 'DET_RAW'}, mpn='0R 0805', src='on hand'),
 # ---- supply / header isolation ----
 'Lv1':  P('Device:L', '100nH', L0805, {'1': 'P3V3', '2': 'P3V3_J'}, mpn='100nH 0805 (or 0R / bead)', src='on hand',
           note='RF choke in the supply wire'),
 'C7':   P('Device:C', '1uF', C0805, {'1': 'P3V3', '2': 'GND'}, mpn='1uF X7R 0805', src='on hand'),
 # ---- sockets for the DevEBox STM32G431C core board (pin order checked against its Altium PcbDoc) ----
 'J1':   P('Connector_Generic:Conn_01x20', 'CORE_L', 'Connector_PinSocket_2.54mm:PinSocket_1x20_P2.54mm_Vertical',
           dict(CORE_L_NETS), mpn='1x20 2.54 mm female socket', src='to buy',
           note='core board left row (its J3): 1 5V, 2 3V3, 3 GND, PB12-PB15, 8 PA8, 9 PA9, 10 PA10, PA11, PA12, PA15, PB3-PB9'),
 'J2':   P('Connector_Generic:Conn_01x20', 'CORE_R', 'Connector_PinSocket_2.54mm:PinSocket_1x20_P2.54mm_Vertical',
           dict(CORE_R_NETS), mpn='1x20 2.54 mm female socket', src='to buy',
           note='core board right row (its J2): 1 3V3, 2 VDDA, 3 VREF+, 4 GND, PB11, PB10, PB2-PB0, PA7-PA2, 16 PA1, PA0, PC15-PC13'),
 'J5':   P('Connector_Generic:Conn_01x03', 'UART', 'Connector_PinHeader_2.54mm:PinHeader_1x03_P2.54mm_Vertical',
           {'1': 'GND', '2': 'PA9_TX', '3': 'PA10_RX'}, mpn='2.54 mm 1x3 header', src='as rev1 (headers)',
           note='console: 1 GND, 2 PA9 (USART1 TX of the MCU), 3 PA10 (USART1 RX)'),
 # ---- log flash under the core board (SPI1) ----
 'U4':   P('Memory_Flash:W25Q32JVSS', 'W25Q64JVSS', 'Package_SO:SOIC-8_5.3x5.3mm_P1.27mm',
           {'1': 'SPI_CS', '2': 'SPI_MISO', '3': 'SPI_WPHOLD', '4': 'GND', '5': 'SPI_MOSI', '6': 'SPI_SCK', '7': 'SPI_WPHOLD', '8': 'P3V3_J'},
           mpn='W25Q64JVSSIQ (8 MB) or W25Q128JVSIQ (16 MB), 208 mil', src='on hand',
           note='SPI NOR flash for logging; SPI1: PA4 CS, PA5 SCK, PA6 MISO, PA7 MOSI; WP and HOLD pulled high (R6); fed from the core 3V3 before Lv1'),
 'R6':   P('Device:R', '10k', R0805, {'1': 'P3V3_J', '2': 'SPI_WPHOLD'}, mpn='10k 0805', src='on hand',
           note='pull-up for the flash WP and HOLD pins (standard SPI mode)'),
 'R9':   P('Device:R', '10k', R0805, {'1': 'P3V3_J', '2': 'SPI_CS'}, mpn='10k 0805', src='on hand',
           note='keeps the flash deselected while the MCU is in reset'),
 'C8':   P('Device:C', '100nF', C0805, {'1': 'P3V3_J', '2': 'GND'}, mpn='100nF 0805', src='on hand', note='flash decoupling'),
 # ---- test points ----
 # TP1 stays a pad: DET_RAW is the high-impedance detector node beside the RF path, a loop on a longer
 # track there would pick up RF and add capacitance. The others are wire loops for scope probes.
 'TP1':  P('Connector:TestPoint', 'DET_RAW', TP, {'1': 'DET_RAW'}),
 'TP2':  P('Connector:TestPoint', 'DET_OUT', TPL, {'1': 'DET_OUT'}, mpn='beaded wire test loop, 1.5 mm hole', src='to buy'),
 'TP3':  P('Connector:TestPoint', 'GND', TPL, {'1': 'GND'}, mpn='beaded wire test loop, 1.5 mm hole', src='to buy'),
 'TP4':  P('Connector:TestPoint', 'AGC', TPL, {'1': 'AGC_C'}, mpn='beaded wire test loop, 1.5 mm hole', src='to buy'),
 'TP5':  P('Connector:TestPoint', 'MOD', TPL, {'1': 'MOD_L'}, mpn='beaded wire test loop, 1.5 mm hole', src='to buy'),
 'TP6':  P('Connector:TestPoint', 'GND', TPL, {'1': 'GND'}, mpn='beaded wire test loop, 1.5 mm hole', src='to buy'),
 'TP7':  P('Connector:TestPoint', 'GND', TPL, {'1': 'GND'}, mpn='beaded wire test loop, 1.5 mm hole', src='to buy'),
 'TP8':  P('Connector:TestPoint', 'DET_IN', TPL, {'1': 'DET_IN'}, mpn='beaded wire test loop, 1.5 mm hole', src='to buy', note='MCU side of Rdet1 (what PA1 sees)'),
 'TP9':  P('Connector:TestPoint', '3V3', TP, {'1': 'P3V3'}, note='front-end 3V3 after Lv1 (pad)'),
 # ---- mounting holes: M3, not plated ----
 'H1':   P('Mechanical:MountingHole', 'M3', 'MountingHole:MountingHole_3.2mm_M3', {}),
 'H2':   P('Mechanical:MountingHole', 'M3', 'MountingHole:MountingHole_3.2mm_M3', {}),
 'H3':   P('Mechanical:MountingHole', 'M3', 'MountingHole:MountingHole_3.2mm_M3', {}),
 'H4':   P('Mechanical:MountingHole', 'M3', 'MountingHole:MountingHole_3.2mm_M3', {}),
}

def no_bom(ref):
    """Not a part to buy: bare test pads and mounting holes (the wire test loops are bought)."""
    if ref.startswith('TP'):
        return PARTS[ref]['fp'] != TPL
    return ref.startswith('H') and ref[1:].isdigit()

def pcb_net(name):
    """Net name as KiCad derives it from the schematic: local labels on the root sheet get a leading /."""
    return name if name == 'GND' else '/' + name

def nets():
    n = {}
    for ref, p in PARTS.items():
        for pin, net in p['pins'].items():
            if net != 'NC':
                n.setdefault(net, []).append((ref, pin))
    return n

if __name__ == '__main__':
    for k, v in sorted(nets().items()):
        print('%-9s %s' % (k, ' '.join('%s.%s' % x for x in v)))

import uuid as _uuid
def sym_uuid(ref, unit=1):
    """Deterministic UUID of a schematic symbol (shared by the schematic and the PCB footprint link)."""
    return str(_uuid.uuid5(_uuid.NAMESPACE_DNS, 'uhf_tag_rev2/%s/%d' % (ref, unit)))
ROOT_UUID = str(_uuid.uuid5(_uuid.NAMESPACE_DNS, 'uhf_tag_rev2/root'))
