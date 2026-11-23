#!/usr/bin/env python3
"""Writes the project-local symbol library and the library tables of uhf_tag_rev2:
  uhf_tag_rev2.kicad_sym   - AS179-92LF, D_Schottky_Pair_AKC
  fp-lib-table, sym-lib-table
uhf_tag_rev2.pretty/SMA_Edge_6.3mm.kicad_mod is not generated: it is the footprint of J4 on the rev1
board (PCM_SparkFun-Connector:SMA_Edge_6.3mm, not in the KiCad standard libraries), saved once from
that board file with pcbnew.
Run with any Python 3:  python gen_libs.py
"""
import os, uuid
HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.dirname(HERE)

FONT = '(effects (font (size 1.27 1.27)))'

def sym_box(name, ref, w, h, pins, descr, fp='', hide_pin_names=False):
    """pins: list of (number, name, side 'L'/'R', y). Body is a rectangle w x h centred on 0,0."""
    s = '\t(symbol "%s"\n' % name
    s += '\t\t(exclude_from_sim no)\n\t\t(in_bom yes)\n\t\t(on_board yes)\n\t\t(in_pos_files yes)\n\t\t(duplicate_pin_numbers_are_jumpers no)\n'
    for pname, val, y, hide in (('Reference', ref, h / 2 + 1.27, False), ('Value', name, -h / 2 - 1.27, False),
                                ('Footprint', fp, 0, True), ('Datasheet', '', 0, True), ('Description', descr, 0, True)):
        s += '\t\t(property "%s" "%s" (at 0 %g 0) (show_name no) (do_not_autoplace no)%s %s)\n' % (
            pname, val, y, ' (hide yes)' if hide else '', FONT)
    s += '\t\t(symbol "%s_0_1" (rectangle (start %g %g) (end %g %g) (stroke (width 0.254) (type default)) (fill (type background))))\n' % (
        name, -w / 2, h / 2, w / 2, -h / 2)
    s += '\t\t(symbol "%s_1_1"\n' % name
    for num, pname, side, y in pins:
        x = -w / 2 - 2.54 if side == 'L' else w / 2 + 2.54
        ang = 0 if side == 'L' else 180
        s += '\t\t\t(pin passive line (at %g %g %d) (length 2.54) (name "%s" %s) (number "%s" %s))\n' % (
            x, y, ang, pname, FONT, num, FONT)
    s += '\t\t)\n\t\t(embedded_fonts no)\n\t)\n'
    return s

def symlib():
    s = '(kicad_symbol_lib\n\t(version 20251024)\n\t(generator "uhf_tag_rev2_gen")\n\t(generator_version "10.0")\n'
    s += sym_box('AS179-92LF', 'U', 15.24, 20.32,
                 [('5', 'J1(RFC)', 'L', 7.62), ('6', 'V2', 'L', 0), ('4', 'V1', 'L', -7.62),
                  ('3', 'J2', 'R', 7.62), ('1', 'J3', 'R', 0), ('2', 'GND', 'R', -7.62)],
                 'GaAs SPDT switch 20 MHz - 3 GHz, SC-70-6. V1 high: J1-J3, V2 high: J1-J2 (data sheet rev J per the project README)',
                 'Package_TO_SOT_SMD:SOT-363_SC-70-6')
    s += sym_box('D_Schottky_Pair_AKC', 'D', 12.7, 10.16,
                 [('3', 'COM', 'L', 0), ('2', 'K', 'R', 2.54), ('1', 'A', 'R', -2.54)],
                 'Schottky series pair, SOT-23 (BAT54S, HSMS-2852, SMS7630-005LF): 1 = anode, 2 = cathode, 3 = common',
                 'Package_TO_SOT_SMD:SOT-23')
    s += ')\n'
    return s

if __name__ == '__main__':
    os.makedirs(os.path.join(OUT, 'uhf_tag_rev2.pretty'), exist_ok=True)
    open(os.path.join(OUT, 'uhf_tag_rev2.kicad_sym'), 'w', encoding='utf8', newline='\n').write(symlib())
    open(os.path.join(OUT, 'fp-lib-table'), 'w', encoding='utf8', newline='\n').write(
        '(fp_lib_table\n\t(version 7)\n\t(lib (name "uhf_tag_rev2")(type "KiCad")(uri "${KIPRJMOD}/uhf_tag_rev2.pretty")(options "")(descr "uhf_tag_rev2 project footprints"))\n)\n')
    open(os.path.join(OUT, 'sym-lib-table'), 'w', encoding='utf8', newline='\n').write(
        '(sym_lib_table\n\t(version 7)\n\t(lib (name "uhf_tag_rev2")(type "KiCad")(uri "${KIPRJMOD}/uhf_tag_rev2.kicad_sym")(options "")(descr "uhf_tag_rev2 project symbols"))\n)\n')
    print('libraries written to', OUT)
