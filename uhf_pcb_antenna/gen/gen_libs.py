#!/usr/bin/env python3
"""Writes the project-local symbol library and the library tables of uhf_pcb_antenna, and puts the
schematic's root UUID into the project file:
  uhf_pcb_antenna.kicad_sym   - Printed_Dipole_Balun (the copper antenna as a 2-pin block, passive pins)
  fp-lib-table, sym-lib-table
uhf_pcb_antenna.pretty/SMA_Edge_6.3mm.kicad_mod is not generated: it is a copy of
uhf_tag_rev2/uhf_tag_rev2.pretty/SMA_Edge_6.3mm.kicad_mod (SparkFun SMA_Edge_6.3mm, as on rev1 / rev2).
uhf_pcb_antenna.kicad_pro started as a copy of uhf_tag_rev2.kicad_pro (same design rules and severities).
Run with any Python 3:  python gen/gen_libs.py
"""
import os, sys, json
sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import params
OUT = os.path.dirname(HERE)
NAME = 'uhf_pcb_antenna'
FONT = '(effects (font (size 1.27 1.27)))'

def sym_box(name, ref, w, h, pins, descr):
    s = '\t(symbol "%s"\n' % name
    s += '\t\t(exclude_from_sim no)\n\t\t(in_bom no)\n\t\t(on_board no)\n\t\t(in_pos_files no)\n\t\t(duplicate_pin_numbers_are_jumpers no)\n'
    for pname, val, y, hide in (('Reference', ref, h / 2 + 1.27, False), ('Value', name, -h / 2 - 1.27, False),
                                ('Footprint', '', 0, True), ('Datasheet', '', 0, True), ('Description', descr, 0, True)):
        s += '\t\t(property "%s" "%s" (at 0 %g 0) (show_name no) (do_not_autoplace no)%s %s)\n' % (
            pname, val, y, ' (hide yes)' if hide else '', FONT)
    s += '\t\t(symbol "%s_0_1" (rectangle (start %g %g) (end %g %g) (stroke (width 0.254) (type default)) (fill (type background))))\n' % (
        name, -w / 2, h / 2, w / 2, -h / 2)
    s += '\t\t(symbol "%s_1_1"\n' % name
    for num, pname, side, y in pins:
        x = -w / 2 - 2.54 if side == 'L' else w / 2 + 2.54
        s += '\t\t\t(pin passive line (at %g %g %d) (length 2.54) (name "%s" %s) (number "%s" %s))\n' % (
            x, y, 0 if side == 'L' else 180, pname, FONT, num, FONT)
    s += '\t\t)\n\t\t(embedded_fonts no)\n\t)\n'
    return s

if __name__ == '__main__':
    w = lambda name, text: open(os.path.join(OUT, name), 'w', encoding='utf8', newline='\n').write(text)
    w(NAME + '.kicad_sym', '(kicad_symbol_lib\n\t(version 20251024)\n\t(generator "uhf_pcb_antenna_gen")\n\t(generator_version "10.0")\n' +
      sym_box('Printed_Dipole_Balun', 'AE', 25.4, 10.16, [('1', 'FEED', 'L', 2.54), ('2', 'GND', 'L', -2.54)],
              'Copper of the PCB: bent half-wave dipole with a quarter-wave slot balun and an open stub. Not a part, no footprint') + ')\n')
    w('fp-lib-table', '(fp_lib_table\n\t(version 7)\n\t(lib (name "%s")(type "KiCad")(uri "${KIPRJMOD}/%s.pretty")(options "")(descr "%s project footprints"))\n)\n' % (NAME, NAME, NAME))
    w('sym-lib-table', '(sym_lib_table\n\t(version 7)\n\t(lib (name "%s")(type "KiCad")(uri "${KIPRJMOD}/%s.kicad_sym")(options "")(descr "%s project symbols"))\n)\n' % (NAME, NAME, NAME))
    pro = os.path.join(OUT, NAME + '.kicad_pro')
    j = json.load(open(pro, encoding='utf8'))
    j['sheets'] = [[params.ROOT_UUID, NAME]]
    sch = j.setdefault('schematic', {})
    if 'top_level_sheets' in sch:
        sch['top_level_sheets'] = [dict(filename=NAME + '.kicad_sch', name=NAME, uuid=params.ROOT_UUID)]
    if 'used_designators' in sch:
        sch['used_designators'] = ''
    json.dump(j, open(pro, 'w', encoding='utf8', newline='\n'), indent=2)
    print('libraries and project file written to', OUT)
