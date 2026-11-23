#!/usr/bin/env bash
# Rebuilds everything in uhf_pcb_antenna/ from gen/params.py. Run from Git Bash:  bash gen/build.sh
# The NEC step needs PyNEC on PYTHONPATH (see calc/nec_dipole.py); it is skipped if PyNEC is missing
# and calc/nec_results.json is then used as it is (antenna_calc.py refuses a stale one).
set -e
KICAD="${KICAD:-$LOCALAPPDATA/Programs/KiCad/10.0/bin}"     # KiCad 10's bin directory (python.exe, kicad-cli)
D="$(cd "$(dirname "$0")/.." && (pwd -W 2>/dev/null || pwd))"
N=uhf_pcb_antenna
PY="${PYTHON:-python}"

if "$PY" -c "import PyNEC" 2>/dev/null; then
  "$PY" "$D/calc/nec_dipole.py" > "$D/calc/nec_dipole_output.txt"
else
  echo "PyNEC not found: keeping calc/nec_results.json"
fi
"$PY" "$D/calc/antenna_calc.py" > "$D/calc/antenna_calc_output.txt"
"$PY" "$D/gen/gen_libs.py"
"$PY" "$D/gen/gen_sch.py"
"$KICAD/python.exe" "$D/gen/gen_pcb.py"
"$PY" "$D/gen/gen_bom.py" > /dev/null

"$KICAD/kicad-cli.exe" sch erc --severity-all -o "$D/erc.rpt" "$D/$N.kicad_sch"
"$KICAD/kicad-cli.exe" pcb drc --severity-all --schematic-parity --refill-zones -o "$D/drc.rpt" "$D/$N.kicad_pcb"
"$KICAD/kicad-cli.exe" sch export pdf -o "$D/${N}_schematic.pdf" "$D/$N.kicad_sch"
"$KICAD/kicad-cli.exe" pcb export pdf -o "$D/${N}_pcb.pdf" --mode-single --include-border-title \
    -l "F.Cu,B.Cu,F.SilkS,B.SilkS,F.Mask,Edge.Cuts" "$D/$N.kicad_pcb"
"$KICAD/kicad-cli.exe" pcb export svg -o "$D/${N}_pcb_top.svg" --mode-single --page-size-mode 2 --exclude-drawing-sheet \
    -l "F.Cu,F.Mask,F.SilkS,Edge.Cuts" "$D/$N.kicad_pcb"
"$KICAD/kicad-cli.exe" pcb export svg -o "$D/${N}_pcb_bottom.svg" --mode-single --page-size-mode 2 --exclude-drawing-sheet --mirror \
    -l "B.Cu,B.Mask,B.SilkS,Edge.Cuts" "$D/$N.kicad_pcb"
"$KICAD/kicad-cli.exe" pcb render --side top --width 1600 --height 1100 -o "$D/${N}_render_top.png" "$D/$N.kicad_pcb"
"$KICAD/kicad-cli.exe" pcb render --side bottom --width 1600 --height 1100 -o "$D/${N}_render_bottom.png" "$D/$N.kicad_pcb"
grep -H "ERC messages" "$D/erc.rpt"
grep -H "Found" "$D/drc.rpt"
