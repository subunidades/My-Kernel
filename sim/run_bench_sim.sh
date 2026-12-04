#!/usr/bin/env bash
# Simulate the whole FPGA top (stimulus engine + chip + UART) with Verilator, decode the
# UART stream like a PC would, and check every frame bit-exactly with sim/bench_check.py.
# Usage: bash sim/run_bench_sim.sh        Exit: 0 pass, 1 fail, 2 skipped (no Verilator)
set -uo pipefail
here="$(cd "$(dirname "$0")" && pwd)"; root="$here/.."
SV="$root/systemverilog/MasterChip.topEntity"
command -v verilator >/dev/null 2>&1 || { echo "BENCH SIM: SKIPPED (Verilator not installed)"; exit 2; }
[ -f "$SV/chip.sv" ] || { echo "BENCH SIM: ERROR no $SV (run run.sh first)"; exit 1; }
w="$(mktemp -d)"
verilator --binary --timing -Wno-fatal -Wno-WIDTH -Wno-UNOPTFLAT -Wno-TIMESCALEMOD -Wno-CASEINCOMPLETE -Wno-LATCH \
  --top-module tb_top -Mdir "$w/obj" "$here/tb_top.sv" "$root/fpga/fpga_top.v" "$here/pll_sim.v" \
  "$SV/chip_types.sv" "$SV/chip.sv" -o simx > "$w/b.log" 2>&1 || { echo "BENCH SIM: BUILD ERROR"; grep -i error "$w/b.log" | head -5; exit 1; }
rc=0
for m in 0 1 2 3; do
  "$w/obj/simx" +mode=$m +cont=0 +nbytes=384 +out="$w/m$m.hex" >/dev/null 2>&1
  r="$(python3 "$here/bench_check.py" --hex "$w/m$m.hex")"
  echo "BENCH SIM mode $m: $(echo "$r" | sed -n 1p)"
  echo "$r" | grep -q "RESULT: PASS" || { echo "$r"; rc=1; }
done
"$w/obj/simx" +mode=0 +cont=1 +nbytes=840 +out="$w/c.hex" >/dev/null 2>&1
r="$(python3 "$here/bench_check.py" --hex "$w/c.hex")"
echo "BENCH SIM continuous (3 runs): $(echo "$r" | sed -n 1p)"
echo "$r" | grep -q "RESULT: PASS" || { echo "$r"; rc=1; }
exit $rc
