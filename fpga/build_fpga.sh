#!/usr/bin/env bash
# FPGA build for the chip on the ULX3S board (Lattice ECP5 LFE5U-85F-6BG381C).
# Open-source flow: Yosys -> nextpnr-ecp5 -> ecppack.
# Run after run.sh (needs systemverilog/MasterChip.topEntity/):  bash fpga/build_fpga.sh
# Results: fpga/out/fpga.bit  and logs  fpga/out/{synth,pnr}.log
# Env: SEED=n (nextpnr seed, default 1)   CHIP_MHZ=f (chip clock, default 12.5)
set -euo pipefail
cd "$(dirname "$0")/.."

for t in yosys nextpnr-ecp5 ecppack ecppll; do
  command -v "$t" >/dev/null 2>&1 || {
    echo "Installing Yosys / nextpnr-ecp5 / Trellis (needs apt) ..."
    (sudo -n apt-get install -y yosys nextpnr-ecp5 fpga-trellis || apt-get install -y yosys nextpnr-ecp5 fpga-trellis) >/dev/null
    break; }
done

SV=systemverilog/MasterChip.topEntity
[ -d "$SV" ] || { echo "ERROR: $SV not found. Run: bash run.sh"; exit 1; }
OUT=fpga/out; mkdir -p "$OUT"
CHIP_MHZ="${CHIP_MHZ:-12.5}"; SEED="${SEED:-1}"

# 25 MHz board clock -> CHIP_MHZ.  v2 closes timing at ~16 MHz (see README); 12.5 MHz
# leaves margin.  The chip, stimulus engine and UART all run on this one clock.
ecppll -i 25 -o "$CHIP_MHZ" -n pll -f "$OUT/pll.v" >/dev/null
CLK_HZ=$(python3 -c "print(int(round($CHIP_MHZ*1e6)))")

echo "== synthesis (Yosys) =="
yosys -p "read_verilog -sv $SV/chip_types.sv $SV/chip.sv; read_verilog $OUT/pll.v; read_verilog -sv fpga/fpga_top.v; chparam -set CLK_HZ $CLK_HZ fpga_top; synth_ecp5 -top fpga_top -json $OUT/fpga.json" > "$OUT/synth.log" 2>&1 \
  || { echo "SYNTHESIS FAILED (see $OUT/synth.log)"; tail -5 "$OUT/synth.log"; exit 1; }
grep -E "^ +(CCU2C|L6MUX21|LUT4|MULT18X18D|PFUMX|TRELLIS_FF|EHXPLLL) " "$OUT/synth.log" | tail -7

echo "== place and route (nextpnr-ecp5, LFE5U-85F, CABGA381, speed 6, seed $SEED) =="
if nextpnr-ecp5 --85k --package CABGA381 --speed 6 --json "$OUT/fpga.json" --lpf fpga/ulx3s.lpf \
     --textcfg "$OUT/fpga.cfg" --seed "$SEED" > "$OUT/pnr.log" 2>&1; then PNR=PASS; else PNR=FAIL; fi
grep -E "TRELLIS_COMB:|TRELLIS_FF:|MULT18X18D:|EHXPLLL:|TRELLIS_IO:" "$OUT/pnr.log" | sort -u | sed 's/^Info: *//'
grep -E "Max frequency" "$OUT/pnr.log" | tail -2 | sed 's/^Info: *//; s/^ERROR: *//'
[ "$PNR" = PASS ] || { echo "PLACE AND ROUTE: timing FAILED (see $OUT/pnr.log)"; exit 1; }

echo "== bitstream (ecppack) =="
ecppack --compress "$OUT/fpga.cfg" "$OUT/fpga.bit"
ls -l "$OUT/fpga.bit" | awk '{print "fpga.bit:", $5, "bytes"}'
echo "FPGA BUILD OK.  Program:  openFPGALoader -b ulx3s $OUT/fpga.bit   (or fujprog)"
echo "Then:  python3 sim/bench_check.py /dev/ttyUSB0   (set sw[2]=1 for continuous runs)"
