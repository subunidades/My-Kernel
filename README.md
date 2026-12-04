# my-kernel: SE(3) pose chip

Three Clash (Haskell) designs for a dual-quaternion pose in Q1.15 fixed point,
and one command that builds them, produces SystemVerilog and Makerchip test
files, and simulates and checks all three.

| File | What it is | Top module | Ports |
| :--- | :--- | :--- | :--- |
| `Consensus.hs` | Projection only: removes the part of `d` parallel to `r` | `kernel` | `clk rst en pose_in[127:0] pose_out[127:0]` |
| `PoseEngine.hs` | Update only: multiplies a twist step into the pose (Q1.15, saturating). No renormalization, no projection | `pose_engine` | `clk rst en twist_in[95:0] pose_out[127:0]` |
| `MasterChip.hs` | **The combined chip (v2, pipelined)**: update, renormalize, project, register | `chip` | `clk rst en twist_in[95:0] pose_out[135:0] d_sat` |

## 1. Run it (GitHub Codespace)

Unzip the whole repo (the `bin/` and `sim/` folders are needed), then from
inside the `my-kernel/` folder:

```bash
bash run.sh
```

First run takes about 20-40 minutes (installs GHC 9.6.6, builds Clash 1.8.5).
It then:

1. synthesizes `Consensus.hs` to `systemverilog/Consensus.topEntity/` (required),
2. compiles `PoseEngine.hs` and `MasterChip.hs` and reports whether each compiled
   (these two never stop the script),
3. writes one Makerchip bundle per design: `makerchip_bundle.sv` (Consensus),
   `makerchip_pose_bundle.sv` and `makerchip_chip_bundle.sv`,
4. runs the local verification below and prints `ALL CHECKS PASSED.` or
   `SOME CHECKS FAILED` (exit code 1).

To re-run only the bundling and verification on the SystemVerilog that is
already generated: `SKIP_BUILD=1 bash run.sh`.

## 2. Verification

`run.sh` runs these checks (Verilator is installed with `apt` if missing):

| Check | What it does |
| :--- | :--- |
| `sim/test_quat.py` | Quaternion product in Q1.15 against exact floating-point maths: worst error, `i*j = +k`, `j*i = -k`, and `0.5 * 0.5 = 0.25`. Catches the two original `PoseEngine` bugs |
| Consensus simulation | Off-manifold pose in, projected pose out (`sim/wrapper.sv`) |
| PoseEngine simulation | 4500-cycle stress test against a bit-exact reference (`sim/wrapper_pose.sv`), plus a cross-check of the dump against the independent Python model |
| Chip simulation | 4500-cycle stress test against a bit-exact reference plus invariants (`sim/wrapper_chip.sv`), plus a three-way cross-check: SystemVerilog reference, Python model (`sim/model2.py`) and the generated chip must agree every cycle |
| Chip, file-driven | `sim/check_chip.py`: 20000 cycles of random stimulus with 80% clock-enable and random asynchronous resets, replayed through `model2.py`; must be bit-exact |
| FPGA top + UART | `sim/run_bench_sim.sh`: simulates `fpga/fpga_top.v` (stimulus engine, chip, UART), decodes the serial line like a PC at 115200 baud, and checks every frame bit-exactly with `sim/bench_check.py` in all four twist modes and over 3 consecutive runs |

You can also paste any bundle into https://www.makerchip.com/ide. The LOG
tab ends with `Simulation PASSED!!!` on success. Makerchip's DIAGRAM tab only
draws TL-Verilog, so it shows no schematic for this design; the diagrams in
this README are drawn from the code.

## 3. The combined chip (`MasterChip.hs`, v2)

v1 did one pose update in one combinational path: quaternion product, four
serial Newton steps, projection, about 11 multipliers in series (242 ns, Fmax
3.6 to 4.25 MHz). v2 keeps one update per clock but takes the serial chain
out of the recurrence. The previous version is kept in `legacy/`.

**Feed-forward pipeline** (depends only on the twist, so it can be pipelined
freely; 8 register stages, one twist per enabled clock):

1. `expMap` (shifts only), then 3 Newton steps on the small *delta* rotation
   (each step is two registered stages: `c = (1 - |rd|^2)/2`, then `rd += rd c`).
2. `nd = |rd|^2` and `kappa = rd . dd` (the part of the delta translation along
   the delta rotation), pre-divided by `nd`.

**Recurrence** (the only logic that must settle in one clock: 2 multiplier levels):

```
r_new = r (x) rd            d_new = r (x) dd + d (x) rd
c     = (2 - |r|^2 - nd)/2  (measured on the REGISTERED r, in parallel with r_new)
rho   = r . d + kappa       (likewise)
r'    = r_new + r_new c     (normalization)
d'    = d_new - rho r_new   (projection)
```

`|r_new|^2 = |r|^2 nd` and `r_new . d_new = |r|^2 kappa + (r . d) nd` hold
exactly for quaternion products, so the correction for this step is known one
level early. Whatever the rounding gets wrong is measured again from the
registered state on the next clock and removed then (error feedback), so
error does not accumulate. The measured result (below) is the same accuracy
class as v1.

```mermaid
flowchart LR
  TW["twist_in 96 bit"] --> EXP["expMap"] --> N1["Newton<br/>2 stages"] --> N2["Newton<br/>2 stages"] --> N3["Newton<br/>2 stages"] --> G["nd, kappa<br/>2 stages"]
  G -->|"rd, dd, nd, kappa"| LOOP
  subgraph LOOP["Recurrence: 2 multiplier levels, 1 clock"]
    direction TB
    L1["level 1: r(x)rd, r(x)dd + d(x)rd,<br/>|r|^2 to c, r.d to rho"] --> L2["level 2: r_new c, rho r_new"]
  end
  REG["REGISTER pose<br/>r 4x16, d 4x18"] --> LOOP --> REG
  REG --> POUT["pose_out 136 bit, d_sat"]
```

Changes in v2 relative to v1:

- Multipliers round to nearest (`(a*b + 2^14) >> 15`) instead of truncating. The
  error-feedback loop corrects one clock late, so the truncation bias (half an
  LSB per product) would otherwise show up directly as a norm error.
- **Translation `d` is 18 bits, Q3.15: range +-4.0 instead of +-1.0** with the same
  resolution (2^-15). It still saturates, but the rail is four times further
  away, and the new `d_sat` output is high while any component is on it.
- The projection coefficient is divided by `|r_new|^2` to first order: the
  `nd` part through `kappa / nd` in the pipeline, the `|r|^2` part through the
  feedback. This is what keeps `r . d` small when the rotation is not exactly
  unit length.
- Pipeline latency: a twist sampled on enabled edge `j` is in `pose_out` after
  edge `j+8`. All registers share the enable `en`; reset is asynchronous.

Bit layout, MSB first:

| Bus | Fields |
| :--- | :--- |
| `twist_in[95:0]` | wx, wy, wz, vx, vy, vz (16 bits each, Q1.15) |
| `pose_out[135:0]` | rW, rX, rY, rZ (16 bits each, Q1.15), dW, dX, dY, dZ (18 bits each, Q3.15) |
| `d_sat` | 1 while any `d` component is at +-131071 |

Reset pose: `r = (32767, 0, 0, 0)` (identity), `d = 0`.

### Accuracy (bit-accurate, same stimulus family as the stress test)

| Measure | v1 (4 serial Newton steps) | v2 |
| :--- | :--- | :--- |
| Worst `abs(r^2 - 1)` | 0.00014 | 0.00014 (stress test); 0.00018 (20000-cycle file-driven run) |
| Worst `abs(r . d)` with `d` well inside its range | 3 LSB | 5.2 LSB (stress test); 19.6 LSB only in the phase where all six twist channels sit at full scale |
| Cycles with `d` on the rail in the 4480-cycle stress test | 1194 (rail +-1.0) | 87 (rail +-4.0) |

Pre-normalization depth: with 2 Newton steps on the delta the norm error is 0.006,
with 3 it is 0.0002 (more steps add nothing), so 3 are used.

### Limits

- `d` still saturates, now at +-4.0. While `d_sat` is high, `r . d` is not
  maintained. If the application needs more range, the next step is to
  re-center the pose, not to add bits.
- `r . d` is somewhat looser than v1 at full-scale twists on all channels (19.6 LSB, 6e-4).
- `expMap` is first order (0.09% rotation error for `wx = 1000`), unchanged.
- The identity rotation is stored as 32767, just under 1.0.
- Each update is still one clock, but results appear 8 enabled clocks after the twist.
- `Consensus.hs` is unchanged: its projection still assumes a unit `r`
  (non-unit `r` of length 0.8 leaves mean `abs(r . d)` 0.069). Only the chip
  has the scaled, error-feedback projection.

### Test (`sim/wrapper_chip.sv`, written by `run.sh`)

A stress test with an independently written, bit-exact reference model (including the
8-stage twist pipeline) built into the wrapper. The reference runs beside the chip
and every output is compared on every cycle for 4500 cycles. Also, whenever `abs(d)`
is below 2.0, the chip output must have `abs(|r|^2 - 1) <= 0.2%` and
`abs(r . d) <= 16` LSB, and `d_sat` must equal the rail condition. Schedule:

| Cycles | Stimulus |
| :--- | :--- |
| 40-259, 260-479, 480-699 | Rotation about x, then y, then z (a full turn each) |
| 700-999 | Translation along x, y, z |
| 1000-1199 | Rotation and translation together |
| 1200-1439 | All 8 sign combinations of the maximum angular twist |
| 1440-2399, 2403-2699, 2730-3399 | Random twists, full range on all six channels |
| 2400-2402 | Reset in the middle of a run |
| 2700-2729 | Enable low with random twists (state must hold) |
| 3400-3899 | Random full-range rotation, small translation |
| 3900-4499 | Random small twists |

`passed` goes high at cycle 4500 if nothing failed. Four flags record the cause of a
failure (`fail_cmp`, `fail_norm`, `fail_dot`, `fail_sat`).

## 4. Consensus kernel (`Consensus.hs`)

One register on the projected input pose; output is the input projected,
one cycle later. No feedback loop and no saturation.

```mermaid
flowchart TD
  PIN["pose_in 128 bit"] --> R["r: w1 x1 y1 z1"]
  PIN --> D["d: w2 x2 y2 z2"]
  R --> MUL1["MUL ×4<br/>r × d"]
  D --> MUL1
  MUL1 --> ADD["ADD ×3"]
  ADD --> SL1["SLICE 30:15<br/>= dot"]
  SL1 --> MUL2["MUL ×4<br/>dot × r"]
  R --> MUL2
  MUL2 --> SL2["SLICE 30:15 ×4"]
  SL2 --> SUB["SUB ×4<br/>d - dot·r"]
  D --> SUB
  SUB --> REG["REGISTER 128 FF<br/>clk, rst, en"]
  R --> REG
  REG --> POUT["pose_out 128 bit"]
```

Makerchip test (`sim/wrapper.sv`): input `r = identity`, `d = (0.5, 0.5, 0, 0)`.
Expected output after the first cycle: `r.w = 32767`, `d.w = 2`, `d.x = 16384`,
`r . d = 1`.

## 5. What has been verified

| Item | Status |
| :--- | :--- |
| `Consensus.hs` compiles with Clash 1.8.5 and passes the Makerchip test | Done |
| `Consensus.hs` on 3000 random poses, unit `r`: `abs(r . d)` falls from mean 0.23 to under 1 LSB | Done (Verilator) |
| `Consensus.hs` with non-unit `r` (length 0.8) | Projection does not fully work: mean `abs(r . d)` 0.069 |
| Original `PoseEngine.hs` compiles with Clash | Done (it compiled, but its arithmetic was wrong: no Q1.15 rescaling, wrong signs in the z term) |
| Fixed `PoseEngine.hs` (Q1.15 rescaling, correct z term, explicit port names) quaternion maths against exact floating-point maths | Done: worst error 2.9 LSB over 20000 random unit pairs; the test fails on both original bugs |
| `sim/wrapper_pose.sv` and the Python model, on a stand-in `pose_engine` module | Done: 0 mismatches over 4446 update steps; the wrapper fails on a wrong z term, missing rescaling, a registered (Moore) output and an ignored enable |
| Fixed `PoseEngine.hs` compiles with Clash 1.8.5, and its generated hardware passes `sim/wrapper_pose.sv` (4500 cycles) | Done: 0 mismatches against the reference model, and 0 against the Python model over 4446 update steps |
| v1 chip (four serial Newton steps): compiled, 4500-cycle stress test, ECP5 flow | Done earlier; reproduced in this environment (Clash 1.8.1): 0 mismatches, `abs(r^2-1)` 0.00014, 3 LSB; Fmax 4.25 MHz, 84 multipliers, 6644 logic cells |
| v2 chip (`MasterChip.hs`, current): compiles with Clash 1.8.1 (not yet re-run with Clash 1.8.5) | Done |
| v2 chip, Python model vs generated chip, 20000 cycles with enable gating and random resets | Done: 0 mismatches |
| v2 chip, 4500-cycle stress test (SV reference, Python model, chip) in Verilator | Done: passes; 0 mismatches over 4463 update steps; worst `abs(r^2-1)` 0.00014; worst `abs(r . d)` 5.2 LSB |
| v2 FPGA top + UART stream, all 4 twist modes and 3 runs, decoded and checked bit-exactly | Done in simulation (every frame matches the model) |
| v2 chip through the ECP5 flow | Done: bitstream built; Fmax 16.5 to 17.1 MHz over 3 seeds (see section 7) |
| Pin sites in `fpga/ulx3s.lpf` vs the official ULX3S v2.x/v3.0.x constraint file | Done: all 5 original pins and all new ones match. **Not** checked against the schematic PDF or your board revision |
| The stress test inside the Makerchip website | **Not yet checked** (the bundle passes in Verilator) |
| Bitstream on a physical board | **Not yet checked** |

FPGA results are in section 7. Nothing has been run on a board.

## 6. Layout

```
my-kernel/
├── run.sh               the whole process
├── README.md            this file
├── Consensus.hs         projection kernel
├── PoseEngine.hs        update engine (fixed)
├── MasterChip.hs        the combined chip (v2)
├── legacy/              v1 chip, wrapper, top and pins (kept for reference, .txt)
├── my-kernel.cabal      build setup for Clash
├── cabal.project        writes the GHC environment file Clash needs
├── bin/
│   └── Clash.hs         launcher so `cabal run clash` works
├── fpga/
│   ├── build_fpga.sh    Yosys + nextpnr-ecp5 + ecppack flow for the ULX3S
│   ├── fpga_top.v       bench top: PLL, stimulus engine, UART frame streamer, LED byte lane
│   └── ulx3s.lpf        pin constraints, checked against the official ULX3S file
└── sim/
    ├── wrapper.sv       Makerchip test for Consensus (module kernel)
    ├── wrapper_pose.sv  Makerchip test for PoseEngine (module pose_engine)
    ├── wrapper_chip.sv  Makerchip test for the chip (module chip)
    ├── tb.sv            Verilator driver (clock, reset, cycle counter)
    ├── run_sim.sh       simulate one bundle and report PASS / FAIL
    ├── model.py         bit-accurate Python model of PoseEngine
    ├── model2.py        bit-accurate Python model of the v2 chip
    ├── check_dump.py    compares a simulation dump with the Python models
    ├── check_chip.py    file-driven bit-exact check of the chip (enable gating, resets)
    ├── tb_file.sv       its Verilator testbench
    ├── tb_top.sv        full-top testbench (decodes the UART)
    ├── pll_sim.v        simulation stand-in for the PLL
    ├── run_bench_sim.sh simulate fpga_top and check every UART frame
    ├── bench_check.py   checks UART frames (from the board or a capture) against model2.py
    └── test_quat.py     quaternion product against exact floating-point maths
```

The files in the repo are the single source: `run.sh` no longer writes copies
of them.

Generated by `run.sh`: `systemverilog/`, `makerchip_bundle.sv`,
`makerchip_pose_bundle.sv`, `makerchip_chip_bundle.sv`, `dist-newstyle/`.
Generated by `fpga/build_fpga.sh`: `fpga/out/`.

## 7. FPGA build (ULX3S, Lattice ECP5 LFE5U-85F-6BG381C)

```bash
bash run.sh              # produces systemverilog/ and checks the simulation
bash fpga/build_fpga.sh  # Yosys, nextpnr-ecp5, ecppack   (SEED=n, CHIP_MHZ=f optional)
```

Open-source flow (Yosys 0.33, nextpnr-ecp5 0.6, Project Trellis), about 2.5 minutes.

Results for the v2 chip with the bench top (seed 1; 12.5 MHz target):

| Item | v1 | v2 |
| :--- | :--- | :--- |
| Fmax | 3.63 to 4.25 MHz (several seeds) | **16.5 to 17.1 MHz** (seeds 1 to 3); 16.25 MHz with a 40 MHz target on the chip alone |
| Critical path | 242 ns, about 11 multipliers in series | 61.5 ns, ends at the pose register: the 2-multiplier recurrence |
| Clock used on the board | 2.857 MHz (PLL 10 MHz, divided by 3.5) | **12.5 MHz** from the PLL, no divider (about 25% margin) |
| Updates per second | about 2.9 million | **12.5 million** at 12.5 MHz (up to about 16 million at Fmax) |
| MULT18X18D | 84 of 156 | 93 of 156 |
| Logic cells (TRELLIS_COMB) | 6644 | 10470 of 83640 (12%), including the UART and stimulus engine |
| Flip-flops | 225 | 1628 (the pipeline registers plus the bench logic) |

The recurrence is now the limit. Going faster means splitting it over two
clocks (about 2 updates per 2 clocks at roughly twice the clock rate, so no
gain in updates per second) or using the DSP block's internal registers.

### Bench top (`fpga/fpga_top.v`)

The old 1-bit output fold is gone. The board now runs a self-test and shows
the pose on two lanes:

- **UART** (FTDI USB serial, 115200 8N1; the divisor 109 at 12.5 MHz gives
  114,679 baud, 0.46% off). One run is 16 checkpoints of 256 updates: reset the
  chip, run 256 updates, pause it, send one 24-byte frame, repeat. Frame:
  `A5 5A | HDR | RUN | K_hi K_lo | pose (17 bytes) | CHK`; `HDR = {d_sat, 5'b0, mode}`,
  `K` = updates since reset, `CHK` = XOR of the 21 bytes from `HDR` on.
- **LEDs**: one byte of the latest pose (17 bytes, MSB first). UP / DOWN select the
  byte; while RIGHT is held the LEDs show the byte index.
- **Stimulus** (`sw[1:0]`, latched at the start of a run): 0 full-range random on all
  six axes (the stress test), 1 full-range rotation with small translation,
  2 constant gentle twist, 3 zero twist (pose must stay at the identity).
  `sw[2]`: 1 = run forever, 0 = one run then wait. FIRE1 restarts.

### Running it on the board

```bash
bash fpga/build_fpga.sh
openFPGALoader -b ulx3s fpga/out/fpga.bit        # or: fujprog fpga/out/fpga.bit
pip install pyserial
python3 sim/bench_check.py /dev/ttyUSB0 --max-frames 160   # set sw[2]=1 first
```

`bench_check.py` replays the same generator through `model2.py` and compares
every streamed pose bit for bit. Expected output: `RESULT: PASS` with 0
mismatches and 0 checksum errors. If every frame fails, check the mode switches
first; a few checksum errors at start-up are normal (the first bytes can be
half a frame). A failure at one checkpoint with a pass at the others points to
timing or a marginal clock; lowering `CHIP_MHZ` is the quick test.

Checked and not checked: every pin site in `ulx3s.lpf` was compared with the
official ULX3S v2.x/v3.0.x constraint file (clock G2, FIRE1 R1, UP R18, DOWN V1,
RIGHT H16, switches E8 D8 D7 E7, LEDs B2 C2 C1 D2 D1 E2 E1 H3, FTDI RXD L4,
wifi_gpio0 L2). Buttons and LEDs are active high. **It has not been compared with
the schematic PDF and nothing has been run on a board.** UP and RIGHT moved sites
between board revisions (UP W1 to R18, RIGHT Y2 to H16), so confirm yours is v2.0 or later.
