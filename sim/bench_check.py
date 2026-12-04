#!/usr/bin/env python3
"""Check the pose frames streamed by fpga_top (hardware or simulation) against the
bit-accurate model2.py.  Replays the identical twist generator.

  python3 sim/bench_check.py /dev/ttyUSB0          # live, needs pyserial; Ctrl-C to stop
  python3 sim/bench_check.py --hex uart.hex        # simulation capture (hex byte per line)
  python3 sim/bench_check.py --bin capture.bin     # raw capture, e.g. `cat /dev/ttyUSB0 > capture.bin`
options: --max-frames N (live mode stops after N frames)

Frame: A5 5A HDR RUN K_hi K_lo pose[17] CHK   (24 bytes), see fpga/fpga_top.v"""
import sys, os, time, argparse
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import model2 as M

SEED_A, SEED_B = 0x9E3779B97F4A7C15, 0xD1B54A32D192ED03
MASK = (1 << 64) - 1
def xs(x):
    x ^= (x << 13) & MASK; x ^= x >> 7; x ^= (x << 17) & MASK; return x
def s16(v): v &= 0xFFFF; return v - 65536 if v & 0x8000 else v
def sx(v, b): v &= (1 << b) - 1; return v - (1 << b) if v >> (b - 1) else v

def twists(mode, n):
    a, b = SEED_A, SEED_B
    for _ in range(n):
        if mode == 0:
            t = (s16(a), s16(a >> 16), s16(a >> 32), s16(a >> 48), s16(b), s16(b >> 16))
        elif mode == 1:
            t = (s16(a), s16(a >> 16), s16(a >> 32), sx(a >> 48, 7), sx(b, 7), sx(b >> 16, 7))
        elif mode == 2: t = (300, -200, 1200, 40, -20, 10)
        else:           t = (0, 0, 0, 0, 0, 0)
        yield t
        a, b = xs(a), xs(b)

_cache = {}
def expected(mode, ks=range(256, 4097, 256)):
    """pose after k enabled edges since reset, for each checkpoint k"""
    if mode in _cache: return _cache[mode]
    pose = M.IDENT_POSE; pipe = [M.IDENT_DELTA] * M.LAT; out = {}
    for j, t in enumerate(twists(mode, 4096), 1):
        pose = M.loop(pose, pipe[-1]); pipe = [M.front(t)] + pipe[:-1]
        if j in ks: out[j] = pose
    _cache[mode] = out; return out

def parse_pose(v):
    d = tuple(sx(v >> (18 * (3 - i)), 18) for i in range(4)); v >>= 72
    r = tuple(sx(v >> (16 * (3 - i)), 16) for i in range(4)); return (r, d)

def frames(stream):
    buf = bytearray(); bad = 0
    for byte in stream:
        buf.append(byte)
        while len(buf) >= 2 and not (buf[0] == 0xA5 and buf[1] == 0x5A): del buf[0]
        if len(buf) >= 24:
            f = bytes(buf[:24]); chk = 0
            for x in f[2:23]: chk ^= x
            if chk == f[23]: del buf[:24]; yield f
            else: bad += 1; del buf[:2]; yield None

def main():
    ap = argparse.ArgumentParser(); ap.add_argument("port", nargs="?")
    ap.add_argument("--hex"); ap.add_argument("--bin"); ap.add_argument("--max-frames", type=int, default=0)
    ap.add_argument("--baud", type=int, default=115200); a = ap.parse_args()
    if a.hex:   stream = (int(l, 16) for l in open(a.hex) if l.strip())
    elif a.bin: stream = iter(open(a.bin, "rb").read())
    elif a.port:
        import serial
        ser = serial.Serial(a.port, a.baud, timeout=1)
        def gen():
            while True:
                for x in ser.read(256): yield x
        stream = gen()
    else: ap.error("give a serial port, --hex or --bin")
    n = ok = badsum = mism = railf = 0; worst_n = 0.0; worst_rd = 0.0; seen_runs = set(); modes = set()
    for f in frames(stream):
        if f is None: badsum += 1; continue
        hdr, run, k = f[2], f[3], (f[4] << 8) | f[5]
        mode, dsat = hdr & 3, hdr >> 7
        pose = parse_pose(int.from_bytes(f[6:23], "big")); n += 1; modes.add(mode); seen_runs.add((mode, run))
        ref = expected(mode).get(k)
        if ref is None or ref != pose or dsat != int(M.d_sat(pose)):
            mism += 1
            if mism <= 3: print(f"MISMATCH mode {mode} run {run} k {k}:\n  hw  {pose}\n  ref {ref}")
        else: ok += 1
        railf += dsat; worst_n = max(worst_n, abs(M.nerr(pose[0])))
        if max(abs(c) for c in pose[1]) < 0.5 * M.DMAX: worst_rd = max(worst_rd, abs(M.rdot(pose)) * 32768)
        if a.max_frames and n >= a.max_frames: break
    print(f"frames: {n} decoded, {ok} bit-exact vs model, {mism} mismatches, {badsum} checksum errors")
    print(f"        modes seen {sorted(modes)}, runs seen {len(seen_runs)}, frames with d on rail: {railf}")
    print(f"        worst |r^2-1| = {worst_n:.5f}; worst |r.d| (|d|<2.0) = {worst_rd:.1f} LSB")
    good = n > 0 and mism == 0 and badsum == 0
    print("RESULT:", "PASS" if good else "FAIL"); return 0 if good else 1
if __name__ == "__main__": sys.exit(main())
