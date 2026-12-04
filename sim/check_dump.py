"""Cross-check a simulation dump against the independent Python models.
Usage: python3 sim/check_dump.py chip|pose dump.txt
Each line: D <twist hex> <en> <rst> <pose_out hex> <reference-state hex>
chip: v2 chip (136-bit pose = 4x16 + 4x18 bit); pose_out is the registered pose and
      the Python model (model2.py, incl. the 8-stage twist pipeline) is replayed from the
      stimulus columns; chip output, the SystemVerilog reference and the Python model must
      all agree every cycle.
pose: PoseEngine; pose_out is the combinational next pose (model.py, 8x16-bit)."""
import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

def s_(v, b): return v - (1 << b) if v >= (1 << (b - 1)) else v
mode, path = sys.argv[1], sys.argv[2]
lines = [l.split() for l in open(path) if l.startswith("D ")]

if mode == "chip":
    import model2 as M
    def twist(h):
        v = int(h, 16); return tuple(s_((v >> (16 * (5 - i))) & 0xFFFF, 16) for i in range(6))
    def pose(h):
        v = int(h, 16)
        d = tuple(s_((v >> (18 * (3 - i))) & 0x3FFFF, 18) for i in range(4)); v >>= 72
        r = tuple(s_((v >> (16 * (3 - i))) & 0xFFFF, 16) for i in range(4)); return (r, d)
    rows = [(twist(l[1]), int(l[2]), int(l[3]), pose(l[4]), pose(l[5])) for l in lines]
    st = M.IDENT_POSE; pipe = [M.IDENT_DELTA] * M.LAT; bad = steps = 0; wn = wr = 0.0; off = 0; sat = 0
    for t in range(1, len(rows)):
        tw, en, rst = rows[t - 1][:3]            # inputs sampled at the edge that produced row t
        if rst or rows[t][2]: st = M.IDENT_POSE; pipe = [M.IDENT_DELTA] * M.LAT   # async reset
        elif en: st = M.loop(st, pipe[-1]); pipe = [M.front(tw)] + pipe[:-1]; steps += 1
        out, ref = rows[t][3], rows[t][4]
        if t >= 20 and (out != st or ref != st):
            bad += 1
            if bad <= 3: print("MISMATCH at row", t, "python", st, "chip", out, "sv-ref", ref)
        if t >= 20:
            wn = max(wn, abs(M.nerr(out[0])))
            if max(abs(c) for c in out[1]) >= M.DMAX: sat += 1
            if max(abs(c) for c in out[1]) < 0.5 * M.DMAX:
                off += 1; wr = max(wr, abs(M.rdot(out)) * 32768)
    print(f"chip: {len(rows)-20} cycles, {steps} update steps replayed in the Python model, {bad} mismatches")
    print(f"worst |r^2-1| = {wn:.5f}; worst |r.d| (|d|<2.0) = {wr:.1f} LSB over {off} cycles; cycles on d rail {sat}")
else:
    from model import *
    def s16(v): return v - 65536 if v >= 32768 else v
    def unpack(h, n):
        v = int(h, 16); return [s16((v >> (16 * (n - 1 - i))) & 0xFFFF) for i in range(n)]
    def P(a): return (tuple(a[:4]), tuple(a[4:]))
    def flat(p): return list(p[0]) + list(p[1])
    rows = [(unpack(l[1], 6), int(l[2]), int(l[3]), unpack(l[4], 8), unpack(l[5], 8)) for l in lines]
    IDENT8 = [MAX, 0, 0, 0, 0, 0, 0, 0]; bad = steps = 0
    for t in range(20, len(rows)):
        ptw, pen, prst, _, pref = rows[t - 1]
        tw, en, rst, out, ref = rows[t]
        if rst or prst:  exp_state = IDENT8
        elif pen:        exp_state = flat(pe_step(P(pref), tuple(ptw))); steps += 1
        else:            exp_state = pref
        exp_out = flat(pe_step(P(ref), tuple(tw)))
        if ref != exp_state or out != exp_out:
            bad += 1
            if bad <= 3: print("MISMATCH at row", t, "expected", exp_out, "got", out)
    print(f"pose: {len(rows)-20} cycles, {steps} update steps checked against the Python model, {bad} mismatches")
print("RESULT:", "PASS" if bad == 0 else "FAIL")
sys.exit(0 if bad == 0 else 1)
