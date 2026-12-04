"""Bit-exactness check of the generated SystemVerilog chip against model2.py.
usage: python3 sim/check_chip.py <chip.sv bundle...>   (runs Verilator itself)"""
import sys, os, random, subprocess, tempfile
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import model2 as M

def s(v, b): return v - (1 << b) if v >= (1 << (b - 1)) else v
def stimulus(n, seed):
    rnd = random.Random(seed); rows = []
    full = lambda: rnd.randint(-32768, 32767)
    for i in range(n):
        ph = (i * 8) // n
        if   ph == 0: t = [full() for _ in range(6)]
        elif ph == 1: t = [full(), full(), full()] + [rnd.randint(-64, 63) for _ in range(3)]
        elif ph == 2: t = [rnd.randint(-2048, 2047) for _ in range(6)]
        elif ph == 3: t = [32767 if (i >> b) & 1 else -32768 for b in range(3)] + [0, 0, 0]
        elif ph == 4: t = [1000, 700, -400, 200, -100, 150]
        elif ph == 5: t = [rnd.choice((-32768, 32767, 0, 1, -1)) for _ in range(6)]
        elif ph == 6: t = [rnd.randint(-300, 300) for _ in range(3)] + [rnd.randint(-8000, 8000) for _ in range(3)]
        else:         t = [full() for _ in range(6)]
        en = 1 if rnd.random() < 0.8 else 0           # clock-enable gating
        rst = 1 if rnd.random() < 0.002 else 0        # occasional asynchronous reset
        if i < 3: rst = 1
        rows.append((t, en, rst))
    return rows

def pack(t): 
    v = 0
    for c in t: v = (v << 16) | (c & 0xFFFF)
    return "%024x" % v

def model_run(rows):
    pose = M.IDENT_POSE; pipe = [M.IDENT_DELTA] * M.LAT; out = []
    for t, en, rst in rows:
        if rst: pose = M.IDENT_POSE; pipe = [M.IDENT_DELTA] * M.LAT
        elif en:
            pose = M.loop(pose, pipe[-1])
            pipe = [M.front(tuple(t))] + pipe[:-1]
        out.append((pose, M.d_sat(pose)))
    return out

def parse(h):
    v = int(h, 16); f = []
    for i in range(8):                      # 4x16 then 4x18, MSB first
        pass
    d = []; 
    for i in range(4): d.append(s((v >> (18 * (3 - i))) & 0x3FFFF, 18))
    v >>= 72; r = []
    for i in range(4): r.append(s((v >> (16 * (3 - i))) & 0xFFFF, 16))
    return (tuple(r), tuple(d))

def main(bundle, n=20000, seed=7):
    rows = stimulus(n, seed); w = tempfile.mkdtemp()
    open(w + "/stim.txt", "w").write("".join("%s %d %d\n" % (pack(t), e, r) for t, e, r in rows))
    here = os.path.dirname(os.path.abspath(__file__))
    cmd = ["verilator", "--binary", "--timing", "-Wno-fatal", "-Wno-WIDTH", "-Wno-UNOPTFLAT",
           "-Wno-TIMESCALEMOD", "--top-module", "tb", "-Mdir", w + "/obj", here + "/tb_file.sv"] + bundle + ["-o", "simx"]
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode: print(r.stderr[-1500:]); return 1
    subprocess.run([w + "/obj/simx", "+stim=" + w + "/stim.txt", "+dump=" + w + "/dump.txt"], capture_output=True)
    got = [l.split() for l in open(w + "/dump.txt")]
    exp = model_run(rows); bad = 0
    for i, ((ep, es), (gh, gs)) in enumerate(zip(exp, got)):
        gp = parse(gh)
        if gp != ep or int(gs) != int(es):
            bad += 1
            if bad <= 3: print("MISMATCH row", i, "expected", ep, es, "got", gp, gs)
    steps = sum(1 for t, e, r in rows if e and not r)
    wn = max(abs(M.nerr(p[0])) for p, _ in exp)
    off = [abs(M.rdot(p)) * 32768 for p, _ in exp if max(abs(c) for c in p[1]) < 0.5 * M.DMAX]
    print(f"chip: {len(rows)} cycles ({steps} enabled updates, with resets), {bad} mismatches vs model2")
    print(f"      worst |r^2-1| = {wn:.5f}; worst |r.d| (|d|<2.0) = {max(off):.1f} LSB over {len(off)} cycles; "
          f"cycles on d rail: {sum(1 for _, s_ in exp if s_)}")
    print("RESULT:", "PASS" if bad == 0 else "FAIL"); return 1 if bad else 0
if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
