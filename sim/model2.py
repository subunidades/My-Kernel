"""Bit-accurate Python model of MasterChip.hs (v2: pipelined delta normaliser +
2-multiplier-deep error-feedback loop).  Formats:
  r (rotation)    Q1.15  Signed 16, symmetric range +-32767
  d (translation) Q3.15  Signed 18, symmetric range +-131071  (|d| < 4.0)
  multiplies round to nearest ((a*b + 2^14) >> 15); results clamp symmetrically
  add/sub: exact if it fits the signed range (so -2^(n-1) is possible), else +-max.
Pose update, one enabled clock:   pose' = loop(pose, delta)
  delta = front(twist) delayed by LAT enabled clocks (the feed-forward pipeline).
"""
RMAX = 32767
DMAX = (1 << 17) - 1
LAT = 8                  # twist sampled at enabled edge j is in the pose after edge j+LAT
KPRE = 3                 # Newton iterations on the delta (feed-forward, free of the loop)
ND_CLAMP = (1 << 22) - 1 # clamp on (2^30 - nd) before the kappa rescale

def cl(v, m): return max(-m, min(m, v))
def sadd(a, b, m):
    s = a + b
    return s if -m - 1 <= s <= m else (m if s > 0 else -m)
def ssub(a, b, m):
    s = a - b
    return s if -m - 1 <= s <= m else (m if s > 0 else -m)
def mul(a, b, m): return cl((a * b + 16384) >> 15, m)

def hamilton(p, q, m):
    w1, x1, y1, z1 = p; w2, x2, y2, z2 = q
    M = lambda a, b: mul(a, b, m)
    A = lambda a, b: sadd(a, b, m); S = lambda a, b: ssub(a, b, m)
    return (S(S(S(M(w1, w2), M(x1, x2)), M(y1, y2)), M(z1, z2)),
            S(A(A(M(w1, x2), M(x1, w2)), M(y1, z2)), M(z1, y2)),
            A(A(S(M(w1, y2), M(x1, z2)), M(y1, w2)), M(z1, x2)),
            A(S(A(M(w1, z2), M(x1, y2)), M(y1, x2)), M(z1, w2)))

def newton_c(rd):                       # stage A
    n = sum(c * c for c in rd)
    return cl(((1 << 30) - n + 32768) >> 16, RMAX)
def newton_apply(rd, c):                # stage B
    return tuple(sadd(a, mul(a, c, RMAX), RMAX) for a in rd)

def front(tw, kpre=KPRE):
    """twist (6 signed 16-bit ints) -> (rd, dd, nd, kappa)"""
    wx, wy, wz, vx, vy, vz = tw
    rd = (RMAX, wx >> 1, wy >> 1, wz >> 1)
    dd = (0, vx >> 1, vy >> 1, vz >> 1)
    for _ in range(kpre):
        rd = newton_apply(rd, newton_c(rd))
    nd = sum(c * c for c in rd)
    kraw = cl((sum(a * b for a, b in zip(rd, dd)) + 16384) >> 15, DMAX)
    e = cl((1 << 30) - nd, ND_CLAMP)
    kap = cl(kraw + ((kraw * e + (1 << 29)) >> 30), DMAX)
    return rd, dd, nd, kap

IDENT_DELTA = ((RMAX, 0, 0, 0), (0, 0, 0, 0), RMAX * RMAX, 0)
IDENT_POSE = ((RMAX, 0, 0, 0), (0, 0, 0, 0))

def loop(pose, delta):
    r, d = pose; rd, dd, nd, kap = delta
    n = sum(c * c for c in r)
    c = cl(((1 << 31) - n - nd + 32768) >> 16, RMAX)
    rnew = hamilton(r, rd, RMAX)
    dA = hamilton(r, dd, DMAX)          # r (x) dd
    dB = hamilton(d, rd, DMAX)          # d (x) rd
    dnew = tuple(sadd(a, b, DMAX) for a, b in zip(dA, dB))
    rho = cl((sum(a * b for a, b in zip(r, d)) + 16384) >> 15, DMAX)
    rh = sadd(rho, kap, DMAX)
    rp = tuple(sadd(a, mul(a, c, RMAX), RMAX) for a in rnew)
    dp = tuple(ssub(di, mul(rh, ri, DMAX), DMAX) for di, ri in zip(dnew, rnew))
    return rp, dp

def flat(p): return list(p[0]) + list(p[1])
def d_sat(p): return any(abs(c) >= DMAX for c in p[1])
def nerr(r): return sum(c * c for c in r) / 2**30 - 1
def rdot(p): return sum(a * b for a, b in zip(*p)) / 2**30     # |r.d| in absolute units
