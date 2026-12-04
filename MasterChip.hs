{-# LANGUAGE NoImplicitPrelude #-}
{-# LANGUAGE DeriveGeneric #-}
{-# LANGUAGE DeriveAnyClass #-}
{-# LANGUAGE DataKinds #-}
{-# LANGUAGE TypeOperators #-}

{-|
Module      : MasterChip
Description : Dual-quaternion pose engine, pipelined (v2).
Precision   : rotation    Q1.15 (Signed 16), range +-1.0
              translation Q3.15 (Signed 18), range +-4.0   (v1: +-1.0)
              multiplies round to nearest; all results saturate symmetrically.

WHY v2.  v1 put one pose update into a single combinational path:
  qMul -> 4 serial Newton steps -> projection  =  11 multiplier levels (~242 ns).
v2 removes the serial chain from the recurrence:

  FEED-FORWARD PIPELINE (depends on the twist only, so it can be pipelined freely)
     twist -> expMap -> 3 Newton steps on the *delta* quaternion (2 registered
     stages each) -> nd = |delta|^2 and kappa = delta_r . delta_d / nd
     8 register stages; throughput 1 twist per enabled clock.

  RECURRENCE (the only part that must finish in one clock)  -- 2 multiplier levels
     r_new = r (x) rd                   d_new = r (x) dd + d (x) rd
     c     = (2 - |r|^2 - nd) / 2       measured on the REGISTERED r, in parallel
     rho   = r . d + kappa              with r_new, so no serial Newton chain
     r'    = r_new + r_new * c          (error-feedback normalisation)
     d'    = d_new - rho * r_new        (error-feedback projection)
  |r_new|^2 = |r|^2 * nd exactly, and r_new.d_new = |r|^2 kappa' + (r.d) nd, so the
  correction for this step is known one level early; whatever the arithmetic
  gets wrong is re-measured from the registered state on the next clock and
  removed then, so rounding error does not accumulate.

Latency: a twist sampled on enabled edge j is in pose_out after edge j+8.
All registers share the clock enable `en`; reset (async) restores the identity.
`d_sat` is high while any translation component sits on the +-4.0 rail
(the r.d invariant is not maintained while saturated).
-}

module MasterChip where

import Clash.Prelude
import GHC.Generics

type R16 = Signed 16     -- Q1.15
type D18 = Signed 18     -- Q3.15

data Quaternion = Quaternion
    { qW :: R16, qX :: R16, qY :: R16, qZ :: R16 }
    deriving (Generic, NFDataX, Show, Eq)

-- | Translation quaternion, 18 bits per component.
data QuatD = QuatD
    { pW :: D18, pX :: D18, pY :: D18, pZ :: D18 }
    deriving (Generic, NFDataX, Show, Eq)

data DualQuaternion = DualQuaternion
    { realPart :: Quaternion, dualPart :: QuatD }
    deriving (Generic, NFDataX, Show, Eq)

-- | Angular (wx,wy,wz) and linear (vx,vy,vz) velocity, Q1.15 each.
data Twist = Twist
    { wx :: R16, wy :: R16, wz :: R16
    , vx :: R16, vy :: R16, vz :: R16 }
    deriving (Generic, NFDataX, Show, Eq)

-- | Pipeline register contents for the feed-forward (twist) side.
data Fe = Fe
    { feRd :: (R16, R16, R16, R16)    -- delta rotation (being normalised)
    , feDd :: (R16, R16, R16, R16)    -- delta translation, (0, vx/2, vy/2, vz/2)
    , feC  :: R16                     -- Newton correction between stage A and B
    , feNd :: Signed 36               -- |delta rotation|^2, Q2.30
    , feK  :: D18                     -- kappa
    } deriving (Generic, NFDataX, Show, Eq)

-- =================================
-- ARITHMETIC (saturating, round to nearest)
-- =================================

satR :: Signed 48 -> R16
satR v
  | v > 32767    = 32767
  | v < (-32767) = (-32767)
  | otherwise    = resize v

satD :: Signed 48 -> D18
satD v
  | v > 131071    = 131071
  | v < (-131071) = (-131071)
  | otherwise     = resize v

-- | (a*b + 2^14) >> 15
rnd15 :: Signed 48 -> Signed 48
rnd15 v = shiftR (v + 16384) 15

mulRR :: R16 -> R16 -> R16
mulRR a b = satR (rnd15 (resize (a `mul` b)))

-- | rotation x rotation -> translation-format result
mulRD :: R16 -> R16 -> D18
mulRD a b = satD (rnd15 (resize (a `mul` b)))

-- | translation x rotation -> translation-format result
mulDR :: D18 -> R16 -> D18
mulDR a b = satD (rnd15 (resize (a `mul` b)))

addR, subR :: R16 -> R16 -> R16
addR = satAdd SatSymmetric
subR = satSub SatSymmetric

addD, subD :: D18 -> D18 -> D18
addD = satAdd SatSymmetric
subD = satSub SatSymmetric

type Q4 a = (a, a, a, a)

-- | Hamilton product, generic in the multiplier and the saturating add/sub.
hamilton :: (p -> q -> o) -> (o -> o -> o) -> (o -> o -> o)
         -> Q4 p -> Q4 q -> Q4 o
hamilton m ad sb (w1, x1, y1, z1) (w2, x2, y2, z2) = (w, x, y, z)
  where
    w = sb (sb (sb (m w1 w2) (m x1 x2)) (m y1 y2)) (m z1 z2)
    x = sb (ad (ad (m w1 x2) (m x1 w2)) (m y1 z2)) (m z1 y2)
    y = ad (ad (sb (m w1 y2) (m x1 z2)) (m y1 w2)) (m z1 x2)
    z = ad (sb (ad (m w1 z2) (m x1 y2)) (m y1 x2)) (m z1 w2)

map4 :: (a -> b) -> Q4 a -> Q4 b
map4 f (a, b, c, d) = (f a, f b, f c, f d)

zip4With :: (a -> b -> c) -> Q4 a -> Q4 b -> Q4 c
zip4With f (a, b, c, d) (e, g, h, i) = (f a e, f b g, f c h, f d i)

-- | Sum of the four squares, Q2.30 (exact).
sumSq :: Q4 R16 -> Signed 48
sumSq (a, b, c, d) = sq a + sq b + sq c + sq d
  where sq x = resize (x `mul` x)

-- | Dot product r . d summed exactly, then rounded back to Q3.15.
dotRD :: Q4 R16 -> Q4 D18 -> D18
dotRD (a, b, c, d) (e, f, g, h) = satD (rnd15 (t a e + t b f + t c g + t d h))
  where t x y = resize (x `mul` y) :: Signed 48

-- =================================
-- FEED-FORWARD PIPELINE
-- =================================

-- | Stage 0: first-order exponential map (shifts only).
feInit :: Twist -> Fe
feInit t = Fe (32767, shiftR (wx t) 1, shiftR (wy t) 1, shiftR (wz t) 1)
              (0,     shiftR (vx t) 1, shiftR (vy t) 1, shiftR (vz t) 1)
              0 0 0

-- | Identity delta; also the reset value of every pipeline register.
feIdent :: Fe
feIdent = Fe (32767, 0, 0, 0) (0, 0, 0, 0) 0 1073676289 0

-- | Newton stage A: c = (1 - |rd|^2)/2  (one multiplier level + adder tree)
stageA :: Fe -> Fe
stageA f = f { feC = satR (shiftR (1073741824 - sumSq (feRd f) + 32768) 16) }

-- | Newton stage B: rd' = rd + rd*c  (one multiplier level)
stageB :: Fe -> Fe
stageB f = f { feRd = map4 (\a -> addR a (mulRR a (feC f))) (feRd f), feC = 0 }

-- | nd = |rd|^2 and kappa_raw = rd . dd
stageG1 :: Fe -> Fe
stageG1 f = f { feNd = resize (sumSq (feRd f))
              , feK  = dotRD (feRd f) (map4 resize (feDd f)) }

-- | kappa' = kappa * (2 - nd)  (pre-divide by |delta|^2)
stageG2 :: Fe -> Fe
stageG2 f = f { feK = satD (resize kv + shiftR (resize kv * e + 536870912) 30) }
  where
    kv = feK f
    e :: Signed 48
    e = clampE (1073741824 - resize (feNd f))
    clampE v | v > 4194303    = 4194303
             | v < (-4194303) = (-4194303)
             | otherwise      = v

-- =================================
-- THE RECURRENCE (2 multiplier levels)
-- =================================

loopStep :: DualQuaternion -> Fe -> DualQuaternion
loopStep (DualQuaternion (Quaternion rw rx ry rz) (QuatD dw dx dy dz)) fe =
    DualQuaternion (Quaternion w' x' y' z') (QuatD pw' px' py' pz')
  where
    r  = (rw, rx, ry, rz)
    d  = (dw, dx, dy, dz)
    rd = feRd fe
    dd = feDd fe
    nd = feNd fe

    -- level 1 (all in parallel, from registered state)
    rNew  = hamilton mulRR addR subR r rd
    dA    = hamilton mulRD addD subD r dd
    dB    = hamilton mulDR addD subD d rd
    dNew  = zip4With addD dA dB
    c     = satR (shiftR (2147483648 - sumSq r - resize nd + 32768) 16)
    rho   = addD (dotRD r d) (feK fe)

    -- level 2
    (w', x', y', z')     = map4 (\a -> addR a (mulRR a c)) rNew
    (pw', px', py', pz') = zip4With (\a b -> subD a (mulDR rho b)) dNew rNew

-- =================================
-- THE CHIP (TOP ENTITY)
-- =================================

chipCore
    :: HiddenClockResetEnable System
    => Signal System Twist
    -> Signal System DualQuaternion
chipCore tw = pose
  where
    s1   = register feIdent (stageA  <$> (feInit <$> tw))
    s2   = register feIdent (stageB  <$> s1)
    s3   = register feIdent (stageA  <$> s2)
    s4   = register feIdent (stageB  <$> s3)
    s5   = register feIdent (stageA  <$> s4)
    s6   = register feIdent (stageB  <$> s5)
    s7   = register feIdent (stageG1 <$> s6)
    s8   = register feIdent (stageG2 <$> s7)
    pose = register initialPose (loopStep <$> pose <*> s8)
    initialPose = DualQuaternion (Quaternion 32767 0 0 0) (QuatD 0 0 0 0)

-- | High while any translation component is on the saturation rail.
onRail :: DualQuaternion -> Bool
onRail p = any hit [pW q, pX q, pY q, pZ q]
  where
    q = dualPart p
    hit v = v >= 131071 || v <= (-131071)

{-# ANN topEntity
  (Synthesize
    { t_name   = "chip"
    , t_inputs = [ PortName "clk", PortName "rst", PortName "en"
                 , PortName "twist_in" ]
    , t_output = PortProduct "" [ PortName "pose_out", PortName "d_sat" ]
    }) #-}
{-# OPAQUE topEntity #-}
topEntity
    :: Clock System
    -> Reset System
    -> Enable System
    -> Signal System Twist
    -> (Signal System DualQuaternion, Signal System Bool)
topEntity clk rst en tw = (p, onRail <$> p)
  where p = exposeClockResetEnable chipCore clk rst en tw
