#!/usr/bin/env python3
"""The support force md_control works out for each leg, as its own code does it: used by the sim's tests to check
that what the sim's motor controllers report reads to the firmware as a robot on the floor, or one picked up.

md_control (the X5's controller; build sha1 as in ~/Developer/beni-re notes) decides "off the ground" from this
figure alone (off_ground_detector.cc: the two legs' sum, low-passed, under 5 N for about 1 s sets it; over 8 N for
0.5 s clears it), and its pickup lock (chassis_fsm.cc: under 1 N a leg) and wheel spin guard (under 1.7 N) use the
same per-leg value. The measured knee torque comes from the knee motor's current; md_control adds the leg's
parallel spring itself (knee_spring_torque).

Ports of two md_control (aarch64) functions, transcribed instruction by instruction.

  knee_spring_torque(q2)          = 0x534300  (double precision)
  leg_fr(q1, q2, tau1, tau2)      = 0x4f5400  (single precision)
  fr(q_hip, q_knee, tau_hip, tau_knee)  = the caller pattern at 0x4ec88c..0x4ec920
                                          and 0x4ecf24..0x4ecf90

Status: UNVERIFIED against the real code (no unicorn or other aarch64 emulator is
importable in system python3). The port is a hand transcription.

Fused ops (FMADD/FMSUB/FNMSUB) are done with exact rational arithmetic and one
final rounding, so they match the hardware's single rounding. sin/cos come from
the host libm (math.sin/cos), rounded to float32 for sincosf. The firmware calls
glibc sincos/sincosf, which can differ by 1 ulp in rare cases (marked UNCERTAIN).

ARM semantics used:
  FMADD d,n,m,a = a + n*m     FMSUB d,n,m,a = a - n*m
  FNMSUB d,n,m,a = n*m - a    FNMUL d,n,m = -(n*m)
"""
import math
import struct
from fractions import Fraction

import numpy as np

f32 = np.float32


# ---------- exact single-rounding helpers ----------
def _round_f32(fr):
    """Round an exact Fraction to the nearest float32 (ties to even)."""
    if fr == 0:
        return f32(0.0)
    sign = -1 if fr < 0 else 1
    a = abs(fr)
    # exponent e such that 2^e <= a < 2^(e+1)
    e = a.numerator.bit_length() - a.denominator.bit_length()
    if Fraction(2) ** e > a:
        e -= 1
    e = max(e, -126)                       # subnormal floor
    scale = Fraction(2) ** (23 - e)        # 24 significant bits
    m = a * scale
    q, r = divmod(m.numerator, m.denominator)
    twice = 2 * r
    if twice > m.denominator or (twice == m.denominator and q & 1):
        q += 1
    return f32(sign * float(Fraction(q) / scale))


def _fma32(n, m, a):  # a + n*m, one rounding
    return _round_f32(Fraction(float(a)) + Fraction(float(n)) * Fraction(float(m)))


def _fms32(n, m, a):  # a - n*m
    return _round_f32(Fraction(float(a)) - Fraction(float(n)) * Fraction(float(m)))


def _fnms32(n, m, a):  # n*m - a
    return _round_f32(Fraction(float(n)) * Fraction(float(m)) - Fraction(float(a)))


def _fma64(n, m, a):
    return float(Fraction(a) + Fraction(n) * Fraction(m))  # Fraction->float is correctly rounded


def _fms64(n, m, a):
    return float(Fraction(a) - Fraction(n) * Fraction(m))


def _d(bits):
    return struct.unpack('<d', struct.pack('<Q', bits))[0]


def _s(bits):
    return f32(struct.unpack('<f', struct.pack('<I', bits))[0])


# ---------- 0x534300 : knee spring torque (double) ----------
# rodata constants (address : bit pattern)
K_ANG_OFS = _d(0x3fe38c35418a5bf6)   # 586da8  0.6108652381980153 rad (35 deg)
K_R       = _d(0x3f8eb851eb851eb8)   # 586db0  0.015
K_L       = _d(0x3fb1eb851eb851ec)   # 586db8  0.07
K_NR      = _d(0xbf8eb851eb851eb8)   # 586dc0 -0.015
K_AX      = _d(0x3f53fdceba0656eb)   # 586dc8  0.0012201803984672143
K_AY      = _d(0x3f8c9019d8a90925)   # 586dd0  0.013946725773284438
K_EPS     = _d(0x3ddb7cdfd9d7bdbb)   # 586dd8  1e-10
K_C1      = _d(0x3f70624dd2f1a9fc)   # 586de0  0.004
K_C2      = _d(0x3f8374bc6a7ef9db)   # 586de8  0.0095
K_L0      = _d(0x3faeb851eb851eb8)   # 586df0  0.06
K_K       = _d(0x408cc00000000000)   # immediate mov/movk at 5343c0: 920.0 N/m


def knee_spring_torque(q2):
    """0x534300. Input: knee joint position q2 (rad, float -> double).
    Returns a double: torque in N*m about the knee joint.
    The sign is the one the caller ADDS to the measured knee torque
    (tau2 = tau_knee_measured + knee_spring_torque(q2))."""
    d0 = float(q2)
    d0 = d0 + K_ANG_OFS                       # 53431c fadd
    sin_, cos_ = math.sin(d0), math.cos(d0)   # 534324 sincos(d0,&sp38,&sp30); UNCERTAIN: libm ulp
    d11, d2 = cos_, sin_                      # 534328 ldp d11,d2,[sp,#0x30] -> d11=cos, d2=sin
    d1 = K_R
    d10 = K_L
    d0 = K_NR
    d9 = K_AX
    d10 = _fms64(d2, d1, d10)                 # 53434c fmsub d10 = 0.07 - sin*0.015
    d8 = K_AY
    d11 = d11 * d0                            # 534358 d11 = cos * -0.015
    d9 = d11 - d9                             # 53435c
    d8 = d10 - d8                             # 534360
    d1 = d9 * d9                              # 534364
    d1 = _fma64(d8, d8, d1)                   # 534368 fmadd d1 = d1 + d8*d8
    d1 = math.sqrt(d1) if d1 >= 0 else float('nan')  # 534370..534384 (helper 4eb974 is fsqrt)
    d2 = K_EPS
    d0 = 0.0                                  # 534390 movi d0,#0
    if d1 < K_EPS:                            # 534394 fcmpe d1,d2 ; b.mi -> return 0.0
        return 0.0
    d8 = d8 / d1                              # 53439c
    d0 = K_C1
    d4 = K_C2
    d9 = d9 / d1                              # 5343b0
    d1 = d1 - d0                              # 5343b4  L - 0.004
    d0 = K_L0
    d2 = K_K
    d3 = K_L
    d1 = d1 - d4                              # 5343d4  - 0.0095
    d10 = d10 - d3                            # 5343d8  = -0.015*sin (after rounding)
    d0 = d0 - d1                              # 5343dc  0.06 - len
    d0 = d0 * d2                              # 5343e0  * 920  -> spring force (N)
    d8 = d8 * d0                              # 5343e4  Fx
    d9 = d9 * d0                              # 5343e8  Fy
    d8 = d8 * d11                             # 5343ec  Fx * (-0.015 cos)
    d0 = _fms64(d9, d10, d8)                  # 5343f0  fmsub d0 = d8 - d9*d10
    return d0


# ---------- 0x4f5400 : leg radial force (single) ----------
C_N07  = _s(0xbd8f5c29)   # -0.07
C_075  = _s(0x3d99999a)   # 0.075
C_07   = _s(0x3d8f5c29)   # 0.07
C_EPS  = _s(0x358637bd)   # 1e-6


def leg_fr(q1, q2, tau1, tau2):
    """0x4f5400(s0=q1, s1=q2, s2=tau1, s3=tau2) -> returns (s0, s1, s2, s3).
    s0 = fr = F . p_hat (N), radial force along hip->wheel vector  <- the only value
         the off-ground detector and pickup/spin-guard use
    s1 = (p_hat x F) * |p|   (N*m, tangential moment)
    s2, s3 = Fx, Fy = J^-T tau (N)
    Foot position p(q) = ( -0.07 cos q1 + 0.075 sin(q1+q2),
                           -0.07 sin q1 - 0.075 cos(q1+q2) )
    J = dp/dq = [[ 0.07 sin q1 + 0.075 cos q12,  0.075 cos q12],
                 [-0.07 cos q1 + 0.075 sin q12,  0.075 sin q12]]
    """
    s12, s11, s10, s9 = f32(q1), f32(q2), f32(tau1), f32(tau2)
    # 4f542c sincosf(q1, &sp5c(sin), &sp58(cos))
    sin1, cos1 = f32(math.sin(float(s12))), f32(math.cos(float(s12)))  # UNCERTAIN: libm ulp
    s0 = f32(s12 + s11)                       # 4f5430
    s8, s11 = cos1, sin1                      # 4f5434 ldp s8,s11,[sp,#0x58]
    sin12, cos12 = f32(math.sin(float(s0))), f32(math.cos(float(s0)))  # 4f5440
    s0 = f32(0.0)                             # 4f5444 movi v0.2s,#0
    s6 = C_N07
    s2, s3 = cos12, sin12                     # 4f5454 ldp s2,s3,[sp,#0x58]
    s5 = C_075
    s1 = f32(s11 * s0)                        # 4f5464 sin1*0
    s4 = C_07
    s1 = _fnms32(s8, s6, s1)                  # 4f5474 fnmsub s1 = cos1*(-0.07) - s1
    s17 = f32(s3 * s5)                        # 4f5478 0.075 sin12
    s18 = f32(s2 * s0)                        # 4f547c cos12*0
    s11 = f32(s11 * s4)                       # 4f5480 0.07 sin1
    s8 = f32(s8 * s0)                         # 4f5484 cos1*0
    s4 = f32(-(s3 * s0))                      # 4f5488 fnmul -(sin12*0)
    s3 = f32(s2 * s5)                         # 4f548c 0.075 cos12
    s7 = C_EPS
    s16 = f32(s18 + s17)                      # 4f549c  J[1][1] = 0.075 sin12
    s6 = f32(s11 - s8)                        # 4f54a0
    s12 = f32(s4 + s3)                        # 4f54a4  J[0][1] = 0.075 cos12
    s2 = f32(s1 + s16)                        # 4f54a8  J[1][0] = -0.07cos1 + 0.075 sin12
    s6 = f32(s6 + s12)                        # 4f54ac  J[0][0] = 0.07 sin1 + 0.075 cos12
    s5 = f32(s12 * s2)                        # 4f54b0
    s5 = _fnms32(s16, s6, s5)                 # 4f54b4 det = J11*J00 - J01*J10
    if abs(s5) < s7:                          # 4f54b8..4f54c0 b.mi 4f551c
        return f32(0), f32(0), f32(0), f32(0)  # 4f551c: s1=s10=s9=s0(=0)
    s8 = f32(s8 - s11)                        # 4f54c4
    s1 = f32(s1 + s18)                        # 4f54c8
    s0 = f32(1.0)
    s2 = f32(s9 * s2)                         # 4f54d0 tau2*J10
    s9 = f32(s9 * s6)                         # 4f54d4 tau2*J00
    s2 = _fnms32(s10, s16, s2)                # 4f54d8 tau1*J11 - tau2*J10
    s5 = f32(s0 / s5)                         # 4f54dc 1/det
    s9 = _fms32(s12, s10, s9)                 # 4f54e0 tau2*J00 - J01*tau1
    s8 = f32(s8 - s4)                         # 4f54e4
    s1 = f32(s1 + s17)                        # 4f54e8 p_x
    s8 = f32(s8 - s3)                         # 4f54ec p_y
    s0 = f32(s8 * s8)                         # 4f54f0
    s0 = _fma32(s1, s1, s0)                   # 4f54f4 |p|^2
    s10 = f32(s2 * s5)                        # 4f54f8 Fx
    s9 = f32(s9 * s5)                         # 4f54fc Fy
    s2 = f32(math.sqrt(float(s0))) if s0 >= 0 else f32('nan')  # 4f5500..4f5574 fsqrt
    if s2 < C_EPS:                            # 4f5584 b.mi 4f55ac
        return f32(0), f32(0), s10, s9        # 4f55ac: s0=0, s1=0
    s1 = f32(s1 / s2)                         # 4f558c ux
    s8 = f32(s8 / s2)                         # 4f5590 uy
    s3 = f32(s9 * s1)                         # 4f5594
    s3 = _fms32(s8, s10, s3)                  # 4f5598 Fy*ux - uy*Fx
    s8 = f32(s9 * s8)                         # 4f559c Fy*uy
    s0 = _fma32(s10, s1, s8)                  # 4f55a0 fr = Fx*ux + Fy*uy
    s1 = f32(s3 * s2)                         # 4f55a4
    return s0, s1, s10, s9                    # 4f5528.. packs v0 = [s0, s1, s10, s9]


def fr(q_hip, q_knee, tau_hip, tau_knee):
    """Caller pattern (0x4ec88c..0x4ec920 for the detector, 0x4ecf24..0x4ecf90 for the
    snapshot). Left leg: joints 0 (hip, l1) and 1 (knee, l2). Right leg: joints 3, 4.
    Inputs are the parser's joint values (+0x7c position, +0x90 torque), used as-is for
    BOTH legs: the caller does not negate the right leg. Per-side sign is applied in the
    parser via the signed config `ratio` (position = raw*k/ratio..., torque = raw/kt*ratio).
    Detector path: s3 = fcvt_s(knee_spring_torque(q_knee)) + tau_knee   (fadd s3,s4,s11)
    Snapshot path: s1 = -fcvt_s(spring); s3 = tau_knee - s1             (same value)."""
    spring = f32(knee_spring_torque(f32(q_knee)))
    tau2 = f32(spring + f32(tau_knee))
    return leg_fr(q_hip, q_knee, tau_hip, tau2)[0]


if __name__ == '__main__':
    print('knee_spring_torque(q2)   [N*m, double]')
    for i in range(13):
        q2 = round(0.1 * i, 10)
        print(f'  q2={q2:4.1f}  spring={knee_spring_torque(f32(q2)):+.6f}')
    print()
    print('leg fr at q1=0.3, q2=0.5 (tau_knee measured; spring added by caller)')
    sp = f32(knee_spring_torque(f32(0.5)))
    for th, tk in ((0.0, 0.0), (0.0, -0.2)):
        tau2 = f32(sp + f32(tk))
        r = leg_fr(0.3, 0.5, th, tau2)
        print(f'  tau_hip={th:+.1f} tau_knee={tk:+.1f}  tau2={float(tau2):+.6f}  '
              f'fr={float(r[0]):+.4f} N  Fx={float(r[2]):+.4f}  Fy={float(r[3]):+.4f}  '
              f'(s1={float(r[1]):+.5f})')
    print('  raw leg_fr without spring, (0,-0.2):',
          f'{float(leg_fr(0.3, 0.5, 0.0, -0.2)[0]):+.4f} N')
