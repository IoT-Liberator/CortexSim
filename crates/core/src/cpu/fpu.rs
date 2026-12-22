// SPDX-License-Identifier: MIT
//
// Cortex-M4F single-precision FPU (FPv4-SP, coprocessors 10/11).
//
// Ported from danish9661/STM32-emulator (stm32-periph-wasm/src/cpu/thumb.rs,
// commit df1dcbf, MIT, Copyright (c) 2026 Danish): the FPSCR-exact
// arithmetic helpers and the coprocessor-space decoder. Adapted to this
// core's Cpu/FlatMemory/System types; the double-precision, MVE and
// Cortex-M7 cp15 paths of the original are kept out (FPv4-SP has none).
#![allow(dead_code, clippy::all)]

use super::{mem::{Memory, FlatMemory}, Cpu};
use crate::system::WasmSystem;

/// VFP immediate expansion (ARM ARM VFPExpandImm, N=32): encodable value =
/// sign:exponent:fraction with exp = NOT(b):b*5:c:d. Pinned by GAS probes:
/// 0x70->1.0, 0x00->2.0, 0xE0->-0.5, 0x1B->6.75 (fpu.s/fpu7.s).
#[inline]
fn vfp_expand_imm(imm8: u32) -> u32 {
    let b = (imm8 >> 6) & 1;
    let exp = (((b ^ 1) << 7) | (b << 6) | (b << 5) | (b << 4) | (b << 3) | (b << 2)
        | (((imm8 >> 5) & 1) << 1)
        | ((imm8 >> 4) & 1)) as u32;
    (((imm8 >> 7) & 1) << 31) | (exp << 23) | ((imm8 & 0xF) << 19)
}

// ---- VFPv4-SP datapath helpers (FPU (c)) ----
// FPSCR cumulative exception flags.
const FPSCR_IOC: u32 = 1; // invalid operation
const FPSCR_DZC: u32 = 1 << 1; // divide by zero
const FPSCR_OFC: u32 = 1 << 2; // overflow
const FPSCR_UFC: u32 = 1 << 3; // underflow (v1: subnormal result; see below)
const FPSCR_IXC: u32 = 1 << 4; // inexact (v1: vcvt/f16 only, + OFC/UFC)

#[inline]
fn fpu_rmode(fpscr: u32) -> u32 {
    (fpscr >> 22) & 3 // 0 RNE, 1 +inf, 2 -inf, 3 zero
}
#[inline]
fn f32_subnormal(w: u32) -> bool {
    w & 0x7F800000 == 0 && w & 0x007F_FFFF != 0
}
#[inline]
fn f32_nan(w: u32) -> bool {
    w & 0x7F800000 == 0x7F800000 && w & 0x007F_FFFF != 0
}
#[inline]
fn f32_snan(w: u32) -> bool {
    f32_nan(w) && w & 0x0040_0000 == 0
}
#[inline]
fn f32_inf(w: u32) -> bool {
    w & 0x7FFF_FFFF == 0x7F800000
}
/// Flush-to-zero (FPSCR FZ, bit 24): subnormal inputs become signed zero.
/// Sign-preserving, per the ARM ARM flush pseudocode. Documented choice.
#[inline]
fn fpu_flush(w: u32, fpscr: u32) -> u32 {
    if fpscr & (1 << 24) != 0 && f32_subnormal(w) {
        // Input denormal flushed: IDC (FPSCR bit 7), folded in by exec_fp.
        FPU_IDC.with(|c| c.set(true));
        w & 0x8000_0000
    } else {
        w
    }
}
/// Default NaN (FPSCR DN, bit 25): any NaN result is 0x7FC00000.
#[inline]
fn fpu_dn(w: u32, fpscr: u32) -> u32 {
    if fpscr & (1 << 25) != 0 && f32_nan(w) {
        0x7FC0_0000
    } else {
        w
    }
}
/// NaN-operand scan. Returns Some((result, ioc)) when any input is NaN:
/// SNaN anywhere -> IOC (+ DN ? default : quieted first SNaN); else the
/// first QNaN propagates quietly. None = no NaN inputs.
fn fpu_nan_scan(fpscr: u32, ops: &[u32]) -> Option<(u32, u32)> {
    let mut qnan: Option<u32> = None;
    for &o in ops {
        if f32_snan(o) {
            let r = if fpscr & (1 << 25) != 0 { 0x7FC0_0000 } else { o | 0x0040_0000 };
            return Some((r, FPSCR_IOC));
        }
        if qnan.is_none() && f32_nan(o) {
            qnan = Some(o);
        }
    }
    qnan.map(|q| (fpu_dn(q, fpscr), 0))
}
/// Overflow/underflow flags for a computed f32 result with all-finite,
/// non-NaN inputs (callers handle inf-input and invalid cases explicitly).
/// v1 approximation (documented): subnormal nonzero result -> UFC (+IXC);
/// +-inf result -> OFC (+IXC). Plain rounding never touches IXC here.
fn fpu_ou_flags(r: u32) -> u32 {
    if f32_inf(r) {
        FPSCR_OFC | FPSCR_IXC
    } else if f32_subnormal(r) {
        FPSCR_UFC | FPSCR_IXC
    } else {
        0
    }
}
/// Final rounding for add/sub/mul/div/sqrt. IXC fires whenever the
/// delivered result differs from the infinitely-precise value (exactness
/// via f64: add/sub/mul of f32 operands are exact in f64; div/sqrt carry
/// the standard double-rounding caveat — truth within half-f64-ulp of an
/// f32 boundary can mis-set it — documented). RNE takes the f32 result
/// directly (bit-identical to the historical path); other modes round the
/// f64-exact value.
fn fpu_final(fpscr: u32, r_rne: u32, exact: f64) -> (u32, u32) {
    if fpu_rmode(fpscr) == 0 {
        let mut fl = fpu_ou_flags(r_rne);
        if f32::from_bits(r_rne) as f64 != exact {
            fl |= FPSCR_IXC;
        }
        return (fpu_dn(r_rne, fpscr), fl);
    }
    let (rb, inexact) = fpu_round_f32(exact, fpu_rmode(fpscr));
    let mut fl = fpu_ou_flags(rb);
    if inexact {
        fl |= FPSCR_IXC;
    }
    (fpu_dn(rb, fpscr), fl)
}
/// f32 add/sub. Exact: a +/- b is the fused core with b x 1.0 (the product
/// is exact), so there is one correctly rounded result and the cumulative
/// flags follow the ARM rules (IXC on any inexact result, UFC only when
/// the unrounded result is tiny AND inexact, none for exact infinities).
/// VSUB does not negate a NaN operand: `sub` is an effective sign inside
/// the core, applied after NaN propagation.
fn fpu_add(fpscr: u32, a: u32, b: u32, sub: bool) -> (u32, u32) {
    fpu_fma_core(fpscr, a, b, 0x3F80_0000, sub)
}
/// f32 multiply, exact 24x24-bit product rounded once. `neg` is VNMUL:
/// the rounded product (NaN included) is negated afterwards, as FPNeg of
/// FPMul in the ARM pseudocode (directed rounding sees the positive
/// product). 0*inf -> NaN + IOC.
fn fpu_mul(fpscr: u32, a: u32, b: u32, neg: bool) -> (u32, u32) {
    let (r, fl) = fpu_mul_raw(fpscr, a, b);
    (if neg { r ^ 0x8000_0000 } else { r }, fl)
}
fn fpu_mul_raw(fpscr: u32, a: u32, b: u32) -> (u32, u32) {
    let a = fpu_flush(a, fpscr);
    let b = fpu_flush(b, fpscr);
    if let Some(n) = fpu_nan_scan(fpscr, &[a, b]) {
        return n;
    }
    let rs = (a ^ b) >> 31;
    let (az, bz) = (a & 0x7FFF_FFFF == 0, b & 0x7FFF_FFFF == 0);
    if (az && f32_inf(b)) || (f32_inf(a) && bz) {
        return (fpu_dn(0x7FC0_0000, fpscr), FPSCR_IOC);
    }
    if f32_inf(a) || f32_inf(b) {
        return (rs << 31 | 0x7F80_0000, 0);
    }
    if az || bz {
        return (rs << 31, 0);
    }
    let (_, e1, m1) = fpu_norm(a);
    let (_, e2, m2) = fpu_norm(b);
    let p = m1 as u128 * m2 as u128; // value p x 2^(e1+e2-46)
    let l = 128 - p.leading_zeros() as i32; // 47 or 48
    let drop = (l - 25) as u32;
    let kept = p >> drop;
    let sticky = p & ((1u128 << drop) - 1) != 0;
    fpu_pack(kept, sticky, e1 + e2 + drop as i32 - 22, rs, fpscr)
}
/// f32 divide. 0/0 and inf/inf -> NaN + IOC; x/0 -> inf + DZC. Exact long
/// division and one rounding in every rounding mode.
fn fpu_div(fpscr: u32, a: u32, b: u32) -> (u32, u32) {
    let a = fpu_flush(a, fpscr);
    let b = fpu_flush(b, fpscr);
    if let Some(n) = fpu_nan_scan(fpscr, &[a, b]) {
        return n;
    }
    let rs = (a ^ b) >> 31;
    let (az, bz) = (a & 0x7FFF_FFFF == 0, b & 0x7FFF_FFFF == 0);
    if (az && bz) || (f32_inf(a) && f32_inf(b)) {
        return (fpu_dn(0x7FC0_0000, fpscr), FPSCR_IOC);
    }
    if f32_inf(a) {
        return (rs << 31 | 0x7F80_0000, 0);
    }
    if bz {
        return (rs << 31 | 0x7F80_0000, FPSCR_DZC);
    }
    if az || f32_inf(b) {
        return (rs << 31, 0); // exact zero
    }
    let (kept, sticky, exp, rs) = fpu_div_exact(a, b);
    fpu_pack(kept, sticky, exp, rs, fpscr)
}
/// Unfused multiply-accumulate (VMLA/VMLS/VNMLA/VNMLS): the product is
/// rounded, then added. Negations are FPNeg in the ARM pseudocode, applied
/// to the rounded product and to the accumulator (NaNs included):
/// VMLA d+p, VMLS d+(-p), VNMLA (-d)+(-p), VNMLS (-d)+p.
fn fpu_mla(fpscr: u32, acc: u32, a: u32, b: u32, sub: bool, neg: bool) -> (u32, u32) {
    let (p, f1) = fpu_mul_raw(fpscr, a, b);
    let p = if sub ^ neg { p ^ 0x8000_0000 } else { p };
    let acc = if neg { acc ^ 0x8000_0000 } else { acc };
    let (r, f2) = fpu_add(fpscr, acc, p, false);
    (r, f1 | f2)
}
/// f32 square root. Negative (nonzero) -> NaN + IOC. Exact digit
/// recurrence and one rounding in every rounding mode.
fn fpu_sqrt(fpscr: u32, a: u32) -> (u32, u32) {
    let a = fpu_flush(a, fpscr);
    if let Some(n) = fpu_nan_scan(fpscr, &[a]) {
        return n;
    }
    if a & 0x7FFF_FFFF == 0 {
        return (a, 0); // sqrt(+-0) = +-0, exact
    }
    if a >> 31 != 0 {
        return (fpu_dn(0x7FC0_0000, fpscr), FPSCR_IOC);
    }
    if f32_inf(a) {
        return (a, 0);
    }
    let (kept, sticky, exp, rs) = fpu_sqrt_exact(a);
    fpu_pack(kept, sticky, exp, rs, fpscr)
}
/// Normalize a finite nonzero f32 to (sign, unbiased exp, 24-bit mantissa
/// with hidden 1 at bit 23). Subnormals are normalized (FZ flushing is the
/// caller's job); zeros/infs/NaNs must not reach here.
fn fpu_norm(w: u32) -> (u32, i32, u32) {
    let s = w >> 31;
    let e = ((w >> 23) & 0xFF) as i32;
    let f = w & 0x7FFF_FF;
    if e == 0 {
        // Subnormal f x 2^-149, top bit q = 22-sh: exp q-149, mantissa
        // normalized to bit 23 (same pattern as f16_to_f32_bits, tested).
        let sh = f.leading_zeros() - 9; // 23-bit frac in u32
        (s, -127 - sh as i32, ((f << (sh + 1)) & 0x7FFF_FF) | 0x8000_00)
    } else {
        (s, e - 127, f | 0x8000_00)
    }
}
/// Fused acc +/- (a*b): SINGLE rounding (VFPv4 VFMA/VFMS/VFNMA/VFNMS),
/// exact via u128 integer arithmetic — never f64 (which can double-round
/// near f32 rounding boundaries). Negation folded into operand signs up
/// front (exact), so zero-sign rules and directed rounding see final signs.
fn fpu_fma(fpscr: u32, acc: u32, a: u32, b: u32, sub: bool, neg: bool) -> (u32, u32) {
    // ARM: VFMS/VFNMA negate op1 and VFNMA/VFNMS the addend before the
    // fused operation, so a NaN operand propagates with its sign flipped.
    let a = if sub ^ neg { a ^ 0x8000_0000 } else { a };
    let acc = if neg { acc ^ 0x8000_0000 } else { acc };
    let (r, fl) = fpu_fma_core(fpscr, acc, a, b, false);
    // FPMulAdd: a quiet-NaN addend with an inf*0 product still signals
    // Invalid and gives the default NaN (checked on flushed operands).
    let (fa, fb) = (fpu_flush(a, fpscr), fpu_flush(b, fpscr));
    let zero = |w: u32| w & 0x7FFF_FFFF == 0;
    if f32_nan(acc) && !f32_snan(acc) && ((f32_inf(fa) && zero(fb)) || (zero(fa) && f32_inf(fb))) {
        return (0x7FC0_0000, fl | FPSCR_IOC);
    }
    (r, fl)
}
/// acc +/- a*b with one rounding; `sub` is an effective sign (a NaN `a`
/// propagates unchanged, as VSUB requires through fpu_add).
fn fpu_fma_core(fpscr: u32, acc: u32, a: u32, b: u32, sub: bool) -> (u32, u32) {
    let acc = fpu_flush(acc, fpscr);
    let a = fpu_flush(a, fpscr);
    let b = fpu_flush(b, fpscr);
    if let Some(n) = fpu_nan_scan(fpscr, &[acc, a, b]) {
        return n;
    }
    let rmode = fpu_rmode(fpscr);
    // 0 * inf (either order) is invalid even fused.
    if (a & 0x7FFF_FFFF == 0 && f32_inf(b)) || (f32_inf(a) && b & 0x7FFF_FFFF == 0) {
        return (fpu_dn(0x7FC0_0000, fpscr), FPSCR_IOC);
    }
    // Exact-zero-product path (no inf involved): acc +/- 0 is exact.
    if a & 0x7FFF_FFFF == 0 || b & 0x7FFF_FFFF == 0 {
        let ps = (a >> 31) ^ (b >> 31) ^ (sub as u32); // signed term sign
        if acc & 0x7FFF_FFFF == 0 {
            // Exact-zero add on effective signs (negation already folded).
            // Same signs keep the sign; opposite signs give -0 only when
            // rounding toward -inf (IEEE 754 6.3).
            let sa = acc >> 31;
            let zs = if sa == ps { sa } else { (rmode == 2) as u32 };
            return (zs << 31, 0);
        }
        // acc +/- 0: exact, sign of acc, no flags.
        return (acc, 0);
    }
    // Infinity propagation (no zeros reach here).
    let a_inf = f32_inf(a);
    let b_inf = f32_inf(b);
    let acc_inf = f32_inf(acc);
    if a_inf || b_inf {
        let ps = (a >> 31) ^ (b >> 31) ^ (sub as u32);
        if acc_inf {
            if (acc >> 31) != ps {
                return (fpu_dn(0x7FC0_0000, fpscr), FPSCR_IOC);
            }
            return (acc & 0x8000_0000 | 0x7F80_0000, 0);
        }
        return (ps << 31 | 0x7F80_0000, 0);
    }
    if acc_inf {
        return (acc, 0);
    }
    if acc & 0x7FFF_FFFF == 0 {
        // Fused with a zero addend is exactly the correctly-rounded
        // product (single rounding) — and keeps fpu_norm away from zero.
        return fpu_mul_raw(fpscr, a ^ ((sub as u32) << 31), b);
    }
    // All finite nonzero: exact integer accumulation.
    let (sa, ea, ma) = fpu_norm(acc);
    let (s1, e1, m1) = fpu_norm(a);
    let (s2, e2, m2) = fpu_norm(b);
    let sb = s1 ^ s2 ^ (sub as u32); // effective product sign
    let p_exp = e1 + e2;
    let p_mant = m1 as u128 * m2 as u128; // <= 2^48
    // Align to the larger exponent, sticky-shifting the smaller. Scales:
    // p_mant is 48-bit (value x 2^(p_exp-46)); the addend is lifted to the
    // same 46-scale via <<23 (value ma x 2^(ea-23) = (ma<<23) x 2^(ea-46)).
    let shr_sticky = |v: u128, sh: i32| -> (u128, bool) {
        if sh <= 0 {
            (v, false)
        } else if sh >= 128 {
            (0, v != 0)
        } else {
            (v >> sh, (v & ((1u128 << sh) - 1)) != 0)
        }
    };
    // Two guard bits, and the bits shifted out are jammed into the LSB
    // of the shifted operand (not ORed in after the add): an effective
    // subtraction then borrows correctly and rounds the right way.
    let jam = |v: u128, sh: i32| -> u128 {
        let (x, st) = shr_sticky(v << 2, sh);
        x | st as u128
    };
    let (pm, cm, base_exp, sticky0) = if p_exp >= ea {
        (p_mant << 2, jam((ma as u128) << 23, p_exp - ea), p_exp, false)
    } else {
        (jam(p_mant, ea - p_exp), (ma as u128) << 25, ea, false)
    };
    // Add/sub magnitudes (A=acc/cm, B=term/pm, same scale now).
    let (mag, rs) = if sa == sb {
        (pm + cm, sa)
    } else if cm >= pm {
        (cm - pm, sa)
    } else {
        (pm - cm, sb)
    };
    if mag == 0 {
        // Exact cancellation: RNE sign rule on effective signs.
        let zs = match rmode {
            2 => 1,
            0 => sa & sb,
            _ => 0,
        };
        return (zs << 31, 0);
    }
    // Normalize to a 25-bit kept (bit 24 = hidden 1) + rest. kept's value
    // is kept x 2^(E'-46) with kept in [2^24, 2^25), i.e. unbiased exp E'-22.
    let l = 128 - mag.leading_zeros() as i32; // bit length, >= 1
    let (kept, rest, exp) = if l > 25 {
        let drop = (l - 25) as u32;
        (mag >> drop, mag & ((1u128 << drop) - 1), base_exp + drop as i32 - 24)
    } else {
        (mag << (25 - l) as u32, 0, base_exp - (25 - l) - 24)
    };
    let sticky_base = sticky0 || rest != 0;
    fpu_pack(kept, sticky_base, exp, rs, fpscr)
}
/// Round a normalized 25-bit mantissa (bit 24 set) + below-sticky to f32.
///
/// Shared tail for exact single-rounding paths (fused MLA, directed
/// divide/sqrt): `kept` holds 25 significant bits with value
/// kept x 2^(exp-24) (unbiased exp), `sticky` is OR of everything below
/// kept's bit 0. Handles overflow (inf + OFC|IXC), normals (24-bit round
/// + IXC on inexact) and subnormals (via fpu_fma_subnormal).
fn fpu_pack(kept: u128, sticky: bool, exp: i32, rs: u32, fpscr: u32) -> (u32, u32) {
    let rmode = fpu_rmode(fpscr);
    if exp < -126 && fpscr & (1 << 24) != 0 {
        // FZ: a result tiny before rounding is flushed to signed zero with
        // UFC alone (ARM FPRound).
        return (rs << 31, FPSCR_UFC);
    }
    if exp > 127 {
        return fpu_overflow(rs, rmode);
    }
    if exp >= -126 {
        // Round 25 -> 24 bits (guard = bit 0, sticky below).
        let lsb = ((kept & 2) >> 1) as u32;
        let guard = (kept & 1) as u32;
        let up = fpu_round_up((guard << 1) | (sticky as u32), 2, lsb, rmode, rs != 0);
        let mut k = ((kept >> 1) as u32) + if up { 1 } else { 0 };
        let mut e = exp;
        if k == 0x100_0000 {
            k = 0x8000_00;
            e += 1;
        }
        if e > 127 {
            return fpu_overflow(rs, rmode);
        }
        let fl = if guard != 0 || sticky { FPSCR_IXC } else { 0 };
        return (rs << 31 | ((e + 127) as u32) << 23 | (k & 0x7FFF_FF), fl);
    }
    // Subnormal: round kept25 to multiples of 2^-149 (sh = -125-exp >= 2).
    let sh = -125 - exp;
    if sh >= 128 {
        // Nonzero and far below the smallest subnormal: zero, or the
        // smallest subnormal when a directed mode rounds away from zero.
        let away = (rmode == 1 && rs == 0) || (rmode == 2 && rs != 0);
        return (rs << 31 | away as u32, FPSCR_UFC | FPSCR_IXC);
    }
    fpu_fma_subnormal(kept, sticky, rs, rmode, sh as u32)
}
/// Overflow result per RMode: infinities round outward; directed modes
/// clamp to finite max on the bounded side (toward +inf of negative
/// overflow is -max, etc.). OFC|IXC always accompany (overflow is inexact).
fn fpu_overflow(rs: u32, rmode: u32) -> (u32, u32) {
    let inf = rs << 31 | 0x7F80_0000;
    let max = rs << 31 | 0x7F7F_FFFF;
    let r = match rmode {
        0 => inf,
        1 => {
            if rs == 0 {
                inf
            } else {
                max
            }
        }
        2 => {
            if rs == 0 {
                max
            } else {
                inf
            }
        }
        _ => max,
    };
    (r, FPSCR_OFC | FPSCR_IXC)
}
/// Round a normalized 25-bit fused-mantissa (bit 24 set) + below-sticky to
/// an f32 subnormal/zero: units of 2^-149, sh = -125-exp >= 1.
fn fpu_fma_subnormal(kept: u128, sticky_below: bool, rs: u32, rmode: u32, sh: u32) -> (u32, u32) {
    let q = (kept >> sh) as u32;
    let rem = kept & ((1u128 << sh) - 1);
    let guard = ((rem >> (sh - 1)) & 1) as u32;
    let sticky = sticky_below || (rem & ((1u128 << (sh - 1)) - 1)) != 0;
    let up = fpu_round_up((guard << 1) | (sticky as u32), 2, q & 1, rmode, rs != 0);
    let k = q + if up { 1 } else { 0 };
    if k >= 0x80_0000 {
        // Rounded up into the smallest normal.
        return (rs << 31 | 0x0080_0000, FPSCR_UFC | FPSCR_IXC);
    }
    let fl = if guard != 0 || sticky { FPSCR_UFC | FPSCR_IXC } else { 0 };
    (rs << 31 | k, fl)
}
fn fpu_round_int(v: f64, signed: bool, rmode: u32) -> (u32, bool) {
    if v.is_nan() {
        return (0, true);
    }
    let r = match rmode {
        0 => v.round_ties_even(),
        1 => v.ceil(),
        2 => v.floor(),
        4 => v.round(), // ties away from zero (VCVTN forced mode)
        _ => v.trunc(),
    };
    if signed {
        if r < -2147483648.0 || r >= 2147483648.0 {
            return (0, true);
        }
        (r as i64 as u32, false)
    } else {
        if r < 0.0 || r >= 4294967296.0 {
            return (0, true);
        }
        (r as u64 as u32, false)
    }
}
/// FPToFixed for an exactly scaled value: round per `rmode`, saturate to a
/// `size`-bit signed/unsigned integer (IOC on NaN or overflow, IXC when
/// inexact and in range), result extended to 32 bits.
fn fpu_to_fixed(x: f64, signed: bool, size: u32, rmode: u32) -> (u32, u32) {
    if x.is_nan() {
        return (0, FPSCR_IOC);
    }
    let r = match rmode {
        0 => x.round_ties_even(),
        1 => x.ceil(),
        2 => x.floor(),
        _ => x.trunc(),
    };
    let (lo, hi) = if signed {
        (-(2f64.powi(size as i32 - 1)), 2f64.powi(size as i32 - 1) - 1.0)
    } else {
        (0.0, 2f64.powi(size as i32) - 1.0)
    };
    let (v, fl) = if r < lo {
        (lo, FPSCR_IOC)
    } else if r > hi {
        (hi, FPSCR_IOC)
    } else {
        (r, if r != x { FPSCR_IXC } else { 0 })
    };
    let bits = if signed { v as i64 as u32 } else { v as u64 as u32 };
    let bits = match (size, signed) {
        (16, true) => bits as u16 as i16 as i32 as u32,
        (16, false) => bits & 0xFFFF,
        _ => bits,
    };
    (bits, fl)
}
/// Integer square root (floor) for u128 via Newton iteration from a
/// power-of-two overestimate. Used by exact directed sqrt.
fn isqrt_u128(n: u128) -> u128 {
    if n == 0 {
        return 0;
    }
    let mut x = 1u128 << ((128 - n.leading_zeros() + 1) / 2);
    loop {
        let y = (x + n / x) >> 1;
        if y >= x {
            return x;
        }
        x = y;
    }
}
/// Exact directed division core: finite nonzero a/b (already flushed) into
/// the shared pack form — (kept25 with bit 24 set, below-sticky, unbiased
/// exp for kept x 2^(exp-24)). Long division to 27 quotient bits makes the
/// rounding decision exact (no f64 anywhere).
fn fpu_div_exact(a: u32, b: u32) -> (u128, bool, i32, u32) {
    let (sa, ea, ma) = fpu_norm(a);
    let (sb, eb, mb) = fpu_norm(b);
    let rs = sa ^ sb;
    // Q = (ma<<26)/mb lies in (2^25, 2^27); value = Q x 2^(ea-eb-26).
    // (ma/mb in (0.5, 2): ma >= 2^23 > mb/2 and ma < 2*mb always hold.)
    let num = (ma as u128) << 26;
    let q = num / mb as u128;
    let r = num % mb as u128;
    // Normalize to 25 bits (see fpu_pack contract).
    let (kept, rest, exp) = if q >= (1u128 << 26) {
        (q >> 2, q & 3, ea - eb)
    } else {
        (q >> 1, q & 1, ea - eb - 1)
    };
    (kept, rest != 0 || r != 0, exp, rs)
}
/// Exact directed square-root core: finite positive nonzero w (already
/// flushed; caller handles zero/sign/NaN) into the shared pack form.
/// Digit-recurrence via integer sqrt makes rounding exact.
fn fpu_sqrt_exact(w: u32) -> (u128, bool, i32, u32) {
    let (s, e, m) = fpu_norm(w); // value = m x 2^(e-23), m 24-bit
    // Even-ize the exponent so F is integral: value = M x 2^(2F) with
    // M in [2^23, 2^25). (Only even numerators are halved — Rust `/`
    // truncates, so the parity branch matters, not just the value.)
    let (mm, f) = if (e - 23) & 1 != 0 {
        ((m as u128) << 1, (e - 24) / 2)
    } else {
        (m as u128, (e - 23) / 2)
    };
    // S = floor(sqrt(M) x 2^26) lies in [2^37, 2^39).
    let big = mm << 52; // < 2^77, no overflow
    let sq = isqrt_u128(big);
    // kept25 needs bit 24 set: shift 14 if S >= 2^38 else 13.
    let (kept, sh) = if sq >= (1u128 << 38) { (sq >> 14, 14u32) } else { (sq >> 13, 13u32) };
    let rem = sq & ((1u128 << sh) - 1);
    let sticky = rem != 0 || sq * sq != big;
    // result = kept x 2^(F+sh-26) = kept x 2^(exp-24).
    (kept, sticky, f + sh as i32 - 2, s)
}
/// Round an exact f64 to f32 per RMode (int->float and fixed->float need
/// this; plain `as` is RNE-only). Returns (bits, inexact).
fn fpu_round_f32(v: f64, rmode: u32) -> (u32, bool) {
    let r = v as f32; // RNE
    if rmode == 0 || (r as f64) == v {
        return (r.to_bits(), (r as f64) != v);
    }
    let adj = match rmode {
        1 => (r as f64) < v,
        2 => (r as f64) > v,
        _ => {
            if v > 0.0 {
                (r as f64) > v
            } else {
                (r as f64) < v
            }
        }
    };
    if !adj {
        return (r.to_bits(), true);
    }
    let r2 = match rmode {
        1 => r.next_up(),
        2 => r.next_down(),
        _ => {
            if v > 0.0 {
                r.next_down()
            } else {
                r.next_up()
            }
        }
    };
    (r2.to_bits(), true)
}
/// f16 (bits) -> f32 (bits), exact widening (NaN payload preserved).
/// `ahp`: FPSCR.AHP alternative half precision, where exponent 31 is an
/// ordinary normal exponent (no infinities or NaNs).
fn f16_to_f32_bits(h: u16, ahp: bool) -> u32 {
    let s = ((h >> 15) & 1) as u32;
    let e = ((h >> 10) & 0x1F) as u32;
    let f = (h & 0x3FF) as u32;
    match e {
        31 if !ahp => {
            if f == 0 {
                (s << 31) | 0x7F800000
            } else {
                // QNaN passes; SNaN (bit9 clear) is quieted (caller sets IOC).
                (s << 31) | 0x7F800000 | (f << 13) | if f & 0x200 == 0 { 0x0040_0000 } else { 0 }
            }
        }
        0 => {
            if f == 0 {
                s << 31
            } else {
                // Normalize the subnormal: f x 2^-24 with top bit p = 9-sh
                // -> 1.xxx x 2^(p-24), exp 103+p.
                let sh = f.leading_zeros() - 22; // 10-bit frac in u32
                let e32 = 112 - sh as i32;
                let m32 = (f << (sh + 1)) & 0x3FF;
                (s << 31) | ((e32 as u32) << 23) | (m32 << 13)
            }
        }
        _ => (s << 31) | ((e + 112) << 23) | (f << 13),
    }
}
/// Round-to-nearest-or-directed helper over dropped bits.
/// `kept` = value after shifting out `drop` bits, `rest` = dropped bits,
/// `lsb` = kept bit 0. Returns whether to round up (magnitude).
fn fpu_round_up(rest: u32, drop: u32, lsb: u32, rmode: u32, neg: bool) -> bool {
    if rest == 0 {
        return false;
    }
    match rmode {
        0 => {
            let guard = (rest >> (drop - 1)) & 1;
            let sticky = rest & ((1 << (drop - 1)) - 1);
            guard == 1 && (sticky != 0 || lsb == 1)
        }
        1 => !neg,
        2 => neg,
        _ => false,
    }
}
/// f32 (bits) -> f16 (bits) per RMode. Returns (half, flags). With `ahp`
/// (FPSCR.AHP) the format has no infinities or NaNs: NaN -> +-0 and IOC,
/// infinity and overflow -> +-0x7FFF and IOC, exponent 31 is normal.
/// FZ does not apply to half-precision results (ARMv7 FPRound, N == 16).
fn f32_to_f16_bits(w: u32, rmode: u32, ahp: bool) -> (u16, u32) {
    let s = w >> 31;
    let neg = s != 0;
    let e = ((w >> 23) & 0xFF) as i32;
    let f = w & 0x7FFF_FF;
    if e == 0xFF {
        if ahp {
            // NaN -> zero of the same sign (as QEMU and the v8 FPConvert).
            return if f == 0 { ((s << 15 | 0x7FFF) as u16, FPSCR_IOC) } else { ((s << 15) as u16, FPSCR_IOC) };
        }
        if f == 0 {
            return ((s << 15 | 0x7C00) as u16, 0); // inf exact, no flag
        }
        let mut h = 0x7E00 | ((f >> 13) as u16 & 0x3FF);
        if f & 0x0040_0000 == 0 {
            h |= 0x0200; // quiet an SNaN (caller sets IOC)
        }
        if h & 0x3FF == 0 {
            h |= 1; // payload must stay nonzero (still NaN)
        }
        return ((s << 15) as u16 | h, 0);
    }
    // Overflow: per RMode infinity or the largest finite value; AHP
    // saturates with IOC instead.
    let overflow = || -> (u16, u32) {
        if ahp {
            return ((s << 15 | 0x7FFF) as u16, FPSCR_IOC);
        }
        let to_inf = match rmode {
            0 => true,
            1 => !neg,
            2 => neg,
            _ => false,
        };
        ((s << 15 | if to_inf { 0x7C00 } else { 0x7BFF }) as u16, FPSCR_OFC | FPSCR_IXC)
    };
    let max_exp = if ahp { 31 } else { 30 };
    // Normalized (exp, 24-bit mantissa with hidden 1).
    let (exp, mant): (i32, u32) = if e == 0 {
        if f == 0 {
            return ((s << 15) as u16, 0);
        }
        // f32 subnormal f x 2^-149, top bit q = 22-sh -> exp q-149.
        let sh = f.leading_zeros() - 9; // 23-bit frac in u32
        (-127 - sh as i32, ((f << sh) & 0x7FFF_FF) | 0x8000_00)
    } else {
        (e - 127, f | 0x8000_00)
    };
    let h_exp = exp + 15;
    if h_exp > max_exp {
        return overflow();
    }
    if h_exp <= 0 {
        // Subnormal (or zero): total dropped bits = 14 - h_exp.
        let drop = (14 - h_exp) as u32;
        if drop >= 32 {
            // Far below the smallest subnormal: zero, or the smallest
            // subnormal when a directed mode rounds away from zero.
            let away = (rmode == 1 && !neg) || (rmode == 2 && neg);
            return ((s << 15 | away as u32) as u16, FPSCR_UFC | FPSCR_IXC);
        }
        let kept = mant >> drop;
        let rest = mant & ((1 << drop) - 1);
        let up = fpu_round_up(rest, drop, kept & 1, rmode, neg);
        let k = kept + if up { 1 } else { 0 };
        if k >= 0x400 {
            // Rounded up into the smallest normal.
            return ((s << 15 | 0x0400) as u16, FPSCR_UFC | FPSCR_IXC);
        }
        let fl = if rest != 0 { FPSCR_UFC | FPSCR_IXC } else { 0 };
        return ((s << 15 | k) as u16, fl);
    }
    // Normal: drop 13 bits (23 -> 10).
    let kept = mant >> 13;
    let rest = mant & 0x1FFF;
    let up = fpu_round_up(rest, 13, kept & 1, rmode, neg);
    let k = kept + if up { 1 } else { 0 };
    if k >= 0x800 {
        // Mantissa overflow carries into the exponent.
        if h_exp + 1 > max_exp {
            return overflow();
        }
        return ((s << 15 | (((h_exp + 1) as u32) << 10)) as u16, if rest != 0 { FPSCR_IXC } else { 0 });
    }
    ((s << 15 | ((h_exp as u32) << 10) | (k & 0x3FF)) as u16, if rest != 0 { FPSCR_IXC } else { 0 })
}
// ---- VFP double-precision (fpv5, sz=1) exact integer cores ----
// NO f64 arithmetic anywhere below (the SP double-rounding ban,
 // generalized): every DP result is an exact integer significand plus a
// positive sticky (< 1 ulp at the significand's scale) rounded ONCE by
// `pack_exact` to the target precision. Invariant for pack inputs with
// sticky=true: the significand's bit length exceeds the target precision
// (all callers keep a >=55-bit window below the leading bit when they
// truncate), so guard/sticky comparisons against the half-way point are
// exact (rest is an integer count of significand ulps; sticky adds <1).
struct FmtP {
    p: u32,      // significand bits incl. hidden
    emin: i32,   // min normal exponent (unbiased)
    emax: i32,   // max normal exponent
    ebits: u32,  // exponent field width
}
const FMT_DP: FmtP = FmtP { p: 53, emin: -1022, emax: 1023, ebits: 11 };
const FMT_SP: FmtP = FmtP { p: 24, emin: -126, emax: 127, ebits: 8 };

#[inline]
fn dp_round_up(frac_pos: bool, gt_half: bool, eq_half: bool, lsb: u32, rmode: u32, neg: bool) -> bool {
    if !frac_pos {
        return false;
    }
    match rmode {
        0 => gt_half || (eq_half && lsb == 1),
        1 => !neg,
        2 => neg,
        4 => gt_half || eq_half, // ties away (magnitude up; sign outside)
        _ => false,
    }
}
fn pack_overflow(sign: u32, rmode: u32, fmt: &FmtP) -> (u64, u32) {
    let inf_exp = ((1u64 << fmt.ebits) - 1) << (fmt.p - 1);
    let inf = (sign as u64) << 63 | inf_exp;
    let maxf = (sign as u64) << 63 | (inf_exp - (1u64 << (fmt.p - 1))) | ((1u64 << (fmt.p - 1)) - 1);
    let r = match rmode {
        0 => inf,
        1 => if sign == 0 { inf } else { maxf },
        2 => if sign == 0 { maxf } else { inf },
        _ => maxf,
    };
    (r, FPSCR_OFC | FPSCR_IXC)
}
/// Round exact value `mag x 2^scale (+ delta, 0<=delta<2^scale iff
/// sticky)` to `fmt`. Returns (bits-in-u64 (low 32 for SP fmt), flags).
/// Handles normals, subnormals (UFC|IXC when inexact), overflow
/// (per-RMode clamp via pack_overflow) and carries into the next binade.
fn pack_exact(sign: u32, mag: u128, scale: i32, sticky: bool, rmode: u32, fmt: &FmtP) -> (u64, u32) {
    let sbit = (sign as u64) << 63;
    if mag == 0 {
        // Zero (sticky-only callers are excluded by construction: a true
        // tiny nonzero is carried by a nonzero significand instead).
        return (sbit, if sticky { FPSCR_UFC | FPSCR_IXC } else { 0 });
    }
    let p = fmt.p as i32;
    let bias = (1i32 << (fmt.ebits - 1)) - 1;
    let l = 128 - mag.leading_zeros() as i32;
    let e = scale + l - 1; // floor(log2(value)) ignoring delta (<1ulp)
    if e > fmt.emax {
        return pack_overflow(sign, rmode, fmt);
    }
    if e >= fmt.emin {
        // Normal: round l-bit significand to p bits.
        let drop = l - p;
        let (kept, frac_pos, gt, eq) = if drop > 0 {
            let d = drop as u32;
            let kept = mag >> d;
            let rest = mag & ((1u128 << d) - 1);
            let half = 1u128 << (d - 1);
            (
                kept,
                rest != 0 || sticky,
                rest > half || (rest == half && sticky),
                rest == half && !sticky,
            )
        } else {
            // Exact significand widening (sticky unreachable here by the
            // caller invariant above; kept exact for sticky=false).
            (mag << (-drop) as u32, sticky, false, false)
        };
        let up = dp_round_up(frac_pos, gt, eq, (kept & 1) as u32, rmode, sign != 0);
        let mut k: u128 = kept + up as u128;
        let mut ee = e;
        if k == (1u128 << fmt.p) {
            k >>= 1;
            ee += 1;
        }
        if ee > fmt.emax {
            return pack_overflow(sign, rmode, fmt);
        }
        let bits = sbit
            | (((ee + bias) as u64) << (fmt.p - 1))
            | ((k as u64) & ((1u64 << (fmt.p - 1)) - 1));
        return (bits, if frac_pos { FPSCR_IXC } else { 0 });
    }
    // Subnormal (or zero): units of 2^(emin-(p-1)).
    let ulp_exp = fmt.emin - (p - 1);
    let uexp = scale - ulp_exp; // value_units = mag x 2^uexp
    let (q0, frac_pos, gt, eq): (u128, bool, bool, bool) = if uexp >= 0 {
        // Exact (uexp<128 bounded by e<emin => units < 2^(p-1)).
        (mag << uexp as u32, false, false, false)
    } else {
        let drop = (-uexp) as u32;
        if drop >= 128 {
            (0, true, false, false)
        } else {
            let q = mag >> drop;
            let rest = mag & ((1u128 << drop) - 1);
            let half = 1u128 << (drop - 1);
            (q, rest != 0 || sticky, rest > half || (rest == half && sticky), rest == half && !sticky)
        }
    };
    let up = dp_round_up(frac_pos, gt, eq, (q0 & 1) as u32, rmode, sign != 0);
    let k = q0 + up as u128;
    let fl = if frac_pos { FPSCR_UFC | FPSCR_IXC } else { 0 };
    if k >= (1u128 << (fmt.p - 1)) {
        // Rounded up into the smallest normal.
        return (sbit | (1u64 << (fmt.p - 1)), fl);
    }
    (sbit | k as u64, fl)
}
#[inline]
fn dp_subn(w: u64) -> bool {
    (w >> 52) & 0x7FF == 0 && w & 0x000F_FFFF_FFFF_FFFF != 0
}
#[inline]
fn dp_nan(w: u64) -> bool {
    (w >> 52) & 0x7FF == 0x7FF && w & 0x000F_FFFF_FFFF_FFFF != 0
}
#[inline]
fn dp_snan(w: u64) -> bool {
    dp_nan(w) && (w >> 51) & 1 == 0
}
#[inline]
fn dp_inf(w: u64) -> bool {
    w & 0x7FFF_FFFF_FFFF_FFFF == 0x7FF0_0000_0000_0000
}
#[inline]
fn dp_flush(w: u64, fpscr: u32) -> u64 {
    if fpscr & (1 << 24) != 0 && dp_subn(w) {
        FPU_IDC.with(|c| c.set(true));
        w & 0x8000_0000_0000_0000
    } else {
        w
    }
}
#[inline]
fn dp_dn(w: u64, fpscr: u32) -> u64 {
    if fpscr & (1 << 25) != 0 && dp_nan(w) {
        0x7FF8_0000_0000_0000
    } else {
        w
    }
}
fn dp_nan_scan(fpscr: u32, ops: &[u64]) -> Option<(u64, u32)> {
    let mut qnan: Option<u64> = None;
    for &o in ops {
        if dp_snan(o) {
            let r = if fpscr & (1 << 25) != 0 { 0x7FF8_0000_0000_0000 } else { o | (1u64 << 51) };
            return Some((r, FPSCR_IOC));
        }
        if qnan.is_none() && dp_nan(o) {
            qnan = Some(o);
        }
    }
    qnan.map(|q| (dp_dn(q, fpscr), 0))
}
/// Normalize finite nonzero DP to (sign, unbiased exp, 53-bit mantissa
/// with hidden bit at 52): value = m x 2^(e-52).
fn dp_norm(w: u64) -> (u32, i32, u64) {
    let s = (w >> 63) as u32;
    let ef = ((w >> 52) & 0x7FF) as i32;
    let f = w & 0x000F_FFFF_FFFF_FFFF;
    if ef == 0 {
        let sh = (52 - (63 - f.leading_zeros())) as i32;
        (s, -1022 - sh, f << sh)
    } else {
        (s, ef - 1023, f | (1u64 << 52))
    }
}
#[inline]
fn shr_sticky128(v: u128, sh: i32) -> (u128, bool) {
    if sh <= 0 {
        (v, false)
    } else if sh >= 128 {
        (0, v != 0)
    } else {
        (v >> sh, (v & ((1u128 << sh) - 1)) != 0)
    }
}
#[inline]
fn dp_zero_result(sa: u32, sb_eff: u32, rmode: u32) -> u32 {
    match rmode {
        2 => 1,
        0 => sa & sb_eff,
        _ => 0,
    }
}
/// DP add/sub (sub flips b's effective sign). Exact: 64-bit window below
/// the larger operand (117-bit significand in u128) + positive sticky.
fn dp_addsub(fpscr: u32, a0: u64, b0: u64, sub: bool) -> (u64, u32) {
    let a = dp_flush(a0, fpscr);
    let b = dp_flush(b0, fpscr);
    if let Some(n) = dp_nan_scan(fpscr, &[a, b]) {
        return n;
    }
    let rmode = fpu_rmode(fpscr);
    let sa = (a >> 63) as u32;
    let sb_eff = ((b >> 63) as u32) ^ (sub as u32);
    let beff = if sub { b ^ (1u64 << 63) } else { b };
    if dp_inf(a) || dp_inf(beff) {
        if dp_inf(a) && dp_inf(beff) && sa != sb_eff {
            return (dp_dn(0x7FF8_0000_0000_0000, fpscr), FPSCR_IOC);
        }
        let s = if dp_inf(a) { sa } else { sb_eff };
        return ((s as u64) << 63 | 0x7FF0_0000_0000_0000, 0);
    }
    let az = a & 0x7FFF_FFFF_FFFF_FFFF == 0;
    let bz = beff & 0x7FFF_FFFF_FFFF_FFFF == 0;
    if az && bz {
        return ((dp_zero_result(sa, sb_eff, rmode) as u64) << 63, 0);
    }
    if az {
        return (beff, 0);
    }
    if bz {
        return (a, 0);
    }
    let (gsa, ea, ma) = dp_norm(a);
    let (gsb, eb, mb) = dp_norm(beff);
    let _ = (gsa, gsb);
    // Dominant operand first (same-sign sums are order-free).
    let (big_e, big_m, big_s, small_e, small_m, small_s) = if ea > eb || (ea == eb && ma >= mb) {
        (ea, ma, sa, eb, mb, sb_eff)
    } else {
        (eb, mb, sb_eff, ea, ma, sa)
    };
    let scale = big_e - 52 - 64;
    let big_wide = (big_m as u128) << 64;
    let (small_trunc, small_sticky) = shr_sticky128((small_m as u128) << 64, big_e - small_e);
    if sa == sb_eff {
        pack_exact(sa, big_wide + small_trunc, scale, small_sticky, rmode, &FMT_DP)
    } else {
        let mag_trunc = big_wide - small_trunc;
        if mag_trunc == 0 {
            // Exact cancellation (sticky cannot occur here: equal
            // magnitudes imply a small exponent gap, hence no truncation).
            return ((dp_zero_result(sa, sb_eff, rmode) as u64) << 63, 0);
        }
        // True magnitude = mag_trunc - delta; floor form: (mag_trunc-1)
        // plus a positive sticky of (1 ulp - delta).
        let (mag, sticky) = if small_sticky { (mag_trunc - 1, true) } else { (mag_trunc, false) };
        pack_exact(big_s, mag, scale, sticky, rmode, &FMT_DP)
    }
}
/// DP multiply (neg flips a's sign up front — exact).
fn dp_mul(fpscr: u32, a0: u64, b0: u64, neg: bool) -> (u64, u32) {
    let a = dp_flush(a0, fpscr);
    let b = dp_flush(b0, fpscr);
    let a = if neg { a ^ (1u64 << 63) } else { a };
    if let Some(n) = dp_nan_scan(fpscr, &[a, b]) {
        return n;
    }
    let sa = (a >> 63) as u32;
    let sb = (b >> 63) as u32;
    let rs = sa ^ sb;
    let az = a & 0x7FFF_FFFF_FFFF_FFFF == 0;
    let bz = b & 0x7FFF_FFFF_FFFF_FFFF == 0;
    if dp_inf(a) || dp_inf(b) {
        if az || bz {
            return (dp_dn(0x7FF8_0000_0000_0000, fpscr), FPSCR_IOC);
        }
        return ((rs as u64) << 63 | 0x7FF0_0000_0000_0000, 0);
    }
    if az || bz {
        return ((rs as u64) << 63, 0);
    }
    let (_, ea, ma) = dp_norm(a);
    let (_, eb, mb) = dp_norm(b);
    let mag = ma as u128 * mb as u128;
    pack_exact(rs, mag, ea + eb - 104, false, fpu_rmode(fpscr), &FMT_DP)
}
/// DP divide: scaled long division to 60-61 quotient bits + remainder
/// sticky (exact for every rounding mode).
fn dp_div(fpscr: u32, a0: u64, b0: u64) -> (u64, u32) {
    let a = dp_flush(a0, fpscr);
    let b = dp_flush(b0, fpscr);
    if let Some(n) = dp_nan_scan(fpscr, &[a, b]) {
        return n;
    }
    let sa = (a >> 63) as u32;
    let sb = (b >> 63) as u32;
    let rs = sa ^ sb;
    let az = a & 0x7FFF_FFFF_FFFF_FFFF == 0;
    let bz = b & 0x7FFF_FFFF_FFFF_FFFF == 0;
    if bz {
        if az {
            return (dp_dn(0x7FF8_0000_0000_0000, fpscr), FPSCR_IOC);
        }
        return ((rs as u64) << 63 | 0x7FF0_0000_0000_0000, FPSCR_DZC);
    }
    if dp_inf(a) && dp_inf(b) {
        return (dp_dn(0x7FF8_0000_0000_0000, fpscr), FPSCR_IOC);
    }
    if dp_inf(a) {
        return ((rs as u64) << 63 | 0x7FF0_0000_0000_0000, 0);
    }
    if dp_inf(b) {
        let fl = if az { 0 } else { FPSCR_UFC | FPSCR_IXC };
        return ((rs as u64) << 63, fl);
    }
    if az {
        return ((rs as u64) << 63, 0);
    }
    let (_, ea, ma) = dp_norm(a);
    let (_, eb, mb) = dp_norm(b);
    let num = (ma as u128) << 60;
    let q = num / mb as u128;
    let sticky = num % mb as u128 != 0;
    pack_exact(rs, q, ea - eb - 60, sticky, fpu_rmode(fpscr), &FMT_DP)
}
/// DP square root: scaled integer sqrt (55 quotient bits) + exactness
/// sticky (S*S != scaled), single rounding for every RMode.
fn dp_sqrt(fpscr: u32, a0: u64) -> (u64, u32) {
    let a = dp_flush(a0, fpscr);
    if let Some(n) = dp_nan_scan(fpscr, &[a]) {
        return n;
    }
    let s = (a >> 63) as u32;
    let az = a & 0x7FFF_FFFF_FFFF_FFFF == 0;
    if s == 1 && !az {
        return (dp_dn(0x7FF8_0000_0000_0000, fpscr), FPSCR_IOC);
    }
    if az {
        return (a, 0);
    }
    if dp_inf(a) {
        return (a, 0);
    }
    let (_, e, m) = dp_norm(a); // value = m x 2^(e-52)
    let (mm, f) = if (e - 52) & 1 != 0 {
        ((m as u128) << 1, (e - 53) / 2)
    } else {
        (m as u128, (e - 52) / 2)
    };
    let scaled = mm << 56; // < 2^110
    let sq = isqrt_u128(scaled); // floor(sqrt(mm) x 2^28), 55 bits
    let sticky = sq * sq != scaled;
    pack_exact(s, sq, f - 28, sticky, fpu_rmode(fpscr), &FMT_DP)
}
/// DP unfused accumulate: acc +/- (a*b) with separate roundings (never
/// fused); negation folded into operand signs up front (exact).
fn dp_mla(fpscr: u32, acc0: u64, a0: u64, b0: u64, sub: bool, neg: bool) -> (u64, u32) {
    let (acc, a) = if neg { (acc0 ^ (1u64 << 63), a0 ^ (1u64 << 63)) } else { (acc0, a0) };
    let (p, f1) = dp_mul(fpscr, a, b0, false);
    let (r, f2) = dp_addsub(fpscr, acc, p, sub);
    (dp_dn(r, fpscr), f1 | f2)
}
/// DP fused acc +/- (a*b): SINGLE rounding, exact u128 accumulation
/// (106-bit product + aligned addend, sticky-shifted smaller term in
/// floor form). Negation folded into signs up front.
fn dp_fma(fpscr: u32, acc0: u64, a0: u64, b0: u64, sub: bool, neg: bool) -> (u64, u32) {
    let (acc0, a0) = if neg { (acc0 ^ (1u64 << 63), a0 ^ (1u64 << 63)) } else { (acc0, a0) };
    let acc = dp_flush(acc0, fpscr);
    let a = dp_flush(a0, fpscr);
    let b = dp_flush(b0, fpscr);
    if let Some(n) = dp_nan_scan(fpscr, &[acc, a, b]) {
        return n;
    }
    let rmode = fpu_rmode(fpscr);
    let az = a & 0x7FFF_FFFF_FFFF_FFFF == 0;
    let bz = b & 0x7FFF_FFFF_FFFF_FFFF == 0;
    if (az && dp_inf(b)) || (dp_inf(a) && bz) {
        return (dp_dn(0x7FF8_0000_0000_0000, fpscr), FPSCR_IOC);
    }
    let sa = (acc >> 63) as u32;
    let ps = ((a >> 63) as u32) ^ ((b >> 63) as u32) ^ (sub as u32);
    if az || bz {
        if acc & 0x7FFF_FFFF_FFFF_FFFF == 0 {
            return ((dp_zero_result(sa, ps, rmode) as u64) << 63, 0);
        }
        return (acc, 0);
    }
    if dp_inf(a) || dp_inf(b) {
        if dp_inf(acc) {
            if sa != ps {
                return (dp_dn(0x7FF8_0000_0000_0000, fpscr), FPSCR_IOC);
            }
            return (acc, 0);
        }
        return ((ps as u64) << 63 | 0x7FF0_0000_0000_0000, 0);
    }
    if dp_inf(acc) {
        return (acc, 0);
    }
    if acc & 0x7FFF_FFFF_FFFF_FFFF == 0 {
        return dp_mul(fpscr, a, b, sub);
    }
    let (_, ea, ma) = dp_norm(acc);
    let (_, e1, m1) = dp_norm(a);
    let (_, e2, m2) = dp_norm(b);
    let sb = ps;
    let p_exp = e1 + e2;
    let pmant = m1 as u128 * m2 as u128; // value pmant x 2^(p_exp-104)
    // Common scale base_e-106: product lifted <<2, addend lifted <<54,
    // smaller term sticky-shifted to the common exponent.
    let (pm, cm, base_e, sticky0) = if p_exp >= ea {
        let (c, st) = shr_sticky128((ma as u128) << 54, p_exp - ea);
        (pmant << 2, c, p_exp, st)
    } else {
        let (p, st) = shr_sticky128(pmant << 2, ea - p_exp);
        (p, (ma as u128) << 54, ea, st)
    };
    let scale = base_e - 106;
    if sa == sb {
        pack_exact(sa, pm + cm, scale, sticky0, rmode, &FMT_DP)
    } else {
        let (mag_trunc, rs) = if cm >= pm { (cm - pm, sa) } else { (pm - cm, sb) };
        if mag_trunc == 0 {
            return ((dp_zero_result(sa, sb, rmode) as u64) << 63, 0);
        }
        let (mag, sticky) = if sticky0 { (mag_trunc - 1, true) } else { (mag_trunc, false) };
        pack_exact(rs, mag, scale, sticky, rmode, &FMT_DP)
    }
}
/// int32 -> DP (exact: |x| < 2^53; RMode cannot bite).
fn dp_from_int(iv: u32, signed: bool) -> u64 {
    let (sign, mag) = if signed && (iv as i32) < 0 {
        (1u32, (iv as i32).unsigned_abs() as u128)
    } else {
        (0u32, iv as u128)
    };
    pack_exact(sign, mag, 0, false, 0, &FMT_DP).0
}
/// DP -> int with `extra` extra fractional scale bits (fixed-point
/// to-fixed uses extra=N; plain vcvt uses 0). Exact integer rounding
/// per RMode; saturate + IOC on NaN/invalid/overflow (SP vcvt shape).
fn dp_to_int(w0: u64, fpscr: u32, signed: bool, extra: i32) -> (u32, u32) {
    dp_to_int_r(w0, fpscr, signed, extra, fpu_rmode(fpscr))
}
fn dp_to_int_r(w0: u64, fpscr: u32, signed: bool, extra: i32, rmode: u32) -> (u32, u32) {
    let w = dp_flush(w0, fpscr);
    if dp_nan(w) {
        return (0, FPSCR_IOC);
    }
    let s = (w >> 63) as u32;
    let sat_pos = if signed { 0x7FFF_FFFF } else { 0xFFFF_FFFF };
    let sat_neg = if signed { 0x8000_0000 } else { 0 };
    if dp_inf(w) {
        return (if s == 0 { sat_pos } else { sat_neg }, FPSCR_IOC);
    }
    if w & 0x7FFF_FFFF_FFFF_FFFF == 0 {
        return (0, 0);
    }
    let (_, e, m) = dp_norm(w); // value = m x 2^(e-52+extra)
    let shift = e - 52 + extra;
    let (q0, frac_pos, gt, eq, huge): (u128, bool, bool, bool, bool) = if shift >= 0 {
        if shift >= 128 {
            (0, false, false, false, true)
        } else {
            ((m as u128) << shift, false, false, false, false)
        }
    } else {
        let drop = (-shift) as u32;
        if drop >= 64 {
            (0, m != 0, false, false, false)
        } else {
            let q = (m >> drop) as u128;
            let rest = m & ((1u64 << drop) - 1);
            let half = 1u64 << (drop - 1);
            (q, rest != 0, rest > half, rest == half, false)
        }
    };
    let up = !huge && dp_round_up(frac_pos, gt, eq, (q0 & 1) as u32, rmode, s != 0);
    let mag = q0 + up as u128;
    if huge || (signed && s == 0 && mag > 0x7FFF_FFFF) || (signed && s == 1 && mag > 0x8000_0000) {
        return (if s == 0 { sat_pos } else { sat_neg }, FPSCR_IOC);
    }
    if !signed && s == 1 && mag > 0 {
        return (0, FPSCR_IOC);
    }
    if !signed && s == 0 && mag > 0xFFFF_FFFF {
        return (sat_pos, FPSCR_IOC);
    }
    let bits = if s == 1 {
        ((-(mag as i128)) as u32)
    } else {
        mag as u32
    };
    (bits, if frac_pos { FPSCR_IXC } else { 0 })
}
/// f32 -> DP widening (exact). Source flushed first (FZ); SNaN quieted
/// + IOC; DN canonicalizes NaNs.
fn f32_to_dp(w0: u32, fpscr: u32) -> (u64, u32) {
    let w = fpu_flush(w0, fpscr);
    if f32_nan(w) {
        let frac = (w & 0x007F_FFFF) as u64;
        let mut r = ((w >> 31) as u64) << 63 | 0x7FF0_0000_0000_0000 | (frac << 29);
        let mut fl = 0;
        if f32_snan(w) {
            r |= 1u64 << 51;
            fl = FPSCR_IOC;
        }
        return (dp_dn(r, fpscr), fl);
    }
    if f32_inf(w) {
        return (((w >> 31) as u64) << 63 | 0x7FF0_0000_0000_0000, 0);
    }
    if w & 0x7FFF_FFFF == 0 {
        return (((w >> 31) as u64) << 63, 0);
    }
    let (s, e, m) = fpu_norm(w);
    (pack_exact(s, m as u128, e - 23, false, 0, &FMT_DP).0, 0)
}
/// DP -> f32 narrowing (single exact rounding via the shared pack).
fn dp_to_f32(w0: u64, fpscr: u32) -> (u32, u32) {
    let w = dp_flush(w0, fpscr);
    if dp_nan(w) {
        let frac52 = w & 0x000F_FFFF_FFFF_FFFF;
        let mut frac24 = (frac52 >> 29) as u32;
        if frac24 == 0 {
            frac24 = 1; // payload must stay nonzero (still NaN)
        }
        let mut r = ((w >> 63) as u32) << 31 | 0x7F80_0000 | frac24;
        let mut fl = 0;
        if dp_snan(w) {
            r |= 0x0040_0000;
            fl = FPSCR_IOC;
        }
        return (fpu_dn(r, fpscr), fl);
    }
    if dp_inf(w) {
        return (((w >> 63) as u32) << 31 | 0x7F80_0000, 0);
    }
    if w & 0x7FFF_FFFF_FFFF_FFFF == 0 {
        return (((w >> 63) as u32) << 31, 0);
    }
    let (s, e, m) = dp_norm(w);
    let (bits, fl) = pack_exact(s, m as u128, e - 52, false, fpu_rmode(fpscr), &FMT_SP);
    // pack_exact puts the sign at bit 63 (DP layout); the SP result
    // must carry it at bit 31 (latent scalar vcvt.f32.f64 sign loss).
    ((bits & 0x7FFF_FFFF) as u32 | (s << 31), fl)
}
/// VFPExpandImm for 64-bit (GAS-pinned, docs/encodings/fpdp.s:
/// 0x70->1.0, 0x00->2.0, 0xE0->-0.5, 0x1B->6.75): exponent field is
/// ~b : b(by 8) : c : d with b=imm8[6], c=imm8[5], d=imm8[4].
#[inline]
fn vfp_expand_imm64(imm8: u32) -> u64 {
    let b = (imm8 >> 6) & 1;
    let exp: u64 = (((b ^ 1) << 10) | (b * 0x3FC) | (((imm8 >> 5) & 1) << 1) | ((imm8 >> 4) & 1)) as u64;
    (((imm8 >> 7) & 1) as u64) << 63 | exp << 52 | ((imm8 & 0xF) as u64) << 48
}
/// Register read with Thumb PC semantics: reads of R15 see `(pc+4)&!3`.

#[inline]
fn rr(c: &Cpu, n: usize, pc: u32) -> u32 {
    if n == 15 { (pc + 4) & !3 } else { c.regs.r[n] }
}
#[inline]
fn adv(c: &mut Cpu, pc: u32, l: u32) {
    c.regs.r[15] = pc.wrapping_add(l) | 1;
}
fn fault(c: &mut Cpu, _sys: &WasmSystem, _mem: &mut FlatMemory, pc: u32, op1: u16, op2: u16, l: u8) -> bool {
    c.fault = Some(super::CpuFault { pc, op1, op2, len: l });
    false
}

/// Lazy FP stacking completion (shared by the FPU arm and MVE):
/// stacks S0-S15 (+FPSCR) into the FPCAR frame on first FP/MVE use
/// in handler mode. Returns true when an MLSPERR fault latched
/// (caller returns fault()).
fn fp_lazy_complete(cpu: &mut Cpu, sys: &WasmSystem, mem: &mut FlatMemory, pc: u32, op1: u16, op2: u16) -> bool {
    if cpu.ipsr == 0 {
        return false;
    }
    let fpccr = sys.p.read(sys, 0xE000EF34, 4);
    if fpccr & 1 == 0 {
        return false;
    }
    let fpcar = sys.p.read(sys, 0xE000EF38, 4);
    let vlstm = false; // Armv8-M FPCCR.TS extended frames do not exist on v7-M
    // Simplification: the MPU check of the FPCAR frame (MLSPERR) is not
    // modelled; the purifier firmware does not enable the MPU.
    let _ = (pc, op1, op2);
    for i in 0..16 {
        mem.write32(fpcar.wrapping_add(4 * i as u32), cpu.regs.s[i]);
    }
    // FPSCR belongs to the frame too (ARMv7-M PreserveFPState), and
    // exception return loads it from there. Done for the GD32F30x only so
    // far: the other M4F paths are left as they were.
    if sys.p.chip.is_some_and(|c| c.family == crate::chip::Family::Gd32F30x) {
        mem.write32(fpcar.wrapping_add(0x40), cpu.regs.fpscr);
    }
    if vlstm {
        for i in 16..32 {
            mem.write32(fpcar.wrapping_add(0x48 + 4 * (i as u32 - 16)), cpu.regs.s[i]);
        }
        for i in 0..32 {
            cpu.regs.s[i] = 0;
        }
        cpu.regs.fpscr = 0;
    }
    sys.p.write(sys, 0xE000EF34, 4, fpccr & !1);
    false
}


/// Execute one instruction of the coprocessor space (hw1 0xEC00-0xEFFF or
/// 0xFE00-0xFEFF). Returns false when the core faulted (cpu.fault set) or
/// took a synchronous exception that failed.
thread_local! {
    /// Set by fpu_flush/dp flush when FZ flushed a denormal input; exec_fp
    /// turns it into FPSCR.IDC after the instruction.
    static FPU_IDC: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

pub(crate) fn exec_fp(cpu: &mut Cpu, sys: &WasmSystem, mem: &mut FlatMemory, op1: u16, op2: u16, pc: u32) -> bool {
    FPU_IDC.with(|c| c.set(false));
    let ok = exec_fp_inner(cpu, sys, mem, op1, op2, pc);
    if FPU_IDC.with(|c| c.get()) {
        cpu.regs.fpscr |= 1 << 7;
    }
    ok
}

fn exec_fp_inner(cpu: &mut Cpu, sys: &WasmSystem, mem: &mut FlatMemory, op1: u16, op2: u16, pc: u32) -> bool {
    let o1 = op1 as u32;
    let o2 = op2 as u32;
    {
        // ---- EC/ED/EE/EF + FE rounding-VCVT: FPU (VFPv4-SP, coproc 10/11) ----
        // Bitfield ground truth: docs/encodings/fpu*.s (see README there).
        // (Sd=(Vd<<1)|D, Sn=(Vn<<1)|N, Sm=(Vm<<1)|M; D-lists use D:Vd with
        // D HIGH; VLDM counts imm8 S-regs / imm8/2 D-regs; VCVT frac =
        // 32-2*imm4-opbit; VFPExpandImm pinned by vmov #1.0/#2.0/#-0.5/#6.75).
        // No other coprocessor exists on the M4F: non-0xA/0xB is a fault.
        // ---- cp15 cache maintenance + ID (Cortex-M7) ----
        // MCR: hw1 1110 1110 op1 CRn / hw2 Rt 1111 op2 CRm; MRC: hw1 EFxx
        // (GAS-probed -mcpu=cortex-m7). Claimed forms only: MCR p15,0,Rt,c7
        // (maintenance -> mem.cache_cp15_maint) and cache ID reads CLIDR
        // (mrc p15,1,Rt,c0,c0,1) / CCSIDR (mrc p15,1,Rt,c0,c0,0) / CTR
        // (mrc p15,0,Rt,c0,c0,1) / CSSELR (mrc/mcr p15,2,Rt,c0,c0,0),
        // routed through the SCB MMIO arms (single storage in scb.rs).
        // Privileged only; unprivileged -> UsageFault NOCP class.
        if (o2 >> 8) & 0xF != 0xA && (o2 >> 8) & 0xF != 0xB {
            return fault(cpu, sys, mem, pc, op1, op2, 4);
        }
        // CPACR gate: CP10+CP11 need full access AND FPEXC.EN set, plus
        // FPCCR.USER for unprivileged use — else UsageFault NOCP (UFSR
        // bit 3 = CFSR bit 19 latched; without delivery this is a loud
        // fault like SVC — polling firmware never touches the FPU without
        // enabling it, so hitting this is a bug worth surfacing). Without
        // SHCSR.USGFAULTENA it escalates to HardFault. Each successful FPU
        // arm sets CONTROL.FPCA like hardware (drives lazy stacking on
        // exception entry).
        let (cpacr_ok, fpexc_en, fpccr_user) = sys.p.fpu_gate_fast();
        let user_ok = super::current_privileged(cpu) || fpccr_user;
        if !cpacr_ok || !fpexc_en || !user_ok {
            let cfsr = sys.p.read(sys, 0xE000ED28, 4);
            sys.p.write(sys, 0xE000ED28, 4, cfsr | 0x0008_0000);
            if !cpu.deliver_irqs {
                return fault(cpu, sys, mem, pc, op1, op2, 4);
            }
            adv(cpu, pc, 4);
            let target = if sys.p.read(sys, 0xE000ED24, 4) & (1 << 18) != 0 { -10 } else { -13 };
            cpu.raise_sync(sys, mem, target);
            return cpu.fault.is_none();
        }
        // Lazy-stacking completion (shared with MVE; see the helper).
        if fp_lazy_complete(cpu, sys, mem, pc, op1, op2) {
            return fault(cpu, sys, mem, pc, op1, op2, 4);
        }
        // ---- (b) moves + MF/VMSR + VLDR/VSTR/VLDM/VSTM ----
        // S-numbering (probe-verified): Sd=(Vd<<1)|D, Sn=(Vn<<1)|N,
        // Sm=(Vm<<1)|M with D=o1[6], N=o2[7], M=o2[5]. D-lists use D:Vd
        // (D HIGH). sz=o2[8] must be 0 (no double-precision datapath on
        // FPv4-SP). Every successful arm sets CONTROL.FPCA like hardware.
        let vd4 = ((o2 >> 12) & 0xF) as usize;
        let dbit = ((o1 >> 6) & 1) as usize;
        let nbit = ((o2 >> 7) & 1) as usize;
        let mbit = ((o2 >> 5) & 1) as usize;
        let sd = (vd4 << 1) | dbit;
        let sn = (((o1 & 0xF) as usize) << 1) | nbit;
        let sm = (((o2 & 0xF) as usize) << 1) | mbit;
        // ---- FE-space scalar VMAXNM/VMINNM.F32 ----
        // GAS-verified shape: 1111 1110 1 D 00 Vn / Vd 1010 N op M 0 Vm
        // (op = o2 bit6: 1=min, 0=max; vminnm s13,s13,s14 = FEC6 6AC7,
        // hit by Betaflight F722 unified). Claimed BEFORE the rounding-
        // VCVT arm below: Vn>=13 forms carry opc2>=0xD and were silently
        // misdecoded as VCVT there (VCVT has o1 bits5:4=11, disjoint).
        // NaN law mirrors the MVE vector arm (NaN yields the other
        // operand quieted, IOC on SNaN; equal zeros -> av|bv / av&bv).
        if (o1 & 0xFF00) == 0xFE00 && (o1 >> 7) & 1 == 1 && (o1 >> 5) & 1 == 0
            && (o1 >> 4) & 1 == 0 && (o2 >> 8) & 1 == 0 && (o2 >> 4) & 1 == 0
        {
            let min = (o2 >> 6) & 1 == 1;
            let fpscr0 = cpu.regs.fpscr;
            let av = fpu_flush(cpu.regs.s[sn], fpscr0);
            let bv = fpu_flush(cpu.regs.s[sm], fpscr0);
            let a_nan = av & 0x7F80_0000 == 0x7F80_0000 && av & 0x7FFF_FF != 0;
            let b_nan = bv & 0x7F80_0000 == 0x7F80_0000 && bv & 0x7FFF_FF != 0;
            let a_snan = a_nan && av & 0x0040_0000 == 0;
            let b_snan = b_nan && bv & 0x0040_0000 == 0;
            // rsemu FPMaxNum law: only a QUIET NaN is substituted by
            // the other operand (unchanged); a signaling NaN propagates
            // (quieted) + IOC even against a number.
            let r = if a_snan || b_snan {
                cpu.regs.fpscr |= FPSCR_IOC;
                if a_snan { av | 0x0040_0000 } else { bv | 0x0040_0000 }
            } else if a_nan && b_nan {
                av | 0x0040_0000
            } else if a_nan {
                bv
            } else if b_nan {
                av
            } else {
                let (ad, _) = f32_to_dp(av, fpscr0);
                let (bd, _) = f32_to_dp(bv, fpscr0);
                let x = f64::from_bits(ad);
                let y = f64::from_bits(bd);
                if x == y {
                    if x == 0.0 {
                        if min { av | bv } else { av & bv }
                    } else {
                        av
                    }
                } else if (x > y) != min {
                    av
                } else {
                    bv
                }
            };
            cpu.regs.s[sd] = r;
            cpu.regs.control |= 4;
            adv(cpu, pc, 4);
            return true;
        }
        // ---- FE-space scalar VSEL<cc>.F32 (FPv5) ----
        // rsemu fpisa decode_v5: bit23=0, o2 bits6:4 gate 0, cc = bits21:20
        // (00 EQ, 01 VS, 10 GE, 11 GT) tested against the INTEGER APSR
        // NZCV; Sd = cond ? Sn : Sm as a bit move. BF F722 hit
        // vseleq s13,s13,s14 = FE46 6A87. SP only (sz bit8 = 0).
        if (o1 & 0xFF00) == 0xFE00 && (o1 >> 7) & 1 == 0 && (o2 >> 6) & 1 == 0
            && (o2 >> 4) & 1 == 0 && (o2 >> 8) & 1 == 0
        {
            let xpsr = cpu.regs.xpsr;
            let n = (xpsr >> 31) & 1 == 1;
            let z = (xpsr >> 30) & 1 == 1;
            let v = (xpsr >> 28) & 1 == 1;
            let take_n = match (o1 >> 4) & 3 {
                0 => z,
                1 => v,
                2 => n == v,
                _ => !z && n == v,
            };
            cpu.regs.s[sd] = if take_n { cpu.regs.s[sn] } else { cpu.regs.s[sm] };
            cpu.regs.control |= 4;
            adv(cpu, pc, 4);
            return true;
        }
        // ---- FE-space VRINTA/N/P/M.F32 (FPv5) ----
        // rsemu fpisa decode_v5: bit23=1, cc=11, bits19:18=10,
        // o2 bits7:6=01, mode=o1 bits1:0 (00 ties-away, 01 ties-even,
        // 10 +inf, 11 -inf). BF F722: vrinta s14,s0 = FEB8 7A40.
        // SP only. Rounding via f64 is exact here: |x|>=2^23 is already
        // integral in f32; below that the integer result is exact in
        // f64 and representable in f32 on the way back.
        if (o1 & 0xFF00) == 0xFE00 && (o1 >> 7) & 1 == 1 && ((o1 >> 4) & 3) == 3
            && ((o1 >> 2) & 3) == 2 && ((o2 >> 6) & 3) == 1 && (o2 >> 8) & 1 == 0
        {
            let fpscr0 = cpu.regs.fpscr;
            let src = fpu_flush(cpu.regs.s[sm], fpscr0);
            let r = if src & 0x7F80_0000 == 0x7F80_0000 && src & 0x7FFF_FF != 0 {
                if src & 0x0040_0000 == 0 {
                    cpu.regs.fpscr |= FPSCR_IOC;
                }
                src | 0x0040_0000
            } else if src & 0x7F80_0000 == 0x7F80_0000 {
                src
            } else {
                let x = f64::from_bits(f32_to_dp(src, fpscr0).0);
                let y = if x.abs() >= 8388608.0 {
                    x
                } else {
                    match o1 & 3 {
                        0 => if x >= 0.0 { (x + 0.5).floor() } else { (x - 0.5).ceil() },
                        1 => x.round_ties_even(),
                        2 => x.ceil(),
                        _ => x.floor(),
                    }
                };
                // rsemu rint_mode: VRINTA/N/P/M signal=false — no IXC.
                (y as f32).to_bits()
            };
            cpu.regs.s[sd] = r;
            cpu.regs.control |= 4;
            adv(cpu, pc, 4);
            return true;
        }
        // ---- FE-space rounding VCVT (vcvtp/m/n.<dt>.f32/f64) ----
        // GAS (.pw-scratch/vcvtprobe*.s): FEF[x] with opc2[1:0] = 01=N
        // (nearest, ties away), 10=P (+inf), 11=M (-inf); opc2==0xC (mode
        // 00) and opc2<0xC are unallocated. Signedness is opb3 (the
        // op2[7,6,4] selector): 6 = signed, 2 = unsigned. sz (op2[8])
        // selects the f32 (SP numbering) vs f64 (D numbering, fp_dp only)
        // source. Body mirrors the plain VCVT-to-int arms with the
        // rounding mode forced instead of FPSCR.RMode (mode 4 = ties
        // away). OpenMV4 faulted here: vcvtp.s32.f32 FEFE 7AC7.
        if (o1 & 0xFF00) == 0xFE00 {
            let opc2 = o1 & 0xF;
            let opb3 = (((o2 >> 6) & 0x3) << 1) | ((o2 >> 4) & 0x1);
            if opc2 < 0xD || (opb3 != 6 && opb3 != 2) {
                return fault(cpu, sys, mem, pc, op1, op2, 4);
            }
            let rmode = match opc2 & 3 {
                1 => 4,
                2 => 1,
                _ => 2,
            };
            let signed = opb3 == 6;
            let fpscr0 = cpu.regs.fpscr;
            if (o2 >> 8) & 1 == 0 {
                let x = f32::from_bits(fpu_flush(cpu.regs.s[sm], fpscr0)) as f64;
                let (r, invalid) = fpu_round_int(x, signed, rmode);
                if invalid {
                    let sat = if x.is_nan() {
                        0
                    } else if x > 0.0 {
                        if signed { 0x7FFF_FFFF } else { 0xFFFF_FFFF }
                    } else if signed {
                        0x8000_0000
                    } else {
                        0
                    };
                    cpu.regs.s[sd] = sat;
                    cpu.regs.fpscr |= FPSCR_IOC;
                } else {
                    cpu.regs.s[sd] = r;
                    let exact = if signed { (r as i32) as f64 == x } else { r as f64 == x };
                    if !exact {
                        cpu.regs.fpscr |= FPSCR_IXC;
                    }
                }
            } else {
                if !cpu.fp_dp {
                    return fault(cpu, sys, mem, pc, op1, op2, 4);
                }
                let mm = (mbit << 4) | (o2 & 0xF) as usize;
                let (r, fl) = dp_to_int_r(cpu.regs.d_read(mm), fpscr0, signed, 0, rmode);
                cpu.regs.s[sd] = r;
                cpu.regs.fpscr |= fl;
            }
            cpu.regs.control |= 4;
            adv(cpu, pc, 4);
            return true;
        }
        // ---- EE: VMRS/VMSR + VMOV family (prefix-gated: the opc1/op
        // shapes below also match EC/ED multiples — e.g. VPOP ECBD 0A04
        // hits the VMOV-imm shape — so the EE prefix must be verified).
        if (o1 & 0xFF00) == 0xEE00 {
        // VMRS / VMSR (op1 selects the register — GAS fpu16.s — AND op2lo
        // == 0x10 AND sz == 0; Rt = Vd field, 0xF = APSR_nzcv for FPSCR).
        // op1: EEE1 = VMSR FPSCR; EEF1 = VMRS FPSCR; EEF7 = MVFR0;
        // EEF6 = MVFR1; EEF5 = MVFR2 (per-chip IDs, read via MMIO below);
        // EEF8/EEE8 = VMRS/VMSR FPEXC.
        // FPEXC: bit 31 (EX) is live LSPACT (outstanding lazy state);
        // bit 30 (EN) is CPACR-full && the VMSR-writable EN shadow (reset
        // set). Clearing EN bricks FPU access until reset — including the
        // VMSR that would re-enable it — which is exactly what silicon
        // does (a disabled coprocessor faults ALL cp10/11 insns).
        // Full-shape gate (as with VMOV-core): B-group ops with a high odd
        // dest (e.g. vsqrt s17,s18 = EEF1 8AC9) share these op1s and must
        // fall through (same lesson as VMOV-core vs VMLA below).
        if (o1 == 0xEEF1 || o1 == 0xEEE1 || o1 == 0xEEF7 || o1 == 0xEEF6
            || o1 == 0xEEF5 || o1 == 0xEEF8 || o1 == 0xEEE8)
            && (o2 & 0xFF) == 0x10
            && (o2 >> 8) & 1 == 0
        {
            if o1 == 0xEEF1 {
                if vd4 == 0xF {
                    cpu.regs.xpsr = (cpu.regs.xpsr & !0xF000_0000) | (cpu.regs.fpscr & 0xF000_0000);
                } else {
                    if vd4 == 13 {
                        return fault(cpu, sys, mem, pc, op1, op2, 4);
                    }
                    cpu.regs.r[vd4] = cpu.regs.fpscr;
                }
            } else if o1 == 0xEEE1 {
                if vd4 == 13 || vd4 == 15 {
                    return fault(cpu, sys, mem, pc, op1, op2, 4);
                }
                // ARMv7-M FPSCR: NZCV, AHP, DN, FZ, RMode, IDC and the
                // cumulative flags; bits 27, 21:8 and 6:5 are reserved.
                cpu.regs.fpscr = rr(cpu, vd4, pc) & 0xF7C0_009F;
            } else if o1 == 0xEEF8 {
                // VMRS FPEXC: EX = live LSPACT, EN = effective enable.
                if vd4 == 13 || vd4 == 15 {
                    return fault(cpu, sys, mem, pc, op1, op2, 4);
                }
                let ex = (sys.p.read(sys, 0xE000EF34, 4) & 1) << 31;
                let en = u32::from(
                    sys.p.read(sys, 0xE000ED88, 4) & 0x00F0_0000 == 0x00F0_0000
                        && sys.p.fpu_fpexc_en(),
                ) << 30;
                cpu.regs.r[vd4] = ex | en;
            } else if o1 == 0xEEE8 {
                // VMSR FPEXC: only EN (bit 30) is writable.
                if vd4 == 13 || vd4 == 15 {
                    return fault(cpu, sys, mem, pc, op1, op2, 4);
                }
                sys.p.set_fpu_fpexc_en(rr(cpu, vd4, pc) & (1 << 30) != 0);
            } else {
                // MVFR0/1/2: read-only ID values (no APSR form: Rt=15
                // UNPREDICTABLE here, unlike the FPSCR form above).
                if vd4 == 13 || vd4 == 15 {
                    return fault(cpu, sys, mem, pc, op1, op2, 4);
                }
                // MVFR values come from the FPU slot's per-chip
                // constants (M4F default, M7 via the chip hint) so
                // VMRS and the MMIO MVFR0-2 reads always agree.
                cpu.regs.r[vd4] = sys.p.read(sys, if o1 == 0xEEF7 {
                    0xE000_EF40
                } else if o1 == 0xEEF6 {
                    0xE000_EF44
                } else {
                    0xE000_EF48
                }, 4);
            }
            cpu.regs.control |= 4;
            adv(cpu, pc, 4);
            return true;
        }
        // VMOV core<->S (Vn field varies in o1 low nibble). The op1 shape
        // (EE10/EE00) is SHARED with VNMLA/VNMLS/VMLA/VMLS, so the full
        // shape (op2lo == 0x10|N<<7, sz == 0) must match before claiming;
        // otherwise fall through to the 3-reg arm. Rt=13/15 UNPREDICTABLE.
        if ((o1 & 0xFFF0) == 0xEE10 || (o1 & 0xFFF0) == 0xEE00)
            && ((o2 & 0xFF) == 0x10 || (o2 & 0xFF) == 0x90)
            && (o2 >> 8) & 1 == 0
        {
            if vd4 == 13 || vd4 == 15 {
                return fault(cpu, sys, mem, pc, op1, op2, 4);
            }
            if (o1 & 0xFFF0) == 0xEE10 {
                cpu.regs.r[vd4] = cpu.regs.s[sn];
            } else {
                cpu.regs.s[sn] = rr(cpu, vd4, pc);
            }
            cpu.regs.control |= 4;
            adv(cpu, pc, 4);
            return true;
        }
        // VMOV-imm DP (sz=1, fp_dp only; docs/encodings/fpdp.s:
        // vmov.f64 d16,#1.0=EEF7 0B00, d31,#-0.5=EEFE FB00). Dest is a
        // D register: Dd = (D<<4)|Vd with D=o1[6] (HIGH bit, unlike the
        // SP Sd field). imm8 and the opc1 B|F shape are shared with SP.
        if (((o1 >> 4) & 0xF) == 0xB || ((o1 >> 4) & 0xF) == 0xF) && (o2 & 0xF0) == 0x00 && (o2 >> 8) & 1 != 0 {
            if !cpu.fp_dp {
                return fault(cpu, sys, mem, pc, op1, op2, 4);
            }
            let dd = (dbit << 4) | vd4;
            cpu.regs.d_write(dd, vfp_expand_imm64(((o1 & 0xF) << 4) | (o2 & 0xF)));
            cpu.regs.control |= 4;
            adv(cpu, pc, 4);
            return true;
        }
        // VMOV-imm (opc1-field==1D11, i.e. 0xB/0xF covering D=0/1, with
        // op2[7:4]==0): imm8 = opc2:op2[3:0]. sz must be 0. (The D bit
        // lives inside the opc1 nibble for this form, hence B|F.)
        if (((o1 >> 4) & 0xF) == 0xB || ((o1 >> 4) & 0xF) == 0xF) && (o2 & 0xF0) == 0x00 && (o2 >> 8) & 1 == 0 {
            cpu.regs.s[sd] = vfp_expand_imm(((o1 & 0xF) << 4) | (o2 & 0xF));
            cpu.regs.control |= 4;
            adv(cpu, pc, 4);
            return true;
        }
        // ---- Plain VRINTR/Z/X.F32 (rsemu data-other) ----
        // opc1 1x11, opc2=o1&0xF, opc3_high=o2 bit7: opc2=6,bit7=1 ->
        // RintZ (BF F722: vrintz s15,s15 = EEF6 7AE7); opc2=6,bit7=0 ->
        // RintR (FPSCR mode, no IXC); opc2=7,bit7=0 -> RintX (FPSCR
        // mode, IXC on inexact). SP only (sz bit8=0), o2 bit6=1 fixed.
        // Claimed ahead of the DP selector (opc=15 there for EEF6):
        // the bit23=1 term is load-bearing — without it, VSUB forms
        // with Vn=7 (EE77, bit23=0, DP opc=7) matched opc2=7 and
        // executed as VRINTX (copy of Vm), found by the fpu_g4 guest
        // (2.25-1.5 -> 2.0). Genuine VRINT forms are EEF6/EEF7 (bit23=1).
        if ((o1 >> 7) & 1) == 1 && ((o1 >> 4) & 3) == 3
            && ((o1 & 0xF) == 6 || ((o1 & 0xF) == 7 && (o2 >> 7) & 1 == 0))
            && (o2 >> 6) & 1 == 1 && (o2 >> 8) & 1 == 0 && (o2 >> 4) & 1 == 0
        {
            let fpscr0 = cpu.regs.fpscr;
            let src = fpu_flush(cpu.regs.s[sm], fpscr0);
            let r = if f32_nan(src) {
                if f32_snan(src) {
                    cpu.regs.fpscr |= FPSCR_IOC;
                }
                src | 0x0040_0000
            } else if f32_inf(src) {
                src
            } else {
                let x = f64::from_bits(f32_to_dp(src, fpscr0).0);
                let mode = if (o1 & 0xF) == 6 && (o2 >> 7) & 1 == 1 {
                    3u32 // RintZ: toward zero
                } else {
                    fpu_rmode(fpscr0)
                };
                let y = if x.abs() >= 8388608.0 {
                    x
                } else {
                    match mode {
                        0 => x.round_ties_even(),
                        1 => x.ceil(),
                        2 => x.floor(),
                        _ => x.trunc(),
                    }
                };
                if (o1 & 0xF) == 7 && y != x {
                    cpu.regs.fpscr |= FPSCR_IXC;
                }
                (y as f32).to_bits()
            };
            cpu.regs.s[sd] = r;
            cpu.regs.control |= 4;
            adv(cpu, pc, 4);
            return true;
        }
        // ---- (c) EE data-processing op selector ----
        // The D bit (o1[6]) is NOT part of the opcode: opc = bit23 :
        // bits21:20 : op2[6] (4 bits). The old (o1>>4)&0xF form included
        // D and misdecoded every odd-high-reg arithmetic op (firmware hit
        // vadd s15,s13,s15 = EE76 7AA7). GAS table (fpu*.s, fpu11-13.s):
        // 0 MLA, 1 MLS, 2 NMLS, 3 NMLA, 4 MUL, 5 NMUL, 6 ADD, 7 SUB,
        // 8 DIV, 10 FNMS, 11 FNMA, 12 FMA, 13 FMS (9 = no op).
        // MLA/MLS are UNFUSED (mul then add in f32 — never mul_add);
        // fused forms use single rounding (exact u128 path).
        // sz (o2[8]) must be 0 and op2[4] must be 0 throughout (both
        // GAS-verified fixed; fault otherwise, never silent).
        let opc = (((o1 >> 7) & 1) << 3) | (((o1 >> 4) & 0x3) << 1) | ((o2 >> 6) & 1);
        let fpscr0 = cpu.regs.fpscr;
        if opc <= 8 || opc == 10 || opc == 11 || opc == 12 || opc == 13 {
            if (o2 >> 8) & 1 != 0 {
                // DP 3-reg (sz=1, fp_dp only; docs/encodings/fpdp.s).
                // Register fields are D registers: Dd=(D<<4)|Vd,
                // Dn=(N<<4)|Vn, Dm=(M<<4)|Vm — the extension bit is
                // the HIGH bit here (unlike SP Sd=(Vd<<1)|D).
                if !cpu.fp_dp || (o2 & 0x10) != 0 {
                    return fault(cpu, sys, mem, pc, op1, op2, 4);
                }
                let dd = (dbit << 4) | vd4;
                // Dn/Dm = (ext<<4)|field — the 1-bit extension is the
                // HIGH bit (the <<4 belongs on nbit/mbit, not the fields;
                // swapped here once produced D indices 32..241).
                let nn = (nbit << 4) | (o1 & 0xF) as usize;
                let mm = (mbit << 4) | (o2 & 0xF) as usize;
                let (r, fl) = match opc {
                    6 => dp_addsub(fpscr0, cpu.regs.d_read(nn), cpu.regs.d_read(mm), false),
                    7 => dp_addsub(fpscr0, cpu.regs.d_read(nn), cpu.regs.d_read(mm), true),
                    4 => dp_mul(fpscr0, cpu.regs.d_read(nn), cpu.regs.d_read(mm), false),
                    5 => dp_mul(fpscr0, cpu.regs.d_read(nn), cpu.regs.d_read(mm), true),
                    8 => dp_div(fpscr0, cpu.regs.d_read(nn), cpu.regs.d_read(mm)),
                    0 => dp_mla(fpscr0, cpu.regs.d_read(dd), cpu.regs.d_read(nn), cpu.regs.d_read(mm), false, false),
                    1 => dp_mla(fpscr0, cpu.regs.d_read(dd), cpu.regs.d_read(nn), cpu.regs.d_read(mm), true, false),
                    3 => dp_mla(fpscr0, cpu.regs.d_read(dd), cpu.regs.d_read(nn), cpu.regs.d_read(mm), false, true),
                    2 => dp_mla(fpscr0, cpu.regs.d_read(dd), cpu.regs.d_read(nn), cpu.regs.d_read(mm), true, true),
                    12 => dp_fma(fpscr0, cpu.regs.d_read(dd), cpu.regs.d_read(nn), cpu.regs.d_read(mm), false, false),
                    13 => dp_fma(fpscr0, cpu.regs.d_read(dd), cpu.regs.d_read(nn), cpu.regs.d_read(mm), true, false),
                    11 => dp_fma(fpscr0, cpu.regs.d_read(dd), cpu.regs.d_read(nn), cpu.regs.d_read(mm), false, true),
                    10 => dp_fma(fpscr0, cpu.regs.d_read(dd), cpu.regs.d_read(nn), cpu.regs.d_read(mm), true, true),
                    _ => return fault(cpu, sys, mem, pc, op1, op2, 4),
                };
                cpu.regs.d_write(dd, r);
                cpu.regs.fpscr |= fl;
                cpu.regs.control |= 4;
                adv(cpu, pc, 4);
                return true;
            }
            if (o2 & 0x10) != 0 {
                return fault(cpu, sys, mem, pc, op1, op2, 4);
            }
            let (r, fl) = match opc {
                6 => fpu_add(fpscr0, cpu.regs.s[sn], cpu.regs.s[sm], false),
                7 => fpu_add(fpscr0, cpu.regs.s[sn], cpu.regs.s[sm], true),
                4 => fpu_mul(fpscr0, cpu.regs.s[sn], cpu.regs.s[sm], false),
                5 => fpu_mul(fpscr0, cpu.regs.s[sn], cpu.regs.s[sm], true),
                8 => fpu_div(fpscr0, cpu.regs.s[sn], cpu.regs.s[sm]),
                0 => fpu_mla(fpscr0, cpu.regs.s[sd], cpu.regs.s[sn], cpu.regs.s[sm], false, false),
                1 => fpu_mla(fpscr0, cpu.regs.s[sd], cpu.regs.s[sn], cpu.regs.s[sm], true, false),
                3 => fpu_mla(fpscr0, cpu.regs.s[sd], cpu.regs.s[sn], cpu.regs.s[sm], false, true),
                2 => fpu_mla(fpscr0, cpu.regs.s[sd], cpu.regs.s[sn], cpu.regs.s[sm], true, true),
                12 => fpu_fma(fpscr0, cpu.regs.s[sd], cpu.regs.s[sn], cpu.regs.s[sm], false, false),
                13 => fpu_fma(fpscr0, cpu.regs.s[sd], cpu.regs.s[sn], cpu.regs.s[sm], true, false),
                11 => fpu_fma(fpscr0, cpu.regs.s[sd], cpu.regs.s[sn], cpu.regs.s[sm], false, true),
                10 => fpu_fma(fpscr0, cpu.regs.s[sd], cpu.regs.s[sn], cpu.regs.s[sm], true, true),
                _ => return fault(cpu, sys, mem, pc, op1, op2, 4),
            };
            cpu.regs.s[sd] = r;
            cpu.regs.fpscr |= fl;
            cpu.regs.control |= 4;
            adv(cpu, pc, 4);
            return true;
        }
        // ---- (c) B-group misc: MOV-reg/ABS/NEG/SQRT/CMP/VCVT ----
        // Zone: bit23==1 && bits21:20==3 (opc 14/15). The op selector is
        // op2[7,6,4] (opb3, 3 bits) — op2[5] is M (Sm data) and MUST NOT
        // participate: the old op2[7:4]-nibble match baked in M=1 and
        // missed every even-Sm form (faulted valid vcvt/f16/vmov/cmp).
        // sz (o2[8]) must be 0. GAS: fpu*.s + fpu12.s (vcmpe) + fpu13.s.
        {
            if opc < 14 {
                return fault(cpu, sys, mem, pc, op1, op2, 4);
            }
            // ---- DP B-group (sz=1, fp_dp only) + vcvt.f64.f32 ----
            // Same (opc2, opb3) selectors as SP (docs/encodings/fpdp.s,
            // fpdp2.s for the f16 rejections). Register fields are D
            // registers (extension bit HIGH) except the single-precision
            // side of VCVT, which keeps SP numbering. Two exceptions to
            // "sz=1 means DP": (7,6) with sz=0 is vcvt.f64.f32 and
            // (7,6) with sz=1 is vcvt.f32.f64 (direction is sz there);
            // (2,*)/(3,*) with sz=1 (f16<->f64) do not exist -> fault.
            {
                let dp_opc2 = o1 & 0xF;
                let dp_opb3 = (((o2 >> 6) & 0x3) << 1) | ((o2 >> 4) & 0x1);
                let dp_sz = (o2 >> 8) & 1;
                if dp_sz == 1 || (dp_opc2 == 7 && dp_opb3 == 6) {
                    if !cpu.fp_dp {
                        return fault(cpu, sys, mem, pc, op1, op2, 4);
                    }
                    let dd = (dbit << 4) | vd4;
                    let mm = (mbit << 4) | (o2 & 0xF) as usize; // ext is HIGH bit
                    match (dp_opc2, dp_opb3) {
                        (0, 2) => {
                            cpu.regs.d_write(dd, cpu.regs.d_read(mm)); // vmov.f64 reg
                        }
                        (0, 6) => {
                            cpu.regs.d_write(dd, cpu.regs.d_read(mm) & !(1u64 << 63)); // vabs.f64
                        }
                        (1, 2) => {
                            cpu.regs.d_write(dd, cpu.regs.d_read(mm) ^ (1u64 << 63)); // vneg.f64
                        }
                        (1, 6) => {
                            let (r, fl) = dp_sqrt(fpscr0, cpu.regs.d_read(mm));
                            cpu.regs.d_write(dd, r);
                            cpu.regs.fpscr |= fl;
                        }
                        (4, 2) | (5, 2) | (4, 6) | (5, 6) => {
                            // vcmp/vcmpe.f64 (reg / #0): first source is
                            // the Dd field, NZCV -> FPSCR, unordered=C|V,
                            // IOC on SNaN always / any NaN for E forms.
                            if dp_opc2 == 5 && mbit != 0 {
                                return fault(cpu, sys, mem, pc, op1, op2, 4);
                            }
                            let exc = dp_opb3 == 6;
                            let a = dp_flush(cpu.regs.d_read(dd), fpscr0);
                            let b = if dp_opc2 == 5 { 0 } else { dp_flush(cpu.regs.d_read(mm), fpscr0) };
                            let mut fl = 0;
                            let nzcv = if dp_nan(a) || dp_nan(b) {
                                if dp_snan(a) || dp_snan(b) || exc {
                                    fl |= FPSCR_IOC;
                                }
                                0x3
                            } else {
                                // Total-order key (sign-magnitude flip);
                                // -0 == +0 by the both-zero case.
                                let ord = |w: u64| -> u64 {
                                    if w >> 63 == 1 { !w } else { w | (1u64 << 63) }
                                };
                                let both_zero = a & 0x7FFF_FFFF_FFFF_FFFF == 0
                                    && b & 0x7FFF_FFFF_FFFF_FFFF == 0;
                                let lt = !both_zero && ord(a) < ord(b);
                                let eq = both_zero || a == b;
                                ((lt as u32) << 3) | ((eq as u32) << 2) | ((!lt as u32) << 1)
                            };
                            cpu.regs.fpscr = (fpscr0 & !0xF000_0000) | (nzcv << 28);
                            cpu.regs.fpscr |= fl;
                        }
                        (8, 6) | (8, 2) => {
                            // vcvt.f64.s32/u32: int source is the S reg
                            // named by the Sm field (SP numbering).
                            let signed = dp_opb3 == 6;
                            cpu.regs.d_write(dd, dp_from_int(cpu.regs.s[sm], signed));
                        }
                        (0xC, 6) | (0xD, 6) | (0xC, 2) | (0xD, 2) => {
                            // vcvt.s32/u32.f64 (opb3=6, FPSCR RMode) /
                            // vcvtr.s32/u32.f64 (opb3=2, forced ties-away,
                            // rmode 4; GAS EEBD/EEBC 0B40): int dest is
                            // the S reg named by the Sd field (SP numbering).
                            let signed = dp_opc2 == 0xD;
                            // op2[7] (`op`) = 1: VCVT, round toward zero;
                            // 0: VCVTR, FPSCR RMode (round_zero = op == 1).
                            let rm = if dp_opb3 == 6 { 3 } else { fpu_rmode(fpscr0) };
                            let (r, fl) = dp_to_int_r(cpu.regs.d_read(mm), fpscr0, signed, 0, rm);
                            cpu.regs.s[sd] = r;
                            cpu.regs.fpscr |= fl;
                        }
                        (0xA, _) | (0xB, _) | (0xE, _) | (0xF, _) => {
                            // vcvt fixed<->f64: single D field (dest ==
                            // source, GAS-rejected otherwise); the fixed
                            // operand is the low 32 bits of Dd (SP fixed
                            // semantics at DP width), to-fixed stores the
                            // result zero-extended over the whole Dd.
                            let hi = (o2 >> 4) & 0xF;
                            if hi != 0xC && hi != 0xE {
                                return fault(cpu, sys, mem, pc, op1, op2, 4);
                            }
                            let imm4 = o2 & 0xF;
                            let n = 32 - 2 * imm4 as i32 - ((o2 >> 5) & 1) as i32;
                            if n < 1 || n > 32 {
                                return fault(cpu, sys, mem, pc, op1, op2, 4);
                            }
                            let signed = (dp_opc2 & 1) == 0;
                            let to_fixed = (dp_opc2 & 4) != 0;
                            if !to_fixed {
                                let iv = cpu.regs.d_read(dd) as u32;
                                let (sign, mag) = if signed && (iv as i32) < 0 {
                                    (1u32, (iv as i32).unsigned_abs() as u128)
                                } else {
                                    (0u32, iv as u128)
                                };
                                let r = pack_exact(sign, mag, -n, false, fpu_rmode(fpscr0), &FMT_DP);
                                cpu.regs.d_write(dd, r.0);
                                cpu.regs.fpscr |= r.1;
                            } else {
                                let (r, fl) = dp_to_int(cpu.regs.d_read(dd), fpscr0, signed, n);
                                cpu.regs.d_write(dd, r as u64);
                                cpu.regs.fpscr |= fl;
                            }
                        }
                        (7, 6) => {
                            if dp_sz == 0 {
                                // vcvt.f64.f32 (dest Dd, source Sm-as-S)
                                let (r, fl) = f32_to_dp(cpu.regs.s[sm], fpscr0);
                                cpu.regs.d_write(dd, r);
                                cpu.regs.fpscr |= fl;
                            } else {
                                // vcvt.f32.f64 (dest Sd-as-S, source Dm)
                                let (r, fl) = dp_to_f32(cpu.regs.d_read(mm), fpscr0);
                                cpu.regs.s[sd] = r;
                                cpu.regs.fpscr |= fl;
                            }
                        }
                        _ => return fault(cpu, sys, mem, pc, op1, op2, 4),
                    }
                    cpu.regs.control |= 4;
                    adv(cpu, pc, 4);
                    return true;
                }
            }
            if (o2 >> 8) & 1 != 0 {
                return fault(cpu, sys, mem, pc, op1, op2, 4);
            }
            let opc2 = o1 & 0xF;
            let opb3 = (((o2 >> 6) & 0x3) << 1) | ((o2 >> 4) & 0x1);
            match (opc2, opb3) {
                (0, 2) => {
                    cpu.regs.s[sd] = cpu.regs.s[sm]; // VMOV-reg
                }
                (0, 6) => {
                    cpu.regs.s[sd] = cpu.regs.s[sm] & !0x8000_0000; // VABS (no flags, even SNaN)
                }
                (1, 2) => {
                    cpu.regs.s[sd] = cpu.regs.s[sm] ^ 0x8000_0000; // VNEG (no flags)
                }
                (1, 6) => {
                    let (r, fl) = fpu_sqrt(fpscr0, cpu.regs.s[sm]);
                    cpu.regs.s[sd] = r;
                    cpu.regs.fpscr |= fl;
                }
                (4, 2) | (5, 2) | (4, 6) | (5, 6) => {
                    // VCMP reg / #0 and VCMPE reg / #0 (quiet opb3=2,
                    // signaling-E opb3=6; GAS fpu12.s). NZCV -> FPSCR (never
                    // xPSR); unordered (any NaN) = N=0,Z=0,C=1,V=1. IOC on
                    // SNaN always, and on QNaN too for the E form. #0 forms
                    // (opc2=5) have no Sm: M must be 0.
                    // NOTE: the first source lives in the Sd field
                    // (Vd<<1|D), NOT Sn — op1[19:16] is opc2=4/5 here.
                    if opc2 == 5 && mbit != 0 {
                        return fault(cpu, sys, mem, pc, op1, op2, 4);
                    }
                    let exc = opb3 == 6;
                    let a = fpu_flush(cpu.regs.s[sd], fpscr0);
                    let b = if opc2 == 5 { 0 } else { fpu_flush(cpu.regs.s[sm], fpscr0) };
                    let mut fl = 0;
                    let nzcv = if f32_nan(a) || f32_nan(b) {
                        if f32_snan(a) || f32_snan(b) || exc {
                            fl |= FPSCR_IOC;
                        }
                        0x3
                    } else {
                        let af = f32::from_bits(a);
                        let bf = f32::from_bits(b);
                        ((af < bf) as u32) << 3 | ((af == bf) as u32) << 2 | (!(af < bf) as u32) << 1
                    };
                    cpu.regs.fpscr = (fpscr0 & !0xF000_0000) | (nzcv << 28);
                    cpu.regs.fpscr |= fl;
                }
                (8, 6) | (8, 2) => {
                    // VCVT.f32.s32/u32 (opb3: 6=signed, 2=unsigned — the
                    // sign lives in op2[7:6], M:Vm is the source). RNE via
                    // `as`; other RModes need explicit adjust.
                    let signed = opb3 == 6;
                    let iv = cpu.regs.s[sm];
                    let v: f64 = if signed { (iv as i32) as f64 } else { iv as f64 };
                    let (r, inexact) = fpu_round_f32(v, fpu_rmode(fpscr0));
                    cpu.regs.s[sd] = r;
                    if inexact {
                        cpu.regs.fpscr |= FPSCR_IXC;
                    }
                }
                (0xC, 6) | (0xD, 6) | (0xC, 2) | (0xD, 2) => {
                    // VCVT{R}.s32/u32.f32 (opc2[0] = signed). op2[7] is
                    // `op`: 1 = VCVT, round toward zero; 0 = VCVTR, FPSCR
                    // RMode (ARMv7-M VCVT, round_zero = op == 1).
                    let signed = opc2 == 0xD;
                    let x = f32::from_bits(fpu_flush(cpu.regs.s[sm], fpscr0)) as f64;
                    let rm = if opb3 == 6 { 3 } else { fpu_rmode(fpscr0) };
                    let (r, fl) = fpu_to_fixed(x, signed, 32, rm);
                    cpu.regs.s[sd] = r;
                    cpu.regs.fpscr |= fl;
                }
                (0xA, _) | (0xB, _) | (0xE, _) | (0xF, _) => {
                    // VCVT fixed<->float. op2[7] = sx: size 16 or 32;
                    // frac_bits = size - imm4:i (i = op2[5]); op2[6] = 1.
                    // opc2[2]: 0 = to-float (A/B), 1 = to-fixed (E/F);
                    // opc2[0]: 0 = signed (A/E), 1 = unsigned (B/F).
                    // Sd == Sm: the single operand lives in sd.
                    if o2 & 0x40 == 0 {
                        return fault(cpu, sys, mem, pc, op1, op2, 4);
                    }
                    let size: i32 = if o2 & 0x80 != 0 { 32 } else { 16 };
                    let n = size - (((o2 & 0xF) << 1) | ((o2 >> 5) & 1)) as i32;
                    if n < 0 {
                        return fault(cpu, sys, mem, pc, op1, op2, 4); // UNPREDICTABLE
                    }
                    let signed = (opc2 & 1) == 0;
                    let to_fixed = (opc2 & 4) != 0;
                    if !to_fixed {
                        // FixedToFP of S[d]<size-1:0>, FPSCR rounding.
                        let iv = cpu.regs.s[sd];
                        let base: f64 = match (size, signed) {
                            (16, true) => (iv as u16 as i16) as f64,
                            (16, false) => (iv as u16) as f64,
                            (_, true) => (iv as i32) as f64,
                            _ => iv as f64,
                        };
                        let (r, inexact) = fpu_round_f32(base / 2f64.powi(n), fpu_rmode(fpscr0));
                        cpu.regs.s[sd] = r;
                        if inexact {
                            cpu.regs.fpscr |= FPSCR_IXC;
                        }
                    } else {
                        // FPToFixed rounds toward zero; the size-bit result
                        // is sign/zero-extended to 32 bits.
                        let x = f32::from_bits(fpu_flush(cpu.regs.s[sd], fpscr0)) as f64 * 2f64.powi(n);
                        let (r, fl) = fpu_to_fixed(x, signed, size as u32, 3);
                        cpu.regs.s[sd] = r;
                        cpu.regs.fpscr |= fl;
                    }
                }
                (2, 2) | (2, 6) | (3, 2) | (3, 6) => {
                    // VCVT f16<->f32. opc2[0]: 0 = f16->f32, 1 = f32->f16;
                    // opb3: 2 = bottom half (op2[7]=0), 6 = top (op2[7]=1).
                    let from_half = opc2 == 2;
                    let top = opb3 == 6;
                    if from_half {
                        let sh = cpu.regs.s[sm];
                        let h = if top { (sh >> 16) as u16 } else { sh as u16 };
                        let ahp = fpscr0 & (1 << 26) != 0;
                        if !ahp && (h & 0x7C00) == 0x7C00 && (h & 0x3FF) != 0 && (h & 0x200) == 0 {
                            cpu.regs.fpscr |= FPSCR_IOC; // f16 SNaN
                        }
                        let r = f16_to_f32_bits(h, ahp);
                        cpu.regs.s[sd] = fpu_dn(r, fpscr0);
                    } else {
                        let w = fpu_flush(cpu.regs.s[sm], fpscr0);
                        if f32_snan(w) {
                            cpu.regs.fpscr |= FPSCR_IOC;
                        }
                        let ahp = fpscr0 & (1 << 26) != 0;
                        let (h, fl) = f32_to_f16_bits(w, fpu_rmode(fpscr0), ahp);
                        // DN: a NaN narrow result becomes the default NaN.
                        let hn = if !ahp && (h & 0x7C00) == 0x7C00 && (h & 0x3FF) != 0 && fpscr0 & (1 << 25) != 0 {
                            0x7E00 // FPDefaultNaN is positive
                        } else {
                            h
                        };
                        let dst = cpu.regs.s[sd];
                        cpu.regs.s[sd] = if top {
                            (dst & 0xFFFF) | ((hn as u32) << 16)
                        } else {
                            (dst & 0xFFFF_0000) | hn as u32
                        };
                        cpu.regs.fpscr |= fl;
                    }
                }
                _ => return fault(cpu, sys, mem, pc, op1, op2, 4),
            }
            cpu.regs.control |= 4;
            adv(cpu, pc, 4);
            return true;
        }
        } // end EE prefix gate
        // ---- EC/ED: VLDM/VSTM/VPUSH/VPOP (multi) vs VLDR/VSTR (single) ----
        // Selected by P/U/W, not by prefix: IA (P=0,U=1) multiples happen
        // to assemble under EC, DB (P=1,U=0, needs W=1) under ED, and the
        // offset single (P=1,U=1,W=0) under ED. GAS-probed: DB without W
        // and VLDR/VSTR writeback forms do not exist.
        if (o1 & 0xFF00) == 0xEC00 || (o1 & 0xFF00) == 0xED00 {
            // VMOV Rt,Rt2,Dm / Dm,Rt,Rt2 (EC-only, op1[20] selects direction;
            // Dm = M:Vm <= 15). Must precede the P/U/W logic (P=0,U=0 here).
            if (o1 & 0xFFF0) == 0xEC50 || (o1 & 0xFFF0) == 0xEC40 {
                if (o2 & 0xD0) != 0x10 {
                    return fault(cpu, sys, mem, pc, op1, op2, 4);
                }
                let dm = (mbit << 4) | (o2 & 0xF) as usize;
                let rt2 = (o1 & 0xF) as usize;
                if (dm > 15 && !cpu.fp_dp) || vd4 == 13 || vd4 == 15 || rt2 == 13 || rt2 == 15 {
                    return fault(cpu, sys, mem, pc, op1, op2, 4);
                }
                if (o1 & 0xFFF0) == 0xEC50 {
                    let v = cpu.regs.d_read(dm);
                    cpu.regs.r[vd4] = v as u32;
                    cpu.regs.r[rt2] = (v >> 32) as u32;
                } else {
                    let v = rr(cpu, vd4, pc) as u64 | (rr(cpu, rt2, pc) as u64) << 32;
                    cpu.regs.d_write(dm, v);
                }
                cpu.regs.control |= 4;
                adv(cpu, pc, 4);
                return true;
            }
            let p = (o1 >> 8) & 1;
            let u = (o1 >> 7) & 1;
            let w = (o1 >> 5) & 1;
            let l = (o1 >> 4) & 1;
            let rn = (o1 & 0xF) as usize;
            let single = (o2 >> 8) & 1 == 0;
            let imm8 = (o2 & 0xFF) as usize;
            if p == 1 && w == 0 {
                // VLDR / VSTR (offset-only, either sign). Rn=15: literal
                // (pc+4)&!3. (Negative-offset single form P=1,U=0,W=0 is
                // valid — iNav F405 firmware faults at its first
                // `vstr s13,[r3,#-12]` without this.)
                let off = ((o2 & 0xFF) * 4) as u32;
                let base = rr(cpu, rn, pc);
                let addr = if u == 1 { base.wrapping_add(off) } else { base.wrapping_sub(off) };
                if single {
                    if l == 1 {
                        cpu.regs.s[sd] = mem.read32(addr);
                    } else {
                        mem.write32(addr, cpu.regs.s[sd]);
                    }
                } else {
                    let d = (dbit << 4) | vd4;
                    if d > 15 && !cpu.fp_dp {
                        return fault(cpu, sys, mem, pc, op1, op2, 4);
                    }
                    if l == 1 {
                        let lo = mem.read32(addr) as u64;
                        let hi = mem.read32(addr.wrapping_add(4)) as u64;
                        cpu.regs.d_write(d, lo | hi << 32);
                    } else {
                        let v = cpu.regs.d_read(d);
                        mem.write32(addr, v as u32);
                        mem.write32(addr.wrapping_add(4), (v >> 32) as u32);
                    }
                }
                cpu.regs.control |= 4;
                adv(cpu, pc, 4);
                return true;
            }
            if !((p == 0 && u == 1) || (p == 1 && u == 0 && w == 1)) {
                return fault(cpu, sys, mem, pc, op1, op2, 4);
            }
            if rn == 15 {
                return fault(cpu, sys, mem, pc, op1, op2, 4);
            }
            // Work in S slots: D-reg d == S(2d)/S(2d+1) for d<=15; with
            // fp_dp the D-file extends to d32 and listed D16-D31 ride
            // `d_read`/`d_write` (identical values for d<=15).
            let (s0slot, nslots) = if single {
                if imm8 == 0 || sd + imm8 > 32 {
                    return fault(cpu, sys, mem, pc, op1, op2, 4);
                }
                (sd, imm8)
            } else {
                if imm8 == 0 || imm8 & 1 != 0 {
                    return fault(cpu, sys, mem, pc, op1, op2, 4);
                }
                let d = (dbit << 4) | vd4;
                let dlim = if cpu.fp_dp { 32 } else { 16 };
                if d + imm8 / 2 > dlim {
                    return fault(cpu, sys, mem, pc, op1, op2, 4);
                }
                (2 * d, imm8)
            };
            let base = rr(cpu, rn, pc);
            let addr = if p == 0 { base } else { base.wrapping_sub(4 * nslots as u32) };
            // Partial-bind abort per element (rsemu VLDM part-way law):
            // bound elements stand, faulting/later slots untouched, no
            // writeback. FPCA is still set (ExecuteFPCheck precedes the
            // access fault in the pseudocode).
            let fseq = fault_seq();
            if single {
                for i in 0..nslots {
                    let a = addr.wrapping_add(4 * i as u32);
                    if l == 1 {
                        let v = mem.read32(a);
                        if fault_since(fseq) {
                            cpu.regs.control |= 4;
                            return true;
                        }
                        cpu.regs.s[s0slot + i] = v;
                    } else {
                        mem.write32(a, cpu.regs.s[s0slot + i]);
                        if fault_since(fseq) {
                            cpu.regs.control |= 4;
                            return true;
                        }
                    }
                }
            } else {
                let d0 = (dbit << 4) | vd4;
                for i in 0..(nslots / 2) {
                    let a = addr.wrapping_add(8 * i as u32);
                    if l == 1 {
                        let lo = mem.read32(a) as u64;
                        if fault_since(fseq) {
                            cpu.regs.control |= 4;
                            return true;
                        }
                        let hi = mem.read32(a.wrapping_add(4)) as u64;
                        if fault_since(fseq) {
                            cpu.regs.control |= 4;
                            return true;
                        }
                        cpu.regs.d_write(d0 + i, lo | hi << 32);
                    } else {
                        let v = cpu.regs.d_read(d0 + i);
                        mem.write32(a, v as u32);
                        if fault_since(fseq) {
                            cpu.regs.control |= 4;
                            return true;
                        }
                        mem.write32(a.wrapping_add(4), (v >> 32) as u32);
                        if fault_since(fseq) {
                            cpu.regs.control |= 4;
                            return true;
                        }
                    }
                }
            }
            if w == 1 {
                cpu.regs.r[rn] = if p == 0 {
                    base.wrapping_add(4 * nslots as u32)
                } else {
                    addr
                };
            }
            cpu.regs.control |= 4;
            adv(cpu, pc, 4);
            return true;
        }
        // (c) EE data-processing (B-group misc + 3-reg arith) lands here.
        return fault(cpu, sys, mem, pc, op1, op2, 4);
    }
}

/// Precise data-abort sequencing of the original (partial VLDM/VSTM binds on
/// a BusFault) is not modelled here: an unmapped access is a strict
/// emulator error reported by the memory model instead, so no fault can
/// latch in the middle of a transfer.
#[inline]
fn fault_seq() -> u64 { 0 }
#[inline]
fn fault_since(_seq: u64) -> bool { false }
