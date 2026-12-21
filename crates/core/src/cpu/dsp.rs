//! ARMv7E-M DSP instructions the vendored core lacked: register extend
//! with add (SXTAB/SXTAH/SXTAB16/UXTAB/UXTAH/UXTAB16 and their B16
//! plain forms), the parallel add/subtract family (S/Q/SH/U/UQ/UH x
//! ADD8/ADD16/SUB8/SUB16/ASX/SAX, GE flags), QADD/QSUB/QDADD/QDSUB, SEL,
//! the FB multiply group with the Q flag (SMLA<x><y>, SMLAD/SMLSD{X},
//! SMLAW, SMMUL/SMMLA/SMMLS{R}, USAD8/USADA8, SMLAL<x><y>, SMLALD/SMLSLD{X},
//! UMAAL) and PKHBT/PKHTB. ARM DDI 0403E A5.3.12-A5.3.16, A7.7.
//! New code of this repository.

use super::Cpu;

#[inline]
fn r(cpu: &Cpu, n: usize, pc: u32) -> u32 {
    if n == 15 { pc.wrapping_add(4) } else { cpu.regs.r[n] }
}

fn set_ge(cpu: &mut Cpu, ge: u32) {
    cpu.regs.xpsr = (cpu.regs.xpsr & !0x000F_0000) | ((ge & 0xF) << 16);
}

/// FA group: extend+add and parallel add/sub. None: not one of these.
pub(crate) fn fa(cpu: &mut Cpu, o1: u16, o2: u16, pc: u32) -> Option<bool> {
    if o2 & 0xF000 != 0xF000 {
        return None;
    }
    let op1 = ((o1 >> 4) & 0xF) as u32;
    let rn = (o1 & 0xF) as usize;
    let rd = ((o2 >> 8) & 0xF) as usize;
    let rm = (o2 & 0xF) as usize;
    let op2 = ((o2 >> 4) & 0xF) as u32;
    if rd == 15 || rm == 15 {
        return None;
    }
    if op1 == 8 && op2 & 0xC == 0x8 && rn != 15 {
        // QADD/QDADD/QSUB/QDSUB Rd, Rm, Rn (A7.7.88-A7.7.95).
        let m = r(cpu, rm, pc) as i32 as i64;
        let mut n = r(cpu, rn, pc) as i32 as i64;
        let mut q = false;
        if op2 & 1 != 0 {
            let (d, sat) = ssat32(2 * n);
            n = d;
            q |= sat;
        }
        let (v, sat) = ssat32(if op2 & 2 == 0 { m + n } else { m - n });
        if q || sat {
            cpu.regs.xpsr |= 0x0800_0000;
        }
        cpu.regs.r[rd] = v as u32;
        return Some(true);
    }
    if op1 == 0xA && op2 == 0x8 && rn != 15 {
        // SEL: byte i from Rn when GE[i], else from Rm.
        let ge = (cpu.regs.xpsr >> 16) & 0xF;
        let (n, m) = (r(cpu, rn, pc), r(cpu, rm, pc));
        let mut v = 0;
        for i in 0..4 {
            let b = 0xFFu32 << (8 * i);
            v |= if ge >> i & 1 != 0 { n & b } else { m & b };
        }
        cpu.regs.r[rd] = v;
        return Some(true);
    }
    if op1 <= 5 && op2 & 0x8 != 0 {
        // Extend (and add): rotation o2[5:4].
        if op2 & 0x4 != 0 {
            return None;
        }
        let rot = (op2 & 3) * 8;
        let v = r(cpu, rm, pc).rotate_right(rot);
        let base = if rn == 15 { 0 } else { r(cpu, rn, pc) };
        let res = match op1 {
            0 => base.wrapping_add(v as u16 as i16 as i32 as u32),
            1 => base.wrapping_add(v & 0xFFFF),
            2 => {
                let lo = (base as u16).wrapping_add(v as u8 as i8 as i16 as u16);
                let hi = ((base >> 16) as u16).wrapping_add((v >> 16) as u8 as i8 as i16 as u16);
                lo as u32 | (hi as u32) << 16
            }
            3 => {
                let lo = (base as u16).wrapping_add(v as u8 as u16);
                let hi = ((base >> 16) as u16).wrapping_add((v >> 16) as u8 as u16);
                lo as u32 | (hi as u32) << 16
            }
            4 => base.wrapping_add(v as u8 as i8 as i32 as u32),
            _ => base.wrapping_add(v & 0xFF),
        };
        cpu.regs.r[rd] = res;
        return Some(true);
    }
    if op1 >= 8 && op2 & 0x8 == 0 && rn != 15 {
        // Parallel add/subtract: o1[6:4] the operation, o2[6] unsigned,
        // o2[5:4] plain (00) / saturating (01) / halving (10).
        let kind = op1 & 7;
        let unsigned = op2 & 4 != 0;
        let mode = op2 & 3;
        if mode == 3 || kind == 3 || kind == 7 {
            return None;
        }
        let a = r(cpu, rn, pc);
        let b = r(cpu, rm, pc);
        let lanes8 = kind == 0 || kind == 4;
        let (bits, n) = if lanes8 { (8u32, 4u32) } else { (16, 2) };
        let mask = (1u32 << bits) - 1;
        let lane = |x: u32, i: u32| -> i64 {
            let v = (x >> (bits * i)) & mask;
            if unsigned { v as i64 } else if v & (1 << (bits - 1)) != 0 { v as i64 - (1i64 << bits) } else { v as i64 }
        };
        let mut res = 0u32;
        let mut ge = 0u32;
        for i in 0..n {
            // Operation per lane: add, sub, or the exchanged ASX/SAX forms.
            let (x, y, add) = match kind {
                0 | 1 => (lane(a, i), lane(b, i), true),
                4 | 5 => (lane(a, i), lane(b, i), false),
                2 => if i == 0 { (lane(a, 0), lane(b, 1), false) } else { (lane(a, 1), lane(b, 0), true) }, // ASX
                _ => if i == 0 { (lane(a, 0), lane(b, 1), true) } else { (lane(a, 1), lane(b, 0), false) }, // SAX
            };
            let full = if add { x + y } else { x - y };
            let v: i64 = match mode {
                0 => {
                    let flag = if unsigned {
                        if add { full >= (1i64 << bits) } else { full >= 0 }
                    } else {
                        full >= 0
                    };
                    if flag {
                        ge |= if lanes8 { 1 << i } else { 3 << (2 * i) };
                    }
                    full
                }
                1 => {
                    let (lo, hi) = if unsigned { (0, (1i64 << bits) - 1) } else { (-(1i64 << (bits - 1)), (1i64 << (bits - 1)) - 1) };
                    full.clamp(lo, hi)
                }
                _ => full >> 1,
            };
            res |= ((v as u32) & mask) << (bits * i);
        }
        if mode == 0 {
            set_ge(cpu, ge);
        }
        cpu.regs.r[rd] = res;
        return Some(true);
    }
    None
}

/// FB group: SMMUL/SMMLA (op 5), SMMLS (op 6), with rounding (o2[4]).
pub(crate) fn fb(cpu: &mut Cpu, o1: u16, o2: u16, pc: u32) -> Option<bool> {
    let op = ((o1 >> 4) & 0x7) as u32;
    let op2 = ((o2 >> 4) & 0xF) as u32;
    let rn = (o1 & 0xF) as usize;
    let ra = ((o2 >> 12) & 0xF) as usize; // RdLo in the long forms
    let rd = ((o2 >> 8) & 0xF) as usize; // RdHi in the long forms
    let rm = (o2 & 0xF) as usize;
    if rn == 15 || rm == 15 || rd == 15 || rn == 13 || rm == 13 || rd == 13 {
        return None;
    }
    let n = r(cpu, rn, pc);
    let m = r(cpu, rm, pc);
    let lo = |x: u32| (x & 0xFFFF) as i16 as i64;
    let hi = |x: u32| (x >> 16) as i16 as i64;
    let swap = |x: u32, s: bool| if s { x.rotate_right(16) } else { x };
    if o1 & 0x80 == 0 {
        let acc = if ra == 15 { 0 } else { r(cpu, ra, pc) as i32 as i64 };
        let v: i64 = match (op, op2) {
            // SMUL<x><y> / SMLA<x><y>: N = o2[5], M = o2[4].
            (1, 0..=3) => {
                let a = if op2 & 2 != 0 { hi(n) } else { lo(n) };
                let b = if op2 & 1 != 0 { hi(m) } else { lo(m) };
                a * b + acc
            }
            // SMUAD{X} / SMLAD{X}
            (2, 0 | 1) => {
                let m = swap(m, op2 & 1 != 0);
                lo(n) * lo(m) + hi(n) * hi(m) + acc
            }
            // SMULW<y> / SMLAW<y>: (Rn x half) >> 16, then accumulate.
            (3, 0 | 1) => {
                let b = if op2 & 1 != 0 { hi(m) } else { lo(m) };
                ((n as i32 as i64 * b) >> 16) + acc
            }
            // SMUSD{X} / SMLSD{X}
            (4, 0 | 1) => {
                let m = swap(m, op2 & 1 != 0);
                lo(n) * lo(m) - hi(n) * hi(m) + acc
            }
            (5 | 6, 0 | 1) => {
                if op == 6 && ra == 15 {
                    return None;
                }
                // SMMUL/SMMLA/SMMLS{R}: top word of acc<<32 +/- Rn*Rm.
                let p = (n as i32 as i64).wrapping_mul(m as i32 as i64);
                let acc = if ra == 15 { 0 } else { (r(cpu, ra, pc) as i64) << 32 };
                let mut v = if op == 5 { acc.wrapping_add(p) } else { acc.wrapping_sub(p) };
                if op2 & 1 != 0 {
                    v = v.wrapping_add(0x8000_0000);
                }
                cpu.regs.r[rd] = (v >> 32) as u32;
                return Some(true);
            }
            // USAD8 / USADA8
            (7, 0) => {
                let mut s = 0u32;
                for i in 0..4 {
                    s += ((n >> (8 * i)) as u8).abs_diff((m >> (8 * i)) as u8) as u32;
                }
                cpu.regs.r[rd] = if ra == 15 { s } else { r(cpu, ra, pc).wrapping_add(s) };
                return Some(true);
            }
            _ => return None,
        };
        // The 32-bit result; Q when the exact value does not fit (the
        // plain SMULxy/SMULWy products always fit).
        cpu.regs.r[rd] = v as u32;
        if v != v as i32 as i64 {
            cpu.regs.xpsr |= 0x0800_0000;
        }
        return Some(true);
    }
    // Long forms: RdLo = o2[15:12], RdHi = o2[11:8].
    if ra == 15 || ra == 13 || ra == rd {
        return None;
    }
    let acc = ((r(cpu, rd, pc) as u64) << 32 | r(cpu, ra, pc) as u64) as i64;
    let v: i64 = match (op, op2) {
        // SMLAL<x><y>
        (4, 8..=11) => {
            let a = if op2 & 2 != 0 { hi(n) } else { lo(n) };
            let b = if op2 & 1 != 0 { hi(m) } else { lo(m) };
            acc.wrapping_add(a * b)
        }
        // SMLALD{X}
        (4, 12 | 13) => {
            let m = swap(m, op2 & 1 != 0);
            acc.wrapping_add(lo(n) * lo(m) + hi(n) * hi(m))
        }
        // SMLSLD{X}
        (5, 12 | 13) => {
            let m = swap(m, op2 & 1 != 0);
            acc.wrapping_add(lo(n) * lo(m) - hi(n) * hi(m))
        }
        // UMAAL: Rn*Rm + RdLo + RdHi (never overflows 64 bits).
        (6, 6) => {
            let u = n as u64 * m as u64 + r(cpu, ra, pc) as u64 + r(cpu, rd, pc) as u64;
            u as i64
        }
        _ => return None,
    };
    cpu.regs.r[ra] = v as u32;
    cpu.regs.r[rd] = (v as u64 >> 32) as u32;
    Some(true)
}

/// Signed saturation to 32 bits: (value, saturated).
fn ssat32(v: i64) -> (i64, bool) {
    let c = v.clamp(i32::MIN as i64, i32::MAX as i64);
    (c, c != v)
}

/// PKHBT/PKHTB (EAC0 group, S=0).
pub(crate) fn pkh(cpu: &mut Cpu, o1: u16, o2: u16, pc: u32) -> Option<bool> {
    if o1 & 0xFFF0 != 0xEAC0 || o2 & 0x8010 != 0 {
        return None;
    }
    let rn = (o1 & 0xF) as usize;
    let rd = ((o2 >> 8) & 0xF) as usize;
    let rm = (o2 & 0xF) as usize;
    if rn == 15 || rd == 15 || rm == 15 {
        return None;
    }
    let sh = (((o2 >> 12) & 7) << 2 | ((o2 >> 6) & 3)) as u32;
    let n = r(cpu, rn, pc);
    let m = r(cpu, rm, pc);
    cpu.regs.r[rd] = if o2 & 0x20 == 0 {
        (n & 0xFFFF) | (m << sh & 0xFFFF_0000)
    } else {
        let s = if sh == 0 { 31 } else { sh };
        (n & 0xFFFF_0000) | (((m as i32) >> s) as u32 & 0xFFFF)
    };
    Some(true)
}
