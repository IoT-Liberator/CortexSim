//! Differential fuzzing of single Thumb-2 FPv4-SP and DSP instructions:
//! cortexsim-core (Cortex-M4F) against Unicorn 2 (QEMU, Cortex-M4). Random
//! encodings from per-class templates, random register files with float
//! edge cases, random FPSCR modes; compares R0-R12, LR, NZCVQ, GE, S0-S31
//! and FPSCR after one instruction.
//!
//! cortexsim-diffuzz [cases] [seed]

use cortexsim_core::chip::STM32F412RE;
use cortexsim_core::cpu::Memory;
use cortexsim_core::mcu::Mcu;
use std::collections::BTreeMap;
use std::ffi::c_void;

#[allow(non_camel_case_types)]
type uc_engine = c_void;
extern "C" {
    fn uc_open(arch: u32, mode: u32, uc: *mut *mut uc_engine) -> u32;
    fn uc_ctl(uc: *mut uc_engine, control: u32, ...) -> u32;
    fn uc_mem_map(uc: *mut uc_engine, address: u64, size: usize, perms: u32) -> u32;
    fn uc_mem_write(uc: *mut uc_engine, address: u64, bytes: *const c_void, size: usize) -> u32;
    fn uc_reg_write(uc: *mut uc_engine, regid: i32, value: *const c_void) -> u32;
    fn uc_reg_read(uc: *mut uc_engine, regid: i32, value: *mut c_void) -> u32;
    fn uc_emu_start(uc: *mut uc_engine, begin: u64, until: u64, timeout: u64, count: usize) -> u32;
}
const UC_ARCH_ARM: u32 = 1;
const UC_MODE_THUMB: u32 = 16;
const UC_PROT_ALL: u32 = 7;
const UC_CTL_CPU_MODEL: u32 = 7;
const UC_CPU_ARM_CORTEX_M4: u32 = 9;
const REG_R0: i32 = 66;
const REG_S0: i32 = 79;
const REG_FPSCR: i32 = 6;
const REG_XPSR: i32 = 120;
const REG_LR: i32 = 10;
const REG_SP: i32 = 12;
const REG_PC: i32 = 11;
const REG_FPEXC: i32 = 4;

struct Rng(u64);
impl Rng {
    fn next(&mut self) -> u32 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 16) as u32
    }
    fn below(&mut self, n: u32) -> u32 {
        self.next() % n
    }
    fn float(&mut self) -> u32 {
        const EDGE: [u32; 14] = [
            0, 0x8000_0000, 0x3F80_0000, 0xBF80_0000, 0x7F80_0000, 0xFF80_0000, 0x7FC0_0000,
            0x7F80_0001, 0x0000_0001, 0x807F_FFFF, 0x7F7F_FFFF, 0x4F00_0000, 0xCF00_0000, 0x3F00_0000,
        ];
        match self.below(4) {
            0 => EDGE[self.below(EDGE.len() as u32) as usize],
            1 => self.next() & 0x807F_FFFF | (self.below(40) + 107) << 23,
            _ => self.next(),
        }
    }
    fn word(&mut self) -> u32 {
        match self.below(6) {
            0 => [0, 1, 0x7FFF_FFFF, 0x8000_0000, 0xFFFF_FFFF, 0x0000_8000, 0x7FFF, 0x8080_8080][self.below(8) as usize],
            _ => self.next(),
        }
    }
}

/// (name, fixed bits as o1<<16|o2, mask of random field bits).
/// Register fields that must avoid SP/PC are fixed up after drawing.
fn templates() -> Vec<(&'static str, u32, u32, Kind)> {
    use Kind::*;
    // VFP register fields: D o1[6], Vn o1[3:0], Vd o2[15:12], N o2[7], M o2[5], Vm o2[3:0].
    let f3 = (0x0040u32 | 0x000F) << 16 | 0xF0AF;
    let f2 = 0x0040u32 << 16 | 0xF02F; // D, Vd, M, Vm
    let dsp3 = 0x000Fu32 << 16 | 0x0F0F; // Rn, Rd, Rm
    let _ = f3;
    vec![
        ("vadd.f32", 0xEE30_0A00, f3, Fp),
        ("vsub.f32", 0xEE30_0A40, f3, Fp),
        ("vmul.f32", 0xEE20_0A00, f3, Fp),
        ("vnmul.f32", 0xEE20_0A40, f3, Fp),
        ("vdiv.f32", 0xEE80_0A00, f3, Fp),
        ("vmla.f32", 0xEE00_0A00, f3, Fp),
        ("vmls.f32", 0xEE00_0A40, f3, Fp),
        ("vnmla.f32", 0xEE10_0A40, f3, Fp),
        ("vnmls.f32", 0xEE10_0A00, f3, Fp),
        ("vfma.f32", 0xEEA0_0A00, f3, Fp),
        ("vfms.f32", 0xEEA0_0A40, f3, Fp),
        ("vfnma.f32", 0xEE90_0A40, f3, Fp),
        ("vfnms.f32", 0xEE90_0A00, f3, Fp),
        ("vmov.f32", 0xEEB0_0A40, f2, Fp),
        ("vabs.f32", 0xEEB0_0AC0, f2, Fp),
        ("vneg.f32", 0xEEB1_0A40, f2, Fp),
        ("vsqrt.f32", 0xEEB1_0AC0, f2, Fp),
        ("vcmp.f32", 0xEEB4_0A40, f2, Fp),
        ("vcmpe.f32", 0xEEB4_0AC0, f2, Fp),
        ("vcmp.f32 #0", 0xEEB5_0A40, 0x0040 << 16 | 0xF000, Fp),
        ("vcvt.f32.u32", 0xEEB8_0A40, f2, Fp),
        ("vcvt.f32.s32", 0xEEB8_0AC0, f2, Fp),
        ("vcvtr.u32.f32", 0xEEBC_0A40, f2, Fp),
        ("vcvt.u32.f32", 0xEEBC_0AC0, f2, Fp),
        ("vcvtr.s32.f32", 0xEEBD_0A40, f2, Fp),
        ("vcvt.s32.f32", 0xEEBD_0AC0, f2, Fp),
        ("vcvtb.f32.f16", 0xEEB2_0A40, f2, Fp),
        ("vcvtt.f32.f16", 0xEEB2_0AC0, f2, Fp),
        ("vcvtb.f16.f32", 0xEEB3_0A40, f2, Fp),
        ("vcvtt.f16.f32", 0xEEB3_0AC0, f2, Fp),
        ("vcvt.fixed", 0xEEBA_0A40, 0x0045u32 << 16 | 0xF0AF, Fp),
        ("vmov.f32 #imm", 0xEEB0_0A00, 0x004Fu32 << 16 | 0xF00F, Fp),
        ("vmov s,r", 0xEE00_0A10, 0x000Fu32 << 16 | 0xF080, FpCore),
        ("vmov r,s", 0xEE10_0A10, 0x000Fu32 << 16 | 0xF080, FpCore),
        ("vmrs r,fpscr", 0xEEF1_0A10, 0xF000, FpCore),
        ("vmrs apsr,fpscr", 0xEEF1_FA10, 0, Fp),
        ("vmsr fpscr,r", 0xEEE1_0A10, 0xF000, FpCore),
        // DSP (Rn o1[3:0], Rd o2[11:8], Rm o2[3:0]).
        ("parallel add/sub", 0xFA80_F000, dsp3 | 0x0070_0070, Dsp),
        ("extend(+add)", 0xFA00_F080, dsp3 | 0x0070_0030, Dsp),
        ("smmul/smmla", 0xFB50_0000, dsp3 | 0xF010, Dsp),
        ("smmls", 0xFB60_0000, dsp3 | 0xF010, Dsp),
        ("pkhbt/pkhtb", 0xEAC0_0000, dsp3 | 0x70E0, Dsp),
        ("smla<x><y>", 0xFB10_0000, dsp3 | 0xF030, Dsp),
        ("smlad/smuad", 0xFB20_0000, dsp3 | 0xF010, Dsp),
        ("smlaw/smulw", 0xFB30_0000, dsp3 | 0xF010, Dsp),
        ("smlsd/smusd", 0xFB40_0000, dsp3 | 0xF010, Dsp),
        ("usad8/usada8", 0xFB70_0000, dsp3 | 0xF000, Dsp),
        ("qadd/qsub/qdadd/qdsub", 0xFA80_F080, dsp3 | 0x0030, Dsp),
        ("sel", 0xFAA0_F080, dsp3, Dsp),
        ("rev/rev16/rbit/revsh", 0xFA90_F080, dsp3 | 0x0030, Dsp),
        ("clz", 0xFAB0_F080, dsp3, Dsp),
        ("ssat/usat", 0xF300_0000, 0x00AFu32 << 16 | 0x7FDF, Dsp),
        ("ssat16/usat16", 0xF320_0000, 0x008Fu32 << 16 | 0x0F0F, Dsp),
        ("smull/umull/smlal/umlal", 0xFB80_0000, dsp3 | 0x0060_F000, Dsp),
        ("smlal<x><y>/smlald/smlsld", 0xFBC0_0080, dsp3 | 0x0010_F030, Dsp),
        ("umaal", 0xFBE0_0060, dsp3 | 0xF000, Dsp),
        ("sdiv/udiv", 0xFB90_F0F0, dsp3 | 0x0020_0000, Dsp),
    ]
}

#[derive(Clone, Copy, PartialEq)]
enum Kind {
    Fp,
    FpCore,
    Dsp,
}

#[derive(Clone, PartialEq, Debug)]
struct State {
    r: [u32; 15],
    flags: u32,
    s: [u32; 32],
    fpscr: u32,
}

fn fix_regs(mut ins: u32, mask: u32, kind: Kind, plain_rn15: bool, rng: &mut Rng) -> u32 {
    // Core register fields must avoid SP (13) and PC (15).
    let fields: &[(u32, bool)] = match kind {
        Kind::Fp => &[],
        Kind::FpCore => &[(12, false)],
        Kind::Dsp => &[(16, true), (8, false), (0, false), (12, false)],
    };
    for &(shift, rn) in fields {
        if mask >> shift & 0xF != 0xF {
            continue; // fixed opcode bits, not a register field
        }
        let v = (ins >> shift) & 0xF;
        if v == 13 || v == 15 {
            // Rn 15 selects the plain extend forms: keep it sometimes.
            if rn && plain_rn15 && v == 15 && rng.below(2) == 0 {
                continue;
            }
            ins = (ins & !(0xF << shift)) | (rng.below(13) << shift);
        }
    }
    ins
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let cases: u64 = args.get(1).map(|s| s.parse().unwrap()).unwrap_or(100_000);
    let seed: u64 = args.get(2).map(|s| s.parse().unwrap()).unwrap_or(0x9E37_79B9_7F4A_7C15);
    let mut rng = Rng(seed | 1);
    let tpl = templates();

    let mut uc: *mut uc_engine = std::ptr::null_mut();
    unsafe {
        // Without UC_MODE_MCLASS: with it Unicorn 2 ignores the model chosen
        // below and runs a Cortex-M33.
        assert_eq!(uc_open(UC_ARCH_ARM, UC_MODE_THUMB, &mut uc), 0);
        let ctl = UC_CTL_CPU_MODEL | (1 << 26) | (1 << 30);
        assert_eq!(uc_ctl(uc, ctl, UC_CPU_ARM_CORTEX_M4 as i32), 0);
        let mut model = -1i32;
        assert_eq!(uc_ctl(uc, UC_CTL_CPU_MODEL | (1 << 26) | (2 << 30), &mut model as *mut i32), 0);
        assert_eq!(model, UC_CPU_ARM_CORTEX_M4 as i32);
        assert_eq!(uc_mem_map(uc, 0x0800_0000, 0x1000, UC_PROT_ALL), 0);
        assert_eq!(uc_mem_map(uc, 0x2000_0000, 0x1000, UC_PROT_ALL), 0);
    }
    let mut mcu = Mcu::new(&STM32F412RE);
    mcu.stop_on_strict = false;
    let sys = mcu.sys.clone();
    sys.p.write(&sys, 0xE000_ED88, 4, 0x00F0_0000);

    let mut per: BTreeMap<&str, (u64, u64, u64, u64)> = BTreeMap::new(); // run, mismatch, skipped, ref artifact
    let mut examples: BTreeMap<&str, Vec<String>> = BTreeMap::new();
    let mut undef_ran: BTreeMap<&str, u64> = BTreeMap::new();
    for _ in 0..cases {
        let (name, fixed, mask, kind) = tpl[rng.below(tpl.len() as u32) as usize];
        let ins = fix_regs(fixed | (rng.next() << 16 | rng.next() & 0xFFFF) & mask, mask, kind, name == "extend(+add)", &mut rng);
        // VCVT fixed-point with frac_bits < 0 is UNPREDICTABLE: not compared.
        if name == "vcvt.fixed" {
            let size = if ins & 0x80 != 0 { 32 } else { 16 };
            if (((ins & 0xF) << 1) | ((ins >> 5) & 1)) as i32 > size {
                continue;
            }
        }
        // Other UNPREDICTABLE shapes the reference executes anyway: long
        // multiplies with RdLo == RdHi, SSAT16/USAT16 with o2[5:4] != 0.
        if (name.starts_with("smlal") || name == "umaal" || name.starts_with("smull"))
            && (ins >> 12) & 0xF == (ins >> 8) & 0xF
        {
            continue;
        }
        if name == "ssat/usat" && ins & 0x0020_0000 != 0 && ins & 0x70C0 == 0 {
            continue; // the 16-bit forms' space (sh == 0 with ASR)
        }
        let mut st = State { r: [0; 15], flags: rng.next() & 0xF80F_0000, s: [0; 32], fpscr: 0 };
        for i in 0..13 {
            st.r[i] = rng.word();
        }
        st.r[14] = 0x0800_0101;
        for i in 0..32 {
            st.s[i] = rng.float();
        }
        // RMode, FZ, DN, AHP random; cumulative flags clear or random.
        let default_mode = std::env::var("DIFFUZZ_MODES").map(|v| v == "default").unwrap_or(false);
        st.fpscr = (if default_mode { 0 } else { rng.next() & 0x07C0_0000 }) | if rng.below(2) == 0 { rng.next() & 0x9F } else { 0 } | (rng.next() & 0xF000_0000);
        // Preamble so both engines take the same NZCVQ+GE through MSR:
        // r0 = flags; msr APSR_nzcvqg, r0; ldr r0, [sp] (the real r0).
        let code = [0xF380, 0x8C00, 0x9800, (ins >> 16) as u16, ins as u16, 0xBF00, 0xBF00];
        let stack = st.r[0].to_le_bytes();
        let flags0 = st.flags;
        let bytes: Vec<u8> = code.iter().flat_map(|h| h.to_le_bytes()).collect();

        // Unicorn.
        let ur = unsafe {
            uc_mem_write(uc, 0x0800_0000, bytes.as_ptr() as *const c_void, bytes.len());
            uc_mem_write(uc, 0x2000_0800, stack.as_ptr() as *const c_void, 4);
            for i in 0..13 {
                let v = if i == 0 { flags0 } else { st.r[i] };
                uc_reg_write(uc, REG_R0 + i as i32, &v as *const u32 as *const c_void);
            }
            uc_reg_write(uc, REG_LR, &st.r[14] as *const u32 as *const c_void);
            let sp: u32 = 0x2000_0800;
            uc_reg_write(uc, REG_SP, &sp as *const u32 as *const c_void);
            let fpexc: u32 = 1 << 30;
            uc_reg_write(uc, REG_FPEXC, &fpexc as *const u32 as *const c_void);
            for i in 0..32 {
                uc_reg_write(uc, REG_S0 + i as i32, &st.s[i] as *const u32 as *const c_void);
            }
            uc_reg_write(uc, REG_FPSCR, &st.fpscr as *const u32 as *const c_void);
            let pc: u32 = 0x0800_0001;
            uc_reg_write(uc, REG_PC, &pc as *const u32 as *const c_void);
            let err = uc_emu_start(uc, 0x0800_0001, 0x0800_000A, 0, 3);
            let mut o = st.clone();
            for i in 0..13 {
                uc_reg_read(uc, REG_R0 + i as i32, &mut o.r[i] as *mut u32 as *mut c_void);
            }
            uc_reg_read(uc, REG_LR, &mut o.r[14] as *mut u32 as *mut c_void);
            let mut x = 0u32;
            uc_reg_read(uc, REG_XPSR, &mut x as *mut u32 as *mut c_void);
            o.flags = x & 0xF80F_0000;
            for i in 0..32 {
                uc_reg_read(uc, REG_S0 + i as i32, &mut o.s[i] as *mut u32 as *mut c_void);
            }
            uc_reg_read(uc, REG_FPSCR, &mut o.fpscr as *mut u32 as *mut c_void);
            let mut pcv = 0u32;
            uc_reg_read(uc, REG_PC, &mut pcv as *mut u32 as *mut c_void);
            (err, o, pcv)
        };

        // cortexsim-core.
        mcu.load(&bytes, 0x0800_0000);
        mcu.cpu.reset(&sys, 0x2000_0800, 0x0800_0001);
        mcu.cpu.regs.r[..13].copy_from_slice(&st.r[..13]);
        mcu.cpu.regs.r[0] = flags0;
        mcu.mem.write32(0x2000_0800, st.r[0]);
        mcu.cpu.regs.r[14] = st.r[14];
        mcu.cpu.regs.xpsr = 0x0100_0000;
        mcu.cpu.regs.s = st.s;
        mcu.cpu.regs.fpscr = st.fpscr;
        mcu.cpu.regs.control = 0;
        let n = mcu.step() + mcu.step() + mcu.step();
        let mut o = st.clone();
        o.r[..13].copy_from_slice(&mcu.cpu.regs.r[..13]);
        o.r[14] = mcu.cpu.regs.r[14];
        o.flags = mcu.cpu.regs.xpsr & 0xF80F_0000;
        o.s = mcu.cpu.regs.s;
        o.fpscr = mcu.cpu.regs.fpscr;
        let our_pc = mcu.cpu.regs.r[15] & !1;

        let e = per.entry(name).or_default();
        let (uerr, uo, upc) = ur;
        if std::env::var("DIFFUZZ_DEBUG").is_ok() && (uerr != 0 || upc & !1 != 0x0800_000A) {
            eprintln!("{name} {ins:08x}: uc err {uerr} pc {upc:08x}");
        }
        if uerr != 0 || upc & !1 != 0x0800_000A {
            // Unicorn raised an exception (undefined in its model): skip,
            // but count where cortexsim-core executed it instead of faulting.
            let pemu_ran = n == 3 && mcu.cpu.fault.is_none() && our_pc == 0x0800_000A;
            mcu.cpu.fault = None;
            if pemu_ran {
                *undef_ran.entry(name).or_default() += 1;
            }
            e.2 += 1;
            continue;
        }
        // Reference artifact: Unicorn occasionally runs the instruction
        // with a lost FPSCR (its mode bits come back changed although
        // only VMSR can write them). Counted apart, not compared.
        // (NZCV likewise: only VCMP and VMSR write them.)
        let nzcv_ok = name.starts_with("vcmp") || name.starts_with("vmsr");
        let mask = if nzcv_ok { 0x07C0_0000 } else { 0xF7C0_0000 };
        if !name.starts_with("vmsr") && (uo.fpscr ^ st.fpscr) & mask != 0 {
            e.3 += 1;
            continue;
        }
        e.0 += 1;
        let ours_ok = n == 3 && mcu.cpu.fault.is_none() && our_pc == 0x0800_000A;
        mcu.cpu.fault = None;
        if !ours_ok || uo != o {
            e.1 += 1;
            let ex = examples.entry(name).or_default();
            if ex.len() < std::env::var("DIFFUZZ_EX").map(|v| v.parse().unwrap()).unwrap_or(3) {
                let mut d = String::new();
                if !ours_ok {
                    d += "pemu faulted/stopped; ";
                }
                for i in 0..15 {
                    if uo.r[i] != o.r[i] {
                        d += &format!("r{i} uc {:08x} pemu {:08x}; ", uo.r[i], o.r[i]);
                    }
                }
                if uo.flags != o.flags {
                    d += &format!("flags uc {:08x} pemu {:08x}; ", uo.flags, o.flags);
                }
                for i in 0..32 {
                    if uo.s[i] != o.s[i] {
                        d += &format!("s{i} uc {:08x} pemu {:08x} (in {:08x}); ", uo.s[i], o.s[i], st.s[i]);
                    }
                }
                if uo.fpscr != o.fpscr {
                    d += &format!("fpscr uc {:08x} pemu {:08x} (in {:08x}); ", uo.fpscr, o.fpscr, st.fpscr);
                }
                let ops = if kind == Kind::Fp {
                    let vd = ((ins >> 12) & 0xF) << 1 | (ins >> 22) & 1;
                    let vn = ((ins >> 16) & 0xF) << 1 | (ins >> 7) & 1;
                    let vm = (ins & 0xF) << 1 | (ins >> 5) & 1;
                    format!("d={:08x} n={:08x} m={:08x} ", st.s[vd as usize], st.s[vn as usize], st.s[vm as usize])
                } else {
                    String::new()
                };
                ex.push(format!("{ins:08x} fpscr_in {:08x} {ops}: {d}", st.fpscr));
            }
        }
    }
    let (mut tr, mut tm, mut ts, mut ta) = (0, 0, 0, 0);
    println!("{:<28} {:>8} {:>9} {:>8} {:>9}", "class", "compared", "mismatch", "skipped", "ref-fpscr");
    for (k, (r, m, s, a)) in &per {
        println!("{:<28} {:>8} {:>9} {:>8} {:>9}", k, r, m, s, a);
        tr += r;
        tm += m;
        ts += s;
        ta += a;
    }
    println!("{:<28} {:>8} {:>9} {:>8} {:>9}", "TOTAL", tr, tm, ts, ta);
    if !undef_ran.is_empty() {
        println!("reference-UNDEFINED encodings that cortexsim-core executed: {undef_ran:?}");
    }
    for (k, v) in &examples {
        println!("-- {k}");
        for x in v {
            println!("   {x}");
        }
    }
}
