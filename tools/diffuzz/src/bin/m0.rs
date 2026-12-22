//! Differential fuzzing of the ARMv6-M interpreter (STM32F030C8 chip)
//! against Unicorn 2's Cortex-M0. Uniformly random 16-bit encodings, and
//! random 32-bit ones biased to the system instructions and BL; one
//! instruction per case. Compares R0-R14, PC, NZCV and all of the 8 KiB RAM,
//! and whether the encoding (or the access) is accepted at all.
//!
//! m0 [cases] [seed]

use cortexsim_core::chip::STM32F030C8;
use cortexsim_core::mcu::Mcu;
use std::collections::BTreeMap;
use std::ffi::c_void;

extern "C" {
    fn uc_open(arch: u32, mode: u32, uc: *mut *mut c_void) -> u32;
    fn uc_ctl(uc: *mut c_void, control: u32, ...) -> u32;
    fn uc_mem_map(uc: *mut c_void, address: u64, size: usize, perms: u32) -> u32;
    fn uc_mem_write(uc: *mut c_void, address: u64, bytes: *const c_void, size: usize) -> u32;
    fn uc_mem_read(uc: *mut c_void, address: u64, bytes: *mut c_void, size: usize) -> u32;
    fn uc_reg_write(uc: *mut c_void, regid: i32, value: *const c_void) -> u32;
    fn uc_reg_read(uc: *mut c_void, regid: i32, value: *mut c_void) -> u32;
    fn uc_context_alloc(uc: *mut c_void, ctx: *mut *mut c_void) -> u32;
    fn uc_context_save(uc: *mut c_void, ctx: *mut c_void) -> u32;
    fn uc_context_restore(uc: *mut c_void, ctx: *mut c_void) -> u32;
    fn uc_emu_start(uc: *mut c_void, begin: u64, until: u64, timeout: u64, count: usize) -> u32;
}
const CORTEX_M0: i32 = 7;
const REG_XPSR: i32 = 120;
const RAM: u32 = 0x2000_0000;
const RAM_LEN: usize = 0x2000;
const FLASH_LEN: usize = 0x1_0000;
const CODE: u32 = 0x0800_0400;

fn reg(i: usize) -> i32 {
    match i { 13 => 12, 14 => 10, 15 => 11, _ => 66 + i as i32 }
}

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
    fn word(&mut self) -> u32 {
        match self.below(8) {
            0 => [0, 1, 0x7FFF_FFFF, 0x8000_0000, 0xFFFF_FFFF, 31, 32, 33][self.below(8) as usize],
            1 => self.below(64),
            2 | 3 => RAM + 0x400 + self.below(0x400),
            4 | 5 => RAM + 0x400 + self.below(0x100) * 4,
            _ => self.next(),
        }
    }
}

fn class(op: u16) -> &'static str {
    match op >> 11 {
        0..=2 => "shift imm",
        3 => "add/sub",
        4..=7 => "imm8",
        8 if op & 0x400 == 0 => "alu",
        8 => "hi reg, bx",
        9 => "ldr literal",
        10 | 11 => "load/store reg",
        12..=17 => "load/store imm",
        18 | 19 => "load/store sp",
        20 | 21 => "adr, add sp",
        22 | 23 => "misc",
        24 | 25 => "stm/ldm",
        26 | 27 => "b<c>, udf, svc",
        28 => "b",
        _ => "32-bit",
    }
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let cases: u64 = args.get(1).map_or(200_000, |s| s.parse().unwrap());
    let seed: u64 = args.get(2).map_or(0x9E37_79B9_7F4A_7C15, |s| s.parse().unwrap());
    let mut rng = Rng(seed | 1);
    let mut uc = std::ptr::null_mut();
    let mut ctx = std::ptr::null_mut();
    unsafe {
        // Thumb without the M-class mode bit: with it Unicorn ignores the
        // chosen model and runs a Cortex-M33.
        assert_eq!(uc_open(1, 16, &mut uc), 0);
        assert_eq!(uc_ctl(uc, 7 | 1 << 26 | 1 << 30, CORTEX_M0), 0);
        let mut model = 0i32;
        assert_eq!(uc_ctl(uc, 7 | 1 << 26 | 2 << 30, &mut model as *mut i32), 0);
        assert_eq!(model, CORTEX_M0);
        assert_eq!(uc_mem_map(uc, 0, FLASH_LEN, 5), 0); // the boot alias
        assert_eq!(uc_mem_map(uc, 0x0800_0000, FLASH_LEN, 5), 0);
        assert_eq!(uc_mem_map(uc, RAM as u64, RAM_LEN, 7), 0);
        assert_eq!(uc_context_alloc(uc, &mut ctx), 0);
        assert_eq!(uc_context_save(uc, ctx), 0);
    }
    let mut mcu = Mcu::new(&STM32F030C8);
    mcu.stop_on_strict = false;
    let sys = mcu.sys.clone();

    let mut ram: Vec<u8> = (0..RAM_LEN).map(|_| rng.next() as u8).collect();
    let mut flash = vec![0u8; FLASH_LEN];
    (0..FLASH_LEN).for_each(|i| flash[i] = rng.next() as u8);
    for v in 0..48 {
        flash[4 * v..4 * v + 4].copy_from_slice(&0x0800_0801u32.to_le_bytes());
    }
    let mut dirty = true;
    // class: compared, mismatch, both refuse, only cortexsim refuses, only Unicorn refuses
    let mut stat: BTreeMap<&str, [u64; 5]> = BTreeMap::new();
    let mut unpred = 0u64;
    let mut notes: BTreeMap<String, (u64, String)> = BTreeMap::new();
    for _ in 0..cases {
        let mut op = rng.next() as u16;
        let mut op2 = rng.next() as u16;
        if op >= 0xE800 {
            match rng.below(4) {
                0 => (op, op2) = (0xF000 | op & 0x7FF, 0xD000 | op2 & 0x2FFF), // BL
                1 => (op, op2) = (0xF380 | op & 0x6F, 0x8800 | op2 & 0x7FF),   // MSR, MRS, barriers
                2 => (op, op2) = (0xF3EF, 0x8000 | op2 & 0xF1F),
                _ => {}
            }
        }
        // SVC, BKPT, CPS and the sleep hints end in exceptions or state
        // Unicorn does not show; covered by the unit tests.
        if op >> 8 == 0xDF || op >> 8 == 0xBE || op >> 5 == 0xB660 >> 5 || op & 0xFF0F == 0xBF00 {
            continue;
        }
        let mut r = [0u32; 15];
        r.iter_mut().for_each(|x| *x = rng.word());
        r[13] = RAM + 0x800 + rng.below(0x40) * 4;
        r[14] |= 1;
        let flags = rng.next() & 0xF000_0000;
        // The flags enter through MSR APSR_nzcvq, r0, then r0 is loaded.
        let code = [0xF380u16, 0x8800, 0x4800, op, op2, 0, 0, 0];
        let mut bytes: Vec<u8> = code.iter().flat_map(|h| h.to_le_bytes()).collect();
        // LDR r0, [pc, #0] at CODE+4 reads CODE+8; B jumps over it to the
        // instruction under test.
        bytes[8..12].copy_from_slice(&r[0].to_le_bytes());
        bytes[6..8].copy_from_slice(&0xE003u16.to_le_bytes()); // B test
        bytes.extend([op, op2].iter().flat_map(|h| h.to_le_bytes()));
        let at = (CODE - 0x0800_0000) as usize;
        flash[at..at + bytes.len()].copy_from_slice(&bytes);

        // Unicorn.
        let (err, ur, upc, ux, uram) = unsafe {
            uc_context_restore(uc, ctx); // CONTROL, PRIMASK, a taken fault
            if dirty {
                uc_mem_write(uc, 0, flash.as_ptr().cast(), FLASH_LEN);
                uc_mem_write(uc, 0x0800_0000, flash.as_ptr().cast(), FLASH_LEN);
                uc_mem_write(uc, RAM as u64, ram.as_ptr().cast(), RAM_LEN);
            }
            uc_mem_write(uc, at as u64, bytes.as_ptr().cast(), bytes.len());
            uc_mem_write(uc, CODE as u64, bytes.as_ptr().cast(), bytes.len());
            // The code changed under translated blocks: drop them.
            assert_eq!(uc_ctl(uc, 9 | 2 << 26 | 1 << 30, CODE as u64, CODE as u64 + 0x20), 0);
            for i in 0..15 {
                let v = if i == 0 { flags } else { r[i] };
                uc_reg_write(uc, reg(i), (&v as *const u32).cast());
            }
            let err = uc_emu_start(uc, CODE as u64 | 1, 0xFFFF_FFF0, 0, 4);
            let get = |id: i32| {
                let mut v = 0u32;
                uc_reg_read(uc, id, (&mut v as *mut u32).cast());
                v
            };
            let mut o = [0u32; 15];
            (0..15).for_each(|i| o[i] = get(reg(i)));
            let mut m = vec![0u8; RAM_LEN];
            uc_mem_read(uc, RAM as u64, m.as_mut_ptr().cast(), RAM_LEN);
            (err, o, get(reg(15)), get(REG_XPSR), m)
        };

        // cortexsim-core.
        mcu.load(&flash, 0x0800_0000);
        mcu.mem.ram[..RAM_LEN].copy_from_slice(&ram);
        mcu.cpu.reset(&sys, r[13], CODE | 1);
        mcu.cpu.regs.r[..13].copy_from_slice(&r[..13]);
        mcu.cpu.regs.r[0] = flags;
        mcu.cpu.regs.r[14] = r[14];
        sys.strict.errors.borrow_mut().clear();
        (0..4).for_each(|_| { mcu.step(); });
        let refused = mcu.cpu.fault.is_some() || sys.vect_active.get() != 0;
        mcu.cpu.fault = None;
        if refused {
            // Leave Handler mode for the next case.
            sys.p.nvic.borrow_mut().clear_current_interrupt();
            sys.vect_active.set(0);
        }

        let c = class(op);
        let s = stat.entry(c).or_default();
        dirty = true;
        if !refused && !sys.strict.errors.borrow().is_empty() {
            unpred += 1; // UNPREDICTABLE, or a store to locked flash
            continue;
        }
        // A branch out of the mapped memory, or one that cleared EPSR.T,
        // did execute.
        let left = err == 8 || err == 10 && mcu.cpu.regs.r[15] & 1 == 0;
        let err = if left && upc & !1 == mcu.cpu.regs.r[15] & !1 { 0 } else { err };
        let kind = match (refused, err != 0) {
            (true, true) => 2,
            (true, false) => 3,
            (false, true) => 4,
            _ => 0,
        };
        let or = mcu.cpu.regs.r;
        // SP[1:0] read as zero (B1.4.1); Unicorn keeps them.
        let mut ur = ur;
        ur[13] &= !3;
        let same = or[..15] == ur && or[15] & !1 == upc & !1
            && (mcu.cpu.regs.xpsr ^ ux) & 0xF000_0000 == 0
            && mcu.mem.ram[..RAM_LEN] == uram[..];
        s[kind] += 1;
        if kind == 0 && !same {
            s[1] += 1;
        }
        if kind > 2 || kind == 0 && !same {
            let key = format!("{c} kind {} {}", if kind == 0 { 1 } else { kind }, if op >= 0xE800 { format!("{:03x}.", op >> 4) } else { format!("{:02x}..", op >> 8) });
            let e = notes.entry(key).or_insert_with(|| {
                (0, format!("{op:04x} {op2:04x} in {r:x?} f{flags:x}\n     uc err {err} {ur:x?} pc {upc:x} x{ux:x}\n     cs {:x?} x{:x}", or, mcu.cpu.regs.xpsr))
            });
            e.0 += 1;
        }
        if kind == 0 && same {
            ram.copy_from_slice(&uram);
            dirty = false;
        }
    }
    println!("{:<16} {:>9} {:>9} {:>11} {:>11} {:>11}", "class", "compared", "mismatch", "both refuse", "only core", "only uc");
    let mut t = [0; 5];
    for (k, s) in &stat {
        println!("{:<16} {:>9} {:>9} {:>11} {:>11} {:>11}", k, s[0], s[1], s[2], s[3], s[4]);
        (0..5).for_each(|i| t[i] += s[i]);
    }
    println!("{:<16} {:>9} {:>9} {:>11} {:>11} {:>11}", "TOTAL", t[0], t[1], t[2], t[3], t[4]);
    println!("UNPREDICTABLE encodings and flash stores, reported and not compared: {unpred}");
    for (k, (n, x)) in notes.iter().take(12) {
        println!("-- {k}: {n}\n     {x}");
    }
}
