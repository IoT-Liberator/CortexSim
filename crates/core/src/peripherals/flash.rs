//! STM32F1 single-bank flash, PM0075 §§2–3. The processor and the FPEC
//! share only this board's in-memory copy. No file handles or disk writes.
use super::{Peripheral, Peripherals};
use crate::system::System;
use std::{cell::Cell, rc::Rc};

const FLASH_KEY1: u32 = 0x45670123;
const FLASH_KEY2: u32 = 0xCDEF89AB;
const MAIN: u32 = 0x0800_0000;
const OPT: u32 = 0x1fff_f800;
const LOCK: u32 = 1 << 7;
const START: u32 = 1 << 6;
const OPTWRE: u32 = 1 << 9;
const PGERR: u32 = 1 << 2;
const WRPRTERR: u32 = 1 << 4;
const EOP: u32 = 1 << 5;
const PG: u32 = 1;
const PER: u32 = 2;
const MER: u32 = 4;
const OPTPG: u32 = 16;
const OPTER: u32 = 32;
const MODE: u32 = PG | PER | MER | OPTPG | OPTER;
const FLASH_IRQ: i32 = 4;

// DS5792 Table 29: typical 52.5 µs for one halfword, 20–40 ms for
// page/mass erase. Use the midpoint for erases (also option erases).
const PROGRAM_NS: u64 = 52_500;
const ERASE_NS: u64 = 30_000_000;

#[derive(Clone, Copy)]
pub struct FlashProfile {
    /// Non-identifying fixture, never sourced from a physical device.
    pub synthetic_uid: [u32; 3],
    /// Logical order RDP, USER, DATA0, DATA1, WRP0..3, including complements.
    pub options: [u16; 8],
}

impl Default for FlashProfile {
    fn default() -> Self {
        let mut options = [u16::MAX; 8];
        // Factory RDP pair, all other option slots unprogrammed.
        options[0] = 0x5aa5;
        Self {
            synthetic_uid: Peripherals::UID_WORDS,
            options,
        }
    }
}

enum Operation {
    Program(usize, u16),
    Erase(std::ops::Range<usize>),
    ProgramOption(usize, u16),
    EraseOptions,
}

#[derive(Default)]
enum Key {
    #[default]
    Initial,
    First,
    Failed,
}

impl Key {
    fn accept(&mut self, value: u32) -> bool {
        *self = match (&*self, value) {
            (Self::Initial, FLASH_KEY1) => Self::First,
            (Self::First, FLASH_KEY2) => {
                *self = Self::Initial;
                return true;
            }
            _ => Self::Failed, // Invalid sequence inhibits further unlocks until reset.
        };
        false
    }
}

pub(super) struct Flash {
    pub(super) acr: u32,
    sr: u32,
    cr: u32,
    ar: u32,
    pub(super) obr: u32,
    wrpr: u32,
    main: Rc<[Cell<u8>]>,
    key: Key,
    optkey: Key,
    profile: FlashProfile,
    pending: Option<Operation>,
}

impl Default for Flash {
    fn default() -> Self {
        Self {
            acr: 0x30,
            sr: 0,
            cr: LOCK,
            ar: 0,
            obr: 0x03ff_fffc,
            wrpr: u32::MAX,
            main: Default::default(),
            key: Key::Initial,
            optkey: Key::Initial,
            profile: FlashProfile::default(),
            pending: None,
        }
    }
}

impl Flash {
    fn reset(&mut self, profile: FlashProfile) {
        let mut error = false;
        let values = profile.options.map(|pair| {
            let [value, inverse] = pair.to_le_bytes();
            if value == !inverse {
                value
            } else {
                error |= pair != u16::MAX;
                0xff
            }
        });
        let protected = profile.options[0] != 0x5aa5;
        let obr = (u32::from_le_bytes([values[1], values[2], values[3], 0]) << 2)
            | ((protected as u32) << 1)
            | error as u32;
        let wrpr = u32::from_le_bytes(values[4..8].try_into().unwrap());
        *self = Self {
            main: self.main.clone(),
            profile,
            obr,
            wrpr,
            ..Self::default()
        };
    }

    fn protected(&self, offset: usize) -> bool {
        // WRP0..30 cover 4 KiB each, WRP31 also covers all higher pages.
        (offset < 4096 && self.obr & 2 != 0) || self.wrpr & (1 << (offset / 4096).min(31)) == 0
    }

    fn mark(&mut self, sys: &System, flag: u32) {
        self.sr |= flag;
        let enable = if flag == EOP { 1 << 12 } else { 1 << 10 };
        if self.cr & enable != 0 {
            sys.p.nvic.borrow_mut().set_intr_pending(FLASH_IRQ);
        }
    }

    fn begin(&mut self, sys: &System, ns: u64, op: Operation) {
        let hz = sys.p.board_hz.get().unwrap_or_else(|| sys.p.rcc_clocks().1);
        let duration = (ns * u64::from(hz)).div_ceil(1_000_000_000);
        sys.p
            .flash_ready
            .set(sys.effective_instruction_count().saturating_add(duration));
        self.pending = Some(op);
    }

    fn complete(&mut self, sys: &System) {
        let deadline = sys.p.flash_ready.get();
        if deadline == 0 || sys.effective_instruction_count() < deadline {
            return;
        }
        sys.p.flash_ready.set(0);
        match self.pending.take().expect("pending flash operation") {
            Operation::Program(i, v) => {
                self.main[i].set(v as u8);
                self.main[i + 1].set((v >> 8) as u8);
            }
            Operation::Erase(range) => {
                for byte in &self.main[range] {
                    byte.set(0xff);
                }
            }
            Operation::ProgramOption(i, v) => {
                if i == 0 && self.obr & 2 != 0 && v == 0x5aa5 {
                    // A change from protected to unprotected erases main memory.
                    for byte in &*self.main {
                        byte.set(0xff);
                    }
                }
                self.profile.options[i] = v;
            }
            Operation::EraseOptions => self.profile.options.fill(u16::MAX),
        }
        self.mark(sys, EOP);
    }

    fn erase(&mut self, sys: &System) {
        let op = match self.cr & MODE {
            PER => {
                let offset = self.ar.wrapping_sub(MAIN) as usize;
                if offset >= self.main.len() {
                    return self.mark(sys, PGERR);
                }
                if self.protected(offset) {
                    return self.mark(sys, WRPRTERR);
                }
                let size = if self.main.len() > 128 * 1024 {
                    2048
                } else {
                    1024
                };
                let start = offset / size * size;
                Operation::Erase(start..(start + size).min(self.main.len()))
            }
            MER => {
                if self.wrpr != u32::MAX || self.obr & 2 != 0 {
                    return self.mark(sys, WRPRTERR);
                }
                Operation::Erase(0..self.main.len())
            }
            OPTER if self.cr & OPTWRE != 0 => Operation::EraseOptions,
            OPTER => return self.mark(sys, WRPRTERR),
            _ => return self.mark(sys, PGERR),
        };
        self.begin(sys, ERASE_NS, op);
    }

    pub(crate) fn program(&mut self, sys: &System, addr: u32, v: u16) {
        self.complete(sys);
        if self.cr & LOCK != 0 || self.pending.is_some() {
            return;
        }
        if addr & 1 != 0 {
            return self.mark(sys, PGERR);
        }
        if (OPT..OPT + 16).contains(&addr) {
            if self.cr & (MODE | OPTWRE) != OPTPG | OPTWRE {
                return self.mark(sys, WRPRTERR);
            }
            let i = ((addr - OPT) / 2) as usize;
            if self.profile.options[i] != u16::MAX {
                return self.mark(sys, PGERR);
            }
            let pair = u16::from_le_bytes([v as u8, !v as u8]);
            let erase = if i == 0 && self.obr & 2 != 0 && pair == 0x5aa5 {
                ERASE_NS
            } else {
                0
            };
            return self.begin(sys, PROGRAM_NS + erase, Operation::ProgramOption(i, pair));
        }
        if self.cr & MODE != PG {
            return;
        }
        let i = addr.wrapping_sub(MAIN) as usize;
        if i + 1 >= self.main.len() {
            return self.mark(sys, PGERR);
        }
        if self.protected(i) {
            return self.mark(sys, WRPRTERR);
        }
        if v != 0 && (self.main[i].get() != 0xff || self.main[i + 1].get() != 0xff) {
            return self.mark(sys, PGERR);
        }
        self.begin(sys, PROGRAM_NS, Operation::Program(i, v));
    }

    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        self.complete(sys);
        match offset {
            0 => self.acr = (v & 0x1f) | ((v & 0x10) << 1),
            4 if self.cr & LOCK != 0 && self.key.accept(v) => self.cr &= !LOCK,
            _ if self.cr & LOCK != 0 => (),
            8 if self.optkey.accept(v) => self.cr |= OPTWRE,
            12 => self.sr &= !(v & (PGERR | WRPRTERR | EOP)),
            _ if self.pending.is_some() => (),
            16 => {
                self.cr = v & (MODE | LOCK | (1 << 10) | (1 << 12) | (self.cr & OPTWRE));
                if v & LOCK != 0 {
                    self.cr = LOCK;
                } else if v & START != 0 {
                    self.erase(sys);
                }
            }
            20 => self.ar = v,
            _ => (),
        }
    }
}

impl Peripherals {
    pub fn flash_profile(&self) -> FlashProfile {
        self.flash.borrow().profile
    }

    /// Apply only on board construction/reset, alongside restoring main flash.
    pub fn restore_flash_profile(&self, profile: FlashProfile) {
        self.flash_ready.set(0);
        self.flash.borrow_mut().reset(profile);
    }

    pub(crate) fn bind_flash(&self, main: Rc<[Cell<u8>]>) {
        let profile = self.flash_profile();
        self.restore_flash_profile(profile);
        self.flash.borrow_mut().main = main;
    }

    pub(crate) fn finish_flash(&self, sys: &System) {
        self.flash.borrow_mut().complete(sys);
    }

    pub(crate) fn flash_store(&self, sys: &System, addr: u32, v: u16) {
        if self.clock_enabled(0x4002_2000) {
            self.flash.borrow_mut().program(sys, addr, v);
        }
    }

    pub(super) fn signature(&self, addr: u32, size: u8) -> Option<u32> {
        let f = self.flash.borrow();
        let data = match addr & !3 {
            0x1fff_f7e0 => (f.main.len() / 1024) as u32,
            a @ 0x1fff_f7e8..=0x1fff_f7f0 => {
                f.profile.synthetic_uid[((a - Self::UID_ADDR) / 4) as usize]
            }
            a @ OPT..=0x1fff_f80c => {
                let i = ((a - OPT) / 2) as usize;
                u32::from(f.profile.options[i]) | (u32::from(f.profile.options[i + 1]) << 16)
            }
            _ => return None,
        };
        Some((data >> ((addr & 3) * 8)) & Self::width_mask(size))
    }
}

pub(super) struct FlashBus;
impl FlashBus {
    pub(super) fn new(name: &str) -> Option<Box<dyn Peripheral>> {
        (name == "FLASH").then(|| Box::new(Self) as Box<dyn Peripheral>)
    }
}

impl Peripheral for FlashBus {
    fn tick(&mut self, sys: &System) {
        sys.p.flash.borrow_mut().complete(sys);
    }
    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        let mut f = sys.p.flash.borrow_mut();
        f.complete(sys);
        match offset {
            0 => f.acr,
            12 => f.sr | u32::from(f.pending.is_some()),
            16 => f.cr,
            20 => f.ar,
            28 => f.obr,
            32 => f.wrpr,
            _ => 0,
        }
    }
    fn write(&mut self, sys: &System, offset: u32, value: u32) {
        if sys.p.clock_enabled(0x4002_2000) {
            sys.p.flash.borrow_mut().write(sys, offset, value);
        }
    }
}
#[cfg(all(test, feature = "stm32f1"))]
mod tests {
    use super::*;
    use crate::{
        cpu::{FlatMemory, Memory},
        Mcu,
    };

    const MAIN: u32 = 0x0800_0000;
    const OPT: u32 = 0x1fff_f800;
    const REG: u32 = 0x4002_2000;
    const SR: u32 = REG + 12;
    const CR: u32 = REG + 16;
    const AR: u32 = REG + 20;
    const BANK: u32 = MAIN + 0x3e800;

    fn board() -> (Mcu, FlatMemory) {
        let board = Mcu::new();
        board.sys().p.board_clock(72_000_000);
        let mem = FlatMemory::new(board.sys.clone(), 256 * 1024, 4096);
        (board, mem)
    }

    fn key(m: &mut FlatMemory, offset: u32) {
        m.write32(REG + offset, FLASH_KEY1);
        m.write32(REG + offset, FLASH_KEY2);
    }

    #[test]
    fn register_map_and_locks() {
        let (_b, mut m) = board();
        assert_eq!(m.read32(SR), 0);
        assert_eq!(m.read32(CR), 128);
        m.write32(CR, 1);
        assert_eq!(m.read32(CR), 128);
        key(&mut m, 4);
        assert_eq!(m.read32(CR), 0);
        assert_eq!(m.read32(REG + 4), 0);
        m.write32(CR, 128);
        m.write32(REG + 4, 0);
        key(&mut m, 4);
        assert_eq!(m.read32(CR), 128);
    }

    #[test]
    fn timed_halfword_is_private_and_coherent() {
        let (b, mut m) = board();
        let (_other, n) = board();
        assert_eq!(m.read32(BANK), u32::MAX);
        m.write16(BANK, 0);
        assert_eq!(m.read32(BANK), u32::MAX);
        key(&mut m, 4);
        m.write32(CR, 1);
        m.write16(BANK, 0x1234);
        assert_eq!(m.read32(SR) & 1, 1);
        b.step_batch(3_779);
        assert_eq!(m.read16(BANK), 0xffff);
        b.step_batch(1);
        assert_eq!(m.read32(SR), 32);
        assert_eq!(m.read16(BANK), 0x1234);
        assert_eq!(m.read16(BANK - MAIN), 0x1234);
        assert_eq!(n.read16(BANK), 0xffff);
        m.write32(SR, 32);
        m.write16(BANK, 0x5678);
        assert_eq!(m.read32(SR), 4);
        assert_eq!(m.read16(BANK), 0x1234);
        m.write32(SR, 4);
        m.write16(BANK, 0);
        b.step_batch(3780);
        assert_eq!(m.read16(BANK), 0);
    }

    #[test]
    fn page_rotation_preserves_neighbor_and_image_owned_descriptors() {
        let (b, mut m) = board();
        let source = vec![0x53; 256 * 1024];
        m.load(&source, MAIN);
        key(&mut m, 4);
        m.write32(CR, 2);
        m.write32(AR, BANK + 60);
        m.write32(CR, 2 | 64);
        b.step_batch(2_159_999);
        assert_eq!(m.read8(BANK), 0x53);
        b.step_batch(1);
        assert_eq!(m.read8(BANK), 0xff);
        assert_eq!(m.read8(BANK + 2047), 0xff);
        assert_eq!(source[0x3e800], 0x53);
        for offset in [0x7000, 0x7800, 0x8000, 0x3e7ff, 0x3f000, 0x3f804] {
            assert_eq!(m.read8(MAIN + offset), 0x53);
        }
    }

    #[test]
    fn synthetic_device_fields_are_not_ram() {
        let (_b, mut m) = board();
        assert_eq!(m.read32(0x1fff_f7e0), 256);
        let uid = m.read32(0x1fff_f7e8);
        assert_ne!(uid, 0);
        m.write32(0x1fff_f7e8, !uid);
        assert_eq!(m.read32(0x1fff_f7e8), uid);
        assert_eq!(m.read8(0xe00f_fff0), 0x0d); // CoreSight CIDR0
        assert_eq!(m.read32(0xe00f_fffc), 0xb1);
        assert_eq!(m.read16(OPT + 2), 0xffff);
    }

    #[test]
    fn options_take_effect_only_on_reset() {
        let (b, mut m) = board();
        m.write32(REG + 28, 0);
        assert!(!b.sys().p.flash_wdg_hw());
        key(&mut m, 4);
        key(&mut m, 8);
        assert_eq!(m.read32(CR) & 512, 512);
        m.write32(CR, 512 | 16);
        m.write16(OPT + 2, 0xfe);
        b.step_batch(3780);
        assert_eq!(m.read16(OPT + 2), 0x01fe);
        assert!(!b.sys().p.flash_wdg_hw());
        b.board_nrst();
        assert!(b.sys().p.flash_wdg_hw());
        assert_eq!(m.read32(CR), 128);
    }

    #[test]
    fn flash_fetch_waits_for_program_but_sram_can_run() {
        for pc in [MAIN, 0x2000_0000] {
            let (b, mut m) = board();
            let mut cpu = crate::cpu::Cpu::new(0x2000_0800, pc | 1);
            // Program a separate halfword and execute MOVS r0,#1 from each bus.
            m.load(&0x2001u16.to_le_bytes(), pc);
            key(&mut m, 4);
            m.write32(CR, 1);
            m.write16(BANK, 0);
            let budget = if pc == MAIN { 3_780 } else { 1 };
            assert_eq!(cpu.run(b.sys(), &mut m, budget), budget);
            assert_eq!(cpu.regs.r[0], u32::from(pc != MAIN));
            if pc == MAIN {
                b.step_batch(budget);
                assert_eq!(cpu.run(b.sys(), &mut m, 1), 1);
                assert_eq!(cpu.regs.r[0], 1);
            }
        }
    }

    #[test]
    fn protected_and_interrupted_operations_never_change_a_byte() {
        let (b, mut m) = board();
        let mut profile = b.sys().p.flash_profile();
        profile.options[7] = 0x807f; // WRP31 includes all high pages.
        b.sys().p.restore_flash_profile(profile);
        m.load(&[0x55; 2048], BANK);
        let snapshot = |m: &FlatMemory| m.flash.iter().map(Cell::get).collect::<Vec<_>>();
        let before = snapshot(&m);
        key(&mut m, 4);
        m.write32(CR, PG);
        m.write16(BANK, 0);
        assert_eq!(m.read32(SR), WRPRTERR);
        for mode in [PER, MER] {
            m.write32(SR, WRPRTERR);
            m.write32(AR, BANK);
            m.write32(CR, START | mode);
            assert_eq!(m.read32(SR), WRPRTERR);
            b.step_batch(3_000_000);
            assert_eq!(snapshot(&m), before);
        }
        // Interrupt an unprotected program with NRST before EOP.
        m.write32(SR, WRPRTERR);
        m.write32(CR, PG);
        m.write16(MAIN + 0x7800, 0);
        b.step_batch(3779);
        b.board_nrst();
        b.step_batch(3_000_000);
        assert_eq!(m.read32(SR), 0);
        assert_eq!(snapshot(&m), before);
    }

    #[test]
    fn synthetic_record_pages_distinguish_erased_invalid_and_initialized() {
        let (b, mut m) = board();
        let header = MAIN + 0x3f804;
        let metadata = MAIN + 0x3f81c;
        assert_eq!(m.read32(header), u32::MAX);
        m.load(&[0; 4], header);
        m.load(&[0x21, 0x43, 0x65, 0x87], metadata);
        // Synthetic fixture, no interpretation of the original record format.
        m.load(b"TEST-PART-0000000000", metadata + 4);
        b.board_nrst();
        assert_eq!(m.read32(header), 0);
        assert_eq!(m.read32(metadata), 0x8765_4321);
        assert_eq!(m.read32(metadata + 4), u32::from_le_bytes(*b"TEST"));
        assert_eq!(m.read32(MAIN + 0x3f834), u32::MAX);
        assert_eq!(m.read32(MAIN + 0x3f000), u32::MAX);
    }
}
