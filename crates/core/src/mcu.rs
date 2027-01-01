//! One microcontroller instance of a described chip: CPU, memory and bus,
//! driven by an event scheduler. Virtual time is the core cycle count
//! (one instruction per cycle); models report their next event and the
//! scheduler runs the CPU in slices up to it. While the core sleeps
//! (WFI/WFE) time jumps straight to the next event.
//!
//! New code of this repository.

use crate::chip::{ChipDesc, CoreKind, RegionKind};
use crate::cpu::{Cpu, FlatMemory, Memory};
use crate::soc::dma::Step;
use crate::system::{StrictError, System};
use std::rc::Rc;

/// Why `run_until` returned.
#[derive(Clone, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum Stop {
    /// Reached the requested cycle.
    Reached,
    /// A host hook asked to stop.
    Host,
    /// The CPU stopped on an instruction it cannot execute or a lockup.
    Fault { pc: u32, op: u32 },
    /// Strict mode recorded an unmapped or unmodelled access.
    Strict(StrictError),
    /// A chip reset was requested: "SYSRESETREQ", "IWDG", "WWDG",
    /// "LPWR" (entering stop or standby with the option byte that forbids
    /// it) or "STANDBY" (a wake-up from standby, which ends in a reset).
    ResetRequest(&'static str),
    /// A data watchpoint tripped (address, 1 write / 2 read); the access
    /// completed and the CPU stands behind it. `resume_watch` continues.
    Watch(u32, u32),
    /// Execution entered a mask ROM without content, or data was read
    /// from it (RTL8762C).
    #[cfg(feature = "rtl8762c")]
    Rom(crate::rtl8762c::rom::RomStop),
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Stats {
    /// Cycles the CPU executed.
    pub executed: u64,
    /// Cycles skipped while the core slept.
    pub slept: u64,
    /// Scheduler slices.
    pub slices: u64,
}

/// The host's side of [`Mcu::run_until`], called with the machine and the
/// cycle it is at.
///
/// It is called at every slice boundary: at least at each event of a model,
/// at a cycle the host asked for, and where a model asked for a new look. It
/// answers with the next cycle it wants to be called at, no later than which
/// it is called again (None: no wish), or with Err to stop the run
/// ([`Stop::Host`]). What the chip did to its pins since the last call is in
/// the event log, each change with its cycle
/// ([`crate::board::Board::take_pin_events`]); a change alone does not end a
/// slice.
pub type HostFn<'a> = dyn FnMut(&System, u64) -> Result<Option<u64>, ()> + 'a;

pub struct Mcu {
    pub chip: &'static ChipDesc,
    pub sys: Rc<System>,
    pub mem: FlatMemory,
    pub cpu: Cpu,
    pub stats: Stats,
    /// Stop at the first strict error (default) instead of recording all.
    pub stop_on_strict: bool,
    /// Profiling aid: when set, runs in chunks of at most 32 instructions
    /// and adds each chunk's instruction count to the PC it started at.
    /// Changes slice boundaries, so traces may differ from a normal run.
    pub profile: Option<std::collections::HashMap<u32, u64>>,
    pub(crate) strict_seen: usize,
    /// Held after a reset with nothing to run (see [`Mcu::system_reset`]).
    pub halted: bool,
    /// System resets so far.
    pub resets: u32,
    /// What a reset during a sector erase leaves in the sector.
    pub torn_erase: TornErase,
    /// Sector erases a reset interrupted so far.
    pub torn_erases: u32,
    erasing: Option<Erasing>,
    /// Host functions standing in for mask ROM code (RTL8762C).
    #[cfg(feature = "rtl8762c")]
    pub rom: crate::rtl8762c::rom::RomHooks,
    /// Stop or standby mode, entered at a cycle.
    low_power: Option<(LowPower, u64)>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LowPower {
    /// Clocks of the core domain off, registers and SRAM kept.
    Stop,
    /// Core domain off: SRAM and registers lost.
    Standby,
}

/// What SRAM holds after standby. Undefined on silicon; a fixed pattern
/// that is neither zero nor erased flash, so software relying on it fails.
const LOST_RAM: u8 = 0xA5;

/// The state of a sector whose erase a reset interrupts. On silicon it is
/// undefined (neither erased nor intact); these are deterministic choices
/// for fault-injection tests.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum TornErase {
    /// Erased in address order in proportion to the elapsed erase time;
    /// the rest keeps its old content.
    #[default]
    Progress,
    /// Fully erased, as if the erase had finished.
    Erased,
    /// Old content kept, as if the erase had not started.
    Untouched,
}

/// The sector erase in progress: its old content and timing.
struct Erasing {
    addr: u32,
    old: Vec<u8>,
    start: u64,
    end: u64,
}

impl Mcu {
    pub fn new(chip: &'static ChipDesc) -> Self {
        let sys = Rc::new(System::new_chip(chip));
        let mut mem = FlatMemory::new(sys.clone(), chip.flash_size as usize, chip.ram_size as usize);
        mem.flash_base = chip.flash_base;
        mem.boot_alias = chip.flash_base == 0x0800_0000;
        mem.ram_base = chip.ram_base;
        if chip.sysmem_size != 0 {
            mem.map_extra(chip.sysmem_base, chip.sysmem_size as usize);
            for w in chip.id_words {
                mem.load(&w.value.to_le_bytes(), w.addr);
            }
        }
        for r in chip.regions() {
            match r.kind {
                RegionKind::Ram => mem.map_extra(r.base, r.size as usize),
                RegionKind::FlashMirror => mem.flash_mirror = Some(r.base),
                RegionKind::OptionalRam | RegionKind::MissingRom => {}
            }
        }
        let mut cpu = Cpu::new(0, 0);
        cpu.deliver_irqs = true;
        cpu.fpu = chip.core == CoreKind::M4F;
        cpu.dsp = chip.core == CoreKind::M4F;
        cpu.v6m = chip.core == CoreKind::M0;
        Mcu {
            chip,
            sys,
            mem,
            cpu,
            stats: Stats::default(),
            stop_on_strict: true,
            profile: None,
            strict_seen: 0,
            halted: false,
            resets: 0,
            torn_erase: TornErase::default(),
            torn_erases: 0,
            erasing: None,
            #[cfg(feature = "rtl8762c")]
            rom: Default::default(),
            low_power: None,
        }
    }

    /// Map an optional RAM region of the chip (zeroed). False: the chip has
    /// no such region, or it is mapped already.
    pub fn map_region(&mut self, name: &str) -> bool {
        let r = self.chip.regions().iter().find(|r| r.name == name && r.kind == RegionKind::OptionalRam);
        match r {
            Some(r) if self.mem.extra.iter().all(|e| e.base != r.base) => {
                self.mem.map_extra(r.base, r.size as usize);
                true
            }
            _ => false,
        }
    }

    /// Load a memory image (an ELF PT_LOAD segment at its load address).
    pub fn load(&mut self, data: &[u8], addr: u32) {
        self.mem.load(data, addr);
    }

    /// Start like a boot loader that hands over to the vector table at
    /// `vtor`: VTOR set, MSP and PC taken from the table.
    pub fn start_at_vector_table(&mut self, vtor: u32) {
        let sp = self.mem.read32(vtor);
        let pc = self.mem.read32(vtor + 4);
        self.sys.p.write(&self.sys, 0xE000_ED08, 4, vtor);
        self.cpu.reset(&self.sys, sp, pc);
        self.cpu.regs.msp = sp;
        self.cpu.deliver_irqs = true;
    }

    pub fn now(&self) -> u64 {
        self.sys.instruction_count()
    }

    /// Virtual time in nanoseconds.
    pub fn ns(&self) -> u64 {
        self.sys.p.soc.clocks.borrow().ns(self.now())
    }

    /// Cycle at which virtual time reaches `ns`.
    pub fn cycle_at_ns(&self, ns: u64) -> u64 {
        self.sys.p.soc.clocks.borrow().cycle_at_ps(ns as u128 * 1000)
    }

    /// The core stands still while time goes on, as behind a long interrupt,
    /// and then goes on where it was.
    pub fn stand_still(&mut self, on: bool) {
        self.halted = on;
        self.cpu.sleeping = on;
    }

    /// Execute one instruction (debugging aid; no event servicing).
    pub fn step(&mut self) -> u32 {
        let sys = self.sys.clone();
        sys.intr.borrow_mut().reset_budget();
        sys.take_resched();
        let n = self.cpu.run(&sys, &mut self.mem, 1);
        sys.batch_progress_store(0);
        sys.advance_instruction_count(n as u64);
        n
    }

    /// Continue after a watchpoint stop.
    pub fn resume_watch(&mut self) {
        self.sys.swd.resume();
    }

    fn check(&mut self) -> Option<Stop> {
        if let Some((a, k)) = self.sys.swd.take_trip() {
            return Some(Stop::Watch(a, k));
        }
        if let Some(f) = self.cpu.fault {
            let op = if f.len == 4 { (f.op1 as u32) << 16 | f.op2 as u32 } else { f.op1 as u32 };
            return Some(Stop::Fault { pc: f.pc, op });
        }
        if let Some(why) = self.sys.p.soc.reset_request.take() {
            return Some(Stop::ResetRequest(why));
        }
        if self.sys.watchdog_reset.get() {
            self.sys.watchdog_reset.set(false);
            return Some(Stop::ResetRequest("SYSRESETREQ"));
        }
        let n = self.sys.strict_errors();
        if n > self.strict_seen {
            let e = self.sys.strict.errors.borrow()[self.strict_seen];
            self.strict_seen = n;
            if self.stop_on_strict {
                return Some(self.rom_data_stop(e.addr).unwrap_or(Stop::Strict(e)));
            }
        }
        None
    }

    /// A system reset (after [`Stop::ResetRequest`], or a board's NRST):
    /// peripherals back to their reset state (see
    /// `Peripherals::system_reset`), memory kept. With `boot` the core
    /// starts from the vector table at that address, as a boot loader
    /// that hands straight over would; without, it stays halted, as
    /// Renode 1.16.1 leaves it and as the stock loader waiting for an
    /// update looks from outside (no code of it is in the image).
    /// `flags` are the RCC_CSR flags of the cause.
    pub fn system_reset(&mut self, flags: u32, boot: Option<u32>) {
        let sys = self.sys.clone();
        self.apply_flash_erases();
        self.interrupt_erase(sys.instruction_count());
        sys.p.system_reset(&sys, flags);
        self.apply_flash_erases();
        self.cpu.reset(&sys, 0, 0);
        self.low_power = None;
        match boot {
            Some(vtor) => {
                self.halted = false;
                self.start_at_vector_table(vtor);
            }
            None => {
                self.halted = true;
                self.cpu.sleeping = true;
            }
        }
        self.resets += 1;
    }

    /// Move the DMA items whose requests are up (see `soc::dma`), at most
    /// a bounded number per slice boundary. Returns whether more may wait.
    fn apply_dma(&mut self) -> bool {
        let sys = self.sys.clone();
        for _ in 0..1024 {
            let Some((name, step)) = sys.p.dma_next(&sys) else { return false };
            let is_bus = |a: u32| (0x4000_0000..0x6000_0000).contains(&a);
            let b = match step {
                Step::Beat(b) => b,
                Step::Fifo(op) => {
                    let a = op.addr & !(op.size - 1);
                    let mut value = 0;
                    match op.write {
                        Some(v) if op.periph || is_bus(a) => sys.p.write(&sys, a, op.size as u8, v),
                        Some(v) => (0..op.size).for_each(|i| self.mem.write8_raw(a + i, (v >> (8 * i)) as u8)),
                        None if op.periph || is_bus(a) => value = sys.p.read(&sys, a, op.size as u8),
                        None => value = (0..op.size).fold(0, |v, i| v | (self.mem.read8_raw(a + i) as u32) << (8 * i)),
                    }
                    sys.p.dma_fifo_done(&sys, name, op, value);
                    continue;
                }
            };
            let v = if b.src_periph || is_bus(b.src) {
                sys.p.read(&sys, b.src, b.src_size as u8)
            } else {
                (0..b.src_size).fold(0u32, |v, i| v | (self.mem.read8_raw(b.src.wrapping_add(i)) as u32) << (8 * i))
            };
            if b.dst_periph || is_bus(b.dst) {
                sys.p.write(&sys, b.dst, b.dst_size as u8, v);
            } else {
                for i in 0..b.dst_size {
                    self.mem.write8_raw(b.dst.wrapping_add(i), (v >> (8 * i)) as u8);
                }
            }
            sys.p.dma_done(&sys, name, b.stream);
        }
        true
    }

    fn apply_flash_erases(&mut self) {
        for (a, l, start, end) in self.sys.p.take_flash_erases() {
            if a.wrapping_sub(self.mem.flash_base) >= self.chip.flash_size {
                // Option bytes, outside the main flash.
                self.mem.fill_sysmem(a, l, 0xFF);
                continue;
            }
            let o = (a - self.mem.flash_base) as usize;
            let old = self.mem.flash[o..o + l as usize].iter().map(std::cell::Cell::get).collect();
            self.erasing = Some(Erasing { addr: a, old, start, end });
            self.mem.flash_erase(a, l);
        }
    }

    /// A reset during a sector erase: leave the sector as `torn_erase`
    /// says.
    fn interrupt_erase(&mut self, now: u64) {
        let Some(e) = self.erasing.take() else { return };
        if now >= e.end {
            return;
        }
        let keep_from = match self.torn_erase {
            TornErase::Erased => return,
            TornErase::Untouched => 0,
            TornErase::Progress => {
                let done = (now - e.start) as u128 * e.old.len() as u128 / (e.end - e.start) as u128;
                done as usize
            }
        };
        let o = (e.addr - self.mem.flash_base) as usize;
        for (cell, &b) in self.mem.flash[o + keep_from..o + e.old.len()].iter().zip(&e.old[keep_from..]) {
            cell.set(b);
        }
        self.torn_erases += 1;
    }

    /// The low-power mode the core is in now, if any (sleep excluded).
    pub fn low_power(&self) -> Option<LowPower> {
        self.low_power.map(|l| l.0)
    }

    /// The core sleeps: enter stop or standby if SLEEPDEEP asks for it
    /// (RM0402 §5.3.5, §5.3.6). Returns false when the entry is ignored
    /// and the core goes on.
    fn enter_low_power(&mut self, now: u64) -> bool {
        let sys = self.sys.clone();
        if self.low_power.is_some() || self.halted || !sys.p.policies.models_stop_mode || !sys.p.in_deep_sleep() {
            return true;
        }
        let standby = sys.p.pwr_cr() & 2 != 0;
        // A pending EXTI line, or the wake-up flag, blocks the entry.
        if sys.p.ext_line_pending() || (standby && sys.p.f4_pwr_csr(&sys) & 1 != 0) {
            return false;
        }
        if sys.p.resets_on_low_power(standby) {
            sys.p.soc.reset_request.set(Some("LPWR"));
        }
        self.low_power = Some((if standby { LowPower::Standby } else { LowPower::Stop }, now));
        true
    }

    /// Whether standby ends now. SRAM and all registers outside the backup
    /// domain are lost; the reset request that follows shows SBF (and WUF).
    fn leave_standby(&mut self) -> bool {
        let sys = self.sys.clone();
        let woken = sys.p.wakeup_pending();
        let reset = sys.p.soc.reset_request.get().is_some();
        if !woken && !reset {
            return false;
        }
        sys.p.end_standby(woken);
        for i in 0..self.chip.ram_size {
            self.mem.write8_raw(self.chip.ram_base + i, LOST_RAM);
        }
        if !reset {
            sys.p.soc.reset_request.set(Some("STANDBY"));
        }
        true
    }

    /// Leave stop mode: the clocks restart on the HSI after the regulator
    /// and flash wake-up time (DS11139, low-power mode wake-up timings).
    fn leave_stop(&mut self, since: u64) {
        let sys = self.sys.clone();
        let now = sys.instruction_count();
        self.low_power = None;
        sys.p.f4_leave_stop(&sys, now - since);
        let cr = sys.p.pwr_cr();
        let tenth_us = match (cr & 1 != 0, cr & (1 << 9) != 0) {
            (false, false) => 129,
            (false, true) => 1049,
            (true, false) => 208,
            (true, true) => 1129,
        };
        let hclk = sys.p.soc.clocks.borrow().current().core_hz as u64;
        let wait = tenth_us * hclk / 10_000_000;
        sys.advance_instruction_count(wait);
        self.stats.slept += wait;
    }

    /// Run until cycle `until`, a stop condition, or `host` returns Err
    /// (see [`HostFn`]).
    pub fn run_until(&mut self, until: u64, host: &mut HostFn<'_>) -> Stop {
        let sys = self.sys.clone();
        loop {
            let now = sys.instruction_count();
            let low_power = self.low_power.is_some();
            if low_power {
                sys.p.f4_stopped_service(&sys, now);
            } else {
                sys.p.service_due(&sys, now);
            }
            self.apply_flash_erases();
            let dma_more = !low_power && sys.p.dma_pending() && self.apply_dma();
            let host_next = match host(&sys, now) {
                Ok(t) => t,
                Err(()) => return Stop::Host,
            };
            if matches!(self.low_power, Some((LowPower::Standby, _))) {
                self.leave_standby();
            }
            if let Some(s) = self.check() {
                return s;
            }
            if now >= until {
                return Stop::Reached;
            }
            let mut next = if dma_more { until.min(now + 1024) } else { until };
            if self.cpu.sleeping && !self.enter_low_power(now) {
                self.cpu.sleeping = false;
                sys.cpu_sleeping.set(false);
            }
            let event = if self.low_power.is_some() { sys.p.f4_stopped_next_event(&sys) } else { sys.p.next_event(&sys) };
            if let Some(t) = event {
                next = next.min(t.max(now + 1));
            }
            if let Some(t) = host_next {
                next = next.min(t.max(now + 1));
            }
            sys.take_resched();
            self.stats.slices += 1;
            // An EXTI line in event mode sets the event register; that ends
            // a sleep entered with WFE.
            let event = sys.p.soc.cpu_event.take();
            if event {
                self.cpu.event = true;
            }
            if self.cpu.sleeping {
                let by_event = event && sys.p.soc.wfe.get();
                let wake = !self.halted
                    && !matches!(self.low_power, Some((LowPower::Standby, _)))
                    && if self.cpu.v6m {
                        self.cpu.v6m_try_wake(&sys)
                    } else {
                        by_event || sys.p.nvic.borrow().has_pending_masked(0, self.cpu.regs.basepri)
                    };
                if wake {
                    self.cpu.sleeping = false;
                    sys.cpu_sleeping.set(false);
                    if by_event {
                        self.cpu.event = false;
                    }
                    if let Some((_, since)) = self.low_power {
                        self.leave_stop(since);
                        // The clocks changed: look at the events again.
                        continue;
                    }
                } else {
                    // Nothing can happen before the next event.
                    sys.advance_instruction_count(next - now);
                    self.stats.slept += next - now;
                    continue;
                }
            }
            sys.intr.borrow_mut().reset_budget();
            let mut budget = (next - now).min(u32::MAX as u64) as u32;
            let pc0 = self.cpu.regs.r[15];
            if self.profile.is_some() {
                budget = budget.min(32);
            }
            let n = self.cpu.run(&sys, &mut self.mem, budget);
            if let Some(p) = self.profile.as_mut() {
                *p.entry(pc0 & !1).or_default() += n as u64;
            }
            sys.batch_progress_store(0);
            sys.advance_instruction_count(n as u64);
            self.stats.executed += n as u64;
            if let Some(s) = self.enter_rom(&sys) {
                return s;
            }
        }
    }
}

/// The run loop's side of a mask ROM, which the RTL8762C has.
#[cfg(feature = "rtl8762c")]
impl Mcu {
    /// The stop for a strict error at `addr`, if that is in the ROM.
    fn rom_data_stop(&mut self, addr: u32) -> Option<Stop> {
        self.sys.p.in_host_rom(addr).then(|| Stop::Rom(self.rom_stop(addr, false)))
    }

    /// The CPU entered the ROM: the host function runs, or the run stops.
    fn enter_rom(&mut self, sys: &System) -> Option<Stop> {
        sys.p.soc.rom_entry.take().and_then(|pc| self.rom_call(pc))
    }
}

#[cfg(not(feature = "rtl8762c"))]
impl Mcu {
    fn rom_data_stop(&mut self, _addr: u32) -> Option<Stop> {
        None
    }

    #[inline]
    fn enter_rom(&mut self, _sys: &System) -> Option<Stop> {
        None
    }
}

/// The runner and the core under it, on chips without a family.
#[cfg(test)]
mod core_tests {
    use super::*;
    use crate::chip::bare::{CORTEX_M0, CORTEX_M4F};
    use crate::test_util::machine::{r, run as run_for, w};

    /// A core spinning in place (`b .`) from a minimal vector table.
    pub(super) fn spinning(chip: &'static ChipDesc) -> Mcu {
        let mut m = Mcu::new(chip);
        let mut img = Vec::new();
        img.extend(0x2000_1000u32.to_le_bytes());
        img.extend(0x0800_0009u32.to_le_bytes());
        img.extend([0xFE, 0xE7]);
        m.load(&img, 0x0800_0000);
        m.start_at_vector_table(0x0800_0000);
        m
    }

    #[test]
    fn two_described_chips_in_one_process_share_nothing() {
        let mut a = spinning(&CORTEX_M4F);
        let mut b = spinning(&CORTEX_M4F);
        w(&a, 0xE000_E100, 1 << 3);
        w(&b, 0xE000_E100, 1 << 4);
        a.mem.write32(0x2000_0000, 1);
        b.mem.write32(0x2000_0000, 2);
        run_for(&mut a, 1_000);
        assert_eq!((r(&a, 0xE000_E100), r(&b, 0xE000_E100)), (1 << 3, 1 << 4));
        assert_eq!((a.mem.read32(0x2000_0000), b.mem.read32(0x2000_0000)), (1, 2));
        assert_eq!((a.now(), b.now()), (1_000, 0));
    }

    #[test]
    fn described_chips_run_on_different_threads_at_the_same_time() {
        let start = std::sync::Barrier::new(2);
        let laps = std::thread::scope(|scope| {
            let run = |chip: &'static ChipDesc, cycles: u64| {
                let start = &start;
                scope.spawn(move || {
                    let mut m = spinning(chip);
                    // adds r0, #1; b back
                    m.mem.load(&[0x01, 0x30, 0xFD, 0xE7], 0x0800_0008);
                    m.cpu.regs.r[0] = 0;
                    start.wait();
                    for _ in 0..cycles / 1_000 {
                        run_for(&mut m, 1_000);
                    }
                    (m.cpu.regs.r[0], m.now())
                })
            };
            let (a, b) = (run(&CORTEX_M4F, 2_000_000), run(&CORTEX_M0, 600_000));
            (a.join().unwrap(), b.join().unwrap())
        });
        assert_eq!(laps, ((1_000_000, 2_000_000), (300_000, 600_000)));
    }

    /// An interrupt handler that uses the FPU saves the interrupted code's
    /// FPSCR in the lazily stacked frame, and the return restores it
    /// (ARMv7-M PreserveFPState, PopStack).
    #[test]
    fn lazy_stacking_keeps_the_interrupted_fpscr() {
        let mut m = Mcu::new(&CORTEX_M4F);
        let mut img = vec![0u8; 0x200];
        let mut put = |at: usize, hw: &[u16]| {
            for (i, h) in hw.iter().enumerate() {
                img[at + 2 * i..at + 2 * i + 2].copy_from_slice(&h.to_le_bytes());
            }
        };
        put(0, &[0x1000, 0x2000, 0x0101, 0x0800]); // SP, reset -> 0x100
        put(0x40 + 4 * 6, &[0x0141, 0x0800]); // IRQ 6 -> 0x140
        // vmsr fpscr, r0; nop x4; vmrs r2, fpscr; b .
        put(0x100, &[0xEEE1, 0x0A10, 0xBF00, 0xBF00, 0xBF00, 0xBF00, 0xEEF1, 0x2A10, 0xE7FE]);
        // vmsr fpscr, r1; bx lr
        put(0x140, &[0xEEE1, 0x1A10, 0x4770]);
        m.load(&img, 0x0800_0000);
        m.start_at_vector_table(0x0800_0000);
        w(&m, 0xE000_ED88, 0xF << 20); // CPACR
        w(&m, 0xE000_E100, 1 << 6);
        m.cpu.regs.r[0] = 0x0240_0000; // DN, RMode = plus infinity
        m.cpu.regs.r[1] = 0x0100_0000; // FZ
        m.step();
        w(&m, 0xE000_E200, 1 << 6);
        run_for(&mut m, 40);
        assert_eq!(m.cpu.fault.map(|f| f.pc), None);
        assert_eq!(m.cpu.regs.r[2], 0x0240_0000);
    }

    /// A handler that returns with its line still asserted is entered again;
    /// after the line drops it is not (ARMv7-M, level-sensitive interrupts).
    #[test]
    fn an_asserted_line_pends_again_after_the_handler() {
        let mut m = Mcu::new(&CORTEX_M4F);
        let mut img = vec![0u8; 0x200];
        let mut put = |at: usize, hw: &[u16]| {
            for (i, h) in hw.iter().enumerate() {
                img[at + 2 * i..at + 2 * i + 2].copy_from_slice(&h.to_le_bytes());
            }
        };
        put(0, &[0x1000, 0x2000, 0x0101, 0x0800]);
        put(0x40 + 4 * 6, &[0x0141, 0x0800]);
        put(0x100, &[0xE7FE]); // b .
        put(0x140, &[0x3401, 0x4770]); // adds r4, #1; bx lr
        m.load(&img, 0x0800_0000);
        m.start_at_vector_table(0x0800_0000);
        m.cpu.regs.r[4] = 0;
        w(&m, 0xE000_E100, 1 << 6);
        m.sys.p.soc.irq_level(&m.sys, 6, 1, true);
        run_for(&mut m, 500);
        let n = m.cpu.regs.r[4];
        assert!(n > 3, "entered {n} times");
        m.sys.p.soc.irq_level(&m.sys, 6, 1, false);
        run_for(&mut m, 100);
        let n = m.cpu.regs.r[4];
        run_for(&mut m, 500);
        assert_eq!(m.cpu.regs.r[4], n);
    }

    #[test]
    fn the_observer_sees_each_exception_entry_and_its_cycle() {
        for chip in [&CORTEX_M4F, &CORTEX_M0] {
            let mut m = Mcu::new(chip);
            let mut img = vec![0u8; 0x200];
            let mut put = |at: usize, hw: &[u16]| {
                for (i, h) in hw.iter().enumerate() {
                    img[at + 2 * i..at + 2 * i + 2].copy_from_slice(&h.to_le_bytes());
                }
            };
            put(0, &[0x1000, 0x2000, 0x0101, 0x0800]);
            put(0x40 + 4 * 6, &[0x0141, 0x0800]); // IRQ 6 -> 0x140
            put(0x100, &[0xE7FE]); // b .
            put(0x140, &[0x4770]); // bx lr
            m.load(&img, 0x0800_0000);
            m.start_at_vector_table(0x0800_0000);
            let seen = Rc::new(std::cell::RefCell::new(Vec::new()));
            let log = seen.clone();
            m.cpu.exception_observer = Some(Box::new(move |number, cycle| log.borrow_mut().push((number, cycle))));
            w(&m, 0xE000_E100, 1 << 6);
            run_for(&mut m, 100);
            assert!(seen.borrow().is_empty(), "{}", chip.name);
            w(&m, 0xE000_E200, 1 << 6);
            run_for(&mut m, 100);
            let seen = seen.borrow();
            assert_eq!(seen.len(), 1, "{}", chip.name);
            assert_eq!(seen[0].0, 16 + 6, "{}: the exception number", chip.name);
            assert!((100..=200).contains(&seen[0].1), "{}: at cycle {}", chip.name, seen[0].1);
        }
    }

    #[test]
    fn systick_without_tickint_counts_but_raises_nothing() {
        for (csr, want) in [(5, false), (7, true)] {
            let mut m = spinning(&CORTEX_M4F);
            m.cpu.regs.primask = 1;
            w(&m, 0xE000_E014, 99);
            w(&m, 0xE000_E018, 0);
            w(&m, 0xE000_E010, csr);
            run_for(&mut m, 500);
            assert_eq!(r(&m, 0xE000_ED04) & (1 << 26) != 0, want, "PENDSTSET");
            assert_ne!(r(&m, 0xE000_E010) & (1 << 16), 0, "COUNTFLAG");
        }
    }

    #[test]
    fn reads_at_address_zero_see_the_flash() {
        let mut m = spinning(&CORTEX_M4F);
        assert_eq!(m.mem.read32(0), 0x2000_1000, "initial SP through the boot alias");
        assert_eq!(m.mem.read16(8), 0xE7FE);
        assert_eq!(m.mem.read8(4), 0x09);
        assert_eq!(m.mem.bad.get(), None);
        run_for(&mut m, 100);
    }
}

#[cfg(all(test, feature = "stm32f4"))]
mod tests {
    use super::*;
    use super::core_tests::spinning;
    use crate::chip::STM32F412RE;
    use crate::test_util::machine::{r, run as run_for, w};

    const FLASH_CR: u32 = 0x4002_3C10;

    #[test]
    fn an_unlocked_flash_cr_modify_does_not_lock_again() {
        let m = Mcu::new(&STM32F412RE);
        assert_eq!(r(&m, FLASH_CR) >> 31, 1, "locked at reset");
        w(&m, 0x4002_3C04, 0x4567_0123);
        w(&m, 0x4002_3C04, 0xCDEF_89AB);
        let cr = r(&m, FLASH_CR);
        assert_eq!(cr >> 31, 0, "unlocked");
        // A read-modify-write sets SER without touching LOCK.
        w(&m, FLASH_CR, cr | 2);
        assert_eq!(r(&m, FLASH_CR), 2);
    }

    #[test]
    fn a_system_reset_restores_peripherals_and_keeps_memory() {
        let mut m = Mcu::new(&STM32F412RE);
        m.mem.load(&[0x5A], 0x2000_0000);
        // TIM5 ARR, GPIOA MODER, VTOR, RCC APB1ENR, NVIC ISER0, PRIMASK.
        w(&m, 0x4002_3840, 1 << 3);
        w(&m, 0x4000_0C2C, 1234);
        w(&m, 0x4002_0000, 0x5555_5555);
        w(&m, 0xE000_ED08, 0x0800_C000);
        w(&m, 0xE000_E100, 1 << 6);
        m.sys.set_intr_masks(1, 0);
        m.system_reset(crate::f4::rcc::CSR_SFTRSTF | crate::f4::rcc::CSR_PINRSTF, None);
        assert_eq!(r(&m, 0x4002_3840), 0x400, "APB1ENR: RTCAPBEN is set out of reset");
        // Its clock is off again: nothing answers until it is enabled.
        assert_eq!(r(&m, 0x4000_0C2C), 0);
        w(&m, 0x4002_3840, 1 << 3 | 1 << 10);
        w(&m, 0x4002_3830, 1);
        assert_eq!(r(&m, 0x4000_0C2C), 0xFFFF_FFFF, "TIM5 ARR");
        assert_eq!(r(&m, 0x4002_0000), 0xA800_0000, "GPIOA MODER (debug pins AF)");
        assert_eq!(r(&m, 0xE000_ED08), 0, "VTOR");
        assert_eq!(r(&m, 0xE000_E100), 0, "ISER0");
        assert_eq!(m.sys.irq.primask.get(), 0);
        let csr = r(&m, 0x4002_3874);
        assert_eq!(csr & (1 << 28), 1 << 28, "SFTRSTF");
        assert_eq!(m.mem.read8(0x2000_0000), 0x5A, "SRAM kept");
        assert!(m.halted);
        assert_eq!(m.resets, 1);
    }

    /// Reset flags add up until firmware clears them. A power-on reset leaves only
    /// its own, on every family.
    #[cfg(all(feature = "stm32f0", feature = "gd32f30x"))]
    #[test]
    fn a_power_on_leaves_only_its_own_reset_flags() {
        use crate::chip::{GD32F303RC, STM32F030C8};
        const WATCHDOG: u32 = 1 << 29;
        const SOFTWARE: u32 = 1 << 28;
        for (chip, csr, power) in [
            (&STM32F412RE, 0x4002_3874, 0x0E00_0000),
            (&GD32F303RC, 0x4002_1024, 0x0C00_0000),
            (&STM32F030C8, 0x4002_1024, 0x0C80_0000),
        ] {
            let mut m = Mcu::new(chip);
            let flags = |m: &Mcu| r(m, csr) & 0xFF80_0000;
            assert_eq!(flags(&m), power, "{}: at first", chip.name);
            m.system_reset(WATCHDOG, None);
            m.system_reset(SOFTWARE, None);
            assert_eq!(flags(&m), power | WATCHDOG | SOFTWARE, "{}: nobody cleared them", chip.name);
            m.system_reset(power & 0x0F00_0000, None);
            assert_eq!(flags(&m), power, "{}: power-on", chip.name);
        }
    }

    #[test]
    fn core_registers_follow_the_implemented_bits() {
        let m = Mcu::new(&STM32F412RE);
        // Four priority bits.
        w(&m, 0xE000_E400, 0xFFFF_FFFF);
        assert_eq!(r(&m, 0xE000_E400), 0xF0F0_F0F0);
        // A bit-band write leaves the other bits of the word alone.
        w(&m, 0x4002_3830, 1 << 22); // DMA2EN
        w(&m, 0x4200_0000 + 0x23830 * 32, 1); // GPIOAEN
        assert_eq!(r(&m, 0x4002_3830), 1 << 22 | 1);
        assert_eq!(r(&m, 0x4200_0000 + 0x23830 * 32 + 22 * 4), 1);
    }

    #[test]
    fn dma_moves_usart_receive_bytes_into_a_circular_buffer() {
        let mut m = spinning(&STM32F412RE);
        // Clocks of DMA2 and USART6; USART6 at 115200 Bd from 16 MHz.
        w(&m, 0x4002_3830, 1 << 22);
        w(&m, 0x4002_3844, 1 << 5);
        let u = 0x4001_1400;
        w(&m, u + 0x08, 139);
        w(&m, u + 0x14, 1 << 6); // DMAR
        w(&m, u + 0x0C, (1 << 13) | (1 << 2)); // UE, RE
        // DMA2 stream 1, channel 5, peripheral to memory, MINC, CIRC,
        // half and full transfer interrupts, 4 items.
        let s1 = 0x4002_6400 + 0x10 + 0x18;
        w(&m, s1 + 0x04, 4);
        w(&m, s1 + 0x08, u + 0x04);
        w(&m, s1 + 0x0C, 0x2000_0100);
        w(&m, s1, (5 << 25) | (1 << 10) | (1 << 8) | (1 << 4) | (1 << 3) | 1);
        for b in [0x11u8, 0x22, 0x33, 0x44, 0x55, 0x66] {
            m.sys.p.st.uart_rx.borrow_mut()[6].push_back(b);
        }
        m.sys.p.rx_byte(&m.sys, u, 0);
        // Six frames of 10 bits at 115200 Bd: about 8.4k cycles at 16 MHz.
        run_for(&mut m, 12_000);
        let ram: Vec<u8> = (0..4).map(|i| m.mem.read8(0x2000_0100 + i)).collect();
        assert_eq!(ram, [0x55, 0x66, 0x33, 0x44], "wrapped after four items");
        assert_eq!(r(&m, s1 + 0x04), 2, "NDTR reloaded and two items in");
        assert_eq!(r(&m, s1) & 1, 1, "still enabled (circular)");
        // LISR stream 1: HTIF (bit 10) and TCIF (bit 11).
        assert_eq!(r(&m, 0x4002_6400) & (3 << 10), 3 << 10);
        w(&m, 0x4002_6408, 3 << 10);
        assert_eq!(r(&m, 0x4002_6400) & (3 << 10), 0, "cleared by LIFCR");
        assert_eq!(m.sys.strict_errors(), 0);
    }

    /// Three bytes arrive while nobody reads DR: the part keeps the first
    /// and sets ORE; the FIFO mode (Renode's UART) keeps all three, and
    /// paces them at 115200 Bd although BRR says 32.9 kBd.
    #[test]
    fn usart_receive_overruns_unless_the_fifo_mode_is_on() {
        for fifo in [false, true] {
            let mut m = spinning(&STM32F412RE);
            w(&m, 0x4002_3844, 1 << 4);
            let u = 0x4001_1000;
            m.sys.p.st.uart_rx_fifo.set(if fifo { 1 << 1 } else { 0 });
            w(&m, u + 0x08, 0x1E6);
            w(&m, u + 0x0C, (1 << 13) | (1 << 2));
            m.sys.p.st.uart_rx.borrow_mut()[1].extend([0x31u8, 0x32, 0x33]);
            m.sys.p.rx_byte(&m.sys, u, 0);
            // Three frames at 115200 Bd take 4.2k cycles at 16 MHz; at
            // 32.9 kBd one takes 4.9k.
            run_for(&mut m, 5_000);
            let sr = r(&m, u);
            if fifo {
                assert_eq!(sr & (1 << 3), 0, "no ORE");
                let got: Vec<u32> = (0..3).map(|_| r(&m, u + 0x04)).collect();
                assert_eq!(got, [0x31, 0x32, 0x33]);
                assert_eq!(r(&m, u) & (1 << 5), 0, "RXNE clear once empty");
            } else {
                assert_eq!(sr & (1 << 3 | 1 << 5), 1 << 5, "one byte in at the BRR rate, no ORE yet");
                run_for(&mut m, 12_000);
                assert_ne!(r(&m, u) & (1 << 3), 0, "ORE");
                assert_eq!(r(&m, u + 0x04), 0x31, "the first byte kept");
            }
        }
    }

    #[test]
    fn dma_memory_to_memory_copies_at_once_and_stops() {
        let mut m = spinning(&STM32F412RE);
        w(&m, 0x4002_3830, 1 << 22);
        for (i, b) in [1u8, 2, 3, 4, 5, 6, 7, 8].iter().enumerate() {
            m.mem.write8(0x2000_0200 + i as u32, *b);
        }
        let s0 = 0x4002_6400 + 0x10;
        w(&m, s0 + 0x04, 2);
        w(&m, s0 + 0x08, 0x2000_0200);
        w(&m, s0 + 0x0C, 0x2000_0300);
        // Memory to memory, word sizes, both increments.
        w(&m, s0, (2 << 6) | (1 << 9) | (1 << 10) | (2 << 11) | (2 << 13) | 1);
        run_for(&mut m, 10);
        assert_eq!(m.mem.read32(0x2000_0300), 0x0403_0201);
        assert_eq!(m.mem.read32(0x2000_0304), 0x0807_0605);
        assert_eq!(r(&m, s0) & 1, 0, "disabled at the end");
        assert_eq!(r(&m, 0x4002_6400) & (1 << 5), 1 << 5, "TCIF0");
    }

    #[test]
    fn the_rtc_counts_on_the_lsi_and_survives_a_system_reset() {
        let mut m = spinning(&STM32F412RE);
        // PWR clock, DBP, LSI on, RTCSEL = LSI, RTCEN.
        w(&m, 0x4002_3840, 1 << 28 | 1 << 10);
        w(&m, 0x4000_7000, 1 << 8);
        w(&m, 0x4002_3874, 1);
        w(&m, 0x4002_3870, (2 << 8) | (1 << 15));
        // Unlock, init mode, prescalers for 32 kHz (125 x 256), 12:34:56
        // on 2024-12-31 (a Tuesday).
        let rtc = 0x4000_2800;
        w(&m, rtc + 0x24, 0xCA);
        w(&m, rtc + 0x24, 0x53);
        w(&m, rtc + 0x0C, 1 << 7);
        run_for(&mut m, 2000); // INITF after two RTCCLK periods
        assert_ne!(r(&m, rtc + 0x0C) & (1 << 6), 0, "INITF");
        w(&m, rtc + 0x10, (124 << 16) | 255);
        w(&m, rtc + 0x00, 0x0012_3456);
        w(&m, rtc + 0x04, 0x0024_5231);
        w(&m, rtc + 0x0C, 0);
        w(&m, rtc + 0x24, 0xFF);
        // Three seconds at 16 MHz.
        run_for(&mut m, 48_000_000);
        assert_eq!(r(&m, rtc), 0x0012_3459);
        w(&m, rtc + 0x50, 0xBEEF);
        m.system_reset(crate::f4::rcc::CSR_SFTRSTF, Some(0x0800_0000));
        assert_eq!(r(&m, rtc + 0x50), 0xBEEF, "backup register kept");
        assert_eq!(r(&m, rtc + 0x04), 0x0024_5231, "date kept");
        // Write-protected again (DBP cleared by the reset).
        w(&m, rtc + 0x50, 1);
        assert_eq!(r(&m, rtc + 0x50), 0xBEEF);
    }

    /// Unlock the flash interface and start erasing sector 2 (0x08008000,
    /// 16 KiB) with parallelism `psize`; the sector holds 0x00 first.
    fn start_sector2_erase(m: &mut Mcu, psize: u32) {
        m.load(&[0u8; 0x4000], 0x0800_8000);
        w(m, 0x4002_3C04, 0x4567_0123);
        w(m, 0x4002_3C04, 0xCDEF_89AB);
        let cr = (psize << 8) | (2 << 3) | 2;
        w(m, FLASH_CR, cr);
        w(m, FLASH_CR, cr | (1 << 16));
    }
    const FLASH_SR_BSY: u32 = 1 << 16;
    const MS: u64 = 16_000; // cycles at 16 MHz

    #[test]
    fn the_sector_erase_time_follows_the_parallelism() {
        for (psize, ms) in [(0, 400), (1, 300), (2, 250)] {
            let mut m = spinning(&STM32F412RE);
            start_sector2_erase(&mut m, psize);
            run_for(&mut m, (ms - 1) * MS);
            assert_ne!(r(&m, 0x4002_3C0C) & FLASH_SR_BSY, 0, "x{} busy before {ms} ms", 8 << psize);
            run_for(&mut m, 2 * MS);
            assert_eq!(r(&m, 0x4002_3C0C) & FLASH_SR_BSY, 0, "x{} done after {ms} ms", 8 << psize);
            assert_eq!(m.mem.read32(0x0800_8000), 0xFFFF_FFFF);
        }
        assert_eq!(crate::f4::flash::erase_us(5, 0), 2_000_000);
        assert_eq!(crate::f4::flash::erase_us(4, 1), 700_000);
    }

    #[test]
    fn a_reset_during_an_erase_leaves_the_sector_torn() {
        let sector = |m: &Mcu| -> (usize, usize) {
            let erased = (0..0x4000u32).filter(|i| m.mem.read8(0x0800_8000 + i) == 0xFF).count();
            (erased, 0x4000 - erased)
        };
        // x32: 250 ms; reset after 100 ms (40 %).
        let mut m = spinning(&STM32F412RE);
        start_sector2_erase(&mut m, 2);
        run_for(&mut m, 100 * MS);
        m.system_reset(crate::f4::rcc::CSR_SFTRSTF, Some(0x0800_0000));
        let (erased, kept) = sector(&m);
        assert!((erased as i64 - 0x4000 * 4 / 10).abs() < 64, "erased {erased}, kept {kept}");
        assert_eq!(m.mem.read8(0x0800_8000), 0xFF, "erased from the start");
        assert_eq!(m.mem.read8(0x0800_BFFF), 0x00, "old content at the end");
        assert_eq!(m.torn_erases, 1);

        let mut m = spinning(&STM32F412RE);
        m.torn_erase = TornErase::Untouched;
        start_sector2_erase(&mut m, 2);
        run_for(&mut m, 100 * MS);
        m.system_reset(crate::f4::rcc::CSR_SFTRSTF, Some(0x0800_0000));
        assert_eq!(sector(&m), (0, 0x4000));

        // A reset after the erase finished changes nothing.
        let mut m = spinning(&STM32F412RE);
        start_sector2_erase(&mut m, 2);
        run_for(&mut m, 260 * MS);
        m.system_reset(crate::f4::rcc::CSR_SFTRSTF, Some(0x0800_0000));
        assert_eq!(sector(&m), (0x4000, 0));
        assert_eq!(m.torn_erases, 0);
    }
}

