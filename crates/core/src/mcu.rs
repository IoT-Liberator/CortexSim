//! One microcontroller instance of a described chip: CPU, memory and bus,
//! driven by an event scheduler. Virtual time is the core cycle count
//! (one instruction per cycle); models report their next event and the
//! scheduler runs the CPU in slices up to it. While the core sleeps
//! (WFI/WFE) time jumps straight to the next event.
//!
//! New code of this repository.

use crate::chip::{ChipDesc, CoreKind};
use crate::cpu::{Cpu, FlatMemory, Memory};
use crate::system::{StrictError, System};
use std::rc::Rc;

/// Why `run_until` returned.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Stop {
    /// Reached the requested cycle.
    Reached,
    /// A host hook asked to stop.
    Host,
    /// The CPU stopped on an instruction it cannot execute or a lockup.
    Fault { pc: u32, op: u32 },
    /// Strict mode recorded an unmapped or unmodelled access.
    Strict(StrictError),
    /// SYSRESETREQ or the independent watchdog requested a chip reset.
    ResetRequest(&'static str),
    /// A data watchpoint tripped (address, 1 write / 2 read); the access
    /// completed and the CPU stands behind it. `resume_watch` continues.
    Watch(u32, u32),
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
    strict_seen: usize,
    /// Held after a reset with nothing to run (see [`Mcu::system_reset`]).
    pub halted: bool,
    /// System resets so far.
    pub resets: u32,
}

impl Mcu {
    pub fn new(chip: &'static ChipDesc) -> Self {
        let sys = Rc::new(System::new_chip(chip));
        let mut mem = FlatMemory::new(sys.clone(), chip.flash_size as usize, chip.ram_size as usize);
        mem.flash_base = chip.flash_base;
        mem.ram_base = chip.ram_base;
        // Erased flash reads 0xFF.
        mem.flash.iter_mut().for_each(|b| *b = 0xFF);
        if chip.sysmem_size != 0 {
            mem.map_extra(chip.sysmem_base, chip.sysmem_size as usize);
            for w in chip.id_words {
                mem.load(&w.value.to_le_bytes(), w.addr);
            }
        }
        let mut cpu = Cpu::new(0, 0);
        cpu.deliver_irqs = true;
        cpu.fpu = chip.core == CoreKind::M4F;
        cpu.dsp = chip.core == CoreKind::M4F;
        cpu.v6m = chip.core == CoreKind::M0;
        Mcu { chip, sys, mem, cpu, stats: Stats::default(), stop_on_strict: true, profile: None, strict_seen: 0, halted: false, resets: 0 }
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
        self.sys.p.f4.clocks.borrow().ns(self.now())
    }

    /// Cycle at which virtual time reaches `ns`.
    pub fn cycle_at_ns(&self, ns: u64) -> u64 {
        self.sys.p.f4.clocks.borrow().cycle_at_ps(ns as u128 * 1000)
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
        if let Some(why) = self.sys.p.f4.reset_request.take() {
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
                return Some(Stop::Strict(e));
            }
        }
        None
    }

    /// A system reset (after [`Stop::ResetRequest`], or a board's NRST):
    /// peripherals back to their reset state (see
    /// `Peripherals::f4_system_reset`), memory kept. With `boot` the core
    /// starts from the vector table at that address, as a boot loader
    /// that hands straight over would; without, it stays halted, as
    /// Renode 1.16.1 leaves it and as the stock loader waiting for an
    /// update looks from outside (no code of it is in the image).
    /// `flags` are the RCC_CSR flags of the cause.
    pub fn system_reset(&mut self, flags: u32, boot: Option<u32>) {
        let sys = self.sys.clone();
        sys.p.f4_system_reset(&sys, flags);
        self.apply_flash_erases();
        self.cpu.reset(&sys, 0, 0);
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

    fn apply_flash_erases(&mut self) {
        let reqs: Vec<(u32, u32)> = self.sys.p.f4.flash_erase_req.borrow_mut().drain(..).collect();
        for (a, l) in reqs {
            self.mem.flash_erase(a, l);
        }
    }

    /// Run until cycle `until`, a stop condition, or `host` returns false.
    /// `host(mcu_now)` is called at every slice boundary and returns the
    /// next cycle it wants to be called at (None: no wish) or Err to stop.
    pub fn run_until(
        &mut self,
        until: u64,
        host: &mut dyn FnMut(&System, u64) -> Result<Option<u64>, ()>,
    ) -> Stop {
        let sys = self.sys.clone();
        loop {
            let now = sys.instruction_count();
            sys.p.service_due(&sys, now);
            self.apply_flash_erases();
            let host_next = match host(&sys, now) {
                Ok(t) => t,
                Err(()) => return Stop::Host,
            };
            if let Some(s) = self.check() {
                return s;
            }
            if now >= until {
                return Stop::Reached;
            }
            let mut next = until;
            if let Some(t) = sys.p.next_event(&sys) {
                next = next.min(t.max(now + 1));
            }
            if let Some(t) = host_next {
                next = next.min(t.max(now + 1));
            }
            sys.take_resched();
            self.stats.slices += 1;
            if self.cpu.sleeping {
                let wake = !self.halted && sys.p.nvic.borrow().has_pending_masked(0, self.cpu.regs.basepri);
                if wake {
                    self.cpu.sleeping = false;
                    sys.cpu_sleeping.set(false);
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
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::chip::STM32F412RE;

    fn w(m: &Mcu, a: u32, v: u32) {
        m.sys.p.write(&m.sys, a, 4, v);
    }
    fn r(m: &Mcu, a: u32) -> u32 {
        m.sys.p.read(&m.sys, a, 4)
    }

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
        assert_eq!(r(&m, 0x4002_3840), 0, "APB1ENR");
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
}
