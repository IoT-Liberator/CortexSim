//! ARMv6-M (Cortex-M0) execution: strict decoder, exception model and run
//! loop. Written against DDI 0419 (ARMv6-M Architecture Reference Manual)
//! and entered from [`Cpu::run`] when `Cpu::v6m` is set, so the ARMv7-M
//! paths pay one test per slice and share none of this.
//!
//! Differences from ARMv7-M that this file owns:
//! - only the ARMv6-M encodings exist (A5.2, A5.3); all others are
//!   UNDEFINED and take HardFault, as does every other fault (B1.5);
//! - an access that is not naturally aligned always faults (A3.2.1);
//! - the stack pointers are word aligned, the frame is always 8-byte
//!   aligned (STKALIGN is RAO), the vector table is at address 0 and goes
//!   through the chip's memory remap;
//! - a fault or an SVC that cannot be taken at the current execution
//!   priority escalates to HardFault; at priority -1 or -2 it is a lockup,
//!   reported as `Cpu::fault` (the run stops: silicon would sit there
//!   until a reset or NMI);
//! - no unprivileged state, BASEPRI, FAULTMASK, IT, exclusives, MPU or
//!   bit-band aliases.
//!
//! UNPREDICTABLE encodings are reported in strict mode (address of the
//! instruction, "unmodelled") and then behave in the obvious way.
//!
//! `r[15]` holds the address of the next instruction with EPSR.T in bit 0.

use super::{Cpu, CpuFault, ExcEntry, FlatMemory, Memory};
use crate::peripherals::nvic::irq;
use crate::system::{StrictKind, WasmSystem};

/// Why an instruction did not complete. Nothing was retired.
enum Abort {
    /// A synchronous fault: HardFault with this instruction as return address.
    Fault,
    /// The flash is busy until this cycle; the bus stalls the core.
    Stall(u64),
}
type Res<T> = Result<T, Abort>;

const N: u32 = 1 << 31;
const Z: u32 = 1 << 30;
const C: u32 = 1 << 29;
const V: u32 = 1 << 28;

const SCR: u32 = 0xE000_ED10;

fn add_c(a: u32, b: u32, c: bool) -> (u32, bool, bool) {
    let (r, c1) = a.overflowing_add(b);
    let (r, c2) = r.overflowing_add(u32::from(c));
    (r, c1 | c2, (!(a ^ b) & (a ^ r)) >> 31 != 0)
}

/// Width of an instruction from its first halfword (A5.1).
fn wide(op: u16) -> bool {
    op >= 0xE800
}

impl Cpu {
    // ---- memory ---------------------------------------------------------

    /// Address 0 onwards shows flash, system memory or SRAM (the chip's
    /// boot/remap selection).
    fn v6m_remap(&self, sys: &WasmSystem, mem: &FlatMemory, a: u32) -> u32 {
        match sys.p.soc.core.mem_mode.get() {
            3 if a < mem.ram.len() as u32 => mem.ram_base + a,
            0 | 2 if a < mem.flash.len() as u32 => mem.flash_base + a,
            1 => sys.p.soc.core.system_memory.get() + a,
            _ => a,
        }
    }

    fn v6m_flash_ready(sys: &WasmSystem) -> Res<()> {
        let until = sys.p.soc.core.flash_busy_until.get();
        if until > sys.effective_instruction_count() { Err(Abort::Stall(until)) } else { Ok(()) }
    }

    fn v6m_load(&self, sys: &WasmSystem, mem: &FlatMemory, addr: u32, size: u8) -> Res<u32> {
        if addr & (size as u32 - 1) != 0 {
            return Err(Abort::Fault);
        }
        let a = if addr < 0x0800_0000 { self.v6m_remap(sys, mem, addr) } else { addr };
        if sys.watch_on() {
            sys.swd.check_watch(addr, size as u32, false);
        }
        let le = |b: &dyn Fn(usize) -> u8| (0..size as usize).fold(0u32, |v, i| v | u32::from(b(i)) << (8 * i));
        let o = a.wrapping_sub(mem.ram_base) as usize;
        if o < mem.ram.len() {
            return Ok(le(&|i| mem.ram[o + i]));
        }
        let o = a.wrapping_sub(mem.flash_base) as usize;
        if o < mem.flash.len() {
            Self::v6m_flash_ready(sys)?;
            return Ok(le(&|i| mem.flash[o + i].get()));
        }
        if (0x4000_0000..0x6000_0000).contains(&a) || (0xE000_0000..0xE010_0000).contains(&a) {
            let v = sys.p.read(sys, a, size);
            return if sys.p.soc.core.bus_error.take() { Err(Abort::Fault) } else { Ok(v) };
        }
        if let Some(v) = sys.p.soc.core.option_read(a, size) {
            Self::v6m_flash_ready(sys)?;
            return Ok(v);
        }
        if let Some(r) = mem.extra.iter().find(|r| a >= r.base && a - r.base < r.data.len() as u32) {
            let o = (a - r.base) as usize;
            if o + size as usize <= r.data.len() {
                return Ok(le(&|i| r.data[o + i]));
            }
        }
        mem.bad.set(Some(a));
        sys.strict_record(a, false, StrictKind::Unmapped);
        // System memory exists but its content is not known.
        if (0x1FFF_0000..0x1FFF_F800).contains(&a) { Ok(0) } else { Err(Abort::Fault) }
    }

    fn v6m_store(&self, sys: &WasmSystem, mem: &mut FlatMemory, addr: u32, size: u8, v: u32) -> Res<()> {
        if addr & (size as u32 - 1) != 0 {
            return Err(Abort::Fault);
        }
        let a = if addr < 0x0800_0000 { self.v6m_remap(sys, mem, addr) } else { addr };
        let o = a.wrapping_sub(mem.ram_base) as usize;
        if o < mem.ram.len() {
            if sys.watch_on() {
                sys.swd.check_watch(addr, size as u32, true);
            }
            mem.ram[o..o + size as usize].copy_from_slice(&v.to_le_bytes()[..size as usize]);
            return Ok(());
        }
        let in_flash = a.wrapping_sub(mem.flash_base) < mem.flash.len() as u32;
        if in_flash {
            Self::v6m_flash_ready(sys)?;
            match size {
                1 => mem.write8(a, v as u8),
                2 => mem.write16(a, v as u16),
                _ => mem.write32(a, v),
            }
        } else if (0x4000_0000..0x6000_0000).contains(&a) || (0xE000_0000..0xE010_0000).contains(&a) {
            if sys.watch_on() {
                sys.swd.check_watch(addr, size as u32, true);
            }
            sys.p.write(sys, a, size, v);
        } else if sys.p.soc.core.option_read(a, size).is_some() {
            Self::v6m_flash_ready(sys)?;
            sys.p.chip_flash_store(sys, a, size as u32, v, &[]);
        } else {
            mem.bad.set(Some(a));
            sys.strict_record(a, true, StrictKind::Unmapped);
            return Err(Abort::Fault);
        }
        if sys.p.soc.core.bus_error.take() { Err(Abort::Fault) } else { Ok(()) }
    }

    /// Instruction fetch. Peripheral, device and system space is
    /// execute-never (B3.1).
    fn v6m_fetch(&self, sys: &WasmSystem, mem: &FlatMemory, pc: u32) -> Res<u16> {
        if (0x4000_0000..0x6000_0000).contains(&pc) || pc >= 0xA000_0000 {
            return Err(Abort::Fault);
        }
        self.v6m_load(sys, mem, pc, 2).map(|v| v as u16)
    }

    // ---- exceptions -----------------------------------------------------

    fn v6m_lockup(&mut self, pc: u32, op: u16) {
        self.fault = Some(CpuFault { pc, op1: op, op2: 0, len: 2 });
    }

    /// The execution priority (B1.5.4) including PRIMASK.
    fn v6m_priority(&self, sys: &WasmSystem) -> i16 {
        let p = sys.p.nvic.borrow().current_priority(0);
        if self.regs.primask & 1 != 0 { p.min(0) } else { p }
    }

    /// Take the synchronous exception `n`, escalating to HardFault.
    fn v6m_sync_exception(&mut self, sys: &WasmSystem, mem: &mut FlatMemory, n: i32, pc: u32, ret: u32, op: u16) {
        let cur = self.v6m_priority(sys);
        let n = if n != irq::HARD_FAULT && sys.p.nvic.borrow().effective_priority(n) >= cur { irq::HARD_FAULT } else { n };
        if n == irq::HARD_FAULT && cur <= -1 {
            return self.v6m_lockup(pc, op);
        }
        sys.p.nvic.borrow_mut().push_active(n);
        self.v6m_enter(sys, mem, n, ret);
    }

    /// Exception entry (B1.5.6): stack the frame, switch to Handler mode,
    /// fetch the vector. `ret` carries EPSR.T in bit 0. The active-priority
    /// entry is already pushed.
    fn v6m_enter(&mut self, sys: &WasmSystem, mem: &mut FlatMemory, n: i32, ret: u32) {
        let vector = (16 + n) as u32;
        if let Some(l) = self.exc_log.as_mut() {
            l.push((n, ret, self.regs.r[13]));
        }
        self.observe_entry(sys, vector);
        self.v6m_wake(sys);
        self.event = true;
        let was_psp = self.ipsr == 0 && self.regs.control & 2 != 0;
        let sp = self.regs.r[13];
        let frame = sp.wrapping_sub(0x20) & !7;
        let xpsr = (self.regs.xpsr & (N | Z | C | V)) | (ret & 1) << 24 | (sp >> 2 & 1) << 9 | self.ipsr;
        let r = &self.regs.r;
        let words = [r[0], r[1], r[2], r[3], r[12], r[14], ret & !1, xpsr];
        for (i, w) in words.into_iter().enumerate() {
            if self.v6m_store(sys, mem, frame.wrapping_add(4 * i as u32), 4, w).is_err() {
                // A fault while stacking: the derived HardFault would stack
                // to the same place; stopped here instead.
                return self.v6m_lockup(ret & !1, 0);
            }
        }
        self.regs.r[14] = if self.ipsr != 0 {
            super::EXC_RETURN_HANDLER
        } else if was_psp {
            super::EXC_RETURN_PSP
        } else {
            super::EXC_RETURN_MSP
        };
        if was_psp {
            self.regs.psp = frame;
        } else {
            self.regs.msp = frame;
        }
        self.regs.r[13] = self.regs.msp;
        self.exc_stack.push(ExcEntry { irq: n, fp_size: 0x20 });
        self.ipsr = vector;
        sys.vect_active.set(vector);
        if n == irq::HARD_FAULT && sys.swd.vc_harderr() {
            sys.swd.halt_from_model();
        }
        match self.v6m_load(sys, mem, vector * 4, 4) {
            Ok(h) => self.regs.r[15] = h,
            // The flash holding the table is busy: the fetch waits for it.
            Err(Abort::Stall(_)) => {
                let a = self.v6m_remap(sys, mem, vector * 4);
                self.regs.r[15] = mem.read32(a);
            }
            Err(Abort::Fault) => self.v6m_lockup(vector * 4, 0),
        }
    }

    /// Exception return (B1.5.8) with EXC_RETURN `exc`, from Handler mode.
    fn v6m_return(&mut self, sys: &WasmSystem, mem: &mut FlatMemory, exc: u32, pc: u32, op: u16) -> Res<()> {
        let to_handler = exc == super::EXC_RETURN_HANDLER;
        let to_psp = exc == super::EXC_RETURN_PSP;
        let nested = self.exc_stack.len() > 1;
        if !(to_handler || to_psp || exc == super::EXC_RETURN_MSP) || to_handler != nested {
            // Illegal EXC_RETURN values and nesting are UNPREDICTABLE.
            self.v6m_lockup(pc, op);
            return Ok(());
        }
        let frame = if to_psp { self.regs.psp } else { self.regs.r[13] };
        let mut w = [0u32; 8];
        for (i, x) in w.iter_mut().enumerate() {
            *x = self.v6m_load(sys, mem, frame.wrapping_add(4 * i as u32), 4)?;
        }
        let entry = self.exc_stack.pop();
        let sp = frame.wrapping_add(0x20) | (w[7] >> 9 & 1) << 2;
        if to_psp {
            self.regs.psp = sp;
            self.regs.msp = self.regs.r[13];
            self.regs.control |= 2;
        } else {
            self.regs.msp = sp;
            if !to_handler {
                self.regs.control &= !2;
            }
        }
        self.regs.r[13] = sp;
        self.regs.r[..4].copy_from_slice(&w[..4]);
        self.regs.r[12] = w[4];
        self.regs.r[14] = w[5];
        self.regs.xpsr = w[7] & (N | Z | C | V) | 1 << 24;
        self.ipsr = self.exc_stack.last().map_or(0, |e| (16 + e.irq) as u32);
        sys.vect_active.set(self.ipsr);
        self.event = true;
        self.regs.r[15] = w[6] & !1 | w[7] >> 24 & 1;
        if let Some(l) = self.exc_log.as_mut() {
            l.push((-1000 - entry.map_or(0, |e| e.irq), self.regs.r[15], sp));
        }
        let mut nvic = sys.p.nvic.borrow_mut();
        nvic.clear_current_interrupt();
        if let Some(e) = entry {
            nvic.clear_active_bit(e.irq);
            // A level-sensitive line still asserted pends again (B3.4).
            if e.irq >= 0
                && (sys.p.soc.irq_levels.borrow().iter().any(|&(i, _)| i32::from(i) == e.irq) || sys.p.ext_line_asserts(e.irq))
            {
                nvic.set_intr_pending(e.irq);
            }
        }
        drop(nvic);
        if !to_handler && sys.p.read(sys, SCR, 4) & 2 != 0 {
            // SLEEPONEXIT.
            self.v6m_sleep(sys, false);
        }
        Ok(())
    }

    // ---- sleep ----------------------------------------------------------

    /// Collect wake-up events: EXTI event lines, and with SEVONPEND any
    /// interrupt that became pending.
    fn v6m_collect_events(&mut self, sys: &WasmSystem) {
        if sys.p.soc.core.event.take() {
            self.event = true;
        }
        let n = sys.irq.pends.get();
        if n != sys.irq.pends_seen.get() {
            sys.irq.pends_seen.set(n);
            if sys.p.read(sys, SCR, 4) & (1 << 4) != 0 {
                self.event = true;
            }
        }
    }

    fn v6m_sleep(&mut self, sys: &WasmSystem, wfe: bool) {
        if sys.p.read(sys, SCR, 4) & 4 != 0 {
            // Stop and Standby are not modelled: treated as Sleep.
            sys.strict_unmodelled(SCR, true);
        }
        self.wfe_sleep = wfe;
        self.sleeping = true;
        sys.cpu_sleeping.set(true);
    }

    fn v6m_wake(&mut self, sys: &WasmSystem) {
        self.sleeping = false;
        sys.cpu_sleeping.set(false);
    }

    /// Whether a sleeping core wakes now: an exception that would be taken
    /// with PRIMASK ignored, or for WFE the event register. Wakes it.
    pub(crate) fn v6m_try_wake(&mut self, sys: &WasmSystem) -> bool {
        self.v6m_collect_events(sys);
        let woken = (self.wfe_sleep && self.event) || sys.p.nvic.borrow().has_pending_masked(0, 0);
        if woken {
            if self.wfe_sleep {
                self.event = false;
            }
            self.v6m_wake(sys);
        }
        woken
    }

    // ---- run loop -------------------------------------------------------

    pub(super) fn run_v6m(&mut self, sys: &WasmSystem, mem: &mut FlatMemory, budget: u32) -> u32 {
        let mut done = 0;
        while done < budget && self.fault.is_none() {
            if self.sleeping && !self.v6m_try_wake(sys) {
                break;
            }
            if sys.debug_halted() || sys.strict.resched.get() {
                break;
            }
            // Interrupts are taken between instructions, before the first
            // one of a slice too (an event may have pended one).
            if self.deliver_irqs && sys.nvic_pending_hint() && self.v6m_deliver(sys, mem) {
                continue;
            }
            let r15 = self.regs.r[15];
            let pc = r15 & !1;
            let mut op = 0;
            let res = if r15 & 1 == 0 {
                Err(Abort::Fault) // EPSR.T clear
            } else {
                match self.v6m_fetch(sys, mem, pc) {
                    Ok(o) => {
                        op = o;
                        if wide(o) {
                            self.v6m_fetch(sys, mem, pc.wrapping_add(2)).and_then(|o2| self.v6m_exec32(sys, o, o2, pc))
                        } else {
                            self.v6m_exec16(sys, mem, o, pc)
                        }
                    }
                    Err(e) => Err(e),
                }
            };
            match res {
                Ok(()) => done += 1,
                Err(Abort::Stall(until)) => {
                    let wait = until.saturating_sub(sys.effective_instruction_count()).max(1);
                    done += wait.min(u64::from(budget - done)) as u32;
                }
                Err(Abort::Fault) => {
                    done += 1;
                    self.v6m_sync_exception(sys, mem, irq::HARD_FAULT, pc, r15, op);
                }
            }
            sys.batch_progress_store(done);
        }
        sys.batch_progress_store(done);
        done
    }

    /// Take the highest-priority pending exception if it preempts.
    fn v6m_deliver(&mut self, sys: &WasmSystem, mem: &mut FlatMemory) -> bool {
        let next = {
            let mut nvic = sys.p.nvic.borrow_mut();
            if !nvic.has_pending() {
                sys.nvic_drop_hint();
                return false;
            }
            if self.regs.primask & 1 != 0 && (!nvic.is_pending(irq::NMI) || nvic.current_priority(0) <= -2) {
                return false;
            }
            sys.set_intr_masks(self.regs.primask, 0);
            nvic.get_next_pending_intr()
        };
        let Some(n) = next else { return false };
        let ret = self.regs.r[15];
        self.v6m_enter(sys, mem, n, ret);
        true
    }

    // ---- instructions ---------------------------------------------------

    fn set_nz(&mut self, r: u32) {
        self.regs.xpsr = self.regs.xpsr & !(N | Z) | r & N | if r == 0 { Z } else { 0 };
    }
    fn set_c(&mut self, c: bool) {
        self.regs.xpsr = self.regs.xpsr & !C | if c { C } else { 0 };
    }
    fn set_nzcv(&mut self, (r, c, v): (u32, bool, bool)) -> u32 {
        self.set_nz(r);
        self.set_c(c);
        self.regs.xpsr = self.regs.xpsr & !V | if v { V } else { 0 };
        r
    }
    fn carry(&self) -> bool {
        self.regs.xpsr & C != 0
    }
    /// LSL/LSR/ASR/ROR by `n` with carry out (A5, Shift_C); `n` 0 keeps C.
    fn shift(&mut self, kind: u32, v: u32, n: u32) -> u32 {
        if n == 0 {
            self.set_nz(v);
            return v;
        }
        let (r, c) = match kind {
            0 => (v.checked_shl(n).unwrap_or(0), n <= 32 && v >> (32 - n) & 1 != 0),
            1 => (v.checked_shr(n).unwrap_or(0), n <= 32 && v >> (n - 1) & 1 != 0),
            2 => {
                let k = n.min(32);
                ((v as i32 >> k.min(31)) as u32, (v as i32 >> (k - 1)) & 1 != 0)
            }
            _ => {
                let r = v.rotate_right(n & 31);
                (r, r >> 31 != 0)
            }
        };
        self.set_nz(r);
        self.set_c(c);
        r
    }

    fn cond(&self, c: u32) -> bool {
        let f = self.regs.xpsr;
        let (n, z, cy, v) = (f & N != 0, f & Z != 0, f & C != 0, f & V != 0);
        let r = match c >> 1 {
            0 => z,
            1 => cy,
            2 => n,
            3 => v,
            4 => cy && !z,
            5 => n == v,
            6 => n == v && !z,
            _ => true,
        };
        r != (c & 1 != 0)
    }

    /// Register write from a data-processing instruction; PC is a branch
    /// that keeps Thumb state, SP stays word aligned.
    fn set_reg(&mut self, d: usize, v: u32) {
        match d {
            13 => self.regs.r[13] = v & !3,
            15 => self.regs.r[15] = v | 1,
            _ => self.regs.r[d] = v,
        }
    }

    /// BXWritePC (A4.2 / B1.5.8): EXC_RETURN in Handler mode, else an
    /// interworking branch (bit 0 becomes EPSR.T).
    fn v6m_bx(&mut self, sys: &WasmSystem, mem: &mut FlatMemory, t: u32, pc: u32, op: u16) -> Res<()> {
        if self.ipsr != 0 && t >> 28 == 0xF {
            return self.v6m_return(sys, mem, t, pc, op);
        }
        self.regs.r[15] = t;
        Ok(())
    }

    #[inline(always)]
    fn v6m_exec16(&mut self, sys: &WasmSystem, mem: &mut FlatMemory, op: u16, pc: u32) -> Res<()> {
        let o = op as u32;
        let next = pc.wrapping_add(2) | 1;
        let pcv = pc.wrapping_add(4);
        let (d, n, m) = ((o & 7) as usize, (o >> 3 & 7) as usize, (o >> 6 & 7) as usize);
        let dn = (o >> 8 & 7) as usize;
        let imm8 = o & 0xFF;
        let imm5 = o >> 6 & 31;
        let unpred = |cond: bool| {
            if cond {
                sys.strict_unmodelled(pc, false);
            }
        };
        match o >> 11 {
            // Shift (immediate); LSR/ASR #0 encode 32.
            k @ 0..=2 => {
                let s = if k != 0 && imm5 == 0 { 32 } else { imm5 };
                self.regs.r[d] = self.shift(k, self.regs.r[n], s);
            }
            3 => {
                let b = if o & 1 << 10 != 0 { m as u32 } else { self.regs.r[m] };
                let a = self.regs.r[n];
                let x = if o & 1 << 9 != 0 { add_c(a, !b, true) } else { add_c(a, b, false) };
                self.regs.r[d] = self.set_nzcv(x);
            }
            4 => {
                self.set_nz(imm8);
                self.regs.r[dn] = imm8;
            }
            5 => {
                self.set_nzcv(add_c(self.regs.r[dn], !imm8, true));
            }
            6 => self.regs.r[dn] = { let x = add_c(self.regs.r[dn], imm8, false); self.set_nzcv(x) },
            7 => self.regs.r[dn] = { let x = add_c(self.regs.r[dn], !imm8, true); self.set_nzcv(x) },
            8 if o & 1 << 10 == 0 => {
                let (a, b) = (self.regs.r[d], self.regs.r[n]);
                let c = self.carry();
                let r = match o >> 6 & 15 {
                    0 => Some(a & b),
                    1 => Some(a ^ b),
                    k @ (2 | 3 | 4 | 7) => {
                        let kind = match k { 2 => 0, 3 => 1, 4 => 2, _ => 3 };
                        self.regs.r[d] = self.shift(kind, a, b & 0xFF);
                        None
                    }
                    5 => { self.regs.r[d] = self.set_nzcv(add_c(a, b, c)); None }
                    6 => { self.regs.r[d] = self.set_nzcv(add_c(a, !b, c)); None }
                    8 => { self.set_nz(a & b); None }
                    9 => { self.regs.r[d] = self.set_nzcv(add_c(!b, 0, true)); None }
                    10 => { self.set_nzcv(add_c(a, !b, true)); None }
                    11 => { self.set_nzcv(add_c(a, b, false)); None }
                    12 => Some(a | b),
                    13 => Some(a.wrapping_mul(b)),
                    14 => Some(a & !b),
                    _ => Some(!b),
                };
                if let Some(r) = r {
                    self.set_nz(r);
                    self.regs.r[d] = r;
                }
            }
            8 => {
                let rm = (o >> 3 & 15) as usize;
                let rd = (o & 7 | o >> 4 & 8) as usize;
                let get = |c: &Cpu, i: usize| if i == 15 { pcv } else { c.regs.r[i] };
                let (a, b) = (get(self, rd), get(self, rm));
                self.regs.r[15] = next;
                match o >> 8 & 3 {
                    0 => {
                        unpred(rd == 15 && rm == 15);
                        self.set_reg(rd, a.wrapping_add(b));
                    }
                    1 => {
                        unpred(rd == 15 || rm == 15 || (rd < 8 && rm < 8));
                        self.set_nzcv(add_c(a, !b, true));
                    }
                    2 => self.set_reg(rd, b),
                    _ => {
                        unpred(o & 7 != 0 || (o & 0x80 != 0 && rm == 15));
                        if o & 0x80 != 0 {
                            self.regs.r[14] = next;
                            self.regs.r[15] = b;
                        } else {
                            return self.v6m_bx(sys, mem, b, pc, op);
                        }
                    }
                }
                return Ok(());
            }
            9 => self.regs.r[dn] = self.v6m_load(sys, mem, (pcv & !3).wrapping_add(imm8 * 4), 4)?,
            10 | 11 => {
                let a = self.regs.r[n].wrapping_add(self.regs.r[m]);
                let v = self.regs.r[d];
                match o >> 9 & 7 {
                    0 => self.v6m_store(sys, mem, a, 4, v)?,
                    1 => self.v6m_store(sys, mem, a, 2, v)?,
                    2 => self.v6m_store(sys, mem, a, 1, v)?,
                    3 => self.regs.r[d] = self.v6m_load(sys, mem, a, 1)? as i8 as u32,
                    4 => self.regs.r[d] = self.v6m_load(sys, mem, a, 4)?,
                    5 => self.regs.r[d] = self.v6m_load(sys, mem, a, 2)?,
                    6 => self.regs.r[d] = self.v6m_load(sys, mem, a, 1)?,
                    _ => self.regs.r[d] = self.v6m_load(sys, mem, a, 2)? as i16 as u32,
                }
            }
            k @ 12..=17 => {
                let size = [4u32, 1, 2][(k as usize - 12) / 2];
                let a = self.regs.r[n].wrapping_add(imm5 * size);
                if k & 1 == 0 {
                    self.v6m_store(sys, mem, a, size as u8, self.regs.r[d])?;
                } else {
                    self.regs.r[d] = self.v6m_load(sys, mem, a, size as u8)?;
                }
            }
            18 => self.v6m_store(sys, mem, self.regs.r[13].wrapping_add(imm8 * 4), 4, self.regs.r[dn])?,
            19 => self.regs.r[dn] = self.v6m_load(sys, mem, self.regs.r[13].wrapping_add(imm8 * 4), 4)?,
            20 => self.regs.r[dn] = (pcv & !3).wrapping_add(imm8 * 4),
            21 => self.regs.r[dn] = self.regs.r[13].wrapping_add(imm8 * 4),
            22 | 23 => return self.v6m_misc(sys, mem, op, pc),
            24 | 25 => {
                // STM/LDM: always writes back, except LDM with Rn in the list.
                let mut a = self.regs.r[dn];
                let load = o & 1 << 11 != 0;
                unpred(imm8 == 0 || (!load && imm8 & 1 << dn != 0 && imm8.trailing_zeros() != dn as u32));
                let mut got = self.regs.r;
                for i in (0..8).filter(|i| imm8 & 1 << i != 0) {
                    if load {
                        got[i] = self.v6m_load(sys, mem, a, 4)?;
                    } else {
                        self.v6m_store(sys, mem, a, 4, self.regs.r[i])?;
                    }
                    a = a.wrapping_add(4);
                }
                self.regs.r[..8].copy_from_slice(&got[..8]);
                if !load || imm8 & 1 << dn == 0 {
                    self.regs.r[dn] = a;
                }
            }
            26 | 27 => match o >> 8 & 15 {
                14 => return Err(Abort::Fault), // UDF
                15 => {
                    self.regs.r[15] = next;
                    self.v6m_sync_exception(sys, mem, irq::SVCALL, pc, next, op);
                    return Ok(());
                }
                c => {
                    self.regs.r[15] = if self.cond(c) {
                        pcv.wrapping_add((imm8 as i8 as i32 * 2) as u32) | 1
                    } else {
                        next
                    };
                    return Ok(());
                }
            },
            28 => {
                self.regs.r[15] = pcv.wrapping_add(((o << 21) as i32 >> 20) as u32) | 1;
                return Ok(());
            }
            _ => return Err(Abort::Fault),
        }
        self.regs.r[15] = next;
        Ok(())
    }

    /// Miscellaneous 16-bit instructions (A5.2.5).
    fn v6m_misc(&mut self, sys: &WasmSystem, mem: &mut FlatMemory, op: u16, pc: u32) -> Res<()> {
        let o = op as u32;
        let (d, m) = ((o & 7) as usize, (o >> 3 & 7) as usize);
        let next = pc.wrapping_add(2) | 1;
        let list = o & 0xFF;
        let sp = self.regs.r[13];
        let x = self.regs.r[m];
        match o >> 4 & 0xFF {
            0x00..=0x07 => self.regs.r[13] = sp.wrapping_add((o & 0x7F) * 4),
            0x08..=0x0F => self.regs.r[13] = sp.wrapping_sub((o & 0x7F) * 4),
            0x20..=0x2F => {
                self.regs.r[d] = match o >> 6 & 3 {
                    0 => x as i16 as u32,
                    1 => x as i8 as u32,
                    2 => x & 0xFFFF,
                    _ => x & 0xFF,
                }
            }
            0x40..=0x5F => {
                let lr = o & 0x100 != 0;
                if list == 0 && !lr {
                    sys.strict_unmodelled(pc, false);
                }
                let base = sp.wrapping_sub(4 * (list.count_ones() + u32::from(lr)));
                let mut a = base;
                for i in (0..8).filter(|i| list & 1 << i != 0).chain(lr.then_some(14)) {
                    self.v6m_store(sys, mem, a, 4, self.regs.r[i])?;
                    a = a.wrapping_add(4);
                }
                self.regs.r[13] = base;
            }
            0x66 | 0x67 if o & 0xFFEF == 0xB662 => self.regs.primask = o >> 4 & 1,
            0xA0..=0xAF if o >> 6 & 3 != 2 => {
                self.regs.r[d] = match o >> 6 & 3 {
                    0 => x.swap_bytes(),
                    1 => x.swap_bytes().rotate_right(16),
                    _ => (x as u16).swap_bytes() as i16 as u32,
                }
            }
            0xC0..=0xDF => {
                let to_pc = o & 0x100 != 0;
                if list == 0 && !to_pc {
                    sys.strict_unmodelled(pc, false);
                }
                let mut got = self.regs.r;
                let mut a = sp;
                for i in (0..8).filter(|i| list & 1 << i != 0) {
                    got[i] = self.v6m_load(sys, mem, a, 4)?;
                    a = a.wrapping_add(4);
                }
                let target = if to_pc { Some(self.v6m_load(sys, mem, a, 4)?) } else { None };
                self.regs.r[..8].copy_from_slice(&got[..8]);
                self.regs.r[13] = sp.wrapping_add(4 * (list.count_ones() + u32::from(to_pc)));
                if let Some(t) = target {
                    return self.v6m_bx(sys, mem, t, pc, op);
                }
            }
            // BKPT without a halting debugger is a HardFault (C1.6).
            0xE0..=0xEF => return Err(Abort::Fault),
            0xF0..=0xFF if o & 15 == 0 => match o >> 4 & 15 {
                k @ (2 | 3) => {
                    self.regs.r[15] = next;
                    self.v6m_collect_events(sys);
                    if k == 2 && self.event {
                        self.event = false;
                    } else if !sys.p.nvic.borrow().has_pending_masked(0, 0) {
                        self.v6m_sleep(sys, k == 2);
                    }
                    return Ok(());
                }
                4 => self.event = true,
                _ => {} // NOP, YIELD, unallocated hints
            },
            _ => return Err(Abort::Fault),
        }
        self.regs.r[15] = next;
        Ok(())
    }

    /// The 32-bit encodings of ARMv6-M (A5.3): BL, MSR, MRS, DSB, DMB, ISB.
    fn v6m_exec32(&mut self, sys: &WasmSystem, op: u16, op2: u16, pc: u32) -> Res<()> {
        let (a, b) = (op as u32, op2 as u32);
        let next = pc.wrapping_add(4) | 1;
        if a >> 11 != 0b11110 || b >> 15 == 0 {
            return Err(Abort::Fault);
        }
        if b & 0x5000 == 0x5000 {
            let s = a >> 10 & 1;
            let i1 = !(b >> 13 ^ s) & 1;
            let i2 = !(b >> 11 ^ s) & 1;
            let imm = s << 24 | i1 << 23 | i2 << 22 | (a & 0x3FF) << 12 | (b & 0x7FF) << 1;
            self.regs.r[14] = next;
            self.regs.r[15] = pc.wrapping_add(4).wrapping_add(((imm << 7) as i32 >> 7) as u32) | 1;
            return Ok(());
        }
        if b & 0x5000 != 0 {
            return Err(Abort::Fault);
        }
        let unpred = |c: bool| {
            if c {
                sys.strict_unmodelled(pc, false);
            }
        };
        let sysm = b & 0xFF;
        match a >> 4 & 0x7F {
            0x38 | 0x39 => {
                let rn = (a & 15) as usize;
                unpred(rn == 13 || rn == 15 || b & 0x2F00 != 0x0800 || a & 0x10 != 0);
                let v = self.regs.r[rn];
                match sysm {
                    0..=3 => self.regs.xpsr = self.regs.xpsr & !(N | Z | C | V) | v & (N | Z | C | V),
                    5..=7 => {}
                    8 => self.write_msp(v & !3),
                    9 => self.write_psp(v & !3),
                    16 => self.regs.primask = v & 1,
                    20 => {
                        // Only SPSEL, and only in Thread mode (B1.4.4).
                        if self.ipsr == 0 && (v ^ self.regs.control) & 2 != 0 {
                            if v & 2 != 0 {
                                self.regs.msp = self.regs.r[13];
                                self.regs.r[13] = self.regs.psp;
                            } else {
                                self.regs.psp = self.regs.r[13];
                                self.regs.r[13] = self.regs.msp;
                            }
                            self.regs.control = v & 2;
                        }
                    }
                    _ => unpred(true),
                }
            }
            0x3B => {
                if !matches!(b >> 4 & 15, 4..=6) {
                    return Err(Abort::Fault);
                }
                unpred(a & 15 != 15 || b & 0x2F00 != 0x0F00);
            }
            0x3E | 0x3F => {
                let rd = (b >> 8 & 15) as usize;
                unpred(rd == 13 || rd == 15 || a & 0x1F != 15 || b & 0x2000 != 0);
                let v = match sysm {
                    0..=7 if sysm != 4 => {
                        let ipsr = if sysm & 1 != 0 { self.ipsr } else { 0 };
                        let apsr = if sysm & 4 == 0 { self.regs.xpsr & (N | Z | C | V) } else { 0 };
                        ipsr | apsr // EPSR reads as zero
                    }
                    8 => self.read_msp(),
                    9 => self.read_psp(),
                    16 => self.regs.primask,
                    20 => self.regs.control & 2,
                    _ => {
                        unpred(true);
                        0
                    }
                };
                if rd != 15 {
                    self.set_reg(rd, v);
                }
            }
            _ => return Err(Abort::Fault), // UDF.W and the rest
        }
        self.regs.r[15] = next;
        Ok(())
    }
}

#[cfg(all(test, feature = "stm32f0"))]
#[path = "v6m_tests.rs"]
mod tests;
