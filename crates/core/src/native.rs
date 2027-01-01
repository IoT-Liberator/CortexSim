//! Native Cortex-M3 interpreter with shared STM32F1 peripherals, DMA and NVIC.
//!
//! The host pumps DMA, calls `rustcpu_run` with its instruction budget,
//! advances the peripherals via `process_batch` using the returned count,
//! pumps DMA again and dispatches pending interrupts.

use crate::cpu::{
    mem::{is_periph, FlatMemory, Memory},
    Cpu, StillRounds,
};
use crate::system::WasmSystem;
use crate::Mcu;

pub(crate) struct NativeEmu {
    pub(crate) cpu: Cpu,
    pub(crate) mem: FlatMemory,
}

const NO_BACKEND: &str = "native backend not initialized — call rustcpu_init() first";



/// WFI fast-forward delta: instructions from the effective count
/// (boundary count + this slice's progress) to the next SysTick
/// deadline, or 0 when no tick can wake the core (SysTick disabled, or
/// deep sleep where SysTick is frozen). A deadline already crossed this
/// slice (elapsed >= period) needs no jump — the driver's
/// `process_batch(done)` ticks and pends it normally.
pub(crate) fn wfi_ff_delta(sys: &crate::system::WasmSystem) -> u64 {
    if sys.p.in_deep_sleep() {
        return 0;
    }
    let (period, epoch) = {
        let n = sys.p.nvic.borrow();
        (n.systick_period, n.last_systick_trigger)
    };
    let Some(period) = period.filter(|&p| p > 0) else { return 0; };
    let period = period as u64;
    let elapsed = sys.effective_instruction_count().saturating_sub(epoch);
    let rem = elapsed % period;
    if rem == 0 {
        if elapsed == 0 { period } else { 0 }
    } else {
        period - rem
    }
}


/// Run a pending handler to exception return. Single-stepped on purpose: a
/// chunked run would keep executing past `bx lr` into thread code for the
/// rest of the budget (seen: overshoot from an SPI2 print reached testSVC
/// and faulted on `svc #2`).
fn run_handler_to_return(sys: &WasmSystem, cpu: &mut Cpu, mem: &mut FlatMemory) -> u32 {
    let mut hdone = 0u32;
    while cpu.ipsr != 0 && hdone < 20000 && cpu.fault.is_none() {
        sys.set_intr_masks(cpu.regs.primask, cpu.regs.basepri);
        hdone += cpu.run(sys, mem, 1);
    }
    hdone
}














// ---- Peripheral write tap (onPeriphWrite parity) --------------------------
// Peripherals::write records (address, size, value) for batch observers.
// Gated by a flag (default off): zero overhead unless a watcher subscribes.



// ---- ARM debug-port slice (SWD + JTAG-DP + watchpoints) --------------------
// Transaction-level probe API (see peripherals/swd.rs): the DP/AP register
// file lives on WasmSystem.swd, DRW data moves here (only place with both
// the system and FlatMemory), register transfers touch the live CPU.

/// DCRSR transfer engine (shared by the run-entry drain and `swd_reg_*`).
/// Synchronous semantics: the value moves immediately and S_REGRDY reads
/// ready afterwards (the pending flag is only what a bare guest DCRSR write
/// leaves for the next run entry).
pub(crate) fn debug_do_transfer(sys: &WasmSystem, cpu: &mut Cpu) {
    let sel = sys.swd.transfer_regsel();
    if sys.swd.transfer_is_write() {
        let w = sys.swd.dcrdr_read();
        match sel {
            0..=12 => cpu.regs.r[sel as usize] = w,
            13 => cpu.regs.r[13] = w,
            14 => cpu.regs.r[14] = w,
            15 => cpu.regs.r[15] = w | 1,
            16 => cpu.regs.xpsr = (w & 0xF800_0000) | 0x0100_0000,
            17 => cpu.write_msp(w),
            18 => cpu.write_psp(w),
            _ => {}
        }
    } else {
        let v = match sel {
            0..=12 => cpu.regs.r[sel as usize],
            13 => cpu.regs.r[13],
            14 => cpu.regs.r[14],
            15 => cpu.regs.r[15],
            16 => cpu.regs.xpsr,
            17 => cpu.read_msp(),
            18 => cpu.read_psp(),
            _ => 0,
        };
        sys.swd.dcrdr_write(v);
    }
}

/// Single-step past a halt: clear the mirror, run exactly one instruction,
/// re-halt iff DHCSR still asks (C_DEBUGEN && C_HALT). Returns the executed
/// count (0 or 1; faults stay live for `rustcpu_fault()`).
fn debug_single_step(sys: &WasmSystem, cpu: &mut Cpu, mem: &mut FlatMemory) -> u32 {
    sys.set_debug_halt(false);
    sys.set_intr_masks(cpu.regs.primask, cpu.regs.basepri);
    let done = cpu.run(sys, mem, 1);
    sys.sync_debug_halt_from_dhcsr(sys.swd.dhcsr_raw());
    // A step that trips a watchpoint re-halts via the trip itself; the
    // re-sync above already covers the DHCSR-asked case.
    done
}

/// Probe memory read for MEM-AP DRW (debugger path: bypasses MPU and flash
/// protection like a real probe; peripherals route to the model).
fn ap_mem_read(sys: &WasmSystem, mem: &FlatMemory, addr: u32, size: u8) -> u32 {
    if is_periph(addr) {
        sys.p.read(sys, addr, size)
    } else {
        let mut v = 0u32;
        for k in 0..size {
            v |= (mem.read8_raw(addr.wrapping_add(k as u32)) as u32) << (8 * k as u32);
        }
        v
    }
}

/// Probe memory write for MEM-AP DRW (same bypasses; flash stores drop like
/// guest stores — the probe programs flash through the FLASH peripheral).
fn ap_mem_write(sys: &WasmSystem, mem: &mut FlatMemory, addr: u32, size: u8, value: u32) {
    if is_periph(addr) {
        sys.p.write(sys, addr, size, value);
    } else {
        for k in 0..size {
            mem.write8_raw(addr.wrapping_add(k as u32), ((value >> (8 * k as u32)) & 0xFF) as u8);
        }
    }
}














// ---- JTAG TAP (shares the DP/AP file; no new tests — probe helper) ----

impl Mcu {
    fn emu(&self) -> &NativeEmu {
        self.native.as_ref().expect(NO_BACKEND)
    }

    fn emu_mut(&mut self) -> &mut NativeEmu {
        self.native.as_mut().expect(NO_BACKEND)
    }

    /// The system and the CPU/memory pair, borrowed side by side.
    fn parts(&mut self) -> (&WasmSystem, &mut NativeEmu) {
        (&self.sys, self.native.as_mut().expect(NO_BACKEND))
    }

    /// Create the CPU + guest RAM. Call after init()/init_svd() and before load.
    /// `dsp` is always false here (Cortex-M3 has no DSP extension).
    pub fn rustcpu_init(&mut self, sp: u32, pc: u32, flash_size: u32, ram_size: u32) {
        let mut cpu = Cpu::new(sp, pc | 1);
        self.sys.cpu_sleeping.set(false);
        self.sys.set_intr_masks(0, 0);
        cpu.dsp = false;
        cpu.deliver_irqs = false; // lazy batch-boundary dispatch
        let mem = FlatMemory::new(self.sys.clone(), flash_size as usize, ram_size as usize);
        self.sys.mem_ranges.set(Some((
            (mem.flash_base, mem.flash.len() as u32),
            (mem.ram_base, mem.ram.len() as u32),
        )));
        self.native = Some(NativeEmu { cpu, mem });
    }

    /// What the CPU does with rounds of a loop that change nothing, after
    /// [`Mcu::rustcpu_init`]. `CORTEXSIM_STILL`, where set, wins.
    pub fn rustcpu_still(&mut self, mode: StillRounds) {
        self.emu_mut().cpu.still = mode.unless_env();
    }

    /// Load firmware bytes at a guest physical address (bypasses flash
    /// protection, like a debugger memory write at load time).
    pub fn rustcpu_load(&mut self, data: &[u8], base: u32) {
        self.emu_mut().mem.load(data, base);
    }

    /// Run the CPU for up to `slice` instructions. SVC is dispatched inline onto
    /// the real stack (no mirror needed); any other fault stops the run and is
    /// reported via self.rustcpu_fault(). Returns instructions actually executed
    /// (thread + handler), for exact accounting.
    pub fn rustcpu_run(&mut self, slice: u32) -> u32 {
        let (sys, emu) = self.parts();
        // Debug drains (cold unless a probe attached something): a guest DCRSR
        // write pends a register transfer, a DHCSR C_STEP edge pends one step.
        if sys.swd.take_xfer_pending() {
            debug_do_transfer(sys, &mut emu.cpu);
        }
        if sys.swd.take_step_pending() {
            return debug_single_step(sys, &mut emu.cpu, &mut emu.mem);
        }
        // Halted core (DHCSR C_HALT / watchpoint / VC_HARDERR): the debugger
        // polls `self.swd_halted()` / steps via `self.swd_step()`.
        if sys.debug_halted() {
            return 0;
        }
        sys.set_intr_masks(emu.cpu.regs.primask, emu.cpu.regs.basepri);
        sys.batch_progress_store(0);
        let mut done = emu.cpu.run(sys, &mut emu.mem, slice);
        if let Some(f) = emu.cpu.fault.take() {
            if f.op1 & 0xFF00 == 0xDF00 {
                // SVC: step past it and run the SVCall handler synchronously.
                // Push the active entry the pop-based dispatch would have pushed
                // (balanced by exception_return, including nested takes).
                emu.cpu.regs.r[15] = f.pc.wrapping_add(2) | 1;
                sys.p.nvic.borrow_mut().push_active(-5);
                emu.cpu.take_exception(sys, &mut emu.mem, -5);
                done += run_handler_to_return(sys, &mut emu.cpu, &mut emu.mem);
            } else {
                emu.cpu.fault = Some(f);
            }
        }
        // WFI fast-forward: the core halted asleep mid-slice. Credit the
        // cycles to the next SysTick deadline as executed instructions —
        // the driver's process_batch(done) folds them into
        // the instruction count, ticks (pending SysTick), and dispatch wakes
        // the core. Without this a WFI firmware spins CPU slices forever
        // (credited 0, process_batch never called, time frozen).
        if emu.cpu.sleeping {
            let delta = wfi_ff_delta(sys);
            if delta > 0 {
                done = done.saturating_add(delta as u32);
                sys.batch_progress_store(done);
            }
        }
        done
    }

    /// Dispatch all pending interrupts within the shared per-batch budget.
    /// Returns the number of IRQs dispatched.
    pub fn rustcpu_dispatch(&mut self) -> u32 {
        let (sys, emu) = self.parts();
        // A halted core takes no exceptions (the probe owns it now).
        if sys.debug_halted() {
            return 0;
        }
        if sys.swd.take_xfer_pending() {
            debug_do_transfer(sys, &mut emu.cpu);
        }
        // Honor live PRIMASK (not the stale mask snapshot): the dispatch
        // below consults the copied masks, and a batch ending inside a noInterrupts()
        // critical section must not dispatch into it (real HW blocks on live
        // PRIMASK). Stale snapshots broke the EXTI SWIER-vs-PR race once the
        // SysTick phase fix moved the alignment onto the window.
        sys.set_intr_masks(emu.cpu.regs.primask, emu.cpu.regs.basepri);
        let mut n = 0u32;
        loop {
            // I2C START break landed during the previous handler (the SB
            // ISR itself writes the address byte): stop dispatching here so
            // the facade drains the I2cStart event and the host injects RX
            // before the ADDR/RXNE ISRs run. process_batch already ran
            // before this dispatch, so its deferral bit cannot see breaks
            // that fire mid-dispatch — this guard is the dispatch-side half.
            // Pending IRQs stay pending; next dispatch resumes them.
            if sys.take_i2c_start_break_hit() || sys.take_i2c_start_break() {
                return n;
            }
            let irq = sys.intr.borrow_mut().next(sys);
            if irq <= -100 {
                return n;
            }
            emu.cpu.take_exception(sys, &mut emu.mem, irq);
            run_handler_to_return(sys, &mut emu.cpu, &mut emu.mem);
            if emu.cpu.fault.is_some() {
                return n;
            }
            n += 1;
        }
    }

    /// Pending CPU fault, if the last run/dispatch stopped on one: empty when
    /// clean, else [pc, op1, op2, len]. (Periph39 runs fault-free; anything here
    /// is a loud decoder gap.)
    pub fn rustcpu_fault(&self) -> Vec<u32> {
        match &self.emu().cpu.fault {
            None => Vec::new(),
            Some(f) => vec![f.pc, f.op1 as u32, f.op2 as u32, f.len as u32],
        }
    }

    pub fn rustcpu_fault_clear(&mut self) {
        self.emu_mut().cpu.fault = None;
    }

    /// Registers for getRegisters/getPc/getSp parity + debugging:
    /// [r0..r12, sp, lr, pc, xpsr, primask, control, ipsr] (20 words).
    pub fn rustcpu_regs(&self) -> Vec<u32> {
        let r = &self.emu().cpu.regs;
        let mut out = Vec::with_capacity(20);
        out.extend_from_slice(&r.r[0..13]);
        out.push(r.r[13]);
        out.push(r.r[14]);
        out.push(r.r[15]);
        out.push(r.xpsr);
        out.push(r.primask);
        out.push(r.control);
        out.push(self.emu().cpu.ipsr);
        out
    }

    /// Take a register snapshot on the board thread without touching guest memory,
    /// executing instructions, or draining peripheral events. R15 is an address,
    /// with Thumb state represented separately by the T bit of xPSR.
    pub fn live_regs(&self) -> Vec<u32> {
        let cpu = &self.emu().cpu;
        let r = &cpu.regs;
        let mut out = Vec::with_capacity(23);
        out.extend_from_slice(&r.r[..15]);
        out.push(r.r[15] & !1);

        out.extend_from_slice(&[
            cpu.live_xpsr(),
            r.primask,
            r.control,
            cpu.ipsr,
            cpu.read_msp(),
            cpu.read_psp(),
            r.basepri,
        ]);
        out
    }

    /// Read R15 using the same Thumb-bit convention as `self.rustcpu_regs()[15]`.
    pub fn rustcpu_pc(&self) -> u32 {
        self.emu().cpu.regs.r[15]
    }

    pub fn rustcpu_set_pc(&mut self, pc: u32) {
        self.emu_mut().cpu.regs.r[15] = pc | 1;
    }

    /// Debugger register write (GDB `P` packet): r0-r12, SP (bank-synced like
    /// the run loop), LR, PC (forced Thumb). xPSR is read-only here.
    pub fn rustcpu_set_reg(&mut self, i: u32, v: u32) {
        let emu = self.emu_mut();
        match i {
            0..=12 => emu.cpu.regs.r[i as usize] = v,
            13 => {
                emu.cpu.regs.r[13] = v;
                if emu.cpu.ipsr == 0 {
                    if emu.cpu.regs.control & 2 != 0 {
                        emu.cpu.regs.psp = v;
                    } else {
                        emu.cpu.regs.msp = v;
                    }
                }
            }
            14 => emu.cpu.regs.r[14] = v,
            15 => emu.cpu.regs.r[15] = v | 1,
            _ => {}
        }
    }

    /// Raw guest-memory write for debugger clients (GDB `M` packets, BKPT
    /// patching): bypasses flash protection and MPU checks like a probe would.
    /// Firmware install should still use rustcpu_load.
    pub fn rustcpu_mem_write_raw(&mut self, addr: u32, data: &[u8]) {
        self.emu_mut().mem.load(data, addr);
    }

    /// Raw guest-memory access (RAM + flash; flash writes stay protected, use
    /// rustcpu_load for firmware). Bypasses MPU checks like a debugger would.
    /// Backs memRead32 + the hi2c Mode RAM patch.
    pub fn rustcpu_mem_read(&self, addr: u32, len: u32) -> Vec<u8> {
        let emu = self.emu();
        let mut out = Vec::with_capacity(len as usize);
        for k in 0..len {
            out.push(emu.mem.read8_raw(addr.wrapping_add(k)));
        }
        out
    }

    pub fn rustcpu_mem_write(&mut self, addr: u32, data: &[u8]) {
        let emu = self.emu_mut();
        for (k, &b) in data.iter().enumerate() {
            emu.mem.write8_raw(addr.wrapping_add(k as u32), b);
        }
    }

    /// DMA pump against guest RAM: build the op plan
    /// and execute it in one call.
    pub fn rustcpu_dma_pump(&mut self) {
        let (sys, emu) = self.parts();
        sys.dma_pump(&mut emu.mem);
    }

    /// Fires when I2C1 DR was written with the R-bit set (HAL I2C1 ISR needs
    /// hi2c->Mode == 0x22 before reading DR). The driver drains the model flag
    /// per batch, then patches RAM *(0x200002d8)+0x3D.
    pub fn rustcpu_i2c_hook_fired(&self) -> bool {
        self.sys().i2c_dr_hook.take()
    }

    /// Enable/disable recording of peripheral writes (driver enables when a
    /// write watcher subscribes, disables when the last one leaves).
    pub fn rustcpu_write_tap(&self, on: bool) {
        let sys = self.sys();
        sys.js_tap.set(on);
        sys.write_tap.set(on || sys.write_watch.borrow().is_some());
        if !on {
            sys.write_log.borrow_mut().clear();
        }
    }

    /// Drain recorded writes as flat [addr, size, value, ...]. Clears the log.
    pub fn rustcpu_take_writes(&self) -> Vec<u32> {
        std::mem::take(&mut *self.sys().write_log.borrow_mut())
    }

    pub fn swd_dp_read(&self, addr: u32) -> u32 {
        self.sys().swd.dp_read(addr)
    }

    pub fn swd_dp_write(&self, addr: u32, value: u32) {
        self.sys().swd.dp_write(addr, value);
    }

    /// MEM-AP register read. Bank-0 DRW (reg 0xC) performs the data movement:
    /// reads TAR-width bytes, latches RDBUFF, auto-increments TAR.
    pub fn swd_ap_read(&mut self, bank: u32, reg: u32) -> u32 {
        let (sys, emu) = self.parts();
        if bank == 0 && reg & 0xC == 0xC {
            let size = sys.swd.ap_data_size();
            let v = ap_mem_read(sys, &emu.mem, sys.swd.tar(), size);
            sys.swd.ap_latch_rdbuff(v);
            sys.swd.ap_tar_advance();
            return v;
        }
        sys.swd.ap_reg_read(bank, reg)
    }

    /// MEM-AP register write. Bank-0 DRW (reg 0xC) stores TAR-width bytes and
    /// auto-increments TAR.
    pub fn swd_ap_write(&mut self, bank: u32, reg: u32, value: u32) {
        if bank == 0 && (reg & 0xC) == 0xC {
            let (sys, emu) = self.parts();
            let size = sys.swd.ap_data_size();
            let tar = sys.swd.tar();
            ap_mem_write(sys, &mut emu.mem, tar, size, value);
            sys.swd.ap_tar_advance();
            return;
        }
        self.sys().swd.ap_reg_write(bank, reg, value);
    }

    /// Install a data watchpoint: kind 1 = write (GDB Z2), 2 = read (Z3),
    /// 3 = access (Z4). Returns the slot (0-3) or -1 when full.
    pub fn swd_add_watchpoint(&self, kind: u32, addr: u32, len: u32) -> i32 {
        self.sys().swd.add_watch(kind, addr, len)
    }

    pub fn swd_remove_watchpoint(&self, slot: u32) {
        self.sys().swd.remove_watch(slot);
    }

    /// Take the pending watch trip: [] when clean, else [addr, dir] with dir
    /// 1 = write, 2 = read. One-shot latch; the halt stays until resume.
    pub fn swd_take_trip(&self) -> Vec<u32> {
        match self.sys().swd.take_trip() {
            Some((a, d)) => vec![a, d],
            None => Vec::new(),
        }
    }

    pub fn swd_halted(&self) -> bool {
        self.sys.debug_halted()
    }

    /// External halt request (probe/GDB Ctrl-C path): sets C_DEBUGEN+C_HALT.
    pub fn swd_halt(&self) {
        self.sys().swd.halt();
    }

    /// Debugger resume: clears C_HALT (C_DEBUGEN stays, like silicon).
    pub fn swd_resume(&self) {
        self.sys().swd.resume();
    }

    /// Single-step the halted core once (0/1 executed; faults stay live).
    pub fn swd_step(&mut self) -> u32 {
        let (sys, emu) = self.parts();
        sys.swd.take_step_pending();
        debug_single_step(sys, &mut emu.cpu, &mut emu.mem)
    }

    /// DCRSR-style core register read (0-12, 13 SP, 14 LR, 15 PC, 16 xPSR,
    /// 17 MSP, 18 PSP). Synchronous: DCRDR holds the value on return.
    pub fn swd_reg_read(&mut self, idx: u32) -> u32 {
        let (sys, emu) = self.parts();
        sys.swd.dcrsr_write(idx & 0x7F);
        sys.swd.take_xfer_pending();
        debug_do_transfer(sys, &mut emu.cpu);
        sys.swd.dcrdr_read()
    }

    /// DCRSR-style core register write (same numbering). Synchronous.
    pub fn swd_reg_write(&mut self, idx: u32, value: u32) {
        let (sys, emu) = self.parts();
        sys.swd.dcrdr_write(value);
        sys.swd.dcrsr_write((idx & 0x7F) | (1 << 16));
        sys.swd.take_xfer_pending();
        debug_do_transfer(sys, &mut emu.cpu);
    }

    pub fn swd_jtag_reset(&self) {
        self.sys().swd.jtag_reset();
    }

    pub fn swd_jtag_ir(&self, ir: u32) {
        self.sys().swd.jtag_ir_write(ir as u8);
    }

    pub fn swd_jtag_idcode(&self) -> u32 {
        self.sys().swd.jtag_idcode()
    }

    pub fn swd_jtag_dp(&self, addr: u32, rnw: bool, wdata: u32) -> u32 {
        self.sys().swd.jtag_dp(addr, rnw, wdata)
    }

    /// JTAG APACC shift with explicit bank. DRW register moves data like the
    /// SWD AP path (rnw=true reads, false writes); other registers are direct.
    pub fn swd_jtag_ap(&mut self, bank: u32, reg: u32, rnw: bool, wdata: u32) -> u32 {
        if bank == 0 && reg & 0xC == 0xC {
            if rnw {
                return self.swd_ap_read(bank, reg);
            }
            self.swd_ap_write(bank, reg, wdata);
            return 0;
        }
        self.sys().swd.jtag_ap_reg(bank, reg, rnw, wdata)
    }

    /// Step the CPU with inline exception delivery. Time while waiting for an
    /// interrupt is credited to the board, bounded by the next external event.
    pub fn board_step(&mut self, slice: u32) -> u32 {
        let (sys, emu) = self.parts();
        let cpu = &mut emu.cpu;
        cpu.deliver_irqs = true;
        sys.set_intr_masks(cpu.regs.primask, cpu.regs.basepri);
        sys.batch_progress_store(0);
        let irq = sys.intr.borrow_mut().next(sys);
        if irq > -100 {
            cpu.take_exception(sys, &mut emu.mem, irq);
        }
        let count = cpu.run(sys, &mut emu.mem, slice);
        if cpu.sleeping { count.max(slice) } else { count }
    }
}

#[cfg(test)]
#[allow(unused_imports)]
pub(crate) use crate::test_util::native::*;
