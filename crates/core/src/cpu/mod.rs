// SPDX-License-Identifier: MIT
//
// ARMv7-M Thumb-2 interpreter core + guest memory.
// Provenance: first prototyped in danish9661/stm32F4-emulator
// (stm32-periph-wasm/src/cpu/) and ported M4→M3 here by the same author.
// All original work, MIT like the rest of the repo (see docs/PATH_B.md).
pub mod regs;
pub mod mem;
pub(crate) mod thumb;
mod v6m;
pub(crate) mod fpu;
pub(crate) mod dsp;
mod still;
// NOTE: the vendored F407 `tests` module is deleted (it needed F407 SVD,
// firmware images and harness shims that don't exist in this tree). Its
// portable core — the SVC roundtrip + ISA snippet probes — lives in
// `isa_tests.rs` on a firmware-free harness instead.
#[cfg(all(test, feature = "stm32f1"))]
mod smoke;
#[cfg(all(test, feature = "stm32f1"))]
mod board_tests;
#[cfg(all(test, feature = "stm32f1"))]
mod core_tests;
#[cfg(all(test, feature = "stm32f1"))]
mod isa_tests;
#[cfg(all(test, feature = "stm32f1"))]
mod census;
#[cfg(all(test, feature = "stm32f1"))]
mod diffuzz;
#[cfg(all(test, feature = "stm32f1"))]
mod still_tests;

pub use regs::Regs;
pub use mem::{FlatMemory, Memory};
pub use still::StillRounds;
use crate::system::WasmSystem;

/// EXC_RETURN values we support (thread mode). F1 (return to handler) is
/// nested-interrupt territory and faults loudly for now.
pub const EXC_RETURN_MSP: u32 = 0xFFFFFFF9;
pub const EXC_RETURN_PSP: u32 = 0xFFFFFFFD;
pub const EXC_RETURN_HANDLER: u32 = 0xFFFFFFF1;

/// The CPU stopped because of this (unknown instruction, BKPT, branch to
/// ARM state, ...). `pc` is the faulting instruction address (without thumb
/// bit); `op1`/`op2` are the raw halfwords; `len` is 2 or 4.
#[derive(Clone, Copy, Debug, Default)]
pub struct CpuFault {
    pub pc: u32,
    pub op1: u16,
    pub op2: u16,
    pub len: u8,
}

/// One entered exception: its number and the size of the frame it pushed
/// (0x20 basic, 0x68 with the FP extension state).
#[derive(Clone, Copy, Debug)]
pub struct ExcEntry {
    pub irq: i32,
    pub fp_size: u32,
}

pub struct Cpu {
    pub regs: Regs,
    pub fault: Option<CpuFault>,
    // IT-block state. `n == 0` means no active block. `idx` counts consumed
    // instructions (1-based). See the IT rule in thumb.rs (`it_ok`): j>=2
    // uses `cond` iff mask bit (5-j) equals cond bit 0, else the inverse.
    pub it_cond: u8,
    pub it_mask: u8,
    pub it_n: u8,
    pub it_idx: u8,
    /// Exception number currently executing (0 = thread mode). Mirrors IPSR.
    pub ipsr: u32,
    /// Entered exceptions, innermost last (NVIC active-bit hygiene and the
    /// FP frame size of each).
    pub(crate) exc_stack: Vec<ExcEntry>,
    /// LDREX reservation address (word-aligned), None when clear. Single
    /// global monitor is exact on a single core; cleared on CLREX and on
    /// exception entry/return (firmware retry loops then behave like HW).
    pub exclusive: Option<u32>,
    /// Break `run()` when the model has a pending interrupt, so a driver
    /// with guest exception delivery can take it. Off by default: polling
    /// firmware (and the lazy batch-boundary driver) must run full budgets
    /// exactly, never stopping early on model IRQs.
    pub deliver_irqs: bool,
    /// Halted in WFI/WFE (low-power). JS advances virtual time and wakes
    /// via `wake()` when an interrupt is pending. Only set when
    /// `deliver_irqs` is on; otherwise WFI is a nop.
    pub sleeping: bool,
    /// DSP extension present (Cortex-M4). Cortex-M3 drivers set false, which
    /// faults SMLAXY/SMULXY/SMLAD/SMUAD/SMULW/SMLAW as UNDEFINED. Defaults
    /// true so the M4-verified behavior is unchanged.
    pub dsp: bool,
    /// Predicated 16-bit data-processing must not update APSR (ARM rule:
    /// 16-bit instructions in an IT block, other than CMP/CMN/TST, do not
    /// set flags). Set fresh by exec16/exec32 on every instruction; helpers
    /// (nz/add_flags/sub_flags) and T1 carry lines consult it, CMP/CMN/TST
    /// arms and all T2 arms ignore it.
    pub it_suppress: bool,
    /// FPv4-SP present (Cortex-M4F). Without it the coprocessor space is
    /// undefined (fault).
    pub fpu: bool,
    /// Double-precision datapath (never on the chips modelled here).
    pub fp_dp: bool,
    /// ARMv6-M (Cortex-M0): ARMv7-M-only encodings fault.
    pub v6m: bool,
    /// WFE event register (set by SEV, by any exception entry/return and
    /// by an interrupt becoming pending; consumed by WFE).
    pub event: bool,
    /// ARMv6-M: the current sleep is a WFE (its event register wakes it).
    pub wfe_sleep: bool,
    /// Debug: when Some, every exception entry (irq, return pc, sp) and
    /// return (-1000 - irq, pc, sp) is appended (bounded by the caller).
    pub exc_log: Option<Vec<(i32, u32, u32)>>,
    /// The host's observer of exception entry, off (None) by default.
    pub exception_observer: Option<ExceptionObserver>,
    /// Rounds of a loop that change nothing: see [`StillRounds`].
    pub still: StillRounds,
    /// Rounds `Skip` left out, or `Check` verified, and their instructions.
    /// Diagnostic only.
    pub still_rounds: u64,
    pub still_instructions: u64,
    /// Stretches `Check` has verified: it compares RAM for some of them.
    still_stretches: u64,
    /// Proofs made to outlive their slice. Diagnostic only.
    pub still_proofs: u64,
    /// The proof that does, if one is held.
    carried: Option<Box<still::Carried>>,
    /// Where the last proof was made without its reads noted: the next round
    /// looked for there notes them.
    still_hot: u32,
}

/// Effective privilege for MPU checks: handlers always run privileged;
// thread mode follows CONTROL.nPRIV (bit 0 set = unprivileged).
pub(crate) fn current_privileged(cpu: &Cpu) -> bool {
    cpu.ipsr != 0 || (cpu.regs.control & 1) == 0
}

/// Publish the CPU's privilege to the model (FlatMemory has no CPU context
/// of its own). Called on MSR CONTROL, exception entry and return — the only
/// events that can change it.
pub(crate) fn sync_privilege(cpu: &Cpu, sys: &WasmSystem) {
    sys.set_privileged(current_privileged(cpu));
}

/// Called as an exception is entered, with its number (16 + IRQ number, as
/// IPSR reads in the handler) and the core cycle.
pub type ExceptionObserver = Box<dyn FnMut(u32, u64)>;

impl Cpu {
    /// Tell the observer, if the host set one.
    #[inline]
    fn observe_entry(&mut self, sys: &WasmSystem, number: u32) {
        if let Some(observer) = self.exception_observer.as_mut() {
            observer(number, sys.effective_instruction_count());
        }
    }

    pub fn new(sp: u32, pc: u32) -> Self {
        Self {
            regs: Regs::new(sp, pc),
            fault: None,
            it_cond: 0,
            it_mask: 0,
            it_n: 0,
            it_idx: 0,
            ipsr: 0,
            exc_stack: Vec::new(),
            deliver_irqs: false,
            sleeping: false,
            dsp: true,
            it_suppress: false,
            exclusive: None,
            fpu: false,
            fp_dp: false,
            v6m: false,
            event: false,
            wfe_sleep: false,
            exc_log: None,
            exception_observer: None,
            still: StillRounds::from_env(),
            still_rounds: 0,
            still_instructions: 0,
            still_stretches: 0,
            still_proofs: 0,
            carried: None,
            still_hot: 0,
        }
    }
    pub fn reset(&mut self, sys: &WasmSystem, sp: u32, pc: u32) {
        self.regs = Regs::new(sp, pc);
        self.fault = None;
        self.it_cond = 0;
        self.it_mask = 0;
        self.it_n = 0;
        self.it_idx = 0;
        self.ipsr = 0;
        sys.vect_active.set(0);
        self.exc_stack.clear();
        self.sleeping = false;
        sys.cpu_sleeping.set(false);
        // NOTE: `dsp` is configuration, not CPU state — preserved across reset.
        // it_suppress is per-instruction transient (recomputed at each entry).
        self.it_suppress = false;
        self.exclusive = None;
        self.carried = None;
        self.still_hot = 0;
        if self.v6m {
            // B1.5.5: SP is word aligned and EPSR.T is bit 0 of the vector.
            self.regs.r[13] = sp & !3;
            self.regs.msp = sp & !3;
            self.regs.r[14] = 0xFFFF_FFFF;
            self.regs.r[15] = pc;
            self.event = false;
            self.wfe_sleep = false;
        }
    }

    /// Architectural xPSR for exception frames and live register snapshots.
    /// ITAdvance keeps IT[7:5] fixed and shifts only IT[4:0].
    pub(crate) fn live_xpsr(&self) -> u32 {
        let mut xpsr = (self.regs.xpsr & !0x0600_fdff) | (self.ipsr & 0x1ff);
        if self.it_n != 0 {
            let state = u32::from((self.it_cond << 4) | self.it_mask);
            let it = (state & 0xe0) | (((state & 0x1f) << self.it_idx) & 0x1f);
            xpsr |= ((it & 3) << 25) | ((it & 0xfc) << 8);
        }
        xpsr
    }

    /// Restart the remaining IT slots as an equivalent block at index zero.
    fn restore_it(&mut self, xpsr: u32) {
        let it = (((xpsr >> 25) & 3) | ((xpsr >> 8) & 0xfc)) as u8;
        self.it_mask = it & 0xf;
        self.it_idx = 0;
        if self.it_mask == 0 {
            self.it_cond = 0;
            self.it_n = 0;
        } else {
            self.it_cond = it >> 4;
            self.it_n = 4 - self.it_mask.trailing_zeros() as u8;
        }
    }

    /// Current stack pointer (r13 always mirrors it).
    #[inline]
    pub fn sp(&self) -> u32 {
        self.regs.r[13]
    }

    /// Read the MSP (banked). In handler mode MSP == r13; in thread+MSP
    /// mode r13 == msp too. Only thread+PSP mode differs.
    pub fn read_msp(&self) -> u32 {
        if self.ipsr == 0 && self.regs.control & 2 != 0 {
            self.regs.msp
        } else {
            self.regs.r[13]
        }
    }
    /// Read the PSP (banked).
    pub fn read_psp(&self) -> u32 {
        if self.ipsr == 0 && self.regs.control & 2 != 0 {
            self.regs.r[13]
        } else {
            self.regs.psp
        }
    }
    /// Write the MSP (banked): updates r13 too when MSP is current.
    pub fn write_msp(&mut self, v: u32) {        self.regs.msp = v;
        if self.ipsr != 0 || self.regs.control & 2 == 0 {
            self.regs.r[13] = v;
        }
    }
    /// Write the PSP (banked): updates r13 too when PSP is current.
    /// This is the FreeRTOS task-switch primitive (`msr psp, rX` in the
    /// PendSV handler while in handler mode only updates the bank).
    pub fn write_psp(&mut self, v: u32) {
        self.regs.psp = v;
        if self.ipsr == 0 && self.regs.control & 2 != 0 {
            self.regs.r[13] = v;
        }
    }

    /// Take an exception (ARMv7-M ExceptionEntry: PushStack + ExceptionTaken).
    ///
    /// Stacks the basic frame (R0-R3, R12, LR, PC, xPSR) on the current
    /// stack, 8-byte aligned when CCR.STKALIGN is set (xPSR bit 9 records
    /// the padding). With the FP extension and CONTROL.FPCA set the frame
    /// grows to the extended one (S0-S15, FPSCR): stored now when
    /// FPCCR.LSPEN is clear, else reserved and filled lazily (FPCCR.LSPACT,
    /// FPCAR) by the first FP instruction of the handler. Then loads the
    /// handler from the vector table (VTOR), enters handler mode on MSP and
    /// sets EXC_RETURN in LR. Nesting works the same way from handler mode.
    pub fn take_exception(&mut self, sys: &WasmSystem, mem: &mut FlatMemory, irq: i32) {
        mem.touch();
        self.carried = None;
        let vector = (16 + irq) as u32;
        if let Some(l) = self.exc_log.as_mut() {
            l.push((irq, self.regs.r[15], self.regs.r[13]));
        }
        self.observe_entry(sys, vector);
        let xpsr = self.live_xpsr() | 0x0100_0000;
        self.restore_it(0);
        self.wake(sys);
        // Exception entry sets the event register (WFE wakes on it).
        self.event = true;
        let was_psp = self.ipsr == 0 && self.regs.control & 2 != 0;
        if was_psp {
            self.regs.psp = self.regs.r[13];
        } else if self.ipsr == 0 {
            self.regs.msp = self.regs.r[13];
        }
        let fp_frame = self.fpu && self.regs.control & 4 != 0;
        let framesize: u32 = if fp_frame { 0x68 } else { 0x20 };
        let stkalign = self.v6m || sys.p.read(sys, 0xE000ED14, 4) & (1 << 9) != 0;
        let old_sp = self.regs.r[13];
        let force_align = stkalign;
        let sp_mask = if force_align { !4u32 } else { !0u32 };
        let frameptralign = (old_sp & 4 != 0) && force_align;
        let frameptr = old_sp.wrapping_sub(framesize) & sp_mask;
        let stacked_xpsr = (xpsr & !(1 << 9)) | if frameptralign { 1 << 9 } else { 0 };
        mem.write32(frameptr, self.regs.r[0]);
        mem.write32(frameptr.wrapping_add(4), self.regs.r[1]);
        mem.write32(frameptr.wrapping_add(8), self.regs.r[2]);
        mem.write32(frameptr.wrapping_add(12), self.regs.r[3]);
        mem.write32(frameptr.wrapping_add(16), self.regs.r[12]);
        mem.write32(frameptr.wrapping_add(20), self.regs.r[14]);
        mem.write32(frameptr.wrapping_add(24), self.regs.r[15] & !1);
        mem.write32(frameptr.wrapping_add(28), stacked_xpsr);
        if fp_frame {
            let fpccr = sys.p.read(sys, 0xE000EF34, 4);
            if fpccr & (1 << 30) == 0 {
                // LSPEN clear: state is stacked at entry.
                for i in 0..16 {
                    mem.write32(frameptr.wrapping_add(0x20 + 4 * i as u32), self.regs.s[i]);
                }
                mem.write32(frameptr.wrapping_add(0x60), self.regs.fpscr);
            } else {
                // Lazy: reserve the space, remember where it is.
                let user = !current_privileged(self);
                let thread = self.ipsr == 0;
                let v = (fpccr & !0x0000_000B)
                    | 1
                    | if user { 1 << 1 } else { 0 }
                    | if thread { 1 << 3 } else { 0 };
                sys.p.write(sys, 0xE000EF38, 4, frameptr.wrapping_add(0x20) & !7);
                sys.p.write(sys, 0xE000EF34, 4, v);
            }
        }
        let exc_return_basic: u32 = if self.ipsr != 0 {
            0xFFFF_FFF1
        } else if was_psp {
            0xFFFF_FFFD
        } else {
            0xFFFF_FFF9
        };
        let exc_return = if fp_frame { exc_return_basic & !0x10 } else { exc_return_basic };
        if was_psp {
            self.regs.psp = frameptr;
        } else {
            self.regs.msp = frameptr;
        }
        self.exc_stack.push(ExcEntry { irq, fp_size: framesize });
        self.regs.r[14] = exc_return;
        self.regs.r[13] = self.regs.msp;
        self.ipsr = vector;
        sys.vect_active.set(vector);
        // ExceptionTaken: the handler starts with no FP context.
        self.regs.control &= !4;
        if irq == crate::peripherals::nvic::irq::HARD_FAULT && sys.swd.vc_harderr() {
            sys.swd.halt_from_model();
        }
        self.exclusive = None;
        sync_privilege(self, sys);
        let vtor = sys.p.read(sys, 0xE000ED08, 4);
        let handler = mem.read32((vtor & !0x7F).wrapping_add(vector * 4));
        self.regs.r[15] = handler | 1;
    }

    /// An undefined instruction at the current PC: CFSR.UNDEFINSTR, then
    /// UsageFault if SHCSR.USGFAULTENA and it can preempt, else HardFault
    /// (HFSR.FORCED), taken at once with the faulting PC stacked.
    pub fn raise_undefined(&mut self, sys: &WasmSystem, mem: &mut FlatMemory) {
        use crate::peripherals::nvic::irq;
        // SCB bookkeeping and the escalation choice; the pend it makes is
        // replaced by the synchronous entry below.
        sys.p.raise_fault(sys, 3, 0);
        let usage = sys.p.nvic.borrow().is_pending(irq::USAGE_FAULT);
        let can_preempt = {
            let nvic = sys.p.nvic.borrow();
            nvic.effective_priority(irq::USAGE_FAULT) < nvic.current_priority(self.regs.basepri)
                && self.regs.primask == 0
        };
        let target = if usage && can_preempt { irq::USAGE_FAULT } else { irq::HARD_FAULT };
        {
            let mut nvic = sys.p.nvic.borrow_mut();
            nvic.clear_pending(irq::USAGE_FAULT);
            nvic.clear_pending(irq::HARD_FAULT);
        }
        self.raise_sync(sys, mem, target);
    }

    /// Synchronous exception (fault, NOCP UsageFault, SVC): account it as
    /// active in the NVIC like a dispatched one, then take it.
    pub fn raise_sync(&mut self, sys: &WasmSystem, mem: &mut FlatMemory, irq: i32) {
        sys.p.nvic.borrow_mut().push_active(irq);
        self.take_exception(sys, mem, irq);
    }

    /// Exception return for EXC_RETURN `exc` (ARMv7-M ExceptionReturn +
    /// PopStack). Valid values: F1/F9/FD (basic frame) and E1/E9/ED
    /// (extended FP frame, FP extension only). Anything else is recorded
    /// as a fault (on silicon an INVPC UsageFault).
    pub fn exception_return(
        &mut self,
        sys: &WasmSystem,
        mem: &mut FlatMemory,
        exc: u32,
        pc: u32,
    ) -> bool {
        mem.touch();
        self.carried = None;
        let base = exc | 0x10;
        let extended = exc & 0x10 == 0;
        let ok_base = base == EXC_RETURN_HANDLER || base == EXC_RETURN_MSP || base == EXC_RETURN_PSP;
        if !ok_base || (extended && !self.fpu) || self.exc_stack.is_empty() {
            self.fault = Some(CpuFault { pc, op1: 0x4770, op2: 0, len: 2 });
            return false;
        }
        let to_handler = base == EXC_RETURN_HANDLER;
        let to_psp = base == EXC_RETURN_PSP;
        let frameptr = if to_psp {
            if self.ipsr != 0 { self.regs.psp } else { self.regs.r[13] }
        } else {
            self.regs.r[13]
        };
        let r0 = mem.read32(frameptr);
        let r1 = mem.read32(frameptr.wrapping_add(4));
        let r2 = mem.read32(frameptr.wrapping_add(8));
        let r3 = mem.read32(frameptr.wrapping_add(12));
        let r12 = mem.read32(frameptr.wrapping_add(16));
        let lr = mem.read32(frameptr.wrapping_add(20));
        let retpc = mem.read32(frameptr.wrapping_add(24));
        let xpsr = mem.read32(frameptr.wrapping_add(28));
        let mut framesize = 0x20u32;
        if extended {
            framesize = 0x68;
            let fpccr = sys.p.read(sys, 0xE000EF34, 4);
            if fpccr & 1 != 0 {
                // LSPACT: the state was never stacked and is still live.
                sys.p.write(sys, 0xE000EF34, 4, fpccr & !1);
            } else {
                for i in 0..16 {
                    self.regs.s[i] = mem.read32(frameptr.wrapping_add(0x20 + 4 * i as u32));
                }
                self.regs.fpscr = mem.read32(frameptr.wrapping_add(0x60));
            }
        }
        let stkalign = self.v6m || sys.p.read(sys, 0xE000ED14, 4) & (1 << 9) != 0;
        let mut new_sp = frameptr.wrapping_add(framesize);
        if stkalign && xpsr & (1 << 9) != 0 {
            new_sp |= 4;
        }
        self.regs.r[0] = r0;
        self.regs.r[1] = r1;
        self.regs.r[2] = r2;
        self.regs.r[3] = r3;
        self.regs.r[12] = r12;
        self.regs.r[14] = lr;
        self.regs.xpsr = (xpsr & 0xF80F_0000) | 0x0100_0000;
        self.restore_it(xpsr);
        if to_psp {
            if self.ipsr != 0 {
                // The bank may be older: a nested return left it where the
                // outer handler's stack was at that moment.
                self.regs.msp = self.regs.r[13];
            }
            self.regs.psp = new_sp;
            self.regs.r[13] = new_sp;
            self.regs.control |= 2;
        } else {
            self.regs.msp = new_sp;
            self.regs.r[13] = new_sp;
            if !to_handler {
                self.regs.control &= !2;
            }
        }
        if self.fpu {
            if extended {
                self.regs.control |= 4;
            } else {
                self.regs.control &= !4;
            }
        }
        let entry = self.exc_stack.pop();
        self.ipsr = match self.exc_stack.last() {
            Some(outer) => (16 + outer.irq) as u32,
            None => 0,
        };
        sys.vect_active.set(self.ipsr);
        if to_handler != (self.ipsr != 0) {
            // EXC_RETURN disagrees with the nesting state: on silicon an
            // INVPC UsageFault; here a loud stop.
            self.fault = Some(CpuFault { pc, op1: 0x4770, op2: 0, len: 2 });
            return false;
        }
        sync_privilege(self, sys);
        self.exclusive = None;
        self.event = true;
        if let Some(e) = entry {
            sys.p.nvic.borrow_mut().clear_active_bit(e.irq);
        }
        sys.p.nvic.borrow_mut().clear_current_interrupt();
        if let Some(e) = entry.as_ref().filter(|e| e.irq >= 0 && sys.p.chip.is_some()) {
            // A level-sensitive line that is still asserted pends again.
            if sys.p.soc.irq_levels.borrow().iter().any(|&(i, _)| i32::from(i) == e.irq) {
                sys.p.nvic.borrow_mut().set_intr_pending(e.irq);
            }
        }
        if entry.map(|e| e.irq) == Some(crate::peripherals::nvic::irq::SYSTICK) {
            sys.p.nvic.borrow_mut().systick_take();
        }
        self.regs.r[15] = retpc | 1;
        if let Some(l) = self.exc_log.as_mut() {
            l.push((-1000 - entry.map_or(0, |e| e.irq), self.regs.r[15], self.regs.r[13]));
        }
        true
    }

    /// Cold MPU execute-never arm: records MMFSR + pends MemManage
    /// (escalating without MEMFAULTENA) and raises the diagnosable halt.
    /// Returns true when the run loop must break. Outlined so the hot
    /// fetch skeleton stays small for the JIT (see MPU_ON docs).
    #[cold]
    #[inline(never)]
    fn mpu_exec_denied(&mut self, sys: &WasmSystem, mem: &mut FlatMemory, pc: u32) -> bool {
        if sys.mpu_check_exec_slow(pc) {
            return false;
        }
        if self.fault.is_none() {
            self.fault = Some(CpuFault { pc, op1: mem.read16_raw(pc), op2: 0, len: 2 });
        }
        true
    }

    fn wake(&mut self, sys: &WasmSystem) {
        if self.sleeping && sys.p.in_deep_sleep() {
            sys.p.rcc_wake_from_stop(sys);
        }
        self.sleeping = false;
        sys.cpu_sleeping.set(false);
    }

    /// WFI can complete before exception entry. Check priority and NVIC
    /// enablement as if PRIMASK were zero, without consuming the request.
    fn wfi_ready(&self, sys: &WasmSystem) -> bool {
        sys.p.nvic.borrow().has_pending_masked(0, self.regs.basepri)
    }

    /// Take a pending exception now, as [`Cpu::run`] does after each
    /// instruction: for a runner that did the work of one itself.
    pub(crate) fn deliver_pending(&mut self, sys: &WasmSystem, mem: &mut FlatMemory) {
        if self.deliver_irqs && self.regs.primask == 0 && sys.p.nvic.borrow().has_pending() {
            sys.set_intr_masks(self.regs.primask, self.regs.basepri);
            let next = sys.intr.borrow_mut().next(sys);
            if next > -100 {
                self.take_exception(sys, mem, next);
            }
        }
    }

    pub fn run(&mut self, sys: &WasmSystem, mem: &mut FlatMemory, budget: u32) -> u32 {
        if self.v6m {
            return self.run_v6m(sys, mem, budget);
        }
        // Two copies of the loop, so that the rule costs nothing when off.
        match self.still {
            StillRounds::Off => {
                // A changed setting drops what was proven under the other.
                if self.carried.is_some() {
                    self.carried = None;
                }
                self.run_v7m::<false>(sys, mem, budget)
            }
            StillRounds::Check | StillRounds::Skip => self.run_v7m::<true>(sys, mem, budget),
        }
    }

    /// The ARMv7-M loop. `STILL`: look for still rounds.
    fn run_v7m<const STILL: bool>(&mut self, sys: &WasmSystem, mem: &mut FlatMemory, budget: u32) -> u32 {
        let mut done = 0;
        let mut rounds = still::Rounds::default();
        if STILL {
            rounds.start(self, sys, mem);
        }
        while done < budget {
            if self.fault.is_some() {
                break;
            }
            if self.sleeping {
                if self.regs.primask == 0 || !self.wfi_ready(sys) {
                    break;
                }
                self.wake(sys);
            }
            // Debug halt (DHCSR C_HALT / watchpoint trip / VC_HARDERR):
            // one mirror load + branch, same discipline as the WFI check
            // above. Set only on debug-state writes (cold).
            if sys.debug_halted() {
                break;
            }
            // I2C START batch break: let the JS runner answer the
            // I2cStart event (inject RX) before the guest reads DR.
            // One atomic swap + branch on the cold path (only set at
            // address-phase writes, transaction-rate).
            if sys.take_i2c_start_break() {
                sys.note_i2c_start_break_hit();
                break;
            }
            // A model rescheduled its next event (chip-described buses).
            if sys.strict.resched.get() {
                break;
            }
            let pc = self.regs.r[15] & !1;

            // MPU execute-never (no-op unless enabled): fault loudly instead
            // of silently running forbidden code. Outlined cold so the hot
            // fetch skeleton stays JIT-friendly (see MPU_ON docs).
            if sys.mpu.enabled() {
                core::hint::cold_path();
                if self.mpu_exec_denied(sys, mem, pc) {
                    break;
                }
            }
            // A single-bank F1 stalls on flash fetch during a program/erase.
            // Charge the board time up to this slice's boundary. SRAM routines
            // can still run, e.g. to poll FLASH_SR. No instruction is retired.
            if sys.p.flash_ready.get() != 0 {
                core::hint::cold_path();
                let wait = sys.p.flash_ready.get().saturating_sub(sys.effective_instruction_count());
                if wait == 0 {
                    sys.p.finish_flash(sys);
                } else if mem.in_flash(pc) || pc < mem.flash.len() as u32 {
                    done += wait.min(u64::from(budget - done)) as u32;
                    sys.batch_progress_store(done);
                    continue;
                }
            }
            // Fused wide fetch: one region resolve serves both halfwords
            // when pc..pc+3 is contained (the common case); otherwise fall
            // back to two halfword fetches (region edges, peripheral
            // windows — exact bad-record/model behavior there).
            let (op, o2, l) = match mem.fetch32_raw(pc) {
                Some(w) => {
                    let op = w as u16;
                    (op, (w >> 16) as u16, thumb::len(op))
                }
                None => {
                    if sys.p.enters_host_rom(pc) {
                        break; // the runner serves or reports the call
                    }
                    let op = mem.read16_raw(pc);
                    let l = thumb::len(op);
                    (op, if l == 4 { mem.read16_raw(pc + 2) } else { 0 }, l)
                }
            };
            // o2 doubles as the fusion lookahead: the high halfword of a
            // fused fetch, or 0 on the edge fallback (no template matches
            // 0 — fusion safely disabled there). exec returns the guest
            // instruction count (0 = stop/fault, 1, or 2 for a fused pair).
            let n = if l == 2 {
                // No speculative pair/triple when an event falls inside the
                // lookahead. A zero next halfword disables instruction fusion.
                let lookahead = if budget - done < 3 { 0 } else { o2 };
                thumb::dispatch16(self, sys, mem, op, pc, lookahead)
            } else {
                thumb::exec32(self, sys, mem, op, o2, pc)
            };
            if n == 0 {
                if self.fault.is_none() {
                    self.fault = Some(CpuFault { pc, op1: op, op2: 0, len: 2 });
                }
                break;
            }
            // No per-instruction stack-bank sync: the banks don't need it.
            // take_exception copies live r13 into the outgoing bank at
            // entry (and advances PSP past the frame); exception_return
            // re-syncs both banks to the unstacked SP; MRS/MSR go through
            // read/write_msp/psp, which resolve live r13 whenever it is
            // the current stack; MSR-CONTROL SPSEL swaps swap explicitly.
            // No production reader consumes a mid-thread bank value, and
            // no test asserts bank freshness after raw thread-mode stack
            // traffic (all bank asserts follow entry/return, which
            // maintain them) — so the old every-op sync (kept since the
            // FreeRTOS wedge, before the above discipline existed) was
            // pure overhead: two branches + a store per guest op.
            done += n;
            // Sub-batch clock progress mirror (one relaxed store per op —
            // A/B attribution: branch-gated every-64 measured slower than
            // the unconditional store on this box).
            sys.batch_progress_store(done);
            // Inline interrupt delivery (no JS pump needed): take the next
            // deliverable exception with PRIMASK clear — in thread mode AND
            // in handler mode, where a strictly-higher-priority IRQ preempts
            // (nested). Priority vs the active stack is enforced inside
            // get_next_pending_intr, so same-priority re-pends never nest and
            // depth is bounded by priority levels. Stacking is exact, so the
            // store completes, PC advances, then we stack the next PC.
            // Budget: route through intr_next() (shared 64-IRQ batch cap),
            // not the raw pop — a level-storming IRQ (e.g. CAN TX with its
            // flag uncleared) would otherwise take unboundedly every slice
            // and starve the firmware, a shape the lazy path already caps.
            // Idle fast path: skip the RefCell borrow + queue scan unless
            // the hint mirror says an IRQ may be pending (set on every
            // pend path, cleared lazily below on a proven-empty queue).
            if self.deliver_irqs && self.regs.primask == 0 && sys.nvic_pending_hint() {
                let pending = sys.p.nvic.borrow().has_pending();
                if pending {
                    // Bind first: `if let` would extend the borrow_mut guard
                    // through the body and take_exception would re-borrow.
                    // This pops the highest-priority pending IRQ (PRIMASK and
                    // BASEPRI through the masks copied just above) within
                    // the batch budget, and pushes the
                    // active stack entry that exception_return balances.
                    sys.set_intr_masks(self.regs.primask, self.regs.basepri);
                    let next = sys.intr.borrow_mut().next(sys);
                    if next > -100 {
                        self.take_exception(sys, mem, next);
                    }
                } else {
                    // Proven-empty queue: drop the hint so idle polling
                    // stays a single mirror load until the next pend.
                    sys.nvic_drop_hint();
                }
            }
            // A jump always ends a dispatch, so a backward one is seen as
            // a target not above the dispatch's own address. The exception is
            // a fused `cmp; beq .`, whose target is above the `cmp`: missed on
            // that dispatch, which costs speed only.
            if STILL {
                let back = (self.regs.r[15] & !1) <= pc;
                if back || rounds.every_dispatch() {
                    rounds.visit(self, sys, mem, &mut done, budget, back);
                }
            }
        }
        if STILL {
            rounds.finish(self, mem);
        }
        // Final sub-batch progress for however this slice ended (budget,
        // sleep, fault) — process_batch zeroes it as it folds `done` into
        // the instruction count.
        sys.batch_progress_store(done);
        done
    }
}
