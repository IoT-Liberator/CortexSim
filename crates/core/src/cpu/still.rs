//! Rounds of a loop that change nothing, as firmware makes them while it
//! waits. Two arrivals at one backward jump's target with the same state,
//! and nothing marked in between (`FlatMemory::touched`), repeat until
//! something outside `Cpu::run` changes memory or raises an interrupt.
//!
//! They repeat because an unmarked round depends on r0-r15, xPSR, state it
//! does not change and plain memory it does not write. Its instructions see
//! time and the outside world only through accesses that set the mark, and
//! interrupts are delivered between instructions as ever.
//!
//! Between slices the runner may change anything, so a proof carried over a
//! slice's end ([`Carried`]) holds everything a round depends on, and is
//! believed only while all of it is as it was: r0-r15, xPSR, the special
//! registers MRS reads, and the value of every word the round loaded or
//! could fetch. Whoever wrote memory (DMA, the host, a model, the flash
//! controller) and by whatever path, a changed word is seen at the next
//! arrival; no writer has to report. A word written with the value it had,
//! or changed and changed back, leaves the round what it was. The words are
//! learnt by noting the loads of a round as it executes, which is done where
//! a proof was made before. A carried proof is also dropped at an exception,
//! a mark, a changed setting, a pending flash operation, the MPU or a
//! watchpoint.
//!
//! ARMv6-M is left out: it runs in `Cpu::run_v6m`, which has no such rule.

use super::{Cpu, FlatMemory};
use crate::system::WasmSystem;
use std::sync::OnceLock;

/// What `Cpu::run` does with rounds of a loop that change nothing. `Skip`
/// counts them without executing them and must give byte-identical traces;
/// `Check` executes them and panics if one is not as proven, or if a stretch
/// of them changed anything else of the CPU or of RAM. Set `Cpu::still`,
/// or `CORTEXSIM_STILL=off|check|skip` for every CPU of a process.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum StillRounds {
    #[default]
    Off,
    Check,
    Skip,
}

impl StillRounds {
    pub(super) fn from_env() -> Self {
        Self::Off.unless_env()
    }

    /// `self`, unless `CORTEXSIM_STILL` says otherwise.
    pub(crate) fn unless_env(self) -> Self {
        static MODE: OnceLock<Option<StillRounds>> = OnceLock::new();
        MODE.get_or_init(|| match std::env::var("CORTEXSIM_STILL").as_deref() {
            Err(_) => None,
            Ok("off") => Some(Self::Off),
            Ok("check") => Some(Self::Check),
            Ok("skip") => Some(Self::Skip),
            Ok(other) => panic!("CORTEXSIM_STILL={other}: use off, check or skip"),
        })
        .unwrap_or(self)
    }
}

/// The longest round looked for, in counted instructions. A call in a loop
/// adds backward jumps, so a remembered place is kept this long.
const MAX_ROUND: u32 = 64;
/// With less of the slice left there is nothing worth remembering.
const MIN_LEFT: u32 = 8;
/// The most words of RAM a round may load for its proof to be carried, and
/// the most of RAM and flash together.
const MAX_RAM_WORDS: usize = 16;
pub(super) const MAX_READS: usize = 64;

/// The state at the target of a backward jump.
struct Anchor {
    done: u32,
    r: [u32; 16],
    xpsr: u32,
}

impl Anchor {
    fn holds(&self, cpu: &Cpu) -> bool {
        cpu.regs.r == self.r && cpu.regs.xpsr == self.xpsr && cpu.it_n == 0
    }
}

/// `Check` copies RAM, and compares it after the first and the last round, for
/// each of a CPU's first `CHECK_RAM_FIRST` stretches and then for one in
/// `CHECK_RAM_ONE_IN` (a prime, so as not to keep step with the firmware).
/// For a carried proof the copy is the one made as the slice began.
/// Measured with a million 128-instruction batches of a waiting loop, a stretch
/// in each, and 256 KiB of RAM: Off 0.63-0.65 s, Check 1.21-1.23 s (1.9x).
const CHECK_RAM_FIRST: u64 = 1000;
const CHECK_RAM_ONE_IN: u64 = 101;

/// Is nothing on that can act in a round that marks nothing.
fn quiet(sys: &WasmSystem) -> bool {
    sys.p.flash_ready.get() == 0 && !sys.mpu.enabled() && !sys.watch_on()
}

/// The registers besides r0-r15 and xPSR that an unmarked instruction reads
/// (MRS), and the core's setting that changes what it reads.
fn special(cpu: &Cpu) -> [u32; 7] {
    let r = &cpu.regs;
    [cpu.read_msp(), cpu.read_psp(), r.primask, r.basepri, r.control, cpu.ipsr, u32::from(cpu.dsp)]
}

/// A proof that outlives its slice.
pub(super) struct Carried {
    mode: StillRounds,
    r: [u32; 16],
    xpsr: u32,
    special: [u32; 7],
    /// Counted instructions in a round.
    len: u32,
    /// What the round loaded and could fetch: runs of consecutive words.
    runs: Vec<(u32, Vec<u8>)>,
    /// `Check`'s own record of the RAM words loaded.
    ram_words: Vec<(u32, [u8; 4])>,
}

impl Carried {
    /// `None` where the round read too much, or something that cannot be
    /// looked at again. `starts` are where its dispatches began.
    fn new(cpu: &Cpu, mem: &FlatMemory, len: u32, reads: Vec<u32>, starts: &[u32]) -> Option<Box<Self>> {
        let ram_words: Vec<u32> = reads.iter().copied().filter(|&w| mem.in_writable(w)).collect();
        if reads.len() > MAX_READS || ram_words.len() > MAX_RAM_WORDS {
            return None;
        }
        if reads.iter().any(|&w| mem.peek(w).is_none()) {
            return None;
        }
        let mut words = reads;
        for &pc in starts {
            let first = pc & !3;
            mem.peek(first)?;
            // A dispatch fetches up to three halfwords from `pc`.
            words.extend([first, first.wrapping_add(4), first.wrapping_add(8)]);
        }
        words.sort_unstable();
        words.dedup();
        let mut runs: Vec<(u32, Vec<u8>)> = Vec::new();
        for w in words {
            // Past a region's end there is nothing to fetch.
            let Some(bytes) = mem.peek(w) else { continue };
            match runs.last_mut() {
                // Only within a region: a run is compared as one slice of it.
                Some((at, run)) if at.wrapping_add(run.len() as u32) == w && mem.holds(*at, &[run.as_slice(), &bytes].concat()) => {
                    run.extend(bytes)
                }
                _ => runs.push((w, bytes.to_vec())),
            }
        }
        Some(Box::new(Self {
            mode: cpu.still,
            r: cpu.regs.r,
            xpsr: cpu.regs.xpsr,
            special: special(cpu),
            len,
            runs,
            ram_words: ram_words.into_iter().filter_map(|w| Some((w, mem.peek(w)?))).collect(),
        }))
    }

    fn registers_hold(&self, cpu: &Cpu) -> bool {
        cpu.regs.r == self.r && cpu.regs.xpsr == self.xpsr && cpu.it_n == 0 && special(cpu) == self.special
    }

    fn memory_holds(&self, mem: &FlatMemory) -> bool {
        #[cfg(test)]
        if mem.deaf.get() {
            return true;
        }
        self.runs.iter().all(|(at, then)| mem.holds(*at, then))
    }
}

/// What a still stretch must leave alone besides r0-r15, xPSR and IT: read
/// where it lives, not from `touched`. FAULTMASK is not modelled.
struct Witness {
    msp: u32,
    psp: u32,
    primask: u32,
    basepri: u32,
    control: u32,
    s: [u32; 32],
    fpscr: u32,
    /// FPCCR and FPCAR, where the core has an FPU.
    lazy_fp: Option<(u32, u32)>,
    ipsr: u32,
    event: bool,
    wfe_sleep: bool,
    sleeping: bool,
    exclusive: Option<u32>,
    fault: Option<(u32, u16, u16, u8)>,
}

impl Witness {
    fn of(cpu: &Cpu, sys: &WasmSystem) -> Self {
        let r = &cpu.regs;
        Self {
            msp: cpu.read_msp(),
            psp: cpu.read_psp(),
            primask: r.primask,
            basepri: r.basepri,
            control: r.control,
            s: r.s,
            fpscr: r.fpscr,
            lazy_fp: cpu.fpu.then(|| (sys.p.read(sys, 0xE000_EF34, 4), sys.p.read(sys, 0xE000_EF38, 4))),
            ipsr: cpu.ipsr,
            event: cpu.event,
            wfe_sleep: cpu.wfe_sleep,
            sleeping: cpu.sleeping,
            exclusive: cpu.exclusive,
            fault: cpu.fault.map(|f| (f.pc, f.op1, f.op2, f.len)),
        }
    }

    /// Add the names of what is not as it was `then`.
    fn differences(&self, then: &Self, names: &mut Vec<&'static str>) {
        let same = [
            ("MSP", self.msp == then.msp),
            ("PSP", self.psp == then.psp),
            ("PRIMASK", self.primask == then.primask),
            ("BASEPRI", self.basepri == then.basepri),
            ("CONTROL", self.control == then.control),
            ("FP registers", self.s == then.s),
            ("FPSCR", self.fpscr == then.fpscr),
            ("lazy FP state", self.lazy_fp == then.lazy_fp),
            ("IPSR", self.ipsr == then.ipsr),
            ("event register", self.event == then.event),
            ("WFE sleep", self.wfe_sleep == then.wfe_sleep),
            ("sleeping", self.sleeping == then.sleeping),
            ("exclusive monitor", self.exclusive == then.exclusive),
            ("fault", self.fault == then.fault),
        ];
        names.extend(same.iter().filter(|(_, same)| !same).map(|(name, _)| *name));
    }
}

/// Which of `Check`'s stretches compare RAM.
fn sampled(stretch: u64) -> bool {
    stretch <= CHECK_RAM_FIRST || stretch % CHECK_RAM_ONE_IN == 0
}

/// Guest RAM: the main RAM and every extra region.
fn ram(mem: &FlatMemory) -> impl Iterator<Item = &Vec<u8>> {
    std::iter::once(&mem.ram).chain(mem.extra.iter().map(|r| &r.data))
}

/// Proven rounds that `Check` still has to execute: the counts at which the
/// next one and the last one end, and what must be found unchanged.
struct Proof {
    len: u32,
    next: u32,
    end: u32,
    first: bool,
    then: Witness,
    /// A copy of RAM, for the stretches that compare it.
    ram: Option<Vec<Vec<u8>>>,
}

/// What one slice knows. It ends with the slice.
#[derive(Default)]
pub(super) struct Rounds {
    anchor: Option<Anchor>,
    proof: Option<Proof>,
    /// Loads since the anchor are being noted, and where dispatches began.
    noting: bool,
    starts: Vec<u32>,
    /// RAM as the slice began, where `Check` will compare against it.
    ram_at_start: Option<Vec<Vec<u8>>>,
}

impl Rounds {
    #[inline(always)]
    pub(super) fn every_dispatch(&self) -> bool {
        self.noting || self.proof.is_some()
    }

    /// The slice begins, with whatever the runner did since the last.
    pub(super) fn start(&mut self, cpu: &mut Cpu, sys: &WasmSystem, mem: &FlatMemory) {
        mem.touched.set(false);
        let Some(c) = &cpu.carried else { return };
        if c.mode != cpu.still || !quiet(sys) {
            cpu.carried = None;
        } else if cpu.still == StillRounds::Check && sampled(cpu.still_stretches + 1) {
            self.ram_at_start = Some(ram(mem).cloned().collect());
        }
    }

    /// Called between instructions after a backward jump (`back`), and after
    /// every one while `every_dispatch`.
    #[inline(never)]
    pub(super) fn visit(&mut self, cpu: &mut Cpu, sys: &WasmSystem, mem: &FlatMemory, done: &mut u32, budget: u32, back: bool) {
        if self.proof.is_some() {
            return self.verify(cpu, sys, mem, *done);
        }
        let marked = mem.marked();
        if marked {
            cpu.carried = None;
            self.ram_at_start = None;
        }
        if self.noting {
            self.starts.push(cpu.regs.r[15] & !1);
            let too_long = self.anchor.as_ref().is_some_and(|a| *done - a.done > MAX_ROUND);
            if marked || too_long {
                self.stop_noting(mem);
            }
        }
        if !back {
            return;
        }
        if cpu.carried.as_ref().is_some_and(|c| c.r[15] == cpu.regs.r[15]) && self.carry_on(cpu, sys, mem, done, budget) {
            return;
        }
        if let Some(a) = &self.anchor {
            let len = *done - a.done;
            if len <= MAX_ROUND {
                // r15 is compared with the other registers: another jump's
                // target leaves the remembered place alone.
                if cpu.regs.r[15] != a.r[15] {
                    return;
                }
                if !marked && a.holds(cpu) {
                    return self.proven(cpu, sys, mem, len, done, budget);
                }
            }
        }
        self.stop_noting(mem);
        let quiet = budget - *done >= MIN_LEFT && cpu.it_n == 0 && quiet(sys);
        self.anchor = quiet.then(|| Anchor { done: *done, r: cpu.regs.r, xpsr: cpu.regs.xpsr });
        mem.touched.set(false);
        let pc = cpu.regs.r[15];
        if quiet && (pc == cpu.still_hot || cpu.carried.as_ref().is_some_and(|c| c.r[15] == pc)) {
            self.noting = true;
            self.starts.clear();
            self.starts.push(pc & !1);
            mem.record_loads();
        }
    }

    fn stop_noting(&mut self, mem: &FlatMemory) -> Vec<u32> {
        self.noting = false;
        mem.stop_recording()
    }

    /// At the carried proof's address: leave out rounds if it still holds.
    fn carry_on(&mut self, cpu: &mut Cpu, sys: &WasmSystem, mem: &FlatMemory, done: &mut u32, budget: u32) -> bool {
        let Some(c) = cpu.carried.take() else { return false };
        if budget - *done < c.len || mem.marked() || !c.registers_hold(cpu) {
            cpu.carried = Some(c);
            return false;
        }
        self.stop_noting(mem);
        if !quiet(sys) || !c.memory_holds(mem) {
            return false;
        }
        if cpu.still == StillRounds::Check {
            for &(at, then) in &c.ram_words {
                assert!(
                    mem.peek(at) == Some(then),
                    "carried still proof at {:#010x}: the word at {at:#010x} of its read set changed",
                    c.r[15] & !1,
                );
            }
        }
        self.anchor = Some(Anchor { done: *done, r: c.r, xpsr: c.xpsr });
        // Nothing was marked since the slice began: RAM is still as copied.
        let ram = self.ram_at_start.take();
        self.leave_out(cpu, sys, mem, c.len, done, budget, ram);
        cpu.carried = Some(c);
        true
    }

    fn proven(&mut self, cpu: &mut Cpu, sys: &WasmSystem, mem: &FlatMemory, len: u32, done: &mut u32, budget: u32) {
        if self.noting {
            let reads = self.stop_noting(mem);
            if quiet(sys) {
                if let Some(c) = Carried::new(cpu, mem, len, reads, &self.starts) {
                    cpu.carried = Some(c);
                    cpu.still_proofs += 1;
                }
            }
        } else {
            cpu.still_hot = cpu.regs.r[15];
        }
        if budget - *done >= len {
            self.leave_out(cpu, sys, mem, len, done, budget, None);
        }
    }

    /// Whole rounds of `len` fit the budget and are as `anchor` says: skip
    /// them, or in `Check` set out to verify them. `copied` is RAM as it was
    /// before the slice's first instruction, if still wanted.
    #[allow(clippy::too_many_arguments)]
    fn leave_out(
        &mut self,
        cpu: &mut Cpu,
        sys: &WasmSystem,
        mem: &FlatMemory,
        len: u32,
        done: &mut u32,
        budget: u32,
        copied: Option<Vec<Vec<u8>>>,
    ) {
        let rounds = (budget - *done) / len;
        cpu.still_rounds += u64::from(rounds);
        cpu.still_instructions += u64::from(rounds * len);
        if cpu.still == StillRounds::Check {
            cpu.still_stretches += 1;
            self.proof = Some(Proof {
                len,
                next: *done + len,
                end: *done + rounds * len,
                first: true,
                then: Witness::of(cpu, sys),
                ram: sampled(cpu.still_stretches).then(|| copied.unwrap_or_else(|| ram(mem).cloned().collect())),
            });
        } else {
            self.anchor = None;
            *done += rounds * len;
            sys.batch_progress_store(*done);
        }
    }

    fn verify(&mut self, cpu: &Cpu, sys: &WasmSystem, mem: &FlatMemory, done: u32) {
        let (Some(a), Some(p)) = (&self.anchor, &mut self.proof) else { return };
        if done < p.next {
            return;
        }
        let last = p.next == p.end;
        let mut differs = Vec::new();
        let round = [
            ("instruction count", done == p.next),
            ("touched mark", !mem.marked()),
            ("r0-r15", cpu.regs.r == a.r),
            ("xPSR", cpu.regs.xpsr == a.xpsr),
            ("IT state", cpu.it_n == 0),
        ];
        differs.extend(round.iter().filter(|(_, same)| !same).map(|(name, _)| *name));
        if (p.first || last) && p.ram.as_ref().is_some_and(|then| !then.iter().eq(ram(mem))) {
            differs.push("RAM");
        }
        if last {
            Witness::of(cpu, sys).differences(&p.then, &mut differs);
        }
        assert!(
            differs.is_empty(),
            "still round at {:#010x} of {} instructions was not still, differs: {} \
             (at count {done}, {} expected; xPSR {:#010x} was {:#010x}; r0-r15 {:x?} were {:x?})",
            a.r[15] & !1,
            p.len,
            differs.join(", "),
            p.next,
            cpu.regs.xpsr,
            a.xpsr,
            cpu.regs.r,
            a.r,
        );
        if last {
            self.anchor = None;
            self.proof = None;
        } else {
            p.first = false;
            p.next += p.len;
        }
    }

    /// The slice is over: `Check` must have seen every proven round.
    pub(super) fn finish(&mut self, cpu: &mut Cpu, mem: &FlatMemory) {
        self.stop_noting(mem);
        if mem.marked() {
            cpu.carried = None;
        }
        if let (Some(a), Some(p)) = (&self.anchor, &self.proof) {
            panic!(
                "still rounds at {:#010x}: the slice ended {} instructions early (fault {:?}, sleeping {})",
                a.r[15] & !1,
                p.end - p.next + p.len,
                cpu.fault,
                cpu.sleeping,
            );
        }
    }
}
