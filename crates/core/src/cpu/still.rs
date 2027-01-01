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
//! registers MRS reads, and the value of every byte of every word the round
//! loaded and of the six each of its dispatches could fetch. If one of those
//! bytes cannot be looked at, there is no proof. Whoever wrote memory (DMA,
//! the host, a model, the flash controller) and by whatever path, a changed
//! byte is seen at the next arrival; no writer has to report. A byte written
//! with the value it had, or changed and changed back, leaves the round what
//! it was. The loaded words are learnt by noting a round's loads as it
//! executes, which is done where a proof was made before ([`Notes`]). A
//! carried proof is also dropped at an exception, a mark, a changed setting, a
//! pending flash operation, the MPU or a watchpoint.
//!
//! In `Check` the witness of a carried proof is the re-execution of its rounds.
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

/// After this many recordings in a row at one address that gave no proof (an
/// ordinary wake can cost two), the next `BACK_OFF` proofs made there are not
/// recorded; after them one more such recording does it again.
const MISSES: u32 = 4;
const BACK_OFF: u32 = 64;

/// Where loads are worth noting.
#[derive(Default)]
pub(super) struct Notes {
    /// Where the last proof was made without its reads noted: the next round
    /// looked for there notes them.
    hot: u32,
    /// The two addresses whose recordings last gave no proof, the latest
    /// first, so that two failing loops in turn do not clear each other's
    /// count.
    failed: [Failed; 2],
}

/// The recordings at one address that gave no proof.
#[derive(Default)]
struct Failed {
    at: u32,
    /// How many in a row.
    misses: u32,
    /// Proofs there still to pass over.
    wait: u32,
}

impl Notes {
    fn backing_off(&self, pc: u32) -> bool {
        self.failed.iter().any(|f| f.at == pc && f.wait > 0)
    }

    fn proven_unnoted(&mut self, pc: u32) {
        match self.failed.iter_mut().find(|f| f.at == pc && f.wait > 0) {
            Some(f) => f.wait -= 1,
            None => self.hot = pc,
        }
    }

    fn miss(&mut self, pc: u32) {
        if self.failed[0].at != pc {
            self.failed.swap(0, 1);
            if self.failed[0].at != pc {
                self.failed[0] = Failed { at: pc, ..Failed::default() };
            }
        }
        let f = &mut self.failed[0];
        f.misses += 1;
        if f.misses >= MISSES {
            f.wait = BACK_OFF;
            if self.hot == pc {
                self.hot = 0;
            }
        }
    }

    fn hit(&mut self, pc: u32) {
        if let Some(f) = self.failed.iter_mut().find(|f| f.at == pc) {
            f.misses = 0;
        }
    }
}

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
    /// What the round loaded and could fetch: runs of consecutive bytes, each
    /// within one region.
    runs: Vec<(u32, Vec<u8>)>,
}

impl Carried {
    /// `None` where the round read too much, or something that cannot be
    /// looked at again. `starts` are where its dispatches began.
    fn new(cpu: &Cpu, mem: &FlatMemory, len: u32, reads: Vec<u32>, starts: &[u32]) -> Option<Box<Self>> {
        if reads.len() > MAX_READS || reads.iter().filter(|&&w| mem.in_writable(w)).count() > MAX_RAM_WORDS {
            return None;
        }
        let loaded = reads.iter().flat_map(|&w| (0..4).map(move |i| w.wrapping_add(i)));
        // A dispatch fetches up to three halfwords from `pc`.
        let fetched = starts.iter().flat_map(|&pc| (0..6).map(move |i| pc.wrapping_add(i)));
        let mut bytes: Vec<u32> = loaded.chain(fetched).collect();
        bytes.sort_unstable();
        bytes.dedup();
        let mut runs: Vec<(u32, Vec<u8>)> = Vec::new();
        for a in bytes {
            #[cfg(test)]
            if mem.holed.get() && mem.peek::<4>(a & !3).is_none() {
                continue;
            }
            let [byte] = mem.peek(a)?;
            if let Some((at, run)) = runs.last_mut() {
                if at.wrapping_add(run.len() as u32) == a {
                    run.push(byte);
                    // A run is compared as one slice of one region.
                    if mem.holds(*at, run) {
                        continue;
                    }
                    run.pop();
                }
            }
            runs.push((a, vec![byte]));
        }
        Some(Box::new(Self {
            mode: cpu.still,
            r: cpu.regs.r,
            xpsr: cpu.regs.xpsr,
            special: special(cpu),
            len,
            runs,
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
                self.give_up(cpu, mem);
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
        self.give_up(cpu, mem);
        let quiet = budget - *done >= MIN_LEFT && cpu.it_n == 0 && quiet(sys);
        self.anchor = quiet.then(|| Anchor { done: *done, r: cpu.regs.r, xpsr: cpu.regs.xpsr });
        mem.touched.set(false);
        let pc = cpu.regs.r[15];
        let wanted = pc == cpu.still_notes.hot || cpu.carried.as_ref().is_some_and(|c| c.r[15] == pc);
        if quiet && wanted && !cpu.still_notes.backing_off(pc) {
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

    /// A recording under way ends without a proof.
    fn give_up(&mut self, cpu: &mut Cpu, mem: &FlatMemory) {
        if let (true, Some(a)) = (self.noting, &self.anchor) {
            cpu.still_notes.miss(a.r[15]);
        }
        self.stop_noting(mem);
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
        self.anchor = Some(Anchor { done: *done, r: c.r, xpsr: c.xpsr });
        // Nothing was marked since the slice began: RAM is still as copied.
        let ram = self.ram_at_start.take();
        self.leave_out(cpu, sys, mem, c.len, done, budget, ram);
        cpu.carried = Some(c);
        true
    }

    fn proven(&mut self, cpu: &mut Cpu, sys: &WasmSystem, mem: &FlatMemory, len: u32, done: &mut u32, budget: u32) {
        let pc = cpu.regs.r[15];
        if self.noting {
            let reads = self.stop_noting(mem);
            let carried = if quiet(sys) { Carried::new(cpu, mem, len, reads, &self.starts) } else { None };
            if let Some(c) = carried {
                cpu.carried = Some(c);
                cpu.still_proofs += 1;
                cpu.still_notes.hit(pc);
            } else {
                cpu.still_notes.miss(pc);
            }
        } else {
            cpu.still_notes.proven_unnoted(pc);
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

#[cfg(test)]
mod tests {
    use super::{Notes, MISSES};

    const A: u32 = 0x0800_0100;
    const B: u32 = 0x0800_0200;

    #[test]
    fn a_miss_elsewhere_does_not_take_over_a_pause() {
        let mut n = Notes::default();
        (0..MISSES).for_each(|_| n.miss(A));
        assert!(n.backing_off(A));
        n.miss(B);
        assert!(!n.backing_off(B));
        assert!(n.backing_off(A));
    }

    #[test]
    fn two_loops_failing_in_turn_both_back_off() {
        let mut n = Notes::default();
        for _ in 0..MISSES {
            n.miss(A);
            n.miss(B);
        }
        assert!(n.backing_off(A) && n.backing_off(B));
    }
}
