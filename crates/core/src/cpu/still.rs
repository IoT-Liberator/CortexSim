//! Rounds of a loop that change nothing, as firmware makes them while it
//! waits. Two arrivals at one backward jump's target with the same state,
//! and nothing marked in between (`FlatMemory::touched`), repeat until
//! something outside `Cpu::run` changes memory or raises an interrupt.
//!
//! They repeat because an unmarked round depends on r0-r15, xPSR, state it
//! does not change and plain memory it does not write. Its instructions see
//! time and the outside world only through accesses that set the mark, and
//! the runner changes memory or pends interrupts only between slices, each of
//! which proves its rounds anew.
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
/// Measured with a million 128-instruction batches of a waiting loop, a stretch
/// in each, and 256 KiB of RAM: Off 0.63-0.65 s, Check 1.21-1.23 s (1.9x).
const CHECK_RAM_FIRST: u64 = 1000;
const CHECK_RAM_ONE_IN: u64 = 101;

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
}

impl Rounds {
    #[inline(always)]
    pub(super) fn verifying(&self) -> bool {
        self.proof.is_some()
    }

    /// Called between instructions after a backward jump, and after every one
    /// while `verifying`.
    #[inline(never)]
    pub(super) fn visit(&mut self, cpu: &mut Cpu, sys: &WasmSystem, mem: &FlatMemory, done: &mut u32, budget: u32) {
        if self.proof.is_some() {
            return self.verify(cpu, sys, mem, *done);
        }
        if let Some(a) = &self.anchor {
            let len = *done - a.done;
            if len <= MAX_ROUND {
                // r15 is compared with the other registers: another jump's
                // target leaves the remembered place alone.
                if cpu.regs.r[15] != a.r[15] {
                    return;
                }
                if !mem.marked() && a.holds(cpu) {
                    return self.proven(cpu, sys, mem, len, done, budget);
                }
            }
        }
        // A watchpoint, the MPU or a pending flash operation can act in a
        // round that marks nothing.
        let quiet = budget - *done >= MIN_LEFT
            && cpu.it_n == 0
            && sys.p.flash_ready.get() == 0
            && !sys.mpu.enabled()
            && !sys.watch_on();
        self.anchor = quiet.then(|| Anchor { done: *done, r: cpu.regs.r, xpsr: cpu.regs.xpsr });
        mem.touched.set(false);
    }

    fn proven(&mut self, cpu: &mut Cpu, sys: &WasmSystem, mem: &FlatMemory, len: u32, done: &mut u32, budget: u32) {
        let rounds = (budget - *done) / len;
        if rounds == 0 {
            return;
        }
        cpu.still_rounds += u64::from(rounds);
        cpu.still_instructions += u64::from(rounds * len);
        if cpu.still == StillRounds::Check {
            cpu.still_stretches += 1;
            let n = cpu.still_stretches;
            let copy = n <= CHECK_RAM_FIRST || n % CHECK_RAM_ONE_IN == 0;
            self.proof = Some(Proof {
                len,
                next: *done + len,
                end: *done + rounds * len,
                first: true,
                then: Witness::of(cpu, sys),
                ram: copy.then(|| ram(mem).cloned().collect()),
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
            *self = Self::default();
        } else {
            p.first = false;
            p.next += p.len;
        }
    }

    /// The slice is over: `Check` must have seen every proven round.
    pub(super) fn finish(&self, cpu: &Cpu) {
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
