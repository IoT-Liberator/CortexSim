//! Rounds of a loop that change nothing, as firmware makes them while it
//! waits. Two arrivals at one backward jump's target with the same state,
//! and nothing marked in between (`FlatMemory::touched`), repeat until
//! something outside `Cpu::run` changes memory or raises an interrupt.

use super::{Cpu, FlatMemory};
use crate::system::WasmSystem;
use std::sync::OnceLock;

/// What `Cpu::run` does with rounds of a loop that change nothing. `Skip`
/// counts them without executing them and must give byte-identical traces;
/// `Check` executes them and panics if one is not as proven. Set `Cpu::still`,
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
        static MODE: OnceLock<StillRounds> = OnceLock::new();
        *MODE.get_or_init(|| match std::env::var("CORTEXSIM_STILL").as_deref() {
            Err(_) | Ok("off") => Self::Off,
            Ok("check") => Self::Check,
            Ok("skip") => Self::Skip,
            Ok(other) => panic!("CORTEXSIM_STILL={other}: use off, check or skip"),
        })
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

/// Proven rounds that `Check` still has to execute: the counts at which the
/// next one and the last one end.
struct Proof {
    len: u32,
    next: u32,
    end: u32,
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
            return self.verify(cpu, mem, *done);
        }
        if let Some(a) = &self.anchor {
            let len = *done - a.done;
            if len <= MAX_ROUND {
                // r15 is compared with the other registers: another jump's
                // target leaves the remembered place alone.
                if cpu.regs.r[15] != a.r[15] {
                    return;
                }
                if !mem.touched.get() && a.holds(cpu) {
                    return self.proven(cpu, sys, len, done, budget);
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

    fn proven(&mut self, cpu: &mut Cpu, sys: &WasmSystem, len: u32, done: &mut u32, budget: u32) {
        let rounds = (budget - *done) / len;
        if rounds == 0 {
            return;
        }
        cpu.still_rounds += u64::from(rounds);
        cpu.still_instructions += u64::from(rounds * len);
        if cpu.still == StillRounds::Check {
            self.proof = Some(Proof { len, next: *done + len, end: *done + rounds * len });
        } else {
            self.anchor = None;
            *done += rounds * len;
            sys.batch_progress_store(*done);
        }
    }

    fn verify(&mut self, cpu: &Cpu, mem: &FlatMemory, done: u32) {
        let (Some(a), Some(p)) = (&self.anchor, &mut self.proof) else { return };
        if done < p.next {
            return;
        }
        assert!(
            done == p.next && !mem.touched.get() && a.holds(cpu),
            "still round at {:#010x} of {} instructions was not still: {} counted too many, \
             touched {}, IT {}, xPSR {:#010x} was {:#010x}, r0-r15 {:x?} were {:x?}",
            a.r[15] & !1,
            p.len,
            done - p.next,
            mem.touched.get(),
            cpu.it_n,
            cpu.regs.xpsr,
            a.xpsr,
            cpu.regs.r,
            a.r,
        );
        if p.next == p.end {
            *self = Self::default();
        } else {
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
