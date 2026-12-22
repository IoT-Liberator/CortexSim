//! Calls into the mask ROM. The ROM (operating system, Bluetooth stack,
//! flash driver, boot code) is not available, so nothing is mapped there:
//! entering it, or reading data from it, ends the run with [`RomStop`].
//!
//! A host can register a function per ROM address that stands in for the
//! code there ([`RomHooks::on`]). Real addresses belong in a private file
//! outside this repository, read with [`RomTable`]; this repository holds
//! the format and a synthetic example in its tests, no address of the chip.
//!
//! New code of this repository.

use std::collections::{BTreeMap, VecDeque};
use std::fmt;

use crate::cpu::{Cpu, FlatMemory, Memory};
use crate::mcu::Mcu;
use crate::system::{StrictKind, System};

/// Places in the ROM's address range that this emulator uses for itself:
/// where interrupts, tasks and the boot sequence come back to. Nothing is
/// known to lie there, and a table naming one is refused.
pub(crate) mod own {
    pub const FIRST: u32 = 0x0005_FFE0;
    pub const BOOT: u32 = FIRST;
    pub const TASK_END: u32 = FIRST + 4;
    pub const IDLE: u32 = FIRST + 8;
    pub const SWITCH: u32 = FIRST + 12;
    pub const TICK: u32 = FIRST + 16;
    pub const STRAY: u32 = FIRST + 20;
    pub const SERVICE: u32 = FIRST + 24;
}

/// Why and where the run met the missing ROM.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct RomStop {
    /// The core was about to execute `addr`; otherwise it read data there.
    pub execute: bool,
    pub addr: u32,
    /// The name a [`RomTable`] gives the address.
    pub name: Option<String>,
    /// For a call, `addr`; for a data read, the instruction after the one
    /// that read (whose destination register already holds 0).
    pub pc: u32,
    /// The caller's return address, Thumb bit included.
    pub lr: u32,
    /// r0 to r3: the arguments of a call.
    pub r: [u32; 4],
    /// Why a stand-in refused the call.
    pub why: Option<String>,
}

impl fmt::Display for RomStop {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        let what = if self.execute { "call into" } else { "data read from" };
        write!(f, "{what} the missing ROM at {:#010x}", self.addr)?;
        if let Some(n) = &self.name {
            write!(f, " ({n})")?;
        }
        let r = &self.r;
        write!(f, ", pc {:#010x}, lr {:#010x}, r0-r3 {:#x} {:#x} {:#x} {:#x}", self.pc, self.lr, r[0], r[1], r[2], r[3])
    }
}

/// What a stand-in did.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RomReturn {
    /// Return to the caller with this in r0.
    Value(u32),
    /// Return to the caller; the registers are as the function left them.
    Unchanged,
    /// Go on where the function pointed the registers, r15 included.
    Jump,
    /// Sleep until an interrupt, then call the function again.
    Sleep,
    /// Not handled: stop as if no function were registered.
    Refuse,
}

/// The machine as a stand-in sees it, at the ROM function's first
/// instruction.
pub struct RomCall<'a> {
    pub addr: u32,
    pub cpu: &'a mut Cpu,
    pub mem: &'a mut FlatMemory,
    pub sys: &'a System,
    /// Cycles the call takes (1 unless set: the real duration is unknown).
    pub cycles: u64,
    /// Why the call is refused, for the stop.
    pub why: Option<String>,
}

impl RomCall<'_> {
    /// Integer argument `n` by the Arm calling convention: r0 to r3, then
    /// the stack.
    pub fn arg(&self, n: u32) -> u32 {
        if n < 4 {
            self.cpu.regs.r[n as usize]
        } else {
            self.mem.read32(self.cpu.regs.r[13].wrapping_add(4 * (n - 4)))
        }
    }
}

type Handler = Box<dyn FnMut(&mut RomCall) -> RomReturn>;

/// The registered stand-ins and the names of ROM addresses.
#[derive(Default)]
pub struct RomHooks {
    handlers: BTreeMap<u32, Handler>,
    names: BTreeMap<u32, String>,
    /// Calls a stand-in answered, by address.
    served: BTreeMap<u32, u64>,
    recent: VecDeque<(u32, u32)>,
}

impl RomHooks {
    /// Serve calls to `addr` (Thumb bit ignored) with `f`.
    pub fn on(&mut self, addr: u32, f: impl FnMut(&mut RomCall) -> RomReturn + 'static) {
        self.handlers.insert(addr & !1, Box::new(f));
    }

    /// Take the names of `t`, for stops and for [`RomHooks::on_name`].
    pub fn set_names(&mut self, t: &RomTable) {
        self.names = t.entries.iter().map(|(a, n)| (*a, n.clone())).collect();
    }

    /// The functions that were answered: address, name, number of calls.
    pub fn served(&self) -> Vec<(u32, Option<&str>, u64)> {
        self.served.iter().filter(|(a, _)| **a < own::FIRST).map(|(a, n)| (*a, self.names.get(a).map(String::as_str), *n)).collect()
    }

    /// The last calls, oldest first: address, name, return address.
    pub fn recent(&self) -> Vec<(u32, Option<&str>, u32)> {
        self.recent.iter().map(|(a, lr)| (*a, self.names.get(a).map(String::as_str), *lr)).collect()
    }

    /// Serve the function a table named `name`. False: no such name.
    pub fn on_name(&mut self, name: &str, f: impl FnMut(&mut RomCall) -> RomReturn + 'static) -> bool {
        let a = self.names.iter().find(|(_, n)| *n == name).map(|(a, _)| *a);
        if let Some(a) = a {
            self.on(a, f);
        }
        a.is_some()
    }
}

/// Names of ROM addresses, from text: one `ADDRESS NAME` per line, the
/// address in hexadecimal with `0x`, `#` starting a comment. What follows
/// the name on its line is ignored.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct RomTable {
    /// (address without the Thumb bit, name)
    pub entries: Vec<(u32, String)>,
    /// Lines left out because their address is not in the ROM.
    pub outside: usize,
}

impl RomTable {
    /// `rom` is the size of the ROM, which starts at 0.
    pub fn parse(text: &str, rom: u32) -> Result<Self, String> {
        let mut t = RomTable::default();
        for (i, line) in text.lines().enumerate() {
            let line = line.split('#').next().unwrap_or("");
            let mut w = line.split_whitespace();
            let Some(a) = w.next() else { continue };
            let bad = |why: &str| format!("line {}: {why}", i + 1);
            let a = a.strip_prefix("0x").and_then(|h| u32::from_str_radix(h, 16).ok()).ok_or_else(|| bad("no 0x address"))? & !1;
            let name = w.next().ok_or_else(|| bad("no name"))?;
            // Notes behind the name, such as `calls=3`, are ignored.
            if a >= rom {
                t.outside += 1;
                continue;
            }
            if a >= own::FIRST {
                return Err(bad("this address is used by the emulator itself"));
            }
            if t.entries.iter().any(|(b, n)| *b == a || n == name) {
                return Err(bad("address or name given twice"));
            }
            t.entries.push((a, name.into()));
        }
        Ok(t)
    }

    pub fn load(path: &std::path::Path, rom: u32) -> Result<Self, String> {
        Self::parse(&std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?, rom)
    }
}

impl Mcu {
    pub(crate) fn rom_stop(&self, addr: u32, execute: bool) -> RomStop {
        let r = &self.cpu.regs.r;
        RomStop { execute, addr, name: self.rom.names.get(&addr).cloned(), pc: r[15] & !1, lr: r[14], r: [r[0], r[1], r[2], r[3]], why: None }
    }

    /// The core stands at ROM address `pc`: let the stand-in run and return
    /// to its caller, or say why not. A refused call leaves the core where
    /// it is, so running on stops again.
    pub(crate) fn rom_call(&mut self, pc: u32) -> Option<crate::mcu::Stop> {
        let sys = self.sys.clone();
        let mut stop = self.rom_stop(pc, true);
        if let Some(mut f) = self.rom.handlers.remove(&pc) {
            let mut c = RomCall { addr: pc, cpu: &mut self.cpu, mem: &mut self.mem, sys: &sys, cycles: 1, why: None };
            let ret = f(&mut c);
            let cycles = c.cycles.max(1);
            stop.why = c.why.take();
            self.rom.handlers.insert(pc, f);
            // A stand-in may choose where its caller goes on.
            let lr = self.cpu.regs.r[14];
            // Without its Thumb bit the return address is not one.
            if ret == RomReturn::Sleep || ret == RomReturn::Jump {
                if ret == RomReturn::Sleep && !sys.p.nvic.borrow().has_pending_masked(0, self.cpu.regs.basepri) {
                    self.cpu.sleeping = true;
                    sys.cpu_sleeping.set(true);
                }
                sys.advance_instruction_count(cycles);
                self.cpu.deliver_pending(&sys, &mut self.mem);
                return None;
            }
            if ret != RomReturn::Refuse && lr & 1 == 1 {
                if let RomReturn::Value(v) = ret {
                    self.cpu.regs.r[0] = v;
                }
                if lr >= 0xF000_0000 {
                    // An exception handler in ROM: the vector table may
                    // point there.
                    self.cpu.exception_return(&sys, &mut self.mem, lr, pc);
                } else {
                    self.cpu.regs.r[15] = lr;
                }
                *self.rom.served.entry(pc).or_default() += 1;
                if pc < own::FIRST {
                    if self.rom.recent.len() == 12 {
                        self.rom.recent.pop_front();
                    }
                    self.rom.recent.push_back((pc, stop.lr));
                }
                sys.advance_instruction_count(cycles);
                self.cpu.deliver_pending(&sys, &mut self.mem);
                return None;
            }
        }
        sys.strict_record(pc, false, StrictKind::Unmapped);
        self.strict_seen = sys.strict_errors();
        Some(crate::mcu::Stop::Rom(stop))
    }
}
