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

use std::collections::BTreeMap;
use std::fmt;

use crate::cpu::{Cpu, FlatMemory, Memory};
use crate::mcu::Mcu;
use crate::system::{StrictKind, System};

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
/// address in hexadecimal with `0x`, `#` starting a comment.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct RomTable {
    /// (address without the Thumb bit, name)
    pub entries: Vec<(u32, String)>,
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
            if w.next().is_some() {
                return Err(bad("more than an address and a name"));
            }
            if a >= rom {
                return Err(bad("address outside the ROM"));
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
        RomStop { execute, addr, name: self.rom.names.get(&addr).cloned(), pc: r[15] & !1, lr: r[14], r: [r[0], r[1], r[2], r[3]] }
    }

    /// The core stands at ROM address `pc`: let the stand-in run and return
    /// to its caller, or say why not. A refused call leaves the core where
    /// it is, so running on stops again.
    pub(crate) fn rom_call(&mut self, pc: u32) -> Option<crate::mcu::Stop> {
        let sys = self.sys.clone();
        let stop = self.rom_stop(pc, true);
        if let Some(mut f) = self.rom.handlers.remove(&pc) {
            let mut c = RomCall { addr: pc, cpu: &mut self.cpu, mem: &mut self.mem, sys: &sys, cycles: 1 };
            let ret = f(&mut c);
            let cycles = c.cycles.max(1);
            self.rom.handlers.insert(pc, f);
            let lr = stop.lr;
            // Without its Thumb bit the return address is not one.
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
                sys.advance_instruction_count(cycles);
                return None;
            }
        }
        sys.strict_record(pc, false, StrictKind::Unmapped);
        self.strict_seen = sys.strict_errors();
        Some(crate::mcu::Stop::Rom(stop))
    }
}
