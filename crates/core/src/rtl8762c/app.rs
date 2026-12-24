//! A whole application run: image, the boot code's part, ROM stand-ins and
//! the wires around the chip. This is what a board simulator uses; see
//! docs/chips/RTL8762C_INTEGRATION.md.
//!
//! New code of this repository.

use std::cell::RefCell;
use std::collections::BTreeMap;
use std::rc::Rc;

use super::image::{ImageError, Stack, StartState};
use super::os::{self, Os, Pad};
use super::rom::RomTable;
use crate::chip::RTL8762CMF;
use crate::cpu::Memory;
use crate::mcu::{Mcu, Stop};

/// What the boot code and the ROM would have decided, and what is private to
/// an application. A text file, one setting per line, `#` starts a comment;
/// numbers in decimal or with `0x`:
///
/// | Line | Meaning |
/// |---|---|
/// | `stack A` | main stack pointer at the start (required) |
/// | `heap A B` | RAM the kernel takes stacks from (required) |
/// | `hook A` | after the entry function, call the function whose address is stored at A; repeat in order |
/// | `ram8/ram16/ram32 A V` | content the boot code leaves in RAM |
/// | `default_vector V` | what the RAM vector table holds for unused lines |
/// | `irq_record I P E` | byte offsets of line, priority and enable in the interrupt record |
/// | `tick_ms N` | kernel tick, default 1 |
/// | `seed N` | start of the random stand-ins, default 1 |
/// | `nv N` | size of the stored-data area in bytes, default 1024 |
/// | `bind NAME F` | serve the ROM function NAME with the stand-in F |
/// | `call MS A V...` | MS ms after the scheduler starts, call the application's function at A with up to four values, as the ROM would |
/// | `post MS N B...` | MS ms after the scheduler starts, put an item of these bytes into the application's queue N, counted from 0 in order of creation, as the ROM would |
/// | `stub NAME V` | answer the ROM function NAME with V and do nothing |
/// | `returns NAME V` | what a stand-in returns on success |
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Profile {
    pub stack: u32,
    pub heap: (u32, u32),
    pub hooks: Vec<u32>,
    /// Address, width in bytes, value.
    pub ram: Vec<(u32, u8, u32)>,
    pub default_vector: Option<u32>,
    pub irq_record: Option<[u32; 3]>,
    pub tick_ms: u32,
    pub seed: u32,
    pub nv: usize,
    pub stubs: BTreeMap<String, u32>,
    pub returns: BTreeMap<String, u32>,
    pub binds: Vec<(String, String)>,
    /// Time in ms, function, arguments; in order of time.
    pub calls: Vec<(u32, u32, [u32; 4])>,
    /// Time in ms, queue, item; in order of time.
    pub posts: Vec<(u32, usize, Vec<u8>)>,
}

impl Default for Profile {
    fn default() -> Self {
        Profile {
            stack: 0,
            heap: (0, 0),
            hooks: Vec::new(),
            ram: Vec::new(),
            default_vector: None,
            irq_record: None,
            tick_ms: 1,
            seed: 1,
            nv: 1024,
            stubs: BTreeMap::new(),
            returns: BTreeMap::new(),
            binds: Vec::new(),
            calls: Vec::new(),
            posts: Vec::new(),
        }
    }
}

impl Profile {
    /// Errors name the line, not its content.
    pub fn parse(text: &str) -> Result<Profile, String> {
        let mut p = Profile::default();
        for (i, line) in text.lines().enumerate() {
            let w: Vec<&str> = line.split('#').next().unwrap_or("").split_whitespace().collect();
            let Some((key, args)) = w.split_first() else { continue };
            p.set(key, args).ok_or(format!("profile line {}: not understood", i + 1))?;
        }
        let ram = |a: u32| a & 7 == 0 && a > RTL8762CMF.ram_base && a <= RTL8762CMF.ram_base + RTL8762CMF.ram_size;
        if !ram(p.stack) || !ram(p.heap.0) || !ram(p.heap.1) || p.heap.0 >= p.heap.1 {
            return Err("profile: stack and heap must be given, in data RAM, on 8 byte boundaries".into());
        }
        Ok(p)
    }

    fn set(&mut self, key: &str, args: &[&str]) -> Option<()> {
        let num = |s: &&str| match s.strip_prefix("0x") {
            Some(h) => u32::from_str_radix(h, 16).ok(),
            None => s.parse().ok(),
        };
        if let ("stub" | "returns", [name, v]) = (key, args) {
            let (name, v) = (name.to_string(), num(v)?);
            if key == "stub" {
                self.stubs.insert(name, v);
            } else if os::has_fixed_result(&name) {
                self.returns.insert(name, v);
            } else {
                return None;
            }
            return Some(());
        }
        if let ("bind", [name, f]) = (key, args) {
            os::names().find(|n| n == f)?;
            self.binds.push((name.to_string(), f.to_string()));
            return Some(());
        }
        let v: Vec<u32> = args.iter().map(num).collect::<Option<_>>()?;
        match (key, v[..].as_ref()) {
            ("stack", &[a]) => self.stack = a,
            ("heap", &[a, b]) => self.heap = (a, b),
            ("hook", &[a]) => self.hooks.push(a),
            ("ram8", &[a, v]) if v < 1 << 8 => self.ram.push((a, 1, v)),
            ("ram16", &[a, v]) if v < 1 << 16 => self.ram.push((a, 2, v)),
            ("ram32", &[a, v]) => self.ram.push((a, 4, v)),
            ("default_vector", &[v]) => self.default_vector = Some(v),
            ("irq_record", &[i, p, e]) => self.irq_record = Some([i, p, e]),
            ("call", &[ms, f, ref rest @ ..]) if rest.len() <= 4 => {
                let mut args = [0; 4];
                args[..rest.len()].copy_from_slice(rest);
                self.calls.push((ms, f, args));
                self.calls.sort_by_key(|c| c.0);
            }
            ("post", &[ms, n, ref item @ ..]) if (1..=64).contains(&item.len()) => {
                let item = item.iter().map(|b| u8::try_from(*b).ok()).collect::<Option<_>>()?;
                self.posts.push((ms, n as usize, item));
                self.posts.sort_by_key(|p| p.0);
            }
            ("tick_ms", &[n]) if (1..=100).contains(&n) => self.tick_ms = n,
            ("seed", &[n]) => self.seed = n,
            ("nv", &[n]) if n <= 0x8_0000 => self.nv = n as usize,
            _ => return None,
        }
        Some(())
    }
}

/// A chip running one application.
pub struct App {
    pub mcu: Mcu,
    pub os: Rc<RefCell<Os>>,
    image: Vec<u8>,
    at: u32,
    table: RomTable,
    profile: Profile,
    /// Host time at which this boot began, and time spent in reset.
    epoch: u64,
    held: bool,
    sent: usize,
    pins_seen: usize,
}

impl App {
    /// `image` starts with the chip's own 1 KiB header and belongs at flash
    /// address `at`. `nv` is the stored-data area as [`App::nv`] gave it;
    /// None: never written (0xFF).
    pub fn new(image: &[u8], at: u32, table: &RomTable, profile: &Profile, nv: Option<Vec<u8>>) -> Result<App, ImageError> {
        let mut nv = nv.unwrap_or_default();
        nv.resize(profile.nv, 0xFF);
        let (mcu, os) = Self::boot(image, at, table, profile, nv)?;
        Ok(App { mcu, os, image: image.to_vec(), at, table: table.clone(), profile: profile.clone(), epoch: 0, held: false, sent: 0, pins_seen: 0 })
    }

    fn boot(image: &[u8], at: u32, table: &RomTable, p: &Profile, nv: Vec<u8>) -> Result<(Mcu, Rc<RefCell<Os>>), ImageError> {
        let mut m = Mcu::new(&RTL8762CMF);
        m.rom.set_names(table);
        let st = StartState { stack: Stack::Main(p.stack), ..StartState::default() };
        m.start_rtl_image(image, at, &st)?;
        m.sys.p.f4.rtl.seed_word.set(p.seed.wrapping_mul(0x9E37_79B9));
        let os = os::install(&mut m, p, nv);
        for &(a, n, v) in &p.ram {
            match n {
                1 => m.mem.write8(a, v as u8),
                2 => m.mem.write16(a, v as u16),
                _ => m.mem.write32(a, v),
            }
        }
        Ok((m, os))
    }

    /// Host time in nanoseconds; goes on across resets.
    pub fn ns(&self) -> u64 {
        self.epoch + self.mcu.ns()
    }

    /// Run until host time `ns`. In reset, only time passes. Anything but
    /// [`Stop::Reached`] means the chip cannot go on, except after
    /// [`App::reset`].
    pub fn run_until(&mut self, ns: u64) -> Stop {
        if self.held {
            self.epoch = self.epoch.max(ns.saturating_sub(self.mcu.ns()));
            return Stop::Reached;
        }
        let until = self.mcu.cycle_at_ns(ns.saturating_sub(self.epoch));
        self.mcu.run_until(until, &mut |_, _| Ok(None))
    }

    /// The reset line. While `active` nothing runs; letting go boots again
    /// with flash and stored data as they are and RAM cleared. Bytes on the
    /// wire towards the chip are lost.
    pub fn set_reset(&mut self, active: bool) {
        if active && !self.held {
            self.held = true;
        } else if !active && self.held {
            self.held = false;
            let now = self.ns();
            let nv = self.nv();
            let base = self.mcu.chip.flash_base;
            let flash: Vec<u8> = (0..self.mcu.chip.flash_size).map(|o| self.mcu.mem.read8(base + o)).collect();
            let drive = self.mcu.sys.p.f4.rtl.driven();
            let (mut m, os) = Self::boot(&self.image, self.at, &self.table, &self.profile, nv).expect("it started before");
            m.mem.load(&flash, base);
            for (n, level) in drive {
                let sys = m.sys.clone();
                sys.p.f4.rtl.drive(&sys, n, Some(level));
            }
            (self.mcu, self.os) = (m, os);
            (self.epoch, self.sent, self.pins_seen) = (now, 0, 0);
        }
    }

    /// Send bytes to UART0. Each starts at `ns` or as soon as the line is
    /// free; they arrive at the rate the chip has set up.
    pub fn uart_send(&mut self, ns: u64, bytes: &[u8]) {
        let at = self.mcu.cycle_at_ns(ns.saturating_sub(self.epoch));
        self.mcu.sys.p.f4.rtl.uart.borrow_mut().to_chip.extend(bytes.iter().map(|b| (at, *b)));
    }

    /// Bytes UART0 sent since the last call, with the host time at which
    /// the stop bit ends. That may lie a little ahead of [`App::ns`].
    pub fn uart_take(&mut self) -> Vec<(u64, u8)> {
        let line = self.mcu.sys.p.f4.rtl.uart.borrow();
        let clocks = self.mcu.sys.p.f4.clocks.borrow();
        let v = line.from_chip[self.sent..].iter().map(|b| (self.epoch + clocks.ns(b.end), b.byte)).collect();
        self.sent = line.from_chip.len();
        v
    }

    /// The rate UART0 is set to (0: off). Compare it with the other end's.
    pub fn uart_baud(&self) -> u32 {
        self.mcu.sys.p.f4.rtl.uart.borrow().baud
    }

    /// Drive GPIO `n` from outside, a wake-up line included; None lets go.
    pub fn drive(&mut self, n: u32, level: Option<bool>) {
        let sys = self.mcu.sys.clone();
        sys.p.f4.rtl.drive(&sys, n, level);
    }
    pub fn level(&self, n: u32) -> bool {
        self.mcu.sys.p.f4.rtl.level(n)
    }
    /// Output changes since the last call: host time, GPIO, level.
    pub fn pins_take(&mut self) -> Vec<(u64, u32, bool)> {
        let clocks = self.mcu.sys.p.f4.clocks.borrow();
        let e = self.mcu.sys.p.f4.pin_events.borrow();
        let v = e[self.pins_seen..].iter().map(|e| (self.epoch + clocks.ns(e.cycle), u32::from(e.pin), e.level)).collect();
        self.pins_seen = e.len();
        v
    }
    /// Pads the application set up through ROM, by its own numbering.
    pub fn pads(&self) -> BTreeMap<u32, Pad> {
        self.os.borrow().pads.clone()
    }

    /// The stored-data area, to be kept across runs.
    pub fn nv(&self) -> Vec<u8> {
        self.os.borrow().nv.clone()
    }

    /// Call the application's function `f` in the ROM's own task, as the
    /// Bluetooth stack or a driver would. It runs once the scheduler does.
    pub fn call(&mut self, f: u32, args: [u32; 4]) {
        let sys = self.mcu.sys.clone();
        self.os.borrow_mut().call(&sys, f, args);
    }

    /// Put `item` into the application's queue `n` (order of creation), as
    /// the Bluetooth stack would.
    pub fn post(&mut self, n: usize, item: &[u8]) -> bool {
        let os = self.os.clone();
        let done = os.borrow_mut().post(&mut self.mcu, n, item);
        done
    }
}
