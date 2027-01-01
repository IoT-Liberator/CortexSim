//! The requests of the protocol, on one board (docs/COSIM.md).

use super::json::{obj, Json};
use super::{BoardEntry, CosimBoard, Setup};
use crate::elf::{Elf, Segment};
use crate::reset::AfterReset;
use cortexsim_core::chip::ChipDesc;
use cortexsim_core::cpu::Memory;
use cortexsim_core::mcu::{Mcu, Stop};
use std::panic::{catch_unwind, AssertUnwindSafe};

/// Counts up when a request or a reply changes in a way an old client
/// would misread.
pub const PROTOCOL: i64 = 1;
/// The longest memory read or write of one request.
const MAX_BYTES: usize = 1 << 20;

/// Why a request was refused or a run stopped: the reply's `error`.
#[derive(Clone, Debug)]
struct Fail {
    kind: &'static str,
    text: String,
    more: Vec<(&'static str, Json)>,
}

fn fail<T>(kind: &'static str, text: impl Into<String>) -> Result<T, Fail> {
    Err(Fail { kind, text: text.into(), more: Vec::new() })
}
/// The request itself is wrong.
fn bad<T>(text: impl Into<String>) -> Result<T, Fail> {
    fail("request", text)
}

type Reply = Vec<(&'static str, Json)>;

/// The fields of a request; what nobody asked for is an error, so a
/// misspelt field does not pass unseen.
struct Args(Vec<(String, Json)>);

impl Args {
    fn take(&mut self, name: &str) -> Option<Json> {
        let i = self.0.iter().position(|(k, _)| k == name)?;
        Some(self.0.remove(i).1)
    }
    fn end(&self) -> Result<(), Fail> {
        match self.0.first() {
            Some((k, _)) => bad(format!("unknown field {k:?}")),
            None => Ok(()),
        }
    }
    fn need(&mut self, name: &str) -> Result<Json, Fail> {
        self.take(name).map_or_else(|| bad(format!("field {name:?} is missing")), Ok)
    }
    fn text(&mut self, name: &str) -> Result<String, Fail> {
        match self.need(name)? {
            Json::Str(s) => Ok(s),
            _ => bad(format!("{name:?} is not a string")),
        }
    }
    fn opt_uint(&mut self, name: &str) -> Result<Option<u64>, Fail> {
        match self.take(name) {
            None => Ok(None),
            Some(Json::Int(n)) if n >= 0 => Ok(Some(n as u64)),
            Some(_) => bad(format!("{name:?} is not a whole number from 0")),
        }
    }
    fn uint(&mut self, name: &str) -> Result<u64, Fail> {
        self.opt_uint(name)?.map_or_else(|| bad(format!("field {name:?} is missing")), Ok)
    }
    /// An address: a number, or a string like "0x08008000".
    fn opt_addr(&mut self, name: &str) -> Result<Option<u32>, Fail> {
        let v = match self.take(name) {
            None => return Ok(None),
            Some(Json::Int(n)) => u32::try_from(n).ok(),
            Some(Json::Str(s)) => s.strip_prefix("0x").and_then(|h| u32::from_str_radix(h, 16).ok()),
            Some(_) => None,
        };
        v.map_or_else(|| bad(format!("{name:?} is not a 32-bit address")), |v| Ok(Some(v)))
    }
    fn addr(&mut self, name: &str) -> Result<u32, Fail> {
        self.opt_addr(name)?.map_or_else(|| bad(format!("field {name:?} is missing")), Ok)
    }
    fn bytes(&mut self, name: &str) -> Result<Vec<u8>, Fail> {
        unhex(&self.text(name)?).map_or_else(|| bad(format!("{name:?} is not pairs of hexadecimal digits")), Ok)
    }
}

fn unhex(s: &str) -> Option<Vec<u8>> {
    let d: Option<Vec<u32>> = s.chars().map(|c| c.to_digit(16)).collect();
    let d = d.filter(|d| d.len() % 2 == 0)?;
    Some(d.chunks(2).map(|p| (p[0] << 4 | p[1]) as u8).collect())
}
fn hex(data: impl IntoIterator<Item = u8>) -> Json {
    const DIGITS: &[u8; 16] = b"0123456789abcdef";
    Json::Str(data.into_iter().flat_map(|b| [DIGITS[b as usize >> 4] as char, DIGITS[b as usize & 15] as char]).collect())
}
fn hex_addr(a: u32) -> Json {
    Json::Str(format!("{a:#010x}"))
}

/// Whether `len` bytes at `addr` lie in `size` bytes at `base`.
fn within(addr: u32, len: usize, base: u32, size: usize) -> bool {
    addr >= base && (addr - base) as usize + len <= size
}
fn loadable(c: &ChipDesc, addr: u32, len: usize) -> bool {
    within(addr, len, c.flash_base, c.flash_size as usize) || within(addr, len, c.ram_base, c.ram_size as usize)
}

/// Bytes for the MCU that start on the line at a later time.
struct Send {
    at_ns: u64,
    uart: usize,
    data: Vec<u8>,
}

struct Trap {
    slot: u32,
    addr: u32,
    len: u32,
}

struct Unit {
    board: Box<dyn CosimBoard>,
    /// The co-simulation's clock: the sum of what was asked for. The core
    /// may stand a few cycles further.
    now_ns: u64,
    sends: Vec<Send>,
    traps: Vec<Trap>,
    /// Traps that went off since the last reply: (virtual ns, address).
    trap_hits: Vec<(u64, u32)>,
    /// The core is held at a trap (and `Mcu::resets` then).
    held: Option<u32>,
    /// A stop the core cannot go on from; every later run reports it.
    dead: Option<Fail>,
    stop_on_strict: bool,
    // What earlier replies have told already.
    told_sent: [usize; 16],
    told_resets: usize,
    told_strict: usize,
}

pub struct Session<'a> {
    /// The boards `open` chooses from.
    boards: &'a [BoardEntry],
    unit: Option<Unit>,
    /// The emulator failed inside; the process ends.
    pub broken: bool,
}

impl<'a> Session<'a> {
    pub fn new(boards: &'a [BoardEntry]) -> Self {
        Session { boards, unit: None, broken: false }
    }

    /// One request line; the reply, and whether to go on.
    pub fn line(&mut self, text: &str) -> (Json, bool) {
        let mut id = None;
        let mut go_on = true;
        let done = match Json::parse(text) {
            Err(e) => bad(format!("not JSON: {e}")).map_err(|e| (e, Vec::new())),
            Ok(Json::Obj(fields)) => {
                let mut a = Args(fields);
                id = a.take("id");
                let r = catch_unwind(AssertUnwindSafe(|| self.request(a, &mut go_on)));
                r.unwrap_or_else(|p| {
                    let why = p.downcast_ref::<String>().cloned().or(p.downcast_ref::<&str>().map(|s| s.to_string()));
                    self.broken = true;
                    go_on = false;
                    fail("internal", why.unwrap_or_default()).map_err(|e| (e, Vec::new()))
                })
            }
            Ok(_) => bad("a request is an object").map_err(|e| (e, Vec::new())),
        };
        let mut out: Reply = Vec::new();
        if let Some(id) = id {
            out.push(("id", id));
        }
        match done {
            Ok(r) => {
                out.push(("ok", Json::Bool(true)));
                out.extend(r);
            }
            Err((e, r)) => {
                out.push(("ok", Json::Bool(false)));
                let mut f = vec![("kind", e.kind.into()), ("message", e.text.into())];
                f.extend(e.more);
                out.push(("error", obj(f)));
                out.extend(r);
            }
        }
        (obj(out), go_on)
    }

    /// The error comes with the fields the reply has all the same (the
    /// bytes sent before a fault).
    fn request(&mut self, mut a: Args, go_on: &mut bool) -> Result<Reply, (Fail, Reply)> {
        let plain = |e| (e, Vec::new());
        let op = a.text("op").map_err(plain)?;
        match op.as_str() {
            "hello" => {
                a.end().map_err(plain)?;
                let boards = self.boards.iter().map(|b| {
                    obj(vec![("name", b.name.into()), ("about", b.about.into()), ("app_vectors", hex_addr(b.app_vectors))])
                });
                return Ok(vec![
                    ("protocol", Json::Int(PROTOCOL)),
                    ("version", env!("CARGO_PKG_VERSION").into()),
                    ("boards", Json::Arr(boards.collect())),
                ]);
            }
            "open" => {
                let u = open(self.boards, &mut a).map_err(plain)?;
                let r = u.about();
                self.unit = Some(u);
                return Ok(r);
            }
            "quit" => {
                a.end().map_err(plain)?;
                *go_on = false;
                return Ok(vec![]);
            }
            _ => {}
        }
        let Some(u) = &mut self.unit else {
            return if OPS.contains(&op.as_str()) { fail("state", "no board is open").map_err(plain) } else { unknown(&op).map_err(plain) };
        };
        if op == "run" {
            let to = u.run_target(&mut a).map_err(plain)?;
            let r = u.run(to);
            let news = u.news();
            return r.map(|_| news.clone()).map_err(|e| (e, news));
        }
        u.request(&op, a).map_err(plain)
    }
}

const OPS: &[&str] = &[
    "run", "send", "read", "write", "reg_read", "reg_write", "trap", "release", "reset", "power_cut", "eeprom_read", "eeprom_write", "eeprom_blank",
    "eeprom_counts", "set", "get", "regs", "status",
];

fn unknown<T>(op: &str) -> Result<T, Fail> {
    bad(format!("unknown op {op:?}; there are hello, open, quit, {}", OPS.join(", ")))
}

fn read_file(path: &str) -> Result<Vec<u8>, Fail> {
    std::fs::read(path).or_else(|e| fail("load", format!("{path}: {e}")))
}

fn open(boards: &[BoardEntry], a: &mut Args) -> Result<Unit, Fail> {
    let name = a.text("board")?;
    let Some(entry) = boards.iter().find(|b| b.name == name) else {
        let known: Vec<&str> = boards.iter().map(|b| b.name).collect();
        return bad(format!("no board {name:?}; there are {}", known.join(", ")));
    };
    let Json::Arr(parts) = a.need("image")? else { return bad("\"image\" is not a list") };
    let mut image = Elf { entry: 0, segments: Vec::new(), symbols: Vec::new(), markers: Vec::new() };
    for p in parts {
        let Json::Obj(f) = p else { return bad("a part of \"image\" is not an object") };
        let mut p = Args(f);
        if p.0.iter().any(|(k, _)| k == "elf") {
            let path = p.text("elf")?;
            let e = Elf::parse(&read_file(&path)?).or_else(|e| fail("load", format!("{path}: {e}")))?;
            image.segments.extend(e.segments);
            image.symbols.extend(e.symbols);
            image.markers.extend(e.markers);
        } else {
            let paddr = p.addr("at")?;
            let data = if p.0.iter().any(|(k, _)| k == "bin") { read_file(&p.text("bin")?)? } else { p.bytes("hex")? };
            image.segments.push(Segment { paddr, data });
        }
        p.end()?;
    }
    image.symbols.sort();
    let start = a.opt_addr("start")?;
    let after = match a.take("after_reset") {
        None => None,
        Some(Json::Str(s)) if s == "boot" => Some(AfterReset::Boot),
        Some(Json::Str(s)) if s == "halt" => Some(AfterReset::Halt),
        Some(_) => return bad("\"after_reset\" is \"boot\" or \"halt\""),
    };
    let eeprom = match a.take("eeprom") {
        None => None,
        Some(Json::Str(s)) => Some(unhex(&s).map_or_else(|| bad("\"eeprom\" is not pairs of hexadecimal digits"), Ok)?),
        Some(_) => return bad("\"eeprom\" is not a string"),
    };
    let fifo = match a.take("rx_fifo") {
        None => Vec::new(),
        Some(Json::Arr(v)) => v,
        Some(_) => return bad("\"rx_fifo\" is not a list"),
    };
    let stop_on_strict = match a.take("stop_on_strict") {
        None => true,
        Some(Json::Bool(b)) => b,
        Some(_) => return bad("\"stop_on_strict\" is not true or false"),
    };
    a.end()?;

    // With something at the start of the flash the unit boots by itself;
    // an application alone is started as its loader would.
    let flash = 0x0800_0000;
    let whole = image.segments.iter().any(|s| s.paddr <= flash && s.paddr as usize + s.data.len() >= flash as usize + 8);
    let start = start.unwrap_or(if whole { flash } else { entry.app_vectors });
    let after_reset = after.unwrap_or(if start == flash { AfterReset::Boot } else { AfterReset::Halt });
    let segments: Vec<(u32, usize)> = image.segments.iter().map(|s| (s.paddr, s.data.len())).collect();
    let mut board = (entry.open)(Setup { image, start, after_reset }).or_else(|e| fail("load", e))?;
    let m = board.mcu_mut();
    m.stop_on_strict = stop_on_strict;
    for (at, len) in segments {
        if !loadable(m.chip, at, len) {
            return fail("load", format!("{len} bytes at {at:#010x} are outside the flash and the RAM of the {}", m.chip.name));
        }
    }
    if !loadable(m.chip, start, 8) || !loadable(m.chip, m.mem.read32(start + 4) & !1, 2) {
        return fail("load", format!("no vector table at {start:#010x}"));
    }
    if let Some(img) = eeprom {
        let Some(mut e) = board.persistent_memory() else { return bad("this board has no EEPROM") };
        if img.len() != e.size() {
            return bad(format!("the EEPROM holds {} bytes, \"eeprom\" has {}", e.size(), img.len()));
        }
        e.load(&img);
    }
    let mut u = Unit {
        board,
        now_ns: 0,
        sends: Vec::new(),
        traps: Vec::new(),
        trap_hits: Vec::new(),
        held: None,
        dead: None,
        stop_on_strict,
        told_sent: [0; 16],
        told_resets: 0,
        told_strict: 0,
    };
    let mut mask = 0u8;
    for n in fifo {
        let Json::Int(n) = n else { return bad("\"rx_fifo\" lists numbers of USARTs") };
        mask |= 1 << u.uart(n as u64)?.0;
    }
    u.board.mcu_mut().sys.p.st.uart_rx_fifo.set(mask);
    Ok(u)
}

impl Unit {
    fn mcu(&self) -> &Mcu {
        self.board.mcu()
    }

    /// The reply to `open`.
    fn about(&self) -> Reply {
        let c = self.mcu().chip;
        vec![
            ("chip", c.name.into()),
            ("flash", Json::Arr(vec![hex_addr(c.flash_base), Json::Int(c.flash_size as i64)])),
            ("ram", Json::Arr(vec![hex_addr(c.ram_base), Json::Int(c.ram_size as i64)])),
            ("uarts", Json::Arr(self.board.uarts().iter().map(|u| Json::Int(u.0 as i64)).collect())),
            ("link_uart", Json::Int(self.board.link_uart() as i64)),
            ("inputs", Json::Arr(self.board.inputs().iter().map(|&n| n.into()).collect())),
        ]
    }

    fn uart(&self, n: u64) -> Result<(usize, u32), Fail> {
        match self.board.uarts().iter().find(|u| u.0 as u64 == n) {
            Some(u) => Ok(*u),
            None => bad(format!("this board has no USART {n}")),
        }
    }

    fn run_target(&self, a: &mut Args) -> Result<u64, Fail> {
        let by = [("ns", 1u64), ("us", 1_000), ("ms", 1_000_000)];
        let mut to = a.opt_uint("until_ns")?;
        for (unit, ns) in by {
            if let Some(n) = a.opt_uint(unit)? {
                let t = n.checked_mul(ns).and_then(|d| self.now_ns.checked_add(d)).filter(|&t| t <= i64::MAX as u64);
                if to.replace(t.map_or_else(|| bad("the time is too long"), Ok)?).is_some() {
                    return bad("run takes one of ns, us, ms and until_ns");
                }
            }
        }
        a.end()?;
        match to {
            None => bad("run takes ns, us, ms or until_ns"),
            Some(t) if t < self.now_ns => bad(format!("until_ns {t} has passed; it is {}", self.now_ns)),
            Some(t) => Ok(t),
        }
    }

    /// Run to `to`, putting the scheduled bytes on their lines on the way.
    fn run(&mut self, to: u64) -> Result<(), Fail> {
        if let Some(d) = &self.dead {
            return Err(d.clone());
        }
        loop {
            let now = self.now_ns;
            while self.sends.first().is_some_and(|s| s.at_ns <= now) {
                let s = self.sends.remove(0);
                self.put(s.uart, &s.data)?;
            }
            if now >= to {
                return Ok(());
            }
            let next = self.sends.first().map_or(to, |s| s.at_ns.min(to));
            match self.board.run_until_ns(next) {
                Stop::Reached => self.now_ns = next,
                Stop::Watch(addr, _) => self.trapped(addr),
                stop => {
                    self.now_ns = self.mcu().ns().clamp(now, next);
                    let e = self.stopped(stop);
                    self.dead = Some(e.clone());
                    return Err(e);
                }
            }
        }
    }

    fn put(&mut self, uart: usize, data: &[u8]) -> Result<(), Fail> {
        let (n, base) = self.uart(uart as u64)?;
        let sys = self.mcu().sys.clone();
        sys.p.st.uart_rx.borrow_mut()[n].extend(data.iter().copied());
        // Wakes the receiver; it takes its bytes from the queue above.
        sys.p.rx_byte(&sys, base, 0);
        Ok(())
    }

    /// The core wrote to a trapped address: hold it there. Everything else
    /// (time, timers, sensors, a watchdog) goes on.
    fn trapped(&mut self, addr: u32) {
        // The access starts inside a trap, or up to three bytes before it.
        let from = |back: u32| self.traps.iter().position(|t| addr.wrapping_add(back).wrapping_sub(t.addr) < t.len);
        let i = (0..4).find_map(from).expect("a watchpoint of ours");
        let t = self.traps.remove(i);
        let m = self.board.mcu_mut();
        m.sys.swd.remove_watch(t.slot);
        m.resume_watch();
        m.halted = true;
        m.cpu.sleeping = true;
        self.held = Some(m.resets);
        self.trap_hits.push((self.board.mcu().ns(), t.addr));
    }

    fn stopped(&self, stop: Stop) -> Fail {
        let pc = self.mcu().cpu.regs.r[15] & !1;
        let (kind, text, addr) = match stop {
            Stop::Strict(e) => {
                let what = if e.write { "write to" } else { "read of" };
                ("strict", format!("{:?} {what} {:#010x} before {}", e.kind, e.addr, self.board.describe(pc)), Some(e.addr))
            }
            Stop::Fault { pc, op } => ("fault", format!("the core cannot go on at {} (instruction {op:#x})", self.board.describe(pc)), None),
            other => ("stop", format!("{other:?}"), None),
        };
        let mut more = vec![("pc", hex_addr(pc))];
        more.extend(addr.map(|a| ("addr", hex_addr(a))));
        Fail { kind, text, more }
    }

    /// What happened since the last reply to `run`.
    fn news(&mut self) -> Reply {
        let sys = self.mcu().sys.clone();
        let mut uart = Vec::new();
        for &(n, _) in self.board.uarts() {
            let all = &self.board.sent(n)[self.told_sent[n]..];
            // The core may stand a little past `now`; what it sent there
            // belongs to the next run.
            let new: Vec<(u64, u8)> =
                all.iter().map(|&(c, b)| (sys.p.soc.clocks.borrow().ns(c), b)).take_while(|&(t, _)| t <= self.now_ns).collect();
            if !new.is_empty() {
                self.told_sent[n] += new.len();
                let at = Json::Arr(new.iter().map(|&(t, _)| t.into()).collect());
                uart.push((n.to_string(), obj(vec![("hex", hex(new.iter().map(|&(_, b)| b))), ("ns", at)])));
            }
        }
        let resets: Vec<Json> =
            self.board.resets()[self.told_resets..].iter().map(|&(t, why)| obj(vec![("ns", t.into()), ("cause", why.into())])).collect();
        self.told_resets += resets.len();
        let traps = self.trap_hits.drain(..).map(|(t, a)| obj(vec![("ns", t.into()), ("addr", hex_addr(a))])).collect();
        let mut r = vec![
            ("now_ns", self.now_ns.into()),
            ("uart", Json::Obj(uart)),
            ("resets", Json::Arr(resets)),
            ("traps", Json::Arr(traps)),
            ("halted", Json::Bool(self.mcu().halted)),
        ];
        if !self.stop_on_strict {
            let e = sys.strict.errors.borrow();
            let new = e[self.told_strict.min(e.len())..].iter();
            r.push(("strict", Json::Arr(new.map(|e| obj(vec![("addr", hex_addr(e.addr)), ("write", Json::Bool(e.write))])).collect())));
            self.told_strict = e.len();
        }
        r
    }

    /// The memory (not the registers) behind `len` bytes at `addr`.
    fn check_memory(&self, addr: u32, len: usize) -> Result<(), Fail> {
        let m = self.mcu();
        if len > MAX_BYTES {
            return bad(format!("at most {MAX_BYTES} bytes at a time"));
        }
        let extra = m.mem.extra.iter().any(|e| within(addr, len, e.base, e.data.len()));
        if loadable(m.chip, addr, len) || extra {
            return Ok(());
        }
        bad(format!("no memory holds {len} bytes at {addr:#010x} (registers: reg_read, reg_write)"))
    }

    /// A register access of ours, whose strict error is ours to report and
    /// not the firmware's.
    fn register<T>(&self, addr: u32, size: u64, f: impl FnOnce(&cortexsim_core::system::System, u8) -> T) -> Result<T, Fail> {
        if !matches!(size, 1 | 2 | 4) || addr as u64 % size != 0 || addr < 0x4000_0000 {
            return bad(format!("no register access of {size} bytes at {addr:#010x}"));
        }
        let sys = self.mcu().sys.clone();
        let before = sys.strict_errors();
        let v = f(&sys, size as u8);
        if sys.strict_errors() > before {
            sys.strict.errors.borrow_mut().truncate(before);
            return fail("strict", format!("no model has a register at {addr:#010x}"));
        }
        Ok(v)
    }

    fn request(&mut self, op: &str, mut a: Args) -> Result<Reply, Fail> {
        let done = Ok(Vec::new());
        match op {
            "send" => {
                let uart = a.uint("uart")?;
                let (uart, _) = self.uart(uart)?;
                let data = a.bytes("hex")?;
                let at = a.opt_uint("at_ns")?;
                a.end()?;
                match at {
                    None => self.put(uart, &data)?,
                    Some(t) if t < self.now_ns => return bad(format!("at_ns {t} has passed; it is {}", self.now_ns)),
                    Some(at_ns) => {
                        let i = self.sends.partition_point(|s| s.at_ns <= at_ns);
                        self.sends.insert(i, Send { at_ns, uart, data });
                    }
                }
                done
            }
            "read" => {
                let (addr, len) = (a.addr("addr")?, a.uint("len")? as usize);
                a.end()?;
                self.check_memory(addr, len)?;
                let m = &self.mcu().mem;
                Ok(vec![("hex", hex((0..len as u32).map(|i| m.read8_raw(addr + i))))])
            }
            "write" => {
                let (addr, data) = (a.addr("addr")?, a.bytes("hex")?);
                a.end()?;
                self.check_memory(addr, data.len())?;
                self.board.mcu_mut().load(&data, addr);
                done
            }
            "reg_read" => {
                let (addr, size) = (a.addr("addr")?, a.opt_uint("size")?.unwrap_or(4));
                a.end()?;
                let v = self.register(addr, size, |sys, n| sys.p.read(sys, addr, n))?;
                Ok(vec![("value", (v as u64).into())])
            }
            "reg_write" => {
                let (addr, size, value) = (a.addr("addr")?, a.opt_uint("size")?.unwrap_or(4), a.uint("value")?);
                a.end()?;
                let Ok(v) = u32::try_from(value) else { return bad("\"value\" does not fit in 32 bits") };
                self.register(addr, size, |sys, n| sys.p.write(sys, addr, n, v))?;
                done
            }
            "trap" => {
                let (addr, len) = (a.addr("addr")?, a.opt_uint("len")?.unwrap_or(1));
                a.end()?;
                self.check_memory(addr, len as usize)?;
                if len == 0 {
                    return bad("a trap covers at least one byte");
                }
                let slot = self.mcu().sys.swd.add_watch(1, addr, len as u32);
                if slot < 0 {
                    return fail("state", "all four traps are armed");
                }
                self.traps.push(Trap { slot: slot as u32, addr, len: len as u32 });
                done
            }
            "release" => {
                a.end()?;
                let m = self.board.mcu_mut();
                // A reset since then has started the core already.
                if self.held.take() != Some(m.resets) {
                    return fail("state", "the core is not held at a trap");
                }
                m.halted = false;
                m.cpu.sleeping = false;
                done
            }
            "reset" => {
                a.end()?;
                self.board.pin_reset();
                self.started_over();
                done
            }
            "power_cut" => {
                a.end()?;
                self.board.power_cut();
                self.started_over();
                done
            }
            "eeprom_read" | "eeprom_write" | "eeprom_blank" | "eeprom_counts" => self.eeprom(op, a),
            "set" => {
                let name = a.text("name")?;
                let v = match a.need("value")? {
                    Json::Int(n) => n,
                    Json::Bool(b) => b as i64,
                    _ => return bad("\"value\" is not a whole number, true or false"),
                };
                a.end()?;
                self.board.set_input(&name, v).or_else(bad)?;
                done
            }
            "get" => {
                a.end()?;
                Ok(vec![("values", obj(self.board.observe().into_iter().map(|(k, v)| (k, Json::Int(v))).collect()))])
            }
            "regs" => {
                a.end()?;
                let c = &self.mcu().cpu;
                let at = self.board.describe(c.regs.r[15] & !1);
                Ok(vec![("r", Json::Arr(c.regs.r.iter().map(|&v| hex_addr(v)).collect())), ("at", at.into())])
            }
            "status" => {
                a.end()?;
                let m = self.mcu();
                let q = m.sys.p.st.uart_rx.borrow();
                let waiting = self.board.uarts().iter().filter(|u| !q[u.0].is_empty()).map(|u| (u.0.to_string(), Json::Int(q[u.0].len() as i64)));
                Ok(vec![
                    ("now_ns", self.now_ns.into()),
                    ("halted", Json::Bool(m.halted)),
                    ("held_at_trap", Json::Bool(self.held == Some(m.resets))),
                    ("stopped", self.dead.as_ref().map_or(Json::Null, |d| d.kind.into())),
                    ("resets", Json::Int(self.board.resets().len() as i64)),
                    ("traps_armed", Json::Int(self.traps.len() as i64)),
                    ("strict_errors", Json::Int(m.sys.strict_errors() as i64)),
                    ("not_yet_received", Json::Obj(waiting.collect())),
                    ("scheduled", Json::Int(self.sends.len() as i64)),
                ])
            }
            _ => unknown(op),
        }
    }

    fn started_over(&mut self) {
        self.held = None;
        self.dead = None;
    }

    fn eeprom(&mut self, op: &str, mut a: Args) -> Result<Reply, Fail> {
        let Some(mut e) = self.board.persistent_memory() else { return fail("state", "this board has no EEPROM") };
        let size = e.size();
        let fits = |at: u64, len: usize| {
            if at as usize + len > size { bad(format!("the EEPROM holds {size} bytes")) } else { Ok(at as usize) }
        };
        match op {
            "eeprom_read" => {
                let (at, len) = (a.uint("addr")?, a.opt_uint("len")?.unwrap_or(1).min(MAX_BYTES as u64) as usize);
                a.end()?;
                let at = fits(at.min(MAX_BYTES as u64), len)?;
                Ok(vec![("hex", hex(e.read(at, len)))])
            }
            "eeprom_write" => {
                let (at, data) = (a.uint("addr")?, a.bytes("hex")?);
                a.end()?;
                let at = fits(at.min(MAX_BYTES as u64), data.len())?;
                e.write(at, &data);
                Ok(vec![])
            }
            "eeprom_blank" => {
                a.end()?;
                e.blank();
                Ok(vec![])
            }
            _ => {
                a.end()?;
                let c = e.counts();
                Ok(vec![
                    ("reads", c.reads.into()),
                    ("read_bytes", c.read_bytes.into()),
                    ("data_writes", c.data_writes.into()),
                    ("write_cycles", c.write_cycles.into()),
                    ("busy_nacks", c.busy_nacks.into()),
                    ("aborted_writes", c.aborted_writes.into()),
                ])
            }
        }
    }
}
