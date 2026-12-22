//! Runs an application image and says how far it got, for someone who may
//! not pass on the image itself: the report holds stop reasons, addresses,
//! kinds of access, names from the user's own ROM table, counts and times.
//! It never holds instruction words, register or memory contents, text from
//! the image, its identifiers, or a file path.
//!
//! New code of this repository.

use std::collections::BTreeMap;
use std::fmt::Write;

use super::app::{App, Profile};
use super::image::{ImageError, StartState};
use super::os::{Os, Owner, Wait};
use super::rom::RomTable;
use crate::chip::RTL8762CMF;
use crate::mcu::{Mcu, Stop};
use crate::system::StrictKind;

/// How to run.
pub struct Options {
    /// Flash address of the image's header.
    pub at: u32,
    pub start: StartState,
    /// Virtual time to run for.
    pub ms: u64,
    /// Go on after an access nothing models, to list more of them. Such a
    /// read gives 0 and such a write is lost, so what follows may differ
    /// from the chip. A missing ROM function always ends the run.
    pub go_on: bool,
    pub cache_ram: bool,
}

/// Lines of the access list; the rest is only counted.
const LISTED: usize = 200;

/// Run `image` and describe the outcome. With a profile the ROM stand-ins
/// serve what they can; without one the run stops at the first ROM call.
pub fn run(image: &[u8], table: &RomTable, profile: Option<&Profile>, o: &Options) -> String {
    let mut s = String::from("cortexsim RTL8762C run report 1\n");
    if table.outside > 0 {
        _ = writeln!(s, "ROM table: {} lines with an address outside the ROM left out", table.outside);
    }
    let go = |m: &mut Mcu| {
        if o.cache_ram {
            m.map_region("CACHE_RAM");
        }
        m.stop_on_strict = !o.go_on;
        let until = m.cycle_at_ns(o.ms.saturating_mul(1_000_000));
        m.run_until(until, &mut |_, _| Ok(None))
    };
    if let Some(p) = profile {
        match App::new(image, o.at, table, p, None) {
            Ok(mut a) => {
                let stop = go(&mut a.mcu);
                describe(&a.mcu, &stop, &mut s);
                kernel(&a.mcu, &a.os.borrow(), &mut s);
            }
            Err(e) => _ = writeln!(s, "image: refused, {}", refusal(&e)),
        }
    } else {
        let mut m = Mcu::new(&RTL8762CMF);
        m.rom.set_names(table);
        match m.start_rtl_image(image, o.at, &o.start) {
            Ok(_) => {
                let stop = go(&mut m);
                describe(&m, &stop, &mut s);
            }
            Err(e) => _ = writeln!(s, "image: refused, {}", refusal(&e)),
        }
    }
    s
}

/// What the stand-ins saw.
fn kernel(m: &Mcu, os: &Os, s: &mut String) {
    _ = writeln!(s, "constant answers from the profile: {}", os.stubbed.len());
    for (name, (_, n)) in &os.stubbed {
        _ = writeln!(s, "  {name} x{n}");
    }
    _ = writeln!(s, "scheduler: {}", if os.current.is_some() { "running" } else { "not started" });
    let place = |h: &u32| os.queues.keys().position(|k| k == h).unwrap_or(0);
    let sem = |h: &u32| os.semaphores.keys().position(|k| k == h).unwrap_or(0);
    for (n, t) in os.tasks.iter().enumerate() {
        let state = match &t.wait {
            None if os.current == Some(n) => "running".to_string(),
            None => "ready".into(),
            Some(Wait::Work) => "waits for something to call".into(),
            Some(Wait::Delay) => "delayed".into(),
            Some(Wait::Semaphore(h)) => format!("waits for semaphore {}", sem(h)),
            Some(Wait::Receive { queue, .. }) => format!("waits for an item in queue {}", place(queue)),
            Some(Wait::Send { queue, .. }) => format!("waits for room in queue {}", place(queue)),
        };
        _ = match t.owner {
            Owner::Application => writeln!(s, "  task {n}, priority {}: {state}", t.priority),
            Owner::Idle => writeln!(s, "  task {n}, idle: {state}"),
            Owner::Service => writeln!(s, "  task {n}, calls for timers and profile: {state}"),
        };
    }
    _ = writeln!(s, "queues: {}  semaphores: {}  pads set up: {}", os.queues.len(), os.semaphores.len(), os.pads.len());
    let fired: u64 = os.timers.values().map(|t| t.fired).sum();
    _ = writeln!(s, "timers: {}, ran out {fired} times  services: {}  calls into the application: {}", os.timers.len(), os.services, os.calls_made);
    _ = writeln!(s, "stored data: {} reads, {} writes  flash writes: {}", os.nv_reads, os.nv_writes, os.flash_writes);
    let rtl = &m.sys.p.f4.rtl;
    let line = rtl.uart.borrow();
    _ = writeln!(s, "UART0: {} Bd, {} bytes sent, {} overruns", line.baud, line.from_chip.len(), line.overruns);
}

/// The reason without values read from the image, addresses excepted.
fn refusal(e: &ImageError) -> String {
    match e {
        ImageError::Truncated => "shorter than its header says".into(),
        ImageError::IcType(_) => "made for another chip type".into(),
        ImageError::Encrypted => "encrypted".into(),
        ImageError::NotInPlace => "not executed in place at this address".into(),
        ImageError::Address(a) => format!("flash address {a:#010x} does not fit"),
        ImageError::NoStack => "started as a function, it needs a profile".into(),
        ImageError::Vectors { sp, pc } => format!("stack {sp:#010x} or entry {pc:#010x} out of range"),
    }
}

fn describe(m: &Mcu, stop: &Stop, s: &mut String) {
    let r = &m.cpu.regs.r;
    let access = |write: bool| if write { "write" } else { "read" };
    _ = match stop {
        Stop::Reached => writeln!(s, "stop: time is up"),
        Stop::Host => writeln!(s, "stop: host"),
        Stop::Fault { pc, .. } => writeln!(s, "stop: instruction not executable, or lockup, at {pc:#010x}"),
        Stop::Strict(e) => writeln!(s, "stop: {} {} at {:#010x}", kind(e.kind), access(e.write), e.addr),
        Stop::ResetRequest(why) => writeln!(s, "stop: reset requested by {why}"),
        Stop::Watch(a, _) => writeln!(s, "stop: watchpoint at {a:#010x}"),
        Stop::Rom(e) => {
            let what = if e.execute { "call of missing ROM function" } else { "read of missing ROM data" };
            _ = writeln!(s, "stop: {what} {:#010x}, name {}", e.addr, e.name.as_deref().unwrap_or("not in table"));
            match &e.why {
                Some(w) => writeln!(s, "reason: {w}"),
                None => Ok(()),
            }
        }
    };
    _ = writeln!(s, "pc: {:#010x}  lr: {:#010x}", r[15] & !1, r[14]);
    _ = writeln!(s, "time: {}.{:03} us  cycles executed: {}  slept: {}", m.ns() / 1000, m.ns() % 1000, m.stats.executed, m.stats.slept);

    let recent = m.rom.recent();
    _ = writeln!(s, "last ROM calls, oldest first: {}", recent.len());
    for (addr, name, lr) in recent {
        _ = writeln!(s, "  {addr:#010x} {} returned to {lr:#010x}", name.unwrap_or("not in table"));
    }
    let served = m.rom.served();
    _ = writeln!(s, "ROM functions served: {}", served.len());
    for (addr, name, n) in served {
        _ = writeln!(s, "  {addr:#010x} {} x{n}", name.unwrap_or("not in table"));
    }

    let errors = m.sys.strict.errors.borrow();
    let mut by: BTreeMap<(u32, bool), (StrictKind, u64, u64)> = BTreeMap::new();
    for e in errors.iter().filter(|e| !m.sys.p.f4.rtl.in_rom(e.addr)) {
        by.entry((e.addr, e.write)).or_insert((e.kind, 0, e.at)).1 += 1;
    }
    _ = writeln!(s, "addresses without a model: {}", by.len());
    for ((addr, write), (k, n, at)) in by.iter().take(LISTED) {
        _ = writeln!(s, "  {addr:#010x} {} {} x{n}, first at cycle {at}", access(*write), kind(*k));
    }
    if by.len() > LISTED {
        _ = writeln!(s, "  and {} more", by.len() - LISTED);
    }
    // The recorder keeps this many.
    if errors.len() >= 4096 {
        _ = writeln!(s, "  the list is full: counts are lower bounds");
    }
}

fn kind(k: StrictKind) -> &'static str {
    match k {
        StrictKind::Unmapped => "unmapped",
        StrictKind::Unmodelled => "unmodelled",
    }
}
