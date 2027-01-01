//! Stand-ins for the part of the mask ROM an application's own code leans
//! on: a small preemptive kernel, memory copies, logs, interrupt and pad
//! set-up, flash and a stored-data area. Written from a description of how
//! callers use each function; no ROM content was seen. The names are ours;
//! which address carries which name comes from a private [`RomTable`].
//!
//! A function without a stand-in is never answered here: the run stops at
//! it. `Profile::stubs` lets the user of the emulator name a constant answer
//! for one; [`Os::stubbed`] lists those that were used.
//!
//! Assumed (INFERRED), to be changed in the [`Profile`] once known: times
//! are milliseconds; stack sizes are bytes; a larger number is a more
//! urgent priority; tasks of equal priority do not take turns; functions
//! that report success return 1, flash and stored-data functions 0.
//!
//! [`RomTable`]: super::rom::RomTable
//!
//! New code of this repository.

use std::cell::RefCell;
use std::collections::{BTreeMap, VecDeque};
use std::rc::Rc;

use super::app::Profile;
use super::rom::{own, RomCall, RomReturn};
use crate::cpu::{Memory, EXC_RETURN_PSP};
use crate::mcu::Mcu;
use crate::system::System;

const FOREVER: u32 = u32::MAX;
/// Marks a result not known yet; never seen by software unless the task
/// switch that must follow a blocking call fails to happen.
const NO_RESULT: u32 = 0xDEAD_0BAD;
const ICSR: u32 = 0xE000_ED04;
const PENDSVSET: u32 = 1 << 28;

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Wait {
    Delay,
    Semaphore(u32),
    Receive { queue: u32, buffer: u32 },
    Send { queue: u32, item: Vec<u8> },
    /// The service task: nothing to call.
    Work,
}

/// Whose task it is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Owner {
    Application,
    /// Sleeps when nobody else runs.
    Idle,
    /// Calls functions of the application for timers and the host.
    Service,
}

#[derive(Clone, Copy, Debug)]
pub struct Timer {
    pub period: u32,
    pub repeats: bool,
    callback: u32,
    due: Option<u64>,
    /// Times it ran out.
    pub fired: u64,
}

#[derive(Clone, Debug)]
pub struct Task {
    pub owner: Owner,
    pub priority: u32,
    /// Lowest address of the stack.
    pub stack: u32,
    /// None: ready or running.
    pub wait: Option<Wait>,
    /// Tick at which the wait ends on its own.
    until: Option<u64>,
    /// r0 for when it runs again.
    result: Option<u32>,
    /// Became ready, for first come first served.
    order: u64,
    psp: u32,
    lr: u32,
    r: [u32; 8],
    s: [u32; 16],
}

#[derive(Clone, Debug, Default)]
pub struct Queue {
    pub depth: usize,
    pub item: usize,
    pub items: VecDeque<Vec<u8>>,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Pad {
    /// The values of the last configuration, meaning UNKNOWN.
    pub setup: Option<[u32; 5]>,
    pub function: Option<u32>,
}

/// State of the stand-ins.
#[derive(Default)]
pub struct Os {
    p: Profile,
    pub tasks: Vec<Task>,
    /// The running task, once the scheduler runs.
    pub current: Option<usize>,
    /// By handle.
    pub queues: BTreeMap<u32, Queue>,
    pub semaphores: BTreeMap<u32, (u32, u32)>,
    pub timers: BTreeMap<u32, Timer>,
    /// Services the application registered.
    pub services: u32,
    /// Function calls the service task has made, and those it still owes.
    pub calls_made: u64,
    calls: VecDeque<(u32, [u32; 4])>,
    pub pads: BTreeMap<u32, Pad>,
    /// The stored-data area.
    pub nv: Vec<u8>,
    pub nv_reads: u64,
    pub nv_writes: u64,
    pub flash_writes: u64,
    /// Constant answers given: name, value, count.
    pub stubbed: BTreeMap<String, (u32, u64)>,
    heap: u32,
    ticks: u64,
    order: u64,
    random: u64,
    /// Hooks of the start sequence still to call.
    hooks: VecDeque<u32>,
}

type Fun = fn(&mut Os, &mut RomCall) -> Result<RomReturn, String>;

/// Name in the table, stand-in.
const FUNCTIONS: &[(&str, Fun)] = &[
    ("copy_bytes", copy),
    ("copy_bytes_alt", copy),
    ("zero_fill", clear),
    ("zero_fill_alt", clear),
    // Logs are not decoded: their texts are not in an image.
    ("trace_log", nothing),
    ("text_log", nothing),
    ("trace_register_string", nothing),
    ("register_low_power_hook", nothing),
    ("register_low_power_veto", nothing),
    ("boot_mode_query", |_, _| Ok(RomReturn::Value(0))),
    ("move_vector_table_to", move_vectors),
    ("read_16_bytes_entropy_or_id", entropy),
    ("random_or_counter", |o, _| Ok(RomReturn::Value(o.next_random()))),
    ("irq_configure", irq_configure),
    ("pad_configure", |o, c| {
        o.pads.entry(c.arg(0)).or_default().setup = Some([c.arg(1), c.arg(2), c.arg(3), c.arg(4), c.arg(5)]);
        Ok(RomReturn::Unchanged)
    }),
    ("pin_function_select", |o, c| {
        o.pads.entry(c.arg(0)).or_default().function = Some(c.arg(1));
        Ok(RomReturn::Unchanged)
    }),
    ("flash_read", flash_read),
    ("flash_write", flash_write),
    ("nv_load", nv_load),
    ("nv_store", nv_store),
    ("task_create", task_create),
    ("scheduler_start", scheduler_start),
    ("queue_create", queue_create),
    ("queue_send", queue_send),
    ("queue_receive", queue_receive),
    ("semaphore_create", semaphore_create),
    ("semaphore_take", semaphore_take),
    ("semaphore_give", semaphore_give),
    ("delay", delay),
    ("timer_create", timer_create),
    ("timer_start", timer_start),
    ("timer_stop", timer_stop),
    ("memory_allocate", |o, c| Ok(RomReturn::Value(o.allocate(length(c.arg(1))?)?))),
    ("service_add", service_add),
];

/// The names [`install`] has a stand-in for.
pub fn names() -> impl Iterator<Item = &'static str> {
    FUNCTIONS.iter().map(|f| f.0)
}

/// The stand-in's result says nothing about how it went, so a profile may
/// choose the value.
pub fn has_fixed_result(name: &str) -> bool {
    let varies = matches!(name, "queue_send" | "queue_receive" | "semaphore_take" | "semaphore_give" | "delay" | "random_or_counter" | "nv_load" | "memory_allocate");
    names().any(|n| n == name) && !varies
}

/// Register the stand-ins with `m`, whose ROM table is set, and prepare the
/// RAM vector table. `nv` is the stored-data area.
pub fn install(m: &mut Mcu, p: &Profile, nv: Vec<u8>) -> Rc<RefCell<Os>> {
    let os = Rc::new(RefCell::new(Os {
        p: p.clone(),
        nv,
        heap: p.heap.0,
        random: u64::from(p.seed) << 1 | 1,
        hooks: p.hooks.iter().copied().collect(),
        ..Os::default()
    }));
    let bind = |f: Fun, name: &'static str| {
        let o = os.clone();
        move |c: &mut RomCall| {
            let mut o = o.borrow_mut();
            let r = f(&mut o, c).unwrap_or_else(|why| {
                c.why = Some(why);
                RomReturn::Refuse
            });
            match (r, o.p.returns.get(name)) {
                (RomReturn::Value(_), Some(v)) => RomReturn::Value(*v),
                _ => r,
            }
        }
    };
    for (name, f) in FUNCTIONS {
        m.rom.on_name(name, bind(*f, name));
    }
    for (name, function) in &p.binds {
        if let Some((n, f)) = FUNCTIONS.iter().find(|f| f.0 == function) {
            m.rom.on_name(name, bind(*f, n));
        }
    }
    for (name, value) in &p.stubs {
        let (o, name2, value) = (os.clone(), name.clone(), *value);
        m.rom.on_name(name, move |_| {
            o.borrow_mut().stubbed.entry(name2.clone()).or_insert((value, 0)).1 += 1;
            RomReturn::Value(value)
        });
    }
    m.rom.on(own::BOOT, bind(next_hook, ""));
    m.rom.on(own::TASK_END, bind(|_, _| Err("a task function returned".into()), ""));
    m.rom.on(own::IDLE, |_| RomReturn::Sleep);
    m.rom.on(own::SERVICE, bind(serve, ""));
    m.rom.on(own::SWITCH, bind(switch, ""));
    m.rom.on(own::TICK, bind(tick, ""));
    m.rom.on(own::STRAY, bind(|_, c| Err(format!("exception {} has no handler", c.cpu.ipsr)), ""));

    let table = m.chip.ram_base;
    let stray = p.default_vector.unwrap_or(own::STRAY | 1);
    for n in 1..16 + u32::from(m.chip.irq_count) {
        let v = match n {
            14 => own::SWITCH | 1,
            15 => own::TICK | 1,
            1..=15 => own::STRAY | 1,
            _ => stray,
        };
        m.mem.write32(table + 4 * n, v);
    }
    m.mem.write32(table, p.stack);
    let sys = m.sys.clone();
    let w = |a: u32, v: u32| sys.p.write(&sys, a, 4, v);
    w(0xE000_ED08, table);
    // Task switch and tick on the lowest priority.
    w(0xE000_ED20, 0xE0E0_0000);
    // FPU on, its registers stacked at once: the switch finds them there.
    w(0xE000_ED88, 0xF << 20);
    w(0xE000_EF34, 1 << 31);
    os
}

/// The boot code's part after each function of the start sequence returned:
/// call the next one through its pointer.
fn next_hook(o: &mut Os, c: &mut RomCall) -> Result<RomReturn, String> {
    let at = o.hooks.pop_front().ok_or("the start sequence returned without starting the scheduler")?;
    let f = c.mem.read32(at);
    if f & 1 == 0 {
        return Err(format!("no function was stored at {at:#010x} for the start sequence"));
    }
    c.cpu.regs.r[14] = own::BOOT | 1;
    c.cpu.regs.r[15] = f;
    Ok(RomReturn::Jump)
}

impl Os {
    fn next_random(&mut self) -> u32 {
        // xorshift64; the seed is odd, so never 0.
        self.random ^= self.random << 13;
        self.random ^= self.random >> 7;
        self.random ^= self.random << 17;
        (self.random >> 32) as u32
    }

    fn allocate(&mut self, n: u32) -> Result<u32, String> {
        let at = self.heap;
        let end = at.checked_add(n).filter(|e| *e <= self.p.heap.1).ok_or("the profile's heap is used up")?;
        self.heap = end.next_multiple_of(8);
        Ok(at)
    }

    fn ready(&mut self, sys: &System, n: usize, result: u32) {
        self.order += 1;
        let t = &mut self.tasks[n];
        (t.wait, t.until, t.result, t.order) = (None, None, Some(result), self.order);
        sys.p.write(sys, ICSR, 4, PENDSVSET);
    }

    /// The waiting task to serve first: most urgent, then longest waiting.
    fn waiter(&self, f: impl Fn(&Wait) -> bool) -> Option<usize> {
        let t = self.tasks.iter().enumerate().filter(|(_, t)| t.wait.as_ref().is_some_and(&f));
        t.min_by_key(|(_, t)| (std::cmp::Reverse(t.priority), t.order)).map(|(n, _)| n)
    }

    /// Put the running task to sleep; its result comes with [`Os::ready`].
    fn block(&mut self, c: &RomCall, wait: Wait, timeout: u32) -> Result<RomReturn, String> {
        let n = self.current.ok_or("waits before the scheduler runs")?;
        if c.cpu.ipsr != 0 {
            return Err("waits inside an interrupt".into());
        }
        if c.cpu.regs.primask != 0 || c.cpu.regs.basepri != 0 {
            return Err("waits with interrupts masked".into());
        }
        self.order += 1;
        let ticks = u64::from(timeout.div_ceil(self.p.tick_ms));
        let t = &mut self.tasks[n];
        t.until = (timeout != FOREVER).then(|| self.ticks + ticks.max(1));
        (t.wait, t.order) = (Some(wait), self.order);
        c.sys.p.write(c.sys, ICSR, 4, PENDSVSET);
        Ok(RomReturn::Value(NO_RESULT))
    }

    /// Give `item` to queue `h`. False: it is full.
    fn put(&mut self, sys: &System, mem: &mut dyn Memory, h: u32, item: Vec<u8>) -> bool {
        if let Some(n) = self.waiter(|w| matches!(w, Wait::Receive { queue, .. } if *queue == h)) {
            let Some(Wait::Receive { buffer, .. }) = self.tasks[n].wait else { unreachable!() };
            store(mem, buffer, &item);
            self.ready(sys, n, 1);
            return true;
        }
        let q = self.queues.get_mut(&h).unwrap();
        let room = q.items.len() < q.depth;
        if room {
            q.items.push_back(item);
        }
        room
    }

    /// Have the service task call `f` with `args`.
    pub fn call(&mut self, sys: &System, f: u32, args: [u32; 4]) {
        self.calls.push_back((f | 1, args));
        if let Some(n) = self.waiter(|w| *w == Wait::Work) {
            self.ready(sys, n, 0);
        }
    }

    /// Put an item into queue `n`, counted from 0 in order of creation, as
    /// the Bluetooth stack in ROM would. False: no such queue, another item
    /// size, or no room.
    pub fn post(&mut self, m: &mut Mcu, n: usize, item: &[u8]) -> bool {
        let sys = m.sys.clone();
        self.post_item(&sys, &mut m.mem, n, item.to_vec())
    }
    fn post_item(&mut self, sys: &System, mem: &mut dyn Memory, n: usize, item: Vec<u8>) -> bool {
        let Some((h, q)) = self.queues.iter().nth(n) else { return false };
        let (h, fits) = (*h, q.item == item.len());
        fits && self.put(sys, mem, h, item)
    }
}

fn bytes(mem: &dyn Memory, at: u32, n: usize) -> Vec<u8> {
    (0..n as u32).map(|i| mem.read8(at.wrapping_add(i))).collect()
}
fn store(mem: &mut dyn Memory, at: u32, d: &[u8]) {
    d.iter().enumerate().for_each(|(i, b)| mem.write8(at.wrapping_add(i as u32), *b));
}
/// The largest length any call of this chip can mean.
fn length(n: u32) -> Result<u32, String> {
    if n > 0x8_0000 { Err("a length beyond every memory of the chip".into()) } else { Ok(n) }
}

fn nothing(_: &mut Os, _: &mut RomCall) -> Result<RomReturn, String> {
    Ok(RomReturn::Value(0))
}

fn copy(_: &mut Os, c: &mut RomCall) -> Result<RomReturn, String> {
    let (to, from, n) = (c.arg(0), c.arg(1), length(c.arg(2))?);
    let d = bytes(c.mem, from, n as usize);
    store(c.mem, to, &d);
    c.cycles = 10 + u64::from(n);
    Ok(RomReturn::Value(to))
}
fn clear(_: &mut Os, c: &mut RomCall) -> Result<RomReturn, String> {
    let (to, n) = (c.arg(0), length(c.arg(1))?);
    store(c.mem, to, &vec![0; n as usize]);
    c.cycles = 10 + u64::from(n);
    Ok(RomReturn::Value(to))
}

fn move_vectors(_: &mut Os, c: &mut RomCall) -> Result<RomReturn, String> {
    let (to, old) = (c.arg(0), c.sys.p.read(c.sys, 0xE000_ED08, 4));
    if to & 0xFF != 0 {
        return Err("vector table not aligned".into());
    }
    let d = bytes(c.mem, old, 4 * 48);
    store(c.mem, to, &d);
    c.sys.p.write(c.sys, 0xE000_ED08, 4, to);
    Ok(RomReturn::Unchanged)
}

fn entropy(o: &mut Os, c: &mut RomCall) -> Result<RomReturn, String> {
    let (to, n) = (c.arg(1), length(c.arg(2))?);
    let d: Vec<u8> = (0..n).map(|_| o.next_random() as u8).collect();
    store(c.mem, to, &d);
    Ok(RomReturn::Value(o.next_random()))
}

fn irq_configure(o: &mut Os, c: &mut RomCall) -> Result<RomReturn, String> {
    let at = o.p.irq_record.ok_or("where the fields of the interrupt record lie is not known (profile: irq_record)")?;
    let [irq, priority, on] = at.map(|k| u32::from(c.mem.read8(c.arg(0).wrapping_add(k))));
    if irq >= 32 || priority >= 8 || on > 1 {
        return Err("the interrupt record holds impossible values: irq_record is wrong".into());
    }
    c.sys.p.write(c.sys, 0xE000_E400 + irq, 1, priority << 5);
    c.sys.p.write(c.sys, if on == 1 { 0xE000_E100 } else { 0xE000_E180 }, 4, 1 << irq);
    Ok(RomReturn::Unchanged)
}

fn flash_range(c: &RomCall) -> Result<(u32, u32), String> {
    let (at, n) = (c.arg(0), length(c.arg(1))?);
    let d = &crate::chip::RTL8762CMF;
    let o = at.wrapping_sub(d.flash_base);
    if o >= d.flash_size || o + n > d.flash_size { Err(format!("flash address {at:#010x} out of range")) } else { Ok((at, n)) }
}
fn flash_read(_: &mut Os, c: &mut RomCall) -> Result<RomReturn, String> {
    let (at, n) = flash_range(c)?;
    let (d, to) = (bytes(c.mem, at, n as usize), c.arg(2));
    store(c.mem, to, &d);
    Ok(RomReturn::Value(0))
}
fn flash_write(o: &mut Os, c: &mut RomCall) -> Result<RomReturn, String> {
    let (at, n) = flash_range(c)?;
    let (new, old) = (bytes(c.mem, c.arg(2), n as usize), bytes(c.mem, at, n as usize));
    if new.iter().zip(&old).any(|(n, o)| n & !o != 0) {
        return Err(format!("programs flash at {at:#010x} that is not erased"));
    }
    c.mem.load(&new, at);
    o.flash_writes += 1;
    Ok(RomReturn::Value(0))
}

fn nv_range(o: &Os, c: &RomCall) -> Result<std::ops::Range<usize>, String> {
    let (at, n) = (c.arg(1) as usize, c.arg(2) as usize);
    let r = at..at.saturating_add(n);
    if r.end > o.nv.len() { Err("stored-data offset beyond the area the profile gives".into()) } else { Ok(r) }
}
fn nv_load(o: &mut Os, c: &mut RomCall) -> Result<RomReturn, String> {
    let r = nv_range(o, c)?;
    let to = c.arg(0);
    if o.nv[r.clone()].iter().all(|b| *b == 0xFF) {
        // Never stored: failure, and the caller's buffer stays as it is.
        return Ok(RomReturn::Value(1));
    }
    store(c.mem, to, &o.nv[r]);
    o.nv_reads += 1;
    Ok(RomReturn::Value(0))
}
fn nv_store(o: &mut Os, c: &mut RomCall) -> Result<RomReturn, String> {
    let r = nv_range(o, c)?;
    let d = bytes(c.mem, c.arg(0), r.len());
    o.nv[r].copy_from_slice(&d);
    o.nv_writes += 1;
    Ok(RomReturn::Value(0))
}

// ---- kernel ------------------------------------------------------------------

/// A new task as if it had been interrupted at its first instruction.
#[allow(clippy::too_many_arguments)]
fn new_task(o: &mut Os, mem: &mut dyn Memory, entry: u32, parameter: u32, size: u32, priority: u32, owner: Owner) -> Result<usize, String> {
    let size = length(size)?.next_multiple_of(8);
    if size < 0x80 {
        return Err("a stack too small for one interrupt".into());
    }
    let stack = o.allocate(size)?;
    let psp = stack + size - 0x20;
    for (i, v) in [parameter, 0, 0, 0, 0, own::TASK_END | 1, entry & !1, 1 << 24].into_iter().enumerate() {
        mem.write32(psp + 4 * i as u32, v);
    }
    o.order += 1;
    o.tasks.push(Task { owner, priority, stack, wait: None, until: None, result: None, order: o.order, psp, lr: EXC_RETURN_PSP, r: [0; 8], s: [0; 16] });
    Ok(o.tasks.len() - 1)
}

fn task_create(o: &mut Os, c: &mut RomCall) -> Result<RomReturn, String> {
    let (handle, entry, parameter, size, priority) = (c.arg(0), c.arg(2), c.arg(3), c.arg(4), c.arg(5));
    let h = o.allocate(16)?;
    new_task(o, c.mem, entry, parameter, size, priority, Owner::Application)?;
    if handle != 0 {
        c.mem.write32(handle, h);
    }
    if o.current.is_some() {
        c.sys.p.write(c.sys, ICSR, 4, PENDSVSET);
    }
    Ok(RomReturn::Value(1))
}

fn choose(o: &Os) -> Option<usize> {
    let t = o.tasks.iter().enumerate().filter(|(_, t)| t.wait.is_none());
    // The running task keeps the core among equals.
    t.min_by_key(|(n, t)| (std::cmp::Reverse(t.priority), o.current != Some(*n), t.order)).map(|(n, _)| n)
}

fn scheduler_start(o: &mut Os, c: &mut RomCall) -> Result<RomReturn, String> {
    if o.current.is_some() || c.cpu.ipsr != 0 {
        return Err("the scheduler is started twice or from an interrupt".into());
    }
    let idle = new_task(o, c.mem, own::IDLE, 0, 0x100, 0, Owner::Idle)?;
    // As kernels do it, above every task of the application.
    new_task(o, c.mem, own::SERVICE, 0, 0x1000, u32::MAX, Owner::Service)?;
    // Below every task of the application, whatever number it chose.
    o.tasks[idle].order = u64::MAX;
    let n = choose(o).unwrap();
    o.current = Some(n);
    let t = &o.tasks[n];
    let g = &mut c.cpu.regs;
    g.msp = o.p.stack;
    g.psp = t.psp + 0x20;
    g.control = 2;
    g.r[..13].fill(0);
    g.r[0] = c.mem.read32(t.psp);
    g.r[13] = g.psp;
    g.r[14] = own::TASK_END | 1;
    g.r[15] = c.mem.read32(t.psp + 24) | 1;
    // The kernel must let interrupts through from here on: the application
    // masks them early and lets the scheduler start like that.
    g.primask = 0;
    g.basepri = 0;
    c.sys.set_intr_masks(0, 0);
    let hz = u64::from(c.sys.p.soc.clocks.borrow().current().core_hz);
    c.sys.p.write(c.sys, 0xE000_E014, 4, (hz * u64::from(o.p.tick_ms) / 1000) as u32 - 1);
    c.sys.p.write(c.sys, 0xE000_E018, 4, 0);
    c.sys.p.write(c.sys, 0xE000_E010, 4, 7);
    Ok(RomReturn::Jump)
}

/// The lowest-priority exception: save the task it interrupted, go on with
/// the one that should run.
fn switch(o: &mut Os, c: &mut RomCall) -> Result<RomReturn, String> {
    let now = o.current.ok_or("a task switch before the scheduler runs")?;
    let g = &mut c.cpu.regs;
    let t = &mut o.tasks[now];
    (t.psp, t.lr) = (g.psp, g.r[14]);
    t.r.copy_from_slice(&g.r[4..12]);
    t.s.copy_from_slice(&g.s[16..32]);
    if t.psp < t.stack {
        return Err(format!("task {now} overran its stack"));
    }
    let n = choose(o).ok_or("no task to run")?;
    o.current = Some(n);
    let t = &mut o.tasks[n];
    if let Some(v) = t.result.take() {
        c.mem.write32(t.psp, v);
    }
    (g.psp, g.r[14]) = (t.psp, t.lr);
    g.r[4..12].copy_from_slice(&t.r);
    g.s[16..32].copy_from_slice(&t.s);
    c.cycles = 50;
    Ok(RomReturn::Unchanged)
}

fn tick(o: &mut Os, c: &mut RomCall) -> Result<RomReturn, String> {
    o.ticks += 1;
    for n in 0..o.tasks.len() {
        if o.tasks[n].until.is_some_and(|t| t <= o.ticks) {
            let done = u32::from(o.tasks[n].wait == Some(Wait::Delay));
            o.ready(c.sys, n, done);
        }
    }
    let now = o.ticks;
    let mut calls = Vec::new();
    for (h, t) in o.timers.iter_mut().filter(|(_, t)| t.due.is_some_and(|d| d <= now)) {
        t.fired += 1;
        t.due = t.repeats.then(|| now + u64::from(t.period));
        // Kernels hand a timer callback the timer.
        calls.push((t.callback, [*h, 0, 0, 0]));
    }
    let ms = now * u64::from(o.p.tick_ms);
    while o.p.calls.first().is_some_and(|c| u64::from(c.0) <= ms) {
        let (_, f, args) = o.p.calls.remove(0);
        calls.push((f, args));
    }
    for (f, args) in calls {
        o.call(c.sys, f, args);
    }
    while o.p.posts.first().is_some_and(|p| u64::from(p.0) <= ms) {
        let (_, n, item) = o.p.posts.remove(0);
        if !o.post_item(c.sys, c.mem, n, item) {
            return Err(format!("the profile's item for queue {n} at {ms} ms does not fit there"));
        }
    }
    Ok(RomReturn::Unchanged)
}

/// The service task between two calls.
fn serve(o: &mut Os, c: &mut RomCall) -> Result<RomReturn, String> {
    c.cpu.regs.r[14] = own::SERVICE | 1;
    let Some((f, args)) = o.calls.pop_front() else { return o.block(c, Wait::Work, FOREVER) };
    c.cpu.regs.r[..4].copy_from_slice(&args);
    c.cpu.regs.r[15] = f;
    o.calls_made += 1;
    Ok(RomReturn::Jump)
}

/// (handle, name, id, period, repeats, callback)
fn timer_create(o: &mut Os, c: &mut RomCall) -> Result<RomReturn, String> {
    let (period, repeats, callback) = (c.arg(3).div_ceil(o.p.tick_ms).max(1), c.arg(4) != 0, c.arg(5));
    let h = o.allocate(16)?;
    o.timers.insert(h, Timer { period, repeats, callback, due: None, fired: 0 });
    c.mem.write32(c.arg(0), h);
    Ok(RomReturn::Value(1))
}
fn timer_start(o: &mut Os, c: &mut RomCall) -> Result<RomReturn, String> {
    let now = o.ticks;
    let t = timer(o, c)?;
    t.due = Some(now + u64::from(t.period));
    Ok(RomReturn::Value(1))
}
fn timer_stop(o: &mut Os, c: &mut RomCall) -> Result<RomReturn, String> {
    timer(o, c)?.due = None;
    Ok(RomReturn::Value(1))
}

/// The timer a call names. Whether by its handle or by the variable that
/// holds it is not known; no handle is the address of such a variable, so
/// both work.
fn timer<'a>(o: &'a mut Os, c: &mut RomCall) -> Result<&'a mut Timer, String> {
    let a = c.arg(0);
    let h = if o.timers.contains_key(&a) { a } else { c.mem.read32(a) };
    o.timers.get_mut(&h).ok_or_else(|| "not a timer".into())
}

/// Registering a service with the Bluetooth stack, which is not modelled:
/// only the number it gets is written, as a byte, counting from 1.
fn service_add(o: &mut Os, c: &mut RomCall) -> Result<RomReturn, String> {
    o.services += 1;
    c.mem.write8(c.arg(0), o.services as u8);
    Ok(RomReturn::Value(1))
}

fn delay(o: &mut Os, c: &mut RomCall) -> Result<RomReturn, String> {
    o.block(c, Wait::Delay, c.arg(0))
}

fn queue_create(o: &mut Os, c: &mut RomCall) -> Result<RomReturn, String> {
    let (handle, depth, item) = (c.arg(0), length(c.arg(1))?, length(c.arg(2))?);
    let h = o.allocate(16)?;
    o.queues.insert(h, Queue { depth: depth as usize, item: item as usize, items: VecDeque::new() });
    c.mem.write32(handle, h);
    Ok(RomReturn::Value(1))
}
fn queue_send(o: &mut Os, c: &mut RomCall) -> Result<RomReturn, String> {
    let (h, from, timeout) = (c.arg(0), c.arg(1), c.arg(2));
    let size = o.queues.get(&h).ok_or("not a queue")?.item;
    let item = bytes(c.mem, from, size);
    if o.put(c.sys, c.mem, h, item.clone()) {
        Ok(RomReturn::Value(1))
    } else if timeout == 0 {
        Ok(RomReturn::Value(0))
    } else {
        o.block(c, Wait::Send { queue: h, item }, timeout)
    }
}
fn queue_receive(o: &mut Os, c: &mut RomCall) -> Result<RomReturn, String> {
    let (h, buffer, timeout) = (c.arg(0), c.arg(1), c.arg(2));
    let q = o.queues.get_mut(&h).ok_or("not a queue")?;
    if let Some(d) = q.items.pop_front() {
        store(c.mem, buffer, &d);
        // Room for whoever waits to send.
        if let Some(n) = o.waiter(|w| matches!(w, Wait::Send { queue, .. } if *queue == h)) {
            let Some(Wait::Send { item, .. }) = o.tasks[n].wait.take() else { unreachable!() };
            o.queues.get_mut(&h).unwrap().items.push_back(item);
            o.ready(c.sys, n, 1);
        }
        Ok(RomReturn::Value(1))
    } else if timeout == 0 {
        Ok(RomReturn::Value(0))
    } else {
        o.block(c, Wait::Receive { queue: h, buffer }, timeout)
    }
}

fn semaphore_create(o: &mut Os, c: &mut RomCall) -> Result<RomReturn, String> {
    let (handle, first, most) = (c.arg(0), c.arg(1), c.arg(2));
    let h = o.allocate(16)?;
    o.semaphores.insert(h, (first, most));
    c.mem.write32(handle, h);
    Ok(RomReturn::Value(1))
}
fn semaphore_take(o: &mut Os, c: &mut RomCall) -> Result<RomReturn, String> {
    let (h, timeout) = (c.arg(0), c.arg(1));
    let s = o.semaphores.get_mut(&h).ok_or("not a semaphore")?;
    if s.0 > 0 {
        s.0 -= 1;
        Ok(RomReturn::Value(1))
    } else if timeout == 0 {
        Ok(RomReturn::Value(0))
    } else {
        o.block(c, Wait::Semaphore(h), timeout)
    }
}
fn semaphore_give(o: &mut Os, c: &mut RomCall) -> Result<RomReturn, String> {
    let h = c.arg(0);
    if let Some(n) = o.waiter(|w| *w == Wait::Semaphore(h)) {
        o.ready(c.sys, n, 1);
        return Ok(RomReturn::Value(1));
    }
    let s = o.semaphores.get_mut(&h).ok_or("not a semaphore")?;
    let room = s.0 < s.1;
    s.0 += u32::from(room);
    Ok(RomReturn::Value(room.into()))
}
