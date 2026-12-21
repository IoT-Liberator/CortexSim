//! Shared harness of the scenario tests: the board around a firmware
//! image, with the observations and stimuli of the firmware repository's
//! Renode suites (sim/renode/tests/common.resource), so each Robot test
//! reads as a Rust test with the same steps.
//!
//! Firmware images come from the environment (nothing is vendored):
//!   PEMU_APP3H_SIM_ELF   sim build (the suites' default image)
//!   PEMU_APP3H_ELF       hardware build
//!   PEMU_APP3H_BRAKE_ELF sim build with the fan-brake feature
//! A test whose image is not set is skipped with a note.
#![allow(dead_code)]

use pemu_core::mcu::Stop;
use pemu_purifier::board::{Board, Options};
use pemu_purifier::defmt::Table;

pub struct Sim {
    pub b: Board,
    pub elf: Vec<u8>,
}

pub fn image(var: &str) -> Option<Vec<u8>> {
    match std::env::var(var) {
        Ok(p) => Some(std::fs::read(&p).unwrap_or_else(|e| panic!("{var}={p}: {e}"))),
        Err(_) => {
            eprintln!("skipped: {var} is not set");
            None
        }
    }
}

/// Renode's "Prepare Machine": no host on the MIIO link.
pub fn prepare(var: &str) -> Option<Sim> {
    prepare_with(var, |o| o.host_step_ms = 0)
}

/// "Prepare Link Machine": the MIIO host answers every 20 ms.
pub fn prepare_link(var: &str) -> Option<Sim> {
    prepare_with(var, |_| {})
}

pub fn prepare_with(var: &str, f: impl FnOnce(&mut Options)) -> Option<Sim> {
    let elf = image(var)?;
    let mut o = Options::default();
    // PEMU_FAN=bench: the 3H bench profile (FG = clock, inertia) instead
    // of the Renode placeholders.
    if std::env::var("PEMU_FAN").as_deref() == Ok("bench") {
        o.fan = pemu_purifier::devices::fan::FanParams::bench_3h();
    }
    f(&mut o);
    let b = Board::new(&elf, o).expect("board");
    Some(Sim { b, elf })
}

/// A full flash image (loader and application) from `var`, booting
/// through its own loader, with the MIIO host answering.
pub fn prepare_flash(var: &str) -> Option<Sim> {
    let flash = image(var)?;
    let b = Board::from_flash_image(&flash, Options::default()).expect("board");
    Some(Sim { b, elf: Vec::new() })
}

impl Sim {
    /// The raw text written to USART2 so far (stock images log in ASCII).
    pub fn text_log(&self) -> String {
        self.b.serial[2].iter().map(|x| x.1 as char).collect()
    }
    /// Run `ms` of virtual time; the run must not stop early or touch
    /// anything unmapped/unmodelled.
    pub fn run_ms(&mut self, ms: u64) {
        let st = self.b.run_ms(ms);
        assert_eq!(st, Stop::Reached, "stopped: {st:?} at {}", self.b.describe(self.b.mcu.cpu.regs.r[15] & !1));
        let e = self.b.mcu.sys.strict.errors.borrow();
        assert!(e.is_empty(), "unmapped/unmodelled: {:?}", &e[..e.len().min(4)]);
    }
    pub fn clock(&self) -> u32 {
        self.b.fan.borrow().clock_hz()
    }
    pub fn episodes(&self) -> u64 {
        self.b.fan.borrow().run_episodes
    }
    pub fn pulses(&self) -> u64 {
        self.b.fan.borrow().fg_pulses
    }
    pub fn now_us(&self) -> u64 {
        self.b.now_us()
    }
    /// "Wait For Clock": 10 ms steps until the clock is `hz`.
    pub fn wait_for_clock(&mut self, hz: u32, max_ms: u64) -> Result<u64, String> {
        let mut t = 0;
        while t < max_ms {
            self.run_ms(10);
            t += 10;
            if self.clock() == hz {
                return Ok(t);
            }
        }
        Err(format!("clock {} Hz, expected {hz} within {max_ms} ms", self.clock()))
    }
    pub fn read32(&self, addr: u32) -> u32 {
        let sys = &self.b.mcu.sys;
        if addr >= 0x2000_0000 && addr < 0x2004_0000 || addr < 0x1000_0000 {
            use pemu_core::cpu::Memory;
            self.b.mcu.mem.read32(addr)
        } else {
            sys.p.read(sys, addr, 4)
        }
    }
    pub fn write32(&self, addr: u32, v: u32) {
        let sys = &self.b.mcu.sys;
        sys.p.write(sys, addr, 4, v);
    }
    pub fn symbol(&self, name: &str) -> u32 {
        self.b.elf.symbol(name).unwrap_or_else(|| panic!("no symbol {name}"))
    }
    /// The defmt log on USART2 so far, decoded.
    pub fn log(&self) -> Vec<String> {
        let t = Table::from_elf(&self.elf).expect("defmt table");
        let data: Vec<u8> = self.b.serial[2].iter().map(|x| x.1).collect();
        t.decode_stream(&data)
    }
    pub fn log_contains(&self, text: &str) -> bool {
        self.log().iter().any(|l| l.contains(text))
    }
    /// SIM_KEY_EVENTS: short/long counts of key 0 (touch) and key 1 (button).
    pub fn key_counts(&self) -> [u32; 4] {
        let base = self.symbol("SIM_KEY_EVENTS");
        [0, 1, 2, 3].map(|i| self.read32(base + 4 * i))
    }

    // MIIO host (MiioHost.py keywords) ----------------------------------

    /// "Host Run": the board answers the link every 20 ms on its own.
    pub fn host_run(&mut self, ms: u64) {
        self.run_ms(ms);
    }
    pub fn host_now(&self) -> u64 {
        self.b.now_ms()
    }
    /// Answer the next poll with `line`; the `result` line that follows.
    pub fn host_ask(&mut self, line: &str, limit: u64) -> String {
        let start = self.b.host.results.len();
        self.b.host.queue.push_back(line.to_string());
        let mut waited = 0;
        while waited < limit {
            self.run_ms(20);
            waited += 20;
            if let Some(r) = self.b.host.results.get(start) {
                return r.1.clone();
            }
        }
        let tail: Vec<_> = self.b.host.lines.iter().rev().take(12).rev().collect();
        let sent: Vec<_> = self.b.host.sent.iter().rev().take(8).rev().collect();
        panic!("miio host: no result for {line:?} within {limit} ms; last lines {tail:?}; sent {sent:?}");
    }
    /// The value as text, or the code if it is not 0.
    pub fn host_get(&mut self, siid: u32, piid: u32) -> String {
        let line = self.host_ask(&format!("down get_properties {siid} {piid}"), 2000);
        let words: Vec<&str> = line.split(' ').skip(1).collect();
        let t = pemu_purifier::miio::tokens(&words);
        if t[2] != "0" {
            return t[2].clone();
        }
        t[3].clone()
    }
    pub fn host_set(&mut self, siid: u32, piid: u32, value: &str) -> i64 {
        let line = self.host_ask(&format!("down set_properties {siid} {piid} {value}"), 2000);
        line.split(' ').nth(3).unwrap().parse().unwrap()
    }
    pub fn host_action(&mut self, siid: u32, aiid: u32) -> i64 {
        let line = self.host_ask(&format!("down action {siid} {aiid}"), 2000);
        line.split(' ').nth(3).unwrap().parse().unwrap()
    }
    /// Read `siid piid` every `every` ms until it equals `expected`.
    pub fn host_wait_value(&mut self, siid: u32, piid: u32, expected: &str, limit: u64, every: u64) -> Result<u64, String> {
        let t0 = self.host_now();
        let mut last = String::new();
        while self.host_now() - t0 <= limit {
            last = self.host_get(siid, piid);
            if last == expected {
                return Ok(self.host_now() - t0);
            }
            self.run_ms(every);
        }
        Err(format!("{siid}:{piid} is {last:?}, not {expected:?}, after {limit} ms"))
    }
    pub fn host_wait_event(&mut self, siid: u32, eiid: u32, limit: u64, since: Option<u64>) -> Result<u64, String> {
        let since = since.unwrap_or(self.host_now());
        let mut waited = 0;
        loop {
            if let Some(&t) = self.b.host.events_since(siid, eiid, since).first() {
                return Ok(t);
            }
            if waited >= limit {
                return Err(format!("event {siid} {eiid} missing within {limit} ms"));
            }
            self.run_ms(20);
            waited += 20;
        }
    }
    pub fn host_wait_line(&mut self, prefix: &str, limit: u64, since: Option<u64>) -> Result<String, String> {
        let since = since.unwrap_or(self.host_now());
        let mut waited = 0;
        loop {
            if let Some(l) = self.b.host.lines_since(prefix, since).first() {
                return Ok(l.clone());
            }
            if waited >= limit {
                return Err(format!("no {prefix:?} line within {limit} ms"));
            }
            self.run_ms(20);
            waited += 20;
        }
    }
    /// "Establish Link": the first poll, then the 91:1 probe.
    pub fn establish(&mut self) {
        self.host_wait_line("get_down", 4000, Some(0)).unwrap();
        let v = self.host_get(91, 1);
        assert_eq!(v, "1", "miio host: probe answered {v:?}");
    }
    /// Whether the 91:3 fault mask ever had `bit` (reports or reads), with
    /// a fresh read as Renode's keyword does.
    pub fn fault_seen(&mut self, bit: u32) -> bool {
        let _ = self.host_get(91, 3);
        self.b.host.values_since(91, 3, 0).iter().any(|m| m.parse::<u32>().is_ok_and(|v| v & bit != 0))
    }

    /// The host stops (or resumes) answering.
    pub fn host_silent(&mut self, silent: bool) {
        self.b.host.silent = silent;
    }
    /// Write `text` and a CR to the MCU outside the exchange.
    pub fn host_write_raw(&mut self, text: &str) {
        let sys = self.b.mcu.sys.clone();
        sys.p.f4.uart_rx.borrow_mut()[1].extend(text.bytes().chain([b'\r']));
        sys.p.rx_byte(&sys, 0x4001_1000, 0);
    }

    // Keys -----------------------------------------------------------------

    /// Presses recognised over `ms` (host running), as (key, long).
    pub fn observe_keys(&mut self, ms: u64) -> Vec<(u32, bool)> {
        let before = self.key_counts();
        self.host_run(ms);
        key_events_between(before, self.key_counts())
    }
    pub fn touch(&mut self, on: bool) {
        self.b.set_touch(on);
    }
    pub fn button(&mut self, pressed: bool) {
        self.b.set_button(pressed);
    }

    // Outputs ----------------------------------------------------------------

    /// The buzzer pin toggles (TIM8_CH3 on PC8 carries a tone).
    pub fn buzzer_sounding(&self) -> bool {
        self.b.buzzer.borrow().toggling()
    }
    /// A sample every `step` ms over `ms`.
    pub fn sample_buzzer(&mut self, ms: u64, step: u64) -> Vec<bool> {
        let mut v = vec![];
        let mut t = 0;
        while t < ms {
            self.run_ms(step);
            t += step;
            v.push(self.buzzer_sounding());
        }
        v
    }
    pub fn pin_out(&self, port: u8, pin: u8) -> bool {
        (self.read32(0x4002_0000 + 0x400 * port as u32 + 0x14) >> pin) & 1 != 0
    }
}

pub fn key_events_between(before: [u32; 4], after: [u32; 4]) -> Vec<(u32, bool)> {
    let mut v = vec![];
    for i in 0..4 {
        for _ in 0..after[i].saturating_sub(before[i]) {
            v.push(((i / 2) as u32, i % 2 == 1));
        }
    }
    v
}

/// A golden screen of the firmware repository (sim/renode/golden/ui), from
/// PEMU_GOLDEN_UI; None when unset.
pub fn golden(name: &str) -> Option<Vec<u8>> {
    let dir = std::env::var("PEMU_GOLDEN_UI").ok()?;
    let data = std::fs::read(format!("{dir}/{name}.png")).unwrap_or_else(|e| panic!("golden {name}: {e}"));
    let (w, h, px) = pemu_purifier::devices::ssd1327::read_png_gray8(&data).expect("golden: unexpected PNG encoding");
    assert_eq!((w, h), (128, 96), "golden {name}: size");
    Some(px)
}

/// Where frames are written for review (scratch, outside the repository).
pub fn frame_dir() -> std::path::PathBuf {
    let d = std::env::var("PEMU_FRAME_DIR").map(Into::into).unwrap_or_else(|_| std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join("frames"));
    std::fs::create_dir_all(&d).unwrap();
    d
}

