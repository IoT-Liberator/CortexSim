//! Shared harness of the scenario tests: the board around a firmware
//! image, with the observations and stimuli the scenarios share.
//!
//! Firmware images come from the environment (nothing is vendored):
//!   PEMU_APP3H_SIM_ELF   sim build (the suites' default image)
//!   PEMU_APP3H_ELF       hardware build
//!   PEMU_APP3H_BRAKE_ELF sim build with the fan-brake feature
//! A test whose image is not set is skipped with a note, or fails when
//! `PEMU_REQUIRE_INPUTS` is `1`; one marked as ignored for want of it fails
//! whenever it is run without it.
#![allow(dead_code)]

use cortexsim_core::mcu::Stop;
use cortexsim_purifier::board::{Board, Options};
use cortexsim_purifier::defmt::Table;

pub struct Sim {
    pub b: Board,
    pub elf: Vec<u8>,
}

/// A test cannot do what it is for because an input is not there. With
/// `PEMU_REQUIRE_INPUTS=1` (CI) that is a failure; otherwise it says so and
/// the caller returns.
pub fn missing_input(why: &str) {
    assert!(std::env::var("PEMU_REQUIRE_INPUTS").as_deref() != Ok("1"), "PEMU_REQUIRE_INPUTS=1: {why}");
    eprintln!("skipped: {why}");
}

pub fn image(var: &str) -> Option<Vec<u8>> {
    match std::env::var(var) {
        Ok(p) => Some(std::fs::read(&p).unwrap_or_else(|e| panic!("{var}={p}: {e}"))),
        Err(_) => {
            missing_input(&format!("{var} is not set"));
            None
        }
    }
}

/// A board with no host on the MIIO link.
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
    // of the placeholders.
    if std::env::var("PEMU_FAN").as_deref() == Ok("bench") {
        o.fan = cortexsim_purifier::devices::fan::FanParams::bench_3h();
    }
    f(&mut o);
    let b = Board::new(&elf, o).expect("board");
    Some(Sim { b, elf })
}

/// A full flash image (loader and application) from `var`, booting
/// through its own loader, with the MIIO host answering. The image is an
/// input a test cannot do without: it fails when `var` is not set.
pub fn prepare_flash(var: &str) -> Sim {
    let flash = image(var).unwrap_or_else(|| panic!("{var} is not set"));
    let b = Board::from_flash_image(&flash, Options::default()).expect("board");
    Sim { b, elf: Vec::new() }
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
        // Code space (flash, its alias) and SRAM: memory; the rest: the bus.
        if addr < 0x4000_0000 {
            use cortexsim_core::cpu::Memory;
            self.b.mcu.mem.read32(addr)
        } else {
            sys.p.probe_read(sys, addr, 4)
        }
    }
    /// A debugger write: SRAM directly, flash as a debug load (the
    /// interface's program sequence is bypassed), the rest through the bus.
    pub fn write32(&mut self, addr: u32, v: u32) {
        if (0x2000_0000..0x4000_0000).contains(&addr) {
            use cortexsim_core::cpu::Memory;
            self.b.mcu.mem.write32(addr, v);
        } else if addr < 0x2000_0000 {
            self.b.mcu.load(&v.to_le_bytes(), addr);
        } else {
            let sys = &self.b.mcu.sys;
            sys.p.probe_write(sys, addr, 4, v);
        }
    }
    pub fn write8(&mut self, addr: u32, v: u8) {
        if addr < 0x2000_0000 {
            self.b.mcu.load(&[v], addr);
        } else {
            use cortexsim_core::cpu::Memory;
            self.b.mcu.mem.write8(addr, v);
        }
    }
    pub fn read8(&self, addr: u32) -> u8 {
        use cortexsim_core::cpu::Memory;
        self.b.mcu.mem.read8(addr)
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
        let t = cortexsim_purifier::miio::tokens(&words);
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
    /// a fresh read.
    pub fn fault_seen(&mut self, bit: u32) -> bool {
        let _ = self.host_get(91, 3);
        self.b.host.values_since(91, 3, 0).iter().any(|m| m.parse::<u32>().is_ok_and(|v| v & bit != 0))
    }

    /// The host stops (or resumes) answering.
    pub fn host_silent(&mut self, silent: bool) {
        self.b.host.silent = silent;
    }
    /// Bytes into USART1 as they are ("sysbus.usart1 WriteChar").
    pub fn usart1_write(&mut self, bytes: &[u8]) {
        let sys = self.b.mcu.sys.clone();
        sys.p.st.uart_rx.borrow_mut()[1].extend(bytes.iter().copied());
        sys.p.rx_byte(&sys, 0x4001_1000, 0);
    }
    /// MiioHost.py "Host Text": every line since `since`, joined by CR.
    pub fn host_text(&self, since: u64) -> String {
        self.b.host.lines_since("", since).join("\r")
    }
    /// Write `text` and a CR to the MCU outside the exchange.
    pub fn host_write_raw(&mut self, text: &str) {
        let sys = self.b.mcu.sys.clone();
        sys.p.st.uart_rx.borrow_mut()[1].extend(text.bytes().chain([b'\r']));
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

    /// common.resource "Preset Stock Hand-Off State" (STOCK_BOOTLOADER.md
    /// 4.3): interrupt lines 15, 57, 58, 70 enabled plus the unused line
    /// 5, SysTick counting with its interrupt off, both USARTs enabled.
    pub fn preset_stock_handoff(&mut self) {
        self.write32(0xE000_E100, 0x0000_8020);
        self.write32(0xE000_E104, 0x0600_0000);
        self.write32(0xE000_E108, 0x0000_0040);
        self.write32(0xE000_E014, 0x3E7F);
        self.write32(0xE000_E010, 0x5);
        self.write32(0x4001_100C, 0x200C);
        self.write32(0x4000_440C, 0x200C);
    }

    /// common.resource "Install Loader Epilogue": four no-ops at
    /// 0x08000100, then load the slot's reset entry and call it, on the
    /// loader's stack; the core starts there.
    pub fn install_loader_epilogue(&mut self) {
        let vector = self.read32(0x0800_C204);
        for a in [0x0800_0100u32, 0x0800_0102, 0x0800_0104, 0x0800_0106] {
            self.b.mcu.load(&0xBF00u16.to_le_bytes(), a);
        }
        // ldr r0, [pc, #4]; blx r0; b .; literal: the reset entry.
        for (a, h) in [(0x0800_0108u32, 0x4801u16), (0x0800_010A, 0x4780), (0x0800_010C, 0xE7FE)] {
            self.b.mcu.load(&h.to_le_bytes(), a);
        }
        self.b.mcu.load(&vector.to_le_bytes(), 0x0800_0110);
        let regs = &mut self.b.mcu.cpu.regs;
        regs.r[13] = 0x2000_1000;
        regs.msp = 0x2000_1000;
        regs.r[15] = 0x0800_0100 | 1;
        self.b.mcu.cpu.sleeping = false;
    }

    /// An interrupt request line held
    /// asserted or released from outside.
    pub fn irq_line(&self, line: u16, level: bool) {
        let sys = &self.b.mcu.sys;
        sys.p.soc.irq_level(sys, line, 0xF000_0000 | line as u32, level);
    }

    /// Execute one instruction (with any exception entry it leads to).
    pub fn step(&mut self) {
        self.b.mcu.step();
    }

    /// The core's PC (without the Thumb bit).
    pub fn pc(&self) -> u32 {
        self.b.mcu.cpu.regs.r[15] & !1
    }

    /// The firmware asked for a system reset since the start.
    pub fn reset_requested(&self) -> bool {
        !self.b.reset_log.is_empty()
    }

    /// common.resource "Reset Should Have Been Requested": the core was
    /// reset (VTOR and TIM5 ARR back at their reset values), and the
    /// reset log here says it was the firmware's request.
    pub fn reset_should_have_been_requested(&self, msg: &str) {
        assert!(self.reset_requested(), "{msg} (no reset in the log)");
        assert_eq!(self.read32(0xE000_ED08), 0, "{msg} (VTOR)");
        assert_eq!(self.read32(0x4000_0C2C), 0xFFFF_FFFF, "{msg} (TIM5 ARR)");
    }

    /// MiioHost.py "Host Start" + "Host Skip" on a machine prepared
    /// without a host: answer from now on, ignoring what was sent before.
    pub fn host_start(&mut self) {
        if self.b.opts.host_step_ms == 0 {
            self.b.opts.host_step_ms = 20;
        }
        self.host_silent(false);
        self.b.host_skip();
    }

    /// "Wait For Link Clock": as wait_for_clock with the host answering.
    pub fn wait_for_link_clock(&mut self, hz: u32, max_ms: u64, msg: &str) {
        if let Err(e) = self.wait_for_clock(hz, max_ms) {
            panic!("{msg}: {e}");
        }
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

/// A golden screen of the firmware repository (sim/golden/ui), from
/// PEMU_GOLDEN_UI; None when unset (see [`missing_input`]).
pub fn golden(name: &str) -> Option<Vec<u8>> {
    let Ok(dir) = std::env::var("PEMU_GOLDEN_UI") else {
        missing_input("PEMU_GOLDEN_UI is not set");
        return None;
    };
    let data = std::fs::read(format!("{dir}/{name}.png")).unwrap_or_else(|e| panic!("golden {name}: {e}"));
    let (w, h, px) = cortexsim_host::png::read_png_gray8(&data).expect("golden: unexpected PNG encoding");
    assert_eq!((w, h), (128, 96), "golden {name}: size");
    Some(px)
}

/// Where frames are written for review (scratch, outside the repository).
pub fn frame_dir() -> std::path::PathBuf {
    let d = std::env::var("PEMU_FRAME_DIR").map(Into::into).unwrap_or_else(|_| std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join("frames"));
    std::fs::create_dir_all(&d).unwrap();
    d
}


/// 91:5 spelling: ^"\d+\.\d+\.\d+\+[0-9a-f]{8}"$
pub fn is_version(v: &str) -> bool {
    // ^"\d+\.\d+\.\d+\+[0-9a-f]{8}"$
    let Some(v) = v.strip_prefix('"').and_then(|v| v.strip_suffix('"')) else { return false };
    let Some((ver, build)) = v.split_once('+') else { return false };
    let parts: Vec<_> = ver.split('.').collect();
    parts.len() == 3
        && parts.iter().all(|p| !p.is_empty() && p.bytes().all(|b| b.is_ascii_digit()))
        && build.len() == 8
        && build.bytes().all(|b| b.is_ascii_digit() || (b'a'..=b'f').contains(&b))
}

/// The first fan start may take up to 3000 ms:
/// the firmware reads the 8 KiB EEPROM twice before it runs the motor, at
/// 100 kHz (about 1.9 s)
/// (docs/SCENARIO_TIMING.md, safety.rs). Only waits for the first start use
/// it; a scenario's own limit is kept when it is larger.
pub const FIRST_START_MS: u64 = 3000;
