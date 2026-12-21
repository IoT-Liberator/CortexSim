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

impl Sim {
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
}
