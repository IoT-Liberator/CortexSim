//! The stock controller images of the other purifiers on their boards. The
//! images are private and never vendored: `PEMU_MEB1_STOCK`,
//! `PEMU_MB4_STOCK`, `PEMU_MB4A_STOCK`, `PEMU_MB5_STOCK`,
//! `PEMU_MB5A_STOCK`, `PEMU_RMB1_STOCK`, `PEMU_VB4_STOCK` and
//! `PEMU_ZA1_STOCK` name transfer files as the vendor ships them; without
//! them the tests are skipped.
//!
//! What they check: the program behind good checksums starts, announces
//! itself, polls the link, takes a power-on, clocks the fan and reads the
//! particle sensor, 28 s without a reset.

use cortexsim_core::chip::Family;
use cortexsim_core::mcu::Stop;
use cortexsim_purifier::miio::tokens;
use cortexsim_purifier::product::{Display, Product, ProductBoard, ProductOptions};

struct Sim(ProductBoard);

impl Sim {
    fn run(&mut self, ms: u64) {
        let st = self.0.run_ms(ms);
        assert_eq!(st, Stop::Reached, "{} at {} ms", self.0.product.id, self.0.now_ms());
    }
    fn ask(&mut self, line: &str) -> Vec<String> {
        let n = self.0.host.results.len();
        self.0.host.queue.push_back(line.into());
        for _ in 0..150 {
            self.run(20);
            if let Some(r) = self.0.host.results.get(n) {
                return tokens(&r.1.split_whitespace().skip(1).collect::<Vec<_>>());
            }
        }
        panic!("{}: no result for {line:?}; last lines {:?}", self.0.product.id, self.0.host.lines.iter().rev().take(5).collect::<Vec<_>>());
    }
}

/// Accesses the chip ignores and a vendor program gets away with. The
/// emulator reports them; anything else fails the test.
fn harmless(b: &ProductBoard, addr: u32, write: bool) -> bool {
    let flash = b.mcu.chip.flash_size;
    if b.mcu.chip.family == Family::Stm32F0 {
        return match addr {
            // CR2 and SMCR of TIM14: the set-up common to all timers clears
            // their master mode bits. TIM14 has neither register.
            0x4000_2004 | 0x4000_2008 => true,
            // OAR1 of I2C1 and I2C2: answers to its own address, which is 0
            // here. No other controller is on the bus to ask for it.
            0x4000_5408 | 0x4000_5808 => write,
            // AFRL of port F, which has none: PF6 and PF7 have one
            // alternate function.
            0x4800_1420 => true,
            _ => false,
        };
    }
    match addr {
        // Stores to the locked flash, directly or through the boot alias.
        a if a < flash || a.wrapping_sub(b.mcu.chip.flash_base) < flash => write,
        // CCHP of TIMER2, which has none.
        0x4000_0444 => write,
        // TIMER0, TIMER7: complementary outputs enabled, which are not
        // modelled. On the 4 Pro one of them shares PB15 with the display's
        // data line; the model gives the pin to the display.
        0x4001_2C20 | 0x4001_3420 => write,
        // Port D output, and a compare value of TIMER7, while their clocks
        // are off: dropped.
        0x4001_140C => true,
        0x4001_3440 => write,
        _ => false,
    }
}

fn stock(id: &str) {
    let var = format!("PEMU_{}_STOCK", id.to_uppercase());
    let Ok(path) = std::env::var(&var) else {
        eprintln!("skipped: {var} is not set");
        return;
    };
    let file = std::fs::read(&path).unwrap_or_else(|e| panic!("{var}={path}: {e}"));
    // These raise the particle sensor's control line.
    let o = ProductOptions { pms_control: true, ..Default::default() };
    let mut s = Sim(ProductBoard::from_transfer(Product::by_id(id).unwrap(), &file, o).expect("board"));
    s.0.mcu.stop_on_strict = false;
    s.0.host.country = Some("de".into());
    // Locally administered, made up.
    s.0.host.mac = Some("020000000001".into());
    s.run(8000);
    let has = |s: &Sim, l: &str| s.0.host.lines.iter().any(|x| x.1.starts_with(l));
    for l in ["model ", "mcu_version ", "get_down"] {
        assert!(has(&s, l), "{id}: no {l:?} in {:?}", s.0.host.lines);
    }
    assert_eq!(s.ask("down set_properties 2 1 true")[..3], ["2", "1", "0"]);
    s.run(20_000);
    let pm = if id == "za1" { 6 } else { 4 };
    let r = s.ask(&format!("down get_properties 3 {pm}"));
    let value: f64 = r[3].parse().expect("a PM2.5 number");
    assert!(value > 0.0 && value < 200.0, "{id}: PM2.5 {value} for 86 on the wire");
    assert_eq!(s.ask("down get_properties 2 1")[3], "true");
    let (clock, rpm, pulses) = { let f = s.0.fan.borrow(); (f.clock_hz(), f.rpm(), f.fg_pulses) };
    assert!(clock > 0 && rpm > 100.0 && pulses > 100, "{id}: fan {clock} Hz, {rpm} rpm, {pulses} pulses");
    // More than one OLED picture; the digits light at least one segment.
    let enough = match &s.0.display {
        Display::Digits(d) => {
            let d = d.borrow();
            d.ram.iter().any(|&b| b != 0) && d.unknown_commands == 0
        }
        d => d.counts().0 > 6144,
    };
    assert!(s.0.display.on() && enough, "{id}: display {:?}", s.0.display.counts());
    assert!(s.0.reset_log.is_empty(), "{id}: {:?}", s.0.reset_log);
    let errors = s.0.mcu.sys.strict.errors.borrow();
    let bad: Vec<_> = errors.iter().filter(|e| !harmless(&s.0, e.addr, e.write)).take(4).collect();
    assert!(bad.is_empty(), "{id}: {bad:?}");
    if let Some(g) = &s.0.gas {
        let g = g.borrow();
        assert!(g.measurements > 10 && g.unknown_commands == 0, "{id}: gas sensor {}", g.measurements);
    }
}

#[test]
fn elite_image_runs() {
    stock("meb1");
}
#[test]
fn three_c_image_runs() {
    stock("mb4");
}
#[test]
fn later_three_c_image_runs() {
    stock("mb4a");
}
#[test]
fn four_lite_image_runs() {
    stock("rmb1");
}
#[test]
fn four_image_runs() {
    stock("mb5");
}
#[test]
fn four_with_an_stm32_image_runs() {
    stock("mb5a");
}
#[test]
fn four_pro_image_runs() {
    stock("vb4");
}
#[test]
fn smartmi_image_runs() {
    stock("za1");
}
