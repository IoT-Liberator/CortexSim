//! Optional local tests of private controller images on the boards of the
//! other purifiers. The images are never vendored: `PEMU_MEB1_STOCK`,
//! `PEMU_MB4_STOCK`, `PEMU_MB4A_STOCK`, `PEMU_MB5_STOCK`,
//! `PEMU_MB5A_STOCK`, `PEMU_RMB1_STOCK`, `PEMU_VB4_STOCK` and
//! `PEMU_ZA1_STOCK` name transfer files. The tests are ignored unless asked
//! for (`--include-ignored`), and then fail without their file.
//!
//! What they check: the program behind good checksums starts, announces
//! itself, polls the link, takes a power-on, clocks the fan and reads the
//! particle sensor, 28 s without a reset. Where the board has a reader, the
//! program reads the protected pages of the tag in its field. In a second
//! run the contacts stop the fan and the keys do what they are for.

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

/// Accesses the chip ignores. The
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

/// The image of a board, 8 s after its start.
fn begin(id: &str) -> Sim {
    let var = format!("PEMU_{}_STOCK", id.to_uppercase());
    let path = std::env::var(&var).unwrap_or_else(|_| panic!("{var} is not set"));
    let file = std::fs::read(&path).unwrap_or_else(|e| panic!("{var}={path}: {e}"));
    // These raise the particle sensor's control line.
    let o = ProductOptions { pms_control: true, filter_tag: true, ..Default::default() };
    let mut s = Sim(ProductBoard::from_transfer(Product::by_id(id).unwrap(), &file, o).expect("board"));
    s.0.mcu.stop_on_strict = false;
    s.0.host.country = Some("EU".into());
    // Locally administered, made up.
    s.0.host.mac = Some("020000000001".into());
    s.run(8000);
    s
}

fn stock(id: &str) {
    let mut s = begin(id);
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
    if let Some(r) = &s.0.rfid {
        let r = r.borrow();
        let t = r.tag.as_ref().expect("a tag");
        // The user pages are behind the password.
        assert!(t.auths > 0 && t.failed_auths == 0 && t.reads > 0, "{id}: tag read {} times, {} passwords taken", t.reads, t.auths);
        assert!(r.unmodelled.is_empty(), "{id}: CRC settings {:?}", r.unmodelled);
    }
    if let Some(c) = &s.0.chime {
        let c = c.borrow();
        assert!(c.notes.len() >= 3 && c.notes.iter().all(|n| (1000.0..4000.0).contains(&n.1)), "{id}: {:?}", c.notes);
    }
    // The later 3C asks until it understands the answer.
    if id == "mb4a" {
        assert_eq!(s.0.host.lines_since("country_code", 0).len(), 1);
    }
}

impl Sim {
    /// Press a key, on the Elite touch it, for `ms`.
    fn key(&mut self, id: usize, ms: u64) {
        for down in [true, false] {
            if self.0.touch.is_some() {
                self.0.set_touch(u8::from(down) << id);
            } else {
                self.0.set_key(id, down);
            }
            self.run(if down { ms } else { 2000 });
        }
    }
    fn get(&mut self, siid: u32, piid: u32) -> String {
        self.ask(&format!("down get_properties {siid} {piid}"))[3].clone()
    }
    /// Power on, the fan at speed.
    fn on(&mut self) {
        self.ask("down set_properties 2 1 true");
        self.run(3000);
        self.spin();
    }
    /// The fan starts up to some seconds after the command.
    fn spin(&mut self) {
        for _ in 0..50 {
            if self.0.fan.borrow().clock_hz() > 50 {
                break;
            }
            self.run(200);
        }
        self.power(true);
    }
    /// The 4 Pro and the Smartmi keep a clock of 2 Hz while the fan stands.
    #[track_caller]
    fn power(&mut self, on: bool) {
        let clock = self.0.fan.borrow().clock_hz();
        assert_eq!((clock > 50, self.get(2, 1) == "true"), (on, on), "{}: fan clock {clock} Hz", self.0.product.id);
    }
}

/// An open filter door or lid stops the fan, and closing it does not start
/// the fan again.
fn contacts(id: &str) {
    let mut s = begin(id);
    let lid = s.0.lid.is_some();
    for set in [ProductBoard::set_guard, ProductBoard::set_lid].into_iter().take(1 + usize::from(lid)) {
        s.on();
        set(&mut s.0, true);
        s.run(2000);
        s.power(false);
        set(&mut s.0, false);
        s.run(2000);
        s.power(false);
    }
}

/// The power key, the mode key and, held, the child lock.
fn keys(id: &str) {
    let mut s = begin(id);
    s.on();
    match id {
        // One key for power and mode: on, off when held for 2 s.
        "za1" => {
            s.key(0, 2500);
            s.power(false);
            s.key(0, 200);
            s.spin();
        }
        // The same on the first 3C, where the other key dims.
        "mb4" => {
            let mode = s.get(2, 4);
            s.key(0, 200);
            assert_ne!(s.get(2, 4), mode);
            s.key(0, 8000);
            s.power(false);
        }
        _ => {
            s.key(0, 200);
            s.power(false);
            s.key(0, 200);
            s.spin();
            if id == "rmb1" {
                return;
            }
            let mode = s.get(2, 4);
            // The first may only light the display.
            s.key(1, 200);
            if s.get(2, 4) == mode {
                s.key(1, 200);
            }
            assert_ne!(s.get(2, 4), mode, "{id}: mode key");
            for locked in ["true", "false"] {
                s.key(1, 8000);
                assert_eq!(s.get(8, 1), locked, "{id}: child lock");
            }
        }
    }
}

macro_rules! boards {
    ($($board:ident $id:literal $needs:literal)*) => { $(
        mod $board {
            #[test]
            #[ignore = $needs]
            fn image_runs() {
                super::stock($id);
            }
            #[test]
            #[ignore = $needs]
            fn contacts_stop_the_fan() {
                super::contacts($id);
            }
            #[test]
            #[ignore = $needs]
            fn keys_work() {
                super::keys($id);
            }
        }
    )* };
}
boards! {
    elite "meb1" "needs PEMU_MEB1_STOCK"
    three_c "mb4" "needs PEMU_MB4_STOCK"
    later_three_c "mb4a" "needs PEMU_MB4A_STOCK"
    four_lite "rmb1" "needs PEMU_RMB1_STOCK"
    four "mb5" "needs PEMU_MB5_STOCK"
    four_with_an_stm32 "mb5a" "needs PEMU_MB5A_STOCK"
    four_pro "vb4" "needs PEMU_VB4_STOCK"
    smartmi "za1" "needs PEMU_ZA1_STOCK"
}
