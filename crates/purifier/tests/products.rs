//! The Elite, 4, 4 Pro and Smartmi: `sim/renode/tests/products.robot` of
//! the firmware repository, step for step, once from the application ELF
//! and once from the program inside the packed transfer file, plus what
//! Renode's models cannot show (tach feedback, a sensor on its own
//! schedule, a reader that is missing or has a tag).
//!
//! Images, nothing is vendored: `PEMU_MEB1_ELF` and `PEMU_MEB1_TRANSFER`
//! (`cargo xtask build` and `cargo xtask pack` with `--board meb1`), the
//! same for MB5, VB4 and ZA1. A test whose image is not set is skipped.
//! `PEMU_PRODUCTS_VERSION` names the firmware version to expect.

use cortexsim_core::cpu::Memory;
use cortexsim_core::mcu::Stop;
use cortexsim_purifier::board::AfterReset;
use cortexsim_purifier::cosim::{Setup, BOARDS};
use cortexsim_purifier::miio::{tokens, MiioHost};
use cortexsim_purifier::product::{Display, Product, ProductBoard, ProductOptions};

#[derive(Clone, Copy, PartialEq)]
enum Image {
    Elf,
    Packed,
}
use Image::*;

struct Sim {
    b: ProductBoard,
    id: &'static str,
    /// Virtual ms the host has run, as MiioHost.py counts them.
    now: u64,
}

fn image(id: &str, kind: &str) -> Option<Vec<u8>> {
    let var = format!("PEMU_{}_{kind}", id.to_uppercase());
    match std::env::var(&var) {
        Ok(p) => Some(std::fs::read(&p).unwrap_or_else(|e| panic!("{var}={p}: {e}"))),
        Err(_) => {
            eprintln!("skipped: {var} is not set");
            None
        }
    }
}

/// "Start Product": the EEPROM blank, with the marker on the 4 and 4 Pro;
/// the particle sensor sends only what the scenario injects.
fn start(id: &str, from: Image) -> Option<Sim> {
    start_with(id, from, |o| o.pms_period_ms = 0)
}

fn start_with(id: &str, from: Image, f: impl FnOnce(&mut ProductOptions)) -> Option<Sim> {
    let p = Product::by_id(id).unwrap();
    let mut o = ProductOptions::default();
    f(&mut o);
    let b = match from {
        Elf => ProductBoard::new(p, &image(id, "ELF")?, o),
        Packed => ProductBoard::from_transfer(p, &image(id, "TRANSFER")?, o),
    };
    Some(Sim { b: b.expect("board"), id: p.id, now: 0 })
}

impl Sim {
    /// "Host Run". The run must not stop early or touch anything unmapped
    /// or unmodelled.
    fn run(&mut self, ms: u64) {
        let st = self.b.run_ms(ms);
        let pc = self.b.mcu.cpu.regs.r[15] & !1;
        assert_eq!(st, Stop::Reached, "{} stopped at {}", self.id, self.b.describe(pc));
        let e = self.b.mcu.sys.strict.errors.borrow();
        assert!(e.is_empty(), "unmapped/unmodelled: {:?}", &e[..e.len().min(4)]);
        self.now += ms;
    }
    fn four(&self) -> bool {
        matches!(self.id, "mb5" | "vb4")
    }
    fn wait_line(&mut self, prefix: &str, limit: u64) {
        let mut waited = 0;
        while self.b.host.lines_since(prefix, 0).is_empty() {
            assert!(waited < limit, "no {prefix:?} line within {limit} ms: {:?}", self.b.host.lines);
            self.run(20);
            waited += 20;
        }
    }
    fn wait_event(&mut self, siid: u32, eiid: u32, limit: u64) {
        let mut waited = 0;
        while self.b.host.events_since(siid, eiid, 0).is_empty() {
            assert!(waited < limit, "event {siid} {eiid} missing within {limit} ms");
            self.run(20);
            waited += 20;
        }
    }
    fn ask(&mut self, line: &str) -> String {
        let n = self.b.host.results.len();
        self.b.host.queue.push_back(line.into());
        for _ in 0..100 {
            self.run(20);
            if let Some(r) = self.b.host.results.get(n) {
                return r.1.clone();
            }
        }
        panic!("no result for {line:?} within 2000 ms; last lines {:?}", self.b.host.lines.iter().rev().take(8).collect::<Vec<_>>());
    }
    /// The value as text, or the code if it is not 0.
    fn get(&mut self, siid: u32, piid: u32) -> String {
        let r = self.ask(&format!("down get_properties {siid} {piid}"));
        let t = tokens(&r.split(' ').skip(1).collect::<Vec<_>>());
        if t[2] == "0" { t[3].clone() } else { t[2].clone() }
    }
    fn set(&mut self, siid: u32, piid: u32, value: &str) {
        self.ask(&format!("down set_properties {siid} {piid} {value}"));
    }
    #[track_caller]
    fn property(&mut self, siid: u32, piid: u32, expected: &str) {
        let v = self.get(siid, piid);
        assert_eq!(v, expected, "{} {siid}:{piid}", self.id);
    }
    /// "Establish Link".
    fn establish(&mut self) {
        self.wait_line("get_down", 4000);
        self.property(91, 1, "1");
    }
    fn reg(&self, addr: u32) -> u32 {
        let sys = &self.b.mcu.sys;
        sys.p.probe_read(sys, addr, 4)
    }
    fn flash(&self, addr: u32) -> u32 {
        self.b.mcu.mem.read32(addr)
    }
    /// The timer that clocks the fan.
    fn timer(&self) -> u32 {
        match self.id {
            "meb1" => 0x4000_0400,
            "vb4" => 0x4000_0800,
            _ => 0x4000_0000,
        }
    }
    #[track_caller]
    fn motor(&self, running: bool) {
        assert_eq!(self.reg(self.timer()) & 1 != 0, running, "{} fan timer", self.id);
    }
    fn saved(&self, addr: usize) -> u8 {
        self.b.ee.borrow().peek(addr)
    }
    /// Where the power setting is saved.
    fn power_at(&self) -> usize {
        match self.id {
            "meb1" => 0,
            "za1" => 0x1E0,
            _ => 0x4C,
        }
    }
    /// "Send Particle Sample": an H44 frame, 20 PM2.5, 80 in the third
    /// word, the index in the fourth and a flag in the last.
    fn particles(&mut self, flag: u16, index: u16) {
        {
            let mut s = self.b.pms.borrow_mut();
            (s.pm25, s.pm10, s.words[0], s.words[9]) = (20, 80, index, flag);
        }
        self.b.send_particles();
    }
}

/// "Board Boots And Exchanges MIIO".
fn boots_and_exchanges_miio(id: &str, from: Image) {
    let Some(mut s) = start(id, from) else { return };
    s.wait_line("get_down", 4000);
    let text = s.b.host.lines_since("", 0).join("\r");
    assert!(text.contains(&format!(".{id}")), "{text}");
    assert!(!text.contains(" 91 "), "{text}");
    s.establish();
    s.run(300);
    assert!(s.b.display.counts().0 >= 6144, "display bytes {:?}", s.b.display.counts());
    if id == "za1" {
        assert_eq!(s.reg(0x4000_5804) & 63, 60);
        assert_eq!(s.reg(0x4000_581C), 300);
        assert_eq!(s.reg(0x4000_5820), 60);
        let Display::Ssd1320(d) = &s.b.display else { panic!("panel") };
        let prefix: String = d.borrow().cmd_log.iter().map(|b| format!("{b:02X}")).collect();
        assert!(prefix.contains("FD12AE200021104F22005F"), "{prefix}");
        // DMA1 channel 5 (DMA0 channel 4 here) carried whole frames, and
        // no channel reports an error.
        let frames = s.b.mcu.sys.p.f4.gd.dma_transfers.borrow().get(&(0, 4, 6144)).copied();
        assert!(frames.unwrap_or(0) >= 1, "frames by DMA");
        assert_eq!(s.reg(0x4002_0000) & 0x0888_8888, 0, "DMA errors");
        s.ask("down set_properties 2 1 true 2 5 1");
        s.property(2, 5, "1");
    } else {
        s.ask("down set_properties 2 1 true 2 4 1 2 5 3");
        s.property(2, 4, "1");
        s.property(2, 5, "3");
    }
    s.run(550);
    let (psc, arr, ccr) = match id {
        "meb1" => (71, 8509, 4255),
        "mb5" => (71, 8927, 4463),
        "vb4" => (576, 1023, 511),
        _ => (960, 1189, 594),
    };
    let t = s.timer();
    let compare = if id == "vb4" { 0x3C } else { 0x38 };
    assert_eq!((s.reg(t + 0x28), s.reg(t + 0x2C), s.reg(t + compare)), (psc, arr, ccr));
    s.motor(true);
    assert_eq!(s.saved(s.power_at()), 1);
    let writes = s.b.ee.borrow().data_writes;
    assert_eq!(writes, match id { "meb1" => 3, "za1" => 2, _ => 5 }, "EEPROM bytes written");
    s.b.set_guard(true);
    s.run(20);
    s.motor(false);
    if s.four() {
        s.wait_event(9, 3, 2000);
        s.property(9, 6, "true");
    }
    s.b.set_guard(false);
    if s.four() {
        s.run(600);
        s.motor(true);
        s.b.set_lid(true);
        s.run(20);
        s.motor(false);
        s.wait_event(9, 4, 2000);
        s.property(9, 6, "false");
        assert_eq!(s.b.host.events_since(9, 3, 0).len(), 1);
        s.b.set_lid(false);
    }
}

/// "Two UARTs Climate And Product Controls".
fn uarts_climate_and_controls(id: &str, from: Image) {
    let Some(mut s) = start(id, from) else { return };
    s.establish();
    s.set(2, 1, "true");
    s.particles(0, 8);
    if id == "vb4" {
        s.run(30);
        s.particles(0, 39);
    }
    s.run(60);
    if id == "za1" {
        s.property(3, 6, "20");
        s.property(3, 8, "21.5");
        let tvoc = s.get(3, 1);
        assert!(["45", "49", "55"].contains(&tvoc.as_str()), "gas index {tvoc}");
        s.set(15, 13, "true");
        s.b.gesture(&[0x1A, 0, 3, 0, 0x66]);
        s.run(100);
        s.property(2, 5, "1");
        assert_eq!(s.saved(0x45), 1);
        s.run(6000);
        let gas = s.b.gas.as_ref().unwrap().borrow();
        assert!(gas.compensations > 0);
        assert_eq!((gas.crc_errors, gas.unknown_commands), (0, 0));
    } else {
        s.property(3, 4, "20");
        s.property(3, 7, "22.0");
    }
    if id == "meb1" {
        s.property(3, 8, "8");
        s.property(3, 9, "0");
        s.particles(1, 8);
        s.run(40);
        s.property(3, 4, "20");
        s.property(3, 8, "39");
        s.property(3, 9, "4");
        s.b.set_touch(4);
        s.run(100);
        s.b.set_touch(0);
        s.run(60);
        s.property(2, 6, "true");
        assert_eq!(s.saved(0x81), 1);
    } else if s.four() {
        if id == "vb4" {
            s.property(3, 8, "39");
            s.property(3, 9, "4");
            s.set(15, 1, "6");
        } else {
            s.set(9, 5, "6");
        }
        s.property(9, 5, "6");
        assert_eq!(s.saved(0x74), if id == "vb4" { 0 } else { 170 });
        assert_eq!(s.saved(0x75), 5);
        s.set(9, 5, "11");
        s.set(2, 4, "2");
        s.run(700);
        s.property(9, 4, "600");
        if id == "vb4" {
            s.property(15, 1, "11");
        }
    }
}

/// "Verified Transfer Boots With Saved Power And Holds On Update".
fn boots_with_saved_power_and_holds_on_update(id: &str, from: Image) {
    let Some(mut s) = start(id, from) else { return };
    let width = if s.four() { 4 } else { 1 };
    for i in 0..width {
        let at = s.power_at() + i;
        s.b.ee.borrow_mut().poke(at, u8::from(i == 0));
    }
    let before = s.flash(0x0800_8000);
    s.establish();
    // The version on the wire and the one of service 91 are the same; with
    // PEMU_PRODUCTS_VERSION, the one expected.
    let full = s.get(91, 5);
    let version = full.strip_prefix('"').and_then(|v| v.strip_suffix("+00000000\"")).unwrap_or_else(|| panic!("91:5 {full}")).to_string();
    if let Ok(v) = std::env::var("PEMU_PRODUCTS_VERSION") {
        assert_eq!(version, v);
    }
    let wire: String = version.split('.').skip(1).map(|p| format!("{:02}", p.parse::<u32>().unwrap().min(99))).collect();
    let text = s.b.host.lines_since("", 0).join("\r");
    assert!(text.contains(&format!("mcu_version {wire}")), "{text}");
    s.property(2, 1, "true");
    s.run(550);
    s.motor(true);
    s.b.host.poll_update = true;
    s.run(1600);
    s.motor(false);
    assert_eq!(s.flash(0x0800_8000), before);
    assert_eq!(s.b.host.lines_since("model", 0).len(), 1);
}

/// Not in the Robot suite: everything on the board at its own pace, 15 s.
/// The tach reaches the firmware as a speed, the sensor frames as PM2.5,
/// no bus transfer fails and the display gets no command it cannot take.
fn runs_with_every_device_live(id: &str, from: Image) {
    let Some(mut s) = start_with(id, from, |_| {}) else { return };
    s.b.pms.borrow_mut().pm25 = 35;
    s.establish();
    s.set(2, 1, "true");
    s.run(15_000);
    s.motor(true);
    let f = s.b.fan.borrow();
    // The HAL stops the timer for a microsecond to change its frequency:
    // that is the only pause of the clock.
    assert!(f.run_episodes <= 2 && f.last_start_us < 3_000_000, "{} starts, the last at {} us", f.run_episodes, f.last_start_us);
    assert!(f.last_start_us.abs_diff(f.last_stop_us) <= 2, "a pause of the fan clock");
    let nominal = f64::from(f.clock_hz()) * 4.0;
    assert!((f.rpm() - nominal).abs() < 8.0, "{} rpm at {} Hz", f.rpm(), f.clock_hz());
    drop(f);
    assert!(s.b.fan.borrow().fg_pulses > 500);
    assert!(s.b.pms.borrow().frames_sent >= 15);
    s.property(3, if id == "za1" { 6 } else { 4 }, "35");
    assert_eq!(s.get(91, 3).parse::<u32>().unwrap() & !(1 << 5), 0, "faults");
    let (_, unknown, ignored) = s.b.display.counts();
    // The SSD1327 start-up ends with 0xCB, which the datasheet does not
    // list.
    assert_eq!((unknown, ignored), (u64::from(id != "za1"), 0), "display commands");
    assert!(s.b.display.on());
    assert!(s.b.display.frame().iter().any(|&p| p != 0), "a picture");
    assert!(s.b.reset_log.is_empty());
}

/// The reader is optional, and the top Favorite level needs a tag.
fn top_favorite_needs_a_tag(id: &str) {
    for (reader, tag, rpm) in [(false, false, Some("600")), (true, true, None)] {
        let Some(mut s) = start_with(id, Elf, |o| (o.reader, o.filter_tag) = (reader, tag)) else { return };
        s.establish();
        s.set(2, 1, "true");
        s.run(1000);
        s.set(9, 5, "11");
        s.set(2, 4, "2");
        s.run(700);
        let v = s.get(9, 4);
        match rpm {
            Some(r) => assert_eq!(v, r, "no reader"),
            None => assert!(v.parse::<u32>().unwrap() > 600, "with a tag: {v}"),
        }
    }
}

/// Not in the Robot suite: the board behind the co-simulation interface,
/// the host's side in lockstep as docs/COSIM.md describes it.
fn runs_in_a_co_simulation(id: &str) {
    let Some(elf) = image(id, "ELF") else { return };
    let entry = BOARDS.iter().find(|b| b.name == id).expect("a board of the co-simulation");
    let image = cortexsim_purifier::elf::Elf::parse(&elf).unwrap();
    let mut b = (entry.open)(Setup { image, start: entry.app_vectors, after_reset: AfterReset::Halt }).unwrap();
    b.set_input("pm25", 35).unwrap();
    let mut seen = 0;
    let mut now = 0u64;
    for unit in 0..2 {
        // A new unit, then the same after a power cut.
        let mut host = MiioHost::new();
        host.queue.push_back("down set_properties 2 1 true".into());
        for step in 1..=400 {
            now += 20;
            assert_eq!(b.run_until_ns(now * 1_000_000), Stop::Reached, "{id} at {now} ms");
            let sent: Vec<u8> = b.sent(b.link_uart())[seen..].iter().map(|x| x.1).collect();
            seen += sent.len();
            let reply = host.pump(now, &sent);
            let (n, base) = *b.uarts().iter().find(|u| u.0 == b.link_uart()).unwrap();
            let sys = &b.mcu().sys;
            sys.p.f4.uart_rx.borrow_mut()[n].extend(reply);
            sys.p.rx_byte(sys, base, 0);
            if step == 250 {
                host.queue.push_back(format!("down get_properties 2 1 3 {}", if id == "za1" { 6 } else { 4 }));
            }
        }
        assert!(host.lines.iter().any(|l| l.1.starts_with("model ")), "{id}, unit {unit}: {:?}", host.lines);
        let answer = tokens(&host.results.last().expect("answers").1.split_whitespace().skip(1).collect::<Vec<_>>());
        assert_eq!((answer[3].as_str(), answer[7].as_str()), ("true", "35"), "{id}, unit {unit}");
        assert!(b.observe().contains(&("display_on", 1)));
        assert!(b.observe().iter().any(|o| o.0 == "fan_rpm" && o.1 > 100), "{:?}", b.observe());
        b.power_cut();
        assert_eq!(b.resets().len(), unit + 1);
    }
}

macro_rules! products {
    ($($id:ident),*) => {$(
        mod $id {
            use super::*;
            const ID: &str = stringify!($id);
            #[test]
            fn board_boots_and_exchanges_miio() {
                boots_and_exchanges_miio(ID, Elf);
            }
            #[test]
            fn board_boots_and_exchanges_miio_from_the_transfer() {
                boots_and_exchanges_miio(ID, Packed);
            }
            #[test]
            fn two_uarts_climate_and_product_controls() {
                uarts_climate_and_controls(ID, Elf);
            }
            #[test]
            fn two_uarts_climate_and_product_controls_from_the_transfer() {
                uarts_climate_and_controls(ID, Packed);
            }
            #[test]
            fn saved_power_and_update_hold() {
                boots_with_saved_power_and_holds_on_update(ID, Elf);
            }
            #[test]
            fn verified_transfer_boots_with_saved_power_and_holds_on_update() {
                boots_with_saved_power_and_holds_on_update(ID, Packed);
            }
            #[test]
            fn runs_with_every_device_live() {
                super::runs_with_every_device_live(ID, Elf);
            }
            #[test]
            fn runs_in_a_co_simulation() {
                super::runs_in_a_co_simulation(ID);
            }
        }
    )*};
}
products!(meb1, mb5, vb4, za1);

#[test]
fn top_favorite_needs_a_tag_on_the_4() {
    top_favorite_needs_a_tag("mb5");
}
#[test]
fn top_favorite_needs_a_tag_on_the_4_pro() {
    top_favorite_needs_a_tag("vb4");
}
