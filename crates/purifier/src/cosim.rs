//! What a co-simulation driver needs from a board (docs/COSIM.md): the
//! runner's `cortexsim-cosim` works on [`CosimBoard`] only. A new board
//! implements the trait and adds its line to [`BOARDS`].

use crate::board::{AfterReset, Board, Options, SLOT_VTOR, SYNTHETIC_TAG_UID};
use crate::devices::{Ee24, Ntag, Password};
use crate::elf::Elf;
use crate::product::{Display, Product, ProductBoard, ProductOptions, MB4, MB4A, MB5, MB5A, MEB1, RMB1, VB4, ZA1};
use cortexsim_core::chip::Family;
use cortexsim_core::mcu::{Mcu, Stop};
use cortexsim_core::soc::Context as _;
use std::cell::RefCell;
use std::rc::Rc;

/// The unit at power-on.
pub struct Setup {
    /// Everything loaded into memory, at its load address.
    pub image: Elf,
    /// The vector table the core starts from.
    pub start: u32,
    /// What runs after a system reset.
    pub after_reset: AfterReset,
}

/// A board as a co-simulation sees it. The driver keeps the clock, the
/// serial lines and the errors; the board runs and knows its devices.
pub trait CosimBoard {
    fn mcu(&self) -> &Mcu;
    fn mcu_mut(&mut self) -> &mut Mcu;
    /// Run until virtual time reaches `ns`, or a stop. Resets the firmware
    /// asks for are served inside and end up in [`CosimBoard::resets`].
    fn run_until_ns(&mut self, ns: u64) -> Stop;
    /// The board's serial ports: (number of the USART, its base address).
    fn uarts(&self) -> &'static [(usize, u32)];
    /// The USART the Wi-Fi module is on.
    fn link_uart(&self) -> usize;
    /// Everything USART `n` has sent: (cycle the byte ended, byte).
    fn sent(&self, uart: usize) -> &[(u64, u8)];
    /// Resets so far: (virtual ns, cause).
    fn resets(&self) -> &[(u64, &'static str)];
    /// The reset button (NRST) now.
    fn pin_reset(&mut self);
    /// The supply goes and returns now: [`cut_power`] and the devices that
    /// forget something.
    fn power_cut(&mut self);
    fn eeprom(&self) -> Option<Rc<RefCell<Ee24>>>;
    /// Keys, contacts and sensor values that [`CosimBoard::set_input`] takes.
    fn inputs(&self) -> &'static [&'static str];
    fn set_input(&mut self, name: &str, value: i64) -> Result<(), String>;
    /// What the outputs and devices do: (name, value).
    fn observe(&self) -> Vec<(&'static str, i64)>;
    /// An address with the firmware's symbol, if known.
    fn describe(&self, addr: u32) -> String {
        format!("{addr:#010x}")
    }
}

pub struct BoardEntry {
    pub name: &'static str,
    pub about: &'static str,
    /// Where the application's vector table is when a loader that is not
    /// in the image hands over to it.
    pub app_vectors: u32,
    pub open: fn(Setup) -> Result<Box<dyn CosimBoard>, String>,
}

pub const BOARDS: &[BoardEntry] = &[
    BoardEntry { name: "3h", about: "AC-M6-B01, Air Purifier 3H, STM32F412RE", app_vectors: SLOT_VTOR, open: open_3h },
    BoardEntry { name: "meb1", about: "Air Purifier Elite, STM32F412RE", app_vectors: MEB1.vectors, open: |s| open_product(&MEB1, s) },
    BoardEntry { name: "mb4", about: "Air Purifier 3C, STM32F030C8", app_vectors: MB4.vectors, open: |s| open_product(&MB4, s) },
    BoardEntry { name: "mb4a", about: "Air Purifier 3C, the later board, STM32F030C8", app_vectors: MB4A.vectors, open: |s| open_product(&MB4A, s) },
    BoardEntry { name: "mb5", about: "Air Purifier 4, GD32F303RC", app_vectors: MB5.vectors, open: |s| open_product(&MB5, s) },
    BoardEntry { name: "mb5a", about: "Air Purifier 4, the board with an STM32F412", app_vectors: MB5A.vectors, open: |s| open_product(&MB5A, s) },
    BoardEntry { name: "rmb1", about: "Air Purifier 4 Lite, STM32F030C8", app_vectors: RMB1.vectors, open: |s| open_product(&RMB1, s) },
    BoardEntry { name: "vb4", about: "Air Purifier 4 Pro, GD32F303RC", app_vectors: VB4.vectors, open: |s| open_product(&VB4, s) },
    BoardEntry { name: "za1", about: "Smartmi Air Purifier, GD32F303RE (assumed)", app_vectors: ZA1.vectors, open: |s| open_product(&ZA1, s) },
];

/// The chip's side of a power cut: flash keeps what it holds (an erase
/// under way is torn, `Mcu::torn_erase`), SRAM reads 0, bytes on their way
/// into the chip are lost, every peripheral starts over with the power-on
/// flags and the core starts from the vector table at `start`.
pub fn cut_power(mcu: &mut Mcu, start: u32) {
    for q in mcu.sys.p.st.uart_rx.borrow_mut().iter_mut() {
        q.clear();
    }
    // PORRSTF and PINRSTF; the F4 has BORRSTF next to them.
    let flags = if mcu.chip.family == Family::Stm32F4 { 0x0E00_0000 } else { 0x0C00_0000 };
    mcu.system_reset(flags, None);
    let (base, size) = (mcu.chip.ram_base, mcu.chip.ram_size as usize);
    mcu.load(&vec![0; size], base);
    mcu.halted = false;
    mcu.start_at_vector_table(start);
}

fn open_3h(s: Setup) -> Result<Box<dyn CosimBoard>, String> {
    // The other end of the link is whoever drives the co-simulation.
    let opts = Options { host_step_ms: 0, after_reset: s.after_reset, ..Options::default() };
    Ok(Box::new(Board::from_image(s.image, s.start, opts)?))
}

fn open_product(p: &'static Product, s: Setup) -> Result<Box<dyn CosimBoard>, String> {
    let opts = ProductOptions { host_step_ms: 0, after_reset: s.after_reset, ..ProductOptions::default() };
    Ok(Box::new(ProductBoard::from_image(p, s.image, s.start, opts)?))
}

fn range(name: &str, v: i64, lo: i64, hi: i64) -> Result<i64, String> {
    if (lo..=hi).contains(&v) {
        Ok(v)
    } else {
        Err(format!("{name} takes {lo} to {hi}, not {v}"))
    }
}

/// Put a filter with a tag in, or take it out. The same one comes back with what is
/// written on it.
fn fit_filter(tag: &mut Option<Ntag>, taken_out: &mut Option<Ntag>, fitted: bool) {
    if !fitted {
        *taken_out = tag.take().or(taken_out.take());
    } else if tag.is_none() {
        *tag = Some(taken_out.take().unwrap_or_else(|| Ntag::new(SYNTHETIC_TAG_UID, Password::Any)));
    }
}

/// Page of the tag with the weighted seconds of use, least significant byte first.
const USE_PAGE: usize = 8;

fn set_filter_use(tag: &mut Option<Ntag>, seconds: i64) -> Result<(), String> {
    let seconds = range("filter_used_s", seconds, 0, u32::MAX.into())? as u32;
    let tag = tag.as_mut().ok_or("filter_used_s needs a tag, see filter_tag")?;
    tag.pages[USE_PAGE] = seconds.to_le_bytes();
    Ok(())
}

fn filter_use(tag: &Option<Ntag>) -> Option<(&'static str, i64)> {
    tag.as_ref().map(|t| ("filter_used_s", u32::from_le_bytes(t.pages[USE_PAGE]).into()))
}

impl CosimBoard for Board {
    fn mcu(&self) -> &Mcu {
        &self.mcu
    }
    fn mcu_mut(&mut self) -> &mut Mcu {
        &mut self.mcu
    }
    fn run_until_ns(&mut self, ns: u64) -> Stop {
        Board::run_until_ns(self, ns)
    }
    fn uarts(&self) -> &'static [(usize, u32)] {
        &[(1, 0x4001_1000), (2, 0x4000_4400), (3, 0x4000_4800), (6, 0x4001_1400)]
    }
    fn link_uart(&self) -> usize {
        1
    }
    fn sent(&self, uart: usize) -> &[(u64, u8)] {
        &self.serial[uart]
    }
    fn resets(&self) -> &[(u64, &'static str)] {
        &self.reset_log
    }
    fn pin_reset(&mut self) {
        Board::pin_reset(self)
    }
    fn power_cut(&mut self) {
        cut_power(&mut self.mcu, self.boot_vtor);
        self.ee.borrow_mut().power_cut();
        self.sht.borrow_mut().power_cut();
        self.reset_log.push((self.mcu.ns(), "power"));
    }
    fn eeprom(&self) -> Option<Rc<RefCell<Ee24>>> {
        Some(self.ee.clone())
    }
    fn inputs(&self) -> &'static [&'static str] {
        &["door_open", "button", "touch", "fan_stalled", "pm1", "pm25", "pm10", "pm_period_ms", "temperature_deci_c", "humidity_permille", "filter_tag", "filter_used_s"]
    }
    fn set_input(&mut self, name: &str, v: i64) -> Result<(), String> {
        let on = || range(name, v, 0, 1).map(|v| v == 1);
        match name {
            "door_open" => self.set_door(on()?),
            "button" => self.set_button(on()?),
            "touch" => self.set_touch(on()?),
            "fan_stalled" => self.set_stalled(on()?),
            "pm1" => self.pms.borrow_mut().pm1 = range(name, v, 0, 0xFFFF)? as _,
            "pm25" => self.pms.borrow_mut().pm25 = range(name, v, 0, 0xFFFF)? as _,
            "pm10" => self.pms.borrow_mut().pm10 = range(name, v, 0, 0xFFFF)? as _,
            "pm_period_ms" => self.pms.borrow_mut().period_ms = range(name, v, 0, 3_600_000)? as u64,
            "temperature_deci_c" => self.sht.borrow_mut().temp_deci_c = range(name, v, -450, 1300)? as i32,
            "humidity_permille" => self.sht.borrow_mut().rh_permille = range(name, v, 0, 1000)? as u32,
            "filter_tag" => fit_filter(&mut self.rfid.borrow_mut().tag, &mut self.filter_taken_out, on()?),
            "filter_used_s" => set_filter_use(&mut self.rfid.borrow_mut().tag, v)?,
            _ => return Err(format!("no input {name:?}; this board has {}", self.inputs().join(", "))),
        }
        Ok(())
    }
    fn observe(&self) -> Vec<(&'static str, i64)> {
        let f = self.fan.borrow();
        let (o, b, p) = (self.oled.borrow(), self.buzzer.borrow(), self.pms.borrow());
        let mut v = vec![
            ("fan_clock_hz", f.clock_hz() as i64),
            ("fan_rpm", f.rpm().round() as i64),
            ("fan_runs", f.run_episodes as i64),
            ("fan_fg_pulses", f.fg_pulses as i64),
            ("fan_brake", f.brake_asserted() as i64),
            ("display_on", o.on as i64),
            ("display_contrast", o.contrast as i64),
            ("display_data_bytes", o.data_bytes as i64),
            ("buzzer_hz", if b.toggling() { b.freq_hz().round() as i64 } else { 0 }),
            ("led_pa6_permille", (self.leds[0].borrow().duty() * 1000.0).round() as i64),
            ("led_pa7_permille", (self.leds[1].borrow().duty() * 1000.0).round() as i64),
            ("led_pb0_permille", (self.leds[2].borrow().duty() * 1000.0).round() as i64),
            ("pm_frames_sent", p.frames_sent as i64),
        ];
        v.extend(filter_use(&self.rfid.borrow().tag));
        v
    }
    fn describe(&self, addr: u32) -> String {
        Board::describe(self, addr)
    }
}

const LEDS: [&str; 5] = ["led_0_permille", "led_1_permille", "led_2_permille", "led_3_permille", "led_4_permille"];

impl CosimBoard for ProductBoard {
    fn mcu(&self) -> &Mcu {
        &self.mcu
    }
    fn mcu_mut(&mut self) -> &mut Mcu {
        &mut self.mcu
    }
    fn run_until_ns(&mut self, ns: u64) -> Stop {
        ProductBoard::run_until_ns(self, ns)
    }
    fn uarts(&self) -> &'static [(usize, u32)] {
        match self.mcu.chip.family {
            Family::Stm32F4 => &[(1, 0x4001_1000), (2, 0x4000_4400), (3, 0x4000_4800), (6, 0x4001_1400)],
            Family::Stm32F0 => &[(1, 0x4001_3800), (2, 0x4000_4400)],
            // USART0 to 2, UART3 and 4 in the numbers of the GD32.
            _ => &[(1, 0x4001_3800), (2, 0x4000_4400), (3, 0x4000_4800), (4, 0x4000_4C00), (5, 0x4000_5000)],
        }
    }
    fn link_uart(&self) -> usize {
        self.product.miio
    }
    fn sent(&self, uart: usize) -> &[(u64, u8)] {
        &self.serial[uart]
    }
    fn resets(&self) -> &[(u64, &'static str)] {
        &self.reset_log
    }
    fn pin_reset(&mut self) {
        ProductBoard::pin_reset(self)
    }
    fn power_cut(&mut self) {
        cut_power(&mut self.mcu, self.start);
        self.ee.borrow_mut().power_cut();
        if let Some(d) = &self.sht3x {
            d.borrow_mut().power_cut();
        }
        if let Some(d) = &self.sht4x {
            d.borrow_mut().power_cut();
        }
        if let Some(d) = &self.gas {
            d.borrow_mut().power_cut();
        }
        if let Display::Digits(d) = &self.display {
            d.borrow_mut().power_cut();
        }
        self.reset_log.push((self.mcu.ns(), "power"));
    }
    fn eeprom(&self) -> Option<Rc<RefCell<Ee24>>> {
        Some(self.ee.clone())
    }
    fn inputs(&self) -> &'static [&'static str] {
        macro_rules! list {
            ($($own:literal),*) => {
                &["door_open", "fan_stalled", "pm1", "pm25", "pm10", "pm_index", "pm_flag", "pm_period_ms", $($own),*]
            };
        }
        macro_rules! with {
            ($($own:literal),*) => { list!("temperature_deci_c", "humidity_permille", "filter_tag", "filter_used_s", $($own),*) };
        }
        if self.product.climate.is_none() {
            return list!("key_0", "key_1");
        }
        if self.rfid.is_none() {
            return list!("temperature_deci_c", "humidity_permille", "key_0", "key_1");
        }
        match (self.touch.is_some(), self.lid.is_some()) {
            (true, _) => with!("touch_keys"),
            (_, true) => with!("lid_open", "key_0", "key_1", "key_2"),
            _ => with!("key_0", "key_1"),
        }
    }
    fn set_input(&mut self, name: &str, v: i64) -> Result<(), String> {
        if !self.inputs().contains(&name) {
            return Err(format!("no input {name:?}; this board has {}", self.inputs().join(", ")));
        }
        let on = || range(name, v, 0, 1).map(|v| v == 1);
        let word = || range(name, v, 0, 0xFFFF).map(|v| v as u16);
        match name {
            "door_open" => self.set_guard(on()?),
            "lid_open" => self.set_lid(on()?),
            "key_0" => self.set_key(0, on()?),
            "key_1" => self.set_key(1, on()?),
            "key_2" => self.set_key(2, on()?),
            "touch_keys" => self.set_touch(range(name, v, 0, 15)? as u8),
            "fan_stalled" => {
                let on = on()?;
                self.fan.borrow_mut().set_stalled(self.now_ps(), on);
            }
            "pm1" => self.pms.borrow_mut().pm1 = word()?,
            "pm25" => self.pms.borrow_mut().pm25 = word()?,
            "pm10" => self.pms.borrow_mut().pm10 = word()?,
            "pm_index" => self.pms.borrow_mut().words[0] = word()?,
            "pm_flag" => self.pms.borrow_mut().words[9] = word()?,
            "pm_period_ms" => self.pms.borrow_mut().period_ms = range(name, v, 0, 3_600_000)? as u64,
            "temperature_deci_c" => {
                let t = range(name, v, -450, 1300)? as i32;
                if let Some(d) = &self.sht3x {
                    d.borrow_mut().temp_deci_c = t;
                }
                if let Some(d) = &self.sht4x {
                    d.borrow_mut().temp_deci_c = t;
                }
            }
            "humidity_permille" => {
                let h = range(name, v, 0, 1000)? as u32;
                if let Some(d) = &self.sht3x {
                    d.borrow_mut().rh_permille = h;
                }
                if let Some(d) = &self.sht4x {
                    d.borrow_mut().rh_permille = h;
                }
            }
            "filter_tag" | "filter_used_s" => {
                let tag = &mut self.rfid.as_ref().expect("a board with a reader").borrow_mut().tag;
                if name == "filter_tag" {
                    fit_filter(tag, &mut self.filter_taken_out, on()?);
                } else {
                    set_filter_use(tag, v)?;
                }
            }
            _ => unreachable!("{name} is in the list"),
        }
        Ok(())
    }
    fn observe(&self) -> Vec<(&'static str, i64)> {
        let (f, b) = (self.fan.borrow(), self.buzzer.borrow());
        let mut v = vec![
            ("fan_clock_hz", f.clock_hz() as i64),
            ("fan_rpm", f.rpm().round() as i64),
            ("fan_runs", f.run_episodes as i64),
            ("fan_fg_pulses", f.fg_pulses as i64),
            ("display_on", self.display.on() as i64),
            ("display_data_bytes", self.display.counts().0 as i64),
            ("buzzer_hz", if b.toggling() { b.freq_hz().round() as i64 } else { 0 }),
            ("pm_frames_sent", self.pms.borrow().frames_sent as i64),
        ];
        v.extend(LEDS.into_iter().zip(&self.indicators).map(|(n, l)| (n, (l.borrow().duty() * 1000.0).round() as i64)));
        if let Some(reader) = &self.rfid {
            v.extend(filter_use(&reader.borrow().tag));
        }
        // What charges the air, high is on.
        let outputs: &[(&str, u8, u8)] = match self.product.id {
            "mb5" | "vb4" => &[("ionizer", 2, 13)],
            "meb1" => &[("plasma", 2, 11), ("uv", 1, 3)],
            _ => &[],
        };
        v.extend(outputs.iter().map(|&(name, port, pin)| (name, self.mcu.sys.pin_level(port, pin) as i64)));
        v
    }
    fn describe(&self, addr: u32) -> String {
        ProductBoard::describe(self, addr)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::elf::Segment;

    /// A vector table and a core that spins.
    fn spinning(at: u32) -> Setup {
        let words = [0x2000_1000u32, at + 9, 0xE7FE_E7FE];
        let data = words.iter().flat_map(|w| w.to_le_bytes()).collect();
        let image = Elf { entry: 0, segments: vec![Segment { paddr: at, data }], symbols: vec![], markers: vec![] };
        Setup { image, start: at, after_reset: AfterReset::Boot }
    }

    #[test]
    fn every_board_opens_and_takes_its_inputs() {
        let mut links = vec![];
        for e in BOARDS {
            let mut b = (e.open)(spinning(e.app_vectors)).unwrap();
            assert_eq!(b.run_until_ns(1_000_000), Stop::Reached, "{}", e.name);
            links.push((e.name, b.link_uart()));
            assert!(b.uarts().iter().any(|u| u.0 == b.link_uart()));
            for u in b.uarts() {
                assert!(b.mcu().chip.periphs.iter().any(|p| p.base == u.1), "{} {u:x?}", e.name);
            }
            for i in b.inputs() {
                b.set_input(i, 1).unwrap_or_else(|x| panic!("{}: {x}", e.name));
                assert!(b.set_input(i, -1000).is_err(), "{} {i}", e.name);
            }
            assert!(b.set_input("nothing", 1).is_err());
            assert!(!b.observe().is_empty());
            b.power_cut();
            b.pin_reset();
            assert_eq!(b.run_until_ns(3_000_000), Stop::Reached, "{}", e.name);
            assert_eq!(b.resets().iter().map(|r| r.1).collect::<Vec<_>>(), ["power", "NRST"]);
        }
        assert_eq!(links, [("3h", 1), ("meb1", 1), ("mb4", 1), ("mb4a", 1), ("mb5", 1), ("mb5a", 1), ("rmb1", 2), ("vb4", 4), ("za1", 2)]);
    }

    #[test]
    fn a_power_cut_clears_the_flags_of_earlier_resets() {
        for e in BOARDS {
            let mut b = (e.open)(spinning(e.app_vectors)).unwrap();
            let csr = if b.mcu().chip.family == Family::Stm32F4 { 0x4002_3874 } else { 0x4002_1024 };
            let watchdog = |b: &dyn CosimBoard| {
                let sys = &b.mcu().sys;
                sys.p.probe_read(sys, csr, 4) >> 29 & 1
            };
            b.mcu_mut().system_reset(1 << 29, None);
            assert_eq!(watchdog(&*b), 1, "{}: nobody cleared it", e.name);
            b.power_cut();
            assert_eq!(watchdog(&*b), 0, "{}", e.name);
        }
    }

    #[test]
    fn a_filter_goes_in_and_out() {
        for e in BOARDS.iter().filter(|e| ["3h", "meb1", "mb5", "vb4", "za1"].contains(&e.name)) {
            let mut b = (e.open)(spinning(e.app_vectors)).unwrap();
            let used = |b: &dyn CosimBoard| b.observe().iter().find(|v| v.0 == "filter_used_s").map(|v| v.1);
            assert_eq!(used(&*b), None, "{}: no tag at first", e.name);
            assert!(b.set_input("filter_used_s", 5).is_err());
            b.set_input("filter_tag", 1).unwrap();
            assert_eq!(used(&*b), Some(0));
            b.set_input("filter_used_s", 0x0102_0304).unwrap();
            // Out and in again: the same filter. In twice changes nothing.
            for fitted in [0, 0, 1, 1] {
                b.set_input("filter_tag", fitted).unwrap();
                assert_eq!(used(&*b), (fitted == 1).then_some(0x0102_0304), "{}", e.name);
            }
            let outputs: Vec<_> = b.observe().iter().map(|v| v.0).filter(|n| ["ionizer", "plasma", "uv"].contains(n)).collect();
            let expected: &[&str] = match e.name {
                "mb5" | "vb4" => &["ionizer"],
                "meb1" => &["plasma", "uv"],
                _ => &[],
            };
            assert_eq!(outputs, expected, "{}", e.name);
        }
    }

    #[test]
    fn a_loader_in_the_image_is_not_overwritten() {
        for p in [&MEB1, &ZA1] {
            let b = open_product(p, spinning(0x0800_0000)).unwrap();
            assert_eq!(b.mcu().sys.strict_errors(), 0);
            let mut b = b;
            use cortexsim_core::cpu::Memory;
            assert_eq!(b.mcu_mut().mem.read32(0x0800_0004), 0x0800_0009);
        }
    }
}
