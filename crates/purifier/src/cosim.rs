//! What a co-simulation driver needs from a board (docs/COSIM.md): the
//! runner's `cortexsim-cosim` works on [`CosimBoard`] only. A new board
//! implements the trait and adds its line to [`BOARDS`].

use crate::board::{AfterReset, Board, Options, SLOT_VTOR};
use crate::devices::Ee24;
use crate::elf::Elf;
use cortexsim_core::chip::Family;
use cortexsim_core::mcu::{Mcu, Stop};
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

pub const BOARDS: &[BoardEntry] =
    &[BoardEntry { name: "3h", about: "AC-M6-B01, Air Purifier 3H, STM32F412RE", app_vectors: SLOT_VTOR, open: open_3h }];

/// The chip's side of a power cut: flash keeps what it holds (an erase
/// under way is torn, `Mcu::torn_erase`), SRAM reads 0, bytes on their way
/// into the chip are lost, every peripheral starts over with the power-on
/// flags and the core starts from the vector table at `start`.
pub fn cut_power(mcu: &mut Mcu, start: u32) {
    for q in mcu.sys.p.f4.uart_rx.borrow_mut().iter_mut() {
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

fn range(name: &str, v: i64, lo: i64, hi: i64) -> Result<i64, String> {
    if (lo..=hi).contains(&v) {
        Ok(v)
    } else {
        Err(format!("{name} takes {lo} to {hi}, not {v}"))
    }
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
        &["door_open", "button", "touch", "fan_stalled", "pm1", "pm25", "pm10", "pm_period_ms", "temperature_deci_c", "humidity_permille"]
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
            _ => return Err(format!("no input {name:?}; this board has {}", self.inputs().join(", "))),
        }
        Ok(())
    }
    fn observe(&self) -> Vec<(&'static str, i64)> {
        let f = self.fan.borrow();
        let (o, b, p) = (self.oled.borrow(), self.buzzer.borrow(), self.pms.borrow());
        vec![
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
        ]
    }
    fn describe(&self, addr: u32) -> String {
        Board::describe(self, addr)
    }
}
