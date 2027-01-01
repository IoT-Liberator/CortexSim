//! The boards of the other purifiers: Elite (meb1), 4 (mb5 and mb5a), 4 Pro
//! (vb4) and Smartmi (za1). One [`Product`] table each says which chip,
//! pins and buses it has; [`ProductBoard`] wires the device models to them
//! and runs, as [`crate::board::Board`] does for the 3H.
//!
//! The wiring is not checked on a real board. docs/BOARDS.md lists what is
//! weak or unknown.
//!
//! Peripheral names are the STM32 ones the firmware uses: USART1, I2C1 and
//! TIM2 are USART0, I2C0 and TIMER1 of the GD32.

use crate::board::{wave_words, AfterReset, Trace, SYNTHETIC_TAG_UID};
use crate::devices::fan::{Fan, FanParams};
use crate::devices::led_digits::Wires;
use crate::devices::switch::Switch;
use crate::devices::{
    clrc663, touch_keys, Chime, Clrc663, Device, Ee24, Io, LedDigits, Ntag, Password, Pms, PwmOut, Sgp30, Sht3x, Sht4x, Ssd1320, Ssd1327, TouchKeys, UartFeed,
};
use crate::elf::{Elf, Segment};
use crate::miio::MiioHost;
use cortexsim_core::chip::{ChipDesc, Model, GD32F303RC, GD32F303RE, STM32F030C8, STM32F412RE};
use cortexsim_core::f0;
use cortexsim_core::f4::rcc::{CSR_IWDGRSTF, CSR_PINRSTF, CSR_SFTRSTF};
use cortexsim_core::mcu::{Mcu, Stop};
use cortexsim_core::st;
use cortexsim_core::system::System;
use std::cell::RefCell;
use std::rc::Rc;

/// (port, pin): port 0 is A.
pub type Pin = (u8, u8);
const A: u8 = 0;
const B: u8 = 1;
const C: u8 = 2;
const D: u8 = 3;
/// No such line.
const NONE: Pin = (0xFF, 0xFF);
const OLED_CS: Pin = (B, 12);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Climate {
    /// One-shot, SHT4x commands.
    Sht4x,
    /// Periodic, SHT3x commands.
    Sht3x,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Panel {
    /// On SPI2 with the chip select PB12.
    Ssd1327 { dc: Pin, reset: Pin },
    Ssd1320 { dc: Pin, reset: Pin },
    Digits(Wires),
}

impl Panel {
    /// Every pin it takes.
    pub fn pins(&self) -> Vec<Pin> {
        match *self {
            Panel::Ssd1327 { dc, reset } | Panel::Ssd1320 { dc, reset } => vec![OLED_CS, (B, 13), (B, 15), dc, reset],
            Panel::Digits(w) => w.pins(),
        }
    }
}

/// How the layout of a controller transfer file wraps the program.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Transfer {
    /// CRC of the program and its length, the program, CRC of all.
    Header,
    /// The same with everything ahead of the last CRC written to the flash:
    /// the length counts the 8 header bytes too, and zeros fill the gap up
    /// to the vectors.
    Slot,
    /// The program padded to this many bytes, a byte sum and a byte XOR of
    /// it, CRC of all.
    Padded(usize),
}

#[derive(Debug)]
pub struct Product {
    /// Model suffix: `meb1`, `mb5` and so on.
    pub id: &'static str,
    pub name: &'static str,
    pub chip: &'static ChipDesc,
    /// Where the program of a transfer file goes.
    pub load: u32,
    /// The application's vector table.
    pub vectors: u32,
    pub transfer: Transfer,
    /// Crystal, where the firmware uses one (0: none known).
    pub hse_hz: u32,
    /// UARTs by number: MIIO link, particle sensor, gesture sensor.
    pub miio: usize,
    pub particles: usize,
    pub gestures: Option<usize>,
    /// I2C buses: EEPROM and tag reader; climate (gas, touch keys).
    pub storage: usize,
    pub climate_bus: usize,
    pub climate: Option<Climate>,
    pub gas: bool,
    /// Interrupt line of the touch key controller.
    pub touch: Option<Pin>,
    pub panel: Panel,
    /// Reset of the tag reader (`NONE`: the board has no reader).
    pub reader_reset: Pin,
    pub fan_clock: Pin,
    pub fan_fg: Pin,
    /// Brake input of the fan, low while braking (`NONE`: not known).
    pub fan_brake: Pin,
    /// Contacts: high while open.
    pub guard: Pin,
    pub lid: Option<Pin>,
    /// Keys in the order of their IDs, on the 3C and 4 Lite the power key
    /// first: (pin, level while pressed).
    pub keys: &'static [(Pin, bool)],
    /// Particle sensor control: low on the simulator firmware, its
    /// effect on the sensor is not known (`NONE`: no such line).
    pub particle_control: Pin,
    pub buzzer: Pin,
    /// Line whose pulse starts a note of the buzzer (`NONE`: the tone alone
    /// sounds). Low on the simulator firmware, which has no sound.
    pub strike: Pin,
    /// The controller takes the country code without the word ahead of it.
    pub bare_country: bool,
    pub indicators: &'static [Pin],
    /// Text at 0x20 that marks the EEPROM as this family's.
    pub eeprom_marker: Option<&'static [u8]>,
    /// Inputs held at a level: lines whose other end is not known and that
    /// keep the program from running normally at the other level.
    pub held: &'static [(Pin, bool)],
}

const FAMILY_4: Option<&[u8]> = Some(b"smartmi_air_va2\0");

pub static MEB1: Product = Product {
    id: "meb1",
    name: "Air Purifier Elite",
    chip: &STM32F412RE,
    load: 0x0800_8000,
    vectors: 0x0800_8000,
    transfer: Transfer::Header,
    hse_hz: 0,
    miio: 1,
    particles: 2,
    gestures: None,
    storage: 1,
    climate_bus: 3,
    climate: Some(Climate::Sht4x),
    gas: false,
    touch: Some((A, 10)),
    panel: Panel::Ssd1327 { dc: (C, 6), reset: (B, 14) },
    reader_reset: (C, 12),
    fan_clock: (B, 5),
    fan_fg: (B, 4),
    fan_brake: NONE,
    guard: (A, 5),
    lid: None,
    keys: &[],
    particle_control: (A, 0),
    buzzer: (A, 7),
    strike: (A, 1),
    bare_country: false,
    // Air quality, then the backlight pair.
    indicators: &[(A, 9), (C, 7), (C, 8), (A, 15), (B, 10)],
    eeprom_marker: None,
    held: &[],
};

pub static MB5: Product = Product {
    id: "mb5",
    name: "Air Purifier 4",
    chip: &GD32F303RC,
    load: 0x0800_8000,
    vectors: 0x0800_8000,
    transfer: Transfer::Padded(227_324),
    hse_hz: 16_000_000,
    miio: 1,
    particles: 4,
    gestures: None,
    storage: 1,
    climate_bus: 1,
    climate: Some(Climate::Sht4x),
    gas: false,
    touch: None,
    panel: Panel::Ssd1327 { dc: (B, 14), reset: (C, 6) },
    reader_reset: (B, 8),
    fan_clock: (A, 1),
    fan_fg: (A, 0),
    fan_brake: NONE,
    guard: (B, 4),
    lid: Some((D, 2)),
    keys: &[((B, 10), false), ((B, 11), false), ((C, 12), false)],
    particle_control: (A, 15),
    buzzer: (C, 8),
    strike: NONE,
    bare_country: false,
    indicators: &[(A, 6), (A, 7), (B, 0)],
    eeprom_marker: FAMILY_4,
    held: &[],
};

/// The other controller board of the 4: the chip and flash layout of the 3H
/// with the pins of the `mb5`, but for the particle sensor and one key.
pub static MB5A: Product = Product {
    id: "mb5a",
    name: "Air Purifier 4 (mb5a)",
    chip: &STM32F412RE,
    load: 0x0800_C000,
    vectors: 0x0800_C200,
    transfer: Transfer::Slot,
    hse_hz: 16_000_000,
    miio: 1,
    particles: 3,
    gestures: None,
    storage: 1,
    climate_bus: 1,
    climate: Some(Climate::Sht4x),
    gas: false,
    touch: None,
    panel: Panel::Ssd1327 { dc: (B, 14), reset: (C, 6) },
    reader_reset: (B, 8),
    fan_clock: (A, 1),
    fan_fg: (A, 0),
    fan_brake: NONE,
    guard: (B, 4),
    lid: Some((D, 2)),
    keys: &[((B, 10), false), ((C, 9), false), ((C, 12), false)],
    particle_control: (A, 15),
    buzzer: (C, 8),
    strike: NONE,
    bare_country: false,
    indicators: &[(A, 6), (A, 7), (B, 0)],
    eeprom_marker: FAMILY_4,
    held: &[],
};

pub static VB4: Product = Product {
    id: "vb4",
    name: "Air Purifier 4 Pro",
    chip: &GD32F303RC,
    load: 0x0800_8000,
    vectors: 0x0800_8000,
    transfer: Transfer::Padded(227_324),
    hse_hz: 0,
    miio: 4,
    particles: 2,
    gestures: None,
    storage: 2,
    climate_bus: 2,
    climate: Some(Climate::Sht4x),
    gas: false,
    touch: None,
    panel: Panel::Ssd1327 { dc: (C, 6), reset: (C, 7) },
    reader_reset: (B, 2),
    fan_clock: (B, 8),
    fan_fg: (B, 9),
    fan_brake: NONE,
    guard: (C, 4),
    lid: Some((A, 5)),
    keys: &[((B, 7), false), ((B, 6), false), ((B, 0), false)],
    particle_control: (A, 1),
    buzzer: (C, 9),
    strike: NONE,
    bare_country: false,
    indicators: &[(A, 9), (A, 10), (A, 11)],
    eeprom_marker: FAMILY_4,
    held: &[],
};

pub static ZA1: Product = Product {
    id: "za1",
    name: "Smartmi Air Purifier",
    chip: &GD32F303RE,
    load: 0x0800_2000,
    vectors: 0x0800_2000,
    transfer: Transfer::Padded(236_689),
    hse_hz: 0,
    miio: 2,
    particles: 4,
    gestures: Some(1),
    storage: 1,
    climate_bus: 2,
    climate: Some(Climate::Sht3x),
    gas: true,
    touch: None,
    panel: Panel::Ssd1320 { dc: (B, 14), reset: (C, 6) },
    reader_reset: (B, 8),
    fan_clock: (A, 1),
    fan_fg: (A, 0),
    fan_brake: NONE,
    guard: (B, 4),
    lid: None,
    keys: &[((C, 7), true), ((C, 15), false)],
    particle_control: (A, 15),
    buzzer: (C, 8),
    strike: NONE,
    bare_country: false,
    indicators: &[(A, 6), (A, 7), (B, 0), (B, 1)],
    eeprom_marker: None,
    held: &[],
};

/// The 3C: digits instead of a picture, neither tag reader nor climate
/// sensor.
pub static MB4: Product = Product {
    id: "mb4",
    name: "Air Purifier 3C",
    chip: &STM32F030C8,
    load: 0x0800_2000,
    vectors: 0x0800_2000,
    transfer: Transfer::Padded(56_316),
    hse_hz: 0,
    miio: 1,
    particles: 2,
    gestures: None,
    storage: 2,
    climate_bus: 2,
    climate: None,
    gas: false,
    touch: None,
    panel: Panel::Digits(Wires::Two { clock: (B, 8), data: (B, 9) }),
    reader_reset: NONE,
    fan_clock: (B, 0),
    fan_fg: (A, 5),
    fan_brake: (B, 2),
    guard: (B, 12),
    lid: None,
    keys: &[((B, 14), false), ((B, 13), false)],
    particle_control: (A, 8),
    buzzer: (A, 7),
    strike: NONE,
    bare_country: false,
    indicators: &[],
    eeprom_marker: None,
    held: &[],
};

/// The later 3C: the pins of the `mb4` with the two keys exchanged.
pub static MB4A: Product = Product {
    id: "mb4a",
    name: "Air Purifier 3C (mb4a)",
    chip: &STM32F030C8,
    load: 0x0800_2000,
    vectors: 0x0800_2000,
    transfer: Transfer::Padded(56_316),
    hse_hz: 0,
    miio: 1,
    particles: 2,
    gestures: None,
    storage: 2,
    climate_bus: 2,
    climate: None,
    gas: false,
    touch: None,
    panel: Panel::Digits(Wires::Two { clock: (B, 8), data: (B, 9) }),
    reader_reset: NONE,
    fan_clock: (B, 0),
    fan_fg: (A, 5),
    fan_brake: (B, 2),
    guard: (B, 12),
    lid: None,
    keys: &[((B, 13), false), ((B, 14), false)],
    particle_control: (A, 8),
    buzzer: (A, 7),
    strike: NONE,
    bare_country: true,
    indicators: &[],
    eeprom_marker: None,
    held: &[],
};

/// The 4 Lite.
pub static RMB1: Product = Product {
    id: "rmb1",
    name: "Air Purifier 4 Lite",
    chip: &STM32F030C8,
    load: 0x0800_2000,
    vectors: 0x0800_2000,
    transfer: Transfer::Padded(56_316),
    hse_hz: 0,
    miio: 2,
    particles: 1,
    gestures: None,
    storage: 1,
    climate_bus: 2,
    climate: Some(Climate::Sht4x),
    gas: false,
    touch: None,
    panel: Panel::Digits(Wires::Three { strobe: (B, 10), clock: (B, 7), data: (B, 11) }),
    reader_reset: NONE,
    fan_clock: (A, 4),
    fan_fg: (A, 6),
    fan_brake: NONE,
    guard: (B, 4),
    lid: None,
    keys: &[((B, 14), false), ((B, 15), false)],
    particle_control: NONE,
    buzzer: (B, 1),
    strike: NONE,
    bare_country: false,
    indicators: &[],
    eeprom_marker: None,
    // Low at power-on starts the factory test.
    held: &[((A, 11), true)],
};

pub static PRODUCTS: [&Product; 8] = [&MEB1, &MB4, &MB4A, &MB5, &MB5A, &RMB1, &VB4, &ZA1];

/// CRC-32 with the reflected polynomial 0xEDB88320, initial value 0 and no
/// final inversion.
fn crc(data: &[u8]) -> u32 {
    data.iter().fold(0, |c, &b| (0..8).fold(c ^ u32::from(b), |c, _| if c & 1 != 0 { c >> 1 ^ 0xEDB8_8320 } else { c >> 1 }))
}

fn word(b: &[u8], at: usize) -> u32 {
    u32::from_le_bytes([b[at], b[at + 1], b[at + 2], b[at + 3]])
}

/// Number of an I2C bus, its SCL and its SDA.
type BusPins = (usize, Pin, Pin);

impl Product {
    /// The I2C buses whose pins are known, all pulled up on the board.
    fn i2c_pins(&self) -> &'static [BusPins] {
        match self.id {
            "meb1" => &[(1, (B, 8), (B, 9)), (3, (A, 8), (C, 9))],
            "mb5" | "mb5a" => &[(1, (B, 6), (B, 7))],
            "vb4" => &[(2, (B, 10), (B, 11))],
            "za1" => &[(1, (B, 6), (B, 7)), (2, (B, 10), (B, 11))],
            _ => &[],
        }
    }

    pub fn by_id(id: &str) -> Option<&'static Product> {
        PRODUCTS.into_iter().find(|p| p.id == id)
    }

    /// The program in a transfer file, once its checksums hold.
    pub fn payload<'a>(&self, file: &'a [u8]) -> Result<&'a [u8], String> {
        let end = file.len().checked_sub(4).filter(|&e| e >= 16).ok_or("transfer too short")?;
        if word(file, end) != crc(&file[..end]) {
            return Err("transfer checksum".into());
        }
        let program = match self.transfer {
            Transfer::Header => {
                let p = &file[8..end];
                (word(file, 4) as usize == p.len() && word(file, 0) == crc(p)).then_some(p)
            }
            Transfer::Slot => (word(file, 4) as usize == end && word(file, 0) == crc(&file[8..end])).then_some(&file[..end]),
            Transfer::Padded(n) => file.get(..n).filter(|p| {
                let (sum, xor) = p.iter().fold((0u8, 0u8), |(s, x), &b| (s.wrapping_add(b), x ^ b));
                end == n + 2 && file[n..end] == [sum, xor]
            }),
        };
        program.ok_or_else(|| "program length or checksum".into())
    }

    /// Base address of a UART by its number.
    fn uart_base(&self, index: usize) -> u32 {
        let found = self.chip.periphs.iter().find(|d| matches!(d.model, Model::St(st::Block::Usart { index: i }) | Model::F0(f0::Kind::Usart { index: i }) if i as usize == index));
        found.expect("a UART of the chip").base
    }
}

pub struct ProductOptions {
    /// The host answers in chunks of this many ms (0: no host).
    pub host_step_ms: u64,
    /// Particle sensor frame period (0: only what a test sends).
    pub pms_period_ms: u64,
    /// The control line puts the particle sensor to sleep while low, also
    /// from power-on until it is raised for the first time. Off
    /// by default: the simulator firmware never raises the line.
    pub pms_control: bool,
    /// EEPROM contents at power-on (None: erased, with the family marker
    /// where the product has one).
    pub eeprom: Option<Vec<u8>>,
    pub fan: FanParams,
    pub after_reset: AfterReset,
    /// Whether the board has a tag reader, and a tag in its field.
    pub reader: bool,
    pub filter_tag: bool,
}

impl Default for ProductOptions {
    fn default() -> Self {
        ProductOptions {
            host_step_ms: 20,
            pms_period_ms: 1000,
            pms_control: false,
            eeprom: None,
            // Tach rate equal to the clock and 15 pulses a turn, both
            // assumed; the inertia is the 3H profile's placeholder.
            fan: FanParams::bench_3h(),
            after_reset: AfterReset::Halt,
            reader: true,
            filter_tag: false,
        }
    }
}

/// The display of a board.
#[derive(Clone)]
pub enum Display {
    Ssd1327(Rc<RefCell<Ssd1327>>),
    Ssd1320(Rc<RefCell<Ssd1320>>),
    Digits(Rc<RefCell<LedDigits>>),
}

impl Display {
    /// (data bytes, unknown commands, bytes ignored while deselected).
    pub fn counts(&self) -> (u64, u64, u64) {
        match self {
            Display::Ssd1327(d) => { let d = d.borrow(); (d.data_bytes, d.unknown_commands, d.ignored_bytes) }
            Display::Ssd1320(d) => { let d = d.borrow(); (d.data_bytes, d.unknown_commands, d.ignored_bytes) }
            Display::Digits(d) => { let d = d.borrow(); (d.data_bytes, d.unknown_commands, d.ignored_bytes) }
        }
    }
    pub fn on(&self) -> bool {
        match self {
            Display::Ssd1327(d) => d.borrow().on,
            Display::Ssd1320(d) => d.borrow().on,
            Display::Digits(d) => d.borrow().on,
        }
    }
    /// What is in the display RAM: a 128x96 picture in 8-bit gray, or the
    /// segments of the digits.
    pub fn frame(&self) -> Vec<u8> {
        match self {
            Display::Ssd1327(d) => d.borrow().ram_frame(96),
            Display::Ssd1320(d) => d.borrow().ram_frame(16, 96),
            Display::Digits(d) => d.borrow().ram.to_vec(),
        }
    }
}

pub struct ProductBoard {
    pub product: &'static Product,
    pub mcu: Mcu,
    pub elf: Elf,
    pub host: MiioHost,
    /// The climate sensor, whichever the product has.
    pub sht3x: Option<Rc<RefCell<Sht3x>>>,
    pub sht4x: Option<Rc<RefCell<Sht4x>>>,
    pub gas: Option<Rc<RefCell<Sgp30>>>,
    pub ee: Rc<RefCell<Ee24>>,
    pub rfid: Option<Rc<RefCell<Clrc663>>>,
    /// The filter's tag while the filter is out (`cosim`).
    pub filter_taken_out: Option<Ntag>,
    pub touch: Option<Rc<RefCell<TouchKeys>>>,
    pub gestures: Option<Rc<RefCell<UartFeed>>>,
    pub display: Display,
    pub fan: Rc<RefCell<Fan>>,
    pub pms: Rc<RefCell<Pms>>,
    pub guard: Rc<RefCell<Switch>>,
    pub lid: Option<Rc<RefCell<Switch>>>,
    pub keys: Vec<Rc<RefCell<Switch>>>,
    pub buzzer: Rc<RefCell<PwmOut>>,
    /// The buzzer's notes, on the boards that strike them.
    pub chime: Option<Rc<RefCell<Chime>>>,
    pub indicators: Vec<Rc<RefCell<PwmOut>>>,
    /// Every pin/time-driven device, in the order they are served.
    pub devices: Vec<Rc<RefCell<dyn Device>>>,
    pub opts: ProductOptions,
    /// Where the core starts at power-on and after a reset with
    /// [`AfterReset::Boot`].
    pub start: u32,
    /// System resets: (virtual ns, cause).
    pub reset_log: Vec<(u64, &'static str)>,
    /// Bytes each UART sent (index 1..=6), with their cycle.
    pub serial: [Vec<(u64, u8)>; 7],
    pub trace: Trace,
    next_pump_ms: u64,
    host_rx: Vec<u8>,
}

/// Hand what the chip sent and drove since the last time to the devices.
fn deliver(sys: &System, link: usize, devices: &[Rc<RefCell<dyn Device>>], serial: &mut [Vec<(u64, u8)>; 7], trace: &mut Trace, host_rx: &mut Vec<u8>) {
    let hub = &sys.p.st;
    let io = Io::new(sys);
    let sent: Vec<_> = hub.uart_tx.borrow_mut().iter_mut().enumerate().flat_map(|(p, v)| v.drain(..).map(move |b| (p, b))).collect();
    for (port, b) in sent {
        trace.add(&[port as u64, b.cycle, b.byte as u64]);
        serial[port].push((b.cycle, b.byte));
        if port == link {
            host_rx.push(b.byte);
        }
        for d in devices {
            d.borrow_mut().uart(&io, port, b.byte, b.cycle);
        }
    }
    let pins: Vec<_> = sys.p.soc.pin_events.borrow_mut().drain(..).collect();
    let waves: Vec<_> = sys.p.soc.wave_events.borrow_mut().drain(..).collect();
    for e in &pins {
        trace.add(&[0x100 | e.port as u64, e.cycle, e.pin as u64, e.level as u64]);
        for d in devices {
            d.borrow_mut().pin(&io, e);
        }
    }
    for e in &waves {
        trace.add(&wave_words(e));
        for d in devices {
            d.borrow_mut().wave(&io, e);
        }
    }
}

/// The flag of a reset request: the independent watchdog has another name on
/// the GD32.
fn cause_flag(why: &str) -> u32 {
    match why {
        "IWDG" | "FWDGT" => CSR_IWDGRSTF,
        _ => CSR_SFTRSTF,
    }
}

impl ProductBoard {
    /// An application ELF, started from its vector table.
    pub fn new(product: &'static Product, elf_bytes: &[u8], opts: ProductOptions) -> Result<Self, String> {
        Self::build(product, Elf::parse(elf_bytes)?, product.vectors, opts)
    }

    /// The bare program, placed where the loader puts it. No symbols.
    pub fn from_payload(product: &'static Product, program: &[u8], opts: ProductOptions) -> Result<Self, String> {
        let elf = Elf { entry: 0, segments: vec![Segment { paddr: product.load, data: program.to_vec() }], symbols: Vec::new(), markers: Vec::new() };
        Self::build(product, elf, product.vectors, opts)
    }

    /// The program of a transfer file, once its checksums hold.
    pub fn from_transfer(product: &'static Product, file: &[u8], opts: ProductOptions) -> Result<Self, String> {
        Self::from_payload(product, product.payload(file)?, opts)
    }

    /// An image put together by the caller, started from the vector table
    /// at `start`.
    pub fn from_image(product: &'static Product, elf: Elf, start: u32, opts: ProductOptions) -> Result<Self, String> {
        Self::build(product, elf, start, opts)
    }

    fn build(p: &'static Product, elf: Elf, start: u32, opts: ProductOptions) -> Result<Self, String> {
        let chip = p.chip;
        let mut mcu = Mcu::new(chip);
        // The vector table a boot loader leaves at the start of the flash:
        // a null pointer reads it through the boot alias. Made up here (a
        // stack in the RAM, a reset handler that loops).
        // Not where the image has something of its own there.
        if elf.segments.iter().all(|s| s.paddr >= p.load) {
            for (o, v) in [(0, chip.ram_base + 0x1000), (4, chip.flash_base + 0x101), (0x100, 0xE7FE_E7FE)] {
                mcu.load(&v.to_le_bytes(), chip.flash_base + o);
            }
        }
        for s in &elf.segments {
            let within = |base: u32, size: u32| s.paddr.wrapping_sub(base) as usize + s.data.len() <= size as usize;
            if !within(chip.flash_base, chip.flash_size) && !within(chip.ram_base, chip.ram_size) {
                return Err(format!("{:#010x}+{:#x} is outside the flash and the RAM of the {}", s.paddr, s.data.len(), chip.name));
            }
            mcu.load(&s.data, s.paddr);
        }
        let sys = mcu.sys.clone();
        let hub = &sys.p.st;
        hub.hse_hz.set(p.hse_hz);

        let mut memory = Ee24::new();
        if let Some(m) = p.eeprom_marker {
            memory.memory[0x20..0x20 + m.len()].copy_from_slice(m);
        }
        if let Some(img) = &opts.eeprom {
            memory.load(img);
        }
        let ee = Rc::new(RefCell::new(memory));
        let rfid = (opts.reader && p.reader_reset != NONE).then(|| Rc::new(RefCell::new(Clrc663::new(p.reader_reset))));
        if let (Some(r), true) = (&rfid, opts.filter_tag) {
            r.borrow_mut().tag = Some(Ntag::new(SYNTHETIC_TAG_UID, Password::Any));
        }
        let sht3x = (p.climate == Some(Climate::Sht3x)).then(|| Rc::new(RefCell::new(Sht3x::new())));
        let sht4x = (p.climate == Some(Climate::Sht4x)).then(|| Rc::new(RefCell::new(Sht4x::new())));
        let gas = p.gas.then(|| Rc::new(RefCell::new(Sgp30::new())));
        let touch = p.touch.map(|irq| Rc::new(RefCell::new(TouchKeys::new(irq))));
        {
            let mut i2c = sys.p.soc.i2c_devs.borrow_mut();
            i2c[p.storage].push((0x50, ee.clone()));
            if let Some(d) = &rfid {
                i2c[p.storage].push((clrc663::ADDRESS, d.clone()));
            }
            let bus = &mut i2c[p.climate_bus];
            if let Some(d) = &sht3x {
                bus.push((0x44, d.clone()));
            }
            if let Some(d) = &sht4x {
                bus.push((0x44, d.clone()));
            }
            if let Some(d) = &gas {
                bus.push((0x58, d.clone()));
            }
            if let Some(d) = &touch {
                bus.push((touch_keys::ADDRESS, d.clone()));
            }
        }
        for &(bus, scl, sda) in p.i2c_pins() {
            hub.i2c_wire(&sys, bus, scl, sda);
        }
        let display = match p.panel {
            Panel::Ssd1327 { dc, reset } => {
                let d = Rc::new(RefCell::new(Ssd1327::new(OLED_CS, dc, reset)));
                sys.p.soc.spi_devs.borrow_mut()[2] = Some(d.clone());
                Display::Ssd1327(d)
            }
            Panel::Ssd1320 { dc, reset } => {
                let d = Rc::new(RefCell::new(Ssd1320::new(OLED_CS, dc, reset)));
                sys.p.soc.spi_devs.borrow_mut()[2] = Some(d.clone());
                Display::Ssd1320(d)
            }
            Panel::Digits(wires) => Display::Digits(Rc::new(RefCell::new(LedDigits::new(wires)))),
        };

        let fan = Rc::new(RefCell::new(Fan::new(opts.fan, p.fan_clock, p.fan_fg, p.fan_brake)));
        let switch = |pin: Pin, high: bool| Rc::new(RefCell::new(Switch::new(pin.0, pin.1, high)));
        let guard = switch(p.guard, true);
        let lid = p.lid.map(|l| switch(l, true));
        let keys: Vec<_> = p.keys.iter().map(|&(pin, high)| switch(pin, high)).collect();
        // At rest: closed, released, no touch, tach low.
        {
            let io = Io::new(&sys);
            for s in [&guard].into_iter().chain(&lid).chain(&keys) {
                s.borrow_mut().apply(&io, false);
            }
            if let Some(t) = p.touch {
                io.drive(t.0, t.1, Some(true));
            }
            io.drive(p.fan_fg.0, p.fan_fg.1, Some(false));
            for &(pin, level) in p.held {
                io.drive(pin.0, pin.1, Some(level));
            }
        }
        sys.p.soc.pin_events.borrow_mut().clear();

        let set = if opts.pms_control { p.particle_control } else { NONE };
        let pms = Rc::new(RefCell::new(Pms::new(p.particles, p.uart_base(p.particles), set)));
        {
            let mut s = pms.borrow_mut();
            s.header = 0x44;
            s.period_ms = opts.pms_period_ms;
            if set != NONE {
                s.start_asleep();
            }
        }
        let gestures = p.gestures.map(|u| Rc::new(RefCell::new(UartFeed::new(u, p.uart_base(u), 9600))));
        let output = |pin: Pin| Rc::new(RefCell::new(PwmOut::new(pin.0, pin.1)));
        let buzzer = output(p.buzzer);
        let chime = (p.strike != NONE).then(|| Rc::new(RefCell::new(Chime::new(p.buzzer, p.strike))));
        let indicators: Vec<_> = p.indicators.iter().map(|&i| output(i)).collect();

        let mut devices: Vec<Rc<RefCell<dyn Device>>> = vec![fan.clone(), guard.clone()];
        devices.extend(lid.iter().chain(&keys).map(|s| s.clone() as _));
        devices.push(pms.clone());
        match &display {
            Display::Ssd1327(d) => devices.push(d.clone()),
            Display::Ssd1320(d) => devices.push(d.clone()),
            Display::Digits(d) => devices.push(d.clone()),
        }
        devices.extend(touch.iter().map(|d| d.clone() as _));
        devices.extend(gestures.iter().map(|d| d.clone() as _));
        devices.push(buzzer.clone());
        devices.extend(chime.iter().map(|d| d.clone() as _));
        devices.extend(indicators.iter().map(|d| d.clone() as _));

        mcu.start_at_vector_table(start);
        let mut host = MiioHost::new();
        host.bare_country = p.bare_country;
        Ok(ProductBoard {
            product: p,
            mcu,
            elf,
            host,
            sht3x,
            sht4x,
            gas,
            ee,
            rfid,
            filter_taken_out: None,
            touch,
            gestures,
            display,
            fan,
            pms,
            guard,
            lid,
            keys,
            buzzer,
            chime,
            indicators,
            devices,
            start,
            reset_log: Vec::new(),
            serial: Default::default(),
            trace: Trace::new(),
            next_pump_ms: opts.host_step_ms,
            opts,
            host_rx: Vec::new(),
        })
    }

    pub fn now_ms(&self) -> u64 {
        self.mcu.ns() / 1_000_000
    }
    /// Virtual time now (ps).
    pub fn now_ps(&self) -> u64 {
        self.mcu.sys.p.soc.ps(self.mcu.now())
    }

    /// Open (true) or close the filter door.
    pub fn set_guard(&mut self, open: bool) {
        self.guard.borrow_mut().set_at(self.now_ps(), open);
    }
    /// Open (true) or close the upper lid (4 and 4 Pro).
    pub fn set_lid(&mut self, open: bool) {
        self.lid.as_ref().expect("a board with a lid contact").borrow_mut().set_at(self.now_ps(), open);
    }
    /// Press (true) or release key `id` (not on the Elite: `set_touch`).
    pub fn set_key(&mut self, id: usize, pressed: bool) {
        self.keys[id].borrow_mut().set_at(self.now_ps(), pressed);
    }
    /// The touched keys of the Elite, a bit each.
    pub fn set_touch(&mut self, keys: u8) {
        self.touch.as_ref().expect("a board with touch keys").borrow_mut().set_at(self.now_ps(), keys);
    }
    /// A gesture packet of the Smartmi's sensor.
    pub fn gesture(&mut self, packet: &[u8]) {
        self.gestures.as_ref().expect("a board with a gesture sensor").borrow_mut().send(self.now_ps(), packet);
    }
    /// One particle frame now, whatever the sensor's own schedule.
    pub fn send_particles(&mut self) {
        let t = self.now_ps();
        let mut s = self.pms.borrow_mut();
        let f = s.frame();
        s.send(t, &f);
    }

    fn reset(&mut self, flags: u32, why: &'static str) {
        let boot = (self.opts.after_reset == AfterReset::Boot).then_some(self.start);
        self.mcu.system_reset(flags, boot);
        self.reset_log.push((self.mcu.ns(), why));
    }
    /// A reset from the NRST pin.
    pub fn pin_reset(&mut self) {
        self.reset(CSR_PINRSTF, "NRST");
    }

    /// Run `ms` of virtual time with the host answering every step.
    pub fn run_ms(&mut self, ms: u64) -> Stop {
        self.run_until_ns(self.mcu.ns() + ms * 1_000_000)
    }

    /// Run until virtual time reaches `target_ns` (or a stop).
    pub fn run_until_ns(&mut self, target_ns: u64) -> Stop {
        let step = self.opts.host_step_ms;
        let link = self.product.miio;
        let link_base = self.product.uart_base(link);
        let stop = loop {
            // The clock tree can change while running: aim at the target
            // time under the current clocks and go again until reached.
            let until = self.mcu.cycle_at_ns(target_ns);
            let mut hook = |sys: &System, now: u64| -> Result<Option<u64>, ()> {
                deliver(sys, link, &self.devices, &mut self.serial, &mut self.trace, &mut self.host_rx);
                let hub = &sys.p.st;
                let now_ps = sys.p.soc.ps(now);
                let ms_now = now_ps / 1_000_000_000;
                let io = Io::new(sys);
                let mut wish: Option<u64> = None;
                for d in &self.devices {
                    let mut d = d.borrow_mut();
                    if d.next_ps().is_some_and(|t| t <= now_ps) {
                        d.act(&io, now_ps);
                    }
                    if let Some(t) = d.next_ps() {
                        wish = Some(wish.map_or(t, |w| w.min(t)));
                    }
                }
                if step != 0 {
                    if ms_now >= self.next_pump_ms {
                        let reply = self.host.pump(ms_now, &std::mem::take(&mut self.host_rx));
                        if !reply.is_empty() {
                            hub.uart_rx.borrow_mut()[link].extend(reply);
                            sys.p.rx_byte(sys, link_base, 0);
                        }
                        self.next_pump_ms = ms_now - ms_now % step + step;
                    }
                    let t = self.next_pump_ms * 1_000_000_000;
                    wish = Some(wish.map_or(t, |w| w.min(t)));
                }
                Ok(wish.map(|t| sys.p.soc.clocks.borrow().cycle_at_ps(u128::from(t)).max(now + 1)))
            };
            let st = self.mcu.run_until(until, &mut hook);
            if let Stop::ResetRequest(why) = st {
                // An internal reset also drives NRST low.
                let cause = cause_flag(why);
                self.reset(cause | CSR_PINRSTF, why);
                continue;
            }
            if st != Stop::Reached || self.mcu.ns() >= target_ns {
                break st;
            }
        };
        let sys = self.mcu.sys.clone();
        deliver(&sys, link, &self.devices, &mut self.serial, &mut self.trace, &mut self.host_rx);
        stop
    }

    /// Name an address from the firmware's symbols.
    pub fn describe(&self, addr: u32) -> String {
        match self.elf.symbolize(addr) {
            Some((n, off)) => format!("{addr:#010x} <{n}+{off:#x}>"),
            None => format!("{addr:#010x}"),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashSet;

    #[test]
    fn no_pin_has_two_uses() {
        for p in PRODUCTS {
            let mut pins = p.panel.pins();
            pins.extend([p.reader_reset, p.fan_clock, p.fan_fg, p.fan_brake, p.particle_control, p.buzzer, p.strike].iter().filter(|&&x| x != NONE));
            pins.extend(p.held.iter().map(|h| h.0));
            pins.extend([&p.guard].into_iter().chain(&p.lid).chain(&p.touch).chain(p.indicators));
            pins.extend(p.keys.iter().map(|k| k.0));
            let n = pins.len();
            assert_eq!(pins.into_iter().collect::<HashSet<_>>().len(), n, "{}", p.id);
        }
    }

    #[test]
    fn a_watchdog_reset_keeps_its_cause_on_both_families() {
        for why in ["IWDG", "FWDGT"] {
            assert_eq!(cause_flag(why), CSR_IWDGRSTF);
        }
        assert_eq!(cause_flag("SYSRESETREQ"), CSR_SFTRSTF);
    }

    #[test]
    fn the_timer_pins_exist_on_the_chip() {
        for p in PRODUCTS {
            for pin in p.indicators.iter().chain([&p.fan_clock, &p.buzzer]) {
                assert!(p.chip.timer_pins.iter().any(|t| (t.port, t.pin) == *pin), "{} {pin:?}", p.id);
            }
        }
    }

    #[test]
    fn a_transfer_is_unwrapped_only_with_good_checksums() {
        // Header layout.
        let program = [7u8; 24];
        let mut f = crc(&program).to_le_bytes().to_vec();
        f.extend(24u32.to_le_bytes());
        f.extend(program);
        f.extend(crc(&f).to_le_bytes());
        assert_eq!(MEB1.payload(&f).unwrap(), program);
        assert!(MB5A.payload(&f).is_err());
        f[10] ^= 1;
        assert!(MEB1.payload(&f).is_err());
        // The same with the header counted and written too.
        let mut f = crc(&program).to_le_bytes().to_vec();
        f.extend(32u32.to_le_bytes());
        f.extend(program);
        f.extend(crc(&f).to_le_bytes());
        assert_eq!(MB5A.payload(&f).unwrap(), &f[..32]);
        assert!(MEB1.payload(&f).is_err());
        // Padded layout: XOR of an even number of equal bytes is 0.
        let mut f = vec![0xFF; 227_324];
        f.extend([(227_324u32 * 0xFF) as u8, 0]);
        f.extend(crc(&f).to_le_bytes());
        assert_eq!(MB5.payload(&f).unwrap().len(), 227_324);
        assert!(ZA1.payload(&f).is_err());
    }

    #[test]
    fn the_checksum_is_the_plain_reflected_one() {
        // CRC-32 without initial value and final inversion of one byte is
        // its table entry.
        assert_eq!(crc(&[0x01]), 0x7707_3096);
    }
}
