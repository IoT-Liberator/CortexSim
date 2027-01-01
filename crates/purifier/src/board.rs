//! The AC-M6-B01 board (Air Purifier 3H, STM32F412RE) around a [`Mcu`]:
//! clock source, pins, I2C/SPI devices, the PM sensor feed on USART6 and
//! the MIIO host on USART1. Wiring follows the firmware's pin map:
//! door switch PB4, button PC12 (active low), touch IRQ PC7, fan FG PA0,
//! OLED D/C PB14.

use crate::devices::fan::{Fan, FanParams};
use crate::devices::switch::Switch;
use crate::devices::{Clrc663, filter_tag, particle_sensor, Device, Ee24, Io, Ntag, Password, Pms, PwmOut, Ssd1327, Sht3x, Touch};
use crate::elf::Elf;
use crate::miio::MiioHost;
use cortexsim_core::chip::STM32F412RE;
use cortexsim_core::f4::UartByte;
use cortexsim_core::mcu::{Mcu, Stop};
use cortexsim_core::system::System;
use std::cell::RefCell;
use std::rc::Rc;

pub const HSE_HZ: u32 = 16_000_000;
/// The slot's vector table the stock loader selects before the jump.
pub const SLOT_VTOR: u32 = 0x0800_C200;
const USART1: u32 = 0x4001_1000;
const USART6: u32 = 0x4001_1400;

pub struct Options {
    /// Host answers in chunks of this many ms (MiioHost.py: 20).
    pub host_step_ms: u64,
    /// PM sensor frame period (0: off).
    pub pms_period_ms: u64,
    /// EEPROM contents at power-on (None: erased).
    pub eeprom: Option<Vec<u8>>,
    /// Fan physics.
    pub fan: FanParams,
    /// USART2 (the sim build's defmt channel) sends in zero time, as in
    /// Renode. The sim logger sends each frame with interrupts masked, so
    /// at its nominal 115200 baud a log line holds off the USART1 interrupt
    /// for about a millisecond and MIIO replies overrun.
    pub instant_log_uart: bool,
    /// What runs after a system reset (SYSRESETREQ, the watchdog).
    pub after_reset: AfterReset,
    /// A filter tag in the reader's field at power-on: a new filter (use
    /// 0), synthetic UID, password learned from the firmware. Off by
    /// default, as in the Renode suites (no reader there): with a tag the
    /// firmware records its UID in the EEPROM at start.
    pub filter_tag: bool,
}

/// UID of the default tag: NXP maker code, the rest synthetic.
pub const SYNTHETIC_TAG_UID: [u8; 7] = [0x04, 0x5E, 0x11, 0x7A, 0x22, 0x80, 0x01];

/// The image holds the application only; the stock loader is not in it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AfterReset {
    /// The core stays halted with every peripheral at its reset value: how
    /// Renode 1.16.1 leaves it, and how the stock loader looks from
    /// outside while it waits for an update (fan clock off, pins inputs).
    Halt,
    /// The application starts again from its vector table, as the stock
    /// loader does when there is no update to take.
    Boot,
}

impl Default for Options {
    fn default() -> Self {
        Options { host_step_ms: 20, pms_period_ms: 1000, eeprom: None, fan: FanParams::renode_sim(), instant_log_uart: true, after_reset: AfterReset::Halt, filter_tag: false }
    }
}

/// Deterministic run fingerprint: FNV-1a over every serial byte (port,
/// cycle, value) and every pin change (cycle, port, pin, level).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Trace {
    pub hash: u64,
    pub events: u64,
}

impl Trace {
    pub(crate) fn new() -> Self {
        Trace { hash: 0xCBF2_9CE4_8422_2325, events: 0 }
    }
    pub(crate) fn add(&mut self, words: &[u64]) {
        for w in words {
            for b in w.to_le_bytes() {
                self.hash = (self.hash ^ b as u64).wrapping_mul(0x0000_0100_0000_01B3);
            }
        }
        self.events += 1;
    }
}

/// The 3H's EEPROM before any image is loaded: erased, with the ASCII model
/// marker at 0x20 (what the firmware repository's Renode model holds after
/// reset).
fn eeprom_at_power_on() -> Ee24 {
    let mut e = Ee24::new();
    e.memory[0x20..0x2F].copy_from_slice(b"smartmi_air_ma4");
    e.memory[0x2F] = 0;
    e
}

pub struct Board {
    pub mcu: Mcu,
    pub elf: Elf,
    pub host: MiioHost,
    pub sht: Rc<RefCell<Sht3x>>,
    pub ee: Rc<RefCell<Ee24>>,
    /// Filter RFID reader (reset PB8) with a tag in its field.
    pub rfid: Rc<RefCell<Clrc663>>,
    /// The filter's tag while the filter is out (`cosim`).
    pub filter_taken_out: Option<Ntag>,
    pub touch: Rc<RefCell<Touch>>,
    pub oled: Rc<RefCell<Ssd1327>>,
    pub fan: Rc<RefCell<Fan>>,
    pub pms: Rc<RefCell<Pms>>,
    /// Buzzer (PC8) and the three LED lines (PA6, PA7, PB0), observed.
    pub buzzer: Rc<RefCell<PwmOut>>,
    pub leds: [Rc<RefCell<PwmOut>>; 3],
    /// Where the core starts at power-on and after a reset with
    /// [`AfterReset::Boot`].
    pub boot_vtor: u32,
    /// System resets: (virtual ns, cause).
    pub reset_log: Vec<(u64, &'static str)>,
    pub door: Rc<RefCell<Switch>>,
    pub button: Rc<RefCell<Switch>>,
    /// Every pin/time-driven device, in the order they are served.
    pub devices: Vec<Rc<RefCell<dyn Device>>>,
    pub opts: Options,
    /// Bytes each USART sent (index 1..=6), with their cycle.
    pub serial: [Vec<(u64, u8)>; 7],
    pub trace: Trace,
    next_pump_ms: u64,
    /// MCU bytes on the MIIO line not yet seen by the host.
    host_rx: Vec<u8>,
}

pub(crate) fn wave_words(e: &cortexsim_core::f4::WaveEvent) -> [u64; 5] {
    use cortexsim_core::f4::Wave;
    let (a, b, c) = match e.wave {
        Wave::Level(l) => (u64::from(l), 0, 0),
        Wave::Periodic { rise_ps, period_ps, high_ps } => (rise_ps, period_ps, high_ps),
    };
    [0x200 | (e.port as u64) << 4 | e.pin as u64, e.cycle, a, b, c]
}

impl Board {
    /// The application image (an ELF of the slot), started from its
    /// vector table as the stock loader hands over.
    pub fn new(elf_bytes: &[u8], opts: Options) -> Result<Board, String> {
        Self::build(Elf::parse(elf_bytes)?, SLOT_VTOR, opts)
    }

    /// A whole flash image (loader and application, as read from a
    /// unit), started from reset at 0x0800_0000. No symbols.
    pub fn from_flash_image(flash: &[u8], opts: Options) -> Result<Board, String> {
        if flash.len() > STM32F412RE.flash_size as usize {
            return Err(format!("flash image of {} bytes is larger than the chip's flash", flash.len()));
        }
        let elf = Elf { entry: 0, segments: vec![crate::elf::Segment { paddr: 0x0800_0000, data: flash.to_vec() }], symbols: Vec::new(), markers: Vec::new() };
        let mut b = Self::build(elf, 0x0800_0000, opts)?;
        // A full image restarts through its own loader.
        b.opts.after_reset = AfterReset::Boot;
        Ok(b)
    }

    /// An image put together by the caller, started from the vector table
    /// at `boot_vtor`.
    pub fn from_image(elf: Elf, boot_vtor: u32, opts: Options) -> Result<Board, String> {
        Self::build(elf, boot_vtor, opts)
    }

    fn build(elf: Elf, boot_vtor: u32, opts: Options) -> Result<Board, String> {
        let mut mcu = Mcu::new(&STM32F412RE);
        for s in &elf.segments {
            mcu.load(&s.data, s.paddr);
        }
        let hub = &mcu.sys.p.f4;
        if opts.instant_log_uart {
            hub.uart_instant_tx.set(1 << 2);
        }
        hub.hse_hz.set(HSE_HZ);
        let sht = Rc::new(RefCell::new(Sht3x::new()));
        let ee = Rc::new(RefCell::new(eeprom_at_power_on()));
        let rfid = Rc::new(RefCell::new(Clrc663::new((1, 8))));
        if opts.filter_tag {
            rfid.borrow_mut().tag = Some(filter_tag(SYNTHETIC_TAG_UID, Password::Any));
        }
        if let Some(img) = &opts.eeprom {
            ee.borrow_mut().load(img);
        }
        let touch = Rc::new(RefCell::new(Touch::new((2, 7))));
        // OLED: CS PB12, D/C PB14, RES# PC6.
        let oled = Rc::new(RefCell::new(Ssd1327::new((1, 12), (1, 14), (2, 6))));
        {
            let mut i2c = hub.i2c_devs.borrow_mut();
            i2c[1].push((0x44, sht.clone()));
            i2c[1].push((0x50, ee.clone()));
            i2c[1].push((crate::devices::clrc663::ADDRESS, rfid.clone()));
            i2c[3].push((0x10, touch.clone()));
            hub.spi_devs.borrow_mut()[2] = Some(oled.clone());
        }
        hub.i2c_wire(&mcu.sys, 1, (1, 6), (1, 7));
        hub.i2c_wire(&mcu.sys, 3, (0, 8), (2, 9));
        // Fan: clock on PA1 (TIM5_CH2), FG on PA0, brake on PC2. Door
        // switch on PB4 (open reads 1), rear button on PC12 (pressed 0).
        let fan = Rc::new(RefCell::new(Fan::new(opts.fan, (0, 1), (0, 0), (2, 2))));
        let door = Rc::new(RefCell::new(Switch::new(1, 4, true)));
        let button = Rc::new(RefCell::new(Switch::new(2, 12, false)));
        // Inputs at rest: door closed (PB4 low), button released (PC12
        // high), touch IRQ idle (PC7 low), fan FG idle (PA0 low).
        let sys = mcu.sys.clone();
        {
            let io = Io::new(&sys);
            door.borrow_mut().apply(&io, false);
            button.borrow_mut().apply(&io, false);
            door.borrow_mut().changes = 0;
            button.borrow_mut().changes = 0;
        }
        hub.drive_pin(&sys, 2, 7, Some(false));
        hub.drive_pin(&sys, 0, 0, Some(false));
        hub.pin_events.borrow_mut().clear();
        // PM sensor on USART6, SET line PA15.
        let pms = Rc::new(RefCell::new(Pms::new(6, USART6, (0, 15), particle_sensor(0x42))));
        pms.borrow_mut().period_ms = opts.pms_period_ms;
        let buzzer = Rc::new(RefCell::new(PwmOut::new(2, 8)));
        let leds = [(0, 6), (0, 7), (1, 0)].map(|(p, n)| Rc::new(RefCell::new(PwmOut::new(p, n))));
        let mut devices: Vec<Rc<RefCell<dyn Device>>> =
            vec![fan.clone(), door.clone(), button.clone(), pms.clone(), oled.clone(), touch.clone(), buzzer.clone()];
        for l in &leds {
            devices.push(l.clone());
        }
        mcu.start_at_vector_table(boot_vtor);
        Ok(Board {
            mcu,
            elf,
            host: MiioHost::new(),
            sht,
            ee,
            rfid,
            filter_taken_out: None,
            touch,
            oled,
            fan,
            pms,
            buzzer,
            reset_log: Vec::new(),
            boot_vtor,
            leds,
            door,
            button,
            devices,
            next_pump_ms: opts.host_step_ms,
            opts,
            serial: Default::default(),
            trace: Trace::new(),
            host_rx: Vec::new(),
        })
    }

    pub fn now_ms(&self) -> u64 {
        self.mcu.ns() / 1_000_000
    }

    fn collect(&mut self, sys: &System) {
        let sent: Vec<(usize, UartByte)> = {
            let mut tx = sys.p.f4.uart_tx.borrow_mut();
            tx.iter_mut().enumerate().flat_map(|(p, v)| v.drain(..).map(move |b| (p, b))).collect()
        };
        let io = Io::new(sys);
        for (port, b) in sent {
            self.trace.add(&[port as u64, b.cycle, b.byte as u64]);
            self.serial[port].push((b.cycle, b.byte));
            if port == 1 {
                self.host_rx.push(b.byte);
            }
            for d in &self.devices {
                d.borrow_mut().uart(&io, port, b.byte, b.cycle);
            }
        }
        let pins: Vec<_> = sys.p.f4.pin_events.borrow_mut().drain(..).collect();
        let waves: Vec<_> = sys.p.f4.wave_events.borrow_mut().drain(..).collect();
        for e in &pins {
            self.trace.add(&[0x100 | e.port as u64, e.cycle, e.pin as u64, e.level as u64]);
            for d in &self.devices {
                d.borrow_mut().pin(&io, e);
            }
        }
        for e in &waves {
            self.trace.add(&wave_words(e));
            for d in &self.devices {
                d.borrow_mut().wave(&io, e);
            }
        }
    }

    /// Virtual time now (ps).
    pub fn now_ps(&self) -> u64 {
        self.mcu.sys.p.f4.ps(self.mcu.now())
    }
    /// Virtual time now (us), as the Renode models report it.
    pub fn now_us(&self) -> u64 {
        self.now_ps() / 1_000_000
    }
    /// Open (true) or close the filter door now.
    pub fn set_door(&mut self, open: bool) {
        let t = self.now_ps();
        self.door.borrow_mut().set_at(t, open);
    }
    /// Touch (true) or release the touch key now.
    pub fn set_touch(&mut self, touched: bool) {
        let t = self.now_ps();
        self.touch.borrow_mut().set_at(t, touched);
    }
    /// Press (true) or release the rear button now.
    pub fn set_button(&mut self, pressed: bool) {
        let t = self.now_ps();
        self.button.borrow_mut().set_at(t, pressed);
    }
    /// Block or free the fan rotor now.
    pub fn set_stalled(&mut self, stalled: bool) {
        let t = self.now_ps();
        self.fan.borrow_mut().set_stalled(t, stalled);
    }
    /// Inject `n` noise pulses on FG now.
    pub fn pulse_fg(&mut self, n: u32) {
        let t = self.now_ps();
        self.fan.borrow_mut().pulse_fg(t, n);
    }

    /// Drop what the MCU sent on the MIIO line that the host has not read
    /// yet (MiioHost.py "Host Skip": nobody was there to read it).
    pub fn host_skip(&mut self) {
        self.host_rx.clear();
        self.host.carry.clear();
    }

    /// A reset from the NRST pin (the reset button, or a supervisor), now.
    pub fn pin_reset(&mut self) {
        let boot = (self.opts.after_reset == AfterReset::Boot).then_some(self.boot_vtor);
        self.mcu.system_reset(cortexsim_core::f4::rcc::CSR_PINRSTF, boot);
        self.reset_log.push((self.mcu.ns(), "NRST"));
    }

    /// Run `ms` of virtual time with the host answering every step.
    pub fn run_ms(&mut self, ms: u64) -> Stop {
        self.run_until_ns(self.mcu.ns() + ms * 1_000_000)
    }

    /// Run until virtual time reaches `target_ns` (or a stop). The last
    /// instruction may end a few cycles later; a caller that counts in
    /// absolute times does not add these up.
    pub fn run_until_ns(&mut self, target_ns: u64) -> Stop {
        let mut host = std::mem::replace(&mut self.host, MiioHost::new());
        let mut serial = std::mem::take(&mut self.serial);
        let mut trace = self.trace;
        let mut next_pump = self.next_pump_ms;
        let step = self.opts.host_step_ms;
        let mut pending_rx: Vec<u8> = std::mem::take(&mut self.host_rx);
        let devices = self.devices.clone();
        let stop = {
            let mut hook = |sys: &System, now: u64| -> Result<Option<u64>, ()> {
                let clocks = sys.p.f4.clocks.borrow();
                let ms_now = clocks.ns(now) / 1_000_000;
                drop(clocks);
                // Serial output and pin changes into the trace.
                {
                    let sent: Vec<(usize, UartByte)> = {
                        let mut tx = sys.p.f4.uart_tx.borrow_mut();
                        tx.iter_mut().enumerate().flat_map(|(p, v)| v.drain(..).map(move |b| (p, b))).collect()
                    };
                    let io = Io::new(sys);
                    for (port, b) in sent {
                        trace.add(&[port as u64, b.cycle, b.byte as u64]);
                        serial[port].push((b.cycle, b.byte));
                        if port == 1 {
                            pending_rx.push(b.byte);
                        }
                        for d in &devices {
                            d.borrow_mut().uart(&io, port, b.byte, b.cycle);
                        }
                    }
                    let pins: Vec<_> = sys.p.f4.pin_events.borrow_mut().drain(..).collect();
                    let waves: Vec<_> = sys.p.f4.wave_events.borrow_mut().drain(..).collect();
                    let io = Io::new(sys);
                    for e in &pins {
                        trace.add(&[0x100 | e.port as u64, e.cycle, e.pin as u64, e.level as u64]);
                        for d in &devices {
                            d.borrow_mut().pin(&io, e);
                        }
                    }
                    for e in &waves {
                        trace.add(&wave_words(e));
                        for d in &devices {
                            d.borrow_mut().wave(&io, e);
                        }
                    }
                }
                // Devices due now act; the earliest next action bounds the slice.
                let now_ps = sys.p.f4.ps(now);
                let mut next_dev: Option<u64> = None;
                {
                    let io = Io::new(sys);
                    for d in &devices {
                        let due = d.borrow().next_ps().is_some_and(|t| t <= now_ps);
                        if due {
                            d.borrow_mut().act(&io, now_ps);
                        }
                        if let Some(t) = d.borrow().next_ps() {
                            next_dev = Some(next_dev.map_or(t, |b: u64| b.min(t)));
                        }
                    }
                }
                if step != 0 && ms_now >= next_pump {
                    let reply = host.pump(ms_now, &pending_rx);
                    pending_rx.clear();
                    if !reply.is_empty() {
                        sys.p.f4.uart_rx.borrow_mut()[1].extend(reply);
                        sys.p.rx_byte(sys, USART1, 0);
                    }
                    next_pump = ms_now - ms_now % step + step;
                }
                let wish = if step != 0 { next_pump } else { u64::MAX };
                let mut wish_ps = if wish == u64::MAX { u128::MAX } else { wish as u128 * 1_000_000_000 };
                if let Some(t) = next_dev {
                    wish_ps = wish_ps.min(t as u128);
                }
                if wish_ps == u128::MAX {
                    return Ok(None);
                }
                Ok(Some(sys.p.f4.clocks.borrow().cycle_at_ps(wish_ps).max(now + 1)))
            };
            // The clock tree can change while running: aim at the target
            // time under the current clocks and go again until reached.
            loop {
                let until = self.mcu.cycle_at_ns(target_ns);
                let st = self.mcu.run_until(until, &mut hook);
                if let Stop::ResetRequest(why) = st {
                    use cortexsim_core::f4::rcc::{CSR_IWDGRSTF, CSR_PINRSTF, CSR_SFTRSTF};
                    // An internal reset also drives NRST low (PINRSTF).
                    let cause = if why == "IWDG" { CSR_IWDGRSTF } else { CSR_SFTRSTF };
                    let boot = (self.opts.after_reset == AfterReset::Boot).then_some(self.boot_vtor);
                    self.mcu.system_reset(cause | CSR_PINRSTF, boot);
                    self.reset_log.push((self.mcu.ns(), why));
                    continue;
                }
                if st != Stop::Reached || self.mcu.ns() >= target_ns {
                    break st;
                }
            }
        };
        // Bytes the host has not looked at yet wait for its next step.
        self.host_rx = pending_rx;
        self.host = host;
        self.serial = serial;
        self.trace = trace;
        self.next_pump_ms = next_pump;
        let sys = self.mcu.sys.clone();
        self.collect(&sys);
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
