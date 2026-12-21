//! The AC-M6-B01 board (Air Purifier 3H, STM32F412RE) around a [`Mcu`]:
//! clock source, pins, I2C/SPI devices, the PM sensor feed on USART6 and
//! the MIIO host on USART1. Wiring follows the firmware's pin map:
//! door switch PB4, button PC12 (active low), touch IRQ PC7, fan FG PA0,
//! OLED D/C PB14.

use crate::devices::{pms_frame, Ee24, Ssd1327, Sht3x, Touch};
use crate::elf::Elf;
use crate::miio::MiioHost;
use pemu_core::chip::STM32F412RE;
use pemu_core::mcu::{Mcu, Stop};
use pemu_core::system::System;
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
}

impl Default for Options {
    fn default() -> Self {
        Options { host_step_ms: 20, pms_period_ms: 1000, eeprom: None }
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
    fn new() -> Self {
        Trace { hash: 0xCBF2_9CE4_8422_2325, events: 0 }
    }
    fn add(&mut self, words: &[u64]) {
        for w in words {
            for b in w.to_le_bytes() {
                self.hash = (self.hash ^ b as u64).wrapping_mul(0x0000_0100_0000_01B3);
            }
        }
        self.events += 1;
    }
}

pub struct Board {
    pub mcu: Mcu,
    pub elf: Elf,
    pub host: MiioHost,
    pub sht: Rc<RefCell<Sht3x>>,
    pub ee: Rc<RefCell<Ee24>>,
    pub touch: Rc<RefCell<Touch>>,
    pub oled: Rc<RefCell<Ssd1327>>,
    pub opts: Options,
    /// Bytes each USART sent (index 1..=6), with their cycle.
    pub serial: [Vec<(u64, u8)>; 7],
    pub trace: Trace,
    next_pump_ms: u64,
    next_pms_ms: u64,
    /// MCU bytes on the MIIO line not yet seen by the host.
    host_rx: Vec<u8>,
}

impl Board {
    pub fn new(elf_bytes: &[u8], opts: Options) -> Result<Board, String> {
        let elf = Elf::parse(elf_bytes)?;
        let mut mcu = Mcu::new(&STM32F412RE);
        for s in &elf.segments {
            mcu.load(&s.data, s.paddr);
        }
        let hub = &mcu.sys.p.f4;
        hub.hse_hz.set(HSE_HZ);
        let sht = Rc::new(RefCell::new(Sht3x::new()));
        let ee = Rc::new(RefCell::new(Ee24::new()));
        if let Some(img) = &opts.eeprom {
            let mut e = ee.borrow_mut();
            let n = img.len().min(e.memory.len());
            e.memory[..n].copy_from_slice(&img[..n]);
        }
        let touch = Rc::new(RefCell::new(Touch::new()));
        let oled = Rc::new(RefCell::new(Ssd1327::new()));
        {
            let mut i2c = hub.i2c_devs.borrow_mut();
            i2c[1].push((0x44, sht.clone()));
            i2c[1].push((0x50, ee.clone()));
            i2c[3].push((0x10, touch.clone()));
            hub.spi_devs.borrow_mut()[2] = Some(oled.clone());
        }
        // Inputs at rest: door closed (PB4 low), button released (PC12
        // high), touch IRQ idle (PC7 low), fan FG idle (PA0 low).
        let sys = mcu.sys.clone();
        hub.drive_pin(&sys, 1, 4, Some(false));
        hub.drive_pin(&sys, 2, 12, Some(true));
        hub.drive_pin(&sys, 2, 7, Some(false));
        hub.drive_pin(&sys, 0, 0, Some(false));
        hub.pin_events.borrow_mut().clear();
        mcu.start_at_vector_table(SLOT_VTOR);
        let next_pms_ms = opts.pms_period_ms;
        Ok(Board {
            mcu,
            elf,
            host: MiioHost::new(),
            sht,
            ee,
            touch,
            oled,
            next_pump_ms: opts.host_step_ms,
            next_pms_ms,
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
        let mut tx = sys.p.f4.uart_tx.borrow_mut();
        for (port, bytes) in tx.iter_mut().enumerate() {
            for b in bytes.drain(..) {
                self.trace.add(&[port as u64, b.cycle, b.byte as u64]);
                self.serial[port].push((b.cycle, b.byte));
            }
        }
        for e in sys.p.f4.pin_events.borrow_mut().drain(..) {
            self.trace.add(&[0x100 | e.port as u64, e.cycle, e.pin as u64, e.level as u64]);
        }
    }

    /// Run `ms` of virtual time with the host answering every step.
    pub fn run_ms(&mut self, ms: u64) -> Stop {
        let target_ns = self.mcu.ns() + ms * 1_000_000;
        let mut host = std::mem::replace(&mut self.host, MiioHost::new());
        let mut serial = std::mem::take(&mut self.serial);
        let mut trace = self.trace;
        let (mut next_pump, mut next_pms) = (self.next_pump_ms, self.next_pms_ms);
        let step = self.opts.host_step_ms;
        let pms_period = self.opts.pms_period_ms;
        let mut pending_rx: Vec<u8> = std::mem::take(&mut self.host_rx);
        let stop = {
            let mut hook = |sys: &System, now: u64| -> Result<Option<u64>, ()> {
                let clocks = sys.p.f4.clocks.borrow();
                let ms_now = clocks.ns(now) / 1_000_000;
                drop(clocks);
                // Serial output and pin changes into the trace.
                {
                    let mut tx = sys.p.f4.uart_tx.borrow_mut();
                    for (port, bytes) in tx.iter_mut().enumerate() {
                        for b in bytes.drain(..) {
                            trace.add(&[port as u64, b.cycle, b.byte as u64]);
                            serial[port].push((b.cycle, b.byte));
                            if port == 1 {
                                pending_rx.push(b.byte);
                            }
                        }
                    }
                    for e in sys.p.f4.pin_events.borrow_mut().drain(..) {
                        trace.add(&[0x100 | e.port as u64, e.cycle, e.pin as u64, e.level as u64]);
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
                if pms_period != 0 && ms_now >= next_pms {
                    sys.p.f4.uart_rx.borrow_mut()[6].extend(pms_frame(86));
                    sys.p.rx_byte(sys, USART6, 0);
                    next_pms = ms_now - ms_now % pms_period + pms_period;
                }
                let wish = (if step != 0 { next_pump } else { u64::MAX })
                    .min(if pms_period != 0 { next_pms } else { u64::MAX });
                if wish == u64::MAX {
                    return Ok(None);
                }
                Ok(Some(sys.p.f4.clocks.borrow().cycle_at_ps(wish as u128 * 1_000_000_000)))
            };
            // The clock tree can change while running: aim at the target
            // time under the current clocks and go again until reached.
            loop {
                let until = self.mcu.cycle_at_ns(target_ns);
                let st = self.mcu.run_until(until, &mut hook);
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
        self.next_pms_ms = next_pms;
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
