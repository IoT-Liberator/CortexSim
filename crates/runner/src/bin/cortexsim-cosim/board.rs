//! The synthetic board: an STM32F412RE with a contact on PB4 (open reads
//! 1), and an SHT3x at 0x44 and a 24C64 at 0x50 on I2C1. It is wired to
//! nothing that exists; it is here to give every request of the protocol
//! something to act on, and to show what a board of one's own takes.

use cortexsim_core::chip::STM32F412RE;
use cortexsim_core::f4::rcc::{CSR_IWDGRSTF, CSR_PINRSTF, CSR_SFTRSTF};
use cortexsim_core::mcu::{Mcu, Stop};
use cortexsim_core::system::System;
use cortexsim_devices::switch::Switch;
use cortexsim_devices::{Device, Devices, Ee24, Io, Output, Sht3x};
use cortexsim_host::cosim::{cut_power, BoardEntry, CosimBoard, MemoryCounts, PersistentMemory, Setup};
use cortexsim_host::elf::Elf;
use cortexsim_host::reset::AfterReset;
use std::cell::RefCell;
use std::rc::Rc;

pub const BOARDS: &[BoardEntry] = &[BoardEntry {
    name: "synthetic",
    about: "test board, STM32F412RE: a contact on PB4, an SHT3x and a 24C64 on I2C1",
    // Behind a loader in the first sector.
    app_vectors: 0x0800_4000,
    open,
}];

const UARTS: &[(usize, u32)] = &[(1, 0x4001_1000), (2, 0x4000_4400), (3, 0x4000_4800), (6, 0x4001_1400)];

struct Board {
    mcu: Mcu,
    image: Elf,
    start: u32,
    after_reset: AfterReset,
    contact: Rc<RefCell<Switch>>,
    climate: Rc<RefCell<Sht3x>>,
    memory: Rc<RefCell<Ee24>>,
    devices: Devices,
    /// Bytes each USART sent, by its number, with their cycle.
    serial: [Vec<(u64, u8)>; 7],
    resets: Vec<(u64, &'static str)>,
}

fn open(s: Setup) -> Result<Box<dyn CosimBoard>, String> {
    let mut mcu = Mcu::new(&STM32F412RE);
    for part in &s.image.segments {
        mcu.load(&part.data, part.paddr);
    }
    let contact = Rc::new(RefCell::new(Switch::new(1, 4, true)));
    let climate = Rc::new(RefCell::new(Sht3x::new()));
    let memory = Rc::new(RefCell::new(Ee24::new()));
    let sys = mcu.sys.clone();
    {
        let mut i2c = sys.p.f4.i2c_devs.borrow_mut();
        i2c[1].push((0x44, climate.clone()));
        i2c[1].push((0x50, memory.clone()));
    }
    // At rest: the contact closed.
    contact.borrow_mut().apply(&Io::new(&sys), false);
    sys.p.f4.pin_events.borrow_mut().clear();
    let served: Vec<Rc<RefCell<dyn Device>>> = vec![contact.clone()];
    mcu.start_at_vector_table(s.start);
    Ok(Box::new(Board {
        mcu,
        image: s.image,
        start: s.start,
        after_reset: s.after_reset,
        contact,
        climate,
        memory,
        devices: served.into(),
        serial: Default::default(),
        resets: Vec::new(),
    }))
}

/// Hand what the chip did to the devices and keep its serial bytes.
fn deliver(sys: &System, devices: &Devices, serial: &mut [Vec<(u64, u8)>; 7]) {
    devices.deliver(sys, |o| {
        if let Output::Uart { port, byte } = o {
            serial[port].push((byte.cycle, byte.byte));
        }
    });
}

/// The EEPROM as the protocol's persistent memory.
struct Eeprom(Rc<RefCell<Ee24>>);

impl PersistentMemory for Eeprom {
    fn size(&self) -> usize {
        self.0.borrow().memory.len()
    }
    fn load(&mut self, image: &[u8]) {
        self.0.borrow_mut().load(image)
    }
    fn read(&self, at: usize, len: usize) -> Vec<u8> {
        self.0.borrow().memory[at..at + len].to_vec()
    }
    fn write(&mut self, at: usize, data: &[u8]) {
        self.0.borrow_mut().memory[at..at + data.len()].copy_from_slice(data)
    }
    fn blank(&mut self) {
        self.0.borrow_mut().blank()
    }
    fn counts(&self) -> MemoryCounts {
        let e = self.0.borrow();
        MemoryCounts {
            reads: e.reads,
            read_bytes: e.read_bytes,
            data_writes: e.data_writes,
            write_cycles: e.write_cycles,
            busy_nacks: e.busy_nacks,
            aborted_writes: e.aborted_writes,
        }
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
        let (devices, serial) = (&self.devices, &mut self.serial);
        let stop = loop {
            // The clock tree can change while running: aim at the target
            // time under the current clocks and go again until reached.
            let until = self.mcu.cycle_at_ns(ns);
            let mut hook = |sys: &System, now: u64| -> Result<Option<u64>, ()> {
                deliver(sys, devices, serial);
                let next = devices.act(sys, sys.p.f4.ps(now));
                Ok(next.map(|t| sys.p.f4.clocks.borrow().cycle_at_ps(u128::from(t)).max(now + 1)))
            };
            let st = self.mcu.run_until(until, &mut hook);
            if let Stop::ResetRequest(why) = st {
                let cause = if why == "IWDG" { CSR_IWDGRSTF } else { CSR_SFTRSTF };
                let boot = (self.after_reset == AfterReset::Boot).then_some(self.start);
                // An internal reset also drives NRST low.
                self.mcu.system_reset(cause | CSR_PINRSTF, boot);
                self.resets.push((self.mcu.ns(), why));
                continue;
            }
            if st != Stop::Reached || self.mcu.ns() >= ns {
                break st;
            }
        };
        deliver(&self.mcu.sys, devices, serial);
        stop
    }
    fn uarts(&self) -> &'static [(usize, u32)] {
        UARTS
    }
    fn link_uart(&self) -> usize {
        1
    }
    fn sent(&self, uart: usize) -> &[(u64, u8)] {
        &self.serial[uart]
    }
    fn resets(&self) -> &[(u64, &'static str)] {
        &self.resets
    }
    fn pin_reset(&mut self) {
        let boot = (self.after_reset == AfterReset::Boot).then_some(self.start);
        self.mcu.system_reset(CSR_PINRSTF, boot);
        self.resets.push((self.mcu.ns(), "NRST"));
    }
    fn power_cut(&mut self) {
        cut_power(&mut self.mcu, self.start);
        self.memory.borrow_mut().power_cut();
        self.climate.borrow_mut().power_cut();
        self.resets.push((self.mcu.ns(), "power"));
    }
    fn persistent_memory(&self) -> Option<Box<dyn PersistentMemory>> {
        Some(Box::new(Eeprom(self.memory.clone())))
    }
    fn inputs(&self) -> &'static [&'static str] {
        &["contact_open", "temperature_deci_c"]
    }
    fn set_input(&mut self, name: &str, v: i64) -> Result<(), String> {
        let range = |lo: i64, hi: i64| if (lo..=hi).contains(&v) { Ok(v) } else { Err(format!("{name} takes {lo} to {hi}, not {v}")) };
        match name {
            "contact_open" => {
                let open = range(0, 1)? == 1;
                let now = self.mcu.sys.p.f4.ps(self.mcu.now());
                self.contact.borrow_mut().set_at(now, open);
            }
            "temperature_deci_c" => self.climate.borrow_mut().temp_deci_c = range(-450, 1300)? as i32,
            _ => return Err(format!("no input {name:?}; this board has {}", self.inputs().join(", "))),
        }
        Ok(())
    }
    fn observe(&self) -> Vec<(&'static str, i64)> {
        let c = self.contact.borrow();
        vec![
            ("contact_open", c.actuated.into()),
            ("contact_changes", c.changes as i64),
            ("temperature_deci_c", self.climate.borrow().temp_deci_c.into()),
        ]
    }
    fn describe(&self, addr: u32) -> String {
        match self.image.symbolize(addr) {
            Some((n, off)) => format!("{addr:#010x} <{n}+{off:#x}>"),
            None => format!("{addr:#010x}"),
        }
    }
}
