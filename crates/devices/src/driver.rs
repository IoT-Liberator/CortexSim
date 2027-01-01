//! [`Devices`]: the devices around one chip, served together. A board's run
//! loop hands on what the chip did ([`Devices::deliver`]), lets the devices
//! that are due act ([`Devices::act`]) and comes back at the time the
//! latter names, in the hook it gives `Mcu::run_until`.

use crate::{Device, Io};
use cortexsim_core::f4::{PinEvent, UartByte, WaveEvent};
use cortexsim_core::system::System;
use std::cell::RefCell;
use std::rc::Rc;

/// One thing the chip did.
#[derive(Clone, Copy)]
pub enum Output<'a> {
    /// It finished sending a byte on USART `port`.
    Uart { port: usize, byte: UartByte },
    Pin(&'a PinEvent),
    Wave(&'a WaveEvent),
}

/// The pin- and time-driven devices of a board, served in the order given.
/// Bus targets are attached to their bus besides.
#[derive(Clone, Default)]
pub struct Devices(Vec<Rc<RefCell<dyn Device>>>);

impl From<Vec<Rc<RefCell<dyn Device>>>> for Devices {
    fn from(list: Vec<Rc<RefCell<dyn Device>>>) -> Self {
        Devices(list)
    }
}

impl Devices {
    /// Add a device to the set; it is served after those already in it.
    pub fn push(&mut self, device: Rc<RefCell<dyn Device>>) {
        self.0.push(device);
    }

    /// Take what the chip sent and drove since the last call and give it to
    /// the devices: the serial bytes first, port by port, then the pin
    /// levels, then the waveforms. `seen` gets each one before they do.
    ///
    /// Kinds are not merged by cycle: every pin event comes before any
    /// waveform. A pin or waveform event that appears while a device takes a
    /// byte is part of this call; one that appears while a device takes a pin
    /// or waveform event waits for the next. Driving a pin from outside
    /// ([`Io::drive`]) makes no event of its own.
    pub fn deliver(&self, sys: &System, mut seen: impl FnMut(Output)) {
        let hub = &sys.p.f4;
        let io = Io::new(sys);
        let sent: Vec<(usize, UartByte)> =
            hub.uart_tx.borrow_mut().iter_mut().enumerate().flat_map(|(p, v)| v.drain(..).map(move |b| (p, b))).collect();
        for (port, byte) in sent {
            seen(Output::Uart { port, byte });
            for d in &self.0 {
                d.borrow_mut().uart(&io, port, byte.byte, byte.cycle);
            }
        }
        // Taken after the bytes, so what appeared meanwhile is in this call.
        let pins: Vec<_> = hub.pin_events.borrow_mut().drain(..).collect();
        let waves: Vec<_> = hub.wave_events.borrow_mut().drain(..).collect();
        for e in &pins {
            seen(Output::Pin(e));
            for d in &self.0 {
                d.borrow_mut().pin(&io, e);
            }
        }
        for e in &waves {
            seen(Output::Wave(e));
            for d in &self.0 {
                d.borrow_mut().wave(&io, e);
            }
        }
    }

    /// Let every device that is due at `now_ps` act, once each; the time of
    /// the next action any of them has planned.
    pub fn act(&self, sys: &System, now_ps: u64) -> Option<u64> {
        let io = Io::new(sys);
        let mut next: Option<u64> = None;
        for d in &self.0 {
            let mut d = d.borrow_mut();
            if d.next_ps().is_some_and(|t| t <= now_ps) {
                d.act(&io, now_ps);
            }
            if let Some(t) = d.next_ps() {
                next = Some(next.map_or(t, |n| n.min(t)));
            }
        }
        next
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cortexsim_core::chip::STM32F412RE;
    use cortexsim_core::mcu::Mcu;

    type Log = Rc<RefCell<Vec<String>>>;

    /// Writes down what it gets.
    struct Listener(Log);
    impl Device for Listener {
        fn uart(&mut self, _io: &Io, index: usize, byte: u8, cycle: u64) {
            self.0.borrow_mut().push(format!("device: uart {index} {byte} {cycle}"));
        }
        fn pin(&mut self, _io: &Io, e: &PinEvent) {
            self.0.borrow_mut().push(format!("device: pin {} {}", e.pin, e.level));
        }
        fn wave(&mut self, _io: &Io, e: &WaveEvent) {
            self.0.borrow_mut().push(format!("device: wave {}", e.pin));
        }
    }

    /// On a byte or a pin event, makes pin 7 of port 2 change, once each.
    struct Raiser {
        on_uart: bool,
        on_pin: bool,
    }
    fn raise(io: &Io, cycle: u64) {
        io.sys.p.f4.pin_events.borrow_mut().push(PinEvent { cycle, port: 2, pin: 7, level: true });
    }
    impl Device for Raiser {
        fn uart(&mut self, io: &Io, _index: usize, _byte: u8, cycle: u64) {
            if std::mem::take(&mut self.on_uart) {
                raise(io, cycle);
            }
        }
        fn pin(&mut self, io: &Io, e: &PinEvent) {
            if std::mem::take(&mut self.on_pin) {
                raise(io, e.cycle);
            }
        }
    }

    /// Drives a pin from outside when it gets a byte.
    struct Driver;
    impl Device for Driver {
        fn uart(&mut self, io: &Io, _index: usize, _byte: u8, _cycle: u64) {
            io.drive(1, 4, Some(true));
        }
    }

    /// A device that listens, after `first`.
    fn after(first: impl Device + 'static, log: &Log) -> Devices {
        let mut devices = Devices::default();
        devices.push(Rc::new(RefCell::new(first)));
        devices.push(Rc::new(RefCell::new(Listener(log.clone()))));
        devices
    }

    fn deliver(devices: &Devices, m: &Mcu, log: &Log) -> Vec<String> {
        devices.deliver(&m.sys, |_| {});
        log.borrow_mut().drain(..).collect()
    }

    /// Acts at its times, one after another.
    struct Timer(Vec<u64>, Log);
    impl Device for Timer {
        fn next_ps(&self) -> Option<u64> {
            self.0.first().copied()
        }
        fn act(&mut self, _io: &Io, now_ps: u64) {
            let due = self.0.remove(0);
            self.1.borrow_mut().push(format!("timer: {due} at {now_ps}"));
        }
    }

    fn two(log: &Log, times: &[u64]) -> Devices {
        let a: Rc<RefCell<dyn Device>> = Rc::new(RefCell::new(Listener(log.clone())));
        let b: Rc<RefCell<dyn Device>> = Rc::new(RefCell::new(Timer(times.to_vec(), log.clone())));
        Devices::from(vec![a, b])
    }

    #[test]
    fn what_the_chip_did_is_seen_and_then_delivered_once() {
        let m = Mcu::new(&STM32F412RE);
        let log = Log::default();
        let devices = two(&log, &[]);
        m.sys.p.f4.pin_events.borrow_mut().push(PinEvent { cycle: 3, port: 1, pin: 4, level: true });
        m.sys.p.f4.uart_tx.borrow_mut()[2].push(UartByte { cycle: 9, byte: 7 });
        for _ in 0..2 {
            devices.deliver(&m.sys, |o| {
                log.borrow_mut().push(match o {
                    Output::Uart { port, byte } => format!("seen: uart {port} {}", byte.byte),
                    Output::Pin(e) => format!("seen: pin {}", e.pin),
                    Output::Wave(e) => format!("seen: wave {}", e.pin),
                })
            });
        }
        assert_eq!(*log.borrow(), ["seen: uart 2 7", "device: uart 2 7 9", "seen: pin 4", "device: pin 4 true"]);
    }

    #[test]
    fn only_what_is_due_acts_and_the_earliest_plan_is_named() {
        let m = Mcu::new(&STM32F412RE);
        let log = Log::default();
        let mut devices = two(&log, &[10, 20]);
        assert_eq!(devices.act(&m.sys, 9), Some(10));
        assert!(log.borrow().is_empty());
        assert_eq!(devices.act(&m.sys, 15), Some(20));
        assert_eq!(*log.borrow(), ["timer: 10 at 15"]);
        assert_eq!(devices.act(&m.sys, 20), None);
        devices.0.extend(two(&log, &[30]).0);
        devices.0.extend(two(&log, &[25]).0);
        assert_eq!(devices.act(&m.sys, 21), Some(25));
    }

    #[test]
    fn a_pushed_device_is_served_after_the_others() {
        let m = Mcu::new(&STM32F412RE);
        let log = Log::default();
        let mut devices = two(&log, &[10]);
        devices.push(Rc::new(RefCell::new(Timer(vec![5], log.clone()))));
        assert_eq!(devices.act(&m.sys, 10), None);
        assert_eq!(*log.borrow(), ["timer: 10 at 10", "timer: 5 at 10"]);
    }

    #[test]
    fn a_waveform_comes_after_the_pin_events_even_if_it_happened_first() {
        let m = Mcu::new(&STM32F412RE);
        let log = Log::default();
        let devices = two(&log, &[]);
        let wave = cortexsim_core::f4::Wave::Level(true);
        m.sys.p.f4.wave_events.borrow_mut().push(WaveEvent { cycle: 1, port: 0, pin: 8, wave });
        m.sys.p.f4.pin_events.borrow_mut().push(PinEvent { cycle: 2, port: 1, pin: 4, level: true });
        assert_eq!(deliver(&devices, &m, &log), ["device: pin 4 true", "device: wave 8"]);
    }

    #[test]
    fn a_pin_raised_while_a_byte_is_taken_is_delivered_in_the_same_call() {
        let m = Mcu::new(&STM32F412RE);
        let log = Log::default();
        let devices = after(Raiser { on_uart: true, on_pin: false }, &log);
        m.sys.p.f4.uart_tx.borrow_mut()[1].push(UartByte { cycle: 9, byte: 7 });
        assert_eq!(deliver(&devices, &m, &log), ["device: uart 1 7 9", "device: pin 7 true"]);
    }

    #[test]
    fn a_pin_raised_while_a_pin_event_is_taken_waits_for_the_next_call() {
        let m = Mcu::new(&STM32F412RE);
        let log = Log::default();
        let devices = after(Raiser { on_uart: false, on_pin: true }, &log);
        m.sys.p.f4.pin_events.borrow_mut().push(PinEvent { cycle: 3, port: 1, pin: 4, level: true });
        assert_eq!(deliver(&devices, &m, &log), ["device: pin 4 true"]);
        assert_eq!(deliver(&devices, &m, &log), ["device: pin 7 true"]);
    }

    #[test]
    fn a_pin_driven_from_outside_makes_no_event() {
        let m = Mcu::new(&STM32F412RE);
        let log = Log::default();
        let devices = after(Driver, &log);
        m.sys.p.f4.uart_tx.borrow_mut()[1].push(UartByte { cycle: 9, byte: 7 });
        assert_eq!(deliver(&devices, &m, &log), ["device: uart 1 7 9"]);
        assert!(m.sys.p.f4.level(1, 4));
        assert!(deliver(&devices, &m, &log).is_empty());
    }
}
