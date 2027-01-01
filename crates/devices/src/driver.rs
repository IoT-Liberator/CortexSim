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
    /// Take what the chip sent and drove since the last call and give it to
    /// the devices: the serial bytes first, port by port, then the pin
    /// levels, then the waveforms. `seen` gets each one before they do.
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
        // Taken now: a device may have driven a pin while it got a byte.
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
}
