//! Hardware signals between the F4 models that do not travel over the bus:
//! timer trigger outputs, compare outputs, EXTI and pin edges, DMA request
//! pulses, and the inputs a board or a test sets (analog levels, supply
//! voltages, the random source).
//!
//! A model that listens registers a set of interest bits; an event nobody
//! listens to costs one test and is dropped. Queued events are delivered by
//! `Peripherals::service_due` with the cycle they happened at.
//!
//! New code of this repository.

use super::F4Hub;
use crate::system::System;
use std::cell::{Cell, RefCell};
use std::collections::VecDeque;

/// Shape of a signal change. A pulse is a rising and a falling edge at once.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Edge {
    Rise,
    Fall,
    Pulse,
}

impl Edge {
    pub fn rises(self) -> bool {
        self != Edge::Fall
    }
    pub fn falls(self) -> bool {
        self != Edge::Rise
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HwEvent {
    /// Trigger output of a timer.
    Trgo { timer: u8, edge: Edge },
    /// Compare output (OCx) of an enabled timer channel, 0-based.
    Oc { timer: u8, channel: u8, edge: Edge },
    /// Level change of a pin.
    Pin { port: u8, pin: u8, level: bool },
    /// Selected edge on an EXTI line that is unmasked (interrupt or event).
    Exti { line: u8 },
    /// The clock security system found the HSE dead.
    ClockFail,
}

pub const PIN: u128 = 1 << 100;
pub const EXTI: u128 = 1 << 101;
pub const CLOCK_FAIL: u128 = 1 << 102;

pub const fn trgo_bit(timer: u8) -> u128 {
    1 << timer
}
pub const fn oc_bit(timer: u8, channel: u8) -> u128 {
    1 << (16 + 4 * timer as u32 + channel as u32)
}

impl HwEvent {
    pub fn bit(&self) -> u128 {
        match *self {
            HwEvent::Trgo { timer, .. } => trgo_bit(timer),
            HwEvent::Oc { timer, channel, .. } => oc_bit(timer, channel),
            HwEvent::Pin { .. } => PIN,
            HwEvent::Exti { .. } => EXTI,
            HwEvent::ClockFail => CLOCK_FAIL,
        }
    }
}

pub struct Signals {
    /// Interest of every listener (peripheral base address, bits) and the
    /// OR of all of them.
    listeners: RefCell<Vec<(u32, u128)>>,
    any: Cell<u128>,
    /// Counts changes of `any`.
    version: Cell<u32>,
    queue: RefCell<VecDeque<(u64, HwEvent)>>,
    /// DMA requests that are pulses, latched until a stream takes them (bit
    /// per [`super::dma::TimReq`]).
    pub tim_dma: Cell<u64>,
    /// Controllers (bit 0 DMA1, bit 1 DMA2) with work that waits for no
    /// request: memory-to-memory, FIFO drain or refill, burst beats.
    pub dma_work: Cell<u8>,
    /// Peripheral requests whose stream moved its last item (NDTR reached
    /// 0), bit per [`super::dma::Request`]; the ADC stops requesting there.
    pub dma_last: Cell<u32>,
    /// Bus slots the scheduler asks for events: clocked, and able to have
    /// one. Emptied when a clock gate changes.
    pub scheduled: RefCell<Vec<usize>>,
    /// Voltage at the ADC inputs IN0..IN15 in millivolts (default 0).
    pub adc_mv: RefCell<[u32; 16]>,
    /// VDDA/VREF+ and VBAT in millivolts, die temperature in 0.1 deg C.
    pub vref_mv: Cell<u32>,
    pub vbat_mv: Cell<u32>,
    pub temp_dc: Cell<i32>,
    /// Seed of the deterministic random number source.
    pub rng_seed: Cell<u64>,
    /// PLL48 clock in Hz as RCC makes it (0: off).
    pub pll48_hz: Cell<u32>,
    /// Frequency on MCO1 (PA8, AF0) and MCO2 (PC9, AF0) as RCC makes it,
    /// Hz (0: off). For inspection; no waveform is put on the pins.
    pub mco_hz: Cell<[u32; 2]>,
    /// The next item is the last one of the stream's buffer (NDTR reached
    /// 1), bit per [`super::dma::Request`]; I2C NACKs that byte.
    pub dma_ending: Cell<u32>,
    /// Supply voltage for the PVD, millivolts (change it with
    /// `F4Hub::set_vdd`).
    pub vdd_mv: Cell<u32>,
    /// An EXTI line in event mode (EMR) saw its edge: wakes WFE.
    pub cpu_event: Cell<bool>,
    /// The core went to sleep with WFE (else WFI).
    pub wfe: Cell<bool>,
    /// An RTC alarm, wake-up, tamper or time-stamp edge (standby exit).
    pub rtc_edge: Cell<bool>,
    /// PWR_CR as the low-power entry needs it (PDDS, LPDS, FPDS, ...).
    pub pwr_cr: Cell<u32>,
    /// PWR_CSR SBF/WUF a standby exit leaves for the next reset to show.
    pub standby_flags: Cell<u32>,
    /// A WKUP pin that is enabled rose.
    pub wkup_edge: Cell<bool>,
    /// PWR_CSR wake-up pin enables: bit 0 PA0, 1 PC0, 2 PC1.
    pub wkup_pins: Cell<u8>,
    /// Option byte WDG_SW clear: the watchdog starts by itself at reset.
    pub hw_watchdog: Cell<bool>,
    /// Option bytes: a reset when entering stop / standby.
    pub rst_on_stop: Cell<bool>,
    pub rst_on_standby: Cell<bool>,
}

impl Default for Signals {
    fn default() -> Self {
        Signals {
            listeners: RefCell::default(),
            any: Cell::new(0),
            version: Cell::new(0),
            queue: RefCell::default(),
            tim_dma: Cell::new(0),
            dma_work: Cell::new(0),
            dma_last: Cell::new(0),
            scheduled: RefCell::default(),
            adc_mv: RefCell::new([0; 16]),
            vref_mv: Cell::new(3300),
            vbat_mv: Cell::new(3300),
            temp_dc: Cell::new(250),
            rng_seed: Cell::new(0x0412_0412_0412_0412),
            pll48_hz: Cell::new(0),
            mco_hz: Cell::new([0; 2]),
            dma_ending: Cell::new(0),
            vdd_mv: Cell::new(3300),
            cpu_event: Cell::new(false),
            wfe: Cell::new(false),
            rtc_edge: Cell::new(false),
            pwr_cr: Cell::new(0x8000),
            standby_flags: Cell::new(0),
            wkup_edge: Cell::new(false),
            wkup_pins: Cell::new(0),
            hw_watchdog: Cell::new(false),
            rst_on_stop: Cell::new(false),
            rst_on_standby: Cell::new(false),
        }
    }
}

impl Signals {
    /// Set the events the peripheral at `base` listens to.
    pub fn listen(&self, base: u32, bits: u128) {
        let mut l = self.listeners.borrow_mut();
        match l.iter().position(|e| e.0 == base) {
            Some(i) if l[i].1 == bits => return,
            Some(i) => l[i].1 = bits,
            None if bits == 0 => return,
            None => l.push((base, bits)),
        }
        self.any.set(l.iter().fold(0, |a, e| a | e.1));
        self.version.set(self.version.get().wrapping_add(1));
    }

    pub fn version(&self) -> u32 {
        self.version.get()
    }

    #[inline]
    pub fn wanted(&self, bits: u128) -> bool {
        self.any.get() & bits != 0
    }

    pub fn emit(&self, sys: &System, cycle: u64, ev: HwEvent) {
        if self.wanted(ev.bit()) {
            self.queue.borrow_mut().push_back((cycle, ev));
            sys.request_resched();
        }
    }

    pub fn pop(&self) -> Option<(u64, HwEvent)> {
        self.queue.borrow_mut().pop_front()
    }

    /// Drop everything queued: the models are stopped.
    pub fn discard(&self) {
        self.queue.borrow_mut().clear();
    }

    /// Listener `i` (base address, interest).
    pub fn listener(&self, i: usize) -> Option<(u32, u128)> {
        self.listeners.borrow().get(i).copied()
    }

    /// Latch a DMA request pulse.
    pub fn tim_dma_pulse(&self, sys: &System, bit: u32) {
        self.tim_dma.set(self.tim_dma.get() | 1 << bit);
        sys.request_resched();
    }
}

/// PVD threshold in millivolts for PWR_CR.PLS (RM0402 §5.4.1).
fn pvd_mv(pls: u32) -> u32 {
    2200 + 100 * pls
}

impl F4Hub {
    /// PVDO: the PVD is on and VDD is below its threshold. The hysteresis
    /// (about 100 mV) is left out.
    pub fn pvdo(&self) -> bool {
        let cr = self.sig.pwr_cr.get();
        cr & (1 << 4) != 0 && self.sig.vdd_mv.get() < pvd_mv((cr >> 5) & 7)
    }

    /// Change the supply voltage; a crossing of the PVD threshold is an
    /// edge on EXTI line 16 (rising when the supply drops below it).
    pub fn set_vdd(&self, sys: &System, mv: u32) {
        let old = self.pvdo();
        self.sig.vdd_mv.set(mv);
        self.pvd_changed(sys, old);
    }

    pub(crate) fn pvd_changed(&self, sys: &System, old: bool) {
        let new = self.pvdo();
        if new != old {
            self.exti_level(sys, 16, new);
        }
    }

    /// An internal EXTI input changed to `level`.
    fn exti_level(&self, sys: &System, line: u8, level: bool) {
        let sel = {
            let e = self.exti.borrow();
            if level { e.rtsr } else { e.ftsr }
        };
        if sel & (1 << line) != 0 {
            self.exti_raise(sys, line);
        }
    }

    /// Pin of a timer signal (channel 0-3 CHx, 4-6 CHxN, 8 ETR, 9 BKIN) as
    /// the alternate functions route it now: its level, None if no pin
    /// carries it.
    pub fn timer_input(&self, timer: u8, signal: u8) -> Option<bool> {
        self.timer_pins
            .get()
            .iter()
            .find(|t| t.timer == timer && t.channel == signal && self.pin_timer(t.port, t.pin) == Some((timer, signal)))
            .map(|t| self.level(t.port, t.pin))
    }
}
