//! STM32F0 timers of the F030x8: TIM1 (RM0360 §13), TIM3 (§14), TIM6
//! (§15), TIM14 (§16), TIM15/16/17 (§17).
//!
//! Counting up, down and centre-aligned, prescaler and auto-reload with
//! preload, repetition counter, one-pulse mode, all output-compare modes,
//! complementary outputs with dead time, off-states and idle states, break
//! (pin and software) with automatic re-enable, input capture with filter
//! and prescaler, the slave modes driven by the timer's own inputs (reset,
//! gated, trigger, external clock 1), TRGO and CC4 towards the ADC, DMA
//! requests and DMA bursts.
//!
//! The counter is brought up to date by jumping from event to event; only
//! events somebody waits for are scheduled. Outputs are published as
//! [`Wave`]s; `timer_pins` channels 4-6 are the complementary outputs and
//! 7 is the break input.
//!
//! Reported: triggers from other timers (ITRx), encoder modes, the ETR
//! input, OCREF clear, preloaded control bits (CCPC), the TI1 XOR, the
//! TIM14 input remap.

use std::cell::Cell;

use super::{min_event, Req, BKIN};
use crate::f4::{Clocks, Domain};
use crate::soc::Wave;
use crate::peripherals::Peripheral;
use crate::system::System;

/// Bus hypotheses for sensitivity tests on a few unimplemented timer offsets.
/// RM0360 Rev 5 tables 51, 53 and 58 specify no register at these offsets
/// and give no readback guarantee. These experiments provide no register storage.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum TimerBusMode {
    /// Pass accesses to the ordinary timer model and its strict checks.
    /// Selecting this mode clears earlier overrides. A subsequent call
    /// to [`TimerBus::set_read_value`] can still override a specific read.
    #[default]
    Strict,
    /// Return zero for the observed word probes.
    ReadZero,
    /// Set only bit 0 to test for a dependency on that bit.
    ReadBit0,
    /// Return all ones to expose dependencies on the read value.
    ReadHigh,
}

enum ProbeAccess {
    ReadOnly,
    ReadAndWriteZero,
}

// Observed aligned word probes. The comments name the registers other
// timer instances have at the same offsets.
const PROBES: [(u32, ProbeAccess); 5] = [
    (0x4000_1008, ProbeAccess::ReadOnly),         // TIM6  + SMCR
    (0x4000_2004, ProbeAccess::ReadAndWriteZero), // TIM14 + CR2
    (0x4000_2008, ProbeAccess::ReadOnly),         // TIM14 + SMCR
    (0x4001_4408, ProbeAccess::ReadAndWriteZero), // TIM16 + SMCR
    (0x4001_4808, ProbeAccess::ReadAndWriteZero), // TIM17 + SMCR
];

/// Optional per-chip bus experiment for clocked, aligned 32-bit accesses.
/// Zero writes at the three observed write offsets have no timer effects.
/// All other writes still take the normal strict path, even in ReadHigh mode.
#[derive(Default)]
pub struct TimerBus {
    mode: Cell<TimerBusMode>,
    reads: [Cell<Option<u32>>; PROBES.len()],
    starts: [Cell<u64>; 18],
    counts: [Cell<(u64, u64)>; PROBES.len()],
}

impl TimerBus {
    /// Select a common baseline, clearing all per-word read overrides.
    /// Access and counter-start counts remain cumulative.
    pub fn set_mode(&self, mode: TimerBusMode) {
        self.mode.set(mode);
        for value in &self.reads {
            value.set(None);
        }
    }

    /// Override reads at one clocked word, leaving write handling and
    /// every other address unchanged. Returns false outside the probe set.
    pub fn set_read_value(&self, address: u32, value: u32) -> bool {
        let Some(i) = Self::probe(address) else { return false };
        self.reads[i].set(Some(value));
        true
    }

    /// Count CR1 writes that raised CEN on this timer, in every mode.
    /// Hardware triggers and writes that leave CEN high are excluded.
    pub fn counter_starts(&self, timer: u8) -> Option<u64> {
        match timer {
            1 | 3 | 6 | 14..=17 => Some(self.starts[timer as usize].get()),
            _ => None,
        }
    }

    fn probe(address: u32) -> Option<usize> {
        PROBES.iter().position(|&(a, _)| a == address)
    }

    /// Cumulative (reads, zero writes) accepted by the experiment across
    /// mode changes, or None for addresses outside its scope.
    pub fn counts(&self, address: u32) -> Option<(u64, u64)> {
        Some(self.counts[Self::probe(address)?].get())
    }

    pub(super) fn read(&self, address: u32) -> Option<u32> {
        let i = Self::probe(address)?;
        let value = self.reads[i].get().or_else(|| match self.mode.get() {
            TimerBusMode::Strict => None,
            TimerBusMode::ReadZero => Some(0),
            TimerBusMode::ReadBit0 => Some(1),
            TimerBusMode::ReadHigh => Some(u32::MAX),
        })?;
        let (reads, writes) = self.counts[i].get();
        self.counts[i].set((reads + 1, writes));
        Some(value)
    }

    pub(super) fn write(&self, address: u32, value: u32) -> bool {
        if self.mode.get() == TimerBusMode::Strict || value != 0 {
            return false;
        }
        let Some(i) = Self::probe(address) else { return false };
        if matches!(PROBES[i].1, ProbeAccess::ReadOnly) {
            return false;
        }
        let (reads, writes) = self.counts[i].get();
        self.counts[i].set((reads, writes + 1));
        true
    }
}

const CEN: u32 = 1;
const UDIS: u32 = 1 << 1;
const URS: u32 = 1 << 2;
const OPM: u32 = 1 << 3;
const DIR: u32 = 1 << 4;
const ARPE: u32 = 1 << 7;

const UIF: u32 = 1;
const COMIF: u32 = 1 << 5;
const TIF: u32 = 1 << 6;
const BIF: u32 = 1 << 7;

const MOE: u32 = 1 << 15;
const AOE: u32 = 1 << 14;
const BKP: u32 = 1 << 13;
const BKE: u32 = 1 << 12;
const OSSR: u32 = 1 << 11;
const OSSI: u32 = 1 << 10;

/// Which registers and bits an instance has.
#[derive(Clone, Copy)]
struct Caps {
    ch: usize,
    /// Channels with a complementary output (0: no BDTR, RCR).
    compl: usize,
    slave: bool,
    center: bool,
    cr2: u32,
    dier: u32,
}

fn caps(index: u8) -> Caps {
    let c = |ch, compl, slave, center, cr2, dier| Caps { ch, compl, slave, center, cr2, dier };
    match index {
        1 => c(4, 3, true, true, 0x7FFD, 0x7FFF),
        3 => c(4, 0, true, true, 0x00F8, 0x5F5F),
        6 => c(0, 0, false, false, 0, 0x0101),
        14 => c(1, 0, false, false, 0, 0x0003),
        15 => c(2, 1, true, false, 0x077D, 0x67E7),
        _ => c(1, 1, false, false, 0x030D, 0x03A3),
    }
}

/// The DMA request line of an event (RM0360 table 26); None: not wired.
fn request(index: u8, ev: Ev) -> Option<Req> {
    Some(match (index, ev) {
        (1, Ev::Cc(0)) => Req::Tim1Ch1,
        (1, Ev::Cc(1)) => Req::Tim1Ch2,
        (1, Ev::Cc(2)) => Req::Tim1Ch3,
        (1, Ev::Cc(3)) => Req::Tim1Ch4,
        (1, Ev::Up) => Req::Tim1Up,
        (1, Ev::Trig) => Req::Tim1Trig,
        (1, Ev::Com) => Req::Tim1Com,
        (3, Ev::Cc(0)) => Req::Tim3Ch1,
        (3, Ev::Cc(2)) => Req::Tim3Ch3,
        (3, Ev::Cc(3)) => Req::Tim3Ch4,
        (3, Ev::Up) => Req::Tim3Up,
        (3, Ev::Trig) => Req::Tim3Trig,
        (6, Ev::Up) => Req::Tim6Up,
        (15, Ev::Cc(0)) => Req::Tim15Ch1,
        (15, Ev::Up) => Req::Tim15Up,
        (15, Ev::Trig) => Req::Tim15Trig,
        (15, Ev::Com) => Req::Tim15Com,
        (16, Ev::Cc(0)) => Req::Tim16Ch1,
        (16, Ev::Up) => Req::Tim16Up,
        (17, Ev::Cc(0)) => Req::Tim17Ch1,
        (17, Ev::Up) => Req::Tim17Up,
        _ => return None,
    })
}

#[derive(Clone, Copy, PartialEq)]
enum Ev {
    Cc(usize),
    Up,
    Trig,
    Com,
}

impl Ev {
    fn dier(self) -> u32 {
        match self {
            Ev::Up => 1 << 8,
            Ev::Cc(c) => 1 << (9 + c),
            Ev::Com => 1 << 13,
            Ev::Trig => 1 << 14,
        }
    }
}

/// A filtered input: accepted level and a change waiting for the filter.
#[derive(Clone, Copy, Default)]
struct Input {
    level: bool,
    pending: Option<(u64, bool)>,
}

/// What the published waves were computed from.
type Sig = ([u32; 8], [u32; 4], [bool; 4]);

pub struct Tim {
    index: u8,
    base: u32,
    irqs: [u16; 2],
    caps: Caps,
    cr1: u32,
    cr2: u32,
    smcr: u32,
    dier: u32,
    sr: u32,
    ccmr: [u32; 2],
    ccer: u32,
    cnt: u32,
    psc: u32,
    psc_act: u32,
    arr: u32,
    arr_act: u32,
    rcr: u32,
    rep: u32,
    ccr: [u32; 4],
    ccr_act: [u32; 4],
    bdtr: u32,
    dcr: u32,
    burst: u32,
    /// OCxREF of the modes that keep state (0-3).
    held: [bool; 4],
    /// OCxREF as last seen, for TRGO edges.
    refs: [bool; 4],
    /// Prescaler counter.
    psc_cnt: u64,
    /// Timer clock anchor: cycle, ticks accounted since, clock tree then.
    t0: u64,
    n0: u64,
    clk: Clocks,
    /// TI1-TI4 and BKIN.
    input: [Input; 5],
    ic_cnt: [u32; 4],
    sig: Option<Sig>,
}

impl Tim {
    pub fn new(index: u8, base: u32, irqs: &[u16]) -> Self {
        let up = irqs.first().copied().unwrap_or(0xFFFF);
        Tim {
            index, base,
            irqs: [up, irqs.get(1).copied().unwrap_or(up)],
            caps: caps(index),
            cr1: 0, cr2: 0, smcr: 0, dier: 0, sr: 0, ccmr: [0; 2], ccer: 0, cnt: 0,
            psc: 0, psc_act: 0, arr: 0xFFFF, arr_act: 0xFFFF, rcr: 0, rep: 0,
            ccr: [0; 4], ccr_act: [0; 4], bdtr: 0, dcr: 0, burst: 0,
            held: [false; 4], refs: [false; 4], psc_cnt: 0,
            t0: 0, n0: 0, clk: super::rcc::RESET_CLOCKS,
            input: Default::default(), ic_cnt: [0; 4], sig: None,
        }
    }

    // ---- configuration views -------------------------------------------

    fn cc(&self, c: usize) -> u32 {
        self.ccmr[c / 2] >> (8 * (c % 2)) & 0xFF
    }
    fn is_out(&self, c: usize) -> bool {
        self.cc(c) & 3 == 0
    }
    fn mode(&self, c: usize) -> u32 {
        self.cc(c) >> 4 & 7
    }
    fn ccer_bits(&self, c: usize) -> u32 {
        self.ccer >> (4 * c) & 15
    }
    fn center(&self) -> bool {
        self.cr1 & 0x60 != 0
    }
    fn down(&self) -> bool {
        self.cr1 & DIR != 0
    }
    fn sms(&self) -> u32 {
        self.smcr & 7
    }
    /// The input (TI index) and polarity channel of the selected trigger.
    fn trigger_input(&self) -> Option<usize> {
        match self.smcr >> 4 & 7 {
            4 | 5 => Some(0),
            6 => Some(1),
            _ => None,
        }
    }
    /// The counter counts the timer clock.
    fn counting(&self) -> bool {
        self.cr1 & CEN != 0
            && match self.sms() {
                7 => false,
                5 => self.trigger_input().map_or(false, |i| self.input[i].level != (self.ccer_bits(i) & 2 != 0)),
                _ => true,
            }
    }

    // ---- outputs --------------------------------------------------------

    fn ocref(&self, c: usize) -> bool {
        let (cnt, ccr) = (self.cnt, self.ccr_act[c]);
        let pwm1 = if self.down() { cnt <= ccr } else { cnt < ccr };
        match self.mode(c) {
            4 => false,
            5 => true,
            6 => pwm1,
            7 => !pwm1,
            _ => self.held[c],
        }
    }

    fn dead_ticks(&self) -> u64 {
        let d = self.bdtr as u64 & 0xFF;
        let t = match d >> 5 {
            0..=3 => d,
            4 | 5 => (64 + (d & 0x3F)) * 2,
            6 => (32 + (d & 0x1F)) * 8,
            _ => (32 + (d & 0x1F)) * 16,
        };
        t << (self.cr1 >> 8 & 3)
    }

    /// OCxREF as a wave: (steady level) or (start, length, period) of its
    /// high phase in counter steps from the start of the period.
    fn ref_shape(&self, c: usize) -> Result<bool, (u64, u64, u64)> {
        if self.mode(c) < 6 || !self.counting() || self.arr_act == 0 {
            return Ok(self.ocref(c));
        }
        let (arr, ccr) = (self.arr_act as u64, self.ccr_act[c] as u64);
        let (start, len, per) = if self.center() {
            ((2 * arr).saturating_sub(ccr), 2 * ccr, 2 * arr)
        } else if self.down() {
            (arr.saturating_sub(ccr), ccr + 1, arr + 1)
        } else {
            (0, ccr, arr + 1)
        };
        let inv = self.mode(c) == 7;
        if len == 0 || len >= per {
            return Ok((len != 0) != inv);
        }
        Err(if inv { ((start + len) % per, per - len, per) } else { (start, len, per) })
    }

    /// Waves of OCx and OCxN (Table 45 / 50).
    fn waves(&self, sys: &System, c: usize, cycle: u64) -> (Wave, Wave) {
        let b = self.ccer_bits(c);
        let (e, p, ne, np) = (b & 1 != 0, b & 2 != 0, b & 4 != 0 && c < self.caps.compl, b & 8 != 0);
        let off = Wave::Level(false);
        if !self.is_out(c) || !(e || ne) {
            return (off, off);
        }
        if self.caps.compl != 0 && self.bdtr & MOE == 0 {
            if self.bdtr & OSSI == 0 {
                return (off, off);
            }
            let ois = |k: usize| Wave::Level(self.cr2 >> (8 + 2 * c + k) & 1 != 0);
            return (ois(0), if c < self.caps.compl { ois(1) } else { off });
        }
        let clocks = super::clocks(sys);
        let tick = |n: u64| (n as u128 * super::PS / clocks.tim1 as u128) as u64;
        let step = self.psc_act as u64 + 1;
        let dt = if e && ne { self.dead_ticks() } else { 0 };
        let make = |comp: bool, pol: bool| match self.ref_shape(c) {
            Ok(l) => Wave::Level(l ^ comp ^ pol),
            Err((start, len, per)) => {
                let (mut from, mut high, period) = (start * step, len * step, per * step);
                if comp {
                    (from, high) = (from + high, period - high);
                }
                // Dead time delays the active edge.
                if high <= dt {
                    return Wave::Level(pol);
                }
                (from, high) = (from + dt, high - dt);
                if pol {
                    (from, high) = (from + high, period - high);
                }
                let pos = if self.center() && self.down() {
                    2 * self.arr_act as u64 - self.cnt as u64
                } else if self.down() {
                    (self.arr_act as u64).saturating_sub(self.cnt as u64)
                } else {
                    self.cnt as u64
                };
                // Time since the last such edge.
                let since = (pos * step + self.psc_cnt + 2 * period - from % period) % period;
                let now = sys.p.soc.ps(cycle);
                let rise = if now >= tick(since) { now - tick(since) } else { now + tick(period - since) };
                Wave::Periodic { rise_ps: rise, period_ps: tick(period), high_ps: tick(high) }
            }
        };
        let main = if e { make(false, p) } else if self.bdtr & OSSR != 0 { Wave::Level(p) } else { off };
        // Alone, OCxN follows OCxREF without the complement.
        let n = if ne { make(e, np) } else if c < self.caps.compl && self.bdtr & OSSR != 0 { Wave::Level(np) } else { off };
        (main, n)
    }

    fn publish(&mut self, sys: &System, cycle: u64) {
        if self.caps.ch == 0 {
            return;
        }
        let mut lv = [false; 4];
        for (c, l) in lv.iter_mut().enumerate().take(self.caps.ch) {
            // For PWM on a running counter the level is part of the wave.
            *l = matches!(self.ref_shape(c), Ok(true));
        }
        let dir = if self.center() { 0 } else { self.cr1 & DIR };
        let sig = (
            [self.cr1 & 0x360 | dir | u32::from(self.counting()), self.psc_act, self.arr_act, self.ccmr[0], self.ccmr[1], self.ccer, self.bdtr, self.cr2],
            self.ccr_act,
            lv,
        );
        if self.sig == Some(sig) {
            return;
        }
        self.sig = Some(sig);
        for c in 0..self.caps.ch {
            let (a, b) = self.waves(sys, c, cycle);
            sys.p.f4.set_tim_wave(&sys.p.soc, self.index, c as u8, cycle, a);
            if c < self.caps.compl {
                sys.p.f4.set_tim_wave(&sys.p.soc, self.index, super::CHN + c as u8, cycle, b);
            }
        }
    }

    // ---- events ---------------------------------------------------------

    fn update_irq(&self, sys: &System) {
        let p = self.sr & self.dier;
        if self.irqs[0] == self.irqs[1] {
            sys.p.soc.irq_level(sys, self.irqs[0], self.base, p & 0xFF != 0);
        } else {
            sys.p.soc.irq_level(sys, self.irqs[0], self.base, p & 0xE1 != 0);
            sys.p.soc.irq_level(sys, self.irqs[1], self.base + 1, p & 0x1E != 0);
        }
    }

    fn dma(&self, sys: &System, ev: Ev) {
        if self.dier & ev.dier() != 0 {
            if let Some(r) = request(self.index, ev) {
                sys.p.f0.dma_event(sys, r, (self.dcr >> 8 & 31) + 1);
            }
        }
    }

    /// EXTSEL value of this timer's TRGO.
    fn trgo_sel(&self) -> Option<u8> {
        match self.index { 1 => Some(0), 3 => Some(3), 15 => Some(4), _ => None }
    }
    fn adc_wants(&self, sys: &System, sel: Option<u8>) -> bool {
        sel.is_some_and(|s| sys.p.f0.adc_ext.get() == s + 1)
    }
    fn trgo(&self, sys: &System, cycle: u64, mms: u32) {
        if self.cr2 >> 4 & 7 == mms {
            self.adc_event(sys, cycle, self.trgo_sel());
        }
    }
    fn adc_event(&self, sys: &System, cycle: u64, sel: Option<u8>) {
        if self.adc_wants(sys, sel) {
            sys.p.f0.adc_trig.borrow_mut().push((cycle, sel.unwrap()));
            sys.request_resched();
        }
    }

    /// Update event: preloads become active. `soft`: by UG or a slave
    /// reset, which URS keeps from setting UIF.
    fn update_event(&mut self, sys: &System, cycle: u64, soft: bool) {
        self.rep = self.rcr;
        if self.cr1 & UDIS != 0 {
            return;
        }
        self.psc_act = self.psc;
        self.arr_act = self.arr;
        self.ccr_act = self.ccr_loaded();
        if !(soft && self.cr1 & URS != 0) {
            self.sr |= UIF;
            self.dma(sys, Ev::Up);
            if self.cr2 & 1 << 3 != 0 {
                (0..self.caps.ch).for_each(|c| self.dma(sys, Ev::Cc(c)));
            }
        }
        if self.cr1 & OPM != 0 && !soft {
            self.cr1 &= !CEN;
        }
        if self.bdtr & AOE != 0 && !self.breaking(sys) {
            self.bdtr |= MOE;
        }
        self.trgo(sys, cycle, 2);
    }

    /// CCR values an update loads; an input channel keeps its capture.
    fn ccr_loaded(&self) -> [u32; 4] {
        let mut v = self.ccr_act;
        for c in 0..self.caps.ch {
            if self.is_out(c) {
                v[c] = self.ccr[c];
            }
        }
        v
    }

    fn compare_match(&mut self, sys: &System, cycle: u64, c: usize, flag: bool) {
        self.held[c] = match self.mode(c) {
            1 => true,
            2 => false,
            3 => !self.held[c],
            _ => self.held[c],
        };
        if flag {
            self.sr |= 2 << c;
            if self.cr2 & 1 << 3 == 0 {
                self.dma(sys, Ev::Cc(c));
            }
            if c == 0 {
                self.trgo(sys, cycle, 3);
            }
            if c == 3 && self.index == 1 {
                self.adc_event(sys, cycle, Some(1));
            }
        }
    }

    /// Counter steps to the end of the current sweep.
    fn to_boundary(&self) -> u64 {
        let (cnt, arr) = (self.cnt as u64, self.arr_act as u64);
        match (self.center(), self.down()) {
            (true, false) if cnt < arr => arr - cnt,
            (false, false) if cnt <= arr => arr - cnt + 1,
            (_, false) => 0x1_0000 - cnt,
            (true, true) => cnt.max(1),
            (false, true) => cnt + 1,
        }
    }

    /// Counter steps to the next compare match or the boundary.
    fn to_event(&self) -> u64 {
        let mut d = self.to_boundary();
        for c in (0..self.caps.ch).filter(|&c| self.is_out(c)) {
            let (cnt, ccr) = (self.cnt, self.ccr_act[c]);
            if self.down() && ccr < cnt {
                d = d.min((cnt - ccr) as u64);
            } else if !self.down() && ccr > cnt {
                d = d.min((ccr - cnt) as u64);
            }
        }
        d
    }

    /// Move the counter `steps` (at most to the next event) and act there.
    fn step(&mut self, sys: &System, cycle: u64, steps: u64) {
        let boundary = steps == self.to_boundary();
        let was_down = self.down();
        let mut uev = false;
        if was_down {
            if boundary && !self.center() {
                self.cnt = self.arr_act;
                uev = true;
            } else {
                self.cnt = self.cnt.saturating_sub(steps as u32);
            }
        } else {
            let over = self.cnt <= self.arr_act;
            self.cnt += steps as u32;
            if boundary && !self.center() || self.cnt > 0xFFFF {
                self.cnt = 0;
                uev = over;
            }
        }
        if boundary && self.center() {
            self.cr1 ^= DIR;
            uev = true;
        }
        if uev {
            // CCR above ARR never matches: its flag comes at the overflow.
            for c in 0..self.caps.ch {
                if self.is_out(c) && self.ccr_act[c] > self.arr_act {
                    self.sr |= 2 << c;
                }
            }
            if self.rep == 0 {
                self.update_event(sys, cycle, false);
            } else {
                self.rep -= 1;
            }
        }
        for c in 0..self.caps.ch {
            if self.is_out(c) && self.ccr_act[c] == self.cnt {
                let flag = match self.cr1 >> 5 & 3 {
                    1 => was_down,
                    2 => !was_down,
                    _ => true,
                };
                self.compare_match(sys, cycle, c, flag);
            }
        }
        self.after(sys, cycle);
    }

    /// OCxREF edges to TRGO, then outputs and interrupts.
    fn after(&mut self, sys: &System, cycle: u64) {
        for c in 0..self.caps.ch {
            let r = self.ocref(c);
            if r && !self.refs[c] {
                self.trgo(sys, cycle, 4 + c as u32);
            }
            self.refs[c] = r;
        }
        self.publish(sys, cycle);
        self.update_irq(sys);
    }

    /// Whether somebody waits for (updates, compare matches).
    fn wants(&self, sys: &System) -> (bool, bool) {
        let mms = self.cr2 >> 4 & 7;
        let trgo = self.adc_wants(sys, self.trgo_sel());
        let out = |c: usize| self.is_out(c) && self.ccer_bits(c) & 5 != 0;
        let pending = self.psc != self.psc_act || self.arr != self.arr_act || self.ccr_loaded() != self.ccr_act;
        let any_out = (0..self.caps.ch).any(out);
        let up = self.dier & 0x101 != 0
            || self.cr1 & OPM != 0
            || any_out && (pending || self.bdtr & (AOE | MOE) == AOE)
            || trgo && mms == 2
            || self.cr2 & 1 << 3 != 0 && self.dier & 0x1E00 != 0;
        let cc = self.dier & 0x1E1E != 0
            || (0..self.caps.ch).any(|c| out(c) && (1..=3).contains(&self.mode(c)))
            || trgo && mms >= 3
            || self.adc_wants(sys, Some(1)) && self.index == 1;
        (up, cc)
    }

    fn event_cycle(&self, sys: &System, ticks: u64) -> u64 {
        sys.p.soc.clocks.borrow().cycles_for_ticks(Domain::Tim1, self.t0, ticks)
    }

    /// Feed `n` timer clocks to the prescaler, the last at cycle `now`.
    fn clock(&mut self, sys: &System, now: u64, mut n: u64) {
        let ext = self.sms() == 7;
        while (self.counting() || ext && self.cr1 & CEN != 0) && self.arr_act != 0 {
            let per = self.psc_act as u64 + 1;
            // Whole periods nobody watches.
            let period = per * if self.center() { 2 * self.arr_act as u64 } else { self.arr_act as u64 + 1 };
            let idle = self.wants(sys) == (false, false) && self.rcr == 0 && self.psc == self.psc_act
                && self.arr == self.arr_act && self.ccr_loaded() == self.ccr_act && self.cnt <= self.arr_act;
            if idle && n > 2 * period {
                let k = n / period - 1;
                n -= k * period;
                if self.cr1 & UDIS == 0 {
                    self.sr |= UIF;
                }
                for c in 0..self.caps.ch {
                    if self.is_out(c) {
                        self.sr |= 2 << c;
                    }
                }
            }
            let steps = (self.psc_cnt + n) / per;
            let d = self.to_event();
            if steps < d {
                self.psc_cnt = (self.psc_cnt + n) % per;
                if self.down() { self.cnt -= steps as u32 } else { self.cnt += steps as u32 }
                break;
            }
            n -= d * per - self.psc_cnt;
            self.psc_cnt = 0;
            let cycle = if ext { now } else { self.event_cycle(sys, self.n0 - n).min(now) };
            self.step(sys, cycle, d);
        }
    }

    fn count_to(&mut self, sys: &System, now: u64) {
        let total = sys.p.soc.clocks.borrow().ticks_between(Domain::Tim1, self.t0, now);
        let n = total.saturating_sub(self.n0);
        self.n0 = total;
        if self.sms() != 7 && n > 0 {
            self.clock(sys, now, n);
        }
        let clk = super::clocks(sys);
        if clk != self.clk {
            (self.clk, self.t0, self.n0) = (clk, now, 0);
            self.sig = None;
            self.publish(sys, now);
        }
    }

    /// Bring everything to `now`: pin edges in time order between counts.
    fn advance(&mut self, sys: &System, now: u64) {
        loop {
            let edge = {
                let mut q = sys.p.f0.edges.borrow_mut();
                q.iter().position(|e| e.timer == self.index).map(|i| q.remove(i))
            };
            let Some(e) = edge else { break };
            self.filters(sys, e.cycle);
            self.count_to(sys, e.cycle);
            let i = if e.channel == BKIN { 4 } else { e.channel as usize };
            let d = self.filter_cycles(sys, i, e.cycle);
            let inp = &mut self.input[i];
            inp.pending = (inp.level != e.level).then_some((e.cycle + d, e.level));
        }
        self.filters(sys, now);
        self.count_to(sys, now);
        self.update_irq(sys);
    }

    /// Input changes whose filter delay ended by `now`.
    fn filters(&mut self, sys: &System, now: u64) {
        while let Some((i, at, level)) = (0..5)
            .filter_map(|i| self.input[i].pending.map(|(at, l)| (i, at, l)))
            .filter(|x| x.1 <= now)
            .min_by_key(|x| x.1)
        {
            self.count_to(sys, at);
            self.input[i] = Input { level, pending: None };
            if i == 4 {
                if self.breaking(sys) {
                    self.do_break(sys, at);
                }
            } else {
                self.input_edge(sys, at, i, level);
            }
        }
    }

    /// Delay of the ICxF filter in cycles (§13.4.7).
    fn filter_cycles(&self, sys: &System, i: usize, at: u64) -> u64 {
        if i >= self.caps.ch || self.is_out(i) {
            return 0;
        }
        let dts = 1u64 << (self.cr1 >> 8 & 3);
        let t = match self.cc(i) >> 4 & 15 {
            0 => 0,
            f @ 1..=3 => 1 << f,
            f => {
                let (div, n) = [(2, 6), (2, 8), (4, 6), (4, 8), (8, 6), (8, 8), (16, 5), (16, 6), (16, 8), (32, 5), (32, 6), (32, 8)][f as usize - 4];
                div * n * dts
            }
        };
        sys.p.soc.clocks.borrow().cycles_for_ticks(Domain::Tim1, at, t) - at
    }

    fn input_edge(&mut self, sys: &System, at: u64, ti: usize, level: bool) {
        // Polarity: P 0 rising, P 1 falling, P and NP both edges.
        let hit = |b: u32| if b & 0xA == 0xA { true } else { level != (b & 2 != 0) };
        for c in 0..self.caps.ch {
            let src = match self.cc(c) & 3 { 1 => c, 2 => c ^ 1, _ => continue };
            if src != ti || self.ccer_bits(c) & 1 == 0 || !hit(self.ccer_bits(c)) {
                continue;
            }
            self.ic_cnt[c] += 1;
            if self.ic_cnt[c] >= 1 << (self.cc(c) >> 2 & 3) {
                self.ic_cnt[c] = 0;
                self.capture(sys, c);
            }
        }
        if self.trigger_input() == Some(ti) && self.sms() != 0 {
            let any_edge = self.smcr >> 4 & 7 == 4;
            if any_edge || hit(self.ccer_bits(ti)) {
                if self.sms() != 5 {
                    self.sr |= TIF;
                    self.dma(sys, Ev::Trig);
                }
                match self.sms() {
                    4 => self.reinit(sys, at),
                    6 => self.cr1 |= CEN,
                    7 => self.clock(sys, at, 1),
                    _ => {}
                }
            }
        }
        self.after(sys, at);
        sys.request_resched();
    }

    fn capture(&mut self, sys: &System, c: usize) {
        self.ccr[c] = self.cnt;
        self.ccr_act[c] = self.cnt;
        if self.sr & 2 << c != 0 {
            self.sr |= 1 << (9 + c);
        }
        self.sr |= 2 << c;
        self.dma(sys, Ev::Cc(c));
    }

    /// Restart the counter with an update event (UG, slave reset).
    fn reinit(&mut self, sys: &System, at: u64) {
        if self.center() {
            self.cr1 &= !DIR;
        }
        self.psc_cnt = 0;
        self.update_event(sys, at, true);
        self.cnt = if self.down() { self.arr_act } else { 0 };
        self.sig = None;
    }

    // ---- break ----------------------------------------------------------

    /// The break input is enabled and at its active level.
    fn breaking(&self, sys: &System) -> bool {
        if self.bdtr & BKE == 0 {
            return false;
        }
        let hub = &sys.p.f4;
        let pin = hub.timer_pins.get().iter().find(|t| t.timer == self.index && t.channel == BKIN && hub.pin_timer(t.port, t.pin) == Some((self.index, BKIN)));
        // Not routed to a pin: the input rests inactive.
        pin.is_some_and(|t| hub.level(t.port, t.pin) == (self.bdtr & BKP != 0))
    }
    fn do_break(&mut self, sys: &System, at: u64) {
        self.bdtr &= !MOE;
        self.sr |= BIF;
        self.after(sys, at);
    }

    // ---- registers ------------------------------------------------------

    fn read_reg(&mut self, sys: &System, offset: u32) -> u32 {
        let k = self.caps;
        match offset {
            0x00 => self.cr1,
            0x04 if k.cr2 != 0 => self.cr2,
            0x08 if k.slave => self.smcr,
            0x0C => self.dier,
            0x10 => self.sr,
            0x14 => 0,
            0x18 if k.ch > 0 => self.ccmr[0],
            0x1C if k.ch > 2 => self.ccmr[1],
            0x20 if k.ch > 0 => self.ccer,
            0x24 => self.cnt,
            0x28 => self.psc,
            0x2C => self.arr,
            0x30 if k.compl > 0 => self.rcr,
            0x34..=0x40 if (offset as usize - 0x34) / 4 < k.ch => {
                let c = (offset as usize - 0x34) / 4;
                if self.is_out(c) {
                    return self.ccr[c];
                }
                self.sr &= !(2 << c); // reading a capture clears its flag
                self.ccr_act[c]
            }
            0x44 if k.compl > 0 => self.bdtr,
            0x48 if self.has_burst() => self.dcr,
            0x4C if self.has_burst() => {
                let o = self.burst_offset();
                self.read_reg(sys, o)
            }
            0x50 if self.index == 14 => 0,
            _ => {
                sys.strict_unmodelled(self.base + offset, false);
                0
            }
        }
    }

    fn has_burst(&self) -> bool {
        !matches!(self.index, 6 | 14)
    }
    /// Register a DMAR access goes to; steps through the burst.
    fn burst_offset(&mut self) -> u32 {
        let o = ((self.dcr & 31) + self.burst) * 4;
        self.burst = if self.burst >= self.dcr >> 8 & 31 { 0 } else { self.burst + 1 };
        if o >= 0x48 { 0x54 } else { o }
    }

    fn write_reg(&mut self, sys: &System, now: u64, offset: u32, v: u32) {
        let k = self.caps;
        let v = v & 0xFFFF;
        let bad = |c: bool| {
            if c {
                sys.strict_unmodelled(self.base + offset, true);
            }
        };
        let lock = self.bdtr >> 8 & 3;
        match offset {
            0x00 => {
                let mask = 0x8F | if k.ch > 0 { 0x300 } else { 0 } | if k.center { 0x70 } else { 0 };
                bad(v & !mask != 0);
                let v = v & mask;
                let was = self.cr1;
                // DIR is read-only in centre-aligned mode.
                self.cr1 = if v & 0x60 != 0 && was & 0x60 != 0 { v & !DIR | was & DIR } else { v };
                bad(was & CEN != 0 && (was ^ v) & 0x60 != 0 && was & 0x60 == 0);
                if v & CEN != 0 && was & CEN == 0 {
                    let starts = &sys.p.f0.timer_bus.starts[self.index as usize];
                    starts.set(starts.get() + 1);
                    self.trgo(sys, now, 1);
                }
            }
            0x04 if k.cr2 != 0 => {
                bad(v & !k.cr2 != 0 || v & 1 != 0 || v & 1 << 7 != 0);
                let keep = if lock >= 1 { 0x7F00 } else { 0 };
                self.cr2 = v & k.cr2 & !keep | self.cr2 & keep;
            }
            0x08 if k.slave => {
                let sms = v & 7;
                // ITRx and ETR triggers, encoder modes, OCREF clear.
                bad(sms != 0 && !matches!(v >> 4 & 7, 4..=6) || (1..=3).contains(&sms) || v & 0xFF08 != 0);
                bad(sms == 5 && v >> 4 & 7 == 4); // not allowed (§13.4.3)
                self.smcr = v & 0xFFFF;
                if (1..=3).contains(&sms) || sms != 0 && !matches!(v >> 4 & 7, 4..=6) {
                    self.smcr &= !7;
                }
            }
            0x0C => {
                let events = [Ev::Up, Ev::Cc(0), Ev::Cc(1), Ev::Cc(2), Ev::Cc(3), Ev::Com, Ev::Trig];
                bad(v & !k.dier != 0 || events.iter().any(|&e| v & k.dier & e.dier() != 0 && request(self.index, e).is_none()));
                self.dier = v & k.dier;
            }
            0x10 => {
                let brk = self.sr & BIF != 0 && self.breaking(sys);
                self.sr &= v;
                if brk {
                    self.sr |= BIF; // only clears once the input is inactive
                }
            }
            0x14 => {
                bad(v & !(k.dier & 0xFF) != 0);
                if v & 1 != 0 {
                    self.reinit(sys, now);
                    self.trgo(sys, now, 0);
                }
                for c in (0..k.ch).filter(|c| v & 2 << c != 0) {
                    if self.is_out(c) {
                        self.compare_match(sys, now, c, true);
                    } else {
                        self.capture(sys, c);
                    }
                }
                if v & 1 << 5 != 0 && k.compl > 0 {
                    self.sr |= COMIF;
                    self.dma(sys, Ev::Com);
                }
                if v & 1 << 6 != 0 && k.slave {
                    self.sr |= TIF;
                    self.dma(sys, Ev::Trig);
                }
                if v & 1 << 7 != 0 && k.compl > 0 {
                    self.do_break(sys, now);
                }
            }
            0x18 | 0x1C if k.ch > (offset as usize - 0x18) / 2 => {
                let i = (offset as usize - 0x18) / 4;
                for c in 2 * i..(2 * i + 2).min(k.ch) {
                    self.held[c] = self.ocref(c);
                    let b = v >> (8 * (c % 2)) & 0xFF;
                    // Selection needs the channel off; TRC input; OCxCE.
                    bad((b ^ self.cc(c)) & 3 != 0 && self.ccer_bits(c) & 1 != 0 || b & 3 == 3 || b & 3 == 0 && b & 0x80 != 0);
                }
                bad(k.ch == 1 && v >> 8 != 0);
                if lock < 3 {
                    self.ccmr[i] = v;
                }
                self.load_unbuffered();
            }
            0x20 if k.ch > 0 => {
                let mask = (0..k.ch).fold(0, |m, c| m | (if c < k.compl { 0xF } else { 0xB }) << (4 * c));
                bad(v & !mask != 0);
                let keep = if lock >= 2 { 0xAAAA } else { 0 };
                self.ccer = v & mask & !keep | self.ccer & keep;
                (0..k.ch).filter(|c| v >> (4 * c) & 1 == 0).for_each(|c| self.ic_cnt[c] = 0);
            }
            0x24 => {
                self.cnt = v;
                self.sig = None;
            }
            0x28 => self.psc = v,
            0x2C => {
                self.arr = v;
                self.load_unbuffered();
            }
            0x30 if k.compl > 0 => self.rcr = v & 0xFF,
            0x34..=0x40 if (offset as usize - 0x34) / 4 < k.ch => {
                let c = (offset as usize - 0x34) / 4;
                if self.is_out(c) {
                    self.ccr[c] = v;
                    self.load_unbuffered();
                } else {
                    bad(true); // read-only in input mode
                }
            }
            0x44 if k.compl > 0 => {
                let keep = [0, 0x73FF, 0x7FFF, 0x7FFF][lock as usize];
                let old = self.bdtr;
                self.bdtr = v & !keep | old & keep;
                if v & BKE != 0 && self.breaking(sys) {
                    self.do_break(sys, now);
                }
            }
            0x48 if self.has_burst() => {
                self.dcr = v & 0x1F1F;
                self.burst = 0;
            }
            0x4C if self.has_burst() => {
                let o = self.burst_offset();
                self.write_reg(sys, now, o, v);
            }
            0x50 if self.index == 14 => bad(v != 0), // TI1 stays on the pin
            _ => bad(true),
        }
    }

    /// Registers without preload act at once.
    fn load_unbuffered(&mut self) {
        if self.cr1 & ARPE == 0 {
            self.arr_act = self.arr;
        }
        for c in 0..self.caps.ch {
            if self.is_out(c) && self.cc(c) & 8 == 0 {
                self.ccr_act[c] = self.ccr[c];
            }
        }
    }
}

impl Peripheral for Tim {
    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        self.advance(sys, crate::soc::Soc::now(sys));
        let v = self.read_reg(sys, offset);
        self.update_irq(sys);
        v
    }

    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        let now = crate::soc::Soc::now(sys);
        self.advance(sys, now);
        self.write_reg(sys, now, offset, v);
        self.after(sys, now);
        sys.request_resched();
    }

    fn next_event(&self, sys: &System) -> Option<u64> {
        let q = sys.p.f0.edges.borrow().iter().find(|e| e.timer == self.index).map(|e| e.cycle);
        let f = self.input.iter().filter_map(|i| i.pending.map(|p| p.0)).min();
        let mut t = min_event(q, f);
        if self.counting() && self.arr_act != 0 {
            let d = match self.wants(sys) {
                (_, true) => Some(self.to_event()),
                (true, _) => Some(self.to_boundary()),
                _ => None,
            };
            if let Some(d) = d {
                let ticks = self.n0 + d * (self.psc_act as u64 + 1) - self.psc_cnt;
                t = min_event(t, Some(self.event_cycle(sys, ticks)));
            }
        }
        t
    }
    fn service(&mut self, sys: &System, now: u64) {
        self.advance(sys, now);
    }
    fn is_enabled(&self) -> bool {
        self.cr1 & CEN != 0
    }
    fn pwm_duty(&self, c: u32) -> Option<u32> {
        ((c as usize) < self.caps.ch).then(|| 100 * self.ccr_act[c as usize] / (self.arr_act + 1))
    }
    fn reset_model(&mut self, sys: &System) {
        let input = self.input;
        *self = Tim::new(self.index, self.base, &self.irqs);
        self.input = input;
        self.clk = super::clocks(sys);
        self.t0 = crate::soc::Soc::now(sys);
        self.publish(sys, self.t0);
        self.update_irq(sys);
    }
}

#[cfg(test)]
#[path = "tim_tests.rs"]
mod tests;
