//! Advanced, general-purpose and basic timers of the STM32 layout (RM0402
//! §16-19): 16/32-bit counter with prescaler and auto-reload (preloaded),
//! up, down and center-aligned counting, repetition counter, update events
//! (UG, UDIS, URS, one-pulse), output compare and PWM, complementary outputs
//! with dead time, break and main output enable, input capture with filter
//! and prescaler, PWM input, encoder modes, slave modes (reset, gated,
//! trigger, external clock 1 and 2), trigger outputs, and DMA requests
//! including the DMAR burst. The counter is computed from the cycle count,
//! so reading CNT is exact without per-cycle ticking; only what somebody
//! can see (an enabled interrupt, a DMA request, a listener, a changing
//! output) schedules events.
//!
//! Inputs come from the pins the alternate functions route to the timer.
//! Synchronisation delays of the trigger path (2-3 timer clocks on the part)
//! are not modelled: an edge acts in the cycle it happens.
//!
//! Not modelled (reported): preloaded compare control bits with commutation
//! (CR2.CCPC), OCxREF clear on ETRF (OCxCE), the option registers' input
//! remaps, and gating by a trigger output that is not "enable".

use crate::st::dma::TimReq;
use crate::st::signals::{self, oc_bit, trgo_bit, Edge, HwEvent};
use crate::soc::Wave;
use crate::st::{Clocks, Domain};
use super::Block;
use crate::chip::Model;
use crate::peripherals::{Peripheral, Peripherals};
use crate::system::System;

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

/// Signal numbers in the timer pin table beside CH1-CH4 (0-3).
pub const SIG_CHN: u8 = 4;
pub const SIG_ETR: u8 = 8;
pub const SIG_BKIN: u8 = 9;

/// A digital input after its filter.
#[derive(Clone, Copy, Debug, Default)]
struct Input {
    raw: bool,
    level: bool,
    /// Cycle at which `raw` has been stable long enough.
    due: Option<u64>,
}

pub struct Tim {
    /// Cached `next_event`, with the clock tree and listener version it holds for;
    /// None after any change.
    next: std::cell::Cell<Option<(u64, Option<u64>)>>,
    pub index: u8,
    base: u32,
    bits32: bool,
    channels: u8,
    advanced: bool,
    domain: Domain,
    /// IRQs: update, CC (same as update on general-purpose timers).
    irq_up: u16,
    irq_cc: u16,
    irq_brk: u16,
    irq_trg: u16,
    /// The counter runs on with an auto-reload value of 0, one update a
    /// step (GD32). On the STM32 it stands.
    runs_at_zero: bool,
    cr1: u32,
    cr2: u32,
    smcr: u32,
    dier: u32,
    sr: u32,
    ccmr: [u32; 2],
    ccer: u32,
    cnt: u32,
    psc: u32,
    psc_active: u32,
    arr: u32,
    arr_active: u32,
    rcr: u32,
    /// Repetition counter.
    rep: u32,
    ccr: [u32; 4],
    ccr_active: [u32; 4],
    bdtr: u32,
    /// BDTR.LOCK can be written once after reset.
    lock_written: bool,
    dcr: u32,
    or: u32,
    /// OCxREF of the modes that latch it (frozen, set, reset, toggle).
    ocref: [bool; 4],
    /// OCxREF as last announced to listeners.
    ocref_seen: [bool; 4],
    ti: [Input; 4],
    etr: Input,
    brk: bool,
    /// Captures seen since the last one that counted (ICxPSC, ETPS).
    ic_presc: [u8; 4],
    etr_presc: u8,
    /// DMAR burst: next register, and the request to repeat.
    burst_idx: u32,
    burst_req: Option<u32>,
    /// Prescaler counter (timer-clock ticks into the current count).
    psc_cnt: u64,
    /// Cycle the counter state above refers to.
    at: u64,
    /// Where counting ticks started and how many were taken since: a timer
    /// clock slower than HCLK leaves fractions that must not get lost.
    anchor: u64,
    taken: u64,
    anchor_clk: (u32, u32),
    /// Gate level the published output waves were computed with.
    gate_published: bool,
}

/// Internal trigger ITR0-3 -> master (RM0402 tables of §16.4.3, §17.4.3 and
/// §18.4.2): a timer's TRGO, or its OC1 for the one-channel timers.
fn itr_event(slave: u8, ts: u32) -> Option<(u8, bool)> {
    let t: [(u8, bool); 4] = match slave {
        1 => [(5, false), (2, false), (3, false), (4, false)],
        2 => [(1, false), (8, false), (3, false), (4, false)],
        3 => [(1, false), (2, false), (5, false), (4, false)],
        4 => [(1, false), (2, false), (3, false), (8, false)],
        5 => [(2, false), (3, false), (4, false), (8, false)],
        8 => [(1, false), (2, false), (4, false), (5, false)],
        9 => [(2, false), (3, false), (10, true), (11, true)],
        12 => [(4, false), (5, false), (13, true), (14, true)],
        _ => return None,
    };
    t.get(ts as usize).copied()
}

/// Filter setting (ICxF, ETF) -> (sampling clock divider: true = of
/// f_DTS, else of CK_INT; divider; samples).
fn filter(f: u32) -> Option<(bool, u64, u64)> {
    Some(match f {
        0 => return None,
        1 => (false, 1, 2),
        2 => (false, 1, 4),
        3 => (false, 1, 8),
        4 => (true, 2, 6),
        5 => (true, 2, 8),
        6 => (true, 4, 6),
        7 => (true, 4, 8),
        8 => (true, 8, 6),
        9 => (true, 8, 8),
        10 => (true, 16, 5),
        11 => (true, 16, 6),
        12 => (true, 16, 8),
        13 => (true, 32, 5),
        14 => (true, 32, 6),
        _ => (true, 32, 8),
    })
}

impl Tim {
    pub fn new(index: u8, base: u32, bits32: bool, channels: u8, advanced: bool, irq_up: u16, irq_cc: u16) -> Self {
        let domain = if matches!(index, 1 | 8 | 9 | 10 | 11) { Domain::Tim2 } else { Domain::Tim1 };
        let max = if bits32 { 0xFFFF_FFFF } else { 0xFFFF };
        Tim {
            next: Default::default(),
            index, base, bits32, channels, advanced, domain, irq_up, irq_cc,
            irq_brk: 0xFFFF, irq_trg: 0xFFFF, runs_at_zero: false,
            cr1: 0, cr2: 0, smcr: 0, dier: 0, sr: 0, ccmr: [0; 2], ccer: 0, cnt: 0,
            psc: 0, psc_active: 0, arr: max, arr_active: max,
            rcr: 0, rep: 0, ccr: [0; 4], ccr_active: [0; 4], bdtr: 0, lock_written: false, dcr: 0, or: 0,
            ocref: [false; 4], ocref_seen: [false; 4], ti: Default::default(), etr: Default::default(), brk: false,
            ic_presc: [0; 4], etr_presc: 0, burst_idx: 0, burst_req: None,
            psc_cnt: 0, at: 0, anchor: 0, taken: 0, anchor_clk: (0, 0), gate_published: false,
        }
    }

    /// Break and trigger/commutation interrupts of an advanced timer.
    pub fn set_break_irqs(&mut self, brk: u16, trg: u16) {
        self.irq_brk = brk;
        self.irq_trg = trg;
    }

    /// See `runs_at_zero`.
    pub fn run_at_zero(&mut self, yes: bool) {
        self.runs_at_zero = yes;
    }
    /// The counter is blocked by an auto-reload value of 0.
    fn blocked(&self) -> bool {
        self.arr_now() == 0 && (!self.runs_at_zero || self.center())
    }

    // --- Implemented bits by timer kind (register descriptions of §16.4,
    // --- §17.4, §18.4, §18.5, §19.4) -----------------------------------

    fn pick(&self, adv: u32, gp: u32, two: u32, one: u32, basic: u32) -> u32 {
        match (self.advanced, self.channels) {
            (true, _) => adv,
            (_, 4) => gp,
            (_, 2) => two,
            (_, 1) => one,
            _ => basic,
        }
    }
    fn cr1_mask(&self) -> u32 {
        self.pick(0x3FF, 0x3FF, 0x38F, 0x387, 0x8F)
    }
    fn cr2_mask(&self) -> u32 {
        self.pick(0x7FFD, 0xF8, 0, 0, 0x70)
    }
    fn smcr_mask(&self) -> u32 {
        self.pick(0xFFF7, 0xFFF7, 0xF7, 0, 0)
    }
    fn dier_mask(&self) -> u32 {
        self.pick(0x7FFF, 0x5F5F, 0x47, 0x3, 0x101)
    }
    fn sr_mask(&self) -> u32 {
        self.pick(0x1EFF, 0x1E5F, 0x647, 0x203, 0x1)
    }
    fn egr_mask(&self) -> u32 {
        self.pick(0xFF, 0x5F, 0x47, 0x3, 0x1)
    }
    fn ccer_mask(&self) -> u32 {
        self.pick(0x3FFF, 0xBBBB, 0xBB, 0xB, 0)
    }
    /// A register other timers have at `offset` and this one lacks (say CR2
    /// of TIM13): reserved, reads 0 and ignores writes. Generic drivers
    /// clear bits there on every timer, so only setting bits is reported.
    fn reserved(&self, offset: u32) -> bool {
        offset <= 0x50 && offset & 3 == 0 && !self.has_reg(offset)
    }

    fn has_reg(&self, offset: u32) -> bool {
        match offset {
            0x00 | 0x0C | 0x10 | 0x14 | 0x24 | 0x28 | 0x2C => true,
            0x04 => self.cr2_mask() != 0,
            0x08 => self.smcr_mask() != 0,
            0x18 | 0x20 => self.channels > 0,
            0x1C => self.channels == 4,
            0x30 | 0x44 => self.advanced,
            0x34..=0x40 => (offset - 0x34) / 4 < self.channels as u32 && offset & 3 == 0,
            0x48 | 0x4C => self.channels == 4,
            0x50 => matches!(self.index, 2 | 5 | 11),
            _ => false,
        }
    }

    fn running(&self) -> bool {
        self.cr1 & CEN != 0
    }
    fn sms(&self) -> u32 {
        self.smcr & 7
    }
    fn ts(&self) -> u32 {
        (self.smcr >> 4) & 7
    }
    fn encoder(&self) -> bool {
        matches!(self.sms(), 1..=3)
    }
    /// The counter does not run from the internal clock.
    fn external_clock(&self) -> bool {
        self.encoder() || self.sms() == 7 || self.smcr & (1 << 14) != 0
    }
    /// Gated slave mode on an internal trigger: the master whose TRGO gates
    /// the counter.
    fn gate_master(&self) -> Option<usize> {
        if self.sms() == 5 {
            itr_event(self.index, self.ts()).filter(|m| !m.1).map(|m| m.0 as usize)
        } else {
            None
        }
    }
    /// Gated slave mode on an input pin: the gate level.
    fn gate_input(&self) -> Option<bool> {
        if self.sms() != 5 {
            return None;
        }
        match self.ts() {
            4 => Some(self.ti[0].level),
            5 => Some(self.ti[0].level ^ self.inverted(0)),
            6 => Some(self.ti[1].level ^ self.inverted(1)),
            7 => Some(self.etr.level),
            _ => None,
        }
    }
    fn mms(&self) -> u32 {
        (self.cr2 >> 4) & 7
    }
    /// Master mode "enable": TRGO follows CEN.
    fn publish_trgo(&self, sys: &System, at: u64) {
        if self.mms() == 1 {
            let hub = &sys.p.st;
            let i = self.index as usize;
            let before = hub.trgo.borrow()[i].last().is_some_and(|t| t.1);
            hub.trgo_set(i, at, self.running());
            if before != self.running() {
                let edge = if before { Edge::Fall } else { Edge::Rise };
                hub.sig.emit(sys, at, HwEvent::Trgo { timer: self.index, edge });
            }
        }
    }
    fn trgo_pulse(&self, sys: &System) {
        sys.p.st.sig.emit(sys, self.at, HwEvent::Trgo { timer: self.index, edge: Edge::Pulse });
    }

    /// Timer-clock ticks between two cycles while the counter may count.
    fn counting_ticks(&self, sys: &System, from: u64, to: u64) -> u64 {
        let clocks = sys.p.soc.clocks.borrow();
        let Some(m) = self.gate_master() else {
            return if self.gate_input() == Some(false) { 0 } else { clocks.ticks_between(self.domain, from, to) };
        };
        let hub = &sys.p.st;
        let trans: Vec<(u64, bool)> = {
            let t = hub.trgo.borrow();
            t[m].iter().copied().filter(|&(c, _)| c > from && c < to).collect()
        };
        let mut level = hub.trgo_at(m, from);
        let mut c = from;
        let mut ticks = 0;
        for (tc, l) in trans {
            if level {
                ticks += clocks.ticks_between(self.domain, c, tc);
            }
            c = tc;
            level = l;
        }
        if level {
            ticks += clocks.ticks_between(self.domain, c, to);
        }
        ticks
    }

    fn clk(&self, sys: &System) -> (u32, u32) {
        let c = Clocks::from(sys.p.soc.clocks.borrow().current());
        (c.hclk, c.hz(self.domain))
    }

    fn set_anchor(&mut self, sys: &System, at: u64) {
        self.anchor = at;
        self.taken = 0;
        self.anchor_clk = self.clk(sys);
    }

    /// New ticks since the last call, up to cycle `now`.
    fn take_ticks(&mut self, sys: &System, from: u64, now: u64) -> u64 {
        let clk = self.clk(sys);
        if clk.0 == clk.1 && self.anchor_clk == clk && self.taken == 0 && self.anchor == from {
            // One tick per cycle: no fractions to carry.
            self.anchor = now;
            return self.counting_ticks(sys, from, now);
        }
        if self.anchor_clk != clk {
            // The clock tree changed since: finish at the old rate (the
            // tree is exact across the change), then start over.
            let t = self.counting_ticks(sys, self.anchor, now) - self.taken;
            self.set_anchor(sys, now);
            return t;
        }
        let total = self.counting_ticks(sys, self.anchor, now);
        let t = total - self.taken;
        self.taken = total;
        if (now - self.anchor) as u128 * clk.1 as u128 % clk.0.max(1) as u128 == 0 {
            self.anchor = now;
            self.taken = 0;
        }
        t
    }

    fn center(&self) -> bool {
        self.cr1 & 0x60 != 0
    }
    fn down(&self) -> bool {
        self.cr1 & DIR != 0
    }
    fn mask(&self) -> u32 {
        if self.bits32 { 0xFFFF_FFFF } else { 0xFFFF }
    }

    /// Update event: reload preloaded registers, restart the prescaler.
    /// `flag`: it raises UIF and the update DMA request.
    fn update_event(&mut self, sys: &System, flag: bool) {
        self.psc_active = self.psc;
        self.arr_active = self.arr;
        self.ccr_active = self.ccr;
        self.rep = self.rcr;
        if flag {
            self.sr |= UIF;
            self.dma(sys, 8, TimReq::Up);
        }
        if self.cr2 & (1 << 3) != 0 {
            // CCDS: compare requests go out with the update event.
            for c in 0..self.channels as u32 {
                self.dma(sys, 9 + c, TimReq::cc(c));
            }
        }
        if self.cr1 & OPM != 0 {
            // One-pulse mode: the counter stops at the update event.
            self.cr1 &= !CEN;
        }
        if self.advanced && self.bdtr & AOE != 0 && !self.brk {
            self.bdtr |= MOE;
        }
        if self.mms() == 2 {
            self.trgo_pulse(sys);
        }
    }

    /// Request `r` if DIER bit `bit` allows it.
    fn dma(&mut self, sys: &System, bit: u32, r: TimReq) {
        if self.dier & (1 << bit) != 0 {
            if let Some(b) = r.bit(self.index) {
                self.burst_req = Some(b);
                sys.p.st.sig.tim_dma_pulse(sys, b);
            }
        }
    }

    /// The counter overflowed or underflowed.
    fn boundary(&mut self, sys: &System) {
        if self.cr1 & UDIS != 0 {
            return;
        }
        if self.advanced && self.rep > 0 {
            self.rep -= 1;
            return;
        }
        self.update_event(sys, true);
    }

    fn ccmr8(&self, c: usize) -> u32 {
        (self.ccmr[c / 2] >> (8 * (c % 2))) & 0xFF
    }
    /// CCxS: 0 output, else input source.
    fn ccs(&self, c: usize) -> u32 {
        self.ccmr8(c) & 3
    }
    fn oc_mode(&self, c: usize) -> u32 {
        (self.ccmr8(c) >> 4) & 7
    }
    fn cce(&self, c: usize) -> bool {
        self.ccer & (1 << (4 * c)) != 0
    }
    fn inverted(&self, c: usize) -> bool {
        self.ccer & (2 << (4 * c)) != 0
    }

    fn ccr_now(&self, c: usize) -> u32 {
        if self.ccs(c) != 0 {
            return self.ccr[c];
        }
        if self.ccmr8(c) & (1 << 3) != 0 { self.ccr_active[c] } else { self.ccr[c] }
    }
    fn arr_now(&self) -> u32 {
        if self.cr1 & ARPE != 0 { self.arr_active } else { self.arr }
    }

    /// Counter steps to the next overflow or underflow.
    fn to_boundary(&self) -> u64 {
        let (arr, cnt) = (self.arr_now() as u64, self.cnt as u64);
        match (self.center(), self.down()) {
            (false, false) => arr.saturating_sub(cnt) + 1,
            (false, true) => cnt + 1,
            (true, false) => arr.saturating_sub(cnt).max(1),
            (true, true) => cnt.max(1),
        }
    }

    /// Steps until channel `c` matches in the current direction (at most
    /// to the boundary; a compare value above ARR matches there).
    fn to_match(&self, c: usize) -> Option<u64> {
        let (arr, cnt, ccr) = (self.arr_now() as u64, self.cnt as u64, self.ccr_now(c) as u64);
        let tb = self.to_boundary();
        if self.center() {
            let dir_ok = match (self.cr1 >> 5) & 3 {
                1 => self.down(),
                2 => !self.down(),
                _ => true,
            };
            if ccr >= arr {
                return if self.down() { None } else { Some(tb) };
            }
            if ccr == 0 {
                return if self.down() { Some(tb) } else { None };
            }
            let d = if self.down() { cnt.checked_sub(ccr) } else { ccr.checked_sub(cnt) };
            return d.filter(|&d| d > 0 && d <= tb && dir_ok);
        }
        if ccr > arr {
            return Some(tb);
        }
        let d = if !self.down() {
            (ccr + arr + 1 - (cnt + 1) % (arr + 1)) % (arr + 1) + 1
        } else {
            ((cnt + arr + 1) - ccr - 1) % (arr + 1) + 1
        };
        (d <= tb).then_some(d)
    }

    /// The counter visits the next `steps` values (not past the boundary):
    /// compare flags, requests and latched outputs.
    fn compare_crossed(&mut self, sys: &System, steps: u64) {
        if steps == 0 {
            return;
        }
        for c in 0..self.channels as usize {
            if self.ccs(c) != 0 {
                continue;
            }
            if self.to_match(c).is_some_and(|d| d <= steps) {
                self.on_match(sys, c);
            }
        }
    }

    fn on_match(&mut self, sys: &System, c: usize) {
        self.sr |= 2 << c;
        if self.cr2 & (1 << 3) == 0 {
            self.dma(sys, 9 + c as u32, TimReq::cc(c as u32));
        }
        match self.oc_mode(c) {
            1 => self.ocref[c] = true,
            2 => self.ocref[c] = false,
            3 => self.ocref[c] = !self.ocref[c],
            _ => {}
        }
        if c == 0 && self.mms() == 3 {
            self.trgo_pulse(sys);
        }
    }

    /// OCxREF now.
    fn oc_ref(&self, c: usize) -> bool {
        let (cnt, ccr) = (self.cnt, self.ccr_now(c));
        let below = if self.down() { cnt <= ccr } else { cnt < ccr };
        match self.oc_mode(c) {
            4 => false,
            5 => true,
            6 => below,
            7 => !below,
            _ => self.ocref[c],
        }
    }

    /// Announce OCxREF edges to TRGO and to listeners.
    fn refresh_refs(&mut self, sys: &System) {
        for c in 0..self.channels as usize {
            if self.ccs(c) != 0 {
                continue;
            }
            let now = self.oc_ref(c);
            if self.oc_mode(c) > 3 {
                self.ocref[c] = now;
            }
            if now == self.ocref_seen[c] {
                continue;
            }
            self.ocref_seen[c] = now;
            let edge = if now { Edge::Rise } else { Edge::Fall };
            let sig = &sys.p.st.sig;
            if self.mms() == 4 + c as u32 {
                sig.emit(sys, self.at, HwEvent::Trgo { timer: self.index, edge });
            }
            if self.cce(c) {
                sig.emit(sys, self.at, HwEvent::Oc { timer: self.index, channel: c as u8, edge });
            }
        }
    }

    /// Bring the counter to cycle `now`.
    fn advance(&mut self, sys: &System, now: u64) {
        self.filters(sys, now);
        if now <= self.at {
            if !self.running() {
                // It may start in this very cycle, at today's clocks.
                self.set_anchor(sys, self.at);
            }
            return;
        }
        let from_at = self.at;
        self.at = now;
        if !self.running() || self.external_clock() {
            self.set_anchor(sys, now);
            return;
        }
        let (anchor0, taken0) = (self.anchor, self.taken);
        let ticks = self.take_ticks(sys, from_at, now);
        self.count(sys, ticks, Some((anchor0, taken0)));
        self.update_irq(sys);
    }

    /// Take `ticks` prescaler input clocks. `origin`: the anchor the ticks
    /// are counted from (internal clock).
    fn count(&mut self, sys: &System, ticks: u64, origin: Option<(u64, u64)>) {
        let start_total = self.psc_cnt + ticks;
        let psc0 = self.psc_cnt;
        let mut total = start_total;
        loop {
            let div = self.psc_active as u64 + 1;
            let steps = total / div;
            if self.blocked() {
                self.psc_cnt = total % div;
                break;
            }
            let tb = self.to_boundary();
            if steps < tb {
                self.compare_crossed(sys, steps);
                self.cnt = if !self.down() { self.cnt + steps as u32 } else { self.cnt - steps as u32 };
                self.psc_cnt = total % div;
                self.refresh_refs(sys);
                break;
            }
            self.compare_crossed(sys, tb);
            total -= tb * div;
            let was = self.running();
            self.boundary(sys);
            if self.center() {
                self.cnt = if self.down() { 0 } else { self.arr_now() };
                self.cr1 ^= DIR;
            } else {
                self.cnt = if !self.down() { 0 } else { self.arr_now() };
            }
            self.refresh_refs(sys);
            if was && !self.running() {
                // One-pulse stop at the update: its exact cycle matters to
                // timers gated by this one.
                let used = (start_total - total).saturating_sub(psc0);
                let at = match origin {
                    Some((a, t)) if self.gate_master().is_none() => {
                        sys.p.soc.clocks.borrow().cycles_for_ticks(self.domain, a, t + used)
                    }
                    _ => self.at,
                };
                self.publish_trgo(sys, at.min(self.at));
            }
            if !self.running() {
                self.psc_cnt = 0;
                break;
            }
            // Many whole periods at once: skip them (flags are sticky, and
            // whatever needs every period is scheduled period by period).
            let div = self.psc_active as u64 + 1;
            let arr = self.arr_now() as u64;
            let period = if self.center() { 2 * arr } else { arr + 1 } * div;
            let group = self.rcr as u64 + 1;
            if period > 0 && self.cr1 & OPM == 0 && total >= (group + 1) * period {
                let n = (total / period - 1) / group * group;
                total -= n * period;
                if self.cr1 & UDIS == 0 && n > 0 {
                    self.sr |= UIF;
                }
                for c in 0..self.channels as usize {
                    if self.ccs(c) == 0 {
                        self.sr |= 2 << c;
                    }
                }
            }
        }
    }

    fn update_irq(&self, sys: &System) {
        let pend = self.sr & self.dier;
        if self.irq_up == self.irq_cc {
            sys.p.soc.irq_level(sys, self.irq_up, self.base, pend & 0xFF != 0);
        } else {
            sys.p.soc.irq_level(sys, self.irq_up, self.base, pend & UIF != 0);
            sys.p.soc.irq_level(sys, self.irq_cc, self.base + 1, pend & 0x1E != 0);
            if self.irq_brk != 0xFFFF {
                sys.p.soc.irq_level(sys, self.irq_brk, self.base + 2, pend & BIF != 0);
            }
            if self.irq_trg != 0xFFFF {
                sys.p.soc.irq_level(sys, self.irq_trg, self.base + 3, pend & (TIF | COMIF) != 0);
            }
        }
    }

    /// Something needs every counter overflow or underflow.
    fn wants_update(&self, sys: &System) -> bool {
        let sig = &sys.p.st.sig;
        self.dier & 0x101 != 0
            || self.cr1 & OPM != 0
            || self.preload_pending()
            || (self.cr2 & (1 << 3) != 0 && self.dier & 0x1E00 != 0)
            || (self.advanced && self.bdtr & (AOE | MOE) == AOE)
            || (matches!(self.mms(), 2 | 4..=7) && sig.wanted(trgo_bit(self.index)))
            || (0..self.channels).any(|c| sig.wanted(oc_bit(self.index, c)))
    }

    /// Something needs the exact cycle of channel `c`'s compare match.
    fn wants_match(&self, sys: &System, c: usize) -> bool {
        let sig = &sys.p.st.sig;
        self.dier & (0x202 << c) != 0
            || (matches!(self.oc_mode(c), 1..=3) && self.ccer & (5 << (4 * c)) != 0)
            || sig.wanted(oc_bit(self.index, c as u8))
            || (sig.wanted(trgo_bit(self.index)) && (self.mms() == 4 + c as u32 || (c == 0 && self.mms() == 3)))
    }

    /// Counter steps until the next event somebody needs.
    fn steps_to_event(&self, sys: &System) -> Option<u64> {
        if !self.running() || self.external_clock() || self.blocked() {
            return None;
        }
        let tb = self.to_boundary();
        // An update stops a one-pulse timer, and loads preloaded values
        // that change an output: schedule it even if masked.
        let mut best = self.wants_update(sys).then_some(tb);
        for c in 0..self.channels as usize {
            if self.ccs(c) != 0 || !self.wants_match(sys, c) {
                continue;
            }
            // Preloaded CCR changes at the update: never look past it.
            let d = self.to_match(c).unwrap_or(tb);
            best = Some(best.map_or(d, |b| b.min(d)));
        }
        best
    }

    /// A preloaded ARR/CCR differs from the active one while it shapes an
    /// enabled output.
    fn preload_pending(&self) -> bool {
        if self.ccer & 0x5555 == 0 {
            return false;
        }
        (self.cr1 & ARPE != 0 && self.arr != self.arr_active)
            || (0..self.channels as usize).any(|c| {
                self.ccer & (5 << (4 * c)) != 0
                    && self.ccs(c) == 0
                    && self.ccmr8(c) & (1 << 3) != 0
                    && self.ccr[c] != self.ccr_active[c]
            })
    }

    fn gate_open_at(&self, sys: &System, cycle: u64) -> bool {
        match self.gate_input() {
            Some(l) => l,
            None => self.gate_master().map_or(true, |m| sys.p.st.trgo_at(m, cycle)),
        }
    }

    /// Dead time in timer clocks (DTG of BDTR, f_DTS from CKD).
    fn dead_ticks(&self) -> u64 {
        let d = (self.bdtr & 0xFF) as u64;
        let t = match d >> 5 {
            0..=3 => d,
            4 | 5 => (64 + (d & 0x3F)) * 2,
            6 => (32 + (d & 0x1F)) * 8,
            _ => (32 + (d & 0x1F)) * 16,
        };
        t << ((self.cr1 >> 8) & 3).min(2)
    }

    /// OCxREF of channel `c` at `cycle` as a waveform (the counter state
    /// must be at `cycle`).
    fn ref_wave(&self, sys: &System, c: usize, cycle: u64) -> Wave {
        let mode = self.oc_mode(c);
        if (mode != 6 && mode != 7) || !self.running() || self.external_clock() || !self.gate_open_at(sys, cycle) || self.arr_now() == 0 {
            return Wave::Level(self.oc_ref(c));
        }
        let arr = self.arr_now() as u64;
        let ccr = self.ccr_now(c) as u64;
        let cnt = self.cnt as u64;
        // One period in counter steps: how long PWM mode 1 is active, from
        // which step, and the step the counter is at.
        let (steps, len, start, into) = if self.center() {
            let at = if self.down() { 2 * arr - cnt } else { cnt };
            if ccr >= arr { (2 * arr, 2 * arr, 0, at) } else { (2 * arr, 2 * ccr, 2 * arr - ccr, at) }
        } else if self.down() {
            let n = (ccr + 1).min(arr + 1);
            (arr + 1, n, arr + 1 - n, arr.saturating_sub(cnt))
        } else {
            (arr + 1, ccr.min(arr + 1), 0, cnt)
        };
        let (active, start) = if mode == 6 { (len, start) } else { (steps - len, (start + len) % steps) };
        if active == 0 || active == steps {
            return Wave::Level(active == steps);
        }
        let hz = sys.p.soc.clocks.borrow().current().hz(self.domain).max(1) as u128;
        let div = self.psc_active as u128 + 1;
        let ps = |ticks: u128| (ticks * 1_000_000_000_000 / hz) as u64;
        // Time of the current period's start.
        let into = into as u128 * div + self.psc_cnt as u128;
        let period0 = sys.p.soc.ps(cycle).saturating_sub(ps(into));
        Wave::Periodic {
            rise_ps: period0 + ps(start as u128 * div),
            period_ps: ps(steps as u128 * div),
            high_ps: ps(active as u128 * div),
        }
    }

    /// What channel `c` drives on CHx and CHxN (RM0402 table "Output
    /// control bits for complementary OCx and OCxN channels").
    fn channel_waves(&self, sys: &System, c: usize, cycle: u64) -> (Wave, Wave) {
        const OFF: Wave = Wave::Level(false);
        let (e, ne) = (self.cce(c), self.advanced && c < 3 && self.ccer & (4 << (4 * c)) != 0);
        if self.ccs(c) != 0 {
            return (OFF, OFF);
        }
        let (pol, npol) = (self.inverted(c), self.ccer & (8 << (4 * c)) != 0);
        if self.advanced && self.bdtr & MOE == 0 {
            // Outputs off: idle levels if OSSI keeps the timer driving.
            if self.bdtr & OSSI == 0 || !(e || ne) {
                return (OFF, OFF);
            }
            let ois = |b: u32| Wave::Level(self.cr2 & (1 << b) != 0);
            return (ois(8 + 2 * c as u32), if c < 3 { ois(9 + 2 * c as u32) } else { OFF });
        }
        if !e && !ne {
            return (OFF, OFF);
        }
        let r = self.ref_wave(sys, c, cycle);
        let off = |p: bool| if self.bdtr & OSSR != 0 { Wave::Level(p) } else { OFF };
        match (e, ne) {
            (true, false) => (polarity(r, pol), if self.advanced && c < 3 { off(npol) } else { OFF }),
            // OCxN alone carries OCxREF, not its complement.
            (false, _) => (off(pol), polarity(r, npol)),
            _ => {
                let hz = sys.p.soc.clocks.borrow().current().hz(self.domain).max(1) as u128;
                let dt = (self.dead_ticks() as u128 * 1_000_000_000_000 / hz) as u64;
                (polarity(delay_rise(r, dt), pol), polarity(delay_rise(polarity(r, true), dt), npol))
            }
        }
    }

    fn publish_waves(&mut self, sys: &System, cycle: u64) {
        self.gate_published = self.gate_open_at(sys, cycle);
        for c in 0..self.channels as usize {
            let (w, n) = self.channel_waves(sys, c, cycle);
            sys.p.st.set_tim_wave(&sys.p.soc, self.index, c as u8, cycle, w);
            if self.advanced && c < 3 {
                sys.p.st.set_tim_wave(&sys.p.soc, self.index, SIG_CHN + c as u8, cycle, n);
            }
        }
    }

    /// Output level of channel `c` in the modes that define one (for
    /// inspection).
    pub fn pwm_level(&self, c: usize) -> Option<bool> {
        matches!(self.oc_mode(c), 4..=7).then(|| self.oc_ref(c) ^ self.inverted(c))
    }

    fn sync(&mut self, sys: &System) {
        let now = crate::soc::Soc::now(sys);
        self.advance(sys, now);
    }

    /// Next cycle at which the gate master's TRGO differs from the gate
    /// level the output waves were published with.
    fn gate_change(&self, sys: &System) -> Option<u64> {
        let m = self.gate_master()?;
        if self.ccer & 0x5555 == 0 {
            return None;
        }
        let t = sys.p.st.trgo.borrow();
        let v = &t[m];
        let last = v.last()?;
        if last.1 == self.gate_published {
            return None;
        }
        let first = v.iter().rev().take_while(|x| x.0 > self.at).last().map_or(last.0, |x| x.0);
        Some(first.max(self.at))
    }

    // --- Inputs ---------------------------------------------------------

    fn uses_inputs(&self) -> bool {
        let slave = self.sms() >= 4;
        (0..self.channels as usize).any(|c| self.ccs(c) != 0 && self.cce(c))
            || self.encoder()
            || (slave && self.ts() >= 4)
            || self.smcr & (1 << 14) != 0
            || (self.advanced && self.bdtr & BKE != 0)
    }

    /// Register what this timer listens to; sample inputs that become used.
    fn update_interest(&mut self, sys: &System, inputs_before: bool) {
        let mut bits = 0;
        let trc = (0..self.channels as usize).any(|c| self.ccs(c) == 3 && self.cce(c));
        if (self.sms() >= 4 || trc) && self.ts() < 4 {
            if let Some((t, oc)) = itr_event(self.index, self.ts()) {
                bits |= if oc { oc_bit(t, 0) } else { trgo_bit(t) };
            }
        }
        if self.uses_inputs() {
            bits |= signals::PIN;
            if !inputs_before {
                for t in 0..self.channels as usize {
                    let l = self.raw_ti(sys, t);
                    self.ti[t] = Input { raw: l, level: l, due: None };
                }
                let l = self.raw_etr(sys);
                self.etr = Input { raw: l, level: l, due: None };
            }
        }
        if self.advanced {
            bits |= signals::CLOCK_FAIL;
        }
        sys.p.st.sig.listen(self.base, bits);
    }

    /// TIx before the filter; TI1S makes TI1 the XOR of CH1-CH3.
    fn raw_ti(&self, sys: &System, t: usize) -> bool {
        let lvl = |c: u8| sys.p.st.timer_input(self.index, c).unwrap_or(false);
        if t == 0 && self.cr2 & (1 << 7) != 0 {
            lvl(0) ^ lvl(1) ^ lvl(2)
        } else {
            lvl(t as u8)
        }
    }
    /// ETR after polarity, before prescaler and filter.
    fn raw_etr(&self, sys: &System) -> bool {
        sys.p.st.timer_input(self.index, SIG_ETR).unwrap_or(false) ^ (self.smcr & (1 << 15) != 0)
    }
    /// The break input is active. A break input no pin carries is inactive.
    fn break_input(&self, sys: &System) -> bool {
        self.bdtr & BKE != 0
            && sys.p.st.timer_input(self.index, SIG_BKIN).is_some_and(|l| l == (self.bdtr & BKP != 0))
    }

    /// Cycles the filter needs a level to be stable (0: no filter).
    fn filter_cycles(&self, sys: &System, f: u32, at: u64) -> u64 {
        let Some((dts, div, n)) = filter(f) else { return 0 };
        let ckd = if dts { 1u64 << ((self.cr1 >> 8) & 3).min(2) } else { 1 };
        sys.p.soc.clocks.borrow().cycles_for_ticks(self.domain, at, n * div * ckd) - at
    }

    fn feed(i: &mut Input, raw: bool, at: u64, hold: u64) -> bool {
        i.raw = raw;
        if raw == i.level {
            i.due = None; // shorter than the filter: swallowed
            false
        } else if hold == 0 {
            i.level = raw;
            i.due = None;
            true
        } else {
            i.due = Some(at + hold);
            false
        }
    }

    /// Inputs that passed their filter by `now`, in time order.
    fn filters(&mut self, sys: &System, now: u64) {
        loop {
            let mut first: Option<(u64, usize)> = None;
            for (k, i) in self.ti.iter().chain(std::iter::once(&self.etr)).enumerate() {
                if let Some(d) = i.due.filter(|&d| d <= now) {
                    if first.map_or(true, |f| d < f.0) {
                        first = Some((d, k));
                    }
                }
            }
            let Some((d, k)) = first else { return };
            let i = if k == 4 { &mut self.etr } else { &mut self.ti[k] };
            i.due = None;
            let raw = i.raw;
            self.advance(sys, d);
            let i = if k == 4 { &mut self.etr } else { &mut self.ti[k] };
            i.level = raw;
            if k == 4 {
                self.etr_edge(sys);
            } else {
                self.ti_edge(sys, k);
            }
        }
    }

    /// The filtered TI`t` changed.
    fn ti_edge(&mut self, sys: &System, t: usize) {
        let level = self.ti[t].level;
        for c in 0..self.channels as usize {
            let from = match self.ccs(c) {
                1 => c,
                2 => c ^ 1,
                _ => continue,
            };
            let active = match (self.ccer >> (4 * c + 1)) & 5 {
                0 => level,
                1 => !level,
                5 => true,
                _ => false, // CCxNP alone is reserved
            };
            if from == t && self.cce(c) && active {
                self.capture_edge(sys, c);
            }
        }
        if self.encoder() && t < 2 {
            let fp = [self.ti[0].level ^ self.inverted(0), self.ti[1].level ^ self.inverted(1)];
            // Mode 1 counts on TI2 edges, mode 2 on TI1 edges, 3 on both.
            if self.running() && (self.sms() == 3 || (self.sms() == 1) == (t == 1)) {
                let up = if t == 0 { fp[0] != fp[1] } else { fp[0] == fp[1] };
                self.cr1 = if up { self.cr1 & !DIR } else { self.cr1 | DIR };
                self.count(sys, 1, None);
            }
        } else {
            match (self.ts(), t) {
                (4, 0) => self.trigger(sys, true),
                (5, 0) | (6, 1) => {
                    let l = level ^ self.inverted(t);
                    self.trigger(sys, l);
                }
                _ => {}
            }
        }
        self.update_irq(sys);
    }

    /// The filtered ETR changed (after polarity).
    fn etr_edge(&mut self, sys: &System) {
        let level = self.etr.level;
        let div = 1u8 << ((self.smcr >> 12) & 3);
        if level && div > 1 {
            self.etr_presc += 1;
            if self.etr_presc < div {
                return;
            }
            self.etr_presc = 0;
        }
        if self.smcr & (1 << 14) != 0 && self.sms() != 7 {
            // External clock mode 2.
            if level && self.running() {
                self.count(sys, 1, None);
            }
        }
        if self.ts() == 7 {
            self.trigger(sys, level);
        }
        self.update_irq(sys);
    }

    /// An active edge selected for channel `c`'s capture.
    fn capture_edge(&mut self, sys: &System, c: usize) {
        let every = 1u8 << ((self.ccmr8(c) >> 2) & 3);
        self.ic_presc[c] += 1;
        if self.ic_presc[c] < every {
            return;
        }
        self.ic_presc[c] = 0;
        self.capture(sys, c);
    }

    fn capture(&mut self, sys: &System, c: usize) {
        self.ccr[c] = self.cnt;
        self.ccr_active[c] = self.cnt;
        if self.sr & (2 << c) != 0 {
            self.sr |= 0x200 << c; // CCxOF
        }
        self.sr |= 2 << c;
        self.dma(sys, 9 + c as u32, TimReq::cc(c as u32));
        if c == 0 && self.mms() == 3 {
            self.trgo_pulse(sys);
        }
    }

    /// TRGI (the selected trigger) changed; `rise`: with a rising edge.
    fn trigger(&mut self, sys: &System, rise: bool) {
        // TRC captures: TI1F_ED or an internal trigger.
        if rise && self.ts() <= 4 {
            for c in 0..self.channels as usize {
                if self.ccs(c) == 3 && self.cce(c) {
                    self.capture_edge(sys, c);
                }
            }
        }
        match self.sms() {
            4 if rise => {
                self.reinit(sys, self.cr1 & URS == 0);
                self.flag_trigger(sys);
            }
            5 => {
                // The gate level itself is read where ticks are counted.
                if self.ts() >= 4 {
                    self.set_anchor(sys, self.at);
                }
                self.flag_trigger(sys);
                sys.request_resched();
            }
            6 if rise => {
                if !self.running() {
                    self.cr1 |= CEN;
                    self.set_anchor(sys, self.at);
                    self.publish_trgo(sys, self.at);
                }
                self.flag_trigger(sys);
            }
            7 if rise => {
                self.flag_trigger(sys);
                if self.running() {
                    self.count(sys, 1, None);
                }
            }
            _ => {}
        }
    }

    fn flag_trigger(&mut self, sys: &System) {
        self.sr |= TIF;
        self.dma(sys, 14, TimReq::Trig);
        if self.mms() == 0 && self.sms() == 4 {
            self.trgo_pulse(sys);
        }
    }

    /// Counter and prescaler restart (UG or the slave reset mode).
    fn reinit(&mut self, sys: &System, flag: bool) {
        if self.cr1 & UDIS == 0 {
            self.update_event(sys, flag);
        }
        self.cnt = if self.down() && !self.center() { self.arr_now() } else { 0 };
        if self.center() {
            self.cr1 &= !DIR;
        }
        self.psc_cnt = 0;
        self.set_anchor(sys, self.at);
        self.refresh_refs(sys);
    }

    /// A break: outputs off at once.
    fn do_break(&mut self) {
        self.bdtr &= !MOE;
        self.sr |= BIF;
    }

    fn check_break(&mut self, sys: &System) {
        let active = self.break_input(sys);
        self.brk = active;
        if active {
            self.do_break();
        }
    }

    fn check_config(&self, sys: &System, offset: u32) {
        let unsupported =
            // Gated by a master whose TRGO is not "enable" (or "reset").
            self.gate_master().is_some_and(|m| sys.p.st.tim_mms.get()[m] > 1)
            || (self.sms() == 5 && self.ts() < 4 && self.gate_master().is_none())
            || (self.sms() >= 4 && self.ts() < 4 && itr_event(self.index, self.ts()).is_none())
            || self.cr2 & 1 != 0 // CCPC
            || (0..self.channels as usize).any(|c| self.ccs(c) == 0 && self.ccmr8(c) & 0x80 != 0) // OCxCE
            || self.or != 0;
        if unsupported {
            sys.strict_unmodelled(self.base + offset, true);
        }
    }

    /// The bits BDTR.LOCK protects: level 1 DTG, BKE, BKP, AOE, OISx; 2
    /// also polarities and off states; 3 also the output modes.
    fn lock(&self) -> u32 {
        if self.advanced { (self.bdtr >> 8) & 3 } else { 0 }
    }

    fn write_bdtr(&mut self, sys: &System, v: u32) {
        let mut keep = 0;
        if self.lock_written {
            keep |= 0x300;
        }
        if self.lock() >= 1 {
            keep |= 0xFF | BKE | BKP | AOE;
        }
        if self.lock() >= 2 {
            keep |= OSSR | OSSI;
        }
        if self.brk && self.bdtr & BKE != 0 && v & BKE & !keep != 0 {
            keep |= MOE; // cannot be set while the break input is active
        }
        self.bdtr = (self.bdtr & keep) | (v & 0xFFFF & !keep);
        if v & 0x300 != 0 {
            self.lock_written = true;
        }
        self.check_break(sys);
    }

    fn read_dmar(&mut self, sys: &System) -> u32 {
        let off = 4 * ((self.dcr & 0x1F) + self.burst_idx);
        self.next_burst(sys);
        if off == 0x4C || off == 0x48 { 0 } else { self.read_reg(sys, off) }
    }
    fn next_burst(&mut self, sys: &System) {
        if self.burst_idx < (self.dcr >> 8) & 0x1F {
            self.burst_idx += 1;
            if let Some(b) = self.burst_req {
                sys.p.st.sig.tim_dma_pulse(sys, b);
            }
        } else {
            self.burst_idx = 0;
        }
    }

    fn read_reg(&mut self, sys: &System, offset: u32) -> u32 {
        if !self.has_reg(offset) {
            if !self.reserved(offset) {
                sys.strict_unmodelled(self.base + offset, false);
            }
            return 0;
        }
        match offset {
            0x00 => self.cr1,
            0x04 => self.cr2,
            0x08 => self.smcr,
            0x0C => self.dier,
            0x10 => self.sr,
            0x14 => 0,
            0x18 => self.ccmr[0],
            0x1C => self.ccmr[1],
            0x20 => self.ccer,
            0x24 => self.cnt,
            0x28 => self.psc,
            0x2C => self.arr,
            0x30 => self.rcr,
            0x34..=0x40 => {
                let c = ((offset - 0x34) / 4) as usize;
                if self.ccs(c) != 0 {
                    // Reading a capture clears its flag.
                    self.sr &= !(2 << c);
                    self.update_irq(sys);
                }
                self.ccr[c]
            }
            0x44 => self.bdtr,
            0x48 => self.dcr,
            _ => self.or,
        }
    }

    fn write_ccmr(&mut self, i: usize, v: u32) {
        let mut new = v & if self.channels == 1 { 0xFF } else { 0xFFFF };
        for k in 0..2 {
            let c = 2 * i + k;
            if c >= self.channels as usize {
                continue;
            }
            let shift = 8 * k;
            if self.cce(c) {
                // CCxS is writable only while the channel is off.
                new = (new & !(3 << shift)) | (self.ccmr[i] & (3 << shift));
            }
            if self.lock() >= 3 && (new >> shift) & 3 == 0 {
                new = (new & !(0x78 << shift)) | (self.ccmr[i] & (0x78 << shift));
            }
            if (new >> shift) & 0xB == 8 && self.ccmr8(c) & 0xB != 8 {
                // The shadow register followed CCRx until now.
                self.ccr_active[c] = self.ccr[c];
            }
            // The latched modes start from the level so far.
            self.ocref[c] = self.oc_ref(c);
            if (new >> shift) & 0xC == 0 {
                self.ic_presc[c] = 0;
            }
        }
        self.ccmr[i] = new;
    }

    fn write_reg(&mut self, sys: &System, offset: u32, v: u32) {
        if !self.has_reg(offset) {
            if v != 0 || !self.reserved(offset) {
                sys.strict_unmodelled(self.base + offset, true);
            }
            return;
        }
        match offset {
            0x00 => {
                let was = self.running();
                let mut new = v & self.cr1_mask();
                if new & 0x60 != 0 || self.encoder() {
                    new = (new & !DIR) | (self.cr1 & DIR); // read-only here
                }
                if was && self.cr1 & 0x60 == 0 && new & 0x60 != 0 && new & CEN != 0 {
                    // Edge to center-aligned while running is not allowed.
                    sys.strict_unmodelled(self.base + offset, true);
                }
                if new & !self.cr1 & ARPE != 0 {
                    self.arr_active = self.arr; // the shadow followed ARR
                }
                self.cr1 = new;
                if self.center() {
                    if self.cnt == 0 {
                        self.cr1 &= !DIR;
                    } else if self.cnt >= self.arr_now() {
                        self.cr1 |= DIR;
                    }
                }
                let now = crate::soc::Soc::now(sys);
                if !was && self.running() {
                    self.psc_cnt = 0;
                    self.set_anchor(sys, now);
                }
                if was != self.running() {
                    // Timers gated by this one catch up with the old level.
                    sys.p.sync_timers(sys, now);
                    self.publish_trgo(sys, now);
                }
            }
            0x04 => {
                let keep = if self.lock() >= 1 { 0x7F00 } else { 0 };
                self.cr2 = (self.cr2 & keep) | (v & self.cr2_mask() & !keep);
                // Master mode: TRGO only matters to a slave timer that
                // uses it; the slave checks the mode (`check_config`).
                let mut mms = sys.p.st.tim_mms.get();
                mms[self.index as usize] = self.mms() as u8;
                sys.p.st.tim_mms.set(mms);
                self.publish_trgo(sys, crate::soc::Soc::now(sys));
            }
            0x08 => {
                self.smcr = v & self.smcr_mask();
                self.set_anchor(sys, self.at);
            }
            0x0C => {
                self.dier = v & self.dier_mask();
                // A request disabled before it was served is withdrawn.
                for (bit, r) in TimReq::ALL {
                    if self.dier & (1 << bit) == 0 {
                        if let Some(b) = r.bit(self.index) {
                            let d = &sys.p.st.sig.tim_dma;
                            d.set(d.get() & !(1 << b));
                        }
                    }
                }
            }
            0x10 => {
                // rc_w0; BIF stays while the break input is active.
                self.sr &= v | !self.sr_mask();
                if self.brk {
                    self.sr |= BIF;
                }
            }
            0x14 => {
                let v = v & self.egr_mask();
                if v & 1 != 0 {
                    // UG: reinitialise the counter and update registers;
                    // UIF is set unless URS is set.
                    self.reinit(sys, self.cr1 & URS == 0);
                    if self.mms() == 0 {
                        self.trgo_pulse(sys);
                    }
                }
                for c in 0..self.channels as usize {
                    if v & (2 << c) != 0 {
                        if self.ccs(c) != 0 {
                            self.capture(sys, c);
                        } else {
                            self.sr |= 2 << c;
                            self.dma(sys, 9 + c as u32, TimReq::cc(c as u32));
                        }
                    }
                }
                if v & COMIF != 0 {
                    self.sr |= COMIF;
                    self.dma(sys, 13, TimReq::Com);
                }
                if v & TIF != 0 {
                    self.sr |= TIF;
                    self.dma(sys, 14, TimReq::Trig);
                }
                if v & BIF != 0 {
                    self.do_break();
                }
            }
            0x18 => self.write_ccmr(0, v),
            0x1C => self.write_ccmr(1, v),
            0x20 => {
                let keep = if self.lock() >= 2 { 0x2AAA } else { 0 };
                self.ccer = (self.ccer & keep) | (v & self.ccer_mask() & !keep);
                for c in 0..self.channels as usize {
                    if !self.cce(c) {
                        self.ic_presc[c] = 0;
                    }
                }
            }
            0x24 => {
                self.cnt = v & self.mask();
                self.psc_cnt = 0;
                self.set_anchor(sys, self.at);
                if self.center() {
                    if self.cnt == 0 {
                        self.cr1 &= !DIR;
                    } else if self.cnt == self.arr_now() {
                        self.cr1 |= DIR;
                    }
                }
            }
            0x28 => self.psc = v & 0xFFFF,
            0x2C => self.arr = v & self.mask(),
            0x30 => self.rcr = v & 0xFF,
            0x34..=0x40 => {
                let c = ((offset - 0x34) / 4) as usize;
                if self.ccs(c) == 0 {
                    self.ccr[c] = v & self.mask(); // read-only as a capture
                }
            }
            0x44 => self.write_bdtr(sys, v),
            0x48 => {
                self.dcr = v & 0x1F1F;
                self.burst_idx = 0;
            }
            _ => self.or = v & match self.index { 2 => 0xC00, 5 => 0xC0, _ => 3 },
        }
        self.refresh_refs(sys);
    }
}

/// `w` inverted when `inv`.
fn polarity(w: Wave, inv: bool) -> Wave {
    match w {
        _ if !inv => w,
        Wave::Level(l) => Wave::Level(!l),
        Wave::Periodic { rise_ps, period_ps, high_ps } => {
            Wave::Periodic { rise_ps: rise_ps + high_ps, period_ps, high_ps: period_ps - high_ps }
        }
    }
}

/// `w` with every rising edge `dt` later; a pulse shorter than that never
/// appears.
fn delay_rise(w: Wave, dt: u64) -> Wave {
    match w {
        Wave::Periodic { rise_ps, period_ps, high_ps } if high_ps > dt => {
            Wave::Periodic { rise_ps: rise_ps + dt, period_ps, high_ps: high_ps - dt }
        }
        Wave::Periodic { .. } => Wave::Level(false),
        l => l,
    }
}

impl Tim {
    fn find_event(&self, sys: &System) -> Option<u64> {
        let gate = self.gate_change(sys);
        let ev = self.steps_to_event(sys).and_then(|steps| {
            if self.gate_input() == Some(false) {
                return None;
            }
            let div = self.psc_active as u64 + 1;
            let ticks = (steps * div).saturating_sub(self.psc_cnt).max(1);
            let at = sys.p.soc.clocks.borrow().cycles_for_ticks(self.domain, self.anchor, self.taken + ticks);
            Some(at.max(self.at + 1))
        });
        let mut t = match (gate, ev) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (a, b) => a.or(b),
        };
        for d in self.ti.iter().chain(std::iter::once(&self.etr)).filter_map(|i| i.due) {
            t = Some(t.map_or(d, |x| x.min(d)));
        }
        t
    }
}

impl Peripheral for Tim {
    fn peek(&self, offset: u32) -> Option<u32> {
        match offset {
            0x00 => Some(self.cr1),
            0x0C => Some(self.dier),
            0x28 => Some(self.psc),
            0x2C => Some(self.arr),
            0x34..=0x40 => Some(self.ccr[((offset - 0x34) / 4) as usize]),
            _ => None,
        }
    }

    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        self.next.set(None);
        self.sync(sys);
        if offset == 0x4C && self.has_reg(offset) {
            return self.read_dmar(sys);
        }
        self.read_reg(sys, offset)
    }

    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        self.next.set(None);
        self.sync(sys);
        let inputs = self.uses_inputs();
        let mut offset = offset;
        if offset == 0x4C && self.has_reg(offset) {
            offset = 4 * ((self.dcr & 0x1F) + self.burst_idx);
            self.next_burst(sys);
            if offset == 0x4C || offset == 0x48 {
                return;
            }
        }
        self.write_reg(sys, offset, v);
        if !self.has_reg(offset) {
            return;
        }
        self.update_interest(sys, inputs);
        self.check_config(sys, offset);
        self.update_irq(sys);
        let now = crate::soc::Soc::now(sys);
        self.publish_waves(sys, now);
        sys.request_resched();
    }

    /// The scheduler asks at every slice; the answer only changes with the
    /// timer's own state, the clocks, or who listens to its outputs (or,
    /// gated, with the master).
    fn next_event(&self, sys: &System) -> Option<u64> {
        let version = sys.p.soc.clocks.borrow().version() << 32 | sys.p.st.sig.version() as u64;
        if let Some((v, t)) = self.next.get() {
            if v == version {
                return t;
            }
        }
        let t = self.find_event(sys);
        if self.gate_master().is_none() {
            self.next.set(Some((version, t)));
        }
        t
    }

    fn service(&mut self, sys: &System, now: u64) {
        self.next.set(None);
        self.advance(sys, now);
        self.publish_waves(sys, now);
    }

    fn hw_event(&mut self, sys: &System, cycle: u64, ev: HwEvent) {
        self.next.set(None);
        self.advance(sys, cycle);
        match ev {
            HwEvent::Pin { port, pin, level } => {
                let sig = match sys.p.st.pin_timer(port, pin) {
                    Some((t, s)) if t == self.index => s,
                    _ => return,
                };
                match sig {
                    0..=3 => {
                        let xor = self.cr2 & (1 << 7) != 0;
                        let mut feed = |t: usize, raw: bool| {
                            if t >= self.channels as usize {
                                return;
                            }
                            let hold = self.filter_cycles(sys, (self.ccmr8(t) >> 4) * u32::from(self.ccs(t) != 0), cycle);
                            if Self::feed(&mut self.ti[t], raw, cycle, hold) {
                                self.ti_edge(sys, t);
                            }
                        };
                        if !(xor && sig == 0) {
                            feed(sig as usize, level);
                        }
                        if xor && sig < 3 {
                            let raw = self.raw_ti(sys, 0);
                            let hold = self.filter_cycles(sys, (self.ccmr8(0) >> 4) * u32::from(self.ccs(0) != 0), cycle);
                            if Self::feed(&mut self.ti[0], raw, cycle, hold) {
                                self.ti_edge(sys, 0);
                            }
                        }
                    }
                    SIG_ETR => {
                        let raw = level ^ (self.smcr & (1 << 15) != 0);
                        let hold = self.filter_cycles(sys, (self.smcr >> 8) & 0xF, cycle);
                        if Self::feed(&mut self.etr, raw, cycle, hold) {
                            self.etr_edge(sys);
                        }
                    }
                    SIG_BKIN => self.check_break(sys),
                    _ => return,
                }
            }
            HwEvent::Trgo { edge, .. } | HwEvent::Oc { edge, .. } => self.trigger(sys, edge.rises()),
            HwEvent::ClockFail if self.bdtr & BKE != 0 => self.do_break(),
            _ => return,
        }
        self.update_irq(sys);
        self.publish_waves(sys, cycle.max(self.at));
    }

    fn shift_time(&mut self, cycles: u64) {
        self.next.set(None);
        self.at += cycles;
        self.anchor += cycles;
        for i in self.ti.iter_mut().chain(std::iter::once(&mut self.etr)) {
            i.due = i.due.map(|d| d + cycles);
        }
    }

    fn pwm_duty(&self, channel: u32) -> Option<u32> {
        let c = channel as usize;
        if c >= self.channels as usize || !matches!(self.oc_mode(c), 6 | 7) {
            return None;
        }
        let arr = self.arr_now() as u64 + 1;
        let ccr = (self.ccr_now(c) as u64).min(arr);
        let d = ccr * 10_000 / arr;
        Some(if self.oc_mode(c) == 6 { d as u32 } else { 10_000 - d as u32 })
    }

    fn reset_model(&mut self, sys: &System) {
        let (brk, trg, at_zero) = (self.irq_brk, self.irq_trg, self.runs_at_zero);
        *self = Tim::new(self.index, self.base, self.bits32, self.channels, self.advanced, self.irq_up, self.irq_cc);
        self.set_break_irqs(brk, trg);
        self.run_at_zero(at_zero);
        let now = crate::soc::Soc::now(sys);
        self.at = now;
        self.set_anchor(sys, now);
        let hub = &sys.p.st;
        let mut mms = hub.tim_mms.get();
        mms[self.index as usize] = 0;
        hub.tim_mms.set(mms);
        for (_, r) in TimReq::ALL {
            if let Some(b) = r.bit(self.index) {
                hub.sig.tim_dma.set(hub.sig.tim_dma.get() & !(1 << b));
            }
        }
        hub.sig.listen(self.base, 0);
        self.update_irq(sys);
        self.publish_waves(sys, now);
    }
}

impl Peripherals {
    /// Bring every timer that is not currently borrowed to `now` (before a
    /// master timer changes its TRGO level).
    pub fn sync_timers(&self, sys: &System, now: u64) {
        let Some(chip) = self.chip else { return };
        for d in chip.periphs {
            if let Model::St(Block::Tim { .. }) = d.model {
                if let Some(raw) = self.slot_by_name(d.name) {
                    // SAFETY: as in `each_slot`.
                    if let Ok(mut p) = unsafe { &*raw }.try_borrow_mut() {
                        p.service(sys, now);
                    }
                }
            }
        }
    }
}
