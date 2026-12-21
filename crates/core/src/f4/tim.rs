//! General-purpose and advanced timers of the STM32 layout (RM0402 §13-15):
//! 16/32-bit counter, prescaler and auto-reload with preload, up/down
//! edge-aligned counting, update event and interrupt, output-compare and
//! PWM channels (CCR preload, compare flags and interrupts, output level
//! for inspection), one-pulse mode, UG/UIF, BDTR MOE. The counter is
//! computed from the cycle count, so reading CNT is exact without per-cycle
//! ticking; only enabled interrupts schedule events.
//!
//! Not modelled (reported): center-aligned modes, input capture, encoder
//! and slave/master modes, DMA requests, repetition counter > 0, break.

use super::{Domain, F4Hub, Wave};
use crate::peripherals::Peripheral;
use crate::system::System;

pub struct Tim {
    pub index: u8,
    base: u32,
    bits32: bool,
    channels: u8,
    advanced: bool,
    domain: Domain,
    /// IRQs: update, CC (same as update on general-purpose timers).
    irq_up: u16,
    irq_cc: u16,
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
    ccr: [u32; 4],
    ccr_active: [u32; 4],
    bdtr: u32,
    dcr: u32,
    or: u32,
    /// Prescaler counter (timer-clock ticks into the current count).
    psc_cnt: u64,
    /// Cycle the counter state above refers to.
    at: u64,
    /// Gate level the published output waves were computed with.
    gate_published: bool,
}

/// Internal trigger ITR0-3 -> master timer (RM0402 tables 61, 66).
fn itr_master(slave: u8, ts: u32) -> Option<usize> {
    let t: [usize; 4] = match slave {
        2 => [1, 8, 3, 4],
        3 => [1, 2, 5, 4],
        4 => [1, 2, 3, 8],
        5 => [2, 3, 4, 8],
        _ => return None,
    };
    t.get(ts as usize).copied()
}

impl Tim {
    pub fn new(index: u8, base: u32, bits32: bool, channels: u8, advanced: bool, irq_up: u16, irq_cc: u16) -> Self {
        let domain = if matches!(index, 1 | 8 | 9 | 10 | 11) { Domain::Tim2 } else { Domain::Tim1 };
        Tim {
            index, base, bits32, channels, advanced, domain, irq_up, irq_cc,
            cr1: 0, cr2: 0, smcr: 0, dier: 0, sr: 0, ccmr: [0; 2], ccer: 0, cnt: 0,
            psc: 0, psc_active: 0,
            arr: if bits32 { 0xFFFF_FFFF } else { 0xFFFF },
            arr_active: if bits32 { 0xFFFF_FFFF } else { 0xFFFF },
            rcr: 0, ccr: [0; 4], ccr_active: [0; 4], bdtr: 0, dcr: 0, or: 0, psc_cnt: 0, at: 0, gate_published: false,
        }
    }

    fn running(&self) -> bool {
        self.cr1 & 1 != 0
    }
    /// Gated slave mode: the master whose TRGO gates the counter.
    fn gate_master(&self) -> Option<usize> {
        if self.smcr & 7 == 5 {
            itr_master(self.index, (self.smcr >> 4) & 7)
        } else {
            None
        }
    }
    /// Master mode "enable": TRGO follows CEN.
    fn publish_trgo(&self, sys: &System, at: u64) {
        if (self.cr2 >> 4) & 7 == 1 {
            sys.p.f4.trgo_set(self.index as usize, at, self.running());
        }
    }
    /// Timer-clock ticks between two cycles while the counter may count.
    fn counting_ticks(&self, sys: &System, from: u64, to: u64) -> u64 {
        let clocks = sys.p.f4.clocks.borrow();
        let Some(m) = self.gate_master() else {
            return clocks.ticks_between(self.domain, from, to);
        };
        let hub = &sys.p.f4;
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
    fn down(&self) -> bool {
        self.cr1 & (1 << 4) != 0
    }
    fn mask(&self) -> u32 {
        if self.bits32 { 0xFFFF_FFFF } else { 0xFFFF }
    }

    /// Update event: reload preloaded registers, restart the prescaler.
    fn update_event(&mut self, set_flag: bool) {
        self.psc_active = self.psc;
        self.arr_active = self.arr;
        for c in 0..4 {
            self.ccr_active[c] = self.ccr[c];
        }
        if set_flag {
            self.sr |= 1;
        }
        if self.cr1 & (1 << 3) != 0 {
            // One-pulse mode: the counter stops at the update event.
            self.cr1 &= !1;
        }
    }

    fn ccr_now(&self, c: usize) -> u32 {
        let preload = self.ccmr[c / 2] >> (8 * (c % 2)) & (1 << 3) != 0;
        if preload { self.ccr_active[c] } else { self.ccr[c] }
    }
    fn arr_now(&self) -> u32 {
        if self.cr1 & (1 << 7) != 0 { self.arr_active } else { self.arr }
    }

    /// Set the compare flags of channels whose CCR lies in the counter
    /// values crossed in the half-open step range (from, to].
    fn compare_crossed(&mut self, from: u32, steps: u64) {
        if steps == 0 {
            return;
        }
        let arr = self.arr_now() as u64;
        for c in 0..self.channels as usize {
            let ccr = self.ccr_now(c) as u64;
            if ccr > arr {
                continue;
            }
            let hit = if !self.down() {
                // Values visited: from+1 .. from+steps, modulo arr+1.
                let d = (ccr + arr + 1 - (from as u64 + 1) % (arr + 1)) % (arr + 1);
                d < steps
            } else {
                let d = ((from as u64 + arr + 1) - ccr - 1) % (arr + 1);
                d < steps
            };
            if hit {
                self.sr |= 1 << (c + 1);
            }
        }
    }

    /// Bring the counter to cycle `now`.
    fn advance(&mut self, sys: &System, now: u64) {
        if now <= self.at {
            return;
        }
        let from_at = self.at;
        self.at = now;
        if !self.running() {
            return;
        }
        let ticks = self.counting_ticks(sys, from_at, now);
        let start_total = self.psc_cnt + ticks;
        let psc0 = self.psc_cnt;
        let mut total = start_total;
        loop {
            let div = self.psc_active as u64 + 1;
            let steps = total / div;
            let arr = self.arr_now() as u64;
            let cnt = self.cnt as u64;
            // Steps until the next update event.
            let to_update = if !self.down() { arr.saturating_sub(cnt) + 1 } else { cnt + 1 };
            if steps < to_update {
                self.compare_crossed(self.cnt, steps);
                self.cnt = if !self.down() { (cnt + steps) as u32 } else { (cnt - steps) as u32 };
                self.psc_cnt = total % div;
                break;
            }
            self.compare_crossed(self.cnt, to_update);
            total -= to_update * div;
            let was = self.running();
            self.update_event(true);
            self.cnt = if !self.down() { 0 } else { self.arr_now() };
            if was && !self.running() {
                // One-pulse stop at the update: its exact cycle matters to
                // timers gated by this one.
                let used = (start_total - total).saturating_sub(psc0);
                let at = if self.gate_master().is_none() {
                    sys.p.f4.clocks.borrow().cycles_for_ticks(self.domain, from_at, used)
                } else {
                    now
                };
                self.publish_trgo(sys, at.min(now));
            }
            if !self.running() {
                self.psc_cnt = 0;
                break;
            }
            // Many whole periods at once: skip them (flags are sticky).
            let div = self.psc_active as u64 + 1;
            let period = (self.arr_now() as u64 + 1) * div;
            if total >= 2 * period {
                let n = total / period - 1;
                total -= n * period;
                for c in 0..self.channels as usize {
                    if self.ccr_now(c) <= self.arr_now() {
                        self.sr |= 1 << (c + 1);
                    }
                }
            }
        }
        self.update_irq(sys);
    }

    fn update_irq(&self, sys: &System) {
        let pend = self.sr & self.dier;
        let up = pend & 1 != 0;
        let cc = pend & 0x1E != 0;
        let other = pend & 0x60 != 0;
        if self.irq_up == self.irq_cc {
            sys.p.f4.irq_level(sys, self.irq_up, self.base, up || cc || other);
        } else {
            sys.p.f4.irq_level(sys, self.irq_up, self.base, up);
            sys.p.f4.irq_level(sys, self.irq_cc, self.base + 1, cc || other);
        }
    }

    /// Counter steps until the next event that raises an enabled interrupt.
    fn steps_to_event(&self) -> Option<u64> {
        if !self.running() {
            return None;
        }
        let arr = self.arr_now() as u64;
        let cnt = self.cnt as u64;
        let mut best: Option<u64> = None;
        let mut take = |s: u64| best = Some(best.map_or(s, |b: u64| b.min(s)));
        let to_update = if !self.down() { arr.saturating_sub(cnt) + 1 } else { cnt + 1 };
        // An update stops a one-pulse timer, and loads preloaded values
        // that change an output: schedule it even if masked.
        if self.dier & 1 != 0 || self.cr1 & (1 << 3) != 0 || self.preload_pending() {
            take(to_update);
        }
        for c in 0..self.channels as usize {
            if self.dier & (1 << (c + 1)) == 0 {
                continue;
            }
            let ccr = self.ccr_now(c) as u64;
            if ccr > arr {
                continue;
            }
            let d = if !self.down() {
                (ccr + arr + 1 - (cnt + 1) % (arr + 1)) % (arr + 1) + 1
            } else {
                ((cnt + arr + 1) - ccr - 1) % (arr + 1) + 1
            };
            // Preloaded CCR changes at the update: never look past it.
            take(d.min(to_update));
        }
        best
    }

    /// A preloaded ARR/CCR differs from the active one while it shapes an
    /// enabled output.
    fn preload_pending(&self) -> bool {
        let outputs = (0..self.channels as usize).any(|c| self.ccer & (1 << (4 * c)) != 0);
        if !outputs {
            return false;
        }
        (self.cr1 & (1 << 7) != 0 && self.arr != self.arr_active)
            || (0..self.channels as usize).any(|c| {
                self.ccer & (1 << (4 * c)) != 0
                    && self.ccmr[c / 2] >> (8 * (c % 2)) & (1 << 3) != 0
                    && self.ccr[c] != self.ccr_active[c]
            })
    }

    fn gate_open_at(&self, sys: &System, cycle: u64) -> bool {
        self.gate_master().map_or(true, |m| sys.p.f4.trgo_at(m, cycle))
    }

    /// The waveform channel `c` drives on its pin at `cycle` (the counter
    /// state must be at `cycle`).
    fn channel_wave(&self, sys: &System, c: usize, cycle: u64) -> Wave {
        let enabled = self.ccer & (1 << (4 * c)) != 0 && (!self.advanced || self.bdtr & (1 << 15) != 0);
        if !enabled {
            return Wave::Level(false);
        }
        let pol = self.ccer & (1 << (4 * c + 1)) != 0;
        let mode = (self.ccmr[c / 2] >> (8 * (c % 2) + 4)) & 7;
        if mode != 6 && mode != 7 {
            return Wave::Level(self.pwm_level(c).unwrap_or(pol));
        }
        if !self.running() || !self.gate_open_at(sys, cycle) {
            return Wave::Level(self.pwm_level(c).unwrap_or(pol));
        }
        let steps = self.arr_now() as u64 + 1;
        let ccr = (self.ccr_now(c) as u64).min(steps);
        // Steps with OCxREF active, starting at count 0 (PWM1) or ccr.
        let (active, start) = if mode == 6 { (ccr, 0) } else { (steps - ccr, ccr) };
        if active == 0 {
            return Wave::Level(pol);
        }
        if active == steps {
            return Wave::Level(!pol);
        }
        let hz = sys.p.f4.clocks.borrow().current().hz(self.domain).max(1) as u128;
        let div = self.psc_active as u128 + 1;
        let ps = |ticks: u128| (ticks * 1_000_000_000_000 / hz) as u64;
        let period_ps = ps(steps as u128 * div);
        let active_ps = ps(active as u128 * div);
        // Time of the current period's start (count 0).
        let into = self.cnt as u128 * div + self.psc_cnt as u128;
        let now_ps = sys.p.f4.ps(cycle);
        let period0 = now_ps.saturating_sub(ps(into));
        let act_start = period0 + ps(start as u128 * div);
        if !pol {
            Wave::Periodic { rise_ps: act_start, period_ps, high_ps: active_ps }
        } else {
            Wave::Periodic { rise_ps: act_start + active_ps, period_ps, high_ps: period_ps - active_ps }
        }
    }

    fn publish_waves(&mut self, sys: &System, cycle: u64) {
        self.gate_published = self.gate_open_at(sys, cycle);
        for c in 0..self.channels as usize {
            let w = self.channel_wave(sys, c, cycle);
            sys.p.f4.set_tim_wave(self.index, c as u8, cycle, w);
        }
    }

    /// Output level of channel `c` in PWM mode 1/2 (for inspection).
    pub fn pwm_level(&self, c: usize) -> Option<bool> {
        let mode = (self.ccmr[c / 2] >> (8 * (c % 2) + 4)) & 7;
        let ccr = self.ccr_now(c);
        let active = match mode {
            6 => self.cnt < ccr,
            7 => self.cnt >= ccr,
            4 => false,
            5 => true,
            _ => return None,
        };
        let pol = self.ccer & (1 << (4 * c + 1)) != 0;
        Some(active ^ pol)
    }

    fn sync(&mut self, sys: &System) {
        let now = F4Hub::now(sys);
        self.advance(sys, now);
    }

    /// Next cycle at which the gate master's TRGO differs from the gate
    /// level the output waves were published with.
    fn gate_change(&self, sys: &System) -> Option<u64> {
        let m = self.gate_master()?;
        if self.ccer & 0x1111 == 0 {
            return None;
        }
        let t = sys.p.f4.trgo.borrow();
        let v = &t[m];
        let last = v.last()?;
        if last.1 == self.gate_published {
            return None;
        }
        let first = v.iter().rev().take_while(|x| x.0 > self.at).last().map_or(last.0, |x| x.0);
        Some(first.max(self.at))
    }

    fn check_config(&self, sys: &System, offset: u32) {
        let unsupported = (self.cr1 >> 5) & 3 != 0 // center-aligned
            || (self.smcr & 0x7 != 0 && self.gate_master().is_none()) // slave modes but gated
            // Gated by a master whose TRGO is not "enable" (only reset and
            // enable master modes are modelled).
            || self.gate_master().is_some_and(|m| sys.p.f4.tim_mms.get()[m] > 1)
            || self.smcr & 0xFF00 != 0 // external trigger
            || self.dier & 0x5F00 != 0 // DMA requests
            || (0..self.channels as u32).any(|c| (self.ccmr[(c / 2) as usize] >> (8 * (c % 2))) & 3 != 0) // input capture
            || (self.advanced && self.rcr != 0);
        if unsupported {
            sys.strict_unmodelled(self.base + offset, true);
        }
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
        self.sync(sys);
        match offset {
            0x00 => self.cr1,
            0x04 => self.cr2,
            0x08 => self.smcr,
            0x0C => self.dier,
            0x10 => self.sr,
            0x18 => self.ccmr[0],
            0x1C => self.ccmr[1],
            0x20 => self.ccer,
            0x24 => self.cnt,
            0x28 => self.psc,
            0x2C => self.arr,
            0x30 if self.advanced => self.rcr,
            0x34..=0x40 if ((offset - 0x34) / 4) < self.channels as u32 => self.ccr[((offset - 0x34) / 4) as usize],
            0x44 if self.advanced => self.bdtr,
            0x48 => self.dcr,
            0x50 if matches!(self.index, 2 | 5 | 11) => self.or,
            _ => {
                sys.strict_unmodelled(self.base + offset, false);
                0
            }
        }
    }

    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        self.sync(sys);
        match offset {
            0x00 => {
                let was = self.running();
                self.cr1 = v & 0x3FF;
                if !was && self.running() {
                    self.psc_cnt = 0;
                }
                if was != self.running() {
                    let now = F4Hub::now(sys);
                    // Timers gated by this one catch up with the old level.
                    sys.p.f4_sync_timers(sys, now);
                    self.publish_trgo(sys, now);
                }
            }
            0x04 => {
                self.cr2 = v & 0x7FFD;
                // Master mode: TRGO only matters to a slave timer that
                // uses it; the slave checks the mode (`check_config`).
                let mut mms = sys.p.f4.tim_mms.get();
                mms[self.index as usize] = ((self.cr2 >> 4) & 7) as u8;
                sys.p.f4.tim_mms.set(mms);
                self.publish_trgo(sys, F4Hub::now(sys));
            }
            0x08 => self.smcr = v & 0xFFF7,
            0x0C => self.dier = v & 0x7FFF,
            0x10 => self.sr &= v | !0x1EFF, // rc_w0
            0x14 => {
                if v & 1 != 0 {
                    // UG: reinitialise the counter and update registers;
                    // UIF is set unless URS is set.
                    self.update_event(self.cr1 & (1 << 2) == 0);
                    self.cnt = if self.down() { self.arr_active } else { 0 };
                    self.psc_cnt = 0;
                    // UG must not stop a one-pulse timer that is running.
                    if self.cr1 & (1 << 3) != 0 {
                        self.cr1 |= v & 0; // CEN unchanged by UG
                    }
                }
                for c in 0..4 {
                    if v & (1 << (c + 1)) != 0 {
                        self.sr |= 1 << (c + 1);
                    }
                }
                if v & 0xE0 != 0 {
                    sys.strict_unmodelled(self.base + offset, true);
                }
            }
            0x18 => self.ccmr[0] = v,
            0x1C => self.ccmr[1] = v,
            0x20 => self.ccer = v & 0xFFFF,
            0x24 => {
                self.cnt = v & self.mask();
                self.psc_cnt = 0;
            }
            0x28 => self.psc = v & 0xFFFF,
            0x2C => self.arr = v & self.mask(),
            0x30 if self.advanced => self.rcr = v & 0xFF,
            0x34..=0x40 if ((offset - 0x34) / 4) < self.channels as u32 => {
                self.ccr[((offset - 0x34) / 4) as usize] = v & self.mask()
            }
            0x44 if self.advanced => self.bdtr = v,
            0x48 => self.dcr = v,
            0x50 if matches!(self.index, 2 | 5 | 11) => self.or = v,
            _ => {
                sys.strict_unmodelled(self.base + offset, true);
                return;
            }
        }
        if self.cr1 & (1 << 3) != 0 && self.down() {
            // keep: one-pulse downcounting is allowed
        }
        self.check_config(sys, offset);
        self.update_irq(sys);
        let now = F4Hub::now(sys);
        self.publish_waves(sys, now);
        sys.request_resched();
    }

    fn next_event(&self, sys: &System) -> Option<u64> {
        let gate = self.gate_change(sys);
        let ev = self.steps_to_event().map(|steps| {
            let div = self.psc_active as u64 + 1;
            let ticks = (steps * div).saturating_sub(self.psc_cnt);
            sys.p.f4.clocks.borrow().cycles_for_ticks(self.domain, self.at, ticks.max(1))
        });
        match (gate, ev) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (a, b) => a.or(b),
        }
    }

    fn service(&mut self, sys: &System, now: u64) {
        self.advance(sys, now);
        self.publish_waves(sys, now);
    }

    fn pwm_duty(&self, channel: u32) -> Option<u32> {
        let c = channel as usize;
        if c >= self.channels as usize {
            return None;
        }
        let mode = (self.ccmr[c / 2] >> (8 * (c % 2) + 4)) & 7;
        if mode != 6 && mode != 7 {
            return None;
        }
        let arr = self.arr_now() as u64 + 1;
        let ccr = (self.ccr_now(c) as u64).min(arr);
        let d = ccr * 10_000 / arr;
        Some(if mode == 6 { d as u32 } else { 10_000 - d as u32 })
    }

    fn reset_model(&mut self, sys: &System) {
        *self = Tim::new(self.index, self.base, self.bits32, self.channels, self.advanced, self.irq_up, self.irq_cc);
        let mut mms = sys.p.f4.tim_mms.get();
        mms[self.index as usize] = 0;
        sys.p.f4.tim_mms.set(mms);
        self.update_irq(sys);
        self.publish_waves(sys, F4Hub::now(sys));
    }
}
