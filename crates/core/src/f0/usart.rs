//! STM32F0 USART (RM0360 §23): asynchronous 7, 8 and 9 bit frames with
//! parity, 1 or 2 stop bits, oversampling by 16 or 8, the idle frame after
//! TE, overrun with and without OVRDIS, idle line, character match, the
//! receiver timeout (USART1 only on the F030x8), interrupts and DMA.
//!
//! The board supplies received frames through `F4Hub::uart_rx` (they
//! arrive back to back at the programmed rate) and reads sent ones from
//! `uart_tx`; a frame there is its data bits, parity included when it
//! falls in the low eight. `uart_instant_tx` works as on the F4 model;
//! the Renode-like `uart_rx_fifo` does not exist here.
//!
//! Reported: synchronous mode, half duplex, hardware flow control and
//! driver enable, auto baud rate, mute mode, break requests, line
//! inversion and swapping, 0.5 and 1.5 stop bits.

use super::{cycle_of, min_event, now_ps, ps_at, Req, PS};
use crate::soc::UartByte;
use crate::peripherals::Peripheral;
use crate::system::System;

const PE: u32 = 1;
const ORE: u32 = 1 << 3;
const IDLE: u32 = 1 << 4;
const RXNE: u32 = 1 << 5;
const TC: u32 = 1 << 6;
const TXE: u32 = 1 << 7;
const RTOF: u32 = 1 << 11;
const BUSY: u32 = 1 << 16;
const CMF: u32 = 1 << 17;

const UE: u32 = 1;
const RE: u32 = 1 << 2;
const TE: u32 = 1 << 3;
const PCE: u32 = 1 << 10;
const RTOEN: u32 = 1 << 23;

/// INFERRED: a clock-gated frame retains the remaining fraction of its
/// bit time. The board interface transports frames, not line transitions.
#[derive(Clone, Copy)]
enum ClockStop {
    Idle,
    Timed { kernel: u128, units_per_second: u128 },
}

pub struct Usart {
    index: u8,
    base: u32,
    irq: u16,
    cr1: u32,
    cr2: u32,
    cr3: u32,
    brr: u32,
    rtor: u32,
    isr: u32,
    rdr: u32,
    tdr: Option<u32>,
    /// Frame in the shift register and the time its last stop bit ends.
    shifting: Option<(u32, u128)>,
    /// End of the idle frame that follows TE.
    tx_from: u128,
    receiving: Option<(u32, u128)>,
    idle_at: Option<u128>,
    rto_at: Option<u128>,
    stopped: Option<ClockStop>,
}

impl Usart {
    pub fn new(index: u8, base: u32, irq: u16) -> Self {
        Usart {
            index, base, irq,
            cr1: 0, cr2: 0, cr3: 0, brr: 0, rtor: 0,
            isr: TXE | TC,
            rdr: 0,
            tdr: None,
            shifting: None,
            tx_from: 0,
            receiving: None,
            idle_at: None,
            rto_at: None,
            stopped: None,
        }
    }

    fn on(&self, bit: u32) -> bool {
        self.cr1 & UE != 0 && self.cr1 & bit != 0
    }
    fn data_bits(&self) -> u32 {
        match (self.cr1 >> 28 & 1, self.cr1 >> 12 & 1) {
            (0, 0) => 8,
            (0, 1) => 9,
            _ => 7,
        }
    }
    fn kernel_hz(&self, sys: &System) -> u128 {
        let hz = if self.index == 1 { sys.p.f0.usart1_hz.get() } else { super::clocks(sys).pclk1 };
        u128::from(hz)
    }
    /// One bit time in ps, 0 without a clock or a valid divider.
    fn bit_ps(&self, sys: &System) -> u128 {
        let hz = self.kernel_hz(sys);
        let (div, over) = if self.cr1 & 1 << 15 != 0 {
            ((self.brr & 0xFFF0 | (self.brr & 7) << 1) as u128, 2)
        } else {
            (self.brr as u128, 1)
        };
        if hz == 0 || div < 16 { 0 } else { div * PS / (over * hz) }
    }
    fn frame_ps(&self, sys: &System) -> u128 {
        let stop = if self.cr2 >> 12 & 3 == 2 { 2 } else { 1 };
        self.bit_ps(sys) * (1 + self.data_bits() + stop) as u128
    }
    fn parity(&self, data: u32) -> u32 {
        data.count_ones() + (self.cr1 >> 9 & 1) & 1
    }

    fn update(&self, sys: &System) {
        let f = |f: u32, en: bool| self.isr & f != 0 && en;
        let c = |b: u32| self.cr1 & 1 << b != 0;
        let running = self.stopped.is_none();
        let level = running && self.cr1 & UE != 0
            && (f(TXE, c(7)) || f(TC, c(6)) || f(RXNE | ORE, c(5)) || f(IDLE, c(4)) || f(PE, c(8))
                || f(RTOF, c(26)) || f(CMF, c(14)) || f(ORE, self.cr3 & 1 != 0));
        sys.p.soc.irq_level(sys, self.irq, self.base, level);
        let (tx, rx) = if self.index == 1 { (Req::Usart1Tx, Req::Usart1Rx) } else { (Req::Usart2Tx, Req::Usart2Rx) };
        sys.p.f0.dma_level(sys, tx, running && self.on(TE) && self.cr3 & 1 << 7 != 0 && self.isr & TXE != 0);
        sys.p.f0.dma_level(sys, rx, running && self.on(RE) && self.cr3 & 1 << 6 != 0 && self.isr & RXNE != 0);
    }

    /// Move the TDR into the shift register from `at` on.
    fn start_tx(&mut self, sys: &System, at: u128) {
        if self.stopped.is_some() || self.shifting.is_some() || !self.on(TE) {
            return;
        }
        let at = at.max(self.tx_from);
        if at > now_ps(sys) {
            return;
        }
        if let Some(d) = self.tdr.take() {
            self.shifting = Some((d, at + self.frame_ps(sys)));
            self.isr |= TXE;
            sys.request_resched();
        }
    }

    fn start_rx(&mut self, sys: &System, at: u128) {
        if self.stopped.is_some() || self.receiving.is_some() || !self.on(RE) || self.bit_ps(sys) == 0 {
            return;
        }
        if let Some(b) = sys.p.f4.uart_rx.borrow_mut()[self.index as usize].pop_front() {
            self.receiving = Some((b as u32, at + self.frame_ps(sys)));
            self.idle_at = None;
            self.rto_at = None;
            sys.request_resched();
        }
    }

    fn received(&mut self, sys: &System, d: u32, at: u128) {
        let bits = self.data_bits();
        let d = d & ((1 << bits) - 1);
        if self.isr & RXNE != 0 && self.cr3 & 1 << 12 == 0 {
            self.isr |= ORE; // the new frame is lost
        } else {
            self.rdr = d;
            self.isr |= RXNE;
            // A 9-bit frame from an 8-bit host queue has no parity to check.
            if self.cr1 & PCE != 0 && bits < 9 && self.parity(d & ((1 << (bits - 1)) - 1)) != d >> (bits - 1) {
                self.isr |= PE;
            }
        }
        if d & 0xFF == self.cr2 >> 24 {
            self.isr |= CMF;
        }
        self.idle_at = Some(at + self.frame_ps(sys));
        if self.cr2 & RTOEN != 0 {
            self.rto_at = Some(at + self.bit_ps(sys) * (self.rtor & 0xFF_FFFF) as u128);
        }
    }

    /// Running deadlines are absolute picoseconds. At a stop, replace
    /// each one by its remaining duration in the units of ClockStop.
    fn map_deadlines(&mut self, map: impl Fn(u128) -> u128) {
        self.tx_from = map(self.tx_from);
        if let Some((_, end)) = &mut self.shifting { *end = map(*end); }
        if let Some((_, end)) = &mut self.receiving { *end = map(*end); }
        self.idle_at = self.idle_at.map(&map);
        self.rto_at = self.rto_at.map(map);
    }

    fn suspend(&mut self, sys: &System, now: u128) -> bool {
        if self.stopped.is_some() || self.cr1 & UE == 0 {
            return true;
        }
        // Finish events on the edge. A byte still in TDR and the
        // initial TE idle interval are also subject to the gate.
        self.advance(sys, now);
        if self.is_enabled() {
            let port = self.index as usize - 1;
            let hub = &sys.p.f0;
            let count = &hub.usart_interruptions[port];
            if count.get() == 0 {
                hub.first_usart_interruption[port].set(Some(crate::soc::Soc::now(sys)));
            }
            count.set(count.get().saturating_add(1));
        } else if self.tdr.is_none() && self.idle_at.is_none() && self.rto_at.is_none()
            && (!self.on(TE) || self.tx_from <= now)
        {
            self.stopped = Some(ClockStop::Idle);
            return true;
        }
        let kernel = self.kernel_hz(sys);
        let core = u128::from(super::clocks(sys).hclk);
        // PCLK can be HCLK / 16. Keep that fraction even after switching
        // back to a faster clock: a second pause can land between kernel
        // ticks left over from the first. SYSCLK can also exceed HCLK.
        // Unrelated clocks retain picosecond precision.
        let units_per_second = if kernel != 0 && core.max(kernel).is_multiple_of(core.min(kernel)) {
            core.max(kernel) * 16
        } else {
            PS
        };
        self.map_deadlines(|end| (end.saturating_sub(now) * units_per_second + PS / 2) / PS);
        self.stopped = Some(ClockStop::Timed { kernel, units_per_second });
        kernel != 0
    }

    fn resume(&mut self, sys: &System, now: u128) -> bool {
        let Some(stop) = self.stopped else { return true };
        if let ClockStop::Timed { kernel, units_per_second } = stop {
            let new_kernel = self.kernel_hz(sys);
            if kernel == 0 || new_kernel == 0 {
                return false;
            }
            // BRR cannot change while enabled. Convert remaining kernel
            // ticks to core cycles, carrying the fraction into the next
            // buffered frame instead of rounding twice.
            let core = u128::from(super::clocks(sys).hclk);
            let at = crate::soc::Soc::now(sys);
            let denominator = units_per_second * new_kernel;
            self.map_deadlines(|left| {
                let numerator = left * kernel * core;
                let whole = numerator / denominator;
                let fraction_ps = (numerator % denominator) * PS / (denominator * core);
                ps_at(sys, at + whole as u64) + fraction_ps
            });
        }
        self.stopped = None;
        self.advance(sys, now);
        true
    }

    fn advance(&mut self, sys: &System, now: u128) {
        if self.stopped.is_some() {
            return;
        }
        while let Some((d, end)) = self.shifting.filter(|s| s.1 <= now) {
            sys.p.f4.uart_tx.borrow_mut()[self.index as usize].push(UartByte { cycle: cycle_of(sys, end), byte: d as u8 });
            self.shifting = None;
            self.start_tx(sys, end);
            if self.shifting.is_none() {
                self.isr |= TC;
            }
        }
        while let Some((d, end)) = self.receiving.filter(|s| s.1 <= now) {
            self.receiving = None;
            self.received(sys, d, end);
            self.start_rx(sys, end);
        }
        if self.receiving.is_none() {
            if self.idle_at.is_some_and(|t| t <= now) {
                self.idle_at = None;
                self.isr |= IDLE;
            }
            if self.rto_at.is_some_and(|t| t <= now) {
                self.rto_at = None;
                self.isr |= RTOF;
            }
        }
        self.start_tx(sys, now);
        self.start_rx(sys, now);
    }

    fn write_tdr(&mut self, sys: &System, now: u128, v: u32) {
        if !self.on(TE) || self.tdr.is_some() || self.bit_ps(sys) == 0 {
            // Transmitter off, TXE clear (the waiting frame is lost), or no
            // usable baud rate.
            sys.strict_unmodelled(self.base + 0x28, true);
            if !self.on(TE) || self.bit_ps(sys) == 0 {
                return;
            }
        }
        let bits = self.data_bits();
        let mut d = v & ((1 << bits) - 1);
        if self.cr1 & PCE != 0 {
            d &= (1 << (bits - 1)) - 1;
            d |= self.parity(d) << (bits - 1);
        }
        self.isr &= !TC;
        if sys.p.f4.uart_instant_tx.get() & 1 << self.index != 0 {
            let cycle = crate::soc::Soc::now(sys);
            sys.p.f4.uart_tx.borrow_mut()[self.index as usize].push(UartByte { cycle, byte: d as u8 });
            self.isr |= TXE | TC;
            return;
        }
        self.tdr = Some(d);
        self.isr &= !TXE;
        self.start_tx(sys, now);
        sys.request_resched();
    }
}

impl Peripheral for Usart {
    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        self.advance(sys, now_ps(sys));
        let v = match offset {
            0x00 => self.cr1,
            0x04 => self.cr2,
            0x08 => self.cr3,
            0x0C => self.brr,
            0x14 if self.index == 1 => self.rtor,
            0x18 | 0x20 => 0,
            0x1C => {
                self.isr
                    | if self.receiving.is_some() { BUSY } else { 0 }
                    | u32::from(self.on(TE)) << 21
                    | u32::from(self.on(RE)) << 22
            }
            0x24 => {
                self.isr &= !RXNE;
                self.rdr
            }
            0x28 => self.tdr.unwrap_or(0),
            _ => {
                sys.strict_unmodelled(self.base + offset, false); // GTPR: no smartcard, IrDA
                0
            }
        };
        self.update(sys);
        v
    }

    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        let now = now_ps(sys);
        self.advance(sys, now);
        let bad = |c: bool| {
            if c {
                sys.strict_unmodelled(self.base + offset, true);
            }
        };
        let enabled = self.cr1 & UE != 0;
        match offset {
            0x00 => {
                let was = self.cr1;
                bad(v & 1 << 13 != 0 || v & 0xE000_0002 != 0 || v >> 28 & 1 == 1 && v >> 12 & 1 == 1);
                bad(self.index != 1 && v & 1 << 26 != 0);
                // Word length, oversampling and parity need UE = 0.
                bad(was & v & UE != 0 && (was ^ v) & 0x1000_9600 != 0);
                self.cr1 = v & 0x1FFF_FFFD;
                if v & UE == 0 {
                    // Transfers are abandoned, flags return to reset (§23.7.1).
                    self.stopped = None;
                    self.shifting = None;
                    self.tdr = None;
                    self.receiving = None;
                    self.idle_at = None;
                    self.rto_at = None;
                    self.isr = TXE | TC;
                } else {
                    if self.on(TE) && !(was & UE != 0 && was & TE != 0) {
                        self.tx_from = now + self.frame_ps(sys);
                    }
                    if v & RE == 0 {
                        self.receiving = None;
                    }
                }
                self.start_rx(sys, now);
            }
            0x04 => {
                bad(v & 0x007F_8800 != 0 || v >> 12 & 1 != 0 || self.index != 1 && v & RTOEN != 0);
                bad(enabled && (v ^ self.cr2) & 0xFF00_3010 != 0);
                self.cr2 = v & 0xFFFF_FFF0;
            }
            0x08 => {
                bad(v & !0x38C1 != 0);
                self.cr3 = v & 0xFFFF;
            }
            0x0C => {
                bad(enabled);
                if !enabled {
                    self.brr = v & 0xFFFF;
                }
            }
            0x14 if self.index == 1 => {
                bad(v >> 24 != 0); // block length: smartcard only
                self.rtor = v;
            }
            0x18 => {
                bad(v & !8 != 0);
                if v & 8 != 0 {
                    self.isr &= !RXNE;
                }
            }
            0x20 => self.isr &= !(v & (0x5F & !RXNE | RTOF | CMF)),
            0x28 => self.write_tdr(sys, now, v),
            _ => bad(true),
        }
        self.update(sys);
        sys.request_resched();
    }

    fn clock_gate(&mut self, sys: &System, enabled: bool) -> bool {
        let now = now_ps(sys);
        let supported = if enabled { self.resume(sys, now) } else { self.suspend(sys, now) };
        self.update(sys);
        supported
    }

    fn next_event(&self, sys: &System) -> Option<u64> {
        if self.stopped.is_some() {
            return None;
        }
        let mut t = self.shifting.map(|s| s.1);
        if self.shifting.is_none() && self.tdr.is_some() && self.on(TE) {
            t = Some(self.tx_from);
        }
        let mut rx = self.receiving.map(|r| r.1);
        if rx.is_none() {
            rx = match (self.idle_at, self.rto_at) {
                (Some(a), Some(b)) => Some(a.min(b)),
                (a, b) => a.or(b),
            };
        }
        min_event(t.map(|t| cycle_of(sys, t)), rx.map(|t| cycle_of(sys, t)))
    }
    fn service(&mut self, sys: &System, now: u64) {
        self.advance(sys, ps_at(sys, now));
        self.update(sys);
    }
    fn rx_byte(&mut self, sys: &System, _byte: u8) {
        self.advance(sys, now_ps(sys));
        self.update(sys);
    }
    fn is_enabled(&self) -> bool {
        self.shifting.is_some() || self.receiving.is_some()
    }
    fn reset_model(&mut self, sys: &System) {
        *self = Usart::new(self.index, self.base, self.irq);
        self.update(sys);
    }
}

#[cfg(test)]
mod tests {
    use crate::f0::testkit::*;
    use crate::mcu::Mcu;

    const U1: u32 = 0x4001_3800;
    const U2: u32 = 0x4000_4400;

    fn feed(m: &Mcu, i: usize, b: &[u8]) {
        m.sys.p.f4.uart_rx.borrow_mut()[i].extend(b);
        m.sys.p.rx_byte(&m.sys, if i == 1 { U1 } else { U2 }, 0);
    }

    #[test]
    fn transmission_paces_at_the_baud_rate_after_the_idle_frame() {
        let mut m = clocked();
        w(&m, U1 + 0xC, 80); // 100 kBd: 80 cycles per bit
        w(&m, U1, 1 | 1 << 3);
        assert_eq!(r(&m, U1 + 0x1C), 0xC0 | 1 << 21);
        w(&m, U1 + 0x28, 0x55);
        run(&mut m, 799);
        assert_eq!(r(&m, U1 + 0x1C) & 0xC0, 0, "idle frame first");
        run(&mut m, 1);
        assert_eq!(r(&m, U1 + 0x1C) & 0xC0, 0x80);
        m.sys.p.write(&m.sys, U1 + 0x28, 1, 0x66);
        run(&mut m, 1601);
        assert_eq!(r(&m, U1 + 0x1C) & 0xC0, 0xC0);
        let tx: Vec<_> = m.sys.p.f4.uart_tx.borrow()[1].iter().map(|b| (b.cycle, b.byte)).collect();
        assert_eq!(tx, [(1600, 0x55), (2400, 0x66)]);
        assert_clean(&m);
    }

    #[test]
    fn overrun_keeps_the_first_byte_and_ovrdis_the_last() {
        for ovrdis in [false, true] {
            let mut m = clocked();
            w(&m, U2 + 0xC, 80);
            w(&m, U2 + 8, u32::from(ovrdis) << 12);
            w(&m, U2, 1 | 1 << 2 | 1 << 5);
            feed(&m, 2, &[0x31, 0x32]);
            run(&mut m, 1601);
            assert!(pending(&m, 28));
            assert_eq!(r(&m, U2 + 0x1C) & 0x28, if ovrdis { 0x20 } else { 0x28 });
            assert_eq!(r(&m, U2 + 0x24), if ovrdis { 0x32 } else { 0x31 });
            w(&m, U2 + 0x20, 1 << 3);
            assert_eq!(r(&m, U2 + 0x1C) & 0x28, 0);
            assert!(!pending(&m, 28));
            assert_clean(&m);
        }
    }

    #[test]
    fn idle_timeout_match_and_parity() {
        let mut m = clocked();
        w(&m, U1 + 0xC, 80);
        w(&m, U1 + 0x14, 25);
        w(&m, U1 + 4, 1 << 23 | 0x41 << 24);
        w(&m, U1, 1 | 1 << 2 | 1 << 10); // 7 data bits, even parity
        feed(&m, 1, &[0x41, 0x43]); // 0x41 has even parity, 0x43 not
        run(&mut m, 801);
        assert_eq!(r(&m, U1 + 0x1C) & (1 << 17 | 1 << 5 | 1), 1 << 17 | 1 << 5);
        r(&m, U1 + 0x24);
        run(&mut m, 800);
        assert_eq!(r(&m, U1 + 0x1C) & 1, 1);
        run(&mut m, 790);
        assert_eq!(r(&m, U1 + 0x1C) & 0x810, 0);
        run(&mut m, 10);
        assert_eq!(r(&m, U1 + 0x1C) & 0x810, 0x10, "IDLE after one frame");
        run(&mut m, 1200);
        assert_eq!(r(&m, U1 + 0x1C) & 0x810, 0x810, "RTOF after 25 bits");
        assert_clean(&m);
    }

    #[test]
    fn oversampling_by_8_and_features_that_are_missing() {
        let mut m = clocked();
        // 1 MBd: USARTDIV 16, BRR = 0x10.
        w(&m, U1 + 0xC, 0x10);
        w(&m, U1, 1 << 15 | 1 << 3 | 1);
        w(&m, U1 + 0x28, 1);
        run(&mut m, 161);
        assert_eq!(m.sys.p.f4.uart_tx.borrow()[1][0].cycle, 160);
        assert_clean(&m);
        w(&m, U1 + 0xC, 0x20); // BRR while enabled
        w(&m, U1 + 8, 1 << 8); // RTSE
        w(&m, U1 + 0x18, 2); // break
        w(&m, U2 + 0x14, 1); // no receiver timeout
        w(&m, U2 + 0x28, 1); // transmitter off
        assert_eq!(errors(&m), [U1 + 0xC, U1 + 8, U1 + 0x18, U2 + 0x14, U2 + 0x28]);
        assert_eq!(r(&m, U1 + 0xC), 0x10);
    }
}

#[cfg(test)]
mod clock_tests;
