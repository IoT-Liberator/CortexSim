//! DMA controllers (UM ch. 10): seven channels on DMA0, five on DMA1, with
//! the fixed request mapping of tables 10-3 and 10-4. A channel moves one
//! item per request; the data moves between bus slices in `Mcu`.
//!
//! Modelled: both directions, memory to memory, increments, independent
//! widths (a narrower destination takes the low part, a wider one is
//! zero-extended), circular mode, half/full transfer flags and interrupts,
//! software priority, resuming a paused channel.
//!
//! Not modelled: bus arbitration time and ERRIF (a bad address is reported
//! as an unmapped access). The timers, DAC, SDIO and ADC2 raise no request
//! here (the timer model reports their DMA enables).

use super::{dma_line, req};
use crate::f4::dma::Request;
use crate::soc::dma::Beat;
use crate::peripherals::Peripheral;
use crate::system::System;

const CHEN: u32 = 1;
const DIR: u32 = 1 << 4;
const CMEN: u32 = 1 << 5;
const PNAGA: u32 = 1 << 6;
const MNAGA: u32 = 1 << 7;
const M2M: u32 = 1 << 14;
/// Interrupt enables FTFIE, HTFIE, ERRIE.
const IE: u32 = 0xE;

const GIF: u32 = 1;
const FTF: u32 = 1 << 1;
const HTF: u32 = 1 << 2;

/// Requests served by (controller, channel), limited to those the models
/// raise.
fn requests(ctrl: u8, ch: usize) -> u32 {
    let u = |i, tx| Request::usart(i, tx).map_or(0, |r| 1u32 << r as u8);
    let s = |i, tx| 1u32 << req::spi(i, tx);
    let c = |i, tx| 1u32 << req::i2c(i, tx);
    match (ctrl, ch) {
        (0, 0) => 1 << req::ADC0,
        (0, 1) => s(1, false) | u(3, true),
        (0, 2) => s(1, true) | u(3, false),
        (0, 3) => s(2, false) | u(1, true) | c(2, true),
        (0, 4) => s(2, true) | u(1, false) | c(2, false),
        (0, 5) => u(2, false) | c(1, true),
        (0, 6) => u(2, true) | c(1, false),
        (1, 0) => s(3, false),
        (1, 1) => s(3, true),
        (1, 2) => u(4, false),
        (1, 4) => u(4, true),
        _ => 0,
    }
}

#[derive(Clone, Copy, Default)]
struct Channel {
    ctl: u32,
    cnt: u32,
    paddr: u32,
    maddr: u32,
    /// Count programmed (reload value in circular mode).
    total: u32,
    /// Items moved since the count or an address was written.
    done: u32,
    flags: u32,
}

pub struct Dma {
    index: u8,
    base: u32,
    irqs: &'static [u16],
    ch: Vec<Channel>,
}

impl Dma {
    pub fn new(index: u8, base: u32, irqs: &'static [u16]) -> Self {
        Dma { index, base, irqs, ch: vec![Channel::default(); irqs.len()] }
    }

    fn update(&self, sys: &System, n: usize) {
        let c = &self.ch[n];
        sys.p.f4.irq_level(sys, self.irqs[n], self.base + n as u32, c.flags & c.ctl & IE != 0);
        let mut left = sys.p.f4.gd.dma_left.get();
        for (bit, l) in left.iter_mut().enumerate() {
            if requests(self.index, n) >> bit & 1 != 0 {
                *l = if c.ctl & CHEN != 0 { c.cnt } else { 0 };
            }
        }
        sys.p.f4.gd.dma_left.set(left);
        let m2m = self.ch.iter().any(|c| c.ctl & (CHEN | M2M) == CHEN | M2M && c.cnt != 0);
        let all = &sys.p.f4.gd.m2m;
        all[self.index as usize].set(m2m);
        dma_line(sys, req::M2M, all[0].get() || all[1].get());
    }
}

impl Peripheral for Dma {
    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        let n = (offset.wrapping_sub(8) / 20) as usize;
        match offset {
            0x00 => self.ch.iter().enumerate().fold(0, |v, (i, c)| {
                v | (c.flags | if c.flags != 0 { GIF } else { 0 }) << (4 * i)
            }),
            // INTC is write-only. Drivers that set a bit in it read it first;
            // that it gives 0 is INFERRED.
            0x04 => 0,
            _ if offset >= 8 && n < self.ch.len() => {
                let c = &self.ch[n];
                match (offset - 8) % 20 {
                    0x00 => c.ctl,
                    0x04 => c.cnt,
                    0x08 => c.paddr,
                    0x0C => c.maddr,
                    _ => {
                        sys.strict_unmodelled(self.base + offset, false);
                        0
                    }
                }
            }
            _ => {
                sys.strict_unmodelled(self.base + offset, false);
                0
            }
        }
    }

    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        if offset == 0x04 {
            for n in 0..self.ch.len() {
                let f = v >> (4 * n) & 0xF;
                // Clearing the global flag clears all of the channel's.
                self.ch[n].flags &= if f & GIF != 0 { 0 } else { !f };
                self.update(sys, n);
            }
            return;
        }
        let n = (offset.wrapping_sub(8) / 20) as usize;
        if offset < 8 || n >= self.ch.len() || (offset - 8) % 20 == 0x10 {
            sys.strict_unmodelled(self.base + offset, true);
            return;
        }
        let c = &mut self.ch[n];
        let on = c.ctl & CHEN != 0;
        match (offset - 8) % 20 {
            0x00 => {
                let reserved = v & !0x7FFF != 0 || v >> 8 & 3 == 3 || v >> 10 & 3 == 3;
                // Circular mode excludes memory to memory.
                if reserved || v & (M2M | CMEN) == M2M | CMEN {
                    sys.strict_unmodelled(self.base + offset, true);
                }
                // Only CHEN and the interrupt enables change while the
                // channel runs.
                let m = if on { CHEN | IE } else { 0x7FFF };
                c.ctl = c.ctl & !m | v & m;
                if c.ctl & CHEN != 0 && !on {
                    sys.request_resched();
                }
            }
            // CNT and the addresses are read-only while CHEN is set.
            0x04 if !on => {
                c.cnt = v & 0xFFFF;
                c.total = c.cnt;
                c.done = 0;
            }
            0x08 if !on => (c.paddr, c.done) = (v, 0),
            0x0C if !on => (c.maddr, c.done) = (v, 0),
            _ => {}
        }
        self.update(sys, n);
    }

    fn dma_next(&mut self, lines: u32) -> Option<Beat> {
        let ready = |(n, c): &(usize, &Channel)| {
            c.ctl & CHEN != 0 && c.cnt != 0 && (c.ctl & M2M != 0 || lines & requests(self.index, *n) != 0)
        };
        // Highest software priority, then the lowest channel.
        let (n, c) = self.ch.iter().enumerate().filter(ready).min_by_key(|(n, c)| (3 - (c.ctl >> 12 & 3), *n))?;
        let (ps, ms) = (1 << (c.ctl >> 8 & 3), 1 << (c.ctl >> 10 & 3));
        let p = c.paddr.wrapping_add(if c.ctl & PNAGA != 0 { ps * c.done } else { 0 });
        let m = c.maddr.wrapping_add(if c.ctl & MNAGA != 0 { ms * c.done } else { 0 });
        let m2m = c.ctl & M2M != 0;
        let stream = n as u8;
        Some(if c.ctl & DIR != 0 {
            Beat { stream, src: m, dst: p, src_size: ms, dst_size: ps, src_periph: false, dst_periph: !m2m }
        } else {
            Beat { stream, src: p, dst: m, src_size: ps, dst_size: ms, src_periph: !m2m, dst_periph: false }
        })
    }

    fn dma_done(&mut self, sys: &System, n: usize) {
        let c = &mut self.ch[n];
        // The channel may have been stopped by the access itself.
        c.cnt = c.cnt.saturating_sub(1);
        c.done += 1;
        if c.done == c.total / 2 {
            c.flags |= HTF;
        }
        if c.cnt == 0 {
            c.flags |= FTF;
            *sys.p.f4.gd.dma_transfers.borrow_mut().entry((self.index, n as u8, c.total)).or_default() += 1;
            if c.ctl & CMEN != 0 {
                c.cnt = c.total;
                c.done = 0;
            }
        }
        self.update(sys, n);
    }

    fn reset_model(&mut self, sys: &System) {
        for n in 0..self.ch.len() {
            self.ch[n] = Channel::default();
            self.update(sys, n);
        }
    }

    /// A channel is in the middle of a transfer.
    fn is_enabled(&self) -> bool {
        self.ch.iter().any(|c| c.ctl & CHEN != 0 && c.cnt != 0)
    }
}
