//! STM32F4 DMA controller (RM0402 §9): eight streams per controller, each
//! with CR/NDTR/PAR/M0AR/M1AR/FCR, and the LISR/HISR flags with their
//! clear registers.
//!
//! Modelled: all three directions, request selection for every peripheral
//! modelled, direct mode (one item per request), FIFO mode with thresholds,
//! packing between different sizes, FIFO level (FS) and flush, bursts as the
//! number of items a request moves, circular and double-buffer mode, half
//! and full transfer flags and interrupts, stream priorities, the FIFO
//! configuration check (FEIF) and writes to the memory address in use
//! (TEIF). The data moves between bus slices in `Mcu`, which owns memory: a
//! request raised during a slice is served at its end.
//!
//! Simplified: transfers take no bus time, so a memory-to-memory stream
//! runs at once and overruns of the FIFO itself (FEIF) or of direct mode
//! (DMEIF) never happen; a burst is not atomic; an access outside every
//! region is reported in strict mode instead of setting TEIF.
//!
//! Not modelled (reported when enabled): the peripheral as flow controller
//! (only SDIO uses it), and memory-to-memory on DMA1, which has no path for
//! it.

use super::F4Hub;
use crate::peripherals::Peripheral;
use crate::system::System;

/// Request lines of the peripherals that hold them until served, a bit each
/// in `F4Hub::dma_requests`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Request {
    Usart1Rx = 0,
    Usart1Tx,
    Usart2Rx,
    Usart2Tx,
    Usart6Rx,
    Usart6Tx,
    Usart3Rx,
    Usart3Tx,
    // For the GD32F30x, which reuses the USART model and numbers its own
    // lines from 16: every USART line stays below 10.
    Uart4Rx,
    Uart4Tx,
    I2c1Rx,
    I2c1Tx,
    I2c2Rx,
    I2c2Tx,
    I2c3Rx,
    I2c3Tx,
    Spi1Rx,
    Spi1Tx,
    Spi2Rx,
    Spi2Tx,
    Spi3Rx,
    Spi3Tx,
    Spi4Rx,
    Spi4Tx,
    Spi5Rx,
    Spi5Tx,
    Adc1,
}

impl Request {
    pub fn usart(index: u8, tx: bool) -> Option<Request> {
        Some(match (index, tx) {
            (1, false) => Request::Usart1Rx,
            (1, true) => Request::Usart1Tx,
            (2, false) => Request::Usart2Rx,
            (2, true) => Request::Usart2Tx,
            (3, false) => Request::Usart3Rx,
            (3, true) => Request::Usart3Tx,
            (6, false) => Request::Usart6Rx,
            (6, true) => Request::Usart6Tx,
            (4, false) => Request::Uart4Rx,
            (4, true) => Request::Uart4Tx,
            _ => return None,
        })
    }
    pub fn i2c(index: u8, tx: bool) -> Option<Request> {
        Some(match (index, tx) {
            (1, false) => Request::I2c1Rx,
            (1, true) => Request::I2c1Tx,
            (2, false) => Request::I2c2Rx,
            (2, true) => Request::I2c2Tx,
            (3, false) => Request::I2c3Rx,
            (3, true) => Request::I2c3Tx,
            _ => return None,
        })
    }
    pub fn spi(index: u8, tx: bool) -> Option<Request> {
        Some(match (index, tx) {
            (1, false) => Request::Spi1Rx,
            (1, true) => Request::Spi1Tx,
            (2, false) => Request::Spi2Rx,
            (2, true) => Request::Spi2Tx,
            (3, false) => Request::Spi3Rx,
            (3, true) => Request::Spi3Tx,
            (4, false) => Request::Spi4Rx,
            (4, true) => Request::Spi4Tx,
            (5, false) => Request::Spi5Rx,
            (5, true) => Request::Spi5Tx,
            _ => return None,
        })
    }
}

/// DMA requests of a timer. They are pulses, latched in
/// `Signals::tim_dma` until a stream takes them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum TimReq {
    Up = 0,
    Cc1,
    Cc2,
    Cc3,
    Cc4,
    Com,
    Trig,
}

impl TimReq {
    /// Each request with its enable bit in TIMx_DIER.
    pub const ALL: [(u32, TimReq); 7] = [
        (8, TimReq::Up),
        (9, TimReq::Cc1),
        (10, TimReq::Cc2),
        (11, TimReq::Cc3),
        (12, TimReq::Cc4),
        (13, TimReq::Com),
        (14, TimReq::Trig),
    ];
    pub fn cc(channel: u32) -> TimReq {
        [TimReq::Cc1, TimReq::Cc2, TimReq::Cc3, TimReq::Cc4][channel as usize & 3]
    }
    /// Bit in `Signals::tim_dma` for timer `timer`.
    pub const fn bit(self, timer: u8) -> Option<u32> {
        let slot = match timer {
            1..=5 => timer as u32 - 1,
            8 => 5,
            6 if self as u8 == 0 => return Some(42),
            7 if self as u8 == 0 => return Some(43),
            _ => return None,
        };
        Some(slot * 7 + self as u32)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Line {
    P(Request),
    T(u8, TimReq),
}

/// F412 request mapping (RM0402 §9.3.3, the DMA1 and DMA2 request mapping
/// tables): (controller, stream, channel, request). SDIO, QUADSPI, DFSDM,
/// I2S-extension and FMPI2C1 rows are left out with their peripherals.
const MAP: &[(u8, u8, u8, Line)] = {
    use Line::{P, T};
    use Request::*;
    use TimReq::*;
    &[
        (1, 0, 0, P(Spi3Rx)), (1, 1, 0, P(I2c1Tx)), (1, 2, 0, P(Spi3Rx)), (1, 3, 0, P(Spi2Rx)),
        (1, 4, 0, P(Spi2Tx)), (1, 5, 0, P(Spi3Tx)), (1, 7, 0, P(Spi3Tx)),
        (1, 0, 1, P(I2c1Rx)), (1, 1, 1, P(I2c3Rx)), (1, 2, 1, T(7, Up)), (1, 4, 1, T(7, Up)),
        (1, 5, 1, P(I2c1Rx)), (1, 6, 1, P(I2c1Tx)), (1, 7, 1, P(I2c1Tx)),
        (1, 0, 2, T(4, Cc1)), (1, 3, 2, T(4, Cc2)), (1, 6, 2, T(4, Up)), (1, 7, 2, T(4, Cc3)),
        (1, 1, 3, T(2, Up)), (1, 1, 3, T(2, Cc3)), (1, 2, 3, P(I2c3Rx)), (1, 4, 3, P(I2c3Tx)),
        (1, 5, 3, T(2, Cc1)), (1, 6, 3, T(2, Cc2)), (1, 6, 3, T(2, Cc4)), (1, 7, 3, T(2, Up)), (1, 7, 3, T(2, Cc4)),
        (1, 1, 4, P(Usart3Rx)), (1, 3, 4, P(Usart3Tx)), (1, 5, 4, P(Usart2Rx)), (1, 6, 4, P(Usart2Tx)),
        (1, 2, 5, T(3, Cc4)), (1, 2, 5, T(3, Up)), (1, 4, 5, T(3, Cc1)), (1, 4, 5, T(3, Trig)),
        (1, 5, 5, T(3, Cc2)), (1, 7, 5, T(3, Cc3)),
        (1, 0, 6, T(5, Cc3)), (1, 0, 6, T(5, Up)), (1, 1, 6, T(5, Cc4)), (1, 1, 6, T(5, Trig)),
        (1, 2, 6, T(5, Cc1)), (1, 3, 6, T(5, Cc4)), (1, 3, 6, T(5, Trig)), (1, 4, 6, T(5, Cc2)),
        (1, 5, 6, P(I2c3Tx)), (1, 6, 6, T(5, Up)), (1, 7, 6, P(Usart2Rx)),
        (1, 1, 7, T(6, Up)), (1, 2, 7, P(I2c2Rx)), (1, 3, 7, P(I2c2Rx)), (1, 4, 7, P(Usart3Tx)), (1, 7, 7, P(I2c2Tx)),
        (2, 0, 0, P(Adc1)), (2, 2, 0, T(8, Cc1)), (2, 2, 0, T(8, Cc2)), (2, 2, 0, T(8, Cc3)), (2, 4, 0, P(Adc1)),
        (2, 6, 0, T(1, Cc1)), (2, 6, 0, T(1, Cc2)), (2, 6, 0, T(1, Cc3)),
        (2, 2, 2, P(Spi1Tx)), (2, 3, 2, P(Spi5Rx)), (2, 4, 2, P(Spi5Tx)),
        (2, 0, 3, P(Spi1Rx)), (2, 2, 3, P(Spi1Rx)), (2, 3, 3, P(Spi1Tx)), (2, 5, 3, P(Spi1Tx)),
        (2, 0, 4, P(Spi4Rx)), (2, 1, 4, P(Spi4Tx)), (2, 2, 4, P(Usart1Rx)), (2, 4, 4, P(Spi4Rx)),
        (2, 5, 4, P(Usart1Rx)), (2, 7, 4, P(Usart1Tx)),
        (2, 1, 5, P(Usart6Rx)), (2, 2, 5, P(Usart6Rx)), (2, 3, 5, P(Spi4Rx)), (2, 4, 5, P(Spi4Tx)),
        (2, 5, 5, P(Spi5Tx)), (2, 6, 5, P(Usart6Tx)), (2, 7, 5, P(Usart6Tx)),
        (2, 0, 6, T(1, Trig)), (2, 1, 6, T(1, Cc1)), (2, 2, 6, T(1, Cc2)), (2, 3, 6, T(1, Cc1)),
        (2, 4, 6, T(1, Cc4)), (2, 4, 6, T(1, Trig)), (2, 4, 6, T(1, Com)), (2, 5, 6, T(1, Up)), (2, 6, 6, T(1, Cc3)),
        (2, 1, 7, T(8, Up)), (2, 2, 7, T(8, Cc1)), (2, 3, 7, T(8, Cc2)), (2, 4, 7, T(8, Cc3)),
        (2, 5, 7, P(Spi5Rx)), (2, 6, 7, P(Spi5Tx)), (2, 7, 7, T(8, Cc4)), (2, 7, 7, T(8, Trig)), (2, 7, 7, T(8, Com)),
    ]
};

impl F4Hub {
    /// A peripheral's request line goes to `level`.
    pub fn dma_request(&self, sys: &System, r: Request, level: bool) {
        let bit = 1u32 << r as u8;
        let v = self.dma_requests.get();
        let n = if level { v | bit } else { v & !bit };
        if n != v {
            self.dma_requests.set(n);
            if level {
                sys.request_resched();
            }
        }
    }
    /// Any request or DMA work outstanding.
    pub fn dma_busy(&self) -> bool {
        self.dma_requests.get() != 0 || self.sig.tim_dma.get() != 0 || self.sig.dma_work.get() != 0
    }
}

const CR_EN: u32 = 1;
const CR_DMEIE: u32 = 1 << 1;
const CR_TEIE: u32 = 1 << 2;
const CR_HTIE: u32 = 1 << 3;
const CR_TCIE: u32 = 1 << 4;
const CR_PFCTRL: u32 = 1 << 5;
const CR_CIRC: u32 = 1 << 8;
const CR_PINC: u32 = 1 << 9;
const CR_MINC: u32 = 1 << 10;
const CR_PINCOS: u32 = 1 << 15;
const CR_DBM: u32 = 1 << 18;
const CR_CT: u32 = 1 << 19;
/// CR bits software may change while the stream is enabled: the register
/// description protects every other field.
const CR_LIVE: u32 = CR_DMEIE | CR_TEIE | CR_HTIE | CR_TCIE | CR_CIRC;

const FCR_DMDIS: u32 = 1 << 2;

const F_FE: u32 = 1;
const F_DME: u32 = 1 << 2;
const F_TE: u32 = 1 << 3;
const F_HT: u32 = 1 << 4;
const F_TC: u32 = 1 << 5;

#[derive(Clone, Copy, Default)]
struct Stream {
    cr: u32,
    ndtr: u32,
    par: u32,
    m0ar: u32,
    m1ar: u32,
    fcr: u32,
    /// NDTR as software wrote it: reloaded in circular mode and when a
    /// finished stream is enabled again.
    programmed: u32,
    /// NDTR when this buffer started.
    total: u32,
    /// Items moved on the peripheral side since then.
    done: u32,
    flags: u32,
    fifo: [u8; 16],
    level: u32,
    /// Bytes moved on the memory side of this buffer.
    mem_done: u32,
    /// Emptying to (or filling from) memory until done.
    pumping: bool,
    /// Items left of the burst the current request started.
    burst: u32,
}

impl Stream {
    fn new() -> Self {
        Stream { fcr: 0x21, ..Default::default() }
    }
    fn psize(&self) -> u32 {
        1 << ((self.cr >> 11) & 3).min(2)
    }
    fn msize(&self) -> u32 {
        1 << ((self.cr >> 13) & 3).min(2)
    }
    fn dir(&self) -> u32 {
        (self.cr >> 6) & 3
    }
    fn chsel(&self) -> u8 {
        ((self.cr >> 25) & 7) as u8
    }
    fn enabled(&self) -> bool {
        self.cr & CR_EN != 0
    }
    /// The FIFO is in use (memory-to-memory always goes through it).
    fn fifo_mode(&self) -> bool {
        self.fcr & FCR_DMDIS != 0 || self.dir() == 2
    }
    fn threshold(&self) -> u32 {
        4 * ((self.fcr & 3) + 1)
    }
    fn paddr(&self) -> u32 {
        let step = if self.cr & CR_PINC == 0 { 0 } else if self.cr & CR_PINCOS != 0 { 4 } else { self.psize() };
        self.par.wrapping_add(step * self.done)
    }
    /// Memory address of the current target after `bytes`.
    fn maddr(&self, bytes: u32) -> u32 {
        let base = if self.cr & CR_CT != 0 { self.m1ar } else { self.m0ar };
        base.wrapping_add(if self.cr & CR_MINC != 0 { bytes } else { 0 })
    }
    /// FIFO status field.
    fn fs(&self) -> u32 {
        if !self.fifo_mode() {
            return 4;
        }
        match self.level {
            0 => 4,
            16 => 5,
            l => l / 4,
        }
    }
    /// Is the FIFO threshold allowed with the memory burst (RM0402 §9.3.13,
    /// FIFO threshold configurations)?
    fn threshold_ok(&self) -> bool {
        let beats = [1, 4, 8, 16][((self.cr >> 23) & 3) as usize];
        beats == 1 || {
            let bytes = beats * self.msize();
            bytes <= 16 && self.threshold() % bytes == 0
        }
    }
}

/// One item to move: read `size` bytes at `src` (`src_periph`: through the
/// bus) and write them at `dst` (`dst_periph`: through the bus).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Beat {
    pub stream: u8,
    pub src: u32,
    pub dst: u32,
    pub src_size: u32,
    pub dst_size: u32,
    pub src_periph: bool,
    pub dst_periph: bool,
}

/// One bus access between a stream's FIFO and memory or a peripheral.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FifoOp {
    pub stream: u8,
    pub addr: u32,
    pub size: u32,
    /// Peripheral port (else memory port).
    pub periph: bool,
    /// Data for a write; None: a read into the FIFO.
    pub write: Option<u32>,
}

/// What a controller does next.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Step {
    Beat(Beat),
    Fifo(FifoOp),
}

pub struct Dma {
    pub index: u8,
    base: u32,
    irqs: [u16; 8],
    s: [Stream; 8],
}

fn flag_shift(stream: usize) -> u32 {
    [0, 6, 16, 22][stream % 4]
}

impl Dma {
    pub fn new(index: u8, base: u32, irqs: &[u16]) -> Self {
        let mut i = [0xFFFFu16; 8];
        for (k, v) in irqs.iter().take(8).enumerate() {
            i[k] = *v;
        }
        Dma { index, base, irqs: i, s: [Stream::new(); 8] }
    }

    fn update_irq(&self, sys: &System, n: usize) {
        let s = &self.s[n];
        let level = (s.flags & F_TC != 0 && s.cr & CR_TCIE != 0)
            || (s.flags & F_HT != 0 && s.cr & CR_HTIE != 0)
            || (s.flags & F_TE != 0 && s.cr & CR_TEIE != 0)
            || (s.flags & F_DME != 0 && s.cr & CR_DMEIE != 0)
            || (s.flags & F_FE != 0 && s.fcr & (1 << 7) != 0);
        if self.irqs[n] != 0xFFFF {
            sys.p.f4.irq_level(sys, self.irqs[n], self.base + 0x10 + n as u32, level);
        }
    }

    /// The asserted request stream `n` is connected to, if any.
    fn request_of(&self, n: usize, level: u32, pulses: u64) -> Option<Line> {
        let ch = self.s[n].chsel();
        MAP.iter()
            .filter(|m| m.0 == self.index && m.1 as usize == n && m.2 == ch)
            .map(|m| m.3)
            .find(|l| match *l {
                Line::P(r) => level & (1 << r as u8) != 0,
                Line::T(t, r) => r.bit(t).is_some_and(|b| pulses & (1 << b) != 0),
            })
    }

    /// What stream `n` can do without a request.
    fn has_work(&self, n: usize) -> bool {
        let s = &self.s[n];
        if !s.enabled() {
            return false;
        }
        s.pumping || (s.ndtr != 0 && (s.dir() == 2 || s.burst > 0))
    }

    /// Stream `n`'s next access: a direct item, or a FIFO access. `granted`:
    /// a request is asserted.
    fn plan(&self, n: usize, granted: bool) -> Option<Step> {
        let s = &self.s[n];
        if !s.enabled() {
            return None;
        }
        let stream = n as u8;
        if !s.fifo_mode() {
            if !granted || s.ndtr == 0 {
                return None;
            }
            // Direct mode: both sides use PSIZE (RM0402 §9.5.5, MSIZE).
            let size = s.psize();
            let (p, m) = (s.paddr(), s.maddr(size * s.done));
            let to_mem = s.dir() == 0;
            return Some(Step::Beat(Beat {
                stream,
                src: if to_mem { p } else { m },
                dst: if to_mem { m } else { p },
                src_size: size,
                dst_size: size,
                src_periph: to_mem,
                dst_periph: !to_mem,
            }));
        }
        let take = |bytes: u32| (0..bytes).fold(0u32, |v, i| v | (s.fifo[i as usize] as u32) << (8 * i));
        let granted = granted || s.dir() == 2 || s.burst > 0;
        if s.dir() == 1 {
            let left = s.total * s.psize() - s.mem_done;
            if s.pumping {
                // At least a partial item at the end of an odd buffer.
                let size = s.msize().min(1 << (31 - left.max(1).leading_zeros()));
                return Some(Step::Fifo(FifoOp { stream, addr: s.maddr(s.mem_done), size, periph: false, write: None }));
            }
            if !granted || s.ndtr == 0 || s.level < s.psize() {
                return None;
            }
            let size = s.psize();
            Some(Step::Fifo(FifoOp { stream, addr: s.paddr(), size, periph: true, write: Some(take(size)) }))
        } else {
            if s.pumping {
                let size = s.msize().min(1 << (31 - s.level.max(1).leading_zeros()));
                return Some(Step::Fifo(FifoOp { stream, addr: s.maddr(s.mem_done), size, periph: false, write: Some(take(size)) }));
            }
            if !granted || s.ndtr == 0 {
                return None;
            }
            Some(Step::Fifo(FifoOp { stream, addr: s.paddr(), size: s.psize(), periph: s.dir() == 0, write: None }))
        }
    }

    /// The next access among all streams: priority level first, then the
    /// lower stream number (RM0402 §9.3.4).
    fn arbitrate(&self, level: u32, pulses: u64) -> Option<(Step, Option<Line>)> {
        let mut best: Option<(u32, Step, Option<Line>)> = None;
        for n in 0..8 {
            if !self.s[n].enabled() {
                continue;
            }
            let work = self.has_work(n);
            let line = if work { None } else { self.request_of(n, level, pulses) };
            if !work && line.is_none() {
                continue;
            }
            let pl = (self.s[n].cr >> 16) & 3;
            if best.as_ref().is_some_and(|b| b.0 >= pl) {
                continue;
            }
            if let Some(p) = self.plan(n, line.is_some()) {
                best = Some((pl, p, line));
            }
        }
        best.map(|b| (b.1, b.2))
    }

    /// Tell the requesting peripheral whether the next item is the last.
    fn note_ending(&self, sys: &System, n: usize) {
        if let Some(Line::P(r)) = self.request_of(n, !0, 0) {
            let s = &self.s[n];
            let e = &sys.p.f4.sig.dma_ending;
            let bit = 1 << r as u8;
            e.set(if s.enabled() && s.ndtr == 1 { e.get() | bit } else { e.get() & !bit });
        }
    }

    /// Tell the driver whether a stream has something to do by itself.
    fn update_work(&self, sys: &System) {
        let w = &sys.p.f4.sig.dma_work;
        let bit = self.index;
        let any = (0..8).any(|n| self.has_work(n));
        w.set(if any { w.get() | bit } else { w.get() & !bit });
    }

    /// The buffer of stream `n` is finished on both sides.
    fn buffer_end(&mut self, sys: &System, n: usize) {
        if let Some(Line::P(r)) = self.request_of(n, !0, 0) {
            let l = &sys.p.f4.sig.dma_last;
            l.set(l.get() | 1 << r as u8);
        }
        let s = &mut self.s[n];
        s.flags |= F_TC;
        if s.cr & CR_DBM != 0 {
            s.cr ^= CR_CT;
        }
        if s.cr & (CR_CIRC | CR_DBM) != 0 {
            s.start_buffer(s.programmed);
        } else {
            s.cr &= !CR_EN;
            s.pumping = false;
            s.burst = 0;
        }
    }

    /// An item of stream `n` moved in direct mode.
    fn beat_done(&mut self, sys: &System, n: usize) {
        let s = &mut self.s[n];
        if s.ndtr == 0 {
            return;
        }
        s.ndtr -= 1;
        s.done += 1;
        if s.total >= 2 && s.done == s.total / 2 {
            s.flags |= F_HT;
        }
        if s.ndtr == 0 {
            self.buffer_end(sys, n);
        }
        self.update_irq(sys, n);
        self.update_work(sys);
        self.note_ending(sys, n);
    }

    fn fifo_done(&mut self, sys: &System, op: FifoOp, value: u32) {
        let n = op.stream as usize;
        let s = &mut self.s[n];
        if !s.enabled() {
            return;
        }
        match op.write {
            Some(_) => {
                s.fifo.copy_within(op.size as usize.., 0);
                s.level -= op.size;
            }
            None => {
                for i in 0..op.size {
                    s.fifo[(s.level + i) as usize] = (value >> (8 * i)) as u8;
                }
                s.level += op.size;
            }
        }
        let bytes = s.total * s.psize();
        let to_periph = s.dir() == 1;
        let periph_side = op.write.is_some() == to_periph;
        if periph_side {
            s.ndtr -= 1;
            s.done += 1;
            if s.burst == 0 {
                s.burst = [1, 4, 8, 16][((s.cr >> 21) & 3) as usize];
            }
            s.burst -= 1;
        } else {
            s.mem_done += op.size;
        }
        // The half-transfer flag follows the destination side.
        let (before, after) = if to_periph {
            ((s.done - u32::from(periph_side)) * s.psize(), s.done * s.psize())
        } else {
            (s.mem_done - if periph_side { 0 } else { op.size }, s.mem_done)
        };
        if s.total >= 2 && before < bytes / 2 && after >= bytes / 2 {
            s.flags |= F_HT;
        }
        let mut end = false;
        if to_periph {
            let more = s.mem_done < bytes;
            if s.pumping {
                s.pumping = more && s.level + s.msize() <= 16;
            } else {
                s.pumping = more && s.level <= s.threshold() && s.level + s.msize() <= 16;
            }
            end = s.ndtr == 0;
        } else {
            let last = s.ndtr == 0;
            if s.pumping {
                s.pumping = s.level > 0 && (last || s.level >= s.msize());
            } else {
                s.pumping = s.level > 0 && (last || s.level >= s.threshold() || s.level + s.psize() > 16);
            }
            end |= last && s.level == 0;
        }
        if end {
            self.buffer_end(sys, n);
        }
        self.update_irq(sys, n);
        self.update_work(sys);
        self.note_ending(sys, n);
    }

    fn read_isr(&self, high: bool) -> u32 {
        let mut v = 0;
        for k in 0..4 {
            let n = if high { k + 4 } else { k };
            v |= self.s[n].flags << flag_shift(n);
        }
        v
    }

    fn clear_flags(&mut self, sys: &System, high: bool, v: u32) {
        for k in 0..4 {
            let n = if high { k + 4 } else { k };
            let c = (v >> flag_shift(n)) & 0x3D;
            if c != 0 {
                self.s[n].flags &= !c;
                self.update_irq(sys, n);
            }
        }
    }

    fn write_cr(&mut self, sys: &System, n: usize, v: u32) {
        let at = self.base + 0x10 + 0x18 * n as u32;
        let dma1 = self.index == 1;
        let s = &mut self.s[n];
        if s.enabled() {
            // While enabled only EN, CIRC and the interrupt enables change.
            s.cr = (s.cr & !CR_LIVE) | (v & CR_LIVE);
            if v & CR_EN == 0 {
                if s.fifo_mode() && s.dir() != 1 && s.level > 0 {
                    // The FIFO is flushed to memory first; EN reads 1
                    // until then.
                    s.total = s.done;
                    s.ndtr = 0;
                    s.pumping = true;
                    s.cr &= !(CR_CIRC | CR_DBM);
                    sys.request_resched();
                } else {
                    s.cr &= !CR_EN;
                    s.pumping = false;
                    s.burst = 0;
                    s.level = 0;
                    // Stopped before its end: the transfer is complete.
                    s.flags |= F_TC;
                }
            }
            return;
        }
        s.cr = v & 0x0FEF_FFFF;
        if v & CR_EN == 0 {
            return;
        }
        if s.dir() == 2 {
            // Memory to memory: always through the FIFO.
            s.fcr |= FCR_DMDIS;
        }
        if v & CR_PFCTRL != 0 || (s.dir() == 2 && dma1) || s.dir() == 3 || v & (3 << 11) == 3 << 11 {
            sys.strict_unmodelled(at, true);
            s.cr &= !CR_EN;
            return;
        }
        if s.cr & CR_DBM != 0 {
            s.cr |= CR_CIRC;
        }
        if s.fifo_mode() {
            if !s.threshold_ok() {
                s.flags |= F_FE;
                s.cr &= !CR_EN;
                return;
            }
        } else {
            // Direct mode: MSIZE follows PSIZE and bursts are single.
            s.cr = (s.cr & !(3 << 13 | 0xF << 21)) | ((s.cr >> 11) & 3) << 13;
        }
        let items = if s.ndtr == 0 { s.programmed } else { s.ndtr };
        s.burst = 0;
        s.start_buffer(items);
        sys.request_resched();
    }

    fn write_stream(&mut self, sys: &System, n: usize, reg: u32, v: u32) {
        let base = self.base;
        let s = &mut self.s[n];
        let enabled = s.enabled();
        match reg {
            0x00 => self.write_cr(sys, n, v),
            0x04 if !enabled => {
                s.ndtr = v & 0xFFFF;
                s.programmed = s.ndtr;
            }
            0x08 if !enabled => s.par = v,
            0x0C | 0x10 => {
                let second = reg == 0x10;
                let in_use = (s.cr & CR_CT != 0) == second;
                if !enabled || (s.cr & CR_DBM != 0 && !in_use) {
                    if second { s.m1ar = v } else { s.m0ar = v }
                } else if s.cr & CR_DBM != 0 {
                    // The address in use: transfer error, stream off.
                    s.flags |= F_TE;
                    s.cr &= !CR_EN;
                }
            }
            0x14 => {
                // FEIE stays writable; mode and threshold are protected.
                let m = if enabled { 0x80 } else { 0x87 };
                s.fcr = (s.fcr & !m) | (v & m);
            }
            0x04 | 0x08 => {}
            _ => sys.strict_unmodelled(base + 0x10 + 0x18 * n as u32 + reg, true),
        }
        self.update_irq(sys, n);
        self.update_work(sys);
        self.note_ending(sys, n);
    }

    fn read_stream(&self, n: usize, reg: u32) -> u32 {
        let s = &self.s[n];
        match reg {
            0x00 => s.cr,
            0x04 => s.ndtr,
            0x08 => s.par,
            0x0C => s.m0ar,
            0x10 => s.m1ar,
            _ => (s.fcr & 0x87) | s.fs() << 3,
        }
    }
}

impl Stream {
    fn start_buffer(&mut self, items: u32) {
        self.ndtr = items;
        self.total = items;
        self.done = 0;
        self.mem_done = 0;
        self.level = 0;
        // Memory to peripheral: the FIFO fills before the first request.
        self.pumping = self.dir() == 1 && self.fifo_mode() && items != 0;
    }
}

impl Peripheral for Dma {
    fn schedules(&self) -> bool {
        false
    }
    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        match offset {
            0x00 => self.read_isr(false),
            0x04 => self.read_isr(true),
            0x08 | 0x0C => 0,
            0x10..=0xCF => {
                let n = ((offset - 0x10) / 0x18) as usize;
                self.read_stream(n, (offset - 0x10) % 0x18)
            }
            _ => {
                sys.strict_unmodelled(self.base + offset, false);
                0
            }
        }
    }

    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        match offset {
            0x00 | 0x04 => {}
            0x08 => self.clear_flags(sys, false, v),
            0x0C => self.clear_flags(sys, true, v),
            0x10..=0xCF => {
                let n = ((offset - 0x10) / 0x18) as usize;
                self.write_stream(sys, n, (offset - 0x10) % 0x18, v);
            }
            _ => sys.strict_unmodelled(self.base + offset, true),
        }
    }

    fn reset_model(&mut self, sys: &System) {
        for n in 0..8 {
            self.s[n] = Stream::new();
            self.update_irq(sys, n);
        }
        self.update_work(sys);
    }

    fn dma_step(&mut self, sys: &System, requests: u32) -> Option<Step> {
        let sig = &sys.p.f4.sig;
        let (step, line) = self.arbitrate(requests, sig.tim_dma.get())?;
        // A timer request is a pulse: taking it clears it.
        if let Some(Line::T(t, r)) = line {
            if let Some(b) = r.bit(t) {
                sig.tim_dma.set(sig.tim_dma.get() & !(1 << b));
            }
        }
        Some(step)
    }

    fn dma_done(&mut self, sys: &System, stream: usize) {
        self.beat_done(sys, stream);
    }

    fn dma_fifo_done(&mut self, sys: &System, op: FifoOp, value: u32) {
        self.fifo_done(sys, op, value);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn flags_sit_at_the_documented_offsets() {
        assert_eq!([0, 1, 2, 3].map(flag_shift), [0, 6, 16, 22]);
        assert_eq!([4, 5, 6, 7].map(flag_shift), [0, 6, 16, 22]);
    }
}
