//! STM32F4 DMA controller (RM0402 §9): eight streams per controller, each
//! with CR/NDTR/PAR/M0AR/M1AR/FCR, and the LISR/HISR flags with their
//! clear registers.
//!
//! Modelled: peripheral-to-memory and memory-to-peripheral transfers paced
//! by the peripheral's request line (one item per request, as in direct
//! mode), memory-to-memory transfers (DMA2) run at once, pointer
//! increments, circular mode, half and full transfer flags and interrupts,
//! disabling a stream mid-transfer (TCIF set), and the request mapping of
//! the F412 for the lines the models raise ([`Request`]). The data moves
//! between bus slices in `Mcu`, which owns memory: a request raised during
//! a slice is served at its end.
//!
//! Not modelled (reported as unmodelled when enabled): double-buffer mode,
//! the peripheral as flow controller, FIFO packing between different
//! peripheral and memory sizes, bursts, priorities between simultaneous
//! requests (lower stream first here), and bus errors (TEIF).

use super::F4Hub;
use crate::peripherals::Peripheral;
use crate::system::System;

/// Request lines of the peripherals that raise them, a bit each in
/// `F4Hub::dma_requests`. Bit 31 stands for "a memory-to-memory stream is
/// running" (no request line; it moves until done).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Request {
    Usart1Rx = 0,
    Usart1Tx,
    Usart2Rx,
    Usart2Tx,
    Usart6Rx,
    Usart6Tx,
    // Lines of other families that reuse the USART model (no F4 stream
    // serves them here).
    Usart3Rx,
    Usart3Tx,
    Uart4Rx,
    Uart4Tx,
}

impl Request {
    pub fn usart(index: u8, tx: bool) -> Option<Request> {
        Some(match (index, tx) {
            (1, false) => Request::Usart1Rx,
            (1, true) => Request::Usart1Tx,
            (2, false) => Request::Usart2Rx,
            (2, true) => Request::Usart2Tx,
            (6, false) => Request::Usart6Rx,
            (6, true) => Request::Usart6Tx,
            (3, false) => Request::Usart3Rx,
            (3, true) => Request::Usart3Tx,
            (4, false) => Request::Uart4Rx,
            (4, true) => Request::Uart4Tx,
            _ => return None,
        })
    }
}

/// F412 request mapping (RM0402 Tables 27 and 28): (controller, stream,
/// channel, request).
const MAP: &[(u8, u8, u8, Request)] = &[
    (1, 5, 4, Request::Usart2Rx),
    (1, 6, 4, Request::Usart2Tx),
    (2, 2, 4, Request::Usart1Rx),
    (2, 5, 4, Request::Usart1Rx),
    (2, 7, 4, Request::Usart1Tx),
    (2, 1, 5, Request::Usart6Rx),
    (2, 2, 5, Request::Usart6Rx),
    (2, 6, 5, Request::Usart6Tx),
    (2, 7, 5, Request::Usart6Tx),
];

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

const M2M_BIT: u32 = 1 << 31;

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
    /// NDTR when enabled (reload value in circular mode).
    total: u32,
    /// Items done since the last (re)load.
    done: u32,
    flags: u32,
}

impl Stream {
    fn new() -> Self {
        Stream { fcr: 0x21, ..Default::default() }
    }
    fn psize(&self) -> u32 {
        1 << ((self.cr >> 11) & 3)
    }
    fn msize(&self) -> u32 {
        1 << ((self.cr >> 13) & 3)
    }
    fn dir(&self) -> u32 {
        (self.cr >> 6) & 3
    }
    fn chsel(&self) -> u8 {
        ((self.cr >> 25) & 7) as u8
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

    fn request_of(&self, n: usize) -> Option<Request> {
        let ch = self.s[n].chsel();
        MAP.iter().find(|m| m.0 == self.index && m.1 as usize == n && m.2 == ch).map(|m| m.3)
    }

    /// The next item a stream can move now, given the asserted request
    /// lines. Memory-to-memory streams need no request.
    pub fn next_beat(&self, requests: u32) -> Option<Beat> {
        for (n, s) in self.s.iter().enumerate() {
            if s.cr & CR_EN == 0 || s.ndtr == 0 {
                continue;
            }
            let m2m = s.dir() == 2;
            if !m2m {
                match self.request_of(n) {
                    Some(r) if requests & (1 << r as u8) != 0 => {}
                    _ => continue,
                }
            }
            let (ps, ms) = (s.psize(), s.msize());
            let pstep = if s.cr & CR_PINC != 0 { if s.cr & CR_PINCOS != 0 { 4 } else { ps } } else { 0 };
            let mstep = if s.cr & CR_MINC != 0 { ms } else { 0 };
            let maddr = if s.cr & CR_CT != 0 { s.m1ar } else { s.m0ar };
            let p = s.par.wrapping_add(pstep * s.done);
            let m = maddr.wrapping_add(mstep * s.done);
            let beat = match s.dir() {
                0 => Beat { stream: n as u8, src: p, dst: m, src_size: ps, dst_size: ms, src_periph: true, dst_periph: false },
                1 => Beat { stream: n as u8, src: m, dst: p, src_size: ms, dst_size: ps, src_periph: false, dst_periph: true },
                // Memory to memory: PAR is the source.
                _ => Beat { stream: n as u8, src: p, dst: m, src_size: ps, dst_size: ms, src_periph: false, dst_periph: false },
            };
            return Some(beat);
        }
        None
    }

    fn update_m2m(&self, sys: &System) {
        if self.index != 2 {
            return; // memory to memory is DMA2's only
        }
        let any = self.s.iter().any(|s| s.cr & CR_EN != 0 && s.dir() == 2 && s.ndtr != 0);
        let v = sys.p.f4.dma_requests.get();
        sys.p.f4.dma_requests.set(if any { v | M2M_BIT } else { v & !M2M_BIT });
    }

    /// An item of `stream` moved.
    pub fn beat_done(&mut self, sys: &System, n: usize) {
        let s = &mut self.s[n];
        s.ndtr -= 1;
        s.done += 1;
        if s.total >= 2 && s.done == s.total / 2 {
            s.flags |= F_HT;
        }
        if s.ndtr == 0 {
            s.flags |= F_TC;
            if s.cr & CR_CIRC != 0 {
                s.ndtr = s.total;
                s.done = 0;
            } else {
                s.cr &= !CR_EN;
            }
        }
        self.update_irq(sys, n);
        self.update_m2m(sys);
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

    fn write_stream(&mut self, sys: &System, n: usize, reg: u32, v: u32) {
        let base = self.base;
        let s = &mut self.s[n];
        let enabled = s.cr & CR_EN != 0;
        match reg {
            0x00 => {
                if enabled {
                    // While enabled only EN can change (RM0402 §9.5.5).
                    if v & CR_EN == 0 {
                        s.cr &= !CR_EN;
                        // Stopped before its end: the transfer is complete.
                        s.flags |= F_TC;
                    }
                } else {
                    s.cr = v & 0x0FEF_FFFF;
                    if v & CR_EN != 0 {
                        if v & (CR_DBM | CR_PFCTRL) != 0 {
                            sys.strict_unmodelled(base + 0x10 + 0x18 * n as u32, true);
                        }
                        let fifo = s.fcr & (1 << 2) != 0;
                        if fifo && s.psize() != s.msize() && s.dir() != 2 {
                            // FIFO packing between different sizes.
                            sys.strict_unmodelled(base + 0x10 + 0x18 * n as u32, true);
                        }
                        s.total = s.ndtr;
                        s.done = 0;
                        if s.ndtr == 0 {
                            s.cr &= !CR_EN;
                        }
                        sys.request_resched();
                    }
                }
            }
            0x04 if !enabled => s.ndtr = v & 0xFFFF,
            0x08 if !enabled => s.par = v,
            0x0C if !enabled || s.cr & CR_DBM != 0 => s.m0ar = v,
            0x10 if !enabled || s.cr & CR_DBM != 0 => s.m1ar = v,
            0x14 if !enabled => s.fcr = (s.fcr & !0x87) | (v & 0x87),
            0x04..=0x14 => {}
            _ => sys.strict_unmodelled(base + 0x10 + 0x18 * n as u32 + reg, true),
        }
        self.update_irq(sys, n);
        self.update_m2m(sys);
    }

    fn read_stream(&self, n: usize, reg: u32) -> u32 {
        let s = &self.s[n];
        match reg {
            0x00 => s.cr,
            0x04 => s.ndtr,
            0x08 => s.par,
            0x0C => s.m0ar,
            0x10 => s.m1ar,
            // FS: FIFO empty (direct mode moves items at once).
            0x14 => (s.fcr & 0x87) | if s.fcr & 4 != 0 { 4 << 3 } else { 0x20 },
            _ => 0,
        }
    }
}

impl Peripheral for Dma {
    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        let _ = F4Hub::now(sys);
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
        self.update_m2m(sys);
    }

    fn dma_next(&mut self, requests: u32) -> Option<Beat> {
        self.next_beat(requests)
    }

    fn dma_done(&mut self, sys: &System, stream: usize) {
        self.beat_done(sys, stream);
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
