//! STM32F0 DMA controller, five channels (RM0360 §10): fixed request
//! mapping with the SYSCFG remap bits (table 26), circular mode, half and
//! full transfer flags, software priorities, unequal sizes, transfer
//! errors for addresses outside the memory map.
//!
//! The data moves between bus slices in `Mcu`: a request is served at the
//! end of the slice it rises in, without bus time, and a memory-to-memory
//! transfer completes at once.

use super::Req;
use crate::chip::ChipDesc;
use crate::soc::dma::Beat;
use crate::peripherals::Peripheral;
use crate::system::System;
use std::cell::Cell;
use std::rc::Rc;

const M2M: u32 = 1 << 31;

/// (channel from 0, request, remap bit of SYSCFG_CFGR1 and the value it
/// must have).
const MAP: &[(u8, Req, Option<(u8, bool)>)] = &[
    (0, Req::Adc, Some((8, false))),
    (0, Req::Tim17Ch1, Some((12, false))),
    (0, Req::Tim17Up, Some((12, false))),
    (1, Req::Adc, Some((8, true))),
    (1, Req::Spi1Rx, None),
    (1, Req::Usart1Tx, Some((9, false))),
    (1, Req::I2c1Tx, None),
    (1, Req::Tim1Ch1, None),
    (1, Req::Tim3Ch3, None),
    (1, Req::Tim17Ch1, Some((12, true))),
    (1, Req::Tim17Up, Some((12, true))),
    (2, Req::Spi1Tx, None),
    (2, Req::Usart1Rx, Some((10, false))),
    (2, Req::I2c1Rx, None),
    (2, Req::Tim1Ch2, None),
    (2, Req::Tim3Ch4, None),
    (2, Req::Tim3Up, None),
    (2, Req::Tim6Up, None),
    (2, Req::Tim16Ch1, Some((11, false))),
    (2, Req::Tim16Up, Some((11, false))),
    (3, Req::Spi2Rx, None),
    (3, Req::Usart1Tx, Some((9, true))),
    (3, Req::Usart2Tx, None),
    (3, Req::I2c2Tx, None),
    (3, Req::Tim1Ch4, None),
    (3, Req::Tim1Trig, None),
    (3, Req::Tim1Com, None),
    (3, Req::Tim3Ch1, None),
    (3, Req::Tim3Trig, None),
    (3, Req::Tim16Ch1, Some((11, true))),
    (3, Req::Tim16Up, Some((11, true))),
    (4, Req::Spi2Tx, None),
    (4, Req::Usart1Rx, Some((10, true))),
    (4, Req::Usart2Rx, None),
    (4, Req::I2c2Rx, None),
    (4, Req::Tim1Ch3, None),
    (4, Req::Tim1Up, None),
    (4, Req::Tim15Ch1, None),
    (4, Req::Tim15Up, None),
    (4, Req::Tim15Trig, None),
    (4, Req::Tim15Com, None),
];

#[derive(Clone, Copy, Default)]
struct Chan {
    ccr: u32,
    cndtr: u32,
    cpar: u32,
    cmar: u32,
    /// CNDTR when enabled.
    total: u32,
    done: u32,
    /// TCIF, HTIF, TEIF at their ISR positions 1-3.
    flags: u32,
}

impl Chan {
    fn enabled(&self) -> bool {
        self.ccr & 1 != 0
    }
}

pub struct Dma {
    base: u32,
    irqs: [u16; 5],
    ch: [Chan; 5],
    /// Shared with the hub: requests and SYSCFG_CFGR1.
    req: Option<(Rc<Cell<u64>>, Rc<Cell<u32>>)>,
    /// Request each channel is being served for.
    serving: [u8; 5],
    mem: [(u32, u32); 2],
}

impl Dma {
    pub fn new(base: u32, irqs: &[u16], chip: &ChipDesc) -> Self {
        let mut i = [0xFFFF; 5];
        for (a, b) in i.iter_mut().zip(irqs) {
            *a = *b;
        }
        Dma {
            base,
            irqs: i,
            ch: Default::default(),
            req: None,
            serving: [0; 5],
            mem: [(chip.flash_base, chip.flash_size), (chip.ram_base, chip.ram_size)],
        }
    }

    fn update(&mut self, sys: &System) {
        for (i, c) in self.ch.iter().enumerate() {
            sys.p.f4.irq_level(sys, self.irqs[i], self.base + 1 + i as u32, c.flags & c.ccr & 0xE != 0);
        }
        let any = self.ch.iter().any(|c| c.enabled() && c.ccr & 1 << 14 != 0 && c.cndtr != 0);
        let f = &sys.p.f4.dma_requests;
        f.set(if any { f.get() | M2M } else { f.get() & !M2M });
    }

    fn mapped(&self, a: u32) -> bool {
        (0x4000_0000..0x4800_1800).contains(&a) || self.mem.iter().any(|&(b, s)| a.wrapping_sub(b) < s)
    }
}

impl Peripheral for Dma {
    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        match offset {
            0x00 => self.ch.iter().enumerate().fold(0, |v, (i, c)| {
                v | (c.flags | u32::from(c.flags != 0)) << (4 * i)
            }),
            0x04 => 0,
            0x08..=0x68 => {
                let (i, reg) = ((offset as usize - 8) / 20, (offset - 8) % 20);
                let c = &self.ch[i];
                match reg {
                    0 => c.ccr,
                    4 => c.cndtr,
                    8 => c.cpar,
                    12 => c.cmar,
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
        if self.req.is_none() {
            self.req = Some((sys.p.f4.f0.req.clone(), sys.p.f4.f0.cfgr1.clone()));
        }
        match offset {
            0x04 => {
                for (i, c) in self.ch.iter_mut().enumerate() {
                    let f = v >> (4 * i) & 15;
                    c.flags &= !if f & 1 != 0 { 0xE } else { f };
                }
            }
            0x08..=0x68 if (offset - 8) % 20 < 16 => {
                let (i, reg) = ((offset as usize - 8) / 20, (offset - 8) % 20);
                let c = &mut self.ch[i];
                let en = c.enabled();
                match reg {
                    0 => {
                        let v = v & 0x7FFF;
                        if en && v & 1 != 0 {
                            // Only the interrupt enables may change (§10.6.3).
                            if (v ^ c.ccr) & !0xE != 0 {
                                sys.strict_unmodelled(self.base + offset, true);
                            }
                            c.ccr = c.ccr & !0xE | v & 0xE;
                        } else {
                            if v & 1 != 0 {
                                if v & 1 << 14 != 0 && v & 1 << 5 != 0 || v >> 8 & 3 == 3 || v >> 10 & 3 == 3 {
                                    // Circular memory to memory, reserved size.
                                    sys.strict_unmodelled(self.base + offset, true);
                                }
                                c.total = c.cndtr;
                                c.done = 0;
                                sys.request_resched();
                            }
                            c.ccr = v;
                        }
                    }
                    // Protected while the channel is enabled.
                    _ if en => sys.strict_unmodelled(self.base + offset, true),
                    4 => c.cndtr = v & 0xFFFF,
                    8 => c.cpar = v,
                    _ => c.cmar = v,
                }
            }
            _ => sys.strict_unmodelled(self.base + offset, true),
        }
        self.update(sys);
    }

    fn dma_next(&mut self, _requests: u32) -> Option<Beat> {
        let (req, cfgr1) = self.req.as_ref()?;
        let (req, cfgr1) = (req.get(), cfgr1.get());
        let mut order = [0usize, 1, 2, 3, 4];
        order.sort_by_key(|&i| 3 - (self.ch[i].ccr >> 12 & 3));
        for i in order {
            let c = self.ch[i];
            if !c.enabled() || c.cndtr == 0 {
                continue;
            }
            let m2m = c.ccr & 1 << 14 != 0;
            if !m2m {
                let hit = MAP.iter().find(|(ch, r, rmp)| {
                    *ch as usize == i
                        && req & 1 << *r as u8 != 0
                        && rmp.map_or(true, |(b, on)| (cfgr1 >> b & 1 != 0) == on)
                });
                let Some(h) = hit else { continue };
                self.serving[i] = h.1 as u8;
            }
            let (ps, ms) = (1 << (c.ccr >> 8 & 3), 1 << (c.ccr >> 10 & 3));
            let p = (c.cpar & !(ps - 1)).wrapping_add(if c.ccr & 1 << 6 != 0 { ps * c.done } else { 0 });
            let m = (c.cmar & !(ms - 1)).wrapping_add(if c.ccr & 1 << 7 != 0 { ms * c.done } else { 0 });
            // The flash takes no DMA writes.
            let dst = if c.ccr & 1 << 4 != 0 { p } else { m };
            if !self.mapped(p) || !self.mapped(m) || dst.wrapping_sub(self.mem[0].0) < self.mem[0].1 {
                // Bus error: TEIF, the channel stops (its interrupt follows
                // at the next service).
                self.ch[i].flags |= 1 << 3;
                self.ch[i].ccr &= !1;
                continue;
            }
            let periph = |a: u32| (0x4000_0000..0x6000_0000).contains(&a);
            let (src, src_size, dst, dst_size) = if c.ccr & 1 << 4 != 0 { (m, ms, p, ps) } else { (p, ps, m, ms) };
            return Some(Beat {
                stream: i as u8,
                src,
                dst,
                src_size,
                dst_size,
                src_periph: periph(src),
                dst_periph: periph(dst),
            });
        }
        None
    }

    fn dma_done(&mut self, sys: &System, i: usize) {
        let c = &mut self.ch[i];
        c.cndtr -= 1;
        c.done += 1;
        if c.total >= 2 && c.done == c.total / 2 {
            c.flags |= 1 << 2;
        }
        if c.cndtr == 0 {
            c.flags |= 1 << 1;
            if c.ccr & 1 << 5 != 0 {
                c.cndtr = c.total;
                c.done = 0;
            }
        }
        if c.ccr & 1 << 14 == 0 {
            sys.p.f4.f0.dma_served(sys, self.serving[i]);
        }
        self.update(sys);
    }

    /// Transfers left over from a bounded pass, and a transfer error's
    /// interrupt.
    fn next_event(&self, sys: &System) -> Option<u64> {
        let left = self.ch.iter().any(|c| c.enabled() && c.ccr & 1 << 14 != 0 && c.cndtr != 0);
        let err = (0..5).any(|i| {
            let s = (self.irqs[i], self.base + 1 + i as u32);
            self.ch[i].flags & self.ch[i].ccr & 8 != 0 && !sys.p.f4.irq_levels.borrow().contains(&s)
        });
        (left || err).then(|| crate::f4::F4Hub::now(sys))
    }
    fn service(&mut self, sys: &System, _now: u64) {
        self.update(sys);
    }

    fn reset_model(&mut self, sys: &System) {
        self.ch = Default::default();
        self.update(sys);
    }
}

#[cfg(test)]
mod tests {
    use crate::cpu::Memory;
    use crate::f0::testkit::*;

    const D: u32 = 0x4002_0000;

    #[test]
    fn memory_to_memory_converts_sizes_and_stops() {
        let mut m = clocked();
        for i in 0..4 {
            m.mem.write8(0x2000_0100 + i, 0x80 + i as u8);
        }
        // Channel 1: byte source (peripheral side), halfword destination.
        w(&m, D + 0xC, 4);
        w(&m, D + 0x10, 0x2000_0100);
        w(&m, D + 0x14, 0x2000_0200);
        w(&m, D + 8, 1 << 14 | 1 << 10 | 1 << 7 | 1 << 6 | 1 << 1 | 1);
        run(&mut m, 4);
        assert_eq!((m.mem.read32(0x2000_0200), m.mem.read32(0x2000_0204)), (0x0081_0080, 0x0083_0082));
        assert_eq!(r(&m, D), 0b0111, "GIF, TCIF, HTIF");
        assert_eq!(r(&m, D + 0xC), 0);
        assert!(pending(&m, 9));
        w(&m, D + 4, 1);
        assert_eq!(r(&m, D), 0);
        assert!(!pending(&m, 9));
        assert_clean(&m);
    }

    #[test]
    fn a_bad_address_stops_the_channel() {
        let mut m = clocked();
        w(&m, D + 0xC + 20, 4);
        w(&m, D + 0x10 + 20, 0x3000_0000);
        w(&m, D + 0x14 + 20, 0x2000_0200);
        w(&m, D + 8 + 20, 1 << 14 | 1 << 3 | 1);
        run(&mut m, 10);
        assert_eq!(r(&m, D), 0b1001 << 4);
        assert_eq!(r(&m, D + 8 + 20) & 1, 0);
        assert!(pending(&m, 10));
        w(&m, D + 8 + 20, 1);
        w(&m, D + 0xC + 20, 1);
        assert_eq!(errors(&m), [D + 0xC + 20], "CNDTR is protected while enabled");
        // Into the flash.
        w(&m, D + 0x5C, 1);
        w(&m, D + 0x60, 0x2000_0000);
        w(&m, D + 0x64, 0x0800_8000);
        w(&m, D + 0x58, 1 << 14 | 1);
        run(&mut m, 10);
        assert_eq!(r(&m, D) >> 16, 0b1001);
        assert_eq!(m.mem.read8(0x0800_8000), 0xFF);
    }

    #[test]
    fn the_remap_bit_moves_the_usart_request() {
        for remap in [false, true] {
            let mut m = clocked();
            m.mem.write8(0x2000_0100, b'x');
            w(&m, 0x4001_0000, u32::from(remap) << 9);
            let ch = if remap { 3 } else { 1 } * 20;
            w(&m, D + 0xC + ch, 1);
            w(&m, D + 0x10 + ch, 0x4001_3828);
            w(&m, D + 0x14 + ch, 0x2000_0100);
            w(&m, D + 8 + ch, 1 << 4 | 1);
            w(&m, 0x4001_380C, 69);
            w(&m, 0x4001_3808, 1 << 7);
            w(&m, 0x4001_3800, 1 << 3 | 1);
            run(&mut m, 2000);
            assert_eq!(m.sys.p.f4.uart_tx.borrow()[1].len(), 1);
            assert_clean(&m);
        }
    }
}
