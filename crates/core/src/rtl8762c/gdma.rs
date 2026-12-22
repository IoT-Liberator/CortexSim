//! GDMA: a DesignWare AHB DMA controller (DW; SIBLING) with six channels
//! (VENDOR-PUBLIC: SDK User Guide v1.1, 7.2, one interrupt line each).
//!
//! Modelled: single blocks between memory and memory, memory and a
//! peripheral with hardware handshake, any mix of 8, 16 and 32-bit widths,
//! rising and fixed addresses (falling ones with equal widths), channel
//! priority, suspend, transfer and block interrupts.
//!
//! Memory to memory runs to its end without taking time, up to 1024 items
//! per slice. With a peripheral, one item moves per request; a burst is
//! served item by item while its request is up.
//!
//! The handshake number of each request is UNKNOWN (F7): transfers with a
//! peripheral need `Shared::handshakes` filled in.
//!
//! Reported: linked lists and automatic reload (which channels have them is
//! UNKNOWN), scatter and gather, software handshake, a second bus master,
//! peripheral flow control, blocks over 4095 items, per-transaction
//! interrupts, status write-back. Bus errors do not reach the error
//! interrupt: a bad address stops the run instead.
//!
//! New code of this repository.

use super::{narrow, Req};
use crate::f4::dma::Beat;
use crate::peripherals::Peripheral;
use crate::system::System;
use std::cell::{Cell, RefCell};
use std::rc::Rc;

pub const CHANNELS: usize = 6;
const STRIDE: u32 = 0x58;

const INT_EN: u32 = 1;
const DONE: u32 = 1 << 12;
const SUSPEND: u32 = 1 << 8;
/// Memory-to-memory work pending, in `F4Hub::dma_requests`.
const M2M_FLAG: u32 = 1 << 31;

// Interrupt kinds, in register order.
const TRANSFER: usize = 0;
const BLOCK: usize = 1;

#[derive(Clone, Copy, Default)]
struct Channel {
    src: u32,
    dst: u32,
    ctl: u32,
    /// Block size as programmed.
    block: u32,
    done: bool,
    cfg_lo: u32,
    cfg_hi: u32,
    on: bool,
    /// Bytes per item moved, bytes left, bytes of the block.
    unit: u32,
    left: u32,
    total: u32,
    src_req: Option<Req>,
    dst_req: Option<Req>,
}

impl Channel {
    fn src_width(&self) -> u32 {
        1 << (self.ctl >> 4 & 7)
    }
    fn dst_width(&self) -> u32 {
        1 << (self.ctl >> 1 & 7)
    }
    /// Items per burst of the source: 1, 4, 8, ... (INFERRED: the general
    /// encoding of the block; only the end of a transfer depends on it).
    fn src_burst(&self) -> u32 {
        match self.ctl >> 14 & 7 {
            0 => 1,
            n => 2 << n,
        }
    }
    fn mem_to_mem(&self) -> bool {
        self.ctl >> 20 & 7 == 0
    }
    /// Address step per item for an increment field.
    fn step(&self, field: u32) -> u32 {
        match field & 3 {
            0 => self.unit,
            1 => self.unit.wrapping_neg(),
            _ => 0,
        }
    }
    fn ready(&self, req: u32) -> bool {
        let src = self.src_req.is_none_or(|r| {
            // Fewer items left than a burst: single requests do.
            let last = self.left < self.src_burst() * self.src_width();
            req & (r.burst() | if last { r.single() } else { 0 }) != 0
        });
        self.on && self.cfg_lo & SUSPEND == 0 && src && self.dst_req.is_none_or(|r| req & r.burst() != 0)
    }
}

pub struct Gdma {
    base: u32,
    irqs: &'static [u16],
    handshakes: Rc<RefCell<Vec<(u8, Req)>>>,
    learn: Rc<Cell<bool>>,
    req: Rc<Cell<u32>>,
    on: bool,
    ch: [Channel; CHANNELS],
    /// Raw flags and masks: transfer, block, source and destination
    /// transaction, error; a bit per channel.
    raw: [u32; 5],
    mask: [u32; 5],
}

impl Gdma {
    pub fn new(base: u32, irqs: &'static [u16], handshakes: Rc<RefCell<Vec<(u8, Req)>>>, learn: Rc<Cell<bool>>, req: Rc<Cell<u32>>) -> Self {
        // Software handshake until configured (INFERRED), so a transfer with
        // a peripheral that never selected its handshake is refused.
        let c = Channel { cfg_lo: 0xC00, ..Channel::default() };
        Gdma { base, irqs, handshakes, learn, req, on: false, ch: [c; CHANNELS], raw: [0; 5], mask: [0; 5] }
    }

    fn update(&self, sys: &System) {
        for (n, c) in self.ch.iter().enumerate() {
            let up = c.ctl & INT_EN != 0 && (0..5).any(|k| self.raw[k] & self.mask[k] & 1 << n != 0);
            sys.p.f4.irq_level(sys, self.irqs[n], self.base + n as u32, up);
        }
        let f = &sys.p.f4.dma_requests;
        f.set(if self.copying() { f.get() | M2M_FLAG } else { f.get() & !M2M_FLAG });
    }

    /// A memory-to-memory channel can move on.
    fn copying(&self) -> bool {
        self.ch.iter().any(|c| c.on && c.mem_to_mem() && c.cfg_lo & SUSPEND == 0)
    }

    /// Check what the channel is set up to do. None: something in it is not
    /// modelled or not known.
    fn prepare(&self, n: usize) -> Option<Channel> {
        let mut c = self.ch[n];
        let (sw, dw) = (c.src_width(), c.dst_width());
        let (dinc, sinc) = (c.ctl >> 7 & 3, c.ctl >> 9 & 3);
        // Gather, scatter, second master, linked lists, reserved bits.
        if c.ctl & !0x0071_FFFF != 0 || sw > 4 || dw > 4 || dinc == 3 || sinc == 3 || c.block == 0 {
            return None;
        }
        // Priority, suspend and handshake select only; the latter counts
        // for peripherals.
        if c.cfg_lo & !0x0000_0FE7 != 0 || c.cfg_hi & !0x7F9F != 0 {
            return None;
        }
        let (from, to) = match c.ctl >> 20 & 7 {
            0 => (false, false),
            1 => (false, true),
            2 => (true, false),
            3 => (true, true),
            _ => return None, // the peripheral controls the flow
        };
        let find = |hw: bool, num: u32, addr: u32, reads: bool| {
            let mut t = self.handshakes.borrow_mut();
            let known = t.iter().find(|h| hw && u32::from(h.0) == num).map(|h| h.1);
            known.or_else(|| {
                let r = Req::of_register(addr, reads).filter(|_| hw && self.learn.get())?;
                t.push((num as u8, r));
                Some(r)
            })
        };
        c.src_req = None;
        c.dst_req = None;
        if from {
            c.src_req = Some(find(c.cfg_lo & 1 << 11 == 0, c.cfg_hi >> 7 & 15, c.src, true)?);
        }
        if to {
            c.dst_req = Some(find(c.cfg_lo & 1 << 10 == 0, c.cfg_hi >> 11 & 15, c.dst, false)?);
        }
        c.unit = match (from, to) {
            (true, true) if sw != dw => return None,
            (true, _) => sw,
            (_, true) => dw,
            _ => sw.min(dw),
        };
        // Splitting or joining items is right only along rising addresses
        // on the side whose width it is not.
        if sw != c.unit && sinc != 0 || dw != c.unit && dinc != 0 {
            return None;
        }
        c.total = c.block * sw;
        if c.total % dw != 0 || c.src % sw != 0 || c.dst % dw != 0 {
            return None;
        }
        c.left = c.total;
        c.done = false;
        c.on = true;
        Some(c)
    }

    fn write_channel(&mut self, sys: &System, n: usize, offset: u32, v: u32) {
        let bad = |c: bool| {
            if c {
                sys.strict_unmodelled(self.base + offset, true);
            }
        };
        let c = &mut self.ch[n];
        let reg = offset % STRIDE;
        if c.on && reg != 0x40 {
            return bad(true); // only suspending makes sense now
        }
        match reg {
            0x00 => c.src = v,
            0x08 => c.dst = v,
            0x10 => bad(v != 0), // linked list pointer
            0x18 => c.ctl = v,
            0x1C => {
                bad(v & !(0xFFF | DONE) != 0);
                c.block = v & 0xFFF;
                c.done = v & DONE != 0;
                c.total = 0;
            }
            0x40 => c.cfg_lo = v,
            0x44 => c.cfg_hi = v,
            _ => bad(true),
        }
    }

    fn read_channel(&self, n: usize, reg: u32) -> Option<u32> {
        let c = &self.ch[n];
        Some(match reg {
            0x00 => c.src,
            0x08 => c.dst,
            0x10 => 0,
            0x18 => c.ctl,
            // Once started the size field counts items read.
            0x1C => {
                let n = if c.total != 0 { (c.total - c.left) / c.src_width() } else { c.block };
                n | if c.done { DONE } else { 0 }
            }
            // Items are never held between source and destination (bit 9),
            // so a suspended or stopped channel is at rest at once. That
            // bits 0 to 2 say so is INFERRED: software polls them after
            // suspending, and they are reserved in the open drivers.
            0x40 => {
                let rest = !c.on || c.cfg_lo & SUSPEND != 0;
                c.cfg_lo & !7 | 1 << 9 | if rest { 7 } else { 0 }
            }
            0x44 => c.cfg_hi,
            _ => return None,
        })
    }
}

impl Peripheral for Gdma {
    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        let kind = |first: u32| ((offset - first) / 8) as usize;
        let v = match offset {
            0..0x2C0 => {
                let n = (offset / STRIDE) as usize;
                if n < CHANNELS { self.read_channel(n, offset % STRIDE) } else { None }
            }
            _ if offset & 7 != 0 => None,
            0x2C0..0x2E8 => Some(self.raw[kind(0x2C0)]),
            0x2E8..0x310 => Some(self.raw[kind(0x2E8)] & self.mask[kind(0x2E8)]),
            0x310..0x338 => Some(self.mask[kind(0x310)]),
            0x360 => Some((0..5).fold(0, |v, k| v | u32::from(self.raw[k] & self.mask[k] != 0) << k)),
            0x398 => Some(u32::from(self.on)),
            0x3A0 => Some(self.ch.iter().enumerate().fold(0, |v, (n, c)| v | u32::from(c.on) << n)),
            _ => None,
        };
        v.unwrap_or_else(|| {
            sys.strict_unmodelled(self.base + offset, false);
            0
        })
    }

    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        let bad = || sys.strict_unmodelled(self.base + offset, true);
        let all = (1u32 << CHANNELS) - 1;
        // Mask and enable registers: bit n counts where bit n + 8 is set.
        let we = v >> 8 & 0xFF;
        match offset {
            0..0x2C0 => {
                let n = (offset / STRIDE) as usize;
                if n >= CHANNELS {
                    return bad();
                }
                self.write_channel(sys, n, offset, v);
            }
            _ if offset & 7 != 0 => return bad(),
            0x310..0x338 => {
                let k = ((offset - 0x310) / 8) as usize;
                let on = v & we;
                // Per-transaction events are not raised.
                if (on | v >> 16) & !all != 0 || on != 0 && (k == 2 || k == 3) {
                    return bad();
                }
                self.mask[k] = self.mask[k] & !we | on;
            }
            0x338..0x360 => self.raw[((offset - 0x338) / 8) as usize] &= !v,
            0x398 if v < 2 => {
                self.on = v == 1;
                if !self.on {
                    self.ch.iter_mut().for_each(|c| c.on = false);
                }
            }
            0x3A0 => {
                if (v & we | v >> 16) & !all != 0 || v & we != 0 && !self.on {
                    return bad();
                }
                for n in (0..CHANNELS).filter(|n| we >> n & 1 != 0) {
                    if v >> n & 1 == 0 {
                        self.ch[n].on = false;
                    } else if !self.ch[n].on {
                        match self.prepare(n) {
                            Some(c) => self.ch[n] = c,
                            None => bad(),
                        }
                    }
                }
                sys.request_resched();
            }
            _ => return bad(),
        }
        self.update(sys);
    }

    fn write_sized(&mut self, sys: &System, offset: u32, size: u8, v: u32) {
        if !narrow(sys, self.base + offset, size, false) {
            self.write(sys, offset, v)
        }
    }

    fn dma_next(&mut self, _requests: u32) -> Option<Beat> {
        let req = self.req.get();
        let ready = self.ch.iter().enumerate().filter(|(_, c)| c.ready(req));
        // Highest priority first, then the lowest channel.
        let (n, c) = ready.min_by_key(|(n, c)| (7 - (c.cfg_lo >> 5 & 7), *n))?;
        Some(Beat {
            stream: n as u8,
            src: c.src,
            dst: c.dst,
            src_size: c.unit,
            dst_size: c.unit,
            src_periph: c.src_req.is_some(),
            dst_periph: c.dst_req.is_some(),
        })
    }

    fn dma_done(&mut self, sys: &System, n: usize) {
        let c = &mut self.ch[n];
        c.src = c.src.wrapping_add(c.step(c.ctl >> 9));
        c.dst = c.dst.wrapping_add(c.step(c.ctl >> 7));
        c.left -= c.unit;
        if c.left == 0 {
            c.on = false;
            c.done = true;
            self.raw[TRANSFER] |= 1 << n;
            self.raw[BLOCK] |= 1 << n;
            self.update(sys);
        }
    }

    /// A copy longer than one slice boundary moves goes on at the next.
    fn next_event(&self, sys: &System) -> Option<u64> {
        self.copying().then(|| sys.instruction_count() + 1)
    }
    fn is_enabled(&self) -> bool {
        self.ch.iter().any(|c| c.on)
    }
    fn reset_model(&mut self, sys: &System) {
        *self = Gdma::new(self.base, self.irqs, self.handshakes.clone(), self.learn.clone(), self.req.clone());
        self.update(sys);
    }
}
