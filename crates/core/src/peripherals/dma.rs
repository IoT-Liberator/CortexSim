use super::Peripheral;
use crate::system::{DmaDir, DmaTransfer, System};

const EN: u32 = 1;
const TC: u32 = 1 << 1;
const HT: u32 = 1 << 2;
const TE: u32 = 1 << 3;
const DIR: u32 = 1 << 4;
const CIRC: u32 = 1 << 5;
const PINC: u32 = 1 << 6;
const MINC: u32 = 1 << 7;
const MEM2MEM: u32 = 1 << 14;

/// RX and ADC snapshot their DR while they own its RefCell. The pump never
/// needs to re-enter that peripheral, or read a later conversion by mistake.
#[derive(Clone, Copy)]
pub enum Request {
    Trigger,
    Sample { dr: u32, value: u32 },
    TxReady { dr: u32 },
}

#[derive(Default)]
pub struct Dma {
    name: &'static str,
    isr: u32,
    channels: Vec<Channel>,
}

#[derive(Default, Clone)]
struct Channel {
    cr: u32,
    ndtr: u32,
    par: u32,
    mar: u32,
    initial: u32,
    /// Accepted requests awaiting a memory pump. They reserve addresses
    /// but do not change the guest-visible counter or raise an IRQ yet.
    queued: u32,
}

impl Dma {
    pub fn new(name: &str) -> Option<Box<dyn Peripheral>> {
        let (name, n) = match name {
            "DMA1" => ("DMA1", 7),
            "DMA2" => ("DMA2", 5),
            _ => return None,
        };
        Some(Box::new(Self {
            name,
            channels: vec![Channel::default(); n],
            ..Default::default()
        }))
    }

    fn stream(&self, index: usize) -> usize {
        if self.name == "DMA2" {
            7 + index
        } else {
            index
        }
    }

    fn irq(&self, index: usize) -> i32 {
        // High-density STM32F103 shares vector 59 between DMA2 CH4 and CH5.
        if self.name == "DMA2" {
            56 + index.min(3) as i32
        } else {
            11 + index as i32
        }
    }

    fn raise(&mut self, sys: &System, index: usize, flags: u32) {
        self.isr |= (flags | 1) << (4 * index);
        if self.channels[index].cr & flags != 0 {
            sys.p.nvic.borrow_mut().set_intr_pending(self.irq(index));
        }
    }

    fn enqueue(&mut self, sys: &System, index: usize, request: Request) -> bool {
        let stream_idx = self.stream(index);
        let Some(c) = self.channels.get_mut(index) else {
            return false;
        };
        if c.cr & EN == 0 || c.ndtr == 0 || (c.cr & CIRC == 0 && c.queued >= c.ndtr) {
            return false;
        }
        let write = c.cr & DIR != 0;
        let copy = c.cr & MEM2MEM != 0;
        let sample = match request {
            Request::Sample { dr, value } if !write && !copy && c.par == dr => Some(value),
            Request::TxReady { dr } if write && !copy && c.par == dr && c.queued == 0 => None,
            Request::Trigger => None,
            _ => return false,
        };
        let psize = 1u32 << ((c.cr >> 8) & 3).min(2);
        let msize = 1u32 << ((c.cr >> 10) & 3).min(2);
        let pos = (c.initial - c.ndtr + c.queued) % c.initial;
        let par = c
            .par
            .wrapping_add(if c.cr & PINC != 0 { pos * psize } else { 0 });
        let mar = c
            .mar
            .wrapping_add(if c.cr & MINC != 0 { pos * msize } else { 0 });
        let (src, dst) = if write { (mar, par) } else { (par, mar) };
        let direction = if copy {
            DmaDir::MemCopy
        } else if write {
            DmaDir::Write
        } else {
            DmaDir::Read
        };
        sys.queue_dma_transfer(DmaTransfer {
            direction,
            stream_idx,
            dma_name: self.name,
            src,
            dst,
            size: msize as usize,
            peri_addr: par,
            peripheral: !copy,
            peripheral_size: psize as usize,
            sample,
        });
        c.queued += 1;
        true
    }
}

impl Peripheral for Dma {
    fn tick(&mut self, sys: &System) {
        // SPI starts with TXE high. A DR write produces subsequent requests,
        // but the first one must also work if TXDMAEN is set after CCR.EN.
        if self.name != "DMA1" {
            return;
        }
        for (index, spi) in [(2, 0x4001_3000), (4, 0x4000_3800)] {
            let c = &self.channels[index];
            if c.cr & (EN | DIR) == EN | DIR && c.ndtr > 0 && c.queued == 0
                && c.par == spi + 12 && sys.p.read(sys, spi + 4, 4) & 2 != 0
                && sys.p.read(sys, spi + 8, 4) & 2 != 0
            {
                self.enqueue(sys, index, Request::TxReady { dr: spi + 12 });
            }
        }
    }

    fn dma_request(&mut self, sys: &System, index: usize, request: Request) -> bool {
        self.enqueue(sys, index, request)
    }

    fn dma_completed(&mut self, sys: &System, index: usize, success: bool) {
        let c = &mut self.channels[index];
        if c.queued == 0 {
            return;
        }
        c.queued -= 1;
        if !success {
            c.cr &= !EN;
            c.queued = 0;
            self.raise(sys, index, TE);
            return;
        }
        c.ndtr -= 1;
        let mut flags = 0;
        if c.ndtr == c.initial / 2 {
            flags |= HT;
        }
        if c.ndtr == 0 {
            flags |= TC;
            if c.cr & CIRC != 0 && c.cr & MEM2MEM == 0 {
                c.ndtr = c.initial;
            }
            #[cfg(test)]
            if sys.demo_dma_on_enable.get() && c.cr & CIRC == 0 {
                c.cr &= !EN;
            }
        }
        if flags != 0 {
            self.raise(sys, index, flags);
        }
    }

    fn read(&mut self, _sys: &System, offset: u32) -> u32 {
        if offset == 0 {
            return self.isr;
        }
        let Some(rel) = offset.checked_sub(8) else {
            return 0;
        };
        let Some(c) = self.channels.get((rel / 0x14) as usize) else {
            return 0;
        };
        match rel % 0x14 {
            0 => c.cr,
            4 => c.ndtr,
            8 => c.par,
            12 => c.mar,
            _ => 0,
        }
    }

    fn write(&mut self, sys: &System, offset: u32, value: u32) {
        if offset == 4 {
            for index in 0..self.channels.len() {
                let shift = index * 4;
                let clear = (value >> shift) & 0xF;
                if clear & 1 != 0 {
                    self.isr &= !(0xF << shift);
                } else {
                    self.isr &= !(clear << shift);
                    if (self.isr >> shift) & 0xE == 0 {
                        self.isr &= !(1 << shift);
                    }
                }
            }
            return;
        }
        let Some(rel) = offset.checked_sub(8) else {
            return;
        };
        let index = (rel / 0x14) as usize;
        let Some(c) = self.channels.get_mut(index) else {
            return;
        };
        let enabled = c.cr & EN != 0;
        match rel % 0x14 {
            0 => {
                c.cr = value & 0x7FFF;
                if enabled && c.cr & EN == 0 {
                    c.queued = 0;
                    let stream = self.stream(index);
                    sys.pending_dma
                        .borrow_mut()
                        .retain(|t| t.stream_idx != stream);
                } else if !enabled && c.cr & EN != 0 {
                    c.initial = c.ndtr;
                    #[cfg(test)]
                    if sys.demo_dma_on_enable.get() && c.cr & MEM2MEM == 0 {
                        self.enqueue(sys, index, Request::Trigger);
                        return;
                    }
                    // Only memory-to-memory starts on EN. Other channels
                    // wait for a peripheral request, even with CNDTR > 0.
                    if c.cr & MEM2MEM != 0 {
                        c.cr &= !CIRC;
                        for _ in 0..c.ndtr {
                            self.enqueue(sys, index, Request::Trigger);
                        }
                    }
                }
            }
            4 if !enabled => c.ndtr = value & 0xFFFF,
            8 if !enabled => c.par = value,
            12 if !enabled => c.mar = value,
            _ => {}
        }
    }
}

#[cfg(all(test, feature = "stm32f1"))]
mod tests {
    use super::*;
    use crate::cpu::mem::FlatMemory;
    use crate::system::VmEvent;
    use crate::test_util::with_sys;

    const DMA1: u32 = 0x4002_0000;
    const DMA2: u32 = 0x4002_0400;
    const USART2: u32 = 0x4000_4400;
    const ADC1: u32 = 0x4001_2400;
    const ADC3: u32 = 0x4001_3C00;
    const RAM: u32 = 0x2000_0000;
    const RX: u32 = DMA1 + 8 + 5 * 0x14;
    const TX: u32 = DMA1 + 8 + 6 * 0x14;
    const ADC1_DMA: u32 = DMA1 + 8;
    const ADC3_DMA: u32 = DMA2 + 8 + 4 * 0x14;
    const HALFWORD: u32 = (1 << 8) | (1 << 10);

    fn arm(sys: &System, ccr: u32, dr: u32, mem: u32, n: u32, flags: u32) {
        sys.p.write(sys, ccr + 4, 4, n);
        sys.p.write(sys, ccr + 8, 4, dr);
        sys.p.write(sys, ccr + 12, 4, mem);
        sys.p.write(sys, ccr, 4, flags | EN);
    }

    fn pump(sys: &System, mem: &mut FlatMemory) {
        let plan = sys.dma_build_plan();
        sys.dma_exec_plan(mem, &plan);
    }

    fn advance(sys: &System, delta: u64) {
        sys.advance_instruction_count(delta);
        sys.tick();
    }

    #[test]
    fn native_dma_matches_the_general_plan_across_widths_and_mixed_batches() {
        for width in [0, 1, 2] {
            let run = |fast| with_sys(|sys| {
                let mut mem = crate::test_util::flat_memory(0, 32);
                mem.ram.fill(0xEE);
                sys.p.write(sys, USART2 + 12, 4, 0x200C);
                sys.p.write(sys, USART2 + 20, 4, 0xC0);
                arm(sys, RX, USART2 + 4, RAM, 3, MINC | CIRC | HT | TC | (width << 10));
                for byte in [0xF5, 0, 0xA1, 0x80] {
                    sys.p.rx_byte(sys, USART2, byte);
                }
                if fast { sys.dma_pump(&mut mem); } else { pump(sys, &mut mem); }
                let first = mem.ram.clone();
                arm(sys, TX, USART2 + 4, RAM, 1, DIR | TC);
                sys.tick();
                sys.p.rx_byte(sys, USART2, 0x7F);
                if fast { sys.dma_pump(&mut mem); } else { pump(sys, &mut mem); }
                let tx: Vec<_> = sys.take_events().into_iter().filter_map(|e| match e {
                    VmEvent::UartTx { usart: 2, byte } => Some(byte),
                    _ => None,
                }).collect();
                assert_eq!(tx, [0x80]);
                (first, mem.ram, sys.p.read(sys, DMA1, 4), sys.p.read(sys, RX + 4, 4),
                 sys.dma_take_completions(), sys.pending_dma_count())
            });
            assert_eq!(run(true), run(false));
        }
    }

    #[test]
    fn usart2_rx_ch6_counts_beats_and_wraps_across_a_batched_pump() {
        with_sys(|sys| {
            let mut mem = crate::test_util::flat_memory(0, 16);
            sys.p.write(sys, USART2 + 12, 4, 0x200C);
            sys.p.write(sys, USART2 + 20, 4, 1 << 6);
            arm(sys, RX, USART2 + 4, RAM, 4, MINC | CIRC | HT | TC);
            sys.tick();
            assert_eq!(
                sys.pending_dma_count(),
                0,
                "EN alone cannot read an empty DR"
            );
            assert!(sys.p.rx_byte(sys, USART2, 0x53));
            assert_eq!(sys.p.read(sys, RX + 4, 4), 4);
            assert!(!sys.p.nvic.borrow().is_pending(16));
            pump(sys, &mut mem);
            assert_eq!(sys.p.read(sys, RX + 4, 4), 3);
            assert_eq!(sys.p.read(sys, DMA1, 4), 0);
            sys.p.rx_byte(sys, USART2, 0x01);
            pump(sys, &mut mem);
            assert_eq!(sys.p.read(sys, DMA1, 4), (1 | HT) << 20);
            assert!(sys.p.nvic.borrow().is_pending(16));
            sys.p.nvic.borrow_mut().clear_pending(16);
            sys.p.write(sys, DMA1 + 4, 4, HT << 20);
            assert_eq!(sys.p.read(sys, DMA1, 4), 0);
            for b in [0x80, 0xFF, 0x42] {
                sys.p.rx_byte(sys, USART2, b);
            }
            pump(sys, &mut mem);
            assert_eq!(&mem.ram[..5], &[0x42, 0x01, 0x80, 0xFF, 0]);
            assert_eq!(sys.p.read(sys, RX + 4, 4), 3);
            assert_eq!(sys.p.rx_pending(USART2), 0);
            assert_eq!(sys.p.read(sys, DMA1, 4), (1 | TC) << 20);
            assert!(sys.p.nvic.borrow().is_pending(16));
            sys.p.write(sys, DMA1 + 4, 4, 1 << 20);
            assert_eq!(sys.p.read(sys, DMA1, 4), 0);
        });
    }

    #[test]
    fn usart2_tx_ch7_waits_for_dmat_and_each_txe_before_sending() {
        with_sys(|sys| {
            let mut mem = crate::test_util::flat_memory(0, 16);
            mem.ram[..6].copy_from_slice(&[0xA1, 9, 0x80, 9, 0x00, 9]);
            sys.p.write(sys, USART2 + 8, 4, 100);
            sys.p.write(sys, USART2 + 12, 4, 0x200C);
            arm(sys, TX, USART2 + 4, RAM, 3, DIR | TC | MINC | (1 << 10));
            sys.tick();
            assert_eq!(sys.pending_dma_count(), 0);
            sys.p.write(sys, USART2 + 20, 4, 1 << 7);
            sys.tick();
            sys.tick();
            assert_eq!(sys.pending_dma_count(), 1);
            pump(sys, &mut mem);
            assert_eq!(sys.p.read(sys, TX + 4, 4), 2);
            advance(sys, 999);
            assert_eq!(sys.pending_dma_count(), 0);
            advance(sys, 1);
            pump(sys, &mut mem);
            assert_eq!(sys.p.read(sys, TX + 4, 4), 1);
            assert!(!sys.p.nvic.borrow().is_pending(17), "HTIE was off");
            advance(sys, 1000);
            pump(sys, &mut mem);
            assert!(sys.p.nvic.borrow().is_pending(17));
            assert_eq!(sys.p.read(sys, TX + 4, 4), 0);
            assert_eq!(sys.p.read(sys, USART2, 4) & 0x40, 0, "last frame in flight");
            advance(sys, 1000);
            assert_eq!(sys.pending_dma_count(), 0);
            assert_eq!(sys.p.read(sys, USART2, 4) & 0x40, 0x40);
            let tx: Vec<_> = sys
                .take_events()
                .into_iter()
                .filter_map(|e| match e {
                    VmEvent::UartTx { usart: 2, byte } => Some(byte),
                    _ => None,
                })
                .collect();
            assert_eq!(tx, [0xA1, 0x80, 0]);
        });
    }

    #[test]
    fn adc1_ch1_and_adc3_ch5_capture_independent_ranks_in_one_pump() {
        with_sys(|sys| {
            let mut mem = crate::test_util::flat_memory(0, 32);
            for (port, pin, value) in [
                (2, 5, 1001),
                (0, 4, 1002),
                (2, 4, 1003),
                (0, 7, 1004),
                (2, 1, 2001),
                (2, 2, 2002),
            ] {
                sys.p.gpio.borrow_mut().set_analog(port, pin, value);
            }
            arm(
                sys,
                ADC1_DMA,
                ADC1 + 0x4C,
                RAM,
                4,
                TC | HALFWORD | MINC | CIRC,
            );
            arm(
                sys,
                ADC3_DMA,
                ADC3 + 0x4C,
                RAM + 12,
                2,
                TC | HALFWORD | MINC,
            );
            assert_eq!(sys.pending_dma_count(), 0);
            for (adc, sqr3, len) in [(ADC1, 0x0C53_B88F, 4), (ADC3, 0x0036_A98B, 2)] {
                sys.p.write(sys, adc + 4, 4, 1 << 8);
                sys.p.write(sys, adc + 0x0C, 4, 0x00FF_FFFF);
                sys.p.write(sys, adc + 0x10, 4, 0x3FFF_FFFF);
                sys.p.write(sys, adc + 0x2C, 4, (len - 1) << 20);
                sys.p.write(sys, adc + 0x34, 4, sqr3);
                sys.p.write(sys, adc + 8, 4, 1 | (1 << 8) | (1 << 22));
            }
            advance(sys, 251);
            assert_eq!(sys.pending_dma_count(), 0);
            advance(sys, 1);
            assert_eq!(sys.pending_dma_count(), 2);
            advance(sys, 3 * 252);
            assert_eq!(sys.pending_dma_count(), 6);
            pump(sys, &mut mem);
            let words: Vec<_> = mem.ram[..16]
                .chunks_exact(2)
                .map(|w| u16::from_le_bytes([w[0], w[1]]))
                .collect();
            assert_eq!(words, [1001, 1002, 1003, 1004, 0, 0, 2001, 2002]);
            assert_eq!(sys.p.read(sys, ADC1_DMA + 4, 4), 4);
            assert_eq!(sys.p.read(sys, ADC3_DMA + 4, 4), 0);
            assert!(sys.p.nvic.borrow().is_pending(11));
            assert!(sys.p.nvic.borrow().is_pending(59));
            assert_eq!(sys.p.read(sys, DMA2, 4), (1 | HT | TC) << 16);
            sys.p.write(sys, DMA2 + 4, 4, TC << 16);
            assert_eq!(sys.p.read(sys, DMA2, 4), (1 | HT) << 16);
            assert_eq!(sys.p.read(sys, ADC3, 4) & 2, 0);
        });
    }

    #[test]
    fn inactive_and_mismatched_channels_never_consume_usart2_data() {
        with_sys(|sys| {
            let mut mem = crate::test_util::flat_memory(0, 16);
            sys.p.write(sys, USART2 + 12, 4, 0x200C);
            sys.p.write(sys, USART2 + 20, 4, 1 << 6);
            arm(sys, RX, ADC1 + 0x4C, RAM, 1, TC);
            sys.p.rx_byte(sys, USART2, 0xA5);
            assert_eq!(sys.pending_dma_count(), 0);
            assert_eq!(sys.p.rx_pending(USART2), 1);
            sys.p.write(sys, RX, 4, 0);
            arm(sys, RX, USART2 + 4, RAM + 2, 1, TC | (1 << 10));
            sys.tick();
            assert_eq!(sys.pending_dma_count(), 1);
            sys.p.write(sys, RX, 4, 0);
            pump(sys, &mut mem);
            assert_eq!(mem.ram, [0; 16]);
            assert!(!sys.p.nvic.borrow().is_pending(16));
        });
    }
}
