//! USART of the STM32F1/F2/F4 layout (RM0402 §25.6): SR, DR, BRR, CR1-3,
//! GTPR. Asynchronous framing with 8 or 9 bits, 1 to 2 stop bits and
//! parity, byte times from BRR and the APB clock; TX through TDR and the shift register (TXE/TC), RX from the
//! host queue paced at the frame time (RXNE, ORE, IDLE). DMA requests:
//! RX while RXNE with DMAR, TX while TXE with DMAT. Synchronous, LIN,
//! smartcard, IrDA and hardware flow control are not modelled: enabling
//! them is reported.

use crate::soc::UartByte;
use crate::st::Domain;
use crate::peripherals::Peripheral;
use crate::system::System;

const SR_PE: u32 = 1;
const SR_FE: u32 = 1 << 1;
const SR_NF: u32 = 1 << 2;
const SR_ORE: u32 = 1 << 3;
const SR_IDLE: u32 = 1 << 4;
const SR_RXNE: u32 = 1 << 5;
const SR_TC: u32 = 1 << 6;
const SR_TXE: u32 = 1 << 7;

pub struct Usart {
    pub index: u8,
    base: u32,
    irq: u16,
    domain: Domain,
    sr: u32,
    rdr: u16,
    tdr: Option<u16>,
    brr: u32,
    cr1: u32,
    cr2: u32,
    cr3: u32,
    gtpr: u32,
    /// Byte in the shift register and the cycle it finishes.
    shifting: Option<(u16, u64)>,
    /// Byte being received and the cycle its stop bit ends.
    receiving: Option<(u8, u64)>,
    /// Cycle at which the line goes idle for a frame (IDLE detection).
    idle_at: Option<u64>,
    /// SR was read since the last flag change (two-step clear sequences).
    sr_read: bool,
    /// Bytes behind RDR in the FIFO mode (`StHub::uart_rx_fifo`).
    fifo: std::collections::VecDeque<u8>,
}

impl Usart {
    pub fn new(index: u8, base: u32, irq: u16) -> Self {
        let domain = if matches!(index, 1 | 6) { Domain::Pclk2 } else { Domain::Pclk1 };
        Usart {
            index,
            base,
            irq,
            domain,
            sr: SR_TXE | SR_TC,
            rdr: 0,
            tdr: None,
            brr: 0,
            cr1: 0,
            cr2: 0,
            cr3: 0,
            gtpr: 0,
            shifting: None,
            receiving: None,
            idle_at: None,
            sr_read: false,
            fifo: std::collections::VecDeque::new(),
        }
    }

    fn enabled(&self) -> bool {
        self.cr1 & (1 << 13) != 0
    }

    /// Bus-clock ticks per bit.
    fn bit_ticks(&self) -> u64 {
        if self.cr1 & (1 << 15) != 0 {
            let mant = (self.brr >> 4) as u64;
            let frac = (self.brr & 7) as u64;
            8 * mant + frac
        } else {
            self.brr as u64
        }
    }

    fn frame_bits(&self) -> u64 {
        let data = if self.cr1 & (1 << 12) != 0 { 9 } else { 8 };
        let stop2 = match (self.cr2 >> 12) & 3 { 0 => 2, 1 => 1, 2 => 4, _ => 3 }; // in half bits
        2 * (1 + data) + stop2
    }

    /// Cycles one frame takes from `now`.
    fn frame_cycles(&self, sys: &System, now: u64) -> u64 {
        let half_bits = self.frame_bits();
        let ticks = (self.bit_ticks() * half_bits + 1) / 2;
        let c = sys.p.soc.clocks.borrow();
        c.cycles_for_ticks(self.domain, now, ticks.max(1)) - now
    }

    fn update_irq(&self, sys: &System) {
        let cr1 = self.cr1;
        let sr = self.sr;
        let level = (cr1 & (1 << 7) != 0 && sr & SR_TXE != 0)
            || (cr1 & (1 << 6) != 0 && sr & SR_TC != 0)
            || (cr1 & (1 << 5) != 0 && sr & (SR_RXNE | SR_ORE) != 0)
            || (cr1 & (1 << 4) != 0 && sr & SR_IDLE != 0)
            || (cr1 & (1 << 8) != 0 && sr & SR_PE != 0)
            || (self.cr3 & 1 != 0 && self.cr3 & (1 << 6) != 0 && sr & (SR_FE | SR_NF | SR_ORE) != 0);
        sys.p.soc.irq_level(sys, self.irq, self.base, level && self.enabled());
        let on = self.enabled();
        if let Some(r) = crate::st::dma::Request::usart(self.index, false) {
            sys.p.st.dma_request(sys, r, on && self.cr3 & (1 << 6) != 0 && sr & SR_RXNE != 0);
        }
        if let Some(r) = crate::st::dma::Request::usart(self.index, true) {
            sys.p.st.dma_request(sys, r, on && self.cr3 & (1 << 7) != 0 && sr & SR_TXE != 0);
        }
    }

    /// Advance the transmitter and receiver to `now`.
    fn advance(&mut self, sys: &System, now: u64) {
        loop {
            let mut progressed = false;
            if let Some((b, end)) = self.shifting {
                if now >= end {
                    sys.p.st.uart_tx.borrow_mut()[self.index as usize].push(UartByte { cycle: end, byte: self.payload(b) });
                    self.shifting = None;
                    if let Some(next) = self.tdr.take() {
                        let fc = self.frame_cycles(sys, end);
                        self.shifting = Some((next, end + fc));
                        self.sr |= SR_TXE;
                    } else {
                        self.sr |= SR_TC;
                    }
                    self.sr_read = false;
                    progressed = true;
                }
            }
            if let Some((b, end)) = self.receiving {
                if now >= end {
                    self.receiving = None;
                    if self.sr & SR_RXNE != 0 && sys.p.st.uart_rx_fifo.get() & (1 << self.index) != 0 {
                        self.fifo.push_back(b);
                    } else if self.sr & SR_RXNE != 0 {
                        self.sr |= SR_ORE;
                    } else {
                        self.rdr = self.with_parity(b as u16);
                        self.sr |= SR_RXNE;
                    }
                    self.idle_at = Some(end + self.frame_cycles(sys, end));
                    self.start_rx(sys, end);
                    progressed = true;
                }
            }
            if self.receiving.is_none() {
                if let Some(t) = self.idle_at {
                    if now >= t {
                        self.idle_at = None;
                        self.sr |= SR_IDLE;
                        progressed = true;
                    }
                }
            }
            if !progressed {
                break;
            }
        }
    }

    /// The parity bit replaces the most significant data bit (RM0402
    /// §25.4.6): what DR reads for a received `b`, and what goes out.
    fn with_parity(&self, b: u16) -> u16 {
        if self.cr1 & (1 << 10) == 0 {
            return b;
        }
        let msb = if self.cr1 & (1 << 12) != 0 { 8 } else { 7 };
        let data = b & ((1 << msb) - 1);
        let odd = u32::from(self.cr1 & (1 << 9) != 0);
        data | (((data.count_ones() + odd) & 1) as u16) << msb
    }
    /// The data bits of a frame, without parity.
    fn payload(&self, w: u16) -> u8 {
        let seven = self.cr1 & (1 << 10) != 0 && self.cr1 & (1 << 12) == 0;
        w as u8 & if seven { 0x7F } else { 0xFF }
    }

    /// Start receiving the next queued byte at `at` (if any and enabled).
    fn start_rx(&mut self, sys: &System, at: u64) {
        if self.receiving.is_some() || !self.enabled() || self.cr1 & (1 << 2) == 0 || self.brr == 0 {
            return;
        }
        let b = sys.p.st.uart_rx.borrow_mut()[self.index as usize].pop_front();
        if let Some(b) = b {
            let fc = if sys.p.st.uart_rx_fifo.get() & (1 << self.index) != 0 {
                // The other end's line rate, 115200 8N1, whatever BRR says.
                let ps = sys.p.soc.ps(at) + 10 * 1_000_000_000_000 / 115_200;
                (sys.p.soc.clocks.borrow().cycle_at_ps(ps as u128).max(at + 1)) - at
            } else {
                self.frame_cycles(sys, at)
            };
            self.receiving = Some((b, at + fc));
            self.idle_at = None;
        }
    }

    fn sync(&mut self, sys: &System) -> u64 {
        let now = crate::soc::Soc::now(sys);
        self.advance(sys, now);
        self.start_rx(sys, now);
        now
    }
}

impl Peripheral for Usart {
    fn peek(&self, offset: u32) -> Option<u32> {
        match offset {
            0x08 => Some(self.brr),
            0x0C => Some(self.cr1),
            0x10 => Some(self.cr2),
            0x14 => Some(self.cr3),
            0x18 => Some(self.gtpr),
            _ => None,
        }
    }

    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        self.sync(sys);
        let v = match offset {
            0x00 => {
                self.sr_read = true;
                self.sr
            }
            0x04 => {
                let v = self.rdr as u32;
                self.sr &= !SR_RXNE;
                if let Some(b) = self.fifo.pop_front() {
                    self.rdr = self.with_parity(b as u16);
                    self.sr |= SR_RXNE;
                }
                if self.sr_read {
                    self.sr &= !(SR_ORE | SR_IDLE | SR_NF | SR_FE | SR_PE);
                }
                self.sr_read = false;
                v
            }
            0x08 => self.brr,
            0x0C => self.cr1,
            0x10 => self.cr2,
            0x14 => self.cr3,
            0x18 => self.gtpr,
            _ => {
                sys.strict_unmodelled(self.base + offset, false);
                0
            }
        };
        self.update_irq(sys);
        v
    }

    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        let now = self.sync(sys);
        match offset {
            0x00 => {
                // rc_w0: only RXNE, TC (and LBD, CTS) can be cleared by writing 0.
                self.sr &= v | !(SR_RXNE | SR_TC | (1 << 8) | (1 << 9));
            }
            0x04 => {
                let b = self.with_parity((v & if self.cr1 & (1 << 12) != 0 { 0x1FF } else { 0xFF }) as u16);
                if b & 0x100 != 0 && self.cr1 & (1 << 10) == 0 {
                    // The line log carries bytes: a ninth data bit is lost.
                    sys.strict_unmodelled(self.base + offset, true);
                }
                if self.sr_read {
                    self.sr &= !SR_TC;
                }
                self.sr_read = false;
                if !self.enabled() || self.cr1 & (1 << 3) == 0 {
                    // Data written with the transmitter off is lost.
                    sys.strict_unmodelled(self.base + offset, true);
                } else if sys.p.st.uart_instant_tx.get() & (1 << self.index) != 0 {
                    // Zero-time transmitter: the byte is on the wire now.
                    sys.p.st.uart_tx.borrow_mut()[self.index as usize].push(UartByte { cycle: now, byte: self.payload(b) });
                    self.sr |= SR_TXE | SR_TC;
                } else if self.shifting.is_none() {
                    let fc = self.frame_cycles(sys, now);
                    self.shifting = Some((b, now + fc));
                    self.sr &= !SR_TC;
                    self.sr |= SR_TXE;
                    sys.request_resched();
                } else if self.tdr.is_none() {
                    self.tdr = Some(b);
                    self.sr &= !(SR_TXE | SR_TC);
                } else {
                    // TDR overwritten before TXE: the previous byte is lost.
                    sys.strict_unmodelled(self.base + offset, true);
                    self.tdr = Some(b);
                }
            }
            0x08 => {
                self.brr = v & 0xFFFF;
                sys.request_resched();
            }
            0x0C => {
                let was = self.cr1;
                self.cr1 = v & 0xBFFF;
                if self.cr1 & 3 != 0 {
                    // Receiver wake-up, send break.
                    sys.strict_unmodelled(self.base + offset, true);
                }
                if was & (1 << 13) != 0 && v & (1 << 13) == 0 {
                    // UE cleared: prescalers and outputs stop, ongoing
                    // transfers are abandoned (RM0402 §25.6.4).
                    self.shifting = None;
                    self.tdr = None;
                    self.receiving = None;
                    self.idle_at = None;
                    self.sr = SR_TXE | SR_TC;
                }
                if was & (1 << 3) == 0 && v & (1 << 3) != 0 {
                    // TE set: an idle frame is sent first; not observable.
                }
                if v & (1 << 2) != 0 && was & (1 << 2) == 0 {
                    self.start_rx(sys, now);
                }
                sys.request_resched();
            }
            0x10 => {
                self.cr2 = v & 0x7F6F;
                if v & ((1 << 14) | (1 << 11)) != 0 {
                    // LIN mode, synchronous clock output.
                    sys.strict_unmodelled(self.base + offset, true);
                }
            }
            0x14 => {
                self.cr3 = v & 0x0FFF;
                if v & 0x073E != 0 {
                    // Flow control, IrDA, smartcard, half duplex.
                    sys.strict_unmodelled(self.base + offset, true);
                }
            }
            0x18 => self.gtpr = v & 0xFFFF,
            _ => sys.strict_unmodelled(self.base + offset, true),
        }
        self.update_irq(sys);
    }

    fn next_event(&self, _sys: &System) -> Option<u64> {
        let mut t: Option<u64> = None;
        let mut m = |x: Option<u64>| {
            if let Some(x) = x {
                t = Some(t.map_or(x, |y| y.min(x)));
            }
        };
        m(self.shifting.map(|s| s.1));
        m(self.receiving.map(|r| r.1));
        if self.receiving.is_none() {
            m(self.idle_at);
        }
        t
    }

    fn service(&mut self, sys: &System, now: u64) {
        self.advance(sys, now);
        self.start_rx(sys, now);
        self.update_irq(sys);
    }

    fn shift_time(&mut self, cycles: u64) {
        self.shifting = self.shifting.map(|(b, t)| (b, t + cycles));
        self.receiving = self.receiving.map(|(b, t)| (b, t + cycles));
        self.idle_at = self.idle_at.map(|t| t + cycles);
    }

    /// A frame is being received.
    fn is_enabled(&self) -> bool {
        self.receiving.is_some()
    }

    /// The host queued bytes: start receiving if idle.
    fn rx_byte(&mut self, sys: &System, _byte: u8) {
        self.sync(sys);
        self.update_irq(sys);
    }

    fn reset_model(&mut self, sys: &System) {
        *self = Usart::new(self.index, self.base, self.irq);
        self.update_irq(sys);
    }
}
