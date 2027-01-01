//! The DMA request lines the shared models raise, and their names.

use super::StHub;
use crate::soc::Soc;
use crate::system::System;

/// Request lines of the peripherals that hold them until served, a bit each
/// in `Soc::dma_requests`.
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

impl StHub {
    /// A peripheral's request line goes to `level`.
    pub fn dma_request(&self, sys: &System, r: Request, level: bool) {
        let bit = 1u32 << r as u8;
        let v = sys.p.soc.dma_requests.get();
        let n = if level { v | bit } else { v & !bit };
        if n != v {
            sys.p.soc.dma_requests.set(n);
            if level {
                sys.request_resched();
            }
        }
    }
    /// Any request or DMA work outstanding.
    pub fn dma_busy(&self, soc: &Soc) -> bool {
        soc.dma_requests.get() != 0 || self.sig.tim_dma.get() != 0 || self.sig.dma_work.get() != 0
    }
}
