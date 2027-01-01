//! A build without the shared ST layer: no ports, external lines, ST USARTs,
//! flash erases or stop modes. DMA requests are the neutral ones.
//!
//! New code of this repository.

use super::Peripherals;
use crate::chip::{ChipDesc, PeriphDesc};
use crate::family::Descriptor;
use crate::soc::device::UartByte;
use crate::system::System;

impl Peripherals {
    pub(super) fn set_up_st(&mut self, _chip: &'static ChipDesc, _family: &dyn Descriptor) {}
    pub(super) fn deliver_signals(&self, _sys: &System) {}
    pub(super) fn discard_signals(&self) {}
    pub(super) fn is_usart(_d: &PeriphDesc) -> bool {
        false
    }
    pub(super) fn set_reset_flags(&self, _flags: u32) {}
    #[inline]
    pub(crate) fn dma_pending(&self) -> bool {
        self.soc.dma_requests.get() != 0
    }
    #[inline]
    pub(crate) fn take_flash_erases(&self) -> Vec<(u32, u32, u64, u64)> {
        Vec::new()
    }
    #[inline]
    pub(crate) fn ext_line_asserts(&self, _irq: i32) -> bool {
        false
    }
    pub(crate) fn ext_line_pending(&self) -> bool {
        false
    }
    pub(crate) fn pwr_cr(&self) -> u32 {
        0
    }
    pub(crate) fn resets_on_low_power(&self, _standby: bool) -> bool {
        false
    }
    pub(crate) fn wakeup_pending(&self) -> bool {
        false
    }
    pub(crate) fn end_standby(&self, _woken: bool) {}
    #[inline]
    pub(crate) fn st_pin_level(&self, _port: u8, _pin: u8) -> bool {
        false
    }
    pub(crate) fn st_drive_pin(&self, _sys: &System, _port: u8, _pin: u8, _level: Option<bool>) {}
    pub(crate) fn queue_uart_rx(&self, _index: usize, _bytes: &[u8]) {}
    pub(crate) fn take_uart_tx(&self) -> Vec<(usize, UartByte)> {
        Vec::new()
    }
}
