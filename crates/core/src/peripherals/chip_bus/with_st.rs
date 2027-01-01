//! What the bus, the runner, the board and the CPU take from the shared ST
//! layer. `without_st.rs` stands in where the build has none.
//!
//! New code of this repository.

use super::{Peripheral, Peripherals};
use crate::chip::{ChipDesc, Model, PeriphDesc};
use crate::family::Descriptor;
use crate::soc::device::UartByte;
use crate::st::Block as St;
use crate::system::System;
use std::cell::RefCell;

impl Peripherals {
    /// The shared state of a described chip, as it is out of reset.
    pub(super) fn set_up_st(&mut self, chip: &'static ChipDesc, family: &dyn Descriptor) {
        self.st = crate::st::StHub::new(Some(chip), family.st_hooks());
        self.st.timer_pins.set(chip.timer_pins);
        let mut ports = self.st.ports.borrow_mut();
        for (i, port) in ports.iter_mut().enumerate() {
            *port = family.port_reset_state(i as u8);
        }
    }

    /// Hand queued signals (`st::signals`) to the models listening.
    pub(super) fn deliver_signals(&self, sys: &System) {
        // A ring of timers triggering each other within a cycle would never
        // end; the bound only cuts such a ring.
        for _ in 0..10_000 {
            let Some((cycle, ev)) = self.st.sig.pop() else { return };
            let mut i = 0;
            while let Some((base, bits)) = self.st.sig.listener(i) {
                i += 1;
                if bits & ev.bit() == 0 {
                    continue;
                }
                let raw = self.bus.borrow().get(base).filter(|s| self.is_running(s)).map(|s| &s.peripheral as *const RefCell<Box<dyn Peripheral>>);
                if let Some(raw) = raw {
                    // SAFETY: as in `each_slot`.
                    if let Ok(mut p) = unsafe { &*raw }.try_borrow_mut() {
                        p.hw_event(sys, cycle, ev);
                    }
                }
            }
        }
    }

    /// Signals to stopped models are lost.
    pub(super) fn discard_signals(&self) {
        self.st.sig.discard();
    }

    pub(super) fn is_usart(d: &PeriphDesc) -> bool {
        matches!(d.model, Model::St(St::Usart { .. }))
    }

    /// The reset flags of the cause, for the RCC to take.
    pub(super) fn set_reset_flags(&self, flags: u32) {
        self.st.reset_flags.set(flags);
    }

    /// A DMA controller may have something to move.
    #[inline]
    pub(crate) fn dma_pending(&self) -> bool {
        self.st.dma_busy(&self.soc)
    }

    /// The sector erases started: (address, length, start cycle, end cycle).
    #[inline]
    pub(crate) fn take_flash_erases(&self) -> Vec<(u32, u32, u64, u64)> {
        self.st.flash_erase_req.borrow_mut().drain(..).collect()
    }

    /// An external line still pending and unmasked holds `irq` up.
    #[inline]
    pub(crate) fn ext_line_asserts(&self, irq: i32) -> bool {
        self.st.exti_asserts(irq)
    }

    /// Some external line is pending, masked or not.
    pub(crate) fn ext_line_pending(&self) -> bool {
        self.st.exti.borrow().pr != 0
    }

    pub(crate) fn pwr_cr(&self) -> u32 {
        self.st.sig.pwr_cr.get()
    }

    /// The option bytes ask for a reset on entry to standby or stop mode.
    pub(crate) fn resets_on_low_power(&self, standby: bool) -> bool {
        if standby { self.st.sig.rst_on_standby.get() } else { self.st.sig.rst_on_stop.get() }
    }

    /// A wake-up pin or the RTC saw an edge.
    pub(crate) fn wakeup_pending(&self) -> bool {
        self.st.sig.wkup_edge.get() || self.st.sig.rtc_edge.get()
    }

    /// Standby ends: the edges are used up and SBF (and WUF) set.
    pub(crate) fn end_standby(&self, woken: bool) {
        let sig = &self.st.sig;
        sig.wkup_edge.set(false);
        sig.rtc_edge.set(false);
        sig.standby_flags.set(2 | u32::from(woken));
    }

    #[inline]
    pub(crate) fn st_pin_level(&self, port: u8, pin: u8) -> bool {
        self.st.level(port, pin)
    }

    pub(crate) fn st_drive_pin(&self, sys: &System, port: u8, pin: u8, level: Option<bool>) {
        self.st.drive_pin(sys, port, pin, level)
    }

    /// Queue bytes for USART `index`.
    pub(crate) fn queue_uart_rx(&self, index: usize, bytes: &[u8]) {
        self.st.uart_rx.borrow_mut()[index].extend(bytes);
    }

    /// What the USARTs finished sending, with their index.
    pub(crate) fn take_uart_tx(&self) -> Vec<(usize, UartByte)> {
        let mut sent = self.st.uart_tx.borrow_mut();
        sent.iter_mut().enumerate().flat_map(|(index, bytes)| bytes.drain(..).map(move |b| (index, b))).collect()
    }
}
