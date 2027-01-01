//! What the bus tells the core beside the data of an access, on a part where
//! the core has to ask: the ARMv6-M ones.

use std::cell::Cell;

/// Set by a family's controllers, read by the core.
#[derive(Default)]
pub struct CoreBus {
    /// What address 0 shows: 1 system memory, 3 SRAM, else flash.
    pub mem_mode: Cell<u8>,
    /// Where the system memory seen at address 0 begins.
    pub system_memory: Cell<u32>,
    /// Cycle until which the flash stalls accesses.
    pub flash_busy_until: Cell<u64>,
    /// The access in progress ends in a bus error (HardFault).
    pub bus_error: Cell<bool>,
    /// An event line pulsed (wakes WFE).
    pub event: Cell<bool>,
    /// Option bytes beside the main flash (value, complement pairs) and
    /// where they are. None: the part has none.
    pub options: Cell<Option<[u8; 12]>>,
    pub options_base: Cell<u32>,
}

impl CoreBus {
    /// A read of the option byte area (None: `a` is outside it).
    pub fn option_read(&self, a: u32, size: u8) -> Option<u32> {
        let o = a.wrapping_sub(self.options_base.get()) as usize;
        let b = self.options.get()?;
        (o < b.len()).then(|| (0..size as usize).fold(0, |v, i| v | u32::from(b[o + i]) << (8 * i)))
    }
}
