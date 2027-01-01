//! The state every chip has, outside the bus borrow.

use super::context::Context;
use super::core_bus::CoreBus;
use super::device::{I2cError, I2cFault, I2cRef, SpiRef};
use super::pin::{PinEvent, WaveEvent};
use super::time::{ClockTree, Rates};
use std::cell::{Cell, RefCell};

/// Shared between the peripheral models, the runner and the board.
pub struct Soc {
    pub clocks: RefCell<ClockTree<Rates>>,
    /// Level-sensitive interrupt sources currently asserted: (irq, source).
    pub irq_levels: RefCell<Vec<(u16, u32)>>,
    pub pin_events: RefCell<Vec<PinEvent>>,
    /// Changes of what timer-capable pins carry, in time order.
    pub wave_events: RefCell<Vec<WaveEvent>>,
    /// AIRCR SYSRESETREQ or a watchdog expiry: the board must reset the chip.
    pub reset_request: Cell<Option<&'static str>>,
    /// DMA request lines asserted now; each family numbers its own bits.
    pub dma_requests: Cell<u32>,
    pub i2c_devs: RefCell<[Vec<(u8, I2cRef)>; 4]>,
    pub i2c_faults: Cell<[I2cFault; 4]>,
    pub spi_devs: RefCell<[Option<SpiRef>; 6]>,
    /// Bus slots the scheduler asks for events: clocked, and able to have
    /// one. Emptied when a clock gate changes.
    pub scheduled: RefCell<Vec<usize>>,
    /// What an ARMv6-M core asks its bus.
    pub core: CoreBus,
    /// An event line saw its edge: wakes WFE.
    pub cpu_event: Cell<bool>,
    /// The core went to sleep with WFE (else WFI).
    pub wfe: Cell<bool>,
    /// The core is about to fetch from a ROM the host stands in for.
    pub(crate) rom_entry: Cell<Option<u32>>,
}

impl Soc {
    /// `reset`: the clocks out of reset.
    pub fn new(reset: Rates) -> Self {
        Soc {
            clocks: RefCell::new(ClockTree::new(reset)),
            irq_levels: RefCell::default(),
            pin_events: RefCell::default(),
            wave_events: RefCell::default(),
            reset_request: Cell::new(None),
            dma_requests: Cell::new(0),
            i2c_devs: RefCell::default(),
            i2c_faults: Cell::default(),
            spi_devs: RefCell::default(),
            scheduled: RefCell::default(),
            core: CoreBus::default(),
            cpu_event: Cell::new(false),
            wfe: Cell::new(false),
            rom_entry: Cell::new(None),
        }
    }

    pub fn now(ctx: &(impl Context + ?Sized)) -> u64 {
        ctx.cycle()
    }

    /// Picoseconds of virtual time at `cycle`.
    pub fn ps(&self, cycle: u64) -> u64 {
        self.clocks.borrow().ps(cycle) as u64
    }

    pub(crate) fn i2c_fault(&self, bus: usize, f: impl FnOnce(&mut I2cFault)) -> I2cFault {
        let mut all = self.i2c_faults.get();
        f(&mut all[bus]);
        self.i2c_faults.set(all);
        all[bus]
    }

    /// The controller sees a busy bus until its software reset.
    pub fn i2c_stick(&self, bus: usize) {
        self.i2c_fault(bus, |f| f.stuck = true);
    }

    /// One error in the next byte of a transfer.
    pub fn i2c_strike(&self, bus: usize, error: I2cError) {
        self.i2c_fault(bus, |f| f.error = Some(error));
    }

    #[cfg(any(feature = "stm32f4", feature = "gd32f30x"))]
    /// Whether a master sees the bus taken by others.
    pub(crate) fn i2c_taken(&self, bus: usize) -> bool {
        let f = self.i2c_faults.get()[bus];
        f.stuck || f.held > 0
    }

    #[cfg(any(feature = "stm32f4", feature = "gd32f30x"))]
    pub(crate) fn i2c_unstick(&self, bus: usize) {
        self.i2c_fault(bus, |f| f.stuck = false);
    }

    #[cfg(any(feature = "stm32f4", feature = "gd32f30x"))]
    /// The error that hits the byte ending now. A held SDA loses arbitration.
    pub(crate) fn i2c_error(&self, bus: usize) -> Option<I2cError> {
        let mut e = None;
        let f = self.i2c_fault(bus, |f| e = f.error.take());
        e.or((f.held > 0).then_some(I2cError::Arbitration))
    }
}
