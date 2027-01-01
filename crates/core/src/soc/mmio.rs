//! A memory-mapped model from outside the crate, placed with
//! `board::Board::map`.

use super::Context;

/// Registers of 32 bits at offsets from where the model is mapped. A model
/// with its own events says when the next one is due; it must ask for a
/// reschedule ([`Context::request_resched`]) when a write moves that time.
pub trait Mmio {
    fn read(&mut self, ctx: &dyn Context, offset: u32) -> u32;
    fn write(&mut self, ctx: &dyn Context, offset: u32, value: u32);
    /// The cycle of the next state change that must be serviced, if any.
    fn next_event(&self, _ctx: &dyn Context) -> Option<u64> {
        None
    }
    /// Bring the model to cycle `now`, at or after `next_event`.
    fn service(&mut self, _ctx: &dyn Context, _now: u64) {}
    /// A system reset of the chip.
    fn reset(&mut self, _ctx: &dyn Context) {}
}
