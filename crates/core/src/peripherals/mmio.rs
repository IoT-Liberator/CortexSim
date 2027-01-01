//! A [`Mmio`] model as a slot of the bus.
//!
//! New code of this repository.

use super::Peripheral;
use crate::soc::Mmio;
use crate::system::System;

impl Peripheral for Box<dyn Mmio> {
    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        (**self).read(sys, offset)
    }
    fn write(&mut self, sys: &System, offset: u32, value: u32) {
        (**self).write(sys, offset, value)
    }
    fn next_event(&self, sys: &System) -> Option<u64> {
        (**self).next_event(sys)
    }
    fn service(&mut self, sys: &System, now: u64) {
        (**self).service(sys, now)
    }
    fn reset_model(&mut self, sys: &System) {
        (**self).reset(sys)
    }
}
