//! What the machine offers the parts around a chip: the devices on its buses
//! and the neutral mechanics of this layer.

use super::Soc;

/// Time, pins and scheduling of one machine, as much as a device needs.
pub trait Context {
    /// Core cycles now, those of the running slice included.
    fn cycle(&self) -> u64;
    /// The state every chip has.
    fn soc(&self) -> &Soc;
    /// Ask the runner to end the slice and look for the next event again.
    fn request_resched(&self);
    /// The level pin `pin` of port `port` is at.
    fn pin_level(&self, port: u8, pin: u8) -> bool;
    /// Drive a pin from outside now (None: release it).
    fn drive_pin(&self, port: u8, pin: u8, level: Option<bool>);

    /// Picoseconds of virtual time now.
    fn now_ps(&self) -> u64 {
        self.soc().ps(self.cycle())
    }
}

/// A shared machine is one: `&sys` of an `Rc<System>` can be handed to a
/// device.
impl<C: Context + ?Sized> Context for std::rc::Rc<C> {
    fn cycle(&self) -> u64 {
        (**self).cycle()
    }
    fn soc(&self) -> &Soc {
        (**self).soc()
    }
    fn request_resched(&self) {
        (**self).request_resched()
    }
    fn pin_level(&self, port: u8, pin: u8) -> bool {
        (**self).pin_level(port, pin)
    }
    fn drive_pin(&self, port: u8, pin: u8, level: Option<bool>) {
        (**self).drive_pin(port, pin, level)
    }
}
