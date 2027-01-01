//! What any chip has, whatever its vendor. Nothing here knows a chip family:
//! the layers above name their clock domains, events and request lines.
//!
//! New code of this repository.

pub mod pin;
pub mod time;

pub use pin::{PinEvent, Wave, WaveEvent};
