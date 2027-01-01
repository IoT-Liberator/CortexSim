//! The RTL8762C's descriptor: what the chip needs to be built, no more.
//!
//! New code of this repository.

use crate::board::Pins;
use crate::chip::{Family, Region, RegionKind};
use crate::family::{Descriptor, Policies};

pub(crate) struct Rtl8762c;

/// One GPIO block, as port 0.
const PINS: Pins = Pins::new(
    |sys, _port, pin| sys.p.rtl.level(u32::from(pin)),
    |sys, _port, pin, level| sys.p.rtl.drive(sys, u32::from(pin), level),
);

impl Descriptor for Rtl8762c {
    fn identity(&self) -> &'static Family {
        &Family::Rtl8762c
    }

    fn policies(&self) -> Policies {
        let rom = self.regions().iter().find(|r| r.kind == RegionKind::MissingRom).map(|r| (r.base, r.size));
        Policies {
            // The models refuse narrow writes, without a read first.
            narrow_stores_reach_model: true,
            // Bit-banding is an option of the core, UNKNOWN here.
            has_sram_bitband: false,
            unmapped_reported_by_first_byte: true,
            core_refusal: Some(super::core_refuses),
            host_rom: rom,
            pins: &PINS,
            ..Policies::PLAIN
        }
    }

    fn regions(&self) -> &'static [Region] {
        crate::chip::RTL8762C_REGIONS
    }

    fn dma_names(&self) -> [&'static str; 2] {
        ["GDMA", ""]
    }
}
