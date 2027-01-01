//! Chips for the tests of the interpreter and the runner, in every
//! configuration: a core and its memory, with no peripheral of a family.
//!
//! New code of this repository.

use super::{ChipDesc, CoreKind, Family};
use crate::family::{Descriptor, Policies};
use crate::soc::Rates;

pub(crate) struct Bare;

impl Descriptor for Bare {
    fn identity(&self) -> &'static Family {
        &Family::Bare
    }

    fn policies(&self) -> Policies {
        Policies::PLAIN
    }
}

/// ARMv6-M has no bit-banding and hands narrow stores on as they are.
pub(crate) struct BareM0;

impl Descriptor for BareM0 {
    fn identity(&self) -> &'static Family {
        &Family::BareM0
    }

    fn policies(&self) -> Policies {
        Policies { narrow_stores_reach_model: true, has_sram_bitband: false, ..Policies::PLAIN }
    }
}

const fn chip(name: &'static str, core: CoreKind, family: Family, prio_bits: u8, cpuid: u32, ccr_reset: u32) -> ChipDesc {
    ChipDesc {
        name,
        core,
        family,
        flash_base: 0x0800_0000,
        flash_size: 64 * 1024,
        ram_base: 0x2000_0000,
        ram_size: 8 * 1024,
        sysmem_base: 0x1FFF_F000,
        sysmem_size: 0x1000,
        id_words: &[],
        irq_count: 32,
        prio_bits,
        idcode: 0,
        cpuid,
        ccr_reset,
        reset_clocks: Rates::all(8_000_000),
        gates: &[],
        exti_vectors: &[],
        periphs: &[],
        timer_pins: &[],
    }
}

pub(crate) static CORTEX_M0: ChipDesc = chip("bare Cortex-M0", CoreKind::M0, Family::BareM0, 2, 0x410C_C200, 0x208);
pub(crate) static CORTEX_M4F: ChipDesc = chip("bare Cortex-M4F", CoreKind::M4F, Family::Bare, 4, 0x410F_C241, 0x200);
