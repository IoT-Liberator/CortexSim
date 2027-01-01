//! The policies of each described chip, pinned.
//!
//! New code of this repository.

use super::{of, Policies};
use crate::chip::{ChipDesc, GD32F303RC, GD32F303RE, RTL8762CMF, STM32F030C8, STM32F412RE};

type Values = (bool, bool, bool, bool, bool, bool, bool, bool, Option<(u32, u32)>);

fn values(p: Policies) -> Values {
    (
        p.narrow_stores_reach_model,
        p.merged_store_is_word,
        p.has_sram_bitband,
        p.unmapped_reported_by_first_byte,
        p.sysmem_stores_go_to_flash_controller,
        p.models_stop_mode,
        p.timers_run_with_zero_reload,
        p.core_refusal.is_some(),
        p.host_rom,
    )
}

#[test]
fn each_chip_keeps_its_policies() {
    const N: bool = false;
    const Y: bool = true;
    let gd: Values = (N, N, Y, N, Y, N, Y, N, None);
    let expected: [(&ChipDesc, Values); 5] = [
        (&STM32F412RE, (N, Y, Y, N, N, Y, N, N, None)),
        (&STM32F030C8, (Y, N, N, N, N, N, N, N, None)),
        (&GD32F303RC, gd),
        (&GD32F303RE, gd),
        (&RTL8762CMF, (Y, N, N, Y, N, N, N, Y, Some((0, 0x0006_0000)))),
    ];
    for (chip, values_expected) in expected {
        let d = of(&chip.family);
        assert_eq!(*d.identity(), chip.family, "{}", chip.name);
        assert_eq!(values(d.policies()), values_expected, "{}", chip.name);
    }
    assert_eq!(values(Policies::PLAIN), (N, N, Y, N, N, N, N, N, None));
}

#[test]
fn a_bus_keeps_the_policies_of_its_chip() {
    for chip in [&STM32F412RE, &STM32F030C8, &GD32F303RC, &RTL8762CMF] {
        let sys = crate::system::System::new_chip(chip);
        assert_eq!(values(sys.p.policies), values(of(&chip.family).policies()), "{}", chip.name);
    }
}

#[test]
fn each_family_names_its_controllers() {
    assert_eq!((STM32F412RE.dma_names(), STM32F412RE.flash_name()), (["DMA1", "DMA2"], "FLASH"));
    assert_eq!((STM32F030C8.dma_names(), STM32F030C8.flash_name()), (["DMA1", "DMA2"], "FLASH"));
    assert_eq!((GD32F303RC.dma_names(), GD32F303RC.flash_name()), (["DMA0", "DMA1"], "FMC"));
    assert_eq!((RTL8762CMF.dma_names(), RTL8762CMF.flash_name()), (["GDMA", ""], "FLASH"));
}

/// The STM32F103's map and an SVD have no family to ask.
#[test]
fn a_bus_without_a_chip_has_the_plain_policies() {
    assert_eq!(values(crate::system::System::new().p.policies), values(Policies::PLAIN));
    assert!(crate::system::System::new().p.chip.is_none());
}

#[test]
fn the_f030_tells_its_core_where_system_memory_and_option_bytes_are() {
    let f030 = crate::system::System::new_chip(&STM32F030C8);
    let core = &f030.p.soc.core;
    assert_eq!(core.system_memory.get(), crate::f0::flash::SYSMEM_BASE);
    assert!(core.option_read(crate::f0::flash::OPTIONS_BASE, 2).is_some());
    let f412 = crate::system::System::new_chip(&STM32F412RE);
    assert_eq!(f412.p.soc.core.option_read(crate::f0::flash::OPTIONS_BASE, 2), None);
}
