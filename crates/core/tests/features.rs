//! What each Cargo feature brings in. `tools/test-features.sh` runs this in
//! every configuration that is promised.

use cortexsim_core::chip;

/// The shared ST layer comes with the ST families and with nothing else: a
/// build of `rtl8762c` or `stm32f1` alone has none of it.
#[test]
fn st_comes_with_the_st_families_only() {
    let an_st_family = cfg!(any(feature = "stm32f4", feature = "stm32f0", feature = "gd32f30x"));
    assert_eq!(cfg!(feature = "st"), an_st_family);
}

#[test]
fn a_part_is_there_with_its_family() {
    let parts = [
        ("STM32F412RE", cfg!(feature = "stm32f4")),
        ("STM32F030C8", cfg!(feature = "stm32f0")),
        ("GD32F303RC", cfg!(feature = "gd32f30x")),
        ("GD32F303RE", cfg!(feature = "gd32f30x")),
        ("RTL8762CMF", cfg!(feature = "rtl8762c")),
    ];
    for (name, there) in parts {
        assert_eq!(chip::part(name).is_some(), there, "{name}");
    }
}

/// Each layer is left out as a whole module.
#[test]
fn the_layers_are_gated_where_they_are_declared() {
    let root = include_str!("../src/lib.rs");
    for (module, feature) in
        [("st", "st"), ("f4", "stm32f4"), ("f0", "stm32f0"), ("gd32f30x", "gd32f30x"), ("rtl8762c", "rtl8762c"), ("native", "stm32f1")]
    {
        let gated = format!("#[cfg(feature = \"{feature}\")]\npub mod {module};");
        assert!(root.contains(&gated), "{module} is not behind {feature}");
    }
}
