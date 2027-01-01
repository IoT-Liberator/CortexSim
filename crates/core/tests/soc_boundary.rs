//! The layers name nothing above or beside them. `soc` holds what is neutral
//! to any chip vendor, and the types consumers use resolve from it; `st`
//! holds what the ST-lineage families share and names none of them; the
//! RTL8762C, not an ST part, names neither `st` nor an ST family.

use cortexsim_core::{f4, soc};
use std::path::Path;

/// What the sources of one layer must not say.
struct Layer {
    /// Whether a `crate::` path may start with this name. A group
    /// (`crate::{..}`) or a glob has no name.
    allows: fn(&str) -> bool,
    /// Text that names something out of reach without `crate::`.
    forbids: &'static [&'static str],
}

/// `system` is the one known exception: the device traits take
/// `system::System` until the board and host interface replaces it.
/// `super::super` climbs out of the layer, and `sys.p` reaches the
/// peripherals.
const SOC: Layer = Layer {
    allows: |name| matches!(name, "soc" | "system"),
    forbids: &["super::super", "sys.p"],
};

/// The shared models are told which family they serve only through what
/// `st` itself declares.
const ST: Layer = Layer {
    allows: |name| matches!(name, "soc" | "st" | "system" | "chip" | "peripherals"),
    forbids: &["super::super", "p.f4", "p.f0", "p.gd", "p.rtl", "Family"],
};

const RTL: Layer = Layer {
    allows: |name| !matches!(name, "" | "st" | "f4" | "f0" | "gd32f30x"),
    forbids: &["super::super", "p.st", "p.f4", "p.f0", "p.gd"],
};

fn violations(layer: &Layer, line: &str) -> Vec<String> {
    let ident = |c: char| c.is_ascii_alphanumeric() || c == '_';
    let mut found = Vec::new();
    for (at, _) in line.match_indices("crate::") {
        let rest = &line[at + "crate::".len()..];
        let name: String = rest.chars().take_while(|&c| ident(c)).collect();
        if !(layer.allows)(&name) {
            found.push(format!("crate::{name}"));
        }
    }
    for &word in layer.forbids {
        // Whole words only: `sys.ps` is not `sys.p`.
        if line.match_indices(word).any(|(at, m)| !line[at + m.len()..].starts_with(ident)) {
            found.push(word.into());
        }
    }
    found
}

fn scan(layer: &Layer, dir: &Path, found: &mut Vec<String>, files: &mut usize) {
    for entry in std::fs::read_dir(dir).expect("layer sources") {
        let path = entry.expect("entry").path();
        if path.is_dir() {
            scan(layer, &path, found, files);
            continue;
        }
        *files += 1;
        let text = std::fs::read_to_string(&path).expect("source");
        for (n, line) in text.lines().enumerate() {
            found.extend(violations(layer, line).iter().map(|v| format!("{}:{}: {v}", path.display(), n + 1)));
        }
    }
}

fn check(layer: &Layer, module: &str) {
    let mut found = Vec::new();
    let mut files = 0;
    scan(layer, &Path::new(env!("CARGO_MANIFEST_DIR")).join("src").join(module), &mut found, &mut files);
    assert!(files > 0);
    assert!(found.is_empty(), "{module} names what it must not:\n{}", found.join("\n"));
}

#[test]
fn soc_names_nothing_above_it() {
    check(&SOC, "soc");
}

#[test]
fn st_names_no_family() {
    check(&ST, "st");
}

#[test]
fn rtl8762c_names_nothing_of_st() {
    check(&RTL, "rtl8762c");
}

#[test]
fn the_scanner_sees_what_a_layer_must_not_say() {
    assert_eq!(violations(&SOC, "use crate::chip::ChipDesc;"), ["crate::chip"]);
    assert_eq!(violations(&SOC, "fn f(m: crate::chip::Model) {}"), ["crate::chip"]);
    assert_eq!(violations(&SOC, "use crate::{soc, f4};"), ["crate::"]);
    assert_eq!(violations(&SOC, "use super::super::f4;"), ["super::super"]);
    assert_eq!(violations(&SOC, "sys.p.nvic.borrow_mut();"), ["sys.p"]);
    assert!(violations(&SOC, "use crate::soc::pin::Wave; use crate::system::System;").is_empty());
    assert!(violations(&SOC, "sys.ps(cycle); sys.request_resched();").is_empty());

    assert_eq!(violations(&ST, "use crate::f4::Clocks;"), ["crate::f4"]);
    assert_eq!(violations(&ST, "if sys.p.f0.on {}"), ["p.f0"]);
    assert_eq!(violations(&ST, "c.family == Family::Stm32F0"), ["Family"]);
    assert!(violations(&ST, "sys.p.f4_service(sys, name); use crate::chip::TimPin;").is_empty());

    assert_eq!(violations(&RTL, "use crate::st::PortState;"), ["crate::st"]);
    assert_eq!(violations(&RTL, "sys.p.st.ports.borrow();"), ["p.st"]);
    assert!(violations(&RTL, "use crate::chip::Family; sys.p.rtl.on;").is_empty());
}

/// Compiles only while the old path and the `soc` path are the same type.
#[test]
fn old_paths_name_the_soc_types() {
    let _: Option<f4::UartByte> = None::<soc::UartByte>;
    let _: Option<f4::PinEvent> = None::<soc::PinEvent>;
    let _: Option<f4::Wave> = None::<soc::Wave>;
    let _: Option<f4::WaveEvent> = None::<soc::WaveEvent>;
    let _: Option<f4::I2cRef> = None::<soc::I2cRef>;
    let _: Option<f4::SpiRef> = None::<soc::SpiRef>;
    let _: Option<f4::I2cError> = None::<soc::I2cError>;
    let _: Option<f4::I2cFault> = None::<soc::I2cFault>;
    let _: Option<f4::dma::Beat> = None::<soc::dma::Beat>;
    let _: Option<f4::dma::FifoOp> = None::<soc::dma::FifoOp>;
    let _: Option<f4::dma::Step> = None::<soc::dma::Step>;
    let _: Option<f4::signals::Edge> = None::<soc::signals::Edge>;
    fn i2c<T: f4::I2cDevice + ?Sized>() {}
    fn spi<T: f4::SpiDevice + ?Sized>() {}
    i2c::<dyn soc::I2cDevice>();
    spi::<dyn soc::SpiDevice>();
}

/// The same for what moved to `st`.
#[test]
fn old_paths_name_the_st_types() {
    let _: Option<f4::signals::HwEvent> = None::<cortexsim_core::st::signals::HwEvent>;
}
