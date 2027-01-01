//! The layers name nothing above or beside them. `soc` holds what is neutral
//! to any chip vendor, and the types consumers use resolve from it; `st`
//! holds what the ST-lineage families share and names none of them; the
//! RTL8762C, not an ST part, names neither `st` nor an ST family.

#[cfg(feature = "stm32f4")]
use cortexsim_core::{f4, soc};
use std::path::Path;

/// What the sources of one layer must not say, comments aside.
struct Layer {
    /// Whether a `crate::` path may start with this name. A group
    /// (`crate::{..}`) or a glob has no name.
    allows: fn(&str) -> bool,
    /// Text that names something out of reach without `crate::`.
    forbids: &'static [&'static str],
    /// Names out of reach wherever they appear, as parts of longer words too.
    forbidden_names: &'static [&'static str],
}

/// The parts a chip description can name.
/// The shared models serve several families: none of their blocks, none of
/// the parts.
const FAMILY_BLOCKS_AND_PARTS: &[&str] = &[
    "Model::F4", "Model::F0", "Model::Gd", "Model::Rtl",
    "STM32F412RE", "STM32F030C8", "GD32F303RC", "GD32F303RE", "RTL8762CMF",
];
const FAMILIES: [&str; 4] = ["f4", "f0", "gd32f30x", "rtl8762c"];

/// `super::super` climbs out of the layer, and `sys.p` reaches the
/// peripherals.
const SOC: Layer = Layer {
    allows: |name| name == "soc",
    forbids: &["super::super", "sys.p", ".f4", ".f0", ".gd", ".rtl"],
    forbidden_names: &[],
};

/// The shared models are told which family they serve only through what
/// `st` itself declares.
const ST: Layer = Layer {
    allows: |name| matches!(name, "soc" | "st" | "system" | "chip" | "peripherals"),
    forbids: &["super::super", ".f4", ".f0", ".gd", ".rtl", "Family"],
    forbidden_names: FAMILY_BLOCKS_AND_PARTS,
};

const RTL: Layer = Layer {
    allows: |name| !matches!(name, "" | "st" | "f4" | "f0" | "gd32f30x"),
    forbids: &["super::super", ".st", ".f4", ".f0", ".gd"],
    forbidden_names: &[],
};

/// `root`: the line is from the layer's `mod.rs`, where `super::` names the
/// crate itself.
fn violations(layer: &Layer, line: &str, root: bool) -> Vec<String> {
    let ident = |c: char| c.is_ascii_alphanumeric() || c == '_';
    let code = line.split("//").next().unwrap();
    let mut found = Vec::new();
    for prefix in ["crate::", "super::"] {
        for (at, _) in code.match_indices(prefix) {
            let rest = &code[at + prefix.len()..];
            let name: String = rest.chars().take_while(|&c| ident(c)).collect();
            let checked = match prefix {
                "crate::" => true,
                // Elsewhere `super::` is a sibling, unless it is a family.
                _ => root && (!name.is_empty() && name != "super" || rest.starts_with('{')) || FAMILIES.contains(&name.as_str()),
            };
            if checked && !(layer.allows)(&name) {
                found.push(format!("{prefix}{name}"));
            }
        }
    }
    for &word in layer.forbids {
        // Whole words only: `sys.ps` is not `sys.p`.
        if code.match_indices(word).any(|(at, m)| !code[at + m.len()..].starts_with(ident)) {
            found.push(word.into());
        }
    }
    found.extend(layer.forbidden_names.iter().filter(|name| code.contains(*name)).map(|name| name.to_string()));
    found
}

fn scan(layer: &Layer, dir: &Path, root: bool, found: &mut Vec<String>, files: &mut usize) {
    for entry in std::fs::read_dir(dir).expect("layer sources") {
        let path = entry.expect("entry").path();
        if path.is_dir() {
            scan(layer, &path, false, found, files);
            continue;
        }
        *files += 1;
        let text = std::fs::read_to_string(&path).expect("source");
        let root = root && path.file_name().is_some_and(|n| n == "mod.rs");
        for (n, line) in text.lines().enumerate() {
            found.extend(violations(layer, line, root).iter().map(|v| format!("{}:{}: {v}", path.display(), n + 1)));
        }
    }
}

fn check(layer: &Layer, module: &str) {
    let mut found = Vec::new();
    let mut files = 0;
    scan(layer, &Path::new(env!("CARGO_MANIFEST_DIR")).join("src").join(module), true, &mut found, &mut files);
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
    let see = |layer: &Layer, line: &str| violations(layer, line, false);
    assert_eq!(see(&SOC, "use crate::chip::ChipDesc;"), ["crate::chip"]);
    assert_eq!(see(&SOC, "fn f(m: crate::chip::Model) {}"), ["crate::chip"]);
    assert_eq!(see(&SOC, "use crate::{soc, f4};"), ["crate::"]);
    assert_eq!(see(&SOC, "use super::super::f4;"), ["super::f4", "super::super"]);
    assert_eq!(see(&SOC, "sys.p.nvic.borrow_mut();"), ["sys.p"]);
    assert!(see(&SOC, "use crate::soc::pin::Wave; use super::Context;").is_empty());
    assert_eq!(see(&SOC, "use crate::system::System;"), ["crate::system"]);
    assert!(see(&SOC, "sys.ps(cycle); sys.request_resched();").is_empty());
    assert!(see(&SOC, "/// See `crate::f4` and `sys.p`.").is_empty());

    assert_eq!(see(&ST, "use crate::f4::Clocks;"), ["crate::f4"]);
    assert_eq!(see(&ST, "if sys.p.f0.on {}"), [".f0"]);
    assert_eq!(see(&ST, "c.family == Family::Stm32F0"), ["Family"]);
    assert!(see(&ST, "sys.p.service_model(sys, name); use crate::chip::TimPin;").is_empty());
}

#[test]
fn the_scanner_sees_a_family_named_from_inside_a_layer() {
    // From `mod.rs`, one `super` already leaves the layer.
    for layer in [&SOC, &ST, &RTL] {
        assert_eq!(violations(layer, "use super::f4;", true), ["super::f4"]);
        assert_eq!(violations(layer, "use super::f4::F4Hub;", false), ["super::f4"]);
    }
    assert_eq!(violations(&SOC, "use super::chip::ChipDesc;", true), ["super::chip"]);
    assert_eq!(violations(&SOC, "use super::{chip, system};", true), ["super::"]);
    assert!(violations(&ST, "use super::signals::HwEvent;", false).is_empty());
    // A family's state through any receiver.
    assert_eq!(violations(&ST, "self.f4.flash_pg.get()", false), [".f4"]);
    assert_eq!(violations(&RTL, "ps.f4.flash_pg.get()", false), [".f4"]);
    assert_eq!(violations(&RTL, "sys.p.st.ports.borrow();", false), [".st"]);
    assert_eq!(violations(&RTL, "use crate::st::PortState;", false), ["crate::st"]);
    assert!(violations(&RTL, "use crate::chip::Family; st.cpu_hz; self.state", false).is_empty());
    // The shared models name no family's block and no part.
    assert_eq!(violations(&ST, "Model::F4Rcc => {}", false), ["Model::F4"]);
    assert_eq!(violations(&ST, "use crate::chip::Model; Model::F0(k)", false), ["Model::F0"]);
    assert_eq!(violations(&ST, "let c = &crate::chip::STM32F412RE;", false), ["STM32F412RE"]);
    assert_eq!(violations(&ST, "use crate::chip::{GD32F303RE};", false), ["GD32F303RE"]);
}

/// The crate's paths in `text` that do not start with `soc` or `board`.
fn outside_soc_and_board(text: &str) -> Vec<&str> {
    let mentions = text.lines().map(|l| l.split("//").next().unwrap()).filter(|l| l.contains("cortexsim_core"));
    let reach = |l: &&str| {
        l.split("cortexsim_core").skip(1).any(|rest| {
            let name = rest.strip_prefix("::").map(|r| r.split(|c: char| !c.is_ascii_alphanumeric() && c != '_').next());
            !matches!(name, Some(Some("soc" | "board")))
        })
    };
    mentions.filter(reach).collect()
}

/// A consumer can write a memory-mapped model without a family or `System`.
#[test]
fn a_mapped_model_needs_only_soc_and_board() {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/mmio.rs");
    let text = std::fs::read_to_string(path).expect("the test of a mapped model");
    assert!(text.contains("impl Mmio for"));
    assert_eq!(outside_soc_and_board(&text), Vec::<&str>::new());
    assert!(!text.contains("System;") && !text.contains("system::"));
    for line in ["use cortexsim_core::Mcu;", "use cortexsim_core::{soc, f4};", "use cortexsim_core as core;", "cortexsim_core::chip::X"] {
        assert_eq!(outside_soc_and_board(line), [line]);
    }
}

/// Compiles only while the old path and the `soc` path are the same type.
#[cfg(feature = "stm32f4")]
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
#[cfg(feature = "stm32f4")]
#[test]
fn old_paths_name_the_st_types() {
    let _: Option<f4::signals::HwEvent> = None::<cortexsim_core::st::signals::HwEvent>;
}
