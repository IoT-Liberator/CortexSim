//! `soc` holds what is neutral to any chip vendor: its sources name nothing of
//! the layers above, and the types consumers use resolve from it.

use cortexsim_core::{f4, soc};
use std::path::Path;

/// The `crate::` paths a `soc` source may name. `system` is the one known
/// exception: the device traits take `system::System` until the board and
/// host interface replaces it.
const ALLOWED: [&str; 2] = ["soc", "system"];

/// What a `soc` source line must not say. Besides other `crate::` paths:
/// `super::super` climbs out of `soc`, and `sys.p` reaches the peripherals.
fn violations(line: &str) -> Vec<String> {
    let ident = |c: char| c.is_ascii_alphanumeric() || c == '_';
    let mut found = Vec::new();
    for (at, _) in line.match_indices("crate::") {
        let rest = &line[at + "crate::".len()..];
        let name: String = rest.chars().take_while(|&c| ident(c)).collect();
        // A group (`crate::{..}`) or a glob has no name: refused too.
        if !ALLOWED.contains(&name.as_str()) {
            found.push(format!("crate::{name}"));
        }
    }
    if line.contains("super::super") {
        found.push("super::super".into());
    }
    if line.match_indices("sys.p").any(|(at, m)| !line[at + m.len()..].starts_with(ident)) {
        found.push("sys.p".into());
    }
    found
}

fn scan(dir: &Path, found: &mut Vec<String>, files: &mut usize) {
    for entry in std::fs::read_dir(dir).expect("soc sources") {
        let path = entry.expect("entry").path();
        if path.is_dir() {
            scan(&path, found, files);
            continue;
        }
        *files += 1;
        let text = std::fs::read_to_string(&path).expect("source");
        for (n, line) in text.lines().enumerate() {
            found.extend(violations(line).iter().map(|v| format!("{}:{}: {v}", path.display(), n + 1)));
        }
    }
}

#[test]
fn soc_names_nothing_above_it() {
    let mut found = Vec::new();
    let mut files = 0;
    scan(&Path::new(env!("CARGO_MANIFEST_DIR")).join("src/soc"), &mut found, &mut files);
    assert!(files > 0);
    assert!(found.is_empty(), "soc depends upwards:\n{}", found.join("\n"));
}

#[test]
fn the_scanner_sees_what_soc_must_not_say() {
    assert_eq!(violations("use crate::chip::ChipDesc;"), ["crate::chip"]);
    assert_eq!(violations("fn f(m: crate::chip::Model) {}"), ["crate::chip"]);
    assert_eq!(violations("use crate::{soc, f4};"), ["crate::"]);
    assert_eq!(violations("use super::super::f4;"), ["super::super"]);
    assert_eq!(violations("sys.p.nvic.borrow_mut();"), ["sys.p"]);
    assert!(violations("use crate::soc::pin::Wave; use crate::system::System;").is_empty());
    assert!(violations("sys.ps(cycle); sys.request_resched();").is_empty());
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
