//! `soc` holds what is neutral to any chip vendor: its sources name no family,
//! no peripheral model and not the chip's family list, and the types consumers
//! use resolve from it.

use cortexsim_core::{f4, soc};
use std::path::Path;

const FORBIDDEN: [&str; 6] = ["f4", "f0", "gd32f30x", "rtl8762c", "peripherals", "Family"];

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
            let words = line.split(|c: char| !c.is_ascii_alphanumeric() && c != '_');
            for word in words.filter(|w| FORBIDDEN.contains(w) || FORBIDDEN.contains(&w.to_ascii_lowercase().as_str())) {
                found.push(format!("{}:{}: {word}", path.display(), n + 1));
            }
        }
    }
}

#[test]
fn soc_names_no_family() {
    let mut found = Vec::new();
    let mut files = 0;
    scan(&Path::new(env!("CARGO_MANIFEST_DIR")).join("src/soc"), &mut found, &mut files);
    assert!(files > 0);
    assert!(found.is_empty(), "soc depends upwards:\n{}", found.join("\n"));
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
