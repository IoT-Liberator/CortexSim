//! The probe firmware of `probes/`, built for the tests.

use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::OnceLock;

pub fn root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

/// Build the probe. A missing target fails the test: one that returned
/// early would be reported as passed.
fn build(name: &str, target: &str) -> PathBuf {
    let rustc = std::env::var("RUSTC").unwrap_or_else(|_| "rustc".into());
    let lib = Command::new(rustc).args(["--print", "target-libdir", "--target", target]).output().expect("rustc runs");
    assert!(
        lib.status.success() && Path::new(String::from_utf8_lossy(&lib.stdout).trim()).is_dir(),
        "target {target} is not installed, the probe cannot be built: rustup target add {target}"
    );
    let out = root().join("target/probes").join(name);
    let s = Command::new(env!("CARGO"))
        .current_dir(root().join("probes").join(name))
        .args(["build", "--release", "--offline", "-j2", "--target", target])
        .env("CARGO_TARGET_DIR", &out)
        .env_remove("RUSTFLAGS")
        .env_remove("CARGO_ENCODED_RUSTFLAGS")
        .output()
        .expect("cargo runs");
    assert!(s.status.success(), "probe build failed:\n{}", String::from_utf8_lossy(&s.stderr));
    out.join(target).join("release").join(format!("probe-{name}")).canonicalize().unwrap()
}
/// `probes/cosim`, for the STM32F412RE.
pub fn probe() -> &'static Path {
    static P: OnceLock<PathBuf> = OnceLock::new();
    P.get_or_init(|| build("cosim", "thumbv7em-none-eabihf"))
}

/// `probes/stm32f030`, for the STM32F030C8.
#[allow(dead_code)] // Not every test program wants every probe.
pub fn probe_f030() -> &'static Path {
    static P: OnceLock<PathBuf> = OnceLock::new();
    P.get_or_init(|| build("stm32f030", "thumbv6m-none-eabi"))
}

