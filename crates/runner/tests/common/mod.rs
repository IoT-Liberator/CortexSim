//! The probe firmware of `probes/cosim`, built for the tests.

use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::OnceLock;

const TARGET: &str = "thumbv7em-none-eabihf";

pub fn root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

/// Build the probe; None (with a message) when the target is not installed.
fn build() -> Option<PathBuf> {
    let rustc = std::env::var("RUSTC").unwrap_or_else(|_| "rustc".into());
    let lib = Command::new(rustc).args(["--print", "target-libdir", "--target", TARGET]).output().ok()?;
    if !lib.status.success() || !Path::new(String::from_utf8_lossy(&lib.stdout).trim()).is_dir() {
        eprintln!("SKIPPED: target {TARGET} is not installed (rustup target add {TARGET})");
        return None;
    }
    let out = root().join("target/probes/cosim");
    let s = Command::new(env!("CARGO"))
        .current_dir(root().join("probes/cosim"))
        .args(["build", "--release", "--offline", "-j2", "--target", TARGET])
        .env("CARGO_TARGET_DIR", &out)
        .env_remove("RUSTFLAGS")
        .env_remove("CARGO_ENCODED_RUSTFLAGS")
        .output()
        .expect("cargo runs");
    assert!(s.status.success(), "probe build failed:\n{}", String::from_utf8_lossy(&s.stderr));
    Some(out.join(TARGET).join("release/probe-cosim").canonicalize().unwrap())
}
pub fn probe() -> Option<&'static Path> {
    static P: OnceLock<Option<PathBuf>> = OnceLock::new();
    P.get_or_init(build).as_deref()
}

