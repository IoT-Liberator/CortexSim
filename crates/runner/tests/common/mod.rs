//! The probe firmware of `probes/cosim`, built for the tests.

use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::OnceLock;

const TARGET: &str = "thumbv7em-none-eabihf";

pub fn root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

/// Build the probe. A missing target fails the test: one that returned
/// early would be reported as passed.
fn build() -> PathBuf {
    let rustc = std::env::var("RUSTC").unwrap_or_else(|_| "rustc".into());
    let lib = Command::new(rustc).args(["--print", "target-libdir", "--target", TARGET]).output().expect("rustc runs");
    assert!(
        lib.status.success() && Path::new(String::from_utf8_lossy(&lib.stdout).trim()).is_dir(),
        "target {TARGET} is not installed, the probe cannot be built: rustup target add {TARGET}"
    );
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
    out.join(TARGET).join("release/probe-cosim").canonicalize().unwrap()
}
pub fn probe() -> &'static Path {
    static P: OnceLock<PathBuf> = OnceLock::new();
    P.get_or_init(build)
}

