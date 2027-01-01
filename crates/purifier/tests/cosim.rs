//! The purifier boards behind `purifier-cosim`: on the wire, then through
//! the Python client (docs/COSIM.md). The protocol itself is tested in
//! `crates/runner/tests/cosim.rs`. The probe firmware is built here from
//! `probes/cosim`; without its target the tests that need it are skipped, or
//! fail when `PEMU_REQUIRE_INPUTS` is `1`.

mod common;

use std::io::Write;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::sync::OnceLock;

const SERVER: &str = env!("CARGO_BIN_EXE_purifier-cosim");
const TARGET: &str = "thumbv7em-none-eabihf";

fn root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

/// Build the probe; None when the target is not installed (see `missing_input`).
fn build() -> Option<PathBuf> {
    let rustc = std::env::var("RUSTC").unwrap_or_else(|_| "rustc".into());
    let lib = Command::new(rustc).args(["--print", "target-libdir", "--target", TARGET]).output().ok()?;
    if !lib.status.success() || !Path::new(String::from_utf8_lossy(&lib.stdout).trim()).is_dir() {
        common::missing_input(&format!("target {TARGET} is not installed (rustup target add {TARGET})"));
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
fn probe() -> Option<&'static Path> {
    static P: OnceLock<Option<PathBuf>> = OnceLock::new();
    P.get_or_init(build).as_deref()
}

/// The whole conversation: every line sent at once, the replies, and
/// whether the server ended well.
fn talk(lines: &[&str]) -> (Vec<String>, bool) {
    let mut p = Command::new(SERVER).stdin(Stdio::piped()).stdout(Stdio::piped()).spawn().expect("the server");
    let mut input = p.stdin.take().unwrap();
    let text = lines.join("\n") + "\n";
    let w = std::thread::spawn(move || input.write_all(text.as_bytes()));
    let out = p.wait_with_output().unwrap();
    // The server may have ended (`quit`) before the last line.
    let _ = w.join().unwrap();
    (String::from_utf8(out.stdout).unwrap().lines().map(String::from).collect(), out.status.success())
}

#[test]
fn the_same_requests_get_the_same_replies() {
    let Some(p) = probe() else { return };
    let open = format!(r#"{{"op":"open","board":"3h","image":[{{"elf":"{}"}}]}}"#, p.display());
    let script = [
        open.as_str(),
        r#"{"op":"run","ms":1}"#,
        r#"{"op":"send","uart":1,"hex":"614c46"}"#,
        r#"{"op":"run","ms":20}"#,
        r#"{"op":"power_cut"}"#,
        r#"{"op":"send","uart":1,"hex":"5250","at_ns":25000000}"#,
        r#"{"op":"run","ms":10}"#,
        r#"{"op":"read","addr":"0x08010000","len":64}"#,
        r#"{"op":"get"}"#,
        r#"{"op":"status"}"#,
    ];
    let (first, ok) = talk(&script);
    assert!(ok);
    assert_eq!(first.len(), script.len());
    assert!(first.iter().all(|r| r.starts_with(r#"{"ok":true"#)), "{first:#?}");
    assert!(first[1].starts_with(r#"{"ok":true,"now_ns":1000000,"uart":{"1":{"hex":"43","ns":["#), "{}", first[1]);
    assert_eq!(talk(&script).0, first);
}

/// A filter goes in with its seconds of use, and `get` shows them and the outputs.
#[test]
fn a_filter_and_the_outputs() {
    // A vector table and a core that spins.
    let open = r#"{"op":"open","board":"vb4","image":[{"hex":"0010002009800008fee7fee7","at":"0x08008000"}],"start":"0x08008000"}"#;
    let (r, ok) = talk(&[
        open,
        r#"{"op":"set","name":"filter_used_s","value":7}"#,
        r#"{"op":"get"}"#,
        r#"{"op":"set","name":"filter_tag","value":1}"#,
        r#"{"op":"set","name":"filter_used_s","value":3600}"#,
        r#"{"op":"get"}"#,
        r#"{"op":"set","name":"filter_tag","value":0}"#,
        r#"{"op":"get"}"#,
    ]);
    assert!(ok);
    assert!(r[0].starts_with(r#"{"ok":true"#) && r[0].contains(r#""filter_tag","filter_used_s""#), "{}", r[0]);
    assert!(r[1].starts_with(r#"{"ok":false,"error":{"kind":"request""#), "{}", r[1]);
    assert!(!r[2].contains("filter_used_s") && r[2].contains(r#""ionizer":0"#), "{}", r[2]);
    assert!(r[5].contains(r#""filter_used_s":3600"#), "{}", r[5]);
    assert!(!r[7].contains("filter_used_s"), "{}", r[7]);
}

fn python(test: &str, envs: &[(&str, &Path)]) {
    let mut c = Command::new("python3");
    c.current_dir(root().join("tools")).args(["-B", "-m", "unittest", "-v", test]).env("CORTEXSIM_COSIM", SERVER);
    c.envs(envs.iter().copied());
    let out = c.output().expect("python3 runs (the client and its tests need it)");
    let text = String::from_utf8_lossy(&out.stdout).into_owned() + &String::from_utf8_lossy(&out.stderr);
    eprintln!("{text}");
    assert!(out.status.success(), "{test} failed:\n{text}");
}

#[test]
fn the_python_client() {
    let Some(p) = probe() else { return };
    python("test_purifier_cosim", &[("CORTEXSIM_COSIM_PROBE", p)]);
}

/// Needs the inputs e2e_update.rs names; without them the Python side would
/// skip and this test would pass having run nothing, so it fails instead.
#[test]
#[ignore = "needs PEMU_E2E_*"]
fn the_3h_update_through_the_python_client() {
    for name in ["PEMU_E2E_STANDIN_DIR", "PEMU_E2E_APP_SLOT", "PEMU_E2E_APP_KEY", "PEMU_E2E_HOST"] {
        assert!(std::env::var_os(name).is_some_and(|v| !v.is_empty()), "{name} is not set");
    }
    python("test_cosim_update", &[]);
}
