//! `cortexsim-run` boots a probe firmware.

mod common;

use std::process::Command;

#[test]
fn the_runner_boots_a_firmware_from_its_elf() {
    let Some(p) = common::probe() else { return };
    let run = |args: &[&str]| Command::new(env!("CARGO_BIN_EXE_cortexsim-run")).args(args).arg(p).output().expect("the runner");
    let out = run(&["--chip", "stm32f412re", "--ms", "5"]);
    let text = String::from_utf8_lossy(&out.stdout);
    assert!(out.status.success(), "{}", String::from_utf8_lossy(&out.stderr));
    for line in ["stop: Reached\n", "instructions: ", "time: 5.000 ms simulated, ", "uart 1: 1 bytes\n"] {
        assert!(text.contains(line), "{line:?} is not in\n{text}");
    }
    let out = run(&["--chip", "none such"]);
    assert!(!out.status.success());
    assert!(String::from_utf8_lossy(&out.stderr).contains("STM32F412RE"), "the chips are listed");
}
