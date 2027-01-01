//! `cortexsim-run` boots probe firmware. Its decoding of a defmt log is not
//! tested: no probe has a defmt table.

mod common;

use std::path::Path;
use std::process::{Command, Output};

/// `cortexsim-run ARGS... ELF`.
fn run(args: &[&str], elf: &Path) -> Output {
    Command::new(env!("CARGO_BIN_EXE_cortexsim-run")).args(args).arg(elf).output().expect("the runner")
}

/// What a run that ended well printed.
fn printed(args: &[&str], elf: &Path) -> String {
    let out = run(args, elf);
    assert!(out.status.success(), "{}", String::from_utf8_lossy(&out.stderr));
    String::from_utf8(out.stdout).unwrap()
}

#[test]
fn the_runner_boots_a_firmware_from_its_elf() {
    let p = common::probe();
    let text = printed(&["--chip", "stm32f412re", "--ms", "5"], p);
    for line in ["stop: Reached\n", "instructions: ", "time: 5.000 ms simulated, ", "uart 1: 1 bytes\n"] {
        assert!(text.contains(line), "{line:?} is not in\n{text}");
    }
    let out = run(&["--chip", "none such"], p);
    assert!(!out.status.success());
    assert!(String::from_utf8_lossy(&out.stderr).contains("STM32F412RE"), "the chips are listed");
}

#[test]
fn a_reset_the_firmware_asks_for_ends_the_run() {
    // The F030's probe prints, then lets its independent watchdog expire.
    let text = printed(&["--chip", "stm32f030c8", "--ms", "3000"], common::probe_f030());
    for line in ["stop: ResetRequest(\"IWDG\")\n", "uart 1: 16 bytes\n"] {
        assert!(text.contains(line), "{line:?} is not in\n{text}");
    }
    let simulated: f64 = text.split_once("time: ").and_then(|(_, t)| t.split_once(" ms simulated")).expect("the time").0.parse().unwrap();
    assert!(simulated < 3000.0, "the run went on after the reset:\n{text}");
}

#[test]
fn an_elf_outside_the_chips_memory_is_refused() {
    let out = run(&["--chip", "rtl8762cmf"], common::probe());
    assert!(!out.status.success());
    assert!(out.stdout.is_empty(), "nothing ran");
    let error = String::from_utf8_lossy(&out.stderr);
    assert!(error.contains(" bytes at 0x08000000 are outside the memory of the RTL8762CMF"), "{error}");
}

#[test]
fn log_uart_takes_a_number_and_prints_no_log_without_a_defmt_table() {
    let text = printed(&["--chip", "stm32f412re", "--ms", "5", "--log-uart", "1"], common::probe());
    assert!(text.contains("uart 1: 1 bytes\n") && !text.contains("defmt:"), "{text}");
    let out = run(&["--chip", "stm32f412re", "--log-uart", "one"], common::probe());
    assert!(!out.status.success());
    assert!(String::from_utf8_lossy(&out.stderr).contains("\"one\" is not a number"));
}
