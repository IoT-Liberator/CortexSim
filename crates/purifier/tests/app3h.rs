//! Acceptance scenario for app-3h on the AC-M6-B01 board: the MCU boots,
//! introduces itself on the MIIO link and polls with get_down, with no
//! unmapped or unmodelled access, and two runs leave identical traces.
//!
//! The firmware is not part of this repository. Point the tests at builds
//! of the firmware repository with
//!   PEMU_APP3H_ELF=.../thumbv7em-none-eabihf/release/app-3h
//!   PEMU_APP3H_SIM_ELF=.../sim/thumbv7em-none-eabihf/release/app-3h
//! A test whose variable is unset is skipped with a note, or fails when
//! `PEMU_REQUIRE_INPUTS` is `1`.

mod common;

use cortexsim_core::mcu::Stop;
use cortexsim_purifier::board::{Board, Options, Trace};

fn elf(var: &str) -> Option<Vec<u8>> {
    match std::env::var(var) {
        Ok(p) => Some(std::fs::read(&p).unwrap_or_else(|e| panic!("{var}={p}: {e}"))),
        Err(_) => {
            common::missing_input(&format!("{var} is not set"));
            None
        }
    }
}

fn boot_and_poll(bytes: &[u8], ms: u64) -> (Board, Trace) {
    let mut b = Board::new(bytes, Options::default()).expect("board");
    let stop = b.run_ms(ms);
    assert_eq!(stop, Stop::Reached, "run stopped early: {stop:?} at {}", b.describe(b.mcu.cpu.regs.r[15] & !1));
    let errors = b.mcu.sys.strict.errors.borrow().clone();
    assert!(errors.is_empty(), "unmapped/unmodelled accesses: {errors:?}");
    let model = b.host.first("model ").expect("no model line");
    assert_eq!(model.1, "model zhimi.airpurifier.mb3");
    assert!(b.host.first("mcu_version ").is_some(), "no mcu_version line");
    let poll = b.host.first("get_down").expect("no get_down poll");
    assert!(poll.0 <= 4000, "first get_down only at {} ms", poll.0);
    assert!(b.host.polls >= 5, "only {} polls answered", b.host.polls);
    let t = b.trace;
    (b, t)
}

#[test]
fn hardware_build_boots_and_polls_deterministically() {
    let Some(bytes) = elf("PEMU_APP3H_ELF") else { return };
    let (_, a) = boot_and_poll(&bytes, 5000);
    let (_, b) = boot_and_poll(&bytes, 5000);
    assert_eq!(a, b, "two runs of the same scenario diverged");
}

#[test]
fn sim_build_boots_and_polls() {
    let Some(bytes) = elf("PEMU_APP3H_SIM_ELF") else { return };
    let (b, _) = boot_and_poll(&bytes, 5000);
    assert!(!b.serial[2].is_empty(), "the sim build logs on USART2");
}
