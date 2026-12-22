//! sim/renode/tests/bootattempt.robot: the boot-attempt record in the
//! last SRAM words and the hand-back to the loader after three unhealthy
//! starts.
//!
//! The robot prepares the link machine but answers only inside "Host
//! Run"; its "Run Ms" steps run with nobody answering. Here the machine
//! starts without a host, and "Host Comes Up" starts it.

mod common;
use common::*;

const SIM: &str = "PEMU_APP3H_SIM_ELF";
const DEMAND_HZ: u32 = 1000;
// RECORD_ADDR, MAGIC and LIMIT from mcu/boards/board-3h/src/boot_attempt.rs.
const RECORD: u32 = 0x2003_FFF0;
const ZERO: u32 = 0xB07A_00FF;
const ONE: u32 = 0xB07A_01FE;
const TWO: u32 = 0xB07A_02FD;
const THREE: u32 = 0xB07A_03FC;

fn record_should_be(s: &Sim, word: u32) {
    assert_eq!(s.read32(RECORD), word, "bootattempt: wrong record word");
}

fn wait_for_healthy_record(s: &mut Sim) {
    for _ in (0..5000).step_by(50) {
        if s.read32(RECORD) == ZERO {
            return;
        }
        s.host_run(50);
    }
    panic!("bootattempt: healthy mark missing");
}

fn loader_pc_should_be_stopped(s: &Sim) {
    assert_eq!(s.pc(), 0x0800_010C, "bootattempt: loader did not regain control");
}

/// The ESP32 starts answering from now on.
fn host_comes_up(s: &mut Sim) {
    s.host_start();
    let now = s.host_now();
    s.host_wait_line("get_down", 4000, Some(now)).unwrap();
}

#[test]
fn a_fresh_start_counts_one_attempt_and_marks_it_healthy() {
    let Some(mut s) = prepare(SIM) else { return };
    s.run_ms(500);
    record_should_be(&s, ONE);
    s.run_ms(2000);
    record_should_be(&s, ONE);
    // Supervisor progress alone is not enough: the host has not answered yet.
    s.run_ms(2000);
    record_should_be(&s, ONE);
    host_comes_up(&mut s);
    wait_for_healthy_record(&mut s);
    s.wait_for_clock(DEMAND_HZ, 3000).expect("bootattempt: fan did not start");
}

#[test]
fn an_earlier_unhealthy_attempt_is_counted() {
    let Some(mut s) = prepare(SIM) else { return };
    s.write32(RECORD, TWO);
    s.run_ms(500);
    record_should_be(&s, THREE);
    host_comes_up(&mut s);
    wait_for_healthy_record(&mut s);
}

/// healthy.rs HOST_ANSWER_BOUND (60 s): no MIIO exchange, so the attempt
/// is never cleared and the MCU stops the fan and resets.
#[test]
fn without_an_answer_from_the_host_the_boot_stays_counted_and_resets() {
    let Some(mut s) = prepare(SIM) else { return };
    s.run_ms(59_000);
    record_should_be(&s, ONE);
    s.run_ms(1500);
    record_should_be(&s, ONE);
    s.reset_should_have_been_requested("bootattempt: no reset without an answer from the host");
}

#[test]
fn a_damaged_record_is_a_fresh_start() {
    let Some(mut s) = prepare(SIM) else { return };
    s.write32(RECORD, 0xB07A_0300);
    s.run_ms(500);
    record_should_be(&s, ONE);
    s.wait_for_clock(DEMAND_HZ, 3000).expect("bootattempt: fan did not start");
}

#[test]
fn after_three_unhealthy_attempts_control_returns_to_the_loader() {
    let Some(mut s) = prepare(SIM) else { return };
    s.write32(RECORD, THREE);
    s.preset_stock_handoff();
    s.install_loader_epilogue();
    // The loader's SysTick handler: bx lr, at vector 15 of its table.
    s.b.mcu.load(&0x4770u16.to_le_bytes(), 0x0800_0120);
    s.b.mcu.load(&0x0800_0121u32.to_le_bytes(), 0x0800_003C);
    s.run_ms(200);
    loader_pc_should_be_stopped(&s);
    assert_eq!(s.read32(0xE000_ED08), 0x0800_0000);
    assert_eq!(s.read32(0xE000_E010) & 7, 7);
    assert_eq!(s.b.mcu.cpu.regs.primask, 0);
    assert_eq!(s.b.mcu.cpu.regs.r[13], 0x2000_1000);
    record_should_be(&s, ZERO);
    assert_eq!(s.clock(), 0);
    assert_eq!(s.read32(0x4001_100C) & 0x2000, 0x2000);
    s.run_ms(3500);
    record_should_be(&s, ZERO);
    loader_pc_should_be_stopped(&s);
}
