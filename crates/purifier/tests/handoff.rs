//! sim/renode/tests/handoff.robot: starting from the state the stock
//! bootloader leaves behind.

mod common;
use common::*;

const SIM: &str = "PEMU_APP3H_SIM_ELF";
const DEMAND_HZ: u32 = 1000;
/// Interrupt line 5 (RCC): no handler in this firmware, never enabled by
/// it; it stands for any line a previous stage left enabled.
const UNUSED_LINE: u32 = 0x0000_0020;
const DMA_LINES: [u16; 4] = [15, 57, 58, 70];

fn unused_line_should_be_disabled(s: &Sim) {
    assert_eq!(s.read32(0xE000_E100) & UNUSED_LINE, 0, "handoff: a left-over interrupt line is still enabled");
}

#[test]
fn firmware_starts_normally_from_the_stock_hand_off_state() {
    let Some(mut s) = prepare(SIM) else { return };
    s.preset_stock_handoff();
    s.run_ms(1);
    s.write32(0xE000_E200, UNUSED_LINE);
    s.wait_for_clock(DEMAND_HZ, 3000).expect("handoff: fan did not start");
    s.run_ms(300);
    assert_eq!(s.clock(), DEMAND_HZ, "handoff: fan did not keep running");
    unused_line_should_be_disabled(&s);
}

#[test]
fn a_request_arriving_around_the_hand_off_never_reaches_a_run_time_handler() {
    let Some(mut s) = prepare(SIM) else { return };
    s.preset_stock_handoff();
    s.install_loader_epilogue();
    s.step();
    s.step();
    s.irq_line(5, true);
    for l in DMA_LINES {
        s.irq_line(l, true);
    }
    // Renode: "cpu Step 4" covers the exception entry, the stub's two
    // instructions and one loader instruction. Here an exception entry is
    // part of the step that precedes it, so the same point is reached in
    // three steps: one loader instruction (the entry follows it) and the
    // stub's two.
    for _ in 0..3 {
        s.step();
    }
    assert_eq!(s.b.mcu.cpu.regs.primask, 1, "handoff: the start-up table did not mask interrupts");
    assert_eq!(s.b.mcu.cpu.ipsr & 0x1FF, 0, "handoff: still inside an exception handler");
    // On the device the clean-up's peripheral reset removes the DMA
    // requests; here the test drives the lines. Line 5 stays asserted.
    for l in DMA_LINES {
        s.irq_line(l, false);
    }
    s.wait_for_clock(DEMAND_HZ, 3000).expect("handoff: fan did not start after a request around the hand-off");
    s.run_ms(300);
    assert_eq!(s.clock(), DEMAND_HZ, "handoff: fan did not keep running");
    unused_line_should_be_disabled(&s);
}

#[test]
fn hand_off_preset_is_visible_before_the_first_instruction() {
    let Some(mut s) = prepare(SIM) else { return };
    s.preset_stock_handoff();
    assert_eq!(s.read32(0xE000_E100) & 0x0000_8020, 0x0000_8020, "handoff: preset interrupt enables not visible");
    assert_eq!(s.read32(0xE000_E104) & 0x0600_0000, 0x0600_0000, "handoff: preset interrupt enables not visible");
}
