//! sim/renode/tests/smoke.robot: start from the slot, clocks, start-up pin
//! levels, the defmt greeting.

mod common;
use common::*;

const SIM: &str = "PEMU_APP3H_SIM_ELF";

#[test]
fn boots_from_the_primary_slot() {
    let Some(mut s) = prepare(SIM) else { return };
    assert_eq!(s.read32(0xE000_ED08), 0x0800_C200, "smoke: the simulator must start from the slot's vector table");
    s.run_ms(100);
    assert_eq!(s.read32(0xE000_ED08), 0x0800_C400, "smoke: the run-time vector table was not selected");
    // Renode reads 0 here: its flash starts zero-filled. The flash model
    // here starts erased, as the part does (RENODE_COMPARISON.md).
    assert_eq!(s.read32(0x0800_0000), 0xFFFF_FFFF, "smoke: the image wrote into the loader sectors");
}

#[test]
fn runs_from_the_pll_at_56_mhz() {
    let Some(mut s) = prepare(SIM) else { return };
    s.run_ms(100);
    let cfgr = s.read32(0x4002_3808);
    assert_eq!((cfgr >> 2) & 3, 2, "smoke: system clock is not the PLL");
    assert_eq!((cfgr >> 4) & 0xF, 0, "smoke: AHB is divided");
    assert_eq!((cfgr >> 10) & 7, 4, "smoke: APB1 is not divided by 2");
    assert_eq!((cfgr >> 13) & 7, 0, "smoke: APB2 is divided");
    let pll = s.read32(0x4002_3804);
    assert_eq!(pll & 0x0F43_7FFF, 0x0240_0E08, "smoke: PLL factors or source differ");
}

#[test]
fn holds_the_stock_start_up_levels_on_lines_without_a_driver() {
    let Some(mut s) = prepare(SIM) else { return };
    s.run_ms(100);
    for (port, pin, level) in [(0x4002_0000u32, 15, 1), (0x4002_0800, 10, 1), (0x4002_0400, 8, 0), (0x4002_0400, 9, 1)] {
        let moder = s.read32(port);
        let odr = s.read32(port + 0x14);
        assert_eq!((moder >> (2 * pin)) & 3, 1, "smoke: {port:#x} pin {pin} is not an output");
        assert_eq!((odr >> pin) & 1, level, "smoke: {port:#x} pin {pin} has the wrong level");
    }
}

#[test]
fn logs_hello_over_defmt() {
    let Some(mut s) = prepare(SIM) else { return };
    s.run_ms(1200);
    assert!(s.log_contains("app-3h hello"), "smoke: no greeting: {:?}", s.log());
    assert!(s.log_contains("heartbeat 2"), "smoke: no second heartbeat: {:?}", s.log());
}
