//! sim/renode/tests/curve.robot: the curves over service 91 (91:30-91:33)
//! on the sim-curve-forced build (a synthetic EEPROM and a qualified
//! board), PEMU_APP3H_CURVE_ELF.

mod common;
use common::*;

const CURVE: &str = "PEMU_APP3H_CURVE_ELF";

/// The robot runs 1000 ms after the link is up. The board qualifies the
/// curve once the EEPROM is read, at once in Renode and after about 1.9 s
/// here (100 kHz I2C, as on the board; FIRST_START_MS): wait for that
/// read-out first, at most FIRST_START_MS from power-on.
fn wait_for_the_eeprom(s: &mut Sim) {
    while !s.log_contains("curve: active") {
        assert!(s.host_now() < FIRST_START_MS, "curve: EEPROM not read within {FIRST_START_MS} ms");
        s.host_run(20);
    }
}

#[test]
fn the_curve_is_offered_and_readable() {
    let Some(mut s) = prepare_link(CURVE) else { return };
    s.establish();
    wait_for_the_eeprom(&mut s);
    s.host_run(1000);
    let caps: u32 = s.host_get(91, 2).parse().unwrap();
    assert_ne!(caps & 2, 0, "curve: capability bit 2 missing");
    let curve = s.host_get(91, 30);
    let fields: Vec<_> = curve.trim_matches('"').split(',').collect();
    assert_eq!(fields.len(), 16, "curve: 91:30 is not 16 fields: {curve}");
}

#[test]
fn a_curve_write_is_applied_and_reported() {
    let Some(mut s) = prepare_link(CURVE) else { return };
    s.establish();
    wait_for_the_eeprom(&mut s);
    s.host_run(1000);
    let since = s.host_now();
    assert_eq!(s.host_set(91, 31, "\"0,3,120,5,4\""), 0, "curve: SetCurve refused");
    s.host_run(1000);
    let reports = s.b.host.values_since(91, 30, since);
    assert!(reports.iter().any(|r| r.contains(",3,120,5,4,")), "curve: 91:30 not reported with the new parameters: {reports:?}");
}

