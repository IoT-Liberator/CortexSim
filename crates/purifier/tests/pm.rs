//! sim/renode/tests/pm.robot: the particulate sensor on USART6 through Air
//! telemetry (3:6), the Auto speed table, the parser and the 91:3 bit 2
//! fault.

mod common;
use common::*;

const SIM: &str = "PEMU_APP3H_SIM_ELF";

fn wait_for_air(s: &mut Sim, value: u32, limit: u64, failure: &str) {
    match s.host_wait_value(3, 6, &value.to_string(), limit, 200) {
        Ok(t) => eprintln!("3:6 = {value} after {t} ms"),
        Err(e) => panic!("{failure}: {e}"),
    }
}

fn near(clock: u32, expected: u32) -> bool {
    clock > 0 && clock.abs_diff(expected) <= 1
}

fn clock_stays(s: &mut Sim, expected: u32, duration: u64, failure: &str) {
    let mut t = 0;
    while t < duration {
        s.host_run(50);
        t += 50;
        let c = s.clock();
        let ok = if expected == 0 { c == 0 } else { near(c, expected) };
        assert!(ok, "{failure} (clock {c})");
    }
}

fn wait_for_clock_near(s: &mut Sim, expected: u32, max_ms: u64, failure: &str) -> u64 {
    let mut t = 0;
    while t < max_ms {
        s.host_run(10);
        t += 10;
        if near(s.clock(), expected) {
            return t;
        }
    }
    panic!("{failure} (clock {})", s.clock());
}

fn wait_for_mask_bit(s: &mut Sim, bit: u32, expected: u32, limit: u64, failure: &str) {
    let t0 = s.host_now();
    while s.host_now() - t0 < limit {
        let m: u32 = s.host_get(91, 3).parse().unwrap();
        if m & bit == expected {
            eprintln!("91:3 bit {bit} = {expected} after {} ms", s.host_now() - t0);
            return;
        }
        s.host_run(100);
    }
    panic!("{failure}");
}

fn set_pm(s: &Sim, raw: u16) {
    s.b.pms.borrow_mut().pm25 = raw;
}

// The first motor start is ~1.98 s after boot here (EEPROM read-out at
// 100 kHz, docs/RENODE_COMPARISON.md); waits that span it get 2 s more.
const BOOT_EXTRA_MS: u64 = 2000;

#[test]
fn pm_reading_reaches_air_telemetry() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.establish();
    wait_for_air(&mut s, 50, 2500, "telemetry: initial Air reading missing");
    set_pm(&s, 63);
    wait_for_air(&mut s, 37, 2500, "telemetry: PM 37 missing");
}

#[test]
fn header_0x42_readings_are_corrected_over_the_whole_range() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.establish();
    set_pm(&s, 2300);
    wait_for_air(&mut s, 667, 2500, "correction: raw 2300 not reported as 667");
    set_pm(&s, 20000);
    wait_for_air(&mut s, 999, 2500, "correction: raw 20000 not capped at 999");
    set_pm(&s, 1);
    wait_for_air(&mut s, 1, 2500, "correction: raw 1 not reported as 1");
    s.b.pms.borrow_mut().header = 0x43;
    set_pm(&s, 300);
    wait_for_air(&mut s, 300, 2500, "correction: header 0x43 was corrected");
}

#[test]
fn auto_mode_follows_pm25_steps() {
    let Some(mut s) = prepare_link(SIM) else { return };
    let mut first = true;
    for (value, speed) in [(10, 600), (61, 1000), (131, 1000), (132, 1600), (300, 2400), (0, 600)] {
        set_pm(&s, value);
        s.host_run(1100);
        let limit = if first { 1900 + BOOT_EXTRA_MS } else { 1900 };
        first = false;
        wait_for_clock_near(&mut s, speed, limit, &format!("auto: wrong clock for PM {value}"));
    }
}

#[test]
fn corrupt_frames_are_ignored() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.establish();
    set_pm(&s, 10);
    wait_for_clock_near(&mut s, 600, 3000, "checksum: initial speed not reached");
    let since = s.host_now();
    s.b.pms.borrow_mut().corrupt_checksum = true;
    set_pm(&s, 300);
    for _ in 0..60 {
        s.host_run(50);
        assert!(s.clock().abs_diff(600) <= 1, "checksum: clock changed on corrupt frames");
    }
    assert!(!s.b.host.values_since(3, 6, since).contains(&"160".to_string()), "checksum: corrupt PM appeared in 3:6");
    s.b.pms.borrow_mut().corrupt_checksum = false;
    wait_for_clock_near(&mut s, 2400, 3000, "checksum: valid reading did not recover");
}

#[test]
fn sensor_silence_falls_back_to_the_no_reading_speed() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.establish();
    set_pm(&s, 300);
    wait_for_clock_near(&mut s, 2400, 3000, "stale: initial speed not reached");
    s.b.pms.borrow_mut().enabled = false;
    for _ in 0..7 {
        clock_stays(&mut s, 2400, 500, "stale: reading expired too early");
    }
    let (mut air, mut clock) = (false, false);
    let t0 = s.host_now();
    while s.host_now() - t0 < 3000 && !(air && clock) {
        clock |= s.clock() == 1000;
        air |= s.host_get(3, 6) == "-4004";
        if !(air && clock) {
            s.host_run(100);
        }
    }
    assert!(clock, "stale: no-reading speed not reached");
    assert!(air, "stale: 3:6 still has a value");
    s.b.pms.borrow_mut().enabled = true;
    wait_for_clock_near(&mut s, 2400, 3000, "stale: sensor did not recover");
}

#[test]
fn parser_resynchronises_after_garbage_and_a_truncated_frame() {
    let Some(mut s) = prepare_link(SIM) else { return };
    set_pm(&s, 10);
    wait_for_clock_near(&mut s, 600, 3000 + BOOT_EXTRA_MS, "parser: initial speed not reached");
    let now = s.b.now_ps();
    s.b.pms.borrow_mut().send_garbage(now, 7);
    s.b.pms.borrow_mut().send_truncated(now, 20);
    set_pm(&s, 217);
    wait_for_clock_near(&mut s, 2400, 3500, "parser: did not resynchronise");
}

#[test]
fn all_three_header_kinds_are_accepted() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.b.pms.borrow_mut().header = 0x43;
    set_pm(&s, 80);
    wait_for_clock_near(&mut s, 1600, 3000 + BOOT_EXTRA_MS, "headers: 0x43 was not accepted");
    s.b.pms.borrow_mut().header = 0x44;
    set_pm(&s, 10);
    wait_for_clock_near(&mut s, 600, 3000, "headers: 0x44 was not accepted");
}

#[test]
fn manual_mode_ignores_pm25() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.establish();
    assert_eq!(s.host_set(2, 5, "3"), 0, "manual: mode refused");
    assert_eq!(s.host_set(2, 4, "1"), 0, "manual: level refused");
    wait_for_clock_near(&mut s, 600, 3000, "manual: manual speed not reached");
    set_pm(&s, 300);
    clock_stays(&mut s, 600, 2500, "manual: PM changed manual speed");
}

#[test]
fn s1_holds_at_any_pm_level_and_under_a_sensor_flood() {
    let Some(mut s) = prepare_link(SIM) else { return };
    set_pm(&s, 300);
    wait_for_clock_near(&mut s, 2400, 3000 + BOOT_EXTRA_MS, "S1 PM: initial speed not reached");
    s.b.pms.borrow_mut().period_ms = 32;
    let pressed = s.now_us();
    s.b.set_door(true);
    s.run_ms(50);
    assert_eq!(s.clock(), 0, "S1 PM: door did not stop clock within 50 ms");
    let elapsed = s.b.fan.borrow().last_stop_us - pressed;
    assert!(elapsed <= 50_000, "S1 PM: door stop exceeded 50 ms");
    set_pm(&s, 10);
    clock_stays(&mut s, 0, 1000, "S1 PM: clock ran with door open");
    set_pm(&s, 217);
    clock_stays(&mut s, 0, 1000, "S1 PM: clock ran with door open");
}

#[test]
fn auto_hysteresis_holds_the_step_inside_the_band() {
    let Some(mut s) = prepare_link(SIM) else { return };
    set_pm(&s, 132);
    wait_for_clock_near(&mut s, 1600, 3000 + BOOT_EXTRA_MS, "pm-hysteresis: upper step missing");
    set_pm(&s, 123);
    s.host_run(1100);
    clock_stays(&mut s, 1600, 2200, "pm-hysteresis: step left inside the band");
    set_pm(&s, 121);
    wait_for_clock_near(&mut s, 1000, 3000, "pm-hysteresis: lower step missing");
    set_pm(&s, 131);
    s.host_run(1100);
    clock_stays(&mut s, 1000, 2200, "pm-hysteresis: rising inside band changed step");
}

#[test]
fn sensor_silence_raises_and_clears_the_pm_sensor_fault() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.establish();
    wait_for_air(&mut s, 50, 2500, "pm-fault: initial reading missing");
    let m: u32 = s.host_get(91, 3).parse().unwrap();
    assert_eq!(m & 4, 0, "pm-fault: fault set with the sensor flowing");
    s.host_run(1200);
    let m: u32 = s.host_get(91, 3).parse().unwrap();
    assert_eq!(m & 4, 0, "pm-fault: fault with sensor flowing");
    s.b.pms.borrow_mut().enabled = false;
    wait_for_mask_bit(&mut s, 4, 4, 7500, "pm-fault: raised fault missing from 91:3");
    s.b.pms.borrow_mut().enabled = true;
    wait_for_mask_bit(&mut s, 4, 0, 3500, "pm-fault: fault not cleared in 91:3");
}

/// Not in pm.robot (the Renode model does not answer requests): a
/// header-0x43 sensor (Cubic PM2008MZ) is asked for its identity, which
/// stops its stream until the 1 s SET pulse (bench, DRIVER_PMS.md); the
/// serial number reaches 91:13 and the stream comes back.
#[test]
fn a_header_0x43_sensor_is_identified_and_streams_again() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.b.pms.borrow_mut().header = 0x43;
    s.establish();
    s.host_run(4000);
    let sent: Vec<u8> = s.b.serial[6].iter().map(|b| b.1).collect();
    assert_eq!(sent, [0x11, 0x01, 0x1E, 0xD0, 0x11, 0x01, 0x1F, 0xCF, 0x11, 0x01, 0x07, 0xE7], "identity: unexpected requests");
    assert!(s.log_contains("pm: sensor b\"PM V3.01.1.01\", serial [0, 1, 2, 3, 4], calibration Some(115)"), "{:?}", s.log());
    assert_eq!(s.host_get(91, 13), "\"00000001000200030004\"");
    let frames = s.b.pms.borrow().frames_sent;
    s.host_run(3000);
    assert!(s.b.pms.borrow().frames_sent >= frames + 2, "identity: the stream did not come back after the SET pulse");
    // With the coefficient read (1.15) the value is reported with it
    // divided out: 300 * 100 / 115 = 260 (DRIVER_PMS.md).
    s.b.pms.borrow_mut().pm25 = 300;
    s.host_wait_value(3, 6, "260", 2500, 200).expect("identity: readings did not resume");
}
