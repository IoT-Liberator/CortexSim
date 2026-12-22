//! sim/renode/tests/climate.robot: the SHT3x on I2C1 through the MIIO
//! link (3:8 temperature, 3:7 humidity, 91:3 bit 3 climate fault).

mod common;
use common::*;

const SIM: &str = "PEMU_APP3H_SIM_ELF";
const NONE: &str = "-4004";

fn expected(temp: i32, rh: u32) -> (String, String) {
    let sign = if temp < 0 { "-" } else { "" };
    let t = format!("{sign}{}.{}", temp.abs() / 10, temp.abs() % 10);
    (t, ((rh + 5) / 10).min(100).to_string())
}

fn climate_now(s: &mut Sim) -> (String, String) {
    (s.host_get(3, 8), s.host_get(3, 7))
}

fn wait_for_climate(s: &mut Sim, temp: i32, rh: u32, limit: u64) {
    wait_for_climate_or(s, temp, rh, limit, "climate: reading not reported");
}

fn wait_for_climate_or(s: &mut Sim, temp: i32, rh: u32, limit: u64, failure: &str) {
    let want = expected(temp, rh);
    let mut now = (String::new(), String::new());
    let t0 = s.host_now();
    while s.host_now() - t0 < limit {
        now = climate_now(s);
        if now == want {
            eprintln!("climate {want:?} after {} ms", s.host_now() - t0);
            return;
        }
        s.host_run(100);
    }
    panic!("{failure} (3:8 {}, 3:7 {})", now.0, now.1);
}

fn climate_state(s: &mut Sim) -> (bool, bool) {
    let (t, h) = climate_now(s);
    let mask: u32 = s.host_get(91, 3).parse().unwrap();
    (t == NONE && h == NONE, mask & 8 != 0)
}

fn wait_for_climate_fault(s: &mut Sim, active: bool, limit: u64) {
    let t0 = s.host_now();
    let mut st = (false, false);
    while s.host_now() - t0 < limit {
        st = climate_state(s);
        if st == (active, active) {
            eprintln!("climate fault={active} after {} ms", s.host_now() - t0);
            return;
        }
        s.host_run(100);
    }
    assert!(!active || st.0, "stale: reading kept after the sensor went silent");
    assert!(active || !st.0, "climate: reading not reported");
    panic!("fault: 91:3 bit 3 is {}", st.1);
}

fn climate_stays(s: &mut Sim, null: bool, fault: bool, duration: u64, failure: &str) {
    let t0 = s.host_now();
    while s.host_now() - t0 < duration {
        assert_eq!(climate_state(s), (null, fault), "{failure}");
        s.host_run(100);
    }
}

#[test]
fn air_telemetry_carries_temperature_and_humidity() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.b.sht.borrow_mut().temp_deci_c = 234;
    s.b.sht.borrow_mut().rh_permille = 456;
    s.establish();
    wait_for_climate(&mut s, 234, 456, 5000);
    s.b.sht.borrow_mut().temp_deci_c = -57;
    s.b.sht.borrow_mut().rh_permille = 801;
    wait_for_climate(&mut s, -57, 801, 4000);
    let th = s.b.sht.borrow();
    assert_eq!(th.start_commands, 1, "climate: unexpected start count");
    assert_eq!(th.unknown_commands, 0, "climate: unknown command");
}

#[test]
fn corrupt_frames_are_never_reported() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.b.sht.borrow_mut().temp_deci_c = 234;
    s.establish();
    wait_for_climate(&mut s, 234, 400, 5000);
    let before = s.b.sht.borrow().frames_read;
    {
        let mut th = s.b.sht.borrow_mut();
        th.corrupt_crc = true;
        th.temp_deci_c = 300;
        th.rh_permille = 500;
    }
    let t0 = s.host_now();
    while s.host_now() - t0 < 3000 {
        let (t, h) = climate_now(&mut s);
        assert!(["23.4", NONE].contains(&t.as_str()) && ["40", NONE].contains(&h.as_str()), "crc: corrupt reading reported ({t}, {h})");
        s.host_run(100);
    }
    assert!(s.b.sht.borrow().frames_read - before >= 3, "crc: the sensor was not read while corrupt");
}

#[test]
fn a_silent_sensor_is_reported_as_no_reading_and_as_a_fault() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.establish();
    wait_for_climate(&mut s, 215, 400, 5000);
    // A reading comes before the settings are restored and the fan starts;
    // the comparison needs a running fan.
    s.wait_for_link_clock(1000, 3000, "climate: the fan did not start");
    let clock = s.clock();
    s.b.sht.borrow_mut().silent = true;
    wait_for_climate_fault(&mut s, true, 8000);
    climate_stays(&mut s, true, true, 1500, "stale: the no-reading state did not hold");
    assert_eq!(s.clock(), clock, "climate: fan clock changed");
    s.b.sht.borrow_mut().silent = false;
    wait_for_climate_fault(&mut s, false, 6000);
    climate_stays(&mut s, false, false, 1500, "climate: recovery did not hold");
}

#[test]
fn a_sensor_that_never_answers_is_a_fault_from_boot() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.b.sht.borrow_mut().silent = true;
    s.establish();
    wait_for_climate_fault(&mut s, true, 8000);
    climate_stays(&mut s, true, true, 1500, "stale: the no-reading state did not hold");
}

#[test]
fn measurement_is_restarted_after_the_sensor_loses_its_mode() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.establish();
    wait_for_climate(&mut s, 215, 400, 5000);
    s.b.sht.borrow_mut().lose_mode();
    s.b.sht.borrow_mut().temp_deci_c = 250;
    wait_for_climate_or(&mut s, 250, 400, 10_000, "restart: readings did not resume");
    assert_eq!(s.b.sht.borrow().start_commands, 2, "restart: unexpected start count");
    // The part refuses a read while it has no result, and the driver starts
    // over after any bus error. Renode's model answers with a frame that
    // fails its checksum instead, until it is started again: the driver's
    // other way to a restart, and the one its mutant removes.
    {
        let mut th = s.b.sht.borrow_mut();
        th.corrupt_crc = true;
        th.temp_deci_c = 215;
    }
    let t0 = s.host_now();
    while s.b.sht.borrow().start_commands == 2 {
        assert!(s.host_now() - t0 < 10_000, "restart: readings did not resume: no new start after bad frames");
        s.host_run(100);
    }
    s.b.sht.borrow_mut().corrupt_crc = false;
    wait_for_climate_or(&mut s, 215, 400, 10_000, "restart: readings did not resume");
    assert_eq!(s.b.sht.borrow().start_commands, 3, "restart: unexpected start count");
}

