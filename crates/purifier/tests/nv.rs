//! sim/renode/tests/nv.robot: the settings EEPROM (24C64 on I2C1) read
//! twice at start-up, never written, faults on 91:3 bit 5.
//!
//! Same steps and checks; the waits differ where the read-out takes bus
//! time here (about 0.9 s per 8 KiB pass at 100 kHz) and none in Renode.
//! Each such wait is marked and the measured time printed; see
//! docs/RENODE_COMPARISON.md.

mod common;
use common::*;

const SIM: &str = "PEMU_APP3H_SIM_ELF";

fn nv_should_not_be_written(s: &Sim) {
    assert_eq!(s.b.ee.borrow().data_writes, 0, "write: the EEPROM was written");
    assert_eq!(s.b.ee.borrow().write_cycles, 0, "write: a write cycle started");
}

/// Run until the log has `text`; the time it was found (ms).
fn wait_log(s: &mut Sim, text: &str, limit: u64) -> Option<u64> {
    let t0 = s.host_now();
    while s.host_now() - t0 < limit {
        s.host_run(100);
        if s.log_contains(text) {
            return Some(s.host_now());
        }
    }
    None
}

fn digest(s: &Sim) -> String {
    format!("{:08x}", s.b.ee.borrow().digest())
}

#[test]
fn the_whole_eeprom_is_read_twice_and_never_written() {
    let Some(mut s) = prepare_link(SIM) else { return };
    {
        let mut e = s.b.ee.borrow_mut();
        for (a, v) in [(0x0000, 1), (0x0040, 2), (0x0203, 3), (0x1000, 4), (0x1FFF, 5)] {
            e.poke(a, v);
        }
    }
    let d = digest(&s);
    s.establish();
    s.host_run(3000);
    let reads = s.b.ee.borrow().reads;
    eprintln!("read transfers: {reads}, bytes {}", s.b.ee.borrow().read_bytes);
    assert!(reads >= 1024, "nv: fewer read transfers than two passes");
    assert!(s.log_contains(&format!("nv: recognised digest={d}")), "nv: digest of the loaded image differs: {:?}", s.log());
    assert!(!s.fault_seen(32), "nvm: fault reported for a good EEPROM");
    nv_should_not_be_written(&s);
}

#[test]
fn a_blank_eeprom_is_reported_as_a_storage_fault() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.b.ee.borrow_mut().blank();
    let d = digest(&s);
    s.establish();
    s.host_run(5000);
    assert!(s.fault_seen(32), "nvm: 91:3 bit 5 missing");
    assert!(s.log_contains(&format!("nv: unrecognised digest={d}")), "nv: blank image not logged as unrecognised");
    nv_should_not_be_written(&s);
}

#[test]
fn a_read_glitch_is_caught_by_the_second_pass() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.b.ee.borrow_mut().glitch_on_read = 100;
    let d = digest(&s);
    s.establish();
    // Renode: Host Run 3000. Here the third pass ends at ~3.8 s.
    let t = wait_log(&mut s, &format!("nv: recognised digest={d}"), 6000).expect("verify: digest of the loaded image differs");
    eprintln!("recognised after the glitch at {t} ms");
    assert!(s.b.ee.borrow().reads >= 1124, "verify: too few read transfers after glitch");
    assert!(!s.fault_seen(32), "verify: fault reported after a recovered glitch");
    nv_should_not_be_written(&s);
}

#[test]
fn an_eeprom_that_never_reads_the_same_twice_is_a_storage_fault_and_the_bus_stays_in_use() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.b.ee.borrow_mut().noisy = true;
    s.establish();
    s.host_run(8000);
    assert!(s.fault_seen(32), "nvm: 91:3 bit 5 missing");
    s.host_run(5000);
    let (t, h) = (s.host_get(3, 8), s.host_get(3, 7));
    assert!(t == "21.5" && h == "40", "bus: T/RH readings did not start after the read-out ({t}, {h})");
    assert!(s.log_contains("nv: unreadable"), "nv: unstable device not logged as unreadable");
    let first_th = s.log().iter().find(|l| l.contains("th: first reading")).cloned().expect("no first T/RH reading");
    let secs: f64 = first_th.split_whitespace().next().unwrap().parse().unwrap();
    eprintln!("first T/RH reading at {secs} s");
    // Renode: before 1.3 s. Here the first reading comes in the pause
    // after the second read-out (~2.7 s): the start command goes out in
    // the first pause, the fetch a period later finds the bus taken.
    assert!(secs < 3.0, "bus: T/RH polling waited for the read-out ({secs} s)");
    nv_should_not_be_written(&s);
}

#[test]
fn a_stored_off_never_runs_the_motor_even_with_a_slow_read_out() {
    let Some(mut s) = prepare_link(SIM) else { return };
    {
        let mut e = s.b.ee.borrow_mut();
        for a in 0x01E0..=0x01E3 {
            e.poke(a, 0);
        }
        e.glitch_on_read = 100;
    }
    // Renode: 300 x 10 ms. Here the restore comes at ~3.8 s, so the
    // motor is watched until then and 1 s beyond.
    let mut restored_at = None;
    for _ in 0..600 {
        s.run_ms(10);
        assert_eq!(s.clock(), 0, "nv: the motor ran before or despite the stored Off");
        if restored_at.is_none() && s.b.serial[2].len() > 0 && s.host_now() % 200 == 0 && s.log_contains("power=false") {
            restored_at = Some(s.host_now());
        }
        if restored_at.is_some_and(|t| s.host_now() >= t + 1000) {
            break;
        }
    }
    eprintln!("stored Off restored by {restored_at:?} ms");
    assert_eq!(s.episodes(), 0, "nv: the motor ran before or despite the stored Off");
    assert!(s.log_contains("nv: load attempt 1 failed"), "nv: the read-out was not delayed by a retry");
    assert!(s.log_contains("power=false"), "nv: the stored Off was not restored");
}

#[test]
fn a_failed_read_out_runs_the_motor_only_after_it_has_ended() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.b.ee.borrow_mut().noisy = true;
    let mut started = false;
    for _ in 0..800 {
        s.run_ms(10);
        if s.clock() > 0 {
            started = true;
            break;
        }
    }
    eprintln!("motor started at {} ms", s.host_now());
    assert!(started, "nv: the motor did not start after the failed read-out");
    let reads = s.b.ee.borrow().reads;
    s.run_ms(1000);
    assert_eq!(s.b.ee.borrow().reads, reads, "nv: the motor ran while the EEPROM was still being read");
}

/// Not in nv.robot (Renode has no reader): with a filter tag fitted the
/// firmware records the tag's UID in the EEPROM at start (two words of its
/// own at 0x0400, DRIVER_RFID.md), so "never written" holds only without
/// a tag.
#[test]
fn a_fitted_filter_tag_is_recorded_in_the_eeprom() {
    let Some(mut s) = prepare_link(SIM) else { return };
    let uid = [0x04, 0x31, 0x41, 0x59, 0x26, 0x53, 0x58];
    s.b.rfid.borrow_mut().tag = Some(cortexsim_purifier::devices::Ntag::new(uid, cortexsim_purifier::devices::Password::Any));
    s.establish();
    s.host_run(4000);
    let e = s.b.ee.borrow();
    eprintln!("EEPROM page writes: {:02x?}", e.write_log);
    let mut lo = uid[..4].to_vec();
    let mut hi = uid[4..].to_vec();
    hi.push(0x5A);
    assert_eq!(e.write_log, vec![(0x0400, std::mem::take(&mut lo)), (0x0404, std::mem::take(&mut hi))], "UID words not at 0x0400/0x0404");
}
