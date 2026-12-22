//! The filter tag (no Renode suite: Renode has no reader model). The
//! firmware's rfid.rs against the CLRC663/NTAG213 model: what the bench
//! established (address, reset line, register access, the tag) and what
//! rests on the datasheets only is listed in devices/clrc663.rs.

mod common;
use common::*;
use cortexsim_purifier::devices::{Ntag, Password};

const SIM: &str = "PEMU_APP3H_SIM_ELF";
const UID: [u8; 7] = [0x04, 0x31, 0x41, 0x59, 0x26, 0x53, 0x58];

fn with_tag(s: &mut Sim, password: Password, used: u32) {
    let mut t = Ntag::new(UID, password);
    t.set_word(8, used);
    t.pages[4] = *b"TEST";
    s.b.rfid.borrow_mut().tag = Some(t);
}

/// FILTER_USE and FILTER_MAX_TIME in the EEPROM image (input.robot's
/// Seed Filter Use): the default image holds a saturated use, and a tag
/// behind the EEPROM does not count.
fn seed_filter_use(s: &mut Sim, used: u32) {
    let mut ee = s.b.ee.borrow_mut();
    for (offset, value) in [(0x0244, used), (0x0298, 3500)] {
        for i in 0..4 {
            ee.poke(offset + i, (value >> (8 * i)) as u8);
        }
    }
}

fn tag<R>(s: &Sim, f: impl FnOnce(&Ntag) -> R) -> R {
    f(s.b.rfid.borrow().tag.as_ref().expect("tag"))
}

fn wait_log(s: &mut Sim, text: &str, ms: u64) {
    for _ in 0..ms / 100 {
        if s.log_contains(text) {
            return;
        }
        s.host_run(100);
    }
    panic!("no log line with {text:?} in {ms} ms; tail {:?}", s.log().iter().rev().take(5).collect::<Vec<_>>());
}

#[test]
fn at_start_the_tag_is_read_with_its_password_and_never_written() {
    let Some(mut s) = prepare_link(SIM) else { return };
    with_tag(&mut s, Password::Any, 0);
    s.establish();
    wait_log(&mut s, "rfid: tag [04, 31, 41, 59, 26, 53, 58] use=Some(0) pages=true", 4000);
    assert_eq!(tag(&s, |t| t.auths), 1);
    assert_eq!(tag(&s, |t| t.reads), 2, "pages 4-7 and page 8");
    assert!(tag(&s, |t| t.writes.is_empty()), "a read wrote to the tag");
    let r = s.b.rfid.borrow();
    assert!(!r.field_on(), "field left on between reads");
    assert_eq!(r.nacked_starts, 0, "reader addressed while held in reset");
    drop(r);
    // 14:1 is the UID, last byte first; 14:2 page 4.
    assert_eq!(s.host_get(14, 1), "\"58:53:26:59:41:31:4\"");
    assert_eq!(s.host_get(14, 2), format!("\"{:x}:{:x}:{:x}:{:x}\"", b'T', b'E', b'S', b'T'));
}

#[test]
fn without_a_tag_the_reader_reports_none() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.b.rfid.borrow_mut().tag = None;
    s.establish();
    wait_log(&mut s, "rfid: no tag (1)", 4000);
    assert!(s.b.rfid.borrow().transceives > 0);
    assert_eq!(s.host_get(14, 2), "\"0:0:0:0\"");
}

/// The tag accepts only its own password. UID and password are the
/// example of the firmware's unit test (mcu/crates/drivers/clrc663/tests/
/// xiaomi.rs, password_of_an_example_uid): the firmware derives the same
/// password from the UID it reads, and the read succeeds at the first try.
#[test]
fn a_tag_with_a_fixed_password_is_read_with_the_derived_password() {
    let Some(mut s) = prepare_link(SIM) else { return };
    let mut t = Ntag::new([0x04, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66], Password::Fixed([0xEC, 0x98, 0x05, 0xC8]));
    t.set_word(8, 0);
    t.pages[4] = *b"TEST";
    s.b.rfid.borrow_mut().tag = Some(t);
    s.establish();
    wait_log(&mut s, "rfid: tag [04, 11, 22, 33, 44, 55, 66] use=Some(0) pages=true", 4000);
    assert_eq!(tag(&s, |t| t.auths), 1);
    assert_eq!(tag(&s, |t| t.failed_auths), 0, "the firmware sent another password");
    assert_eq!(tag(&s, |t| t.reads), 2, "pages 4-7 and page 8");
    assert!(tag(&s, |t| t.writes.is_empty()), "a read wrote to the tag");
}

#[test]
fn a_wrong_password_leaves_the_protected_pages_unread() {
    let Some(mut s) = prepare_link(SIM) else { return };
    with_tag(&mut s, Password::Fixed([0xDE, 0xAD, 0xBE, 0xEF]), 777);
    s.establish();
    wait_log(&mut s, "use=None pages=false", 4000);
    assert_eq!(tag(&s, |t| t.failed_auths), 1);
    assert_eq!(tag(&s, |t| t.reads), 0);
    assert!(tag(&s, |t| t.writes.is_empty()));
}

#[test]
fn a_used_filter_s_tag_seeds_the_account() {
    let Some(mut s) = prepare_link(SIM) else { return };
    seed_filter_use(&mut s, 0);
    with_tag(&mut s, Password::Any, 1_800_000);
    s.establish();
    wait_log(&mut s, "use=Some(1800000)", 4000);
    // The account takes the tag's use on its next tick after the EEPROM is
    // read, whichever of the two came first.
    wait_log(&mut s, "filter: tag use 1800000 s taken", 4000);
    s.host_run(300);
    let hours: u32 = s.host_get(4, 5).parse().unwrap();
    let life: u32 = s.host_get(4, 3).parse().unwrap();
    eprintln!("tag 1.8e6 weighted s: 4:5 = {hours} h, 4:3 = {life} %");
    assert_eq!(hours, 500, "filter hours not taken from the tag");
    assert_eq!(life, 85, "(3500 - 500) * 100 / 3500");
}

#[test]
fn a_tag_behind_the_eeprom_does_not_count_and_is_overwritten() {
    let Some(mut s) = prepare_link(SIM) else { return };
    seed_filter_use(&mut s, 3_600_000);
    with_tag(&mut s, Password::Any, 360_000);
    s.establish();
    wait_log(&mut s, "use=Some(360000)", 4000);
    wait_log(&mut s, "filter: tag use 360000 s is behind the EEPROM", 4000);
    s.host_run(300);
    assert_eq!(s.host_get(4, 5), "1000", "the lower tag replaced the EEPROM use");
    // The next read (door closed) writes the account's use back.
    s.b.set_door(true);
    s.host_run(300);
    s.b.set_door(false);
    wait_log(&mut s, "rfid: wrote use", 3000);
    let back = tag(&s, |t| t.word(8));
    assert!(back >= 3_600_000, "tag not brought up to the account ({back})");
}

#[test]
fn closing_the_door_reads_the_tag_again() {
    let Some(mut s) = prepare_link(SIM) else { return };
    with_tag(&mut s, Password::Any, 0);
    s.establish();
    wait_log(&mut s, "rfid: tag", 4000);
    let reads = tag(&s, |t| t.reads);
    s.b.set_door(true);
    s.host_run(500);
    s.b.set_door(false);
    s.host_run(1000);
    assert!(tag(&s, |t| t.reads) > reads, "door close did not read the tag");
}

#[test]
fn a_filter_reset_from_the_panel_writes_zero_to_the_tag() {
    let Some(mut s) = prepare_link(SIM) else { return };
    with_tag(&mut s, Password::Any, 6_300_000);
    s.establish();
    wait_log(&mut s, "use=Some(6300000)", 4000);
    // input.robot row 9: door open, back 5 s, a confirming tap.
    s.b.set_door(true);
    s.host_run(300);
    s.button(true);
    s.host_run(5300);
    s.button(false);
    s.host_run(500);
    s.touch(true);
    s.host_run(150);
    s.touch(false);
    s.host_run(3000);
    assert_eq!(s.host_get(4, 3), "100");
    wait_log(&mut s, "rfid: wrote use 0 s to the tag (was 6300000)", 3000);
    assert_eq!(tag(&s, |t| t.word(8)), 0);
    assert_eq!(tag(&s, |t| t.writes.clone()), vec![(8, [0; 4])], "only page 8 written");
}

#[test]
fn the_firmware_pulses_the_reset_line_then_soft_resets_the_reader() {
    let Some(mut s) = prepare_link(SIM) else { return };
    with_tag(&mut s, Password::Any, 0);
    s.run_ms(5);
    assert!(s.pin_out(1, 8), "PB8 not driven high first");
    s.establish();
    wait_log(&mut s, "rfid: tag", 4000);
    assert!(!s.pin_out(1, 8), "reset line left high");
    let r = s.b.rfid.borrow();
    assert_eq!(r.nacked_starts, 0, "reader addressed while held in reset");
    assert_eq!(r.resets, 1, "soft resets at start");
}
