//! sim/renode/tests/input.robot: the front-panel gestures of the input
//! specification (ui_3h::input), checked through what the MCU reports.

mod common;
use common::*;

const SIM: &str = "PEMU_APP3H_SIM_ELF";

fn touch(s: &mut Sim, ms: u64) {
    s.touch(true);
    s.host_run(ms);
    s.touch(false);
}

fn back(s: &mut Sim, ms: u64) {
    s.button(true);
    s.host_run(ms);
    s.button(false);
}

fn both(s: &mut Sim, ms: u64) {
    s.touch(true);
    s.host_run(200);
    s.button(true);
    s.host_run(ms);
    s.button(false);
    s.touch(false);
}

fn should_become(s: &mut Sim, siid: u32, piid: u32, v: &str, failure: &str) {
    if let Err(e) = s.host_wait_value(siid, piid, v, 1500, 100) {
        panic!("{failure}: {e}");
    }
}

/// `siid piid` was not `value` in any report or read since `since`, nor
/// after 600 ms more.
fn never_was(s: &mut Sim, siid: u32, piid: u32, v: &str, since: u64, failure: &str) {
    s.host_run(600);
    s.host_get(siid, piid);
    let values = s.b.host.values_since(siid, piid, since);
    assert!(!values.iter().any(|x| x == v), "{failure}: {values:?}");
}

fn set_ok(s: &mut Sim, siid: u32, piid: u32, v: &str) {
    assert_eq!(s.host_set(siid, piid, v), 0, "input: {siid}:{piid} {v} refused");
}

fn seed_filter_use(s: &mut Sim, used: u32) {
    let mut ee = s.b.ee.borrow_mut();
    for (offset, value) in [(0x0244, used), (0x0298, 3500)] {
        for i in 0..4 {
            ee.poke(offset + i, (value >> (8 * i)) as u8);
        }
    }
}

#[test]
fn row_1_a_short_touch_is_the_next_mode() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.establish();
    touch(&mut s, 200);
    should_become(&mut s, 2, 5, "1", "input: short touch did not move Auto to Sleep");
}

#[test]
fn row_2_a_touch_held_three_seconds_switches_power() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.establish();
    let since = s.host_now();
    touch(&mut s, 2000);
    never_was(&mut s, 2, 2, "false", since, "input: power switched before three seconds");
    touch(&mut s, 3300);
    should_become(&mut s, 2, 2, "false", "input: touch held 3 s did not switch power off");
}

#[test]
fn row_3_a_short_back_press_is_the_next_brightness() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.establish();
    back(&mut s, 150);
    should_become(&mut s, 6, 1, "1", "input: short back press did not dim");
}

#[test]
fn row_4_the_back_button_held_four_seconds_switches_sound() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.establish();
    back(&mut s, 4000);
    should_become(&mut s, 5, 1, "false", "input: back held 4 s did not switch sound off");
}

#[test]
fn rows_6_and_7_both_keys_five_seconds_unlock_the_child_lock() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.establish();
    set_ok(&mut s, 7, 1, "true");
    should_become(&mut s, 7, 1, "true", "input: child lock not set");
    let since = s.host_now();
    touch(&mut s, 200);
    never_was(&mut s, 2, 5, "1", since, "input: the child lock let a touch change the mode");
    let since = s.host_now();
    both(&mut s, 6000);
    should_become(&mut s, 7, 1, "false", "input: both keys 5 s did not unlock");
    s.host_wait_event(91, 1, 1500, Some(since)).unwrap();
}

#[test]
fn row_8_both_keys_fifteen_seconds_restore_the_defaults() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.establish();
    set_ok(&mut s, 2, 5, "1");
    should_become(&mut s, 2, 5, "1", "input: mode not set");
    back(&mut s, 150);
    should_become(&mut s, 6, 1, "1", "input: brightness not set");
    let since = s.host_now();
    both(&mut s, 15500);
    should_become(&mut s, 2, 5, "0", "input: factory reset did not restore the mode");
    should_become(&mut s, 6, 1, "0", "input: factory reset did not restore the brightness");
    s.host_wait_line("restore", 3000, Some(since)).unwrap();
    // Passing the 5 s mark on the way does not ask for pairing.
    let pairing = s.b.host.events_since(91, 1, since);
    assert!(pairing.is_empty(), "input: a factory reset also asked the host to pair");
}

#[test]
fn row_9_door_open_back_five_seconds_and_a_tap_reset_the_filter() {
    let Some(mut s) = prepare_link(SIM) else { return };
    seed_filter_use(&mut s, 6_300_000);
    s.establish();
    s.b.set_door(true);
    s.host_run(300);
    back(&mut s, 5300);
    s.host_run(500);
    touch(&mut s, 150);
    s.host_run(3000);
    should_become(&mut s, 4, 3, "100", "input: filter life not reset after the confirming tap");
    should_become(&mut s, 4, 5, "0", "input: filter hours not reset after the confirming tap");
}

#[test]
fn a_filter_reset_without_the_tap_does_nothing() {
    let Some(mut s) = prepare_link(SIM) else { return };
    seed_filter_use(&mut s, 6_300_000);
    s.establish();
    let since = s.host_now();
    s.b.set_door(true);
    s.host_run(300);
    back(&mut s, 5300);
    never_was(&mut s, 4, 3, "100", since, "input: filter reset without confirmation");
    s.host_run(6400);
    never_was(&mut s, 4, 3, "100", since, "input: filter reset without confirmation");
}

/// A host that never probed service 91 gets the stock `restore` line
/// instead of the event.
#[test]
fn to_a_stock_host_both_keys_five_seconds_send_restore() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.host_wait_line("get_down", 4000, Some(0)).unwrap();
    let since = s.host_now();
    both(&mut s, 6000);
    s.host_wait_line("restore", 3000, Some(since)).unwrap();
    assert!(s.b.host.events_since(91, 1, since).is_empty(), "input: an unprobed host got event 91 1");
}
