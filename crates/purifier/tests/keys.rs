//! sim/renode/tests/touch.robot and button.robot: the touch key (I2C3
//! 0x10, IRQ on PC7) and the rear button (PC12), through the firmware's
//! SIM_KEY_EVENTS counters (key 0 touch, key 1 button).

mod common;
use common::*;

const SIM: &str = "PEMU_APP3H_SIM_ELF";

// touch.robot ------------------------------------------------------------

#[test]
fn a_short_touch_is_reported_once_as_key_0() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.establish();
    s.touch(true);
    s.run_ms(200);
    s.touch(false);
    let ev = s.observe_keys(400);
    assert_eq!(ev, vec![(0, false)], "touch: press missing, repeated or not short");
}

#[test]
fn a_touch_held_two_seconds_is_a_long_press() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.establish();
    s.touch(true);
    assert!(s.observe_keys(1500).is_empty(), "touch: long press before two seconds");
    assert_eq!(s.observe_keys(800), vec![(0, true)], "touch: long press missing");
    s.touch(false);
    assert!(s.observe_keys(400).is_empty(), "touch: press after long press");
}

#[test]
fn the_status_register_is_read_only_when_the_controller_signals() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.establish();
    let before = s.b.touch.borrow().status_reads;
    s.observe_keys(1000);
    assert_eq!(s.b.touch.borrow().status_reads, before, "touch: bus polled without a touch");
}

// button.robot -----------------------------------------------------------

#[test]
fn a_short_press_is_reported_once() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.establish();
    s.button(true);
    s.run_ms(100);
    s.button(false);
    assert_eq!(s.observe_keys(300), vec![(1, false)], "button: press missing or repeated");
}

#[test]
fn a_long_press_is_reported_while_held_and_not_again_on_release() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.establish();
    s.button(true);
    assert_eq!(s.observe_keys(1800), vec![(1, true)], "button: long press missing");
    s.button(false);
    assert!(s.observe_keys(400).is_empty(), "button: press after long press");
}

#[test]
fn a_bounce_shorter_than_the_debounce_time_is_ignored() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.establish();
    let mut all = vec![];
    for _ in 0..5 {
        s.button(true);
        s.run_ms(12);
        s.button(false);
        all.extend(s.observe_keys(200));
    }
    assert!(all.is_empty(), "button: bounce reported");
}

/// Not in button.robot: real contact bounce (toggles 1 ms apart) on a
/// press and a release around a 100 ms hold is one press.
#[test]
fn contact_bounce_on_press_and_release_is_one_press() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.establish();
    let t = s.b.now_ps();
    {
        let mut b = s.b.button.borrow_mut();
        b.bounce(t, 5, 1000, true);
        b.bounce(t + 100_000_000_000, 5, 1000, false);
    }
    assert_eq!(s.observe_keys(500), vec![(1, false)], "button: a bouncing press was not one press");
}

#[test]
fn a_button_held_at_start_reports_nothing_for_that_press() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.button(true);
    let initial = s.key_counts();
    s.establish();
    s.observe_keys(2500);
    s.button(false);
    s.observe_keys(400);
    assert_eq!(s.key_counts(), initial, "button: start-up press reported");
    s.button(true);
    s.run_ms(100);
    s.button(false);
    assert_eq!(s.observe_keys(400), vec![(1, false)], "button: press missing");
}

#[test]
fn the_fan_is_not_affected_by_the_button() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.establish();
    // Renode: 2000 ms; the first start is ~2 s after boot here.
    s.wait_for_clock(1000, 4000).expect("button: fan changed");
    let before = s.clock();
    s.button(true);
    s.run_ms(100);
    assert_eq!(s.clock(), before, "button: fan changed");
    s.button(false);
    s.observe_keys(400);
    assert_eq!(s.clock(), before, "button: fan changed");
    s.button(true);
    s.observe_keys(1800);
    assert_eq!(s.clock(), before, "button: fan changed");
    s.button(false);
    s.observe_keys(400);
    assert_eq!(s.clock(), before, "button: fan changed");
}

/// button.robot's last scenario shows a Renode 1.16.1 defect (a timer
/// compare value of 0 never matches) and its repair model. Here TIM2 is
/// modelled after RM0402 and CCR1 = 0 matches when the counter wraps, so
/// the same stimulus shows the timers going on: the firmware reprograms
/// the compare value and the press arrives.
#[test]
fn thread_mode_timers_survive_a_compare_value_of_zero() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.establish();
    s.host_run(500);
    s.host_silent(true);
    let now = s.host_now();
    s.host_wait_line("get_down", 1000, Some(now)).unwrap();
    s.run_ms(30);
    s.b.pms.borrow_mut().enabled = false;
    s.write32(0x4000_0038, 0);
    s.button(true);
    s.run_ms(150);
    let compare = s.read32(0x4000_0038);
    assert_ne!(compare, 0, "timer: a compare value of 0 did not match (as in Renode without its repair)");
    s.b.pms.borrow_mut().enabled = true;
    s.host_silent(false);
    s.run_ms(100);
    s.button(false);
    assert_eq!(s.observe_keys(300), vec![(1, false)], "timer: timers did not resume");
}
