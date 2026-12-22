//! sim/renode/tests/events.robot: the stock door event 9:2, the door level
//! at 15:5, and the motor faults in the service 91 fault mask (91:3, bit 0
//! stall, bit 1 latched).

mod common;
use common::*;
use cortexsim_purifier::miio::EventAnswer;

const SIM: &str = "PEMU_APP3H_SIM_ELF";

fn door_events(s: &Sim, since: u64) -> usize {
    s.b.host.events_since(9, 2, since).len()
}

#[test]
fn door_event_is_reported_and_the_level_follows() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.establish();
    let since = s.host_now();
    s.b.set_door(true);
    s.host_wait_event(9, 2, 400, Some(since)).unwrap();
    s.host_wait_value(15, 5, "true", 1000, 200).unwrap();
    s.b.set_door(false);
    s.host_wait_value(15, 5, "false", 1000, 200).unwrap();
    s.host_run(600);
    assert_eq!(door_events(&s, since), 1, "events-door: one opening, one event");
}

/// The door opens and closes again within 3 ms, far less than the 200 ms
/// poll. The supervisor stops the fan at once; the host must still get
/// the opening.
#[test]
fn a_door_opening_shorter_than_the_link_poll_is_still_reported() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.establish();
    s.wait_for_link_clock(1000, 2000, "events-pulse: fan did not start");
    let since = s.host_now();
    s.b.set_door(true);
    s.run_ms(3);
    s.b.set_door(false);
    s.run_ms(5);
    assert_eq!(s.clock(), 0, "events-pulse: the supervisor did not stop the fan for the short opening");
    s.host_wait_event(9, 2, 400, Some(since)).unwrap();
}

/// The door stays open across many supervisor steps and polls, then
/// closes: one event.
#[test]
fn a_sustained_opening_is_reported_exactly_once() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.establish();
    let since = s.host_now();
    s.b.set_door(true);
    s.host_wait_event(9, 2, 400, Some(since)).unwrap();
    s.host_run(1200);
    s.b.set_door(false);
    s.host_run(1200);
    assert_eq!(door_events(&s, since), 1, "events-once: the opening was reported more than once");
}

#[test]
fn no_event_for_a_door_already_open_at_link_up() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.b.set_door(true);
    s.establish();
    s.host_run(1000);
    assert_eq!(door_events(&s, 0), 0, "events: unexpected initial door event");
    assert_eq!(s.host_get(15, 5), "true", "events: 15:5 does not show the open door");
}

/// Stock gives an event three tries (EVENT_TRIES); the door level stays
/// readable at 15:5.
#[test]
fn an_unanswered_door_event_is_sent_three_times_at_most() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.establish();
    s.b.host.event_answers.insert((9, 2), EventAnswer::None);
    let since = s.host_now();
    s.b.set_door(true);
    s.host_run(6000);
    assert_eq!(door_events(&s, since), 3, "events: expected three tries of an unanswered event");
    assert_eq!(s.host_get(15, 5), "true", "events: 15:5 does not show the open door");
}

/// The supervisor's stall backoff and latch are bits 0 and 1 of 91:3;
/// entering the latch clears the backoff bit.
#[test]
fn stall_fault_reaches_the_fault_mask() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.establish();
    s.wait_for_link_clock(1000, 2000, "events: fan did not start");
    s.host_run(300);
    let since = s.host_now();
    s.b.set_stalled(true);
    s.host_run(15_000);
    let masks: Vec<u32> = s.b.host.values_since(91, 3, since).iter().map(|m| m.parse().unwrap()).collect();
    assert!(masks.iter().any(|m| m & 1 != 0), "events: stall bit missing from 91:3");
    assert!(masks.iter().any(|m| m & 2 != 0), "events: latch bit missing from 91:3");
    assert_eq!(masks.last().unwrap() & 3, 2, "events: the latch did not clear the stall bit");
}
