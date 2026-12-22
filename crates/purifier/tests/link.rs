//! sim/renode/tests/link.robot: the MIIO link with a host standing in for
//! the ESP32 (identity, the service 91 probe, S5 requests, S4 host loss,
//! S1 under line garbage).

mod common;
use common::*;

const SIM: &str = "PEMU_APP3H_SIM_ELF";

fn assert_clock_stays_zero(s: &mut Sim, ms: u64) {
    for _ in (0..ms).step_by(10) {
        s.host_run(10);
        assert_eq!(s.clock(), 0, "S5: ClockHz running with door open");
    }
}

#[test]
fn miio_identity_then_polls() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.host_wait_line("get_down", 4000, Some(0)).unwrap();
    let text = s.host_text(0);
    assert!(text.contains("model zhimi.airpurifier.mb3"), "miio: model line missing");
    assert!(!text.contains("mlink"), "miio: an mlink offer was sent");
    assert!(!text.contains(" 91 "), "miio: service 91 before the probe");
}

#[test]
fn the_probe_arms_service_91() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.establish();
    let since = s.host_now();
    s.host_run(1000);
    let reports = s.b.host.lines_since("properties_changed 91", since);
    assert!(!reports.is_empty(), "probe: no service 91 report after the probe");
    let version = s.host_get(91, 5);
    assert!(is_version(&version), "probe: 91:5 spelling {version}");
}

#[test]
fn s5_commands_are_requests() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.establish();
    assert_eq!(s.host_set(2, 5, "3"), 0, "S5: manual mode refused");
    assert_eq!(s.host_set(2, 4, "3"), 0, "S5: level 3 refused");
    // First start: FIRST_START_MS for the robot's 1000.
    s.wait_for_link_clock(1600, FIRST_START_MS, "S5: ClockHz did not reach 1600");
    s.host_wait_value(2, 4, "3", 1000, 200).unwrap();
    assert_eq!(s.host_set(2, 4, "9"), -4005, "S5: expected -4005 for level 9");
    let clock = s.clock();
    assert_eq!(clock, 1600, "S5: ClockHz changed after invalid level");
    // Requests arrive once per poll: alternate levels 1 and 3 for three
    // seconds and count the clock steps ("Host Run 20 10").
    s.b.opts.host_step_ms = 10;
    let mut times = vec![];
    let mut previous = clock;
    for tick in 0..150u64 {
        if tick % 5 == 0 {
            let level = if (tick / 5) % 2 == 0 { 1 } else { 3 };
            s.b.host.queue.push_back(format!("down set_properties 2 4 {level}"));
        }
        s.host_run(20);
        let c = s.clock();
        if c != previous {
            times.push(tick * 20);
        }
        previous = c;
    }
    let max_changes = (0..3000).step_by(20).map(|start| times.iter().filter(|&&t| start <= t && t < start + 1000).count()).max().unwrap_or(0);
    assert!(times.len() >= 3, "S5: the command burst changed the clock only {} times; the rate-limit check would be vacuous", times.len());
    assert!(max_changes <= 2, "S5: rate limit exceeded");
    s.b.set_door(true);
    s.wait_for_link_clock(0, 50, "ClockHz did not reach expected value");
    s.b.host.queue.push_back("down set_properties 2 2 true".into());
    s.b.host.queue.push_back("down set_properties 2 4 3".into());
    assert_clock_stays_zero(&mut s, 500);
}

#[test]
fn s4_host_loss_keeps_the_fan_running_and_the_interlock_alive() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.establish();
    s.host_set(2, 5, "3");
    s.host_set(2, 4, "3");
    // First start: FIRST_START_MS for the robot's 1000.
    s.wait_for_link_clock(1600, FIRST_START_MS, "ClockHz did not reach expected value");
    s.host_silent(true);
    let since = s.host_now();
    s.host_run(9000);
    let before = s.pulses();
    s.host_run(1000);
    let after = s.pulses();
    assert_eq!(s.clock(), 1600, "S4: ClockHz after host loss");
    assert!(after > before, "S4: tach pulses stopped after host loss");
    let reports = s.b.host.lines_since("properties_changed 91", since + 3500);
    assert!(reports.is_empty(), "S4: service 91 still reported to a silent host");
    s.b.set_door(true);
    s.wait_for_link_clock(0, 50, "S4: door failed to stop ClockHz");
    s.b.set_door(false);
    s.wait_for_link_clock(1600, 1050, "S4: ClockHz failed to resume");
}

#[test]
fn s1_holds_under_link_garbage() {
    let Some(mut s) = prepare_link(SIM) else { return };
    // First start: FIRST_START_MS for the robot's 1000.
    s.wait_for_link_clock(1000, FIRST_START_MS, "ClockHz did not reach expected value");
    // random.Random(0x5133).randbytes(3000), as the robot writes it.
    let data = std::fs::read(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/link-garbage-5133.bin")).unwrap();
    assert_eq!(data.len(), 3000);
    // The robot writes with "Run Ms": nobody reads the link meanwhile.
    s.b.opts.host_step_ms = 0;
    let mut pressed = 0;
    for chunk in 0..300 {
        if chunk == 150 {
            pressed = s.now_us();
            s.b.set_door(true);
        }
        s.usart1_write(&data[chunk * 10..(chunk + 1) * 10]);
        s.run_ms(1);
    }
    s.b.opts.host_step_ms = 20;
    assert_eq!(s.clock(), 0, "S1: door reaction under link garbage exceeded 50 ms");
    let stopped = s.b.fan.borrow().last_stop_us;
    let elapsed = stopped as i64 - pressed as i64;
    assert!((0..=50_000).contains(&elapsed), "S1: door reaction under link garbage exceeded 50 ms ({elapsed} us)");
    assert_clock_stays_zero(&mut s, 200);
    s.b.set_door(false);
    // One CR ends whatever line the flood left open.
    s.usart1_write(b"\r");
    s.establish();
    s.wait_for_link_clock(1000, 1100, "ClockHz did not reach expected value");
}
