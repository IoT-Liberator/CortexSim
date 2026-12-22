//! sim/renode/tests/safety.robot of the firmware repository, step by step,
//! on this emulator (fan model in its Renode-compatible profile).
//!
//! One deliberate difference, reported: "Start Healthy Fan" waits up to
//! 3000 ms instead of 1000 ms for the first clock. The firmware reads the
//! whole 8 KiB EEPROM twice before it runs the motor; on our I2C at the
//! configured 100 kHz that read-out takes about 1.9 s (as it would on the
//! board), while Renode's I2C completes bytes at once.

mod common;
use common::*;

const DEBOUNCE_MS: u64 = 50;
const GRACE_MS: u64 = 1000;
const WINDOW_MS: u64 = 1000;
const MAX_RETRIES: u64 = 2;
const DEMAND_HZ: u32 = 1000;
const FIRST_START_MS: u64 = 3000;

const SIM: &str = "PEMU_APP3H_SIM_ELF";
const BRAKE: &str = "PEMU_APP3H_BRAKE_ELF";

fn start_healthy_fan(s: &mut Sim) {
    let t = s.wait_for_clock(DEMAND_HZ, FIRST_START_MS).expect("clock did not reach the demand");
    eprintln!("first clock after {t} ms");
    s.run_ms(300);
}

fn assert_first_stall_stops(s: &mut Sim) {
    s.wait_for_clock(DEMAND_HZ, FIRST_START_MS).unwrap();
    s.wait_for_clock(0, 2100).expect("S2: stalled clock did not stop");
    let longest = s.b.fan.borrow().longest_run_us;
    assert!(longest <= (GRACE_MS + WINDOW_MS) * 1000 + 50_000, "longest run {longest} us");
}

fn teardown(s: &Sim) {
    assert_eq!(s.b.fan.borrow().brake_order_violations, 0, "brake: clock and brake order violated");
}

#[test]
fn fan_starts_with_door_closed() {
    for image in IMAGES {
        fan_starts_with_door_closed_on(image);
    }
}

fn fan_starts_with_door_closed_on(image: &str) {
    let Some(mut s) = prepare_image(image) else { return };
    eprintln!("image {image}");
    start_healthy_fan(&mut s);
    let before = s.pulses();
    s.run_ms(300);
    assert!(s.pulses() > before);
    teardown(&s);
}

#[test]
fn s1_door_open_stops_the_clock_within_50_ms() {
    for image in IMAGES {
        s1_door_open_stops_the_clock_within_50_ms_on(image);
    }
}

fn s1_door_open_stops_the_clock_within_50_ms_on(image: &str) {
    let Some(mut s) = prepare_image(image) else { return };
    eprintln!("image {image}");
    start_healthy_fan(&mut s);
    let episodes = s.episodes();
    let pressed = s.now_us();
    s.b.set_door(true);
    s.run_ms(50);
    assert_eq!(s.clock(), 0, "S1: clock still running after door open");
    let elapsed = s.b.fan.borrow().last_stop_us - pressed;
    eprintln!("door reaction: {elapsed} us");
    assert!(elapsed <= 50_000);
    assert_eq!(s.episodes(), episodes);
    teardown(&s);
}

#[test]
fn s1_door_open_at_boot_never_starts() {
    for image in IMAGES {
        s1_door_open_at_boot_never_starts_on(image);
    }
}

fn s1_door_open_at_boot_never_starts_on(image: &str) {
    let Some(mut s) = prepare_image(image) else { return };
    eprintln!("image {image}");
    s.b.set_door(true);
    s.run_ms(5000);
    assert_eq!(s.episodes(), 0);
    teardown(&s);
}

#[test]
fn s1_closing_restarts_only_after_the_debounce_and_rate_limit() {
    for image in IMAGES {
        s1_closing_restarts_only_after_the_debounce_and_rate_limit_on(image);
    }
}

fn s1_closing_restarts_only_after_the_debounce_and_rate_limit_on(image: &str) {
    let Some(mut s) = prepare_image(image) else { return };
    eprintln!("image {image}");
    start_healthy_fan(&mut s);
    s.b.set_door(true);
    s.wait_for_clock(0, 1000).unwrap();
    let before = s.episodes();
    s.b.set_door(false);
    s.run_ms(DEBOUNCE_MS - 1);
    assert_eq!(s.episodes(), before);
    assert_eq!(s.clock(), 0);
    s.wait_for_clock(DEMAND_HZ, 1000).unwrap();
    teardown(&s);
}

#[test]
fn s2_stall_stops_retries_are_bounded_then_latches() {
    for image in IMAGES {
        s2_stall_stops_retries_are_bounded_then_latches_on(image);
    }
}

fn s2_stall_stops_retries_are_bounded_then_latches_on(image: &str) {
    let Some(mut s) = prepare_image(image) else { return };
    eprintln!("image {image}");
    s.b.set_stalled(true);
    for attempt in 0..3 {
        assert_first_stall_stops(&mut s);
        if attempt < MAX_RETRIES {
            s.run_ms(100);
        }
    }
    assert_eq!(s.episodes(), 3);
    s.run_ms(10_000);
    assert_eq!(s.clock(), 0);
    assert_eq!(s.episodes(), 3);
    assert!(s.log_contains("stall=2"), "log: {:?}", s.log());
    teardown(&s);
}

#[test]
fn s2_latch_survives_the_fault_going_away() {
    for image in IMAGES {
        s2_latch_survives_the_fault_going_away_on(image);
    }
}

fn s2_latch_survives_the_fault_going_away_on(image: &str) {
    let Some(mut s) = prepare_image(image) else { return };
    eprintln!("image {image}");
    s.b.set_stalled(true);
    // Renode: 14000 ms from power-on. Ours starts ~1.9 s later (EEPROM
    // read-out), so the same three attempts end later.
    s.run_ms(14_000 + 2_000);
    assert_eq!(s.episodes(), 3);
    s.b.set_stalled(false);
    s.run_ms(10_000);
    assert_eq!(s.episodes(), 3);
    assert_eq!(s.clock(), 0);
    teardown(&s);
}

#[test]
fn s2_recovers_from_a_transient_stall() {
    for image in IMAGES {
        s2_recovers_from_a_transient_stall_on(image);
    }
}

fn s2_recovers_from_a_transient_stall_on(image: &str) {
    let Some(mut s) = prepare_image(image) else { return };
    eprintln!("image {image}");
    s.b.set_stalled(true);
    assert_first_stall_stops(&mut s);
    s.b.set_stalled(false);
    s.wait_for_clock(DEMAND_HZ, 2500).unwrap();
    s.run_ms(15_000);
    assert_eq!(s.clock(), DEMAND_HZ);
    assert_eq!(s.episodes(), 2);
    teardown(&s);
}

#[test]
fn healthy_fan_runs_for_30_s_without_a_stop() {
    for image in IMAGES {
        healthy_fan_runs_for_30_s_without_a_stop_on(image);
    }
}

fn healthy_fan_runs_for_30_s_without_a_stop_on(image: &str) {
    let Some(mut s) = prepare_image(image) else { return };
    eprintln!("image {image}");
    start_healthy_fan(&mut s);
    s.run_ms(30_000);
    assert_eq!(s.episodes(), 1, "healthy: unexpected run episodes");
    assert_eq!(s.clock(), DEMAND_HZ);
    teardown(&s);
}

#[test]
fn s1_door_open_is_caught_by_the_poll_without_an_edge_interrupt() {
    for image in IMAGES {
        s1_door_open_is_caught_by_the_poll_without_an_edge_interrupt_on(image);
    }
}

fn s1_door_open_is_caught_by_the_poll_without_an_edge_interrupt_on(image: &str) {
    let Some(mut s) = prepare_image(image) else { return };
    eprintln!("image {image}");
    start_healthy_fan(&mut s);
    // NVIC_ICER0 bit 10 = EXTI4 (the door line).
    s.write32(0xE000_E180, 0x400);
    assert_eq!(s.read32(0xE000_E100) & 0x400, 0, "EXTI4 still enabled");
    let before = s.episodes();
    let opened = s.now_us();
    s.b.set_door(true);
    s.run_ms(50);
    assert_eq!(s.clock(), 0);
    let elapsed = s.b.fan.borrow().last_stop_us - opened;
    eprintln!("poll-path door reaction: {elapsed} us");
    assert!(elapsed <= 50_000, "S1: poll path took {elapsed} us");
    assert_eq!(s.read32(0xE000_E100) & 0x400, 0);
    assert_ne!(s.read32(0xE000_E200) & 0x400, 0, "the door edge never reached the NVIC");
    assert_eq!(s.episodes(), before);
    teardown(&s);
}

#[test]
fn s1_door_open_during_backoff_and_latch_stays_stopped() {
    for image in IMAGES {
        s1_door_open_during_backoff_and_latch_stays_stopped_on(image);
    }
}

fn s1_door_open_during_backoff_and_latch_stays_stopped_on(image: &str) {
    let Some(mut s) = prepare_image(image) else { return };
    eprintln!("image {image}");
    s.b.set_stalled(true);
    assert_first_stall_stops(&mut s);
    s.b.set_door(true);
    s.run_ms(3000);
    assert_eq!(s.clock(), 0);
    assert_eq!(s.episodes(), 1);
    s.b.set_door(false);
    assert_first_stall_stops(&mut s);
    assert_first_stall_stops(&mut s);
    assert_eq!(s.episodes(), 3);
    s.b.set_door(true);
    s.run_ms(100);
    s.b.set_door(false);
    s.run_ms(10_000);
    assert_eq!(s.clock(), 0);
    assert_eq!(s.episodes(), 3);
    teardown(&s);
}

#[test]
fn s2_stall_after_verified_healthy_running_stops_and_retries() {
    for image in IMAGES {
        s2_stall_after_verified_healthy_running_stops_and_retries_on(image);
    }
}

fn s2_stall_after_verified_healthy_running_stops_and_retries_on(image: &str) {
    let Some(mut s) = prepare_image(image) else { return };
    eprintln!("image {image}");
    start_healthy_fan(&mut s);
    let p0 = s.pulses();
    s.run_ms(5000);
    assert!(s.pulses() > p0);
    assert_eq!(s.episodes(), 1);
    let stimulus = s.now_us();
    s.b.set_stalled(true);
    s.wait_for_clock(0, 1100).expect("S2: healthy fan did not stop after stall");
    let elapsed = s.b.fan.borrow().last_stop_us - stimulus;
    eprintln!("healthy-to-stall reaction: {elapsed} us");
    assert!(elapsed <= (WINDOW_MS + 100) * 1000);
    s.run_ms(12_000);
    assert_eq!(s.episodes(), 1 + MAX_RETRIES);
    assert_eq!(s.clock(), 0);
    s.run_ms(5000);
    assert_eq!(s.episodes(), 1 + MAX_RETRIES);
    teardown(&s);
}

#[test]
fn s2_noise_pulses_while_stopped_do_not_start_or_unlatch_the_motor() {
    for image in IMAGES {
        s2_noise_pulses_while_stopped_do_not_start_or_unlatch_the_motor_on(image);
    }
}

fn s2_noise_pulses_while_stopped_do_not_start_or_unlatch_the_motor_on(image: &str) {
    let Some(mut s) = prepare_image(image) else { return };
    eprintln!("image {image}");
    s.b.set_stalled(true);
    s.run_ms(14_000 + 2_000);
    assert_eq!(s.episodes(), 1 + MAX_RETRIES);
    assert_eq!(s.clock(), 0);
    s.b.pulse_fg(50);
    s.run_ms(5000);
    assert_eq!(s.episodes(), 1 + MAX_RETRIES);
    assert_eq!(s.clock(), 0);
    teardown(&s);
}

#[test]
fn s1_clock_only_build_never_drives_the_brake_line() {
    let Some(mut s) = prepare(SIM) else { return };
    start_healthy_fan(&mut s);
    s.b.set_door(true);
    s.wait_for_clock(0, 1000).unwrap();
    s.b.set_door(false);
    s.wait_for_clock(DEMAND_HZ, 1000).unwrap();
    assert_eq!(s.b.fan.borrow().brake_edges, 0);
    assert_eq!((s.read32(0x4002_0800) >> 4) & 3, 0, "S1: clock-only build configured PC2");
    teardown(&s);
}

/// Every scenario but the clock-only one runs on both builds, as the Robot
/// suite does with BRAKE:True.
const IMAGES: [&str; 2] = [SIM, BRAKE];

fn prepare_image(image: &str) -> Option<Sim> {
    if image == BRAKE { prepare_brake() } else { prepare(image) }
}

fn prepare_brake() -> Option<Sim> {
    prepare_with(BRAKE, |o| {
        o.host_step_ms = 0;
        o.fan.brake_enabled = true;
    })
}

#[test]
fn s1_door_open_stops_the_clock_then_asserts_the_brake_within_50_ms() {
    let Some(mut s) = prepare_brake() else { return };
    start_healthy_fan(&mut s);
    assert!(!s.b.fan.borrow().brake_asserted(), "S1: brake asserted while running");
    let pressed = s.now_us();
    s.b.set_door(true);
    s.run_ms(50);
    assert_eq!(s.clock(), 0);
    let f = s.b.fan.borrow();
    assert!(f.brake_asserted(), "S1: brake not asserted after door open");
    assert!(f.last_stop_us - pressed <= 50_000);
    assert!(f.last_brake_assert_us - pressed <= 50_000);
    assert!(f.last_brake_assert_us >= f.last_stop_us, "S1: brake asserted before clock stopped");
    drop(f);
    teardown(&s);
}

#[test]
fn s1_brake_stays_asserted_from_boot_until_the_first_run() {
    let Some(mut s) = prepare_brake() else { return };
    s.b.set_door(true);
    s.run_ms(1000);
    assert_eq!(s.episodes(), 0);
    assert!(s.b.fan.borrow().brake_asserted(), "S1: brake released at boot");
    assert_eq!(s.b.fan.borrow().brake_edges, 0);
    assert_eq!((s.read32(0x4002_0800) >> 4) & 3, 1, "S1: brake line is not driven by the firmware");
    s.b.set_door(false);
    s.wait_for_clock(DEMAND_HZ, FIRST_START_MS).unwrap();
    let f = s.b.fan.borrow();
    assert!(!f.brake_asserted(), "S1: brake still asserted while running");
    assert_eq!(f.brake_edges, 1);
    assert!(f.last_brake_release_us <= f.last_start_us, "S1: brake released after clock started");
    drop(f);
    teardown(&s);
}

#[test]
fn s2_stall_stop_asserts_the_brake() {
    let Some(mut s) = prepare_brake() else { return };
    s.b.set_stalled(true);
    assert_first_stall_stops(&mut s);
    assert!(s.b.fan.borrow().brake_asserted(), "S2: brake not asserted after stall");
    teardown(&s);
}

#[test]
fn s7_unknown_parameters_never_run() {
    let Some(mut s) = prepare("PEMU_APP3H_PARAMS_UNKNOWN_ELF") else { return };
    s.run_ms(10_000);
    assert_eq!(s.episodes(), 0);
    assert_eq!(s.clock(), 0);
    assert!(s.log_contains("motor: hz=0 inhibit=8 stall=0"), "log: {:?}", s.log());
}
