//! sim/renode/tests/filter.robot: filter use and life (4:5 hours, 4:3
//! percent) from the EEPROM, and how the air wears the filter.

mod common;
use common::*;
use std::collections::BTreeSet;

const SIM: &str = "PEMU_APP3H_SIM_ELF";

fn seed_word(s: &Sim, offset: usize, value: u32) {
    let mut ee = s.b.ee.borrow_mut();
    for (i, b) in value.to_le_bytes().into_iter().enumerate() {
        ee.poke(offset + i, b);
    }
}

fn seed_filter(s: &Sim, used: u32, max: u32) {
    seed_word(s, 0x0244, used);
    seed_word(s, 0x0298, max);
}

/// Runs `duration` ms, reads 4:5 and 4:3 at the end, and returns every
/// value of each since `since` (reports and reads).
fn collect_filter(s: &mut Sim, since: u64, duration: u64) -> (Vec<i64>, Vec<i64>) {
    s.host_run(duration);
    s.host_get(4, 5);
    s.host_get(4, 3);
    let parse = |v: Vec<String>| v.iter().map(|x| x.parse().unwrap()).collect::<Vec<i64>>();
    (parse(s.b.host.values_since(4, 5, since)), parse(s.b.host.values_since(4, 3, since)))
}

fn only_filter(s: &mut Sim, since: u64, duration: u64, hours: i64, pct: i64, failure: &str) {
    let (h, p) = collect_filter(s, since, duration);
    assert!(!h.is_empty(), "{failure} (no 4:5)");
    let hs: BTreeSet<_> = h.iter().copied().collect();
    let ps: BTreeSet<_> = p.iter().copied().collect();
    assert!(hs == BTreeSet::from([hours]) && ps == BTreeSet::from([pct]), "{failure} (4:5 {h:?}, 4:3 {p:?})");
}

fn set_manual_level(s: &mut Sim, level: u32) {
    assert_eq!(s.host_set(2, 5, "3"), 0, "filter: manual mode refused");
    assert_eq!(s.host_set(2, 4, &level.to_string()), 0, "filter: level refused");
}

/// Wear follows the PM2.5 class of the air, not the fan level: header 0x43
/// frames are reported raw, so `pm` is the value the firmware classifies.
fn wear_window(s: &mut Sim, used: u32, pm: u16, level: u32, early: u64, later: u64) {
    seed_filter(s, used, 3500);
    s.b.pms.borrow_mut().header = 0x43;
    s.b.pms.borrow_mut().pm25 = pm;
    s.establish();
    set_manual_level(s, level);
    let (h, p) = collect_filter(s, 0, early);
    assert!(h.contains(&100), "wear: initial hour missing");
    assert!(p.contains(&97), "wear: initial life missing");
    assert!(!h.contains(&101), "wear: advanced too early");
    let since = s.host_now();
    let (h, _) = collect_filter(s, since, later);
    assert!(h.contains(&101), "wear: next hour missing");
}

#[test]
fn stored_filter_values_are_reported() {
    let Some(mut s) = prepare_link(SIM) else { return };
    seed_filter(&s, 360_000, 3500);
    s.establish();
    only_filter(&mut s, 0, 3000, 100, 97, "seed: stored values missing");
}

#[test]
fn heavy_air_wears_at_twice_the_rate() {
    let Some(mut s) = prepare_link(SIM) else { return };
    // PM2.5 200 is above 150. The first second, before a reading, counts
    // light: shorter than the early-window margin. The lowest level shows
    // the fan speed does not decide the class.
    wear_window(&mut s, 363_580, 200, 1, 7000, 7000);
}

#[test]
fn medium_air_wears_at_one_and_a_half_times_the_rate() {
    let Some(mut s) = prepare_link(SIM) else { return };
    // PM2.5 100: above the default "good" threshold 75, at most 150.
    wear_window(&mut s, 363_570, 100, 2, 16_000, 8000);
}

#[test]
fn clean_air_wears_at_the_base_rate() {
    let Some(mut s) = prepare_link(SIM) else { return };
    // PM2.5 20 at the highest level: still light.
    wear_window(&mut s, 363_590, 20, 3, 7000, 7000);
}

#[test]
fn a_stopped_fan_does_not_wear_the_filter() {
    let Some(mut s) = prepare_link(SIM) else { return };
    seed_filter(&s, 363_590, 3500);
    s.establish();
    assert_eq!(s.host_set(2, 2, "false"), 0, "stopped: power off refused");
    let (h, _) = collect_filter(&mut s, 0, 20_000);
    assert!(h.contains(&100), "stopped: initial hour missing");
    assert!(!h.contains(&101), "stopped: advanced while off");
    s.b.set_door(true);
    assert_eq!(s.host_set(2, 2, "true"), 0, "stopped: power on refused");
    let since = s.host_now();
    let (h, _) = collect_filter(&mut s, since, 20_000);
    assert!(!h.contains(&101), "stopped: advanced with door open");
    // Two-sided: with the door closed again the same demand does wear the filter.
    s.b.set_door(false);
    let since = s.host_now();
    let (h, _) = collect_filter(&mut s, since, 16_000);
    assert!(h.contains(&101), "stopped: no wear after the door closed");
}

#[test]
fn an_unrecognised_eeprom_gives_no_filter_values() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.b.ee.borrow_mut().blank();
    s.establish();
    s.host_run(5000);
    assert_eq!(s.host_get(4, 5), "-4004", "unknown: 4:5 has a value");
    assert_eq!(s.host_get(4, 3), "-4004", "unknown: 4:3 has a value");
}

#[test]
fn an_out_of_range_filter_life_falls_back_to_the_default() {
    let Some(mut s) = prepare_link(SIM) else { return };
    seed_filter(&s, 1_260_000, 0);
    s.establish();
    only_filter(&mut s, 0, 3000, 350, 90, "seed: default life missing");
}

#[test]
fn an_exhausted_filter_reports_zero() {
    let Some(mut s) = prepare_link(SIM) else { return };
    seed_filter(&s, 7_203_600, 2000);
    s.establish();
    only_filter(&mut s, 0, 3000, 2001, 0, "seed: exhausted life missing");
}
