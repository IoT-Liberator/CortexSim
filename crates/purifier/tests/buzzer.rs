//! sim/renode/tests/buzzer.robot. Renode samples the TIM8 registers; here
//! the buzzer is the waveform on PC8 (TIM8_CH3): sounding = the pin
//! toggles.

mod common;
use common::*;

const SIM: &str = "PEMU_APP3H_SIM_ELF";
const BOOT_EXTRA_MS: u64 = 2000;

fn set_ok(s: &mut Sim, siid: u32, piid: u32, v: &str) {
    assert_eq!(s.host_set(siid, piid, v), 0, "buzzer: {siid}:{piid} {v} refused");
}

/// A 100 ms back press, sampled every 5 ms from the press.
fn press_back_and_sample(s: &mut Sim) -> Vec<bool> {
    s.button(true);
    let mut v = s.sample_buzzer(100, 5);
    s.button(false);
    v.extend(s.sample_buzzer(400, 5));
    v
}

fn silent(s: &mut Sim, ms: u64, step: u64, msg: &str) {
    let t0 = s.b.now_ps();
    let v = s.sample_buzzer(ms, step);
    if v.contains(&true) {
        let b = s.b.buzzer.borrow();
        let h: Vec<_> = b.history.iter().rev().take(4).map(|(t, w)| ((*t as i64 - t0 as i64) / 1_000_000, w.freq_hz() as u32)).collect();
        panic!("{msg}: samples {v:?}; last changes (us from the window, Hz) {h:?}; log tail {:?}", s.log().iter().rev().take(4).collect::<Vec<_>>());
    }
}

#[test]
fn silent_at_startup_and_timer_has_the_expected_frequency() {
    let Some(mut s) = prepare_link(SIM) else { return };
    silent(&mut s, 1000, 10, "buzzer: sounded at startup");
    let (psc, arr) = (s.read32(0x4001_0428), s.read32(0x4001_042C));
    let hz = 56e6 / ((psc + 1) as f64 * (arr + 1) as f64);
    assert!((3090.0..=3110.0).contains(&hz), "buzzer: wrong frequency {hz}");
    // And on the pin: the first chirp's tone.
    s.button(true);
    let mut f = 0.0;
    for _ in 0..100 {
        s.run_ms(1);
        f = s.b.buzzer.borrow().freq_hz();
        if f > 0.0 {
            break;
        }
    }
    s.button(false);
    assert!((3090.0..=3110.0).contains(&f), "buzzer: pin tone {f} Hz");
}

#[test]
fn a_button_chirps_without_a_link_and_with_buzzer_enabled() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.run_ms(300);
    let n = press_back_and_sample(&mut s).iter().filter(|&&b| b).count();
    assert!((8..=18).contains(&n), "buzzer: offline chirp duration incorrect ({n})");
    s.establish();
    set_ok(&mut s, 5, 1, "true");
    let n = press_back_and_sample(&mut s).iter().filter(|&&b| b).count();
    assert!((8..=18).contains(&n), "buzzer: enabled chirp duration incorrect ({n})");
    // The chirp length on the pin, exactly.
    let b = s.b.buzzer.borrow();
    let last_on = b.history.iter().rev().find(|h| matches!(h.1, cortexsim_core::f4::Wave::Periodic { .. })).unwrap().0;
    eprintln!("chirp: {} us of tone", b.toggling_ps(last_on, u64::MAX) / 1_000_000);
}

#[test]
fn buzzer_setting_suppresses_chirps_but_not_presses() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.establish();
    set_ok(&mut s, 5, 1, "false");
    let before = s.key_counts();
    assert!(!press_back_and_sample(&mut s).contains(&true), "buzzer: chirp despite disabled setting");
    assert!(!key_events_between(before, s.key_counts()).is_empty(), "buzzer: the press was not recognised");
}

#[test]
fn update_hold_silences_the_panel() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.establish();
    // Renode starts at once. Here the EEPROM read-out (blocking, at the
    // 100 kHz bus rate, the first ~2 s) keeps the control task from the
    // line for ~18 ms, past the first silent sample: start after it
    // (docs/RENODE_COMPARISON.md, EEPROM read-out bus time).
    s.host_run(BOOT_EXTRA_MS);
    set_ok(&mut s, 5, 1, "true");
    s.host_silent(true);
    let now = s.host_now();
    s.host_wait_line("get_down", 2000, Some(now)).unwrap();
    s.button(true);
    let mut sounding = false;
    // Renode: 20 x 2 ms. The press is seen after the 30 ms debounce at a
    // 10 ms poll, so the chirp starts 30-40 ms after the press plus the
    // panel's reaction; here 43 ms (docs/RENODE_COMPARISON.md).
    for _ in 0..30 {
        s.run_ms(2);
        sounding = s.buzzer_sounding();
        if sounding {
            break;
        }
    }
    assert!(sounding, "buzzer: the press did not chirp");
    s.host_write_raw("down update_fw");
    // Renode: 10 ms. The press redraws the panel, a 6 KiB frame sent with
    // blocking SPI at 7 MHz (SPI2 BR=/4 of 28 MHz), which holds the beep
    // task for ~10 ms; the tone stops ~14.4 ms after the line here. Renode's
    // SPI takes no time (docs/RENODE_COMPARISON.md).
    s.run_ms(20);
    silent(&mut s, 30, 2, "buzzer: tone during update hold");
    s.button(false);
    silent(&mut s, 100, 10, "buzzer: tone during update hold");
    s.button(true);
    silent(&mut s, 100, 10, "buzzer: tone during update hold");
    s.button(false);
    silent(&mut s, 400, 10, "buzzer: tone during update hold");
    // Not in buzzer.robot: the hand-over then resets the chip (stock
    // flag protocol) and the core waits, as under the stock loader.
    s.run_ms(1500);
    assert_eq!(s.b.reset_log.len(), 1, "update: no system reset after update_fw");
    assert_eq!(s.read32(0x0800_8000) & 0xFF, 1, "update: flag byte not programmed");
    assert_eq!(s.read32(0xE000_ED08), 0, "update: VTOR not at its reset value");
    assert_eq!(s.read32(0x4000_0C2C), 0xFFFF_FFFF, "update: TIM5 ARR not at its reset value");
    assert!(!s.buzzer_sounding());
}

#[test]
fn the_fan_clock_is_unchanged_by_buzzer_requests() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.establish();
    s.wait_for_clock(1000, 4000).expect("buzzer: fan did not start");
    set_ok(&mut s, 5, 1, "true");
    s.button(true);
    s.run_ms(100);
    s.button(false);
    for _ in 0..50 {
        s.host_run(10);
        assert_eq!(s.clock(), 1000);
    }
}
