//! The three air-quality LEDs (no Renode suite; aqi_led.rs): the PM2.5
//! band lights LED 0 (PA6, TIM13), 1 (PA7, TIM14) or 2 (PB0, TIM3 CH3) at
//! 10 % duty bright, 3 % dim, none with the display off. Read from the pin
//! waveforms. In Auto the curve is active and the LED follows its bands
//! of the one-minute PM2.5 mean (spec §3.7), so a change of air shows
//! within about a minute.

mod common;
use common::*;

const SIM: &str = "PEMU_APP3H_SIM_ELF";

fn lit(s: &Sim) -> Vec<(usize, u32)> {
    s.b.leds
        .iter()
        .enumerate()
        .filter_map(|(i, l)| {
            let d = l.borrow().duty();
            (d > 0.0).then_some((i, (d * 100.0).round() as u32))
        })
        .collect()
}

fn wait_leds(s: &mut Sim, want: &[(usize, u32)], failure: &str) {
    wait_leds_ms(s, want, 4000, failure)
}

fn wait_leds_ms(s: &mut Sim, want: &[(usize, u32)], ms: u64, failure: &str) {
    for _ in 0..ms / 100 {
        if lit(s) == want {
            return;
        }
        s.host_run(100);
    }
    let pm = s.host_get(3, 6);
    let mode = s.host_get(2, 5);
    panic!("{failure}: lit (LED, duty %) {:?}; 3:6 {pm}, mode {mode}", lit(s));
}

fn set_ok(s: &mut Sim, siid: u32, piid: u32, v: &str) {
    assert_eq!(s.host_set(siid, piid, v), 0, "leds: {siid}:{piid} {v} refused");
}

#[test]
fn the_pm_band_picks_the_led_and_brightness_its_duty() {
    let Some(mut s) = prepare_link(SIM) else { return };
    // Header 0x43: readings reported as sent (no 0x42 correction).
    s.b.pms.borrow_mut().header = 0x43;
    s.b.pms.borrow_mut().pm25 = 10;
    s.establish();
    wait_leds(&mut s, &[(0, 10)], "leds: clean air not green at 10 %");
    s.b.pms.borrow_mut().pm25 = 130;
    wait_leds_ms(&mut s, &[(1, 10)], 90_000, "leds: 130 ug/m3 not orange");
    s.b.pms.borrow_mut().pm25 = 300;
    wait_leds_ms(&mut s, &[(2, 10)], 90_000, "leds: 300 ug/m3 not red");
    set_ok(&mut s, 6, 1, "1");
    wait_leds(&mut s, &[(2, 3)], "leds: dim not 3 %");
    set_ok(&mut s, 6, 1, "2");
    wait_leds(&mut s, &[], "leds: lit with the display off");
    set_ok(&mut s, 6, 1, "0");
    wait_leds(&mut s, &[(2, 10)], "leds: not back at 10 %");
    set_ok(&mut s, 2, 2, "false");
    wait_leds(&mut s, &[], "leds: lit with the purifier off");
}

#[test]
fn the_leds_are_pwm_not_levels() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.b.pms.borrow_mut().pm25 = 10;
    s.establish();
    wait_leds(&mut s, &[(0, 10)], "leds: clean air not green");
    let l = s.b.leds[0].borrow();
    assert!(l.toggling(), "leds: LED 0 is a level, not a waveform");
    eprintln!("LED 0: {:.1} Hz", l.freq_hz());
}
