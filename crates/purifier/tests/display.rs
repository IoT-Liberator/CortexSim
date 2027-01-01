//! The SSD1327 panel on SPI2. Frames are
//! compared with the firmware repository's goldens (PEMU_GOLDEN_UI) pixel
//! for pixel and written as PNG for review.

mod common;
use common::*;

const SIM: &str = "PEMU_APP3H_SIM_ELF";

fn frame(s: &Sim) -> Vec<u8> {
    s.b.oled.borrow().ram_frame(96)
}

fn save(s: &Sim, name: &str) -> Vec<u8> {
    let f = frame(s);
    let png = cortexsim_purifier::devices::ssd1327::png_gray8(128, 96, &f);
    let path = frame_dir().join(format!("display-{name}.png"));
    std::fs::write(&path, png).unwrap();
    eprintln!("frame {name}: {}", path.display());
    f
}

fn should_match_golden(f: &[u8], name: &str) {
    let Some(g) = golden(name) else { return };
    let diff = f.iter().zip(&g).filter(|(a, b)| a != b).count();
    assert_eq!(diff, 0, "display: frame differs from golden {name} in {diff} pixels");
}

fn region(f: &[u8], x0: usize, y0: usize, x1: usize, y1: usize) -> Vec<u8> {
    (y0..=y1).flat_map(|y| (x0..=x1).map(move |x| f[y * 128 + x])).collect()
}

fn region_should_match_golden(f: &[u8], name: &str, r: (usize, usize, usize, usize)) {
    let Some(g) = golden(name) else { return };
    let (a, b) = (region(f, r.0, r.1, r.2, r.3), region(&g, r.0, r.1, r.2, r.3));
    let diff = a.iter().zip(&b).filter(|(a, b)| a != b).count();
    assert_eq!(diff, 0, "display: region {r:?} differs from golden {name} in {diff} pixels");
}

fn wait_for_oled(s: &mut Sim, on: bool, contrast: u8, failure: &str) {
    for _ in 0..50 {
        s.host_run(20);
        let o = s.b.oled.borrow();
        if o.on == on && (!on || o.contrast == contrast) {
            return;
        }
    }
    let o = s.b.oled.borrow();
    panic!("{failure} (on {}, contrast {:#x})", o.on, o.contrast);
}

fn set_ok(s: &mut Sim, siid: u32, piid: u32, v: &str) {
    assert_eq!(s.host_set(siid, piid, v), 0, "display: {siid}:{piid} {v} refused");
}

#[test]
fn panel_starts_like_stock_and_shows_the_boot_screen() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.run_ms(300);
    assert!(s.pin_out(2, 6), "display: reset not released");
    assert!(s.pin_out(1, 12), "display: chip select left active");
    {
        let o = s.b.oled.borrow();
        assert!(o.on, "display: panel not switched on");
        assert_eq!(o.contrast, 0x80, "display: bright contrast differs from stock");
        for (name, v, want) in [
            ("Remap", o.remap, 0x42),
            ("StartLine", o.start_line, 0),
            ("Offset", o.offset, 0x60),
            ("Mux", o.mux, 0x5F),
            ("ColStart", o.col_start, 0),
            ("ColEnd", o.col_end, 63),
            ("RowStart", o.row_start, 0),
            ("RowEnd", o.row_end, 95),
        ] {
            assert_eq!(v, want, "display: {name} is {v:#x}");
        }
        assert_eq!(o.unknown_commands, 0);
        assert_eq!(o.data_bytes, 12288, "display: two full frames expected after start");
        assert_eq!(o.ignored_bytes, 0, "display: bytes clocked with CS high or in reset");
    }
    let boot = save(&s, "boot");
    should_match_golden(&boot, "boot");
    s.run_ms(2000);
    let main = save(&s, "main");
    assert_ne!(boot, main, "display: the two frames are the same");
    let lit = main.iter().filter(|&&p| p != 0).count();
    assert!(lit > 200, "display: main screen almost empty ({lit} lit pixels)");
    // The panel's own view (offset 0x60, 96 rows, remap 0x42) of the
    // boot frame, for review.
    // The 3H panel's wiring is not documented; it is taken to match the
    // stock settings (remap 0x42, offset 0x60), so that the rows show as the
    // firmware addresses them.
    let panel = s.b.oled.borrow().panel_frame();
    std::fs::write(frame_dir().join("display-main-panel.png"), cortexsim_purifier::devices::ssd1327::png_gray8(128, panel.len() / 128, &panel)).unwrap();
}

#[test]
fn panel_follows_brightness_and_power() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.establish();
    s.host_run(2000);
    wait_for_oled(&mut s, true, 0x80, "display: not bright at start");
    set_ok(&mut s, 6, 1, "1");
    wait_for_oled(&mut s, true, 0x10, "display: dim not applied");
    set_ok(&mut s, 6, 1, "2");
    wait_for_oled(&mut s, false, 0, "display: brightness off left the panel on");
    set_ok(&mut s, 6, 1, "0");
    wait_for_oled(&mut s, true, 0x80, "display: bright not restored");
    set_ok(&mut s, 2, 2, "false");
    wait_for_oled(&mut s, false, 0, "display: panel stayed on with the purifier off");
    set_ok(&mut s, 2, 2, "true");
    wait_for_oled(&mut s, true, 0x80, "display: panel not back on with power");
}

#[test]
fn a_touch_leaves_the_panel_dark_while_powered_off() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.establish();
    s.host_run(2000);
    wait_for_oled(&mut s, true, 0x80, "display: not bright at start");
    set_ok(&mut s, 2, 2, "false");
    wait_for_oled(&mut s, false, 0, "display: panel stayed on with the purifier off");
    s.touch(true);
    s.run_ms(200);
    s.touch(false);
    for _ in 0..25 {
        s.run_ms(20);
        assert!(!s.b.oled.borrow().on, "display: a touch lit the panel with the purifier off");
    }
}

#[test]
fn pairing_code_is_drawn_and_hidden() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.establish();
    s.host_run(2000);
    wait_for_oled(&mut s, true, 0x80, "display: not bright at start");
    set_ok(&mut s, 6, 1, "2");
    wait_for_oled(&mut s, false, 0, "display: brightness 0 left the panel on");
    set_ok(&mut s, 91, 20, "\"300,34970112332,MT:Y.K9042C00KA0648G00\"");
    wait_for_oled(&mut s, true, 0x80, "display: pairing code not shown bright");
    let qr = save(&s, "qr");
    should_match_golden(&qr, "qr_pairing");
    set_ok(&mut s, 91, 20, "\"\"");
    wait_for_oled(&mut s, false, 0, "display: panel stayed on after the code was hidden");
}

#[test]
fn a_window_without_a_code_marks_the_main_screen() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.establish();
    s.host_run(2000);
    wait_for_oled(&mut s, true, 0x80, "display: not bright at start");
    let caps: u32 = s.host_get(91, 2).parse().unwrap();
    assert_ne!(caps & 32, 0, "display: capability bit 32 (window indicator) missing");
    let r = (42, 80, 86, 95);
    let before = save(&s, "plain");
    region_should_match_golden(&before, "main_pm12", r);
    set_ok(&mut s, 91, 20, "\"300\"");
    s.host_run(300);
    let marked = save(&s, "window");
    region_should_match_golden(&marked, "main_window_300", r);
    assert!(s.b.oled.borrow().on, "display: panel went off with the mark");
    set_ok(&mut s, 91, 20, "\"\"");
    s.host_run(300);
    let after = save(&s, "hidden");
    region_should_match_golden(&after, "main_pm12", r);
}

#[test]
fn identify_beeps_once_and_blinks_the_dark_panel() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.establish();
    s.host_run(2000);
    let caps: u32 = s.host_get(91, 2).parse().unwrap();
    assert_ne!(caps & 64, 0, "display: capability bit 64 (identify) missing");
    set_ok(&mut s, 5, 1, "false");
    set_ok(&mut s, 6, 1, "2");
    wait_for_oled(&mut s, false, 0, "display: brightness off left the panel on");
    set_ok(&mut s, 91, 21, "3");
    let (mut beep, mut panel) = (vec![], vec![]);
    for _ in 0..60 {
        s.host_run(20);
        beep.push(s.buzzer_sounding());
        panel.push(s.b.oled.borrow().on);
    }
    let beeped = beep.iter().filter(|&&b| b).count();
    assert!((2..=12).contains(&beeped), "display: identify chirp missing or too long ({beeped} samples)");
    let changes = panel.windows(2).filter(|w| w[0] != w[1]).count();
    assert!(changes >= 2, "display: panel did not blink ({panel:?})");
    assert!(panel.contains(&true), "display: identify left the panel dark");
    s.host_run(2000);
    wait_for_oled(&mut s, false, 0, "display: identify did not end");
    set_ok(&mut s, 91, 21, "60");
    s.host_run(300);
    set_ok(&mut s, 91, 21, "0");
    wait_for_oled(&mut s, false, 0, "display: identify 0 did not stop");
    s.host_run(1200);
    assert!(!s.b.oled.borrow().on, "display: panel lit after identify 0");
    assert_eq!(s.host_set(91, 21, "601"), -4005, "display: 601 s accepted");
}

#[test]
fn a_malformed_pairing_code_is_refused() {
    let Some(mut s) = prepare_link(SIM) else { return };
    s.establish();
    s.host_run(2000);
    set_ok(&mut s, 6, 1, "2");
    wait_for_oled(&mut s, false, 0, "display: brightness off left the panel on");
    for bad in ["\"300,34970112332\"", "\"x,34970112332,MT:Y.K9042C00KA0648G00\"", "\"300,1234,MT:Y.K9042C00KA0648G00\""] {
        assert_eq!(s.host_set(91, 20, bad), -4005, "display: {bad} not refused as out of range");
    }
    s.host_run(300);
    assert!(!s.b.oled.borrow().on, "display: a refused code lit the panel");
}
