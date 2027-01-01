//! The stock v17 controller image (loader plus application) on the 3H
//! board. The image is private and never vendored: PEMU_V17_FLASH names a
//! full 512 KiB flash read-out; without it the tests are ignored, and with
//! `--include-ignored` they fail.
//!
//! These cover the models the stock image needs and the 3H application
//! build does not: the boot alias at address 0, the DMA streams of the
//! MIIO link and the particle sensor, the RTC on the LSI, the independent
//! watchdog and the TIM8/SPI2 configurations it writes. Every run is
//! strict: an unmapped or unmodelled access fails the test.

mod common;
use common::*;

const VAR: &str = "PEMU_V17_FLASH";

const DMA2: u32 = 0x4002_6400;
const USART6_DR: u32 = 0x4001_1404;
const RTC_TR: u32 = 0x4000_2800;

/// Stream `n` register `reg` of DMA2.
fn dma2(n: u32, reg: u32) -> u32 {
    DMA2 + 0x10 + 0x18 * n + reg
}

/// Seconds of the day in an RTC_TR value.
fn tr_seconds(tr: u32) -> u32 {
    let d = |v: u32| (v >> 4) * 10 + (v & 0xF);
    d((tr >> 16) & 0x3F) * 3600 + d((tr >> 8) & 0x7F) * 60 + d(tr & 0x7F)
}

#[test]
#[ignore = "needs PEMU_V17_FLASH"]
fn boots_through_its_loader_and_announces_itself_on_the_link() {
    let mut s = prepare_flash(VAR);
    s.run_ms(3000);
    let lines: Vec<&str> = s.b.host.lines.iter().map(|l| l.1.as_str()).collect();
    assert!(lines.contains(&"mcu_version 0017"), "link lines {lines:?}");
    assert!(lines.contains(&"get_down"), "the application polls the link: {lines:?}");
    assert!(!s.text_log().is_empty(), "debug log on USART2");
    assert!(s.b.reset_log.is_empty(), "no reset: {:?}", s.b.reset_log);
    // The link's receive side runs on DMA2 stream 2 (USART1, channel 4).
    let cr = s.read32(dma2(2, 0x00));
    assert_eq!(cr & 0x0E00_0001, 0x0800_0001, "stream 2 enabled on channel 4: {cr:#x}");
    assert_eq!(s.read32(dma2(2, 0x08)), 0x4001_1004, "from USART1_DR");
}

#[test]
#[ignore = "needs PEMU_V17_FLASH"]
fn powers_on_from_the_link_and_reads_the_particle_sensor_through_dma() {
    let mut s = prepare_flash(VAR);
    // A set during the display start-up is acknowledged and then lost
    // (docs/SCENARIO_TIMING.md); wait until the start-up is over.
    s.run_ms(12_000);
    assert_eq!(s.host_get(2, 2), "false", "starts off");
    assert_eq!(s.host_set(2, 2, "true"), 0);
    s.run_ms(30_000);
    assert!(s.clock() > 0, "fan driven after power on");
    let pms = s.b.pms.borrow().frames_sent;
    assert!(pms > 20, "sensor streaming: {pms} frames");
    let cr = s.read32(dma2(1, 0x00));
    assert_eq!(cr & 0x0E00_0001, 0x0A00_0001, "stream 1 enabled on channel 5: {cr:#x}");
    assert_eq!(s.read32(dma2(1, 0x08)), USART6_DR);
    // The sensor sends PM2.5 86 (raw); the property reports the stock
    // correction of it, so neither the boot default (20) nor 0.
    let pm: i64 = s.host_get(3, 6).parse().expect("pm2.5 number");
    assert!(pm > 20 && pm < 86, "pm2.5 {pm}");
}

#[test]
#[ignore = "needs PEMU_V17_FLASH"]
fn feeds_the_watchdog_and_keeps_the_rtc_running() {
    let mut s = prepare_flash(VAR);
    s.run_ms(5000);
    let t0 = tr_seconds(s.read32(RTC_TR));
    s.run_ms(20_000);
    let t1 = tr_seconds(s.read32(RTC_TR));
    // With the 32.768 kHz prescalers on the 32 kHz LSI a second lasts
    // 1.024 s, so 20 s show as 19 or 20.
    assert!((19..=20).contains(&(t1 - t0)), "RTC seconds on the LSI ({t0} -> {t1})");
    // The image starts the independent watchdog (about 4 s timeout) and
    // must keep it fed.
    assert!(s.b.reset_log.is_empty(), "no reset: {:?}", s.b.reset_log);
}

#[test]
#[ignore = "needs PEMU_V17_FLASH"]
fn reads_the_filter_tag_behind_its_password() {
    let mut s = prepare_flash(VAR);
    s.b.rfid.borrow_mut().tag = Some(cortexsim_purifier::devices::filter_tag([0x04, 0x31, 0x41, 0x59, 0x26, 0x53, 0x58], cortexsim_purifier::devices::Password::Any));
    s.run_ms(12_000);
    assert_eq!(s.host_set(2, 2, "true"), 0);
    s.run_ms(10_000);
    let r = s.b.rfid.borrow();
    let t = r.tag.as_ref().expect("a tag");
    assert!(t.auths > 0 && t.failed_auths == 0 && t.reads > 0, "read {} times, {} passwords taken, {} transceives, {} starts refused", t.reads, t.auths, r.transceives, r.nacked_starts);
}
