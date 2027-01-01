//! Register-level tests of the GD32F30x models. Expected values come from
//! the user manual (UM) and the datasheet (DS), cited per test.

use super::*;
use crate::chip::{GD32F303RC, GD32F303RE};
use crate::cpu::mem::Memory;
use crate::soc::{SpiDevice, Wave};
use crate::mcu::{Mcu, Stop};
use std::rc::Rc;

const RCU: u32 = 0x4002_1000;
const FMC: u32 = 0x4002_2000;
const GPIOA: u32 = 0x4001_0800;
const GPIOB: u32 = 0x4001_0C00;
const GPIOC: u32 = 0x4001_1000;
const AFIO: u32 = 0x4001_0000;
const EXTI: u32 = 0x4001_0400;
const PMU: u32 = 0x4000_7000;
const RTC: u32 = 0x4000_2800;
const BKP: u32 = 0x4000_6C00;
const CRC: u32 = 0x4002_3000;
const DMA0: u32 = 0x4002_0000;
const DMA1: u32 = 0x4002_0400;
const USART0: u32 = 0x4001_3800;
const UART3: u32 = 0x4000_4C00;
const UART4: u32 = 0x4000_5000;
const SPI0: u32 = 0x4001_3000;
const I2C0: u32 = 0x4000_5400;
const ADC0: u32 = 0x4001_2400;
const ADC1: u32 = 0x4001_2800;
const TIMER0: u32 = 0x4001_2C00;
const TIMER1: u32 = 0x4000_0000;
const TIMER4: u32 = 0x4000_0C00;
const TIMER5: u32 = 0x4000_1000;
const FWDGT: u32 = 0x4000_3000;
const WWDGT: u32 = 0x4000_2C00;
/// Cycles per microsecond on IRC8M.
const US8: u64 = 8;

fn w(m: &Mcu, a: u32, v: u32) {
    m.sys.p.write(&m.sys, a, 4, v);
}
fn r(m: &Mcu, a: u32) -> u32 {
    m.sys.p.read(&m.sys, a, 4)
}
fn errors(m: &Mcu) -> usize {
    m.sys.strict_errors()
}
/// Strict errors `f` causes.
fn reports(m: &Mcu, f: impl FnOnce()) -> usize {
    let n = errors(m);
    f();
    errors(m) - n
}

/// A core spinning in place, with every documented clock gate open.
fn mcu() -> Mcu {
    let m = gated();
    w(&m, RCU + 0x14, 0x14 | 0x43);
    w(&m, RCU + 0x18, 0x7FFD);
    w(&m, RCU + 0x1C, 0x187E_C83F);
    m
}
/// The same with the gates closed, as out of reset.
fn gated() -> Mcu {
    gated_on(&GD32F303RC)
}
fn gated_on(chip: &'static ChipDesc) -> Mcu {
    let mut m = Mcu::new(chip);
    m.stop_on_strict = false;
    let mut img = Vec::new();
    img.extend(0x2000_1000u32.to_le_bytes());
    img.extend(0x0800_0009u32.to_le_bytes());
    img.extend([0xFE, 0xE7]);
    m.load(&img, 0x0800_0000);
    m.start_at_vector_table(0x0800_0000);
    m
}
fn run(m: &mut Mcu, cycles: u64) -> Stop {
    let until = m.now() + cycles;
    m.run_until(until, &mut |_, _| Ok(None))
}
fn go(m: &mut Mcu, cycles: u64) {
    assert_eq!(run(m, cycles), Stop::Reached);
}
fn pending(m: &Mcu, irq: i32) -> bool {
    m.sys.p.nvic.borrow().is_pending(irq)
}

// ---- chip ----------------------------------------------------------------

#[test]
fn the_memory_map_and_identification() {
    let m = mcu();
    // UM 1.5: 256 KiB flash, 48 KiB SRAM.
    assert_eq!(m.mem.read32(0x1FFF_F7E0), 0x0030_0100);
    assert_eq!(m.mem.read16(0x1FFF_F800), 0x5AA5, "unprotected");
    assert_eq!(errors(&m), 0);
    // The boot loader and the SRAM above 48 KiB are not there.
    m.mem.read32(0x1FFF_F000);
    m.mem.read32(0x2000_C000);
    assert_eq!(errors(&m), 2);
}

#[test]
fn every_gate_names_a_peripheral_and_no_bit_twice() {
    for g in GD32F303RC.gates {
        assert!(GD32F303RC.find(g.name).is_some(), "{}", g.name);
        let same = GD32F303RC.gates.iter().filter(|h| (h.reg, h.bit) == (g.reg, g.bit)).count();
        // BKP and RTC share the backup interface clock.
        assert_eq!(same, if matches!(g.name, "BKP" | "RTC") { 2 } else { 1 }, "{}", g.name);
    }
}

#[test]
fn a_closed_gate_drops_accesses_and_reports_them() {
    let m = gated();
    for d in GD32F303RC.periphs.iter().filter(|d| GD32F303RC.gate_of(d.name).is_some()) {
        assert_eq!(reports(&m, || assert_eq!(r(&m, d.base), 0)), 1, "{} read", d.name);
        assert_eq!(reports(&m, || w(&m, d.base + 4, 1)), 1, "{} write", d.name);
    }
    w(&m, RCU + 0x18, 1 << 2);
    assert_eq!(reports(&m, || assert_eq!(r(&m, GPIOA), 0x4444_4444)), 0);
}

#[test]
fn closing_the_gate_of_a_running_block_is_reported() {
    let m = mcu();
    assert_eq!(reports(&m, || w(&m, RCU + 0x1C, 0x187E_C83E)), 0, "TIMER1 stopped");
    w(&m, RCU + 0x1C, 0x187E_C83F);
    w(&m, TIMER1, 1);
    assert_eq!(reports(&m, || w(&m, RCU + 0x1C, 0x187E_C83E)), 1, "TIMER1 counting");
}

#[test]
fn sub_word_accesses_only_where_the_manual_allows_them() {
    let m = mcu();
    let sized = |a, s| {
        reports(&m, || {
            m.sys.p.read(&m.sys, a, s);
        })
    };
    assert_eq!(sized(GPIOA + 8, 2), 1);
    assert_eq!(sized(USART0, 1), 1);
    assert_eq!(sized(USART0 + 4, 1), 0);
    assert_eq!(sized(SPI0 + 0xC, 2), 0);
    assert_eq!(sized(TIMER1 + 0x24, 2), 0);
    assert_eq!(sized(TIMER1 + 0x24, 1), 1);
}

#[test]
fn bit_band_writes_change_one_bit_of_the_word() {
    let m = mcu();
    // RCU_APB2EN bit 8 through its alias, PG clock off and on.
    let alias = 0x4200_0000 + (0x2_1018 << 5) + (8 << 2);
    w(&m, alias, 0);
    assert_eq!(r(&m, RCU + 0x18), 0x7EFD);
    assert_eq!(r(&m, alias), 0);
    w(&m, alias, 1);
    assert_eq!(r(&m, RCU + 0x18), 0x7FFD);
    assert_eq!(errors(&m), 0);
}

// ---- RCU -----------------------------------------------------------------

#[test]
fn the_pll_multiplier_field_of_the_manual() {
    // UM 5.3.2, PLLMF[5:0].
    for (n, f) in [(0, 2), (7, 9), (13, 15), (14, 16), (15, 16), (16, 17), (29, 30), (31, 32), (32, 33), (62, 63), (63, 63)] {
        assert_eq!(rcu::pll_factor(n), f, "PLLMF {n}");
    }
}

#[test]
fn the_adc_prescaler_field_of_the_manual() {
    let apb = [2, 4, 6, 8, 2, 12, 8, 16];
    for (i, d) in apb.iter().enumerate() {
        assert_eq!(rcu::adc_prescaler(i as u32), (*d, false));
    }
    for (i, d) in [5, 6, 10, 20, 5, 6, 10, 20].iter().enumerate() {
        assert_eq!(rcu::adc_prescaler(8 + i as u32), (*d, true));
    }
}

#[test]
fn reset_values_of_the_clock_unit() {
    let m = gated();
    assert_eq!(r(&m, RCU) & 0xFFFF_00FF, 0x83);
    assert_eq!(r(&m, RCU + 0x04), 0);
    assert_eq!(r(&m, RCU + 0x14), 0x14);
    assert_eq!(r(&m, RCU + 0x20), 0x18);
    assert_eq!(r(&m, RCU + 0x24), 0x0C00_0000);
    assert_eq!(r(&m, RCU + 0xC0) & 0x00FF_FFFF, 0);
    assert_eq!(errors(&m), 0);
}

/// 120 MHz from an 8 MHz crystal: PREDV0 = /2, x30.
fn to_120mhz(m: &mut Mcu) {
    w(m, RCU, 0x83 | 1 << 16);
    go(m, 1_790 * US8);
    assert_eq!(r(m, RCU) & (1 << 17), 0, "HXTAL needs 1.8 ms (DS table 4-14)");
    go(m, 20 * US8);
    assert_ne!(r(m, RCU) & (1 << 17), 0);
    // PLLMF = 29: bits 21:18 = 13, bit 27 = 1; APB1 /2; ADC /6 from APB2.
    let cfg = 13 << 18 | 1 << 27 | 1 << 17 | 1 << 16 | 4 << 8 | 2 << 14;
    w(m, RCU + 4, cfg);
    w(m, RCU, 0x83 | 1 << 16 | 1 << 24);
    go(m, 290 * US8);
    assert_eq!(r(m, RCU) & (1 << 25), 0, "lock time");
    go(m, 20 * US8);
    assert_ne!(r(m, RCU) & (1 << 25), 0);
    w(m, RCU + 4, cfg | 2);
    assert_eq!(r(m, RCU + 4), cfg | 2 | 2 << 2, "SCSS follows");
}

#[test]
fn the_pll_reaches_120_mhz_and_the_bus_clocks_follow() {
    let mut m = gated();
    m.sys.p.st.hse_hz.set(8_000_000);
    to_120mhz(&mut m);
    let c = crate::st::Clocks::from(m.sys.p.soc.clocks.borrow().current());
    assert_eq!((c.sysclk, c.hclk, c.pclk1, c.pclk2), (120_000_000, 120_000_000, 60_000_000, 120_000_000));
    // UM: the timer clock is twice PCLK1 when APB1 is divided.
    assert_eq!((c.tim1, c.tim2), (120_000_000, 120_000_000));
    assert_eq!(m.sys.p.gd.adc_hz.get(), 20_000_000);
    assert_eq!(errors(&m), 0);
    // The PLL cannot be stopped or reconfigured while it is the system clock.
    w(&m, RCU, 0x83 | 1 << 16);
    assert_ne!(r(&m, RCU) & (1 << 24), 0);
    let cfg = r(&m, RCU + 4);
    assert_eq!(reports(&m, || w(&m, RCU + 4, cfg ^ 1 << 18)), 1);
    assert_eq!(r(&m, RCU + 4), cfg);
}

#[test]
fn a_missing_crystal_never_becomes_ready() {
    let mut m = gated();
    w(&m, RCU, 0x83 | 1 << 16);
    w(&m, RCU + 4, 1);
    go(&mut m, 100_000 * US8);
    assert_eq!(r(&m, RCU) & (1 << 17), 0);
    assert_eq!(r(&m, RCU + 4) & 0xC, 0, "still IRC8M");
}

#[test]
fn clocks_outside_the_datasheet_limits_are_reported() {
    let mut m = gated();
    // IRC8M/2 x 32 = 128 MHz.
    w(&m, RCU + 4, 15 << 18 | 1 << 27);
    assert_eq!(reports(&m, || w(&m, RCU, 0x83 | 1 << 24)), 1);
    let mut m2 = gated();
    // 108 MHz (x27, PLLMF 26) with APB1 undivided.
    w(&m2, RCU + 4, 10 << 18 | 1 << 27);
    w(&m2, RCU, 0x83 | 1 << 24);
    go(&mut m2, 310 * US8);
    assert_eq!(errors(&m2), 0);
    assert_eq!(reports(&m2, || w(&m2, RCU + 4, 10 << 18 | 1 << 27 | 2)), 1, "PCLK1 above 60 MHz");
    let _ = &mut m;
}

#[test]
fn reserved_and_unmodelled_clock_bits_are_reported() {
    let m = gated();
    for (off, v) in [(0x00, 0x83 | 1 << 19), (0x04, 4 << 24), (0x04, 3), (0x08, 1 << 12), (0x18, 1 << 1), (0x1C, 1 << 6), (0x14, 0x14 | 1 << 3), (0x28, 0)] {
        assert_eq!(reports(&m, || w(&m, RCU + off, v)), 1, "{off:#x} = {v:#x}");
    }
    assert_eq!(reports(&m, || assert_eq!(r(&m, RCU + 0x30), 0)), 1);
}

#[test]
fn a_peripheral_reset_returns_the_block_to_its_reset_state() {
    let m = mcu();
    w(&m, TIMER1 + 0x2C, 1234);
    w(&m, RCU + 0x10, 1);
    w(&m, RCU + 0x10, 0);
    assert_eq!(r(&m, TIMER1 + 0x2C), 0xFFFF);
    assert_eq!(errors(&m), 0);
}

#[test]
fn a_system_reset_adds_its_flag_and_closes_the_gates() {
    let mut m = mcu();
    w(&m, RCU + 0x24, 1 << 24);
    assert_eq!(r(&m, RCU + 0x24), 0, "RSTFC");
    m.system_reset(rcu::SWRSTF, Some(0x0800_0000));
    assert_eq!(r(&m, RCU + 0x24), 1 << 28);
    assert_eq!(r(&m, RCU + 0x18), 0);
    assert_eq!(reports(&m, || w(&m, GPIOA, 0)), 1);
}

// ---- GPIO, AFIO, EXTI ----------------------------------------------------

#[test]
fn gpio_output_and_pulls() {
    let m = mcu();
    // PA0 push-pull 50 MHz, PA1 input with pull, PA2 floating.
    w(&m, GPIOA, 0x4444_4483);
    w(&m, GPIOA + 0x10, 1);
    assert_eq!(r(&m, GPIOA + 0x0C), 1);
    assert_eq!(r(&m, GPIOA + 0x08) & 7, 1, "PA1 pulled down (OCTL 0)");
    w(&m, GPIOA + 0x10, 2);
    assert_eq!(r(&m, GPIOA + 0x08) & 7, 3, "PA1 pulled up (OCTL 1)");
    // Set wins over clear in one BOP write.
    w(&m, GPIOA + 0x10, 0x0001_0001);
    assert_eq!(r(&m, GPIOA + 0x0C) & 1, 1);
    w(&m, GPIOA + 0x14, 1);
    assert_eq!(r(&m, GPIOA + 0x0C), 2);
    assert_eq!(errors(&m), 0);
    assert_eq!(reports(&m, || assert_eq!(r(&m, GPIOA + 0x10), 0)), 1, "BOP is write-only");
    assert_eq!(reports(&m, || w(&m, GPIOA, 0x4444_444C)), 1, "reserved input mode 11");
}

#[test]
fn debug_pins_stay_with_the_debug_port_until_released() {
    let m = mcu();
    // PA15, PB3, PB4 as outputs, driven high.
    w(&m, GPIOA + 4, 0x3444_4444);
    w(&m, GPIOB, 0x4443_3444);
    w(&m, GPIOB + 0x10, 0x18);
    assert_eq!(r(&m, GPIOB + 8) & 0x18, 0x10, "NJTRST pull-up, JTDO floating");
    assert_eq!(r(&m, GPIOA + 8) & 0xE000, 0xA000, "SWDIO and JTDI up, SWCLK down");
    // SWJ_CFG = 010: JTAG off, SWD kept.
    w(&m, AFIO + 4, 2 << 24);
    assert_eq!(r(&m, GPIOB + 8) & 0x18, 0x18);
    assert_eq!(r(&m, GPIOA + 8) & 0xE000, 0x2000, "PA15 now drives 0");
    assert_eq!(r(&m, AFIO + 4), 0, "SWJ_CFG is write-only");
    assert_eq!(errors(&m), 0);
}

#[test]
fn the_lock_sequence_freezes_the_configuration() {
    let m = mcu();
    let lock = GPIOA + 0x18;
    // An interrupted sequence does not lock.
    w(&m, lock, 0x1_0001);
    w(&m, lock, 0x0_0002);
    w(&m, lock, 0x1_0001);
    assert_eq!(r(&m, lock) >> 16, 0);
    w(&m, lock, 0x1_0001);
    w(&m, lock, 0x0_0001);
    w(&m, lock, 0x1_0001);
    assert_eq!(r(&m, lock) >> 16, 0);
    assert_eq!(r(&m, lock) >> 16, 1);
    w(&m, GPIOA, 0x4444_4433);
    assert_eq!(r(&m, GPIOA), 0x4444_4434, "PA0 locked, PA1 not");
}

#[test]
fn exti_takes_edges_from_the_selected_port() {
    let m = mcu();
    let hub = &m.sys.p.st;
    w(&m, AFIO + 0x0C, 1 << 8); // line 6 from PB
    w(&m, EXTI, 1 << 6);
    w(&m, EXTI + 0x0C, 1 << 6); // falling
    hub.drive_pin(&m.sys, 1, 6, Some(true));
    hub.drive_pin(&m.sys, 0, 6, Some(false));
    assert_eq!(r(&m, EXTI + 0x14), 0);
    hub.drive_pin(&m.sys, 1, 6, Some(false));
    assert_eq!(r(&m, EXTI + 0x14), 1 << 6);
    assert!(pending(&m, 23), "EXTI9-5");
    w(&m, EXTI + 0x14, 1 << 6);
    assert_eq!(r(&m, EXTI + 0x14), 0);
    // A software event reads back until PD is cleared.
    w(&m, EXTI + 0x10, 1 << 6);
    assert_eq!((r(&m, EXTI + 0x10), r(&m, EXTI + 0x14)), (1 << 6, 1 << 6));
    w(&m, EXTI + 0x14, 1 << 6);
    assert_eq!(r(&m, EXTI + 0x10), 0);
    assert_eq!(errors(&m), 0);
    assert_eq!(reports(&m, || w(&m, EXTI, 1 << 19)), 1, "line 19 is CL only");
}

// ---- TIMER ---------------------------------------------------------------

/// PWM mode 0 on channel 0: 1 kHz, 25 %.
fn pwm(m: &Mcu, t: u32) {
    w(m, t + 0x28, 7); // 1 MHz
    w(m, t + 0x2C, 999);
    w(m, t + 0x34, 250);
    w(m, t + 0x18, 0x68);
    w(m, t + 0x20, 1);
    w(m, t + 0x14, 1);
    w(m, t, 0x81);
}

#[test]
fn timer_channels_follow_the_afio_remap() {
    let m = mcu();
    pwm(&m, TIMER1);
    let hub = &m.sys.p.st;
    let is_pwm = |port, pin| match hub.pin_wave(port, pin) {
        Wave::Periodic { period_ps, high_ps, .. } => {
            assert_eq!((period_ps, high_ps), (1_000_000_000, 250_000_000));
            true
        }
        _ => false,
    };
    // PA0 and PA15 as alternate push-pull; JTAG released.
    w(&m, GPIOA, 0x4444_444B);
    w(&m, GPIOA + 4, 0xB444_4444);
    w(&m, AFIO + 4, 2 << 24);
    assert!(is_pwm(0, 0) && !is_pwm(0, 15));
    // TIMER1_REMAP = 01: channel 0 moves to PA15.
    w(&m, AFIO + 4, 7 << 24 | 1 << 8);
    assert!(!is_pwm(0, 0) && is_pwm(0, 15));
    // As a plain output the pin does not carry the timer.
    w(&m, GPIOA + 4, 0x3444_4444);
    assert!(!is_pwm(0, 15));
    assert_eq!(errors(&m), 0);
}

/// A PWM output stopped with a period of 0 and started again by writing the
/// next period alone.
#[test]
fn a_period_of_zero_is_left_by_the_next_one() {
    let mut m = mcu();
    w(&m, GPIOA, 0x4444_444B);
    pwm(&m, TIMER1);
    let wave = |m: &Mcu| m.sys.p.st.pin_wave(0, 0);
    run(&mut m, 200_000);
    w(&m, TIMER1 + 0x2C, 0);
    w(&m, TIMER1 + 0x34, 0);
    run(&mut m, 200_000);
    assert_eq!(wave(&m), Wave::Level(false));
    w(&m, TIMER1 + 0x2C, 999);
    w(&m, TIMER1 + 0x34, 250);
    run(&mut m, 200_000);
    assert!(matches!(wave(&m), Wave::Periodic { period_ps: 1_000_000_000, high_ps: 250_000_000, .. }), "{:?}", wave(&m));
    assert_eq!(errors(&m), 0);
}

#[test]
fn two_timers_on_one_pin() {
    let m = mcu();
    w(&m, GPIOA, 0x4444_444B);
    // PA0 is TIMER1 CH0 and TIMER4 CH0: the enabled one drives.
    pwm(&m, TIMER4);
    assert!(matches!(m.sys.p.st.pin_wave(0, 0), Wave::Periodic { .. }));
    assert_eq!(errors(&m), 0);
    assert_ne!(reports(&m, || pwm(&m, TIMER1)), 0, "both drive PA0");
}

#[test]
fn an_advanced_timer_needs_poen() {
    let m = mcu();
    w(&m, GPIOA + 4, 0x4444_444B); // PA8
    pwm(&m, TIMER0);
    assert_eq!(m.sys.p.st.pin_wave(0, 8), Wave::Level(false));
    w(&m, TIMER0 + 0x44, 1 << 15);
    assert!(matches!(m.sys.p.st.pin_wave(0, 8), Wave::Periodic { .. }));
    assert_eq!(errors(&m), 0);
}

#[test]
fn a_basic_timer_has_no_channels() {
    let mut m = mcu();
    w(&m, TIMER5 + 0x2C, 99);
    w(&m, TIMER5 + 0x0C, 1);
    w(&m, TIMER5, 1);
    go(&mut m, 90);
    assert_eq!(r(&m, TIMER5 + 0x10), 0);
    go(&mut m, 20);
    assert_eq!(r(&m, TIMER5 + 0x10), 1);
    assert!(pending(&m, 54));
    assert_eq!(errors(&m), 0);
    assert_eq!(reports(&m, || w(&m, TIMER5 + 0x34, 1)), 1);
    assert_eq!(reports(&m, || assert_eq!(r(&m, TIMER1 + 0x50), 0)), 1, "no such register");
    assert_eq!(reports(&m, || w(&m, TIMER1 + 0x0C, 1 << 8)), 1, "timer DMA");
    assert_eq!(reports(&m, || w(&m, TIMER0 + 0x20, 4)), 1, "complementary output");
}

// ---- DMA, CRC ------------------------------------------------------------

fn channel(ctrl: u32, ch: u32) -> u32 {
    ctrl + 8 + 20 * ch
}

#[test]
fn dma_copies_memory_with_different_widths() {
    let mut m = mcu();
    m.load(&[0x11, 0x22, 0x33, 0x44], 0x2000_0100);
    // 8 -> 32 bits is zero-extended; source is PADDR when DIR is 0.
    let c = channel(DMA1, 3);
    w(&m, c + 4, 4);
    w(&m, c + 8, 0x2000_0100);
    w(&m, c + 12, 0x2000_0200);
    w(&m, c, 1 << 14 | 2 << 10 | 1 << 7 | 1 << 6 | 1 << 1 | 1);
    go(&mut m, 10);
    let out: Vec<u32> = (0..4).map(|i| m.mem.read32(0x2000_0200 + 4 * i)).collect();
    assert_eq!(out, [0x11, 0x22, 0x33, 0x44]);
    assert_eq!(r(&m, DMA1) >> 12 & 0xF, 7, "GIF, FTFIF, HTFIF");
    assert!(pending(&m, 59), "channels 3 and 4 share a vector");
    assert_eq!(r(&m, c) & 1, 1, "CHEN stays set");
    w(&m, DMA1 + 4, 1 << 12);
    assert_eq!(r(&m, DMA1), 0, "GIFC clears all");
    assert_eq!(r(&m, DMA1 + 4), 0, "INTC reads 0");
    assert_eq!(m.sys.p.gd.dma_transfers.borrow().get(&(1, 3, 4)), Some(&1));
    // 32 -> 8 bits keeps the low byte; DIR = 1 reads MADDR.
    w(&m, c, 0);
    w(&m, c + 4, 2);
    w(&m, c + 8, 0x2000_0300);
    w(&m, c + 12, 0x2000_0200);
    w(&m, c, 1 << 14 | 2 << 10 | 1 << 7 | 1 << 6 | 1 << 4 | 1);
    go(&mut m, 10);
    assert_eq!(m.mem.read32(0x2000_0300), 0x2211);
    assert_eq!(errors(&m), 0);
}

#[test]
fn dma_registers_are_protected_while_the_channel_runs() {
    let m = mcu();
    let c = channel(DMA0, 3);
    w(&m, c + 4, 5);
    w(&m, c, 1);
    w(&m, c + 4, 9);
    w(&m, c + 8, 0x1234);
    w(&m, c, 0x81 | 2);
    assert_eq!((r(&m, c + 4), r(&m, c + 8)), (5, 0));
    assert_eq!(r(&m, c), 3, "only the interrupt enable changed");
    assert_eq!(errors(&m), 0);
    assert_eq!(reports(&m, || w(&m, channel(DMA1, 5), 1)), 1, "DMA1 has five channels");
    assert_eq!(reports(&m, || w(&m, channel(DMA0, 6), 3 << 8)), 1, "reserved width");
}

#[test]
fn the_crc_unit_matches_the_known_check_value() {
    let m = mcu();
    // CRC-32/MPEG-2 over the bytes 00 00 00 01 is 0xC704DD7B with an
    // initial value of 0; from 0xFFFFFFFF, word 0 gives 0xC704DD7B.
    w(&m, CRC, 0);
    assert_eq!(r(&m, CRC), 0xC704_DD7B);
    w(&m, CRC + 4, 0x1A5);
    w(&m, CRC + 8, 1);
    assert_eq!((r(&m, CRC), r(&m, CRC + 4)), (0xFFFF_FFFF, 0xA5));
}

// ---- USART ---------------------------------------------------------------

fn uart_on(m: &Mcu, u: u32, extra: u32) {
    w(m, u + 8, 69); // 115200 Bd from 8 MHz
    w(m, u + 0x0C, 1 << 13 | 1 << 3 | 1 << 2 | extra);
}

#[test]
fn usart_dma_receive_and_transmit_on_the_fixed_channels() {
    let mut m = mcu();
    // UART3: receive on DMA1 channel 2, transmit on DMA1 channel 4.
    m.load(b"gd32", 0x2000_0100);
    w(&m, UART3 + 0x14, 0xC0);
    let (rx, tx) = (channel(DMA1, 2), channel(DMA1, 4));
    w(&m, rx + 4, 3);
    w(&m, rx + 8, UART3 + 4);
    w(&m, rx + 12, 0x2000_0200);
    w(&m, rx, 1 << 7 | 1);
    w(&m, tx + 4, 4);
    w(&m, tx + 8, UART3 + 4);
    w(&m, tx + 12, 0x2000_0100);
    w(&m, tx, 1 << 7 | 1 << 4 | 1);
    m.sys.p.st.uart_rx.borrow_mut()[4].extend(*b"abc");
    uart_on(&m, UART3, 0);
    go(&mut m, 4_000);
    let sent: Vec<u8> = m.sys.p.st.uart_tx.borrow()[4].iter().map(|b| b.byte).collect();
    assert_eq!(sent, b"gd32");
    assert_eq!((0..3).map(|i| m.mem.read8(0x2000_0200 + i)).collect::<Vec<_>>(), b"abc");
    assert_eq!(errors(&m), 0);
}

#[test]
fn usart_overrun_keeps_the_first_byte() {
    let mut m = mcu();
    uart_on(&m, USART0, 1 << 5);
    m.sys.p.st.uart_rx.borrow_mut()[1].extend([1u8, 2]);
    m.sys.p.rx_byte(&m.sys, USART0, 0);
    go(&mut m, 1_500);
    assert_eq!(r(&m, USART0) & 0x28, 0x28, "RBNE and ORERR");
    assert!(pending(&m, 37));
    assert_eq!(r(&m, USART0 + 4), 1);
    assert_eq!(r(&m, USART0) & 0x28, 0, "STAT0 then DATA clears ORERR");
    assert_eq!(errors(&m), 0);
}

#[test]
fn the_registers_the_f1_usart_lacks() {
    let m = mcu();
    // CTL3 and RT exist on USART0-2, not on the UARTs.
    w(&m, USART0 + 0x84, 0x55);
    assert_eq!(r(&m, USART0 + 0x84), 0x55);
    assert_eq!((r(&m, USART0 + 0x80), r(&m, USART0 + 0x88)), (0, 0));
    assert_eq!(errors(&m), 0);
    assert_eq!(reports(&m, || w(&m, USART0 + 0x80, 1)), 1, "receiver timeout");
    assert_eq!(reports(&m, || assert_eq!(r(&m, UART3 + 0x80), 0)), 1);
    assert_eq!(reports(&m, || w(&m, USART0 + 0x0C, 1 << 15)), 1, "no OVSMOD bit");
    assert_eq!(r(&m, USART0 + 0x0C), 0);
    assert_eq!(reports(&m, || w(&m, UART4 + 0x14, 1 << 7)), 1, "UART4 has no DMA");
    uart_on(&m, USART0, 0);
    assert_eq!(reports(&m, || w(&m, USART0 + 8, 100)), 1, "BAUD while enabled");
    assert_eq!(r(&m, USART0 + 8), 69);
}

// ---- SPI -----------------------------------------------------------------

struct Echo(Vec<u8>);
impl SpiDevice for Echo {
    fn transfer(&mut self, _: &dyn crate::soc::Context, mosi: u8) -> u8 {
        self.0.push(mosi);
        !mosi
    }
}

fn spi_dev(m: &Mcu) -> Rc<RefCell<Echo>> {
    let d = Rc::new(RefCell::new(Echo(Vec::new())));
    m.sys.p.soc.spi_devs.borrow_mut()[1] = Some(d.clone());
    d
}
const SPI_ON: u32 = 1 << 9 | 1 << 8 | 1 << 6 | 1 << 2;

#[test]
fn spi_frames_take_the_prescaled_bit_time() {
    let mut m = mcu();
    let d = spi_dev(&m);
    // PSC = 2: PCLK2 / 8, 64 cycles a byte.
    w(&m, SPI0, SPI_ON | 2 << 3);
    w(&m, SPI0 + 0xC, 0xA5);
    assert_eq!(r(&m, SPI0 + 8), 0x82, "TRANS and TBE");
    go(&mut m, 60);
    assert_eq!(r(&m, SPI0 + 8) & 1, 0);
    go(&mut m, 6);
    assert_eq!(r(&m, SPI0 + 8), 3);
    assert_eq!(r(&m, SPI0 + 0xC), 0x5A);
    // 16 bits: high byte first on the wire.
    w(&m, SPI0, 0);
    w(&m, SPI0, SPI_ON | 1 << 11);
    w(&m, SPI0 + 0xC, 0x1234);
    go(&mut m, 40);
    assert_eq!(r(&m, SPI0 + 0xC), 0xEDCB);
    assert_eq!(d.borrow().0, [0xA5, 0x12, 0x34]);
    assert_eq!(errors(&m), 0);
}

#[test]
fn spi_overrun_and_its_clear_sequence() {
    let mut m = mcu();
    spi_dev(&m);
    w(&m, SPI0, SPI_ON);
    w(&m, SPI0 + 0xC, 1);
    w(&m, SPI0 + 0xC, 2);
    assert_eq!(reports(&m, || w(&m, SPI0 + 0xC, 3)), 1, "buffer full");
    go(&mut m, 40);
    assert_eq!(r(&m, SPI0 + 8), 0x43);
    assert_eq!(r(&m, SPI0 + 8) & 0x40, 0x40, "reading STAT alone does not clear");
    assert_eq!(r(&m, SPI0 + 0xC), 0xFE, "the first frame is kept");
    r(&m, SPI0 + 8);
    assert_eq!(r(&m, SPI0 + 8), 2);
}

#[test]
fn spi_configuration_error_and_unmodelled_modes() {
    let m = mcu();
    // Software NSS low on a master.
    w(&m, SPI0, 1 << 9 | 1 << 6 | 1 << 2);
    assert_eq!(r(&m, SPI0) & 0x44, 0, "SPIEN and MSTMOD cleared");
    assert_eq!(r(&m, SPI0 + 8) & 0x20, 0x20);
    w(&m, SPI0, 0);
    assert_eq!(r(&m, SPI0 + 8) & 0x20, 0, "STAT read, then CTL0 write");
    assert_eq!(errors(&m), 0);
    assert_eq!(reports(&m, || w(&m, SPI0, 1 << 6)), 1, "slave");
    assert_eq!(reports(&m, || w(&m, SPI0, 1 << 13)), 1, "CRC");
    assert_eq!(reports(&m, || w(&m, SPI0 + 4, 1 << 4)), 1, "TI mode");
    assert_eq!(reports(&m, || w(&m, SPI0 + 0x80, 1)), 1, "quad");
    assert_eq!(reports(&m, || w(&m, SPI0 + 0xC, 1)), 1, "SPI off");
}

// ---- I2C -----------------------------------------------------------------

/// A register file: the first byte written sets the pointer.
struct Regs {
    mem: [u8; 16],
    ptr: Option<usize>,
    stops: u32,
}
impl I2cDev for Regs {
    fn start(&mut self, _: &dyn crate::soc::Context, read: bool) -> bool {
        if !read {
            self.ptr = None;
        }
        true
    }
    fn write(&mut self, _: &dyn crate::soc::Context, b: u8) -> bool {
        match self.ptr {
            None => self.ptr = Some(b as usize),
            Some(p) if p < 16 => {
                self.mem[p] = b;
                self.ptr = Some(p + 1);
            }
            _ => return false,
        }
        true
    }
    fn read(&mut self, _: &dyn crate::soc::Context) -> u8 {
        let p = self.ptr.unwrap_or(0);
        self.ptr = Some(p + 1);
        self.mem.get(p).copied().unwrap_or(0xFF)
    }
    fn stop(&mut self, _: &dyn crate::soc::Context) {
        self.stops += 1;
    }
}
use crate::soc::I2cDevice as I2cDev;

fn i2c(m: &Mcu) -> Rc<RefCell<Regs>> {
    let mem = std::array::from_fn(|i| 0x30 + i as u8);
    let d = Rc::new(RefCell::new(Regs { mem, ptr: None, stops: 0 }));
    m.sys.p.soc.i2c_devs.borrow_mut()[1].push((0x50, d.clone()));
    w(m, I2C0 + 4, 8);
    w(m, I2C0 + 0x1C, 40); // 100 kHz at 8 MHz
    w(m, I2C0 + 0x20, 9);
    w(m, I2C0, 1);
    d
}
fn wait(m: &mut Mcu, flag: u32) {
    for _ in 0..200 {
        if r(m, I2C0 + 0x14) & flag != 0 {
            return;
        }
        go(m, 40);
    }
    panic!("STAT0 {:#x}, waiting for {flag:#x}", r(m, I2C0 + 0x14));
}
/// START and address, up to ADDSEND (not cleared).
fn address(m: &mut Mcu, b: u32) {
    let c = r(m, I2C0);
    w(m, I2C0, c | 1 << 8);
    wait(m, 1);
    w(m, I2C0 + 0x10, b);
    wait(m, 2);
}

#[test]
fn i2c_writes_and_reads_registers() {
    let mut m = mcu();
    let d = i2c(&m);
    address(&mut m, 0xA0);
    assert_eq!(r(&m, I2C0 + 0x18), 7, "master, busy, transmitter");
    for b in [4u32, 0xAA, 0xBB] {
        wait(&mut m, 0x80);
        w(&m, I2C0 + 0x10, b);
    }
    wait(&mut m, 4);
    assert_eq!(&d.borrow().mem[4..6], [0xAA, 0xBB]);
    // Repeated START, one byte: ACKEN off, STOP after clearing ADDSEND.
    address(&mut m, 0xA1);
    r(&m, I2C0 + 0x18);
    w(&m, I2C0, 1 | 1 << 9);
    wait(&mut m, 0x40);
    assert_eq!(r(&m, I2C0 + 0x10), 0x36);
    go(&mut m, 200);
    assert_eq!(r(&m, I2C0 + 0x18), 0, "bus free");
    assert_eq!(d.borrow().stops, 1);
    assert_eq!(errors(&m), 0);
}

#[test]
fn i2c_reads_two_bytes_with_poap_and_btc() {
    let mut m = mcu();
    let d = i2c(&m);
    // The two-byte sequence: POAP set, ACKEN cleared, then ADDSEND cleared.
    w(&m, I2C0, 1 | 1 << 11);
    address(&mut m, 0xA1);
    r(&m, I2C0 + 0x18);
    wait(&mut m, 4);
    // Both registers full, clock stretched.
    let n = d.borrow().ptr;
    go(&mut m, 5_000);
    assert_eq!(d.borrow().ptr, n, "no third byte while stretched");
    w(&m, I2C0, 1 | 1 << 11 | 1 << 9);
    let got = [r(&m, I2C0 + 0x10), r(&m, I2C0 + 0x10)];
    assert_eq!(got, [0x30, 0x31], "the older byte first");
    assert_eq!(r(&m, I2C0 + 0x14) & 0x44, 0);
    go(&mut m, 200);
    assert_eq!(d.borrow().stops, 1);
    assert_eq!(errors(&m), 0);
}

#[test]
fn i2c_reports_a_missing_target_with_aerr() {
    let mut m = mcu();
    i2c(&m);
    let c = r(&m, I2C0 + 4);
    w(&m, I2C0 + 4, c | 1 << 8);
    w(&m, I2C0, 1 | 1 << 8);
    wait(&mut m, 1);
    w(&m, I2C0 + 0x10, 0x90);
    wait(&mut m, 1 << 10);
    assert!(pending(&m, 32), "I2C0 error interrupt");
    w(&m, I2C0 + 0x14, 0);
    assert_eq!(r(&m, I2C0 + 0x14), 0);
    w(&m, I2C0, 1 | 1 << 9);
    go(&mut m, 200);
    assert_eq!(r(&m, I2C0 + 0x18), 0);
    assert_eq!(errors(&m), 0);
    // FMPCFG exists here and not on the F1; 0x24 does not.
    w(&m, I2C0 + 0x90, 1);
    assert_eq!(r(&m, I2C0 + 0x90), 1);
    assert_eq!(reports(&m, || w(&m, I2C0 + 0x24, 1)), 1);
    assert_eq!(reports(&m, || w(&m, I2C0, 1 | 1 << 1)), 1, "SMBus");
}

const SCL: (u8, u8) = (1, 6);
const SDA: (u8, u8) = (1, 7);

/// The bus after a fault: START requested, SBSEND or not after a while.
fn starts(m: &mut Mcu) -> bool {
    w(m, I2C0, 1 | 1 << 8);
    go(m, 2000);
    r(m, I2C0 + 0x14) & 1 != 0
}

#[test]
fn i2c_waits_for_a_held_line_and_a_stuck_controller() {
    let mut m = mcu();
    i2c(&m);
    let sys = m.sys.clone();
    let hub = &sys.p.st;
    hub.i2c_wire(&sys, 1, SCL, SDA);
    hub.i2c_hold(&sys, 1, 2);
    assert!(!starts(&mut m) && !hub.level(SDA.0, SDA.1));
    assert_eq!(r(&m, I2C0 + 0x18), 2, "busy, not by this master");
    // The peripheral's reset does not move the device. Clocks by hand do.
    let gpio = 0x4001_0C00;
    let ctl = r(&m, gpio);
    w(&m, gpio, ctl & !(0xF << 24) | 6 << 24); // PB6 open drain
    for left in [true, false] {
        w(&m, gpio + 0x14, 1 << 6);
        w(&m, gpio + 0x10, 1 << 6);
        assert_eq!(!hub.level(SDA.0, SDA.1), left);
    }
    // The START that waited.
    wait(&mut m, 1);
    let mut m = mcu();
    i2c(&m);
    m.sys.p.soc.i2c_stick(1);
    assert!(!starts(&mut m));
    w(&m, I2C0, 1 << 15);
    w(&m, I2C0, 0);
    w(&m, I2C0 + 4, 8);
    w(&m, I2C0 + 0x1C, 40);
    assert!(starts(&mut m), "free after SRESET");
}

#[test]
fn i2c_loses_arbitration_and_sees_a_bus_error_once() {
    use crate::soc::I2cError;
    for (error, flag, master) in [(I2cError::Arbitration, 1 << 9, false), (I2cError::Misplaced, 1 << 8, true)] {
        let mut m = mcu();
        i2c(&m);
        assert!(starts(&mut m));
        m.sys.p.soc.i2c_strike(1, error);
        w(&m, I2C0 + 0x10, 0xA0);
        go(&mut m, 2000);
        assert_eq!(r(&m, I2C0 + 0x14) & 0x300, flag);
        assert_eq!(r(&m, I2C0 + 0x18) & 1 != 0, master);
        if !master {
            w(&m, I2C0 + 0x14, 0);
            assert!(starts(&mut m));
        }
    }
}

/// STOP too late: the target sends one more byte, and with its first bit low
/// holds SDA.
#[test]
fn i2c_stop_behind_an_acknowledged_byte_blocks_the_bus() {
    for (first, held) in [(0x30u8, 2), (0xB0, 0)] {
        let mut m = mcu();
        let d = i2c(&m);
        d.borrow_mut().mem = std::array::from_fn(|i| first + i as u8);
        w(&m, I2C0, 1 | 1 << 10);
        address(&mut m, 0xA1);
        r(&m, I2C0 + 0x18);
        wait(&mut m, 0x40);
        w(&m, I2C0, 1 | 1 << 9 | 1 << 10);
        r(&m, I2C0 + 0x10);
        go(&mut m, 4000);
        assert_eq!(m.sys.p.soc.i2c_faults.get()[1].held, held);
        assert_eq!(r(&m, I2C0 + 0x18) & 2 != 0, held > 0, "busy");
    }
}

#[test]
fn i2c_dma_read_ends_with_a_nack_on_the_last_byte() {
    let mut m = mcu();
    let d = i2c(&m);
    w(&m, I2C0 + 4, 8 | 1 << 11 | 1 << 12);
    let c = channel(DMA0, 6); // I2C0_RX
    w(&m, c + 4, 4);
    w(&m, c + 8, I2C0 + 0x10);
    w(&m, c + 12, 0x2000_0100);
    w(&m, c, 1 << 7 | 1);
    w(&m, I2C0, 1 | 1 << 10);
    address(&mut m, 0xA1);
    r(&m, I2C0 + 0x18);
    go(&mut m, 6 * 9 * 80);
    assert_eq!((0..4).map(|i| m.mem.read8(0x2000_0100 + i)).collect::<Vec<_>>(), [0x30, 0x31, 0x32, 0x33]);
    assert_eq!(d.borrow().ptr, Some(4), "no fifth byte clocked");
    assert_eq!(r(&m, DMA0) >> 24 & 2, 2);
    assert_eq!(errors(&m), 0);
}

// ---- ADC -----------------------------------------------------------------

const ADC_ON: u32 = 7 << 17 | 1 << 20 | 1;

#[test]
fn adc_conversion_time_and_result() {
    let mut m = mcu();
    m.sys.p.gd.analog.borrow_mut()[3] = 0xABC;
    w(&m, ADC0 + 8, ADC_ON);
    go(&mut m, 100);
    w(&m, ADC0 + 0x34, 3);
    w(&m, ADC0 + 0x10, 7 << 9); // 239.5 + 12.5 cycles at 4 MHz: 504 cycles
    w(&m, ADC0 + 8, ADC_ON | 1 << 22);
    go(&mut m, 500);
    assert_eq!(r(&m, ADC0) & 2, 0);
    go(&mut m, 6);
    assert_eq!(r(&m, ADC0), 0x12, "EOC and STRC");
    assert_eq!(r(&m, ADC0 + 0x4C), 0xABC);
    assert_eq!(r(&m, ADC0) & 2, 0, "cleared by reading RDATA");
    // 8 bits, MSB aligned.
    w(&m, ADC0 + 0x80, 2 << 12);
    w(&m, ADC0 + 8, ADC_ON | 1 << 11 | 1 << 22);
    go(&mut m, 510);
    assert_eq!(r(&m, ADC0 + 0x4C), 0xAB00);
    assert_eq!(errors(&m), 0);
}

#[test]
fn adc_scan_with_circular_dma_and_watchdog() {
    let mut m = mcu();
    for (i, c) in m.sys.p.gd.analog.borrow_mut().iter_mut().enumerate() {
        *c = 100 * i as u16;
    }
    let c = channel(DMA0, 0);
    w(&m, c + 4, 6);
    w(&m, c + 8, ADC0 + 0x4C);
    w(&m, c + 12, 0x2000_0100);
    w(&m, c, 1 << 10 | 1 << 8 | 1 << 7 | 1 << 5 | 1);
    // Sequence 2, 7, 11; continuous.
    w(&m, ADC0 + 0x2C, 2 << 20);
    w(&m, ADC0 + 0x34, 2 | 7 << 5 | 11 << 10);
    w(&m, ADC0 + 0x24, 1000);
    w(&m, ADC0 + 4, 1 << 8 | 1 << 23);
    let on = ADC_ON | 1 << 8 | 1 << 1;
    w(&m, ADC0 + 8, on);
    go(&mut m, 100);
    w(&m, ADC0 + 8, on | 1 << 22);
    // 14 cycles at 4 MHz = 28 cycles each; six conversions.
    go(&mut m, 6 * 28 + 10);
    let got: Vec<u16> = (0..6).map(|i| m.mem.read16(0x2000_0100 + 2 * i)).collect();
    assert_eq!(got, [200, 700, 1100, 200, 700, 1100]);
    assert_eq!(r(&m, ADC0) & 3, 3, "EOC stays set with DMA; WDE from channel 11");
    assert_eq!(errors(&m), 0);
}

#[test]
fn adc_calibration_and_refused_starts() {
    let mut m = mcu();
    w(&m, ADC0 + 8, ADC_ON);
    go(&mut m, 100);
    w(&m, ADC0 + 8, ADC_ON | 1 << 3);
    assert_eq!(r(&m, ADC0 + 8) & 8, 0);
    w(&m, ADC0 + 8, ADC_ON | 1 << 2);
    go(&mut m, 255); // 131 cycles at 4 MHz: 262
    assert_ne!(r(&m, ADC0 + 8) & 4, 0);
    assert_eq!(reports(&m, || w(&m, ADC0 + 8, ADC_ON | 1 << 22)), 1, "calibrating");
    go(&mut m, 10);
    assert_eq!(r(&m, ADC0 + 8) & 4, 0);
    assert_eq!(reports(&m, || w(&m, ADC0 + 8, ADC_ON)), 1, "ADCON written twice");
    assert_eq!(reports(&m, || w(&m, ADC0 + 8, 1 | 1 << 20)), 1, "TIMER0_CH0 trigger");
    assert_eq!(reports(&m, || w(&m, ADC1 + 8, 1 | 1 << 8)), 1, "ADC1 has no DMA");
    assert_eq!(reports(&m, || w(&m, ADC0 + 4, 6 << 16)), 1, "synchronous mode");
    assert_eq!(reports(&m, || w(&m, ADC0 + 0x38, 0)), 1, "inserted sequence");
}

// ---- FMC -----------------------------------------------------------------

fn unlock(m: &Mcu) {
    w(m, FMC + 4, fmc::KEY0);
    w(m, FMC + 4, fmc::KEY1);
}
const PAGE9: u32 = 0x0800_4800;

#[test]
fn a_locked_flash_ignores_ctl_and_stores() {
    let mut m = mcu();
    assert_eq!(r(&m, FMC + 0x10), 0x80);
    w(&m, FMC + 0x10, 1);
    assert_eq!(r(&m, FMC + 0x10), 0x80);
    let before = m.mem.read32(0x0800_0000);
    m.mem.write32(0x0800_0000, 0);
    assert_eq!(m.mem.read32(0x0800_0000), before);
    assert_eq!(errors(&m), 1, "the store is reported");
}

#[test]
fn a_wrong_key_faults_and_locks_until_reset() {
    let mut m = mcu();
    w(&m, FMC + 4, 0x1234);
    // BusFault is not enabled: it escalates to HardFault.
    assert_ne!(r(&m, 0xE000_ED2C) & (1 << 30), 0);
    assert_ne!(r(&m, 0xE000_ED28) & (1 << 9), 0);
    unlock(&m);
    assert_eq!(r(&m, FMC + 0x10), 0x80, "refused");
    m.system_reset(rcu::SWRSTF, Some(0x0800_0000));
    unlock(&m);
    assert_eq!(r(&m, FMC + 0x10), 0);
}

#[test]
fn page_erase_and_programming_take_their_datasheet_time() {
    let mut m = mcu();
    m.load(&[0u8; 0x1000], PAGE9 - 0x800);
    unlock(&m);
    w(&m, FMC + 0x10, 2);
    w(&m, FMC + 0x14, PAGE9 + 0x123);
    w(&m, FMC + 0x10, 0x42);
    go(&mut m, 44_900 * US8);
    assert_eq!(r(&m, FMC + 0x0C), 1, "BUSY for 45 ms (DS table 4-21)");
    go(&mut m, 200 * US8);
    assert_eq!(r(&m, FMC + 0x0C), 1 << 5, "ENDF");
    assert_eq!((m.mem.read32(PAGE9), m.mem.read32(PAGE9 + 0x7FC)), (u32::MAX, u32::MAX));
    assert_eq!(m.mem.read32(PAGE9 - 4), 0, "only one 2 KiB page");
    w(&m, FMC + 0x0C, 1 << 5);
    w(&m, FMC + 0x10, 1 | 1 << 12);
    m.mem.write32(PAGE9, 0x1234_5678);
    assert_eq!(r(&m, FMC + 0x0C), 1);
    go(&mut m, 299);
    assert_eq!(r(&m, FMC + 0x0C), 1, "37.5 us");
    go(&mut m, 2);
    assert_eq!(r(&m, FMC + 0x0C), 1 << 5);
    assert!(pending(&m, 4), "ENDIE");
    m.mem.write16(PAGE9 + 4, 0xBEEF);
    go(&mut m, 301);
    assert_eq!((m.mem.read32(PAGE9), m.mem.read32(PAGE9 + 4)), (0x1234_5678, 0xFFFF_BEEF));
    assert_eq!(errors(&m), 0);
    m.mem.write8(PAGE9 + 8, 0);
    assert_eq!((errors(&m), m.mem.read8(PAGE9 + 8)), (1, 0xFF), "byte store");
}

#[test]
fn programming_over_data_needs_zero_or_bit_programming() {
    let mut m = mcu();
    m.load(&0xFFFF_00F0u32.to_le_bytes(), PAGE9);
    unlock(&m);
    w(&m, FMC + 0x10, 1);
    m.mem.write16(PAGE9, 0x0010);
    assert_eq!(r(&m, FMC + 0x0C), 1 << 2, "PGERR");
    assert_eq!(m.mem.read16(PAGE9), 0x00F0);
    w(&m, FMC + 0x0C, 1 << 2);
    // BPEN: bits go from 1 to 0 only.
    w(&m, FMC + 0xFC, 2);
    m.mem.write16(PAGE9, 0xFF10);
    go(&mut m, 301);
    assert_eq!(m.mem.read16(PAGE9), 0x0010);
    w(&m, FMC + 0xFC, 0);
    m.mem.write16(PAGE9, 0);
    go(&mut m, 301);
    assert_eq!(m.mem.read16(PAGE9), 0, "zero is always accepted");
    assert_eq!(errors(&m), 0);
}

#[test]
fn a_mass_erase_clears_the_whole_flash() {
    let mut m = mcu();
    m.load(&[0u8; 4], 0x0803_FFFC);
    unlock(&m);
    w(&m, FMC + 0x10, 0x44);
    // The core would now run erased flash; step the time without it.
    m.cpu.sleeping = true;
    go(&mut m, 999_000 * US8);
    assert_eq!(r(&m, FMC + 0x0C), 1);
    go(&mut m, 2_000 * US8);
    assert_eq!(r(&m, FMC + 0x0C), 1 << 5);
    assert_eq!((m.mem.read32(0x0800_0000), m.mem.read32(0x0803_FFFC)), (u32::MAX, u32::MAX));
}

#[test]
fn the_re_has_twice_the_flash_and_64_kib_of_sram() {
    let mut m = gated_on(&GD32F303RE);
    assert_eq!(m.mem.read32(0x1FFF_F7E0), 0x0040_0200, "memory density");
    m.mem.write32(0x2000_FFFC, 0x1234);
    assert_eq!(m.mem.read32(0x2000_FFFC), 0x1234);
    assert_eq!(errors(&m), 0);
    assert_eq!(reports(&m, || { m.mem.read32(0x2001_0000); }), 1);
    m.load(&[0u8; 4], 0x0807_FFFC);
    unlock(&m);
    w(&m, FMC + 0x10, 0x44);
    m.cpu.sleeping = true;
    go(&mut m, 1_999_000 * US8);
    assert_eq!(r(&m, FMC + 0x0C), 1, "two banks of 256 KiB");
    go(&mut m, 2_000 * US8);
    assert_eq!(r(&m, FMC + 0x0C), 1 << 5);
    assert_eq!(m.mem.read32(0x0807_FFFC), u32::MAX);
}

#[test]
fn the_wait_state_register_ignores_the_prefetch_bits_of_the_f1() {
    let m = mcu();
    assert_eq!(reports(&m, || w(&m, FMC, 0x12)), 0);
    assert_eq!(r(&m, FMC), 2);
    assert_eq!(reports(&m, || w(&m, FMC, 0x20)), 1);
}

#[test]
fn write_protection_takes_effect_after_a_reset() {
    let mut m = mcu();
    let wait = |m: &mut Mcu, us: u64| go(m, us * US8 + 10);
    unlock(&m);
    w(&m, FMC + 8, fmc::KEY0);
    w(&m, FMC + 8, fmc::KEY1);
    assert_eq!(r(&m, FMC + 0x10), 1 << 9, "OBWEN");
    w(&m, FMC + 0x10, 1 << 9 | 1 << 5 | 1 << 6);
    wait(&mut m, 45_000);
    assert_eq!(m.mem.read32(0x1FFF_F800), u32::MAX);
    w(&m, FMC + 0x10, 1 << 9 | 1 << 4);
    // SPC, and WP byte 0 protecting pages 8 and 9 (bit 4).
    m.mem.write16(0x1FFF_F800, 0x00A5);
    wait(&mut m, 40);
    m.mem.write16(0x1FFF_F808, 0x00EF);
    wait(&mut m, 40);
    assert_eq!(m.mem.read16(0x1FFF_F800), 0x5AA5, "complement generated");
    assert_eq!(m.mem.read16(0x1FFF_F808), 0x10EF);
    assert_eq!(r(&m, FMC + 0x20), u32::MAX, "loaded at reset only");
    m.system_reset(rcu::SWRSTF, Some(0x0800_0000));
    assert_eq!(r(&m, FMC + 0x20), 0xFFFF_FFEF);
    assert_eq!(r(&m, FMC + 0x1C) & 3, 0, "no OBERR, not protected");
    unlock(&m);
    w(&m, FMC + 0x14, PAGE9);
    w(&m, FMC + 0x10, 0x42);
    assert_eq!(r(&m, FMC + 0x0C), 1 << 4, "WPERR");
    w(&m, FMC + 0x0C, 1 << 4);
    w(&m, FMC + 0x10, 1);
    m.mem.write16(PAGE9, 0);
    assert_eq!(r(&m, FMC + 0x0C), 1 << 4);
    assert_eq!(m.mem.read16(PAGE9), 0xFFFF, "store refused");
    assert_eq!(errors(&m), 0);
}

#[test]
fn flash_misuse_is_reported() {
    let mut m = mcu();
    m.load(&[0xFF; 16], PAGE9);
    unlock(&m);
    assert_eq!(reports(&m, || w(&m, FMC + 0x10, 0x46)), 1, "two operations at once");
    w(&m, FMC + 0x14, 0x0900_0000);
    assert_eq!(reports(&m, || w(&m, FMC + 0x10, 0x42)), 1, "outside the flash");
    w(&m, FMC + 0x10, 1);
    m.mem.write16(PAGE9, 1);
    let n = errors(&m);
    m.mem.write16(PAGE9 + 2, 1);
    assert_eq!(errors(&m), n + 1, "store while BUSY");
    assert_eq!(m.mem.read16(PAGE9 + 2), 0xFFFF);
    assert_eq!(reports(&m, || assert_eq!(r(&m, FMC + 0x44), 0)), 1, "bank 1 is not on this part");
}

// ---- backup domain, PMU --------------------------------------------------

/// RTC on IRC40K with `psc`, running; counter `cnt`, alarm `alrm`.
fn rtc_on(m: &mut Mcu, psc: u32, cnt: u32, alrm: u32) {
    w(m, PMU, 0xC100);
    w(m, RCU + 0x24, 1);
    go(m, 120 * US8);
    assert_eq!(r(m, RCU + 0x24) & 3, 3);
    w(m, RCU + 0x20, 2 << 8 | 1 << 15);
    go(m, 100);
    w(m, RTC + 4, 1 << 4);
    for (o, v) in [(0x08, psc >> 16), (0x0C, psc), (0x18, cnt >> 16), (0x1C, cnt), (0x20, alrm >> 16), (0x24, alrm)] {
        w(m, RTC + o, v & 0xFFFF);
    }
    w(m, RTC + 4, 0);
    assert_eq!(r(m, RTC + 4) & 0x20, 0, "LWOFF: three RTCCLK periods");
    go(m, 4 * 200);
    assert_ne!(r(m, RTC + 4) & 0x20, 0);
}

#[test]
fn the_rtc_counts_seconds_raises_the_alarm_and_survives_a_reset() {
    let mut m = mcu();
    w(&m, EXTI + 8, 1 << 17);
    w(&m, EXTI, 1 << 17);
    rtc_on(&mut m, 39_999, 0x1_0000, 0x1_0002);
    w(&m, RTC, 2);
    go(&mut m, 8_000_000);
    assert_eq!((r(&m, RTC + 0x18), r(&m, RTC + 0x1C)), (1, 1));
    assert_eq!(r(&m, RTC + 4) & 7, 1, "SCIF, no alarm yet");
    assert!(!pending(&m, 41));
    go(&mut m, 8_000_000);
    assert_eq!(r(&m, RTC + 4) & 7, 3);
    assert!(pending(&m, 3) && pending(&m, 41), "RTC and, through EXTI 17, the alarm");
    w(&m, RTC + 4, 0);
    assert_eq!(r(&m, RTC + 4) & 7, 0);
    w(&m, BKP + 0x40, 0xBEEF); // DATA10
    m.system_reset(rcu::SWRSTF, Some(0x0800_0000));
    w(&m, RCU + 0x1C, 3 << 27);
    // The domain is write-protected again and kept its contents. The RTC
    // stands still: IRC40K went off with the reset.
    w(&m, BKP + 0x40, 1);
    assert_eq!(r(&m, BKP + 0x40), 0xBEEF);
    assert_eq!(r(&m, RTC + 0x1C), 2);
    assert_eq!(r(&m, RTC), 0, "INTEN is reset");
    w(&m, PMU, 0xC100);
    w(&m, RCU + 0x20, 1 << 16);
    w(&m, RCU + 0x20, 0);
    assert_eq!((r(&m, BKP + 0x40), r(&m, RTC + 0x18)), (0, 0), "BKPRST");
    assert_eq!(errors(&m), 0);
}

#[test]
fn rtc_overflow_and_writes_outside_configuration_mode() {
    let mut m = mcu();
    rtc_on(&mut m, 39, 0xFFFF_FFFF, 5);
    w(&m, RTC + 0x18, 7);
    go(&mut m, 8_000);
    assert_eq!(r(&m, RTC + 0x18), 0);
    assert_eq!(r(&m, RTC + 4) & 4, 4, "OVIF");
    assert_eq!(errors(&m), 0);
    assert_eq!(reports(&m, || assert_eq!(r(&m, RTC + 8), 0)), 1, "PSC is write-only");
    assert_eq!(reports(&m, || w(&m, BKP + 0x30, 1)), 1, "tamper");
}

#[test]
fn high_driver_mode_and_low_power_settings() {
    let m = mcu();
    assert_eq!(r(&m, PMU), 0xC000);
    w(&m, PMU, 0x1_C000);
    assert_ne!(r(&m, PMU + 4) & (1 << 16), 0, "HDRF");
    w(&m, PMU, 0x3_C000);
    assert_ne!(r(&m, PMU + 4) & (1 << 17), 0, "HDSRF");
    assert_eq!(errors(&m), 0);
    assert_eq!(reports(&m, || w(&m, PMU, 0xC002)), 1, "Standby");
    assert_eq!(reports(&m, || w(&m, PMU + 4, 1 << 8)), 1, "wake-up pin");
}

// ---- watchdogs -----------------------------------------------------------

#[test]
fn the_free_watchdog_runs_on_40_khz() {
    let mut m = mcu();
    w(&m, FWDGT + 4, 3);
    assert_eq!(r(&m, FWDGT + 4), 0, "write-protected");
    w(&m, FWDGT, 0x5555);
    w(&m, FWDGT + 8, 99);
    assert_eq!(r(&m, FWDGT + 0xC), 2, "RUD waits for IRC40K");
    w(&m, FWDGT, 0xCCCC);
    assert_eq!(r(&m, RCU + 0x24) & 2, 2, "IRC40K forced on");
    go(&mut m, 200 * US8);
    assert_eq!(r(&m, FWDGT + 0xC), 0);
    // 4 * 100 / 40 kHz = 10 ms; reloaded once after 9.
    go(&mut m, 8_800 * US8);
    w(&m, FWDGT, 0xAAAA);
    go(&mut m, 9_990 * US8);
    assert_eq!(run(&mut m, 20 * US8), Stop::ResetRequest("FWDGT"));
    m.system_reset(rcu::FWDGTRSTF, Some(0x0800_0000));
    assert_ne!(r(&m, RCU + 0x24) & (1 << 29), 0);
    go(&mut m, 500_000 * US8);
    assert_eq!(errors(&m), 0);
}

#[test]
fn the_window_watchdog_warns_and_resets() {
    let mut m = mcu();
    w(&m, WWDGT + 4, 0x7F | 1 << 9);
    w(&m, WWDGT, 0xC2); // 0x42: three periods of 512 us at 8 MHz
    go(&mut m, 2 * 4096 - 10);
    assert!(!pending(&m, 0));
    go(&mut m, 20);
    // Seen without any register access.
    assert!(pending(&m, 0));
    assert_eq!(r(&m, WWDGT + 8), 1);
    w(&m, WWDGT + 8, 0);
    assert_eq!(r(&m, WWDGT + 8), 0, "stays clear although still at 0x40");
    assert!(!pending(&m, 0));
    assert_eq!(run(&mut m, 4096), Stop::ResetRequest("WWDGT"));
    assert_eq!(errors(&m), 0);
    // A refresh above the window value resets at once.
    let mut m = mcu();
    w(&m, WWDGT + 4, 0x50);
    w(&m, WWDGT, 0xFF);
    go(&mut m, 100);
    w(&m, WWDGT, 0xFF);
    assert_eq!(run(&mut m, 10), Stop::ResetRequest("WWDGT"));
}

#[test]
fn unused_ports_and_unlisted_blocks_are_unmapped() {
    let m = mcu();
    // DAC, CTC, USBD, CAN0, SDIO, ADC2.
    for a in [0x4000_7400u32, 0x4000_C800, 0x4000_5C00, 0x4000_6400, 0x4001_8000, 0x4001_3C00] {
        assert_eq!(reports(&m, || w(&m, a, 1)), 1, "{a:#x}");
    }
    assert_eq!(r(&m, GPIOC), 0x4444_4444);
}

/// The USART lines share a word with the lines this family numbers itself.
#[test]
fn dma_request_lines_do_not_overlap() {
    use super::req;
    let mut seen = 0u32;
    let usarts = (1..=4).flat_map(|i| [(i, false), (i, true)]).map(|(i, tx)| crate::st::dma::Request::usart(i, tx).unwrap() as u8);
    let own = (1..=3).flat_map(|i| [req::spi(i, false), req::spi(i, true)]).chain((1..=2).flat_map(|i| [req::i2c(i, false), req::i2c(i, true)]));
    for b in usarts.chain(own).chain([req::ADC0, req::M2M]) {
        assert_eq!(seen & (1 << b), 0, "line {b}");
        seen |= 1 << b;
    }
}
