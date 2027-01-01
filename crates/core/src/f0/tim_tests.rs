//! Timer tests at the reset clock (8 MHz, one timer clock per cycle).

use super::TimerBusMode;
use crate::cpu::Memory;
use crate::f0::testkit::*;
use crate::soc::Wave;
use crate::mcu::Mcu;

const T1: u32 = 0x4001_2C00;
const T3: u32 = 0x4000_0400;
const T6: u32 = 0x4000_1000;
const T14: u32 = 0x4000_2000;
const T15: u32 = 0x4001_4000;
const T16: u32 = 0x4001_4400;
const T17: u32 = 0x4001_4800;
const A: u32 = 0x4800_0000;

const CR1: u32 = 0;
const CR2: u32 = 4;
const SMCR: u32 = 8;
const DIER: u32 = 0xC;
const SR: u32 = 0x10;
const EGR: u32 = 0x14;
const CCMR1: u32 = 0x18;
const CCER: u32 = 0x20;
const CNT: u32 = 0x24;
const PSC: u32 = 0x28;
const ARR: u32 = 0x2C;
const RCR: u32 = 0x30;
const CCR1: u32 = 0x34;
const BDTR: u32 = 0x44;

fn wave(m: &Mcu, t: usize, c: usize) -> Wave {
    m.sys.p.f4.tim_wave.borrow()[t][c]
}
fn periodic(m: &Mcu, t: usize, c: usize) -> (u64, u64, u64) {
    match wave(m, t, c) {
        // In cycles of 125 ns.
        Wave::Periodic { rise_ps, period_ps, high_ps } => (rise_ps / 125_000, period_ps / 125_000, high_ps / 125_000),
        l => panic!("{l:?}"),
    }
}

#[test]
fn up_counting_overflows_every_arr_plus_one() {
    let mut m = clocked();
    w(&m, T6 + PSC, 7);
    w(&m, T6 + ARR, 9);
    w(&m, T6 + EGR, 1);
    assert_eq!(r(&m, T6 + SR), 1);
    w(&m, T6 + SR, 0);
    w(&m, T6 + DIER, 1);
    w(&m, T6 + CR1, 1);
    run(&mut m, 79);
    assert_eq!((r(&m, T6 + CNT), pending(&m, 17)), (9, false));
    run(&mut m, 1);
    assert_eq!((r(&m, T6 + CNT), pending(&m, 17)), (0, true));
    // Unwatched counting gives the same phase after a jump.
    w(&m, T6 + DIER, 0);
    w(&m, T6 + SR, 0);
    run(&mut m, 80 * 1000 + 8 * 3);
    assert_eq!((r(&m, T6 + CNT), r(&m, T6 + SR)), (3, 1));
    assert_clean(&m);
}

#[test]
fn down_counting_and_one_pulse() {
    let mut m = clocked();
    w(&m, T3 + ARR, 9);
    w(&m, T3 + CR1, 1 << 4 | 1 << 3);
    w(&m, T3 + EGR, 1);
    assert_eq!(r(&m, T3 + CNT), 9);
    w(&m, T3 + SR, 0);
    w(&m, T3 + CR1, 1 << 4 | 1 << 3 | 1);
    run(&mut m, 9);
    assert_eq!((r(&m, T3 + CNT), r(&m, T3 + SR) & 1), (0, 0));
    run(&mut m, 1);
    assert_eq!((r(&m, T3 + CNT), r(&m, T3 + SR) & 1, r(&m, T3 + CR1) & 1), (9, 1, 0));
    assert_clean(&m);
}

#[test]
fn center_aligned_counts_both_ways_with_the_repetition_counter() {
    let mut m = clocked();
    w(&m, T1 + ARR, 4);
    w(&m, T1 + RCR, 1);
    w(&m, T1 + CR1, 3 << 5);
    w(&m, T1 + EGR, 1);
    w(&m, T1 + SR, 0);
    w(&m, T1 + CR1, 3 << 5 | 1);
    let mut seen = vec![];
    for _ in 0..9 {
        run(&mut m, 1);
        seen.push(r(&m, T1 + CNT));
    }
    assert_eq!(seen, [1, 2, 3, 4, 3, 2, 1, 0, 1]);
    // RCR 1: overflow passes, underflow updates.
    assert_eq!(r(&m, T1 + SR) & 1, 1);
    assert_clean(&m);
}

#[test]
fn preloaded_arr_waits_for_the_update() {
    let mut m = clocked();
    w(&m, T14 + ARR, 9);
    w(&m, T14 + CR1, 1 << 7 | 1);
    w(&m, T14 + EGR, 1);
    w(&m, T14 + ARR, 4);
    run(&mut m, 9);
    assert_eq!(r(&m, T14 + CNT), 9);
    run(&mut m, 1 + 5);
    assert_eq!(r(&m, T14 + CNT), 0);
    assert_clean(&m);
}

#[test]
fn compare_match_flags_interrupts_and_toggle() {
    let mut m = clocked();
    w(&m, T3 + ARR, 99);
    w(&m, T3 + CCR1, 30);
    w(&m, T3 + CCMR1, 3 << 4);
    w(&m, T3 + CCER, 1);
    w(&m, T3 + DIER, 2);
    w(&m, T3 + CR1, 1);
    run(&mut m, 29);
    assert_eq!((pending(&m, 16), wave(&m, 3, 0)), (false, Wave::Level(false)));
    run(&mut m, 1);
    assert_eq!((pending(&m, 16), wave(&m, 3, 0)), (true, Wave::Level(true)));
    run(&mut m, 100);
    assert_eq!(wave(&m, 3, 0), Wave::Level(false));
    assert_clean(&m);
}

#[test]
fn pwm_modes_and_polarity() {
    let m = clocked();
    w(&m, T3 + ARR, 99);
    w(&m, T3 + CCR1, 30);
    w(&m, T3 + CCR1 + 4, 30);
    w(&m, T3 + CCMR1, 0x7068);
    w(&m, T3 + CCER, 1 | 1 << 4 | 1 << 5);
    w(&m, T3 + EGR, 1);
    w(&m, T3 + CR1, 1);
    let (r0, p, h) = periodic(&m, 3, 0);
    assert_eq!((r0 % 100, p, h), (0, 100, 30));
    // Mode 2 with active-low output is the same wave.
    let (r1, p, h) = periodic(&m, 3, 1);
    assert_eq!((r1 % 100, p, h), (0, 100, 30));
    // 0 % and 100 % are levels.
    w(&m, T3 + CCMR1, 0x7060);
    w(&m, T3 + CCR1, 0);
    assert_eq!(wave(&m, 3, 0), Wave::Level(false));
    w(&m, T3 + CCR1, 100);
    assert_eq!(wave(&m, 3, 0), Wave::Level(true));
    assert_clean(&m);
}

#[test]
fn complementary_outputs_have_dead_time_and_need_moe() {
    let m = clocked();
    w(&m, T1 + ARR, 99);
    w(&m, T1 + CCR1, 40);
    w(&m, T1 + CCMR1, 6 << 4);
    w(&m, T1 + CCER, 0b0101);
    w(&m, T1 + CR2, 1 << 9); // OIS1N
    w(&m, T1 + CR1, 1);
    assert_eq!((wave(&m, 1, 0), wave(&m, 1, 4)), (Wave::Level(false), Wave::Level(false)));
    w(&m, T1 + BDTR, 1 << 10); // OSSI: idle levels
    assert_eq!((wave(&m, 1, 0), wave(&m, 1, 4)), (Wave::Level(false), Wave::Level(true)));
    w(&m, T1 + BDTR, 1 << 15 | 1 << 10 | 10);
    let (a, b) = (periodic(&m, 1, 0), periodic(&m, 1, 4));
    assert_eq!((a.1, a.2), (100, 30), "10 ticks later");
    assert_eq!((b.1, b.2), (100, 50));
    assert_eq!((b.0 + 100 - a.0) % 100, 40);
    assert_clean(&m);
}

#[test]
fn a_break_removes_moe_until_the_input_is_released() {
    let m = clocked();
    w(&m, A, 0x2800_2000); // PA6 alternate function 2
    w(&m, A + 0x20, 2 << 24);
    let hub = &m.sys.p.f4;
    hub.drive_pin(&m.sys, 0, 6, Some(true));
    w(&m, T1 + DIER, 1 << 7);
    w(&m, T1 + BDTR, 1 << 15 | 1 << 12); // active low
    assert_eq!(r(&m, T1 + BDTR) >> 15, 1);
    hub.drive_pin(&m.sys, 0, 6, Some(false));
    assert_eq!(r(&m, T1 + BDTR) >> 15, 0);
    assert!(pending(&m, 13));
    w(&m, T1 + SR, 0);
    assert_eq!(r(&m, T1 + SR) & 0x80, 0x80, "input still active");
    hub.drive_pin(&m.sys, 0, 6, Some(true));
    w(&m, T1 + SR, 0);
    assert_eq!(r(&m, T1 + SR) & 0x80, 0);
    assert_clean(&m);
}

#[test]
fn input_capture_with_prescaler_and_overcapture() {
    let mut m = clocked();
    w(&m, A, 0x2800_2000);
    w(&m, A + 0x20, 1 << 24); // PA6: TIM3_CH1
    w(&m, T3 + CCMR1, 1 | 1 << 2); // every second edge
    w(&m, T3 + CCER, 1);
    w(&m, T3 + CR1, 1);
    for (i, l) in [true, false, true, false, true, false, true].into_iter().enumerate() {
        run(&mut m, 10);
        m.sys.p.f4.drive_pin(&m.sys, 0, 6, Some(l));
        if i == 2 {
            assert_eq!(r(&m, T3 + SR) & 0x202, 2);
        }
    }
    assert_eq!(r(&m, T3 + SR) & 0x202, 0x202, "CC1OF");
    assert_eq!(r(&m, T3 + CCR1), 70);
    assert_eq!(r(&m, T3 + SR) & 0x202, 0x200);
    assert_clean(&m);
    w(&m, T3 + CCR1, 1);
    assert_eq!(errors(&m), [T3 + CCR1]);
}

#[test]
fn slave_reset_measures_a_period() {
    let mut m = clocked();
    w(&m, A, 0x2800_2000);
    w(&m, A + 0x20, 1 << 24);
    w(&m, T3 + CCMR1, 1 | 2 << 8);
    w(&m, T3 + CCER, 1 | 1 << 4 | 1 << 5);
    w(&m, T3 + SMCR, 5 << 4 | 4);
    w(&m, T3 + CR1, 1 | 1 << 2);
    for (d, l) in [(5, true), (30, false), (70, true)] {
        run(&mut m, d);
        m.sys.p.f4.drive_pin(&m.sys, 0, 6, Some(l));
    }
    assert_eq!((r(&m, T3 + CCR1), r(&m, T3 + CCR1 + 4)), (100, 30));
    assert_eq!(r(&m, T3 + CNT), 0);
    assert_clean(&m);
}

#[test]
fn updates_feed_a_dma_burst() {
    let mut m = clocked();
    for (i, v) in [50u16, 60, 51, 61].into_iter().enumerate() {
        m.mem.write16(0x2000_0100 + 2 * i as u32, v);
    }
    // TIM15 update: channel 5; two registers from CCR1.
    let ch = 0x4002_0008 + 80;
    w(&m, ch + 4, 4);
    w(&m, ch + 8, T15 + 0x4C);
    w(&m, ch + 12, 0x2000_0100);
    w(&m, ch, 1 << 10 | 1 << 8 | 1 << 7 | 1 << 4 | 1);
    w(&m, T15 + 0x48, 1 << 8 | 13);
    w(&m, T15 + ARR, 99);
    w(&m, T15 + DIER, 1 << 8);
    w(&m, T15 + CR1, 1);
    run(&mut m, 110);
    assert_eq!((r(&m, T15 + CCR1), r(&m, T15 + CCR1 + 4)), (50, 60));
    run(&mut m, 100);
    assert_eq!((r(&m, T15 + CCR1), r(&m, T15 + CCR1 + 4), r(&m, ch + 4)), (51, 61, 0));
    assert_clean(&m);
}

#[test]
fn trgo_starts_the_adc() {
    let mut m = clocked();
    let adc = 0x4001_2400;
    m.sys.p.f4.f0.adc_in.borrow_mut()[0] = 0x123;
    w(&m, adc + 8, 1);
    run(&mut m, 10);
    w(&m, adc + 0x28, 1);
    w(&m, adc + 0xC, 1 << 10 | 3 << 6);
    w(&m, adc + 8, 4);
    w(&m, T3 + ARR, 499);
    w(&m, T3 + CR2, 2 << 4);
    w(&m, T3 + CR1, 1);
    run(&mut m, 499);
    assert_eq!(r(&m, adc) & 4, 0);
    run(&mut m, 12);
    assert_eq!(r(&m, adc) & 4, 4);
    assert_eq!(r(&m, adc + 0x40), 0x123);
    run(&mut m, 480);
    assert_eq!(r(&m, adc) & 4, 0);
    run(&mut m, 20);
    assert_eq!(r(&m, adc) & 4, 4, "every update");
    assert_clean(&m);
}

#[test]
fn missing_registers_and_modes_are_reported() {
    let m = clocked();
    w(&m, T6 + CCR1, 1); // basic timer
    w(&m, T14 + BDTR, 1);
    w(&m, T16 + SMCR, 1);
    w(&m, T3 + SMCR, 1 << 4 | 4); // ITR1
    w(&m, T3 + SMCR, 3); // encoder
    w(&m, T16 + CR1, 1 << 4); // no down counting
    assert_eq!(errors(&m), [T6 + CCR1, T14 + BDTR, T16 + SMCR, T3 + SMCR, T3 + SMCR, T16 + CR1]);
}

#[test]
fn the_break_lock_freezes_its_bits() {
    let m = clocked();
    w(&m, T16 + BDTR, 1 << 8 | 0x20);
    w(&m, T16 + BDTR, 1 << 15 | 0x3F);
    assert_eq!(r(&m, T16 + BDTR), 1 << 15 | 1 << 8 | 0x20);
    assert_clean(&m);
}

const READ_ONLY: [u32; 2] = [T6 + SMCR, T14 + SMCR];
const ZERO_WRITES: [u32; 3] = [T14 + CR2, T16 + SMCR, T17 + SMCR];

#[test]
fn timer_probes_are_strict_by_default() {
    for address in READ_ONLY.into_iter().chain(ZERO_WRITES) {
        let m = clocked();
        r(&m, address);
        w(&m, address, 0);
        assert_eq!(errors(&m), [address, address]);
    }
}

#[test]
fn timer_probes_account_for_reads_and_neutral_writes() {
    let m = clocked();
    let bus = &m.sys.p.f4.f0.timer_bus;
    bus.set_mode(TimerBusMode::ReadZero);
    for address in ZERO_WRITES {
        for _ in 0..2 {
            assert_eq!(r(&m, address), 0);
            w(&m, address, 0);
        }
        assert_eq!(bus.counts(address), Some((2, 2)));
    }
    for address in READ_ONLY {
        assert_eq!(r(&m, address), 0);
        assert_eq!(bus.counts(address), Some((1, 0)));
    }
    assert_eq!(bus.counts(T6 + CR2), None);
    assert_clean(&m);
}

#[test]
fn a_read_override_is_local_to_one_word_and_one_chip() {
    let a = clocked();
    let b = clocked();
    let bus = &a.sys.p.f4.f0.timer_bus;
    let word = T6 + SMCR;
    assert!(!bus.set_read_value(word + 1, 6));
    assert!(!bus.set_read_value(T3 + SMCR, 6));
    assert!(bus.set_read_value(word, 6));
    assert_eq!(r(&a, word), 6);
    r(&a, T14 + SMCR);
    w(&a, word, 0);
    r(&b, word);
    assert_eq!(errors(&a), [T14 + SMCR, word]);
    assert_eq!(errors(&b), [word]);
    assert_eq!(bus.counts(word), Some((1, 0)));
}

#[test]
fn probe_values_do_not_authorize_writes_or_survive_mode_selection() {
    let m = clocked();
    let bus = &m.sys.p.f4.f0.timer_bus;
    bus.set_mode(TimerBusMode::ReadBit0);
    let words = [T6 + SMCR, T14 + CR2, T14 + SMCR, T16 + SMCR, T17 + SMCR];
    for (i, &word) in words.iter().enumerate() {
        assert!(bus.set_read_value(word, 0x8000_0000 | i as u32));
    }
    for (i, &word) in words.iter().enumerate() {
        assert_eq!(r(&m, word), 0x8000_0000 | i as u32);
        w(&m, word, 1 << 31);
    }
    assert_eq!(errors(&m), words);
    bus.set_mode(TimerBusMode::ReadBit0);
    for word in words {
        assert_eq!(r(&m, word), 1);
        assert_eq!(bus.counts(word), Some((2, 0)));
    }
    assert!(bus.set_read_value(T16 + SMCR, 0));
    bus.set_mode(TimerBusMode::Strict);
    r(&m, T16 + SMCR);
    w(&m, T16 + SMCR, 0);
    assert_eq!(errors(&m)[5..], [T16 + SMCR; 2]);
}

#[test]
fn hardware_trigger_does_not_count_as_a_software_start() {
    let mut m = clocked();
    w(&m, A, 0x2800_2000);
    w(&m, A + 0x20, 1 << 24); // PA6 AF1, TIM3_CH1
    w(&m, T3 + CCMR1, 1);
    w(&m, T3 + CCER, 1);
    w(&m, T3 + SMCR, 5 << 4 | 6); // TI1FP1, trigger mode
    run(&mut m, 5);
    m.sys.p.f4.drive_pin(&m.sys, 0, 6, Some(true));
    assert_eq!(r(&m, T3 + CR1) & 1, 1);
    let bus = &m.sys.p.f4.f0.timer_bus;
    assert_eq!(bus.counter_starts(3), Some(0));
    w(&m, T3 + CR1, 0);
    w(&m, T3 + CR1, 1);
    bus.set_mode(TimerBusMode::ReadZero);
    assert_eq!(bus.counter_starts(3), Some(1));
    assert_clean(&m);
}

#[test]
fn timer_start_counts_distinguish_equal_final_states() {
    let m = clocked();
    let bus = &m.sys.p.f4.f0.timer_bus;
    for value in [1, 1, 0, 1, 0] {
        w(&m, T6 + CR1, value);
    }
    assert_eq!(r(&m, T6 + CR1), r(&m, T14 + CR1));
    assert_eq!(bus.counter_starts(6), Some(2));
    assert_eq!(bus.counter_starts(14), Some(0));
    assert_eq!(bus.counter_starts(2), None);
    assert_eq!(bus.counter_starts(255), None);
    assert_clean(&m);
}

#[test]
fn timer_probes_never_mask_other_offsets_or_writes() {
    let m = clocked();
    let bus = &m.sys.p.f4.f0.timer_bus;
    bus.set_mode(TimerBusMode::ReadZero);
    for address in READ_ONLY {
        w(&m, address, 0);
        assert_eq!(bus.counts(address), Some((0, 0)));
    }
    for address in ZERO_WRITES {
        w(&m, address, 1);
        w(&m, address, 1 << 31); // Test the full word before the timer masks it to 16 bits.
        assert_eq!(bus.counts(address), Some((0, 0)));
    }
    r(&m, T6 + CR2);
    w(&m, T14 + BDTR, 0);
    let mut expected = READ_ONLY.to_vec();
    expected.extend(ZERO_WRITES.into_iter().flat_map(|address| [address; 2]));
    expected.extend([T6 + CR2, T14 + BDTR]);
    assert_eq!(errors(&m), expected);
}

#[test]
fn timer_probes_require_a_clocked_aligned_word() {
    let address = T14 + CR2;
    let m = chip();
    let bus = &m.sys.p.f4.f0.timer_bus;
    bus.set_mode(TimerBusMode::ReadHigh);
    assert_eq!(r(&m, address), 0);
    w(&m, address, 0);
    w(&m, RCC_APB1ENR, 1 << 8); // TIM14EN
    for size in [1, 2] {
        assert_eq!(m.sys.p.read(&m.sys, address, size), 0);
        m.sys.p.write(&m.sys, address, size, 0);
    }
    assert_eq!(errors(&m), [address; 6]);
    assert_eq!(r(&m, address + 1), 0);
    w(&m, address + 1, 0);
    assert_eq!(m.sys.strict_errors(), 8);
    assert_eq!(bus.counts(address), Some((0, 0)));
    assert_eq!(r(&m, address), u32::MAX);
}

#[test]
fn timer_probes_sensitivity_modes_never_model_storage() {
    let m = clocked();
    let bus = &m.sys.p.f4.f0.timer_bus;
    bus.set_mode(TimerBusMode::ReadHigh);
    w(&m, T16 + CR2, 1 << 8);
    let address = T16 + SMCR;
    w(&m, address, 0);
    assert_eq!(r(&m, address), u32::MAX);
    assert_eq!(r(&m, T16 + CR2), 1 << 8);
    assert_clean(&m);
    w(&m, address, u32::MAX);
    bus.set_mode(TimerBusMode::ReadBit0);
    assert_eq!(r(&m, address), 1);
    w(&m, address, 1);
    bus.set_mode(TimerBusMode::Strict);
    r(&m, address);
    w(&m, address, 0);
    assert_eq!(errors(&m), [address; 4]);
    assert_eq!(bus.counts(address), Some((2, 1)));
}

#[test]
fn timer_probes_do_not_accept_indirect_dma_bursts() {
    let m = clocked();
    let bus = &m.sys.p.f4.f0.timer_bus;
    bus.set_mode(TimerBusMode::ReadHigh);
    w(&m, T16 + 0x48, SMCR / 4); // DCR selects a single reserved word.
    assert_eq!(r(&m, T16 + 0x4C), 0);
    w(&m, T16 + 0x4C, 0);
    assert_eq!(errors(&m), [T16 + SMCR; 2]);
    assert_eq!(bus.counts(T16 + SMCR), Some((0, 0)));
}
