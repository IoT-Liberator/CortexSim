//! Clock transitions through the same RCC and APB slots used by firmware.
use super::{Req, IDLE, RE, RTOEN, RTOF, RXNE, TC, TE, TXE, UE};
use crate::f0::testkit::*;
use crate::mcu::Mcu;

const U1: u32 = 0x4001_3800;
const U2: u32 = 0x4000_4400;
const USART1EN: u32 = 1 << 14;
const USART2EN: u32 = 1 << 17;
const RCC: u32 = 0x4002_1000;

fn gate(m: &Mcu, enabled: bool) {
    let other = r(m, RCC_APB2ENR) & !USART1EN;
    w(m, RCC_APB2ENR, other | if enabled { USART1EN } else { 0 });
}

fn sent(m: &Mcu, index: usize) -> Vec<(u64, u8)> {
    m.sys.p.f4.uart_tx.borrow()[index]
        .iter()
        .map(|b| (b.cycle, b.byte))
        .collect()
}

fn feed(m: &Mcu, b: u8) {
    m.sys.p.f4.uart_rx.borrow_mut()[1].push_back(b);
    m.sys.p.rx_byte(&m.sys, U1, b);
}

fn usart_at_48_mhz() -> Mcu {
    let mut m = clocked();
    w(&m, 0x4002_2000, 0x11); // one flash wait state
    w(&m, RCC + 4, 10 << 18);
    w(&m, RCC, 0x0100_0083);
    run(&mut m, 1608);
    w(&m, RCC + 4, 10 << 18 | 2); // 48 MHz, PCLK = HCLK
    w(&m, U1 + 12, 417);
    w(&m, U1, UE | TE);
    m
}

#[test]
fn gate_72_cycles_into_a_4170_cycle_frame() {
    let mut m = usart_at_48_mhz();
    run(&mut m, 4200);
    w(&m, U1 + 0x28, 0x53);
    run(&mut m, 72);
    w(&m, U1 + 0x28, 0x71);
    gate(&m, false);
    run(&mut m, 48_071);
    assert!(sent(&m, 1).is_empty());
    assert_eq!(m.sys.p.f4.f0.usart_interruptions[0].get(), 1);
    let resumed = m.now();
    gate(&m, true);
    run(&mut m, 4097);
    assert!(sent(&m, 1).is_empty());
    run(&mut m, 4172);
    assert_eq!(
        sent(&m, 1),
        [(resumed + 4098, 0x53), (resumed + 8268, 0x71)]
    );
    assert_eq!(r(&m, U1 + 0x1C) & (TXE | TC), TXE | TC);
    assert_clean(&m);
}

#[test]
fn usart2_idle_preamble_and_frame_consume_only_clocked_cycles() {
    let mut m = clocked();
    let on = r(&m, RCC_APB1ENR);
    w(&m, U2 + 12, 80);
    w(&m, U2, UE | TE);
    w(&m, U2 + 0x28, 0x41);
    for _ in 0..2 {
        run(&mut m, 500);
        w(&m, RCC_APB1ENR, on & !USART2EN);
        run(&mut m, 2000);
        w(&m, RCC_APB1ENR, on);
    }
    run(&mut m, 601);
    assert_eq!(sent(&m, 2), [(5600, 0x41)]);
    assert_eq!(m.sys.p.f4.f0.usart_interruptions[1].get(), 1);
    assert_eq!(m.sys.p.f4.f0.first_usart_interruption[1].get(), Some(3000));
    assert_clean(&m);
}

#[test]
fn queued_input_irq_dma_idle_and_timeout_follow_the_clock() {
    let mut m = clocked();
    w(&m, U1 + 12, 80);
    w(&m, U1 + 0x14, 25);
    w(&m, U1 + 4, RTOEN);
    w(&m, U1 + 8, 3 << 6);
    w(&m, U1, UE | RE | TE | RXNE);
    let req = |m: &Mcu, line: Req| m.sys.p.f4.f0.req.get() & (1 << line as u8) != 0;
    feed(&m, 0x31);
    run(&mut m, 300);
    gate(&m, false);
    assert!(!req(&m, Req::Usart1Tx));
    run(&mut m, 900);
    feed(&m, 0x32);
    run(&mut m, 3000);
    assert!(!pending(&m, 27));
    assert!(!req(&m, Req::Usart1Rx));
    gate(&m, true);
    assert!(req(&m, Req::Usart1Tx));
    run(&mut m, 499);
    assert!(!pending(&m, 27));
    run(&mut m, 2);
    assert!(pending(&m, 27));
    assert!(req(&m, Req::Usart1Rx));
    assert_eq!(r(&m, U1 + 0x24), 0x31);
    run(&mut m, 899);
    gate(&m, false);
    assert!(!pending(&m, 27));
    assert!(!req(&m, Req::Usart1Rx));
    run(&mut m, 4000);
    gate(&m, true);
    assert_eq!(r(&m, U1 + 0x24), 0x32);
    run(&mut m, 699);
    assert_eq!(r(&m, U1 + 0x1c) & (IDLE | RTOF), 0);
    run(&mut m, 1);
    assert_eq!(r(&m, U1 + 0x1c) & (IDLE | RTOF), IDLE);
    run(&mut m, 1200);
    assert_eq!(r(&m, U1 + 0x1c) & (IDLE | RTOF), IDLE | RTOF);
    assert_clean(&m);
}

#[test]
fn gating_on_a_stop_bit_boundary_never_replays_a_completed_byte() {
    let mut m = clocked();
    w(&m, U1 + 12, 80);
    w(&m, U1, UE | TE);
    run(&mut m, 800);
    w(&m, U1 + 0x28, 1);
    w(&m, U1 + 0x28, 2);
    run(&mut m, 800);
    gate(&m, false);
    assert_eq!(sent(&m, 1), [(1600, 1)]);
    run(&mut m, 3000);
    gate(&m, true);
    run(&mut m, 801);
    assert_eq!(sent(&m, 1), [(1600, 1), (5400, 2)]);
    assert_clean(&m);
}

#[test]
fn a_new_apb_prescaler_scales_only_remaining_bit_times() {
    let mut m = clocked();
    w(&m, U1 + 12, 80);
    w(&m, U1, UE | TE);
    w(&m, U1 + 0x28, 1);
    run(&mut m, 1057);
    gate(&m, false);
    w(&m, RCC + 4, 4 << 8);
    run(&mut m, 4000);
    gate(&m, true);
    run(&mut m, 1087);
    assert_eq!(sent(&m, 1), [(5057 + 543 * 2, 1)]);
    assert_clean(&m);
}

#[test]
fn reset_while_gated_and_ue_clear_after_resume_both_abandon_frames() {
    for reset in [false, true] {
        let mut m = clocked();
        w(&m, U1 + 12, 80);
        w(&m, U1, UE | TE | RE);
        run(&mut m, 800);
        w(&m, U1 + 0x28, 1);
        w(&m, U1 + 0x28, 2);
        feed(&m, 3);
        run(&mut m, 30);
        gate(&m, false);
        if reset {
            w(&m, RCC + 12, USART1EN);
            w(&m, RCC + 12, 0);
        }
        run(&mut m, 2000);
        gate(&m, true);
        if !reset {
            w(&m, U1, 0);
        }
        run(&mut m, 3000);
        assert!(sent(&m, 1).is_empty());
        assert_eq!(r(&m, U1 + 0x1c), TXE | TC);
        assert_eq!(r(&m, U1 + 12), if reset { 0 } else { 80 });
        assert_clean(&m);
    }
}

#[test]
fn stopping_a_busy_timer_still_reports_and_does_not_skip_the_usart() {
    let mut m = clocked();
    let on = r(&m, RCC_APB2ENR);
    w(&m, 0x4001_2c00, 1); // TIM1.CEN
    w(&m, U1 + 12, 80);
    w(&m, U1, UE | TE);
    w(&m, U1 + 0x28, 1);
    run(&mut m, 900);
    w(&m, RCC_APB2ENR, on & !(USART1EN | 1 << 11));
    w(&m, U1 + 0x28, 2);
    assert_eq!(r(&m, U1 + 0x1c), 0);
    run(&mut m, 900);
    assert!(sent(&m, 1).is_empty());
    w(&m, RCC_APB2ENR, on);
    run(&mut m, 1600);
    assert_eq!(sent(&m, 1), [(2500, 1)]);
    assert_eq!(errors(&m), [RCC_APB2ENR, U1 + 0x28, U1 + 0x1c]);
}

#[test]
fn resuming_without_a_kernel_clock_is_reported_and_cannot_spin() {
    let mut m = clocked();
    w(&m, U1 + 12, 80);
    w(&m, U1, UE | TE);
    w(&m, U1 + 0x28, 1);
    run(&mut m, 900);
    gate(&m, false);
    w(&m, RCC + 0x30, 2); // LSE off
    gate(&m, true);
    run(&mut m, 3000);
    assert!(sent(&m, 1).is_empty());
    assert_eq!(errors(&m), [RCC_APB2ENR]);
    gate(&m, false);
    w(&m, RCC + 0x30, 0);
    gate(&m, true);
    run(&mut m, 701);
    assert_eq!(sent(&m, 1), [(4600, 1)]);
    assert_eq!(errors(&m), [RCC_APB2ENR]);
}

#[test]
fn idle_receiver_does_not_consume_a_new_frame_while_stopped() {
    let mut m = clocked();
    w(&m, U1 + 12, 80);
    w(&m, U1, UE | RE);
    gate(&m, false);
    feed(&m, 0x41);
    run(&mut m, 1600);
    assert_eq!(m.sys.p.f4.uart_rx.borrow()[1].len(), 1);
    gate(&m, true);
    run(&mut m, 799);
    assert_eq!(r(&m, U1 + 0x1c) & RXNE, 0);
    run(&mut m, 1);
    assert_eq!(r(&m, U1 + 0x24), 0x41);
    assert_eq!(m.sys.p.f4.f0.usart_interruptions[0].get(), 0);
    assert_clean(&m);
}

fn phase_sweep(divider: u64) {
    // At 48 MHz, one cycle spans 20833 and one third picoseconds.
    // Vary the phases of all three edges independently.
    for start in 0..3 {
        for before in 72..75 {
            for paused in 48_070..48_073 {
                let mut m = usart_at_48_mhz();
                run(&mut m, 4200 + start);
                w(&m, U1 + 0x28, 0x53);
                run(&mut m, before);
                gate(&m, false);
                if divider == 2 {
                    w(&m, RCC + 4, 10 << 18 | 2 | 4 << 8);
                }
                run(&mut m, paused);
                gate(&m, true);
                let remaining = (4170 - before) * divider;
                let due = m.now() + remaining;
                run(&mut m, remaining - 1);
                assert_eq!(r(&m, U1 + 0x1C) & TC, 0);
                run(&mut m, 1);
                assert_eq!(r(&m, U1 + 0x1C) & TC, TC, "{start}, {before}, {paused}");
                assert_eq!(sent(&m, 1), [(due, 0x53)]);
                assert_clean(&m);
            }
        }
    }
}

#[test]
fn gate_phase_does_not_add_a_cycle_at_48_mhz() {
    phase_sweep(1);
}

#[test]
fn changed_prescaler_preserves_fractional_phase() {
    phase_sweep(2);
}

#[test]
fn idle_receiver_can_be_reclocked_after_an_early_enable() {
    let mut m = clocked();
    w(&m, U1 + 12, 80);
    w(&m, U1, UE | RE);
    gate(&m, false);
    w(&m, RCC + 0x30, 2);
    gate(&m, true);
    w(&m, RCC + 0x30, 0);
    feed(&m, 0x41);
    run(&mut m, 801);
    assert_eq!(r(&m, U1 + 0x1c) & RXNE, RXNE);
    assert_eq!(r(&m, U1 + 0x24), 0x41);
    assert_clean(&m);
}

#[test]
fn an_independent_kernel_can_take_half_a_core_cycle_per_baud_tick() {
    for source in [0, 1] {
        let mut m = clocked();
        w(&m, RCC + 4, 8 << 4); // HCLK and PCLK at 4 MHz
        w(&m, RCC + 0x30, 1); // USART1 on SYSCLK at 8 MHz
        w(&m, U1 + 12, 81); // 40.5 core cycles per bit
        w(&m, U1, UE | TE);
        w(&m, U1 + 0x28, 1);
        run(&mut m, 471);
        gate(&m, false);
        run(&mut m, 500);
        w(&m, RCC + 0x30, source);
        gate(&m, true);
        let remaining = if source == 0 { 678 } else { 339 };
        run(&mut m, remaining);
        assert_eq!(r(&m, U1 + 0x1c) & TC, TC);
        assert_eq!(sent(&m, 1), [(971 + remaining, 1)]);
        assert_clean(&m);
    }
}

fn check_clock_switch(div: u64, source: u32, next: u32, brr: u32, before: u64, pause: u64) {
    let hpre = if div == 1 { 0 } else { div.ilog2() + 7 };
    let mut m = usart_at_48_mhz();
    w(&m, U1, 0);
    w(&m, RCC + 4, 10 << 18 | 2 | hpre << 4);
    w(&m, RCC + 0x30, source);
    w(&m, U1 + 12, brr);
    w(&m, U1, UE | TE);
    run(&mut m, 4200);
    w(&m, U1 + 0x28, 1);
    w(&m, U1 + 0x28, 2);
    run(&mut m, before);
    gate(&m, false);
    run(&mut m, pause);
    w(&m, RCC + 0x30, next);
    gate(&m, true);
    // Count both frames in kernel ticks before rounding to core cycles.
    let ticks = |src| if src == 1 { div } else { 1 };
    let due = |n: u64| {
        let left = n * 10 * u64::from(brr) - before * ticks(source);
        m.now() + left.div_ceil(ticks(next))
    };
    let expected = [(due(1), 1), (due(2), 2)];
    run(&mut m, 8400);
    assert_eq!(
        sent(&m, 1),
        expected,
        "{div} {source} {next} {brr} {before} {pause}"
    );
    assert_clean(&m);
}

#[test]
fn buffered_frames_follow_kernel_ticks_across_clock_source_changes() {
    for div in [1, 2, 4, 8] {
        for (source, next) in [(0, 0), (0, 1), (1, 0), (1, 1)] {
            for brr in 416..=418 {
                for before in 72..75 {
                    for pause in 70..73 {
                        check_clock_switch(div, source, next, brr, before, pause);
                    }
                }
            }
        }
    }
}

#[test]
fn interruption_history_survives_peripheral_reset() {
    let mut m = clocked();
    for _ in 0..2 {
        gate(&m, true);
        w(&m, U1 + 12, 80);
        w(&m, U1, UE | TE);
        w(&m, U1 + 0x28, 1);
        run(&mut m, 900);
        gate(&m, false);
        w(&m, RCC + 12, USART1EN);
        w(&m, RCC + 12, 0);
    }
    assert_eq!(m.sys.p.f4.f0.usart_interruptions[0].get(), 2);
    assert_eq!(m.sys.p.f4.f0.first_usart_interruption[0].get(), Some(900));
    assert_eq!(m.sys.p.f4.f0.first_usart_interruption[1].get(), None);
    assert_clean(&m);
}

#[test]
fn two_prescaler_changes_preserve_every_partial_kernel_tick() {
    for div in [2u64, 4, 8, 16] {
        for before in 65..=80 {
            let mut m = clocked();
            let lower = (div.ilog2() + 3) << 8;
            w(&m, RCC + 4, lower);
            w(&m, U1 + 12, 80);
            w(&m, U1, UE | TE);
            run(&mut m, 800 * div);
            w(&m, U1 + 0x28, 1);
            w(&m, U1 + 0x28, 2);
            run(&mut m, before);
            gate(&m, false);
            w(&m, RCC + 4, 0);
            run(&mut m, 500);
            gate(&m, true);
            run(&mut m, 70);
            gate(&m, false);
            w(&m, RCC + 4, lower);
            run(&mut m, 500);
            gate(&m, true);
            let due = m.now() + 800 * div - before - 70 * div;
            run(&mut m, 1600 * div);
            assert_clean(&m);
            let actual = sent(&m, 1);
            assert_eq!(actual, [(due, 1), (due + 800 * div, 2)], "{div} {before}");
        }
    }
}
