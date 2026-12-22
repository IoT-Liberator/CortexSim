//! Firmware-independent checks of the STM32F1 board and Cortex-M3 exception path.

use crate::native::{
    board_step, rustcpu_fault, rustcpu_init, rustcpu_load, rustcpu_pc, rustcpu_regs,
    rustcpu_set_pc, rustcpu_set_reg,
};
use crate::peripherals::nvic::irq;
use crate::{periph_read, periph_write, process_batch, sys, VmEvent};

const FLASH: u32 = 0x0800_0000;
const MAIN: u32 = FLASH + 0x100;
const HANDLER: u32 = FLASH + 0x180;
const STACK: u32 = 0x2000_1000;
const ICSR: u32 = 0xe000_ed04;
const SHPR1: u32 = 0xe000_ed18;
const SHPR2: u32 = 0xe000_ed1c;
const SHPR3: u32 = 0xe000_ed20;
const PENDSVSET: u32 = 1 << 28;
const PENDSTSET: u32 = 1 << 26;
const RCC: u32 = 0x4002_1000;
const TIM6: u32 = 0x4000_1000;

fn load(code: &[u16]) {
    crate::init();
    crate::set_intr_masks(0, 0);
    rustcpu_init(STACK, MAIN, 4096, 4096);
    let bytes: Vec<_> = code.iter().flat_map(|word| word.to_le_bytes()).collect();
    rustcpu_load(&bytes, MAIN);
}

fn step(count: u32) {
    let elapsed = board_step(count);
    assert_eq!(rustcpu_fault(), Vec::<u32>::new(), "pc={:#x}", rustcpu_pc());
    assert_eq!(elapsed, count);
    process_batch(elapsed);
}

#[test]
fn basepri_max_can_only_tighten_the_mask() {
    let _held = crate::test_util::lock();
    // MSR BASEPRI_MAX, r0 ; MRS r1, BASEPRI
    // MSR BASEPRI, r0     ; MRS r1, BASEPRI
    load(&[0xf380, 0x8812, 0xf3ef, 0x8111, 0xf380, 0x8811, 0xf3ef, 0x8111]);
    for (offset, input, expected) in [
        (0, 0x8f, 0x80),
        (0, 0xb0, 0x80),
        (0, 0, 0x80),
        (0, 0x36, 0x30),
        (8, 0xaf, 0xa0),
        (8, 0, 0),
    ] {
        rustcpu_set_reg(0, input);
        rustcpu_set_pc(MAIN + offset);
        step(2);
        assert_eq!(rustcpu_regs()[1], expected, "input={input:#x}");
        assert_eq!(rustcpu_pc() & !1, MAIN + offset + 8);
    }
}

#[test]
fn aircr_key_is_in_the_upper_halfword_and_prigroup_survives_readback() {
    let _held = crate::test_util::lock();
    load(&[]);
    const AIRCR: u32 = 0xe000_ed0c;
    assert_eq!(periph_read(AIRCR, 4), 0xfa05_0000);
    // M4.0.0 reads PRIGROUP back to encode its interrupt priorities.
    periph_write(AIRCR, 4, 0x05fa_0300);
    assert_eq!(periph_read(AIRCR, 4), 0xfa05_0300);
    periph_write(AIRCR, 4, 0xfa05_0700); // VECTKEYSTAT cannot authorize a store.
    periph_write(AIRCR, 4, 0x0000_05fa);
    assert_eq!(periph_read(AIRCR, 4), 0xfa05_0300);

    // In group 3, priority 15 occupies the upper four bits of the IPR byte.
    // TIM6 must remain pending while the scheduler holds BASEPRI at 0xb0.
    periph_write(0xe000_e400 + 54, 1, 0xf0);
    let mut nvic = sys().p.nvic.borrow_mut();
    nvic.enable_irq(54);
    nvic.set_intr_pending(54);
    assert!(!nvic.has_pending_masked(0, 0xb0));
    assert!(nvic.has_pending_masked(0, 0));
}

#[test]
fn shpr_byte_and_word_access_agree_with_nvic_priorities() {
    let _held = crate::test_util::lock();
    load(&[]);
    periph_write(SHPR1, 4, 0xff3f_2f1f);
    periph_write(SHPR1, 1, 0x4f);
    assert_eq!(periph_read(SHPR1, 4), 0x0030_2040);
    periph_write(SHPR2, 4, 0x5fff_ffff);
    assert_eq!(periph_read(SHPR2, 4), 0x5000_0000);
    periph_write(SHPR3, 4, u32::MAX);
    periph_write(SHPR3 + 2, 1, 0x7d);
    periph_write(SHPR3 + 3, 1, 0x81);
    assert_eq!(periph_read(SHPR3, 4), 0x8070_0000);
    assert_eq!(periph_read(SHPR3 + 2, 1), 0x70);

    let nvic = sys().p.nvic.borrow();
    for (exception, priority) in [
        (irq::MEM_MANAGE, 0x40),
        (irq::BUS_FAULT, 0x20),
        (irq::USAGE_FAULT, 0x30),
        (irq::SVCALL, 0x50),
        (irq::PENDSV, 0x70),
        (irq::SYSTICK, 0x80),
    ] {
        assert_eq!(nvic.exception_priority(exception), priority);
    }
}

#[test]
fn icsr_reports_pending_exception_number_without_consuming_it() {
    let _held = crate::test_util::lock();
    load(&[]);
    let pending = || (periph_read(ICSR, 4) >> 12) & 0x1ff;
    periph_write(SHPR3, 4, 0x4080_0000);
    periph_write(ICSR, 4, PENDSVSET | PENDSTSET);
    assert_eq!(pending(), 15); // SysTick wins on priority, despite its higher vector.
    crate::set_intr_masks(1, 0);
    assert_eq!(pending(), 15); // PRIMASK does not affect VECTPENDING.
    crate::set_intr_masks(0, 0x40);
    assert_eq!(pending(), 0);
    assert_eq!(periph_read(ICSR, 4) & (PENDSVSET | PENDSTSET), PENDSVSET | PENDSTSET);
    crate::set_intr_masks(0, 0);
    periph_write(ICSR, 4, 1 << 25); // PENDSTCLR
    assert_eq!(pending(), 14);
    assert_eq!(periph_read(ICSR, 4) & (PENDSVSET | PENDSTSET), PENDSVSET);
    periph_write(ICSR, 4, 1 << 27); // PENDSVCLR
    assert_eq!(pending(), 0);

    // External IRQs follow the 16 architectural exception slots.
    sys().p.nvic.borrow_mut().set_intr_pending(54);
    assert_eq!(pending(), 0);
    sys().p.nvic.borrow_mut().enable_irq(54);
    assert_eq!(pending(), 70);
}

fn install_pendsv() {
    rustcpu_load(&(HANDLER | 1).to_le_bytes(), FLASH + 14 * 4);
    rustcpu_load(&0x4770u16.to_le_bytes(), HANDLER); // BX LR
    periph_write(SHPR3 + 2, 1, 0x80);
}

#[test]
fn board_step_delivers_pendsv_only_after_basepri_is_cleared() {
    let _held = crate::test_util::lock();
    // MSR BASEPRI, r0 ; NOP ; MSR BASEPRI, r1 ; B .
    load(&[0xf380, 0x8811, 0xbf00, 0xf381, 0x8811, 0xe7fe]);
    install_pendsv();
    rustcpu_set_reg(0, 0x80);
    step(1);
    periph_write(ICSR, 4, PENDSVSET);
    step(1);
    assert_eq!(rustcpu_pc() & !1, MAIN + 6);
    assert_eq!(rustcpu_regs()[19], 0);
    step(1);
    assert_eq!(rustcpu_pc() & !1, HANDLER);
    assert_eq!(rustcpu_regs()[19], 14);
    step(1);
    assert_eq!(rustcpu_pc() & !1, MAIN + 10);
    assert_eq!(rustcpu_regs()[13], STACK);
    assert_eq!(rustcpu_regs()[19], 0);
    assert_eq!(periph_read(ICSR, 4) & PENDSVSET, 0);
}

#[test]
fn board_step_credits_wfi_until_the_host_delivers_an_interrupt() {
    let _held = crate::test_util::lock();
    load(&[0xbf30, 0xe7fe]); // WFI ; B .
    install_pendsv();
    step(128);
    step(17);
    assert_eq!(crate::instruction_count_now(), 145);
    assert_eq!(rustcpu_pc() & !1, MAIN + 2);
    periph_write(ICSR, 4, PENDSVSET);
    step(1); // Wake and execute the handler's BX LR.
    assert_eq!(rustcpu_pc() & !1, MAIN + 2);
    assert_eq!(rustcpu_regs()[13], STACK);
    assert_eq!(periph_read(ICSR, 4) & PENDSVSET, 0);
}

fn switch_to_pll() {
    // HSE 8 MHz × 9, APB1 divided by two, APB2 undivided.
    periph_write(RCC, 4, 0x0101_0083);
    periph_write(RCC + 4, 4, (7 << 18) | (1 << 16) | (4 << 8) | 2);
}

#[test]
fn clock_status_follows_pll_to_hsi_even_with_old_status_bits_in_write() {
    let _held = crate::test_util::lock();
    load(&[]);
    assert_eq!(crate::rcc_sysclk_hz(), 8_000_000);
    switch_to_pll();
    let cfgr = periph_read(RCC + 4, 4);
    assert_eq!(cfgr & 0xf, 0xa);
    assert_eq!(crate::rcc_clocks_hz(), [72_000_000, 72_000_000, 36_000_000, 72_000_000]);
    periph_write(RCC + 4, 4, cfgr & !3);
    assert_eq!(periph_read(RCC + 4, 4), cfgr & !0xf);
    assert_eq!(crate::rcc_sysclk_hz(), 8_000_000);
}

#[test]
fn tim6_preserves_prescaler_remainder_across_128_instruction_batches() {
    let _held = crate::test_util::lock();
    load(&[0xe7fe]); // B .
    switch_to_pll();
    periph_write(RCC + 0x1c, 4, 1 << 4); // TIM6EN
    periph_write(TIM6 + 0x28, 2, 719);
    periph_write(TIM6 + 0x2c, 2, 99);
    periph_write(TIM6, 2, 1);
    // 72,000 / 128 = 562.5 batches. The second update lands exactly on a boundary.
    let mut overflows = Vec::new();
    for batch in 1..=1125 {
        step(128);
        assert_eq!(periph_read(TIM6 + 0x24, 2), (batch * 128 / 720) % 100);
        for event in crate::take_events() {
            if let VmEvent::TimUpdate { tim: 6 } = event {
                overflows.push(batch);
            }
        }
    }
    assert_eq!(overflows, [563, 1125]);
}

#[test]
fn live_regs_observes_one_instruction_at_a_time_without_consuming_events() {
    use crate::native::live_regs;
    let _held = crate::test_util::lock();
    // MOVS r0,#0x80 and MOVS r1,#7 can fuse in a normal batch.
    // MSR BASEPRI,r0 is a single 32-bit instruction.
    load(&[0x2080, 0x2107, 0xf380, 0x8811, 0xb401, 0xe7fe]);
    let raw = rustcpu_regs();
    sys().push_event(VmEvent::UartTx { usart: 2, byte: 0x42 });
    let initial = live_regs();
    assert_eq!(initial.len(), 23);
    assert_eq!(&initial[..15], &raw[..15]);
    assert_eq!(&initial[15..], &[MAIN, 0x0100_0000, 0, 0, 0, STACK, 0, 0]);
    assert_eq!(initial, live_regs());
    assert_eq!(raw, rustcpu_regs());
    assert_eq!(crate::instruction_count_now(), 0);
    assert!(matches!(
        crate::take_events().as_slice(),
        [VmEvent::UartTx { usart: 2, byte: 0x42 }]
    ));

    step(1);
    let first = live_regs();
    assert_eq!(&first[..2], &[0x80, 0]);
    assert_eq!(first[15], MAIN + 2);
    step(1);
    assert_eq!(live_regs()[1], 7);
    assert_eq!(live_regs()[15], MAIN + 4);
    step(1);
    assert_eq!(live_regs()[15], MAIN + 8);
    assert_eq!(live_regs()[22], 0x80);
    step(1); // PUSH {r0} changes the active MSP before any exception.
    let after_push = live_regs();
    assert_eq!(after_push[13], STACK - 4);
    assert_eq!(after_push[20], STACK - 4);
    assert_eq!(crate::instruction_count_now(), 4);
}

#[test]
fn live_regs_tracks_it_slots_and_the_active_exception() {
    use crate::native::live_regs;
    let _held = crate::test_util::lock();
    // CMP r0,#0 ; ITE EQ ; MOVS r0,#1 ; MOVS r0,#2 ; B .
    load(&[0x2800, 0xbf0c, 0x2001, 0x2002, 0xe7fe]);
    install_pendsv();
    step(2);
    assert_eq!(live_regs()[16] & 0x0600_fc00, 0x0c00);
    step(1);
    assert_eq!(live_regs()[16] & 0x0600_fc00, 0x1800);
    step(1);
    assert_eq!(live_regs()[0], 1);
    assert_eq!(live_regs()[16] & 0x0600_fc00, 0);
    rustcpu_load(&[0x00, 0xbf, 0x70, 0x47], HANDLER); // NOP ; BX LR
    periph_write(ICSR, 4, PENDSVSET);
    step(1);
    let irq = live_regs();
    assert_eq!(irq[15], HANDLER + 2);
    assert_eq!(irq[16] & 0x1ff, 14);
    assert_eq!(irq[19], 14);
    step(1);
    assert_eq!(live_regs()[19], 0);
}

#[test]
fn a_priority_zero_interrupt_does_not_preempt_hardfault() {
    let _held = crate::test_util::lock();
    load(&[]);
    let mut nvic = sys().p.nvic.borrow_mut();
    nvic.enable_irq(30);
    nvic.set_intr_pending(30); // priority 0, the most urgent programmable level
    nvic.push_active(irq::HARD_FAULT);
    assert!(!nvic.has_pending_masked(0, 0), "priority 0 preempted HardFault (-1)");
    nvic.clear_current_interrupt();
    nvic.push_active(irq::NMI);
    assert!(!nvic.has_pending_masked(0, 0), "priority 0 preempted NMI (-2)");
    nvic.clear_current_interrupt();
    assert!(nvic.has_pending_masked(0, 0));
}

#[test]
fn a_byte_store_to_an_ipr_word_keeps_the_other_lines() {
    let _held = crate::test_util::lock();
    load(&[]);
    const IPR21: u32 = 0xE000_E454; // lines 84..87
    periph_write(IPR21, 4, 0x4040_4040);
    periph_write(IPR21, 1, 0x60); // NVIC_SetPriority(84, 6): strb to lane 0
    assert_eq!(periph_read(IPR21, 4), 0x4040_4060);
    periph_write(IPR21 + 1, 1, 0x70);
    assert_eq!(periph_read(IPR21, 4), 0x4040_7060);
}

mod backup_tests {
    use super::*;
    const SECOND: u32 = 72_000_000;
    const RTC: u32 = 0x4000_2800;
    const BDCR: u32 = RCC + 0x20;
    const EXTI: u32 = 0x4001_0400;
    const SCR: u32 = 0xe000_ed10;
    const LSE: u32 = 0x8101;
    const DR1: u32 = 0x4000_6c04;

    fn start() {
        // CPSID i, WFI, MOVS r0,#7, CPSIE i, B .
        load(&[0xb672, 0xbf30, 0x2007, 0xb662, 0xe7fe]);
        switch_to_pll();
        periph_write(RCC + 0x1c, 4, 3 << 27);
        periph_write(0x420e_0020, 4, 1); // DBP via peripheral bit band
        periph_write(BDCR, 4, LSE);
        periph_write(RTC + 4, 2, 0x10);
        periph_write(RTC + 12, 2, 32767);
        periph_write(RTC + 4, 2, 0);
    }

    fn count() -> u32 {
        (periph_read(RTC + 0x18, 2) << 16) | periph_read(RTC + 0x1c, 2)
    }

    #[test]
    fn ten_seconds_with_lse_and_reload_zero_included() {
        let _held = crate::test_util::lock();
        start();
        crate::step_batch(10 * SECOND);
        assert_eq!(count(), 10);
        assert_eq!(periph_read(BDCR, 4), LSE | 2);
        crate::step_batch(SECOND / 2);
        assert_eq!(periph_read(RTC + 0x14, 2), 16383);
        periph_write(BDCR, 4, 0x101);
        crate::step_batch(SECOND);
        assert_eq!(count(), 10);
        periph_write(BDCR, 4, LSE);
        crate::step_batch(SECOND / 2);
        assert_eq!(count(), 11);
    }

    #[test]
    fn dbp_and_backup_reset_gate_the_whole_domain() {
        let _held = crate::test_util::lock();
        load(&[]);
        periph_write(RCC + 0x1c, 4, 3 << 27);
        periph_write(DR1, 2, 13);
        periph_write(BDCR, 4, LSE);
        periph_write(RTC + 0x1c, 2, 7);
        assert_eq!((periph_read(DR1, 2), periph_read(BDCR, 4), count()), (0, 0, 0));
        start();
        periph_write(DR1, 2, 99);
        assert_eq!(periph_read(DR1, 2), 99);
        crate::step_batch(SECOND);
        periph_write(BDCR, 4, 1 << 16);
        periph_write(DR1, 2, 13);
        periph_write(BDCR, 4, 0);
        crate::step_batch(SECOND);
        assert_eq!((periph_read(DR1, 2), periph_read(BDCR, 4), count()), (0, 0, 0));
    }

    fn sleep(exti: u32, irq: u32, rising: bool) {
        periph_write(SCR, 4, 4);
        periph_write(EXTI, 4, 1 << exti);
        periph_write(EXTI + if rising { 8 } else { 12 }, 4, 1 << exti);
        periph_write(0xe000_e104, 4, 1 << (irq - 32));
        rustcpu_load(&(HANDLER | 1).to_le_bytes(), FLASH + (16 + irq) * 4);
        rustcpu_load(&0x4770u16.to_le_bytes(), HANDLER);
        step(2);
        assert!(sys().cpu_sleeping.get());
    }

    fn check_resume(irq: u32) {
        let mask = 1 << (irq - 32);
        assert_eq!(periph_read(0xe000_e204, 4) & mask, mask);
        step(1);
        assert_eq!(rustcpu_regs()[0], 7);
        assert_eq!(rustcpu_regs()[17], 1); // PRIMASK remains set
        assert_eq!(periph_read(0xe000_e204, 4) & mask, mask);
        assert_eq!(crate::rcc_sysclk_hz(), 8_000_000);
        step(1);
        assert_eq!(rustcpu_pc() & !1, HANDLER);
        step(1);
        assert_eq!(rustcpu_regs()[19], 0);
    }

    #[test]
    fn alarm_wakes_stop_at_eight_seconds_without_global_irq() {
        let _held = crate::test_util::lock();
        start();
        periph_write(RTC + 4, 2, 0x10);
        periph_write(RTC + 0x20, 2, 0);
        periph_write(RTC + 0x24, 2, 8);
        periph_write(RTC + 4, 2, 0);
        sleep(17, 41, true);
        step(8 * SECOND - 3);
        assert_eq!(count(), 7);
        assert_eq!(periph_read(EXTI + 0x14, 4), 0);
        step(1);
        assert_eq!(count(), 8);
        assert_eq!(periph_read(EXTI + 0x14, 4), 1 << 17);
        assert_eq!(periph_read(0xe000_e200, 4) & 8, 0);
        check_resume(41);
    }

    #[test]
    fn falling_pa12_wakes_before_exception_entry() {
        let _held = crate::test_util::lock();
        start();
        crate::gpio_set_input(0, 12, true);
        sleep(12, 40, false);
        crate::gpio_set_input(0, 12, false);
        check_resume(40);
    }

    #[test]
    fn alarm_can_cross_counter_rollover_and_raise_both_interrupts() {
        let _held = crate::test_util::lock();
        start();
        periph_write(RTC, 2, 2);
        periph_write(RTC + 4, 2, 0x10);
        for (off, value) in [(0x18, 65535), (0x1c, 65534), (0x20, 0), (0x24, 0)] {
            periph_write(RTC + off, 2, value);
        }
        periph_write(RTC + 4, 2, 0);
        periph_write(EXTI, 4, 1 << 17);
        periph_write(EXTI + 8, 4, 1 << 17);
        crate::step_batch(3 * SECOND);
        assert_eq!(count(), 1);
        assert_eq!(periph_read(RTC + 4, 2) & 7, 7);
        assert_ne!(periph_read(0xe000_e200, 4) & 8, 0);
        assert_ne!(periph_read(0xe000_e204, 4) & (1 << 9), 0);
    }

    #[test]
    fn disabled_irq_cannot_wake_even_with_exti_unmasked() {
        let _held = crate::test_util::lock();
        start();
        periph_write(SCR, 4, 4);
        periph_write(EXTI, 4, 1 << 12);
        periph_write(EXTI + 8, 4, 1 << 12);
        assert_eq!(periph_read(0xe000_e104, 4) & (1 << 8), 0);
        step(2);
        crate::gpio_set_input(0, 12, true);
        step(32);
        assert!(sys().cpu_sleeping.get());
        periph_write(0xe000_e104, 4, 1 << 8);
        step(1);
        assert_eq!(rustcpu_regs()[0], 7);
    }

    #[test]
    fn only_actual_stop_freezes_systick_and_no_debt_is_replayed() {
        let _held = crate::test_util::lock();
        start();
        periph_write(0xe000_e014, 4, 999);
        periph_write(0xe000_e010, 4, 7);
        periph_write(SCR, 4, 4);
        crate::step_batch(1000);
        assert_ne!(periph_read(ICSR, 4) & PENDSTSET, 0);
        periph_write(ICSR, 4, 1 << 25);
        crate::gpio_set_input(0, 12, true);
        sleep(12, 40, false);
        step(SECOND);
        crate::gpio_set_input(0, 12, false);
        check_resume(40);
        assert_eq!(periph_read(ICSR, 4) & PENDSTSET, 0);
        assert_eq!(sys().p.nvic.borrow().systick_debt, 0);
    }

    #[test]
    fn alternate_oscillators_require_ready_and_selection_is_latched() {
        let _held = crate::test_util::lock();
        for (source, reload, ready) in [(0x8200, 39_999, RCC + 0x24), (0x8300, 62_499, RCC)] {
            load(&[]);
            sys().p.board_clock(SECOND); // this board's virtual clock is independent of HCLK
            periph_write(RCC + 0x1c, 4, 3 << 27);
            periph_write(0x420e_0020, 4, 1);
            periph_write(BDCR, 4, source);
            periph_write(RTC + 4, 2, 0x10);
            periph_write(RTC + 12, 2, reload);
            periph_write(RTC + 4, 2, 0);
            crate::step_batch(SECOND);
            assert_eq!(count(), 0);
            periph_write(ready, 4, if ready == RCC { 1 << 16 } else { 1 });
            crate::step_batch(SECOND - 1);
            assert_eq!(count(), 0);
            crate::step_batch(1);
            assert_eq!(count(), 1);
            periph_write(BDCR, 4, LSE);
            assert_eq!(periph_read(BDCR, 4) & 0x8300, source);
        }
    }

    #[test]
    fn watchdog_can_still_reset_a_starved_board_in_stop() {
        let _held = crate::test_util::lock();
        start();
        let kr = 0x4000_3000;
        periph_write(kr, 2, 0x5555);
        periph_write(kr + 4, 2, 6);
        periph_write(kr + 8, 2, 4095);
        periph_write(kr, 2, 0xcccc);
        sleep(12, 40, false);
        assert_eq!(crate::step_batch(1_887_436_800 - 3), 0);
        assert!(sys().cpu_sleeping.get());
        assert_eq!(count(), 26);
        assert_eq!(crate::step_batch(1), 1);
    }

    #[test]
    fn rtc_shadow_waits_for_an_actual_edge_and_retains_fraction_while_gated() {
        let _held = crate::test_util::lock();
        start();
        let crl = RTC + 4;
        let sync = 1 << 3;
        assert_eq!(periph_read(crl, 2) & sync, 0);
        // The first LSE edge falls between 2197 and 2198 board ticks.
        crate::step_batch(128);
        assert_eq!(periph_read(crl, 2) & sync, 0);
        crate::step_batch(2197 - 128);
        assert_eq!(periph_read(crl, 2) & sync, 0);
        periph_write(BDCR, 4, LSE & !(1 << 15));
        crate::step_batch(SECOND);
        assert_eq!(periph_read(crl, 2) & sync, 0);
        periph_write(BDCR, 4, LSE);
        crate::step_batch(1);
        assert_eq!(periph_read(crl, 2) & sync, sync);
        periph_write(crl, 2, 0);
        crate::step_batch(2196);
        assert_eq!(periph_read(crl, 2) & sync, 0);
        crate::step_batch(1);
        assert_eq!(periph_read(crl, 2) & sync, sync);
        assert_eq!(periph_read(RTC + 0x14, 2), 32765);
        assert_eq!(count(), 0);
    }
}
