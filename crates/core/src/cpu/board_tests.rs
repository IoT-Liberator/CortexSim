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
