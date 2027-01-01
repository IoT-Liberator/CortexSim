//! ARMv6-M core tests on a Cortex-M0 without a family, expectations from
//! DDI 0419.

use crate::chip::bare::CORTEX_M0;
use crate::chip::ChipDesc;
use crate::cpu::Memory;
use crate::mcu::{Mcu, Stop};
use crate::test_util::machine::{errors, run, w};

const CODE: u32 = 0x0800_0100;
const HANDLERS: u32 = 0x0800_0800;
const RET: u16 = 0x4770; // BX LR
const SPIN: u16 = 0xE7FE;

/// `code` at CODE; the handler of vector n is at HANDLERS + 16 n and spins,
/// or is what `handlers` gives.
fn prog(code: &[u16], handlers: &[(u32, &[u16])]) -> Mcu {
    prog_on(&CORTEX_M0, code, handlers)
}

fn prog_on(chip: &'static ChipDesc, code: &[u16], handlers: &[(u32, &[u16])]) -> Mcu {
    let mut m = Mcu::new(chip);
    let mut img = vec![0xFFu8; 0x1000];
    let mut put = |a: u32, h: u16| img[a as usize..a as usize + 2].copy_from_slice(&h.to_le_bytes());
    let mut word = |a: u32, v: u32| {
        put(a, v as u16);
        put(a + 2, (v >> 16) as u16);
    };
    word(0, 0x2000_1000);
    word(4, CODE | 1);
    for n in 2..48 {
        word(4 * n, (HANDLERS + 16 * n) | 1);
    }
    for n in 2..48 {
        put(HANDLERS - 0x0800_0000 + 16 * n, SPIN);
    }
    for (n, c) in handlers {
        c.iter().enumerate().for_each(|(i, h)| put(HANDLERS - 0x0800_0000 + 16 * n + 2 * i as u32, *h));
    }
    code.iter().chain([&SPIN]).enumerate().for_each(|(i, h)| put(0x100 + 2 * i as u32, *h));
    m.load(&img, 0x0800_0000);
    m.start_at_vector_table(0x0800_0000);
    m.stop_on_strict = false;
    m
}

/// Run one program for `n` instructions with r0-r7 preset.
fn exec(code: &[u16], regs: &[u32], n: u64) -> Mcu {
    let mut m = prog(code, &[]);
    m.cpu.regs.r[..regs.len()].copy_from_slice(regs);
    run(&mut m, n);
    m
}
fn hardfaults(code: &[u16], regs: &[u32]) -> bool {
    let m = exec(code, regs, 1);
    let stacked = {
        let sp = m.cpu.regs.msp;
        m.mem.read32(sp + 0x18)
    };
    m.cpu.ipsr == 3 && stacked == CODE
}

#[test]
fn armv7m_encodings_are_undefined() {
    for code in [
        &[0xBF08][..],         // IT EQ
        &[0xB100],             // CBZ
        &[0xB900],             // CBNZ
        &[0xE850, 0x1F00],     // LDREX
        &[0xF240, 0x0001],     // MOVW
        &[0xF000, 0x9000],     // B.W
        &[0xF000, 0x8000],     // BEQ.W
        &[0xFB90, 0xF0F1],     // SDIV
        &[0xF7F0, 0xA000],     // UDF.W
        &[0xF3BF, 0x8F2F],     // CLREX
        &[0xF8D0, 0x1000],     // LDR.W
        &[0xDE00],             // UDF
        &[0xBE00],             // BKPT
        &[0xB670],             // CPSID without I
        &[0xB673],             // CPSID IF
        &[0xBA80],             // hole in the REV group
    ] {
        assert!(hardfaults(code, &[0x2000_0100]), "{code:04x?}");
    }
}

#[test]
fn the_32_bit_encodings_that_exist() {
    for code in [
        &[0xF3BF, 0x8F4F][..], // DSB
        &[0xF3BF, 0x8F5F],     // DMB
        &[0xF3BF, 0x8F6F],     // ISB
        &[0xF3EF, 0x8010],     // MRS r0, PRIMASK
        &[0xF380, 0x8810],     // MSR PRIMASK, r0
    ] {
        let m = exec(code, &[1], 1);
        assert_eq!((m.cpu.ipsr, m.cpu.regs.r[15]), (0, CODE + 4 | 1), "{code:04x?}");
        assert!(errors(&m).is_empty());
    }
    let m = exec(&[0xF000, 0xF802], &[], 1); // BL +4
    assert_eq!((m.cpu.regs.r[15], m.cpu.regs.r[14]), (CODE + 8 | 1, CODE + 4 | 1));
    // BASEPRI and FAULTMASK are not registers of this core.
    let m = exec(&[0xF3EF, 0x8011], &[5], 1);
    assert_eq!((m.cpu.regs.r[0], errors(&m)), (0, vec![CODE]));
}

#[test]
fn unaligned_and_unmapped_accesses_fault() {
    for (op, a) in [(0x6801u16, 0x2000_0102u32), (0x8801, 0x2000_0101), (0x6001, 0x2000_0001), (0xC806, 0x2000_0102), (0x6801, 0x3000_0000)] {
        assert!(hardfaults(&[op], &[a]), "{op:04x} at {a:08x}");
    }
    let m = exec(&[0x8801], &[0x2000_0102], 1); // LDRH
    assert_eq!(m.cpu.ipsr, 0);
    // Execute-never regions.
    let m = exec(&[0x4700], &[0x4800_0001], 2);
    assert_eq!(m.cpu.ipsr, 3);
}

#[test]
fn clearing_the_thumb_bit_faults_on_the_next_instruction() {
    let m = exec(&[0x4700], &[CODE + 2], 2); // BX r0, even
    assert_eq!(m.cpu.ipsr, 3);
    let sp = m.cpu.regs.msp;
    assert_eq!(m.mem.read32(sp + 0x18), CODE + 2);
    assert_eq!(m.mem.read32(sp + 0x1C) >> 24 & 1, 0, "stacked EPSR.T");
}

#[test]
fn faults_inside_hardfault_lock_up() {
    let mut m = prog(&[0xDE00], &[(3, &[0xDE00])]);
    let t = m.now() + 10;
    assert!(matches!(m.run_until(t, &mut |_, _| Ok(None)), Stop::Fault { .. }));
}

#[test]
fn svc_runs_or_escalates() {
    let mut m = prog(&[0xDF05], &[]);
    run(&mut m, 1);
    assert_eq!(m.cpu.ipsr, 11);
    let sp = m.cpu.regs.msp;
    assert_eq!(m.mem.read32(sp + 0x18), CODE + 2);
    let m = exec(&[0xB672, 0xDF05], &[], 2); // PRIMASK set
    assert_eq!(m.cpu.ipsr, 3, "escalated");
}

#[test]
fn entry_aligns_the_stack_and_return_restores_it() {
    let mut m = prog(&[0xB081, 0xDF00], &[(11, &[RET])]); // SUB SP, #4
    m.cpu.regs.r[..4].copy_from_slice(&[1, 2, 3, 4]);
    m.cpu.regs.r[12] = 5;
    run(&mut m, 2);
    assert_eq!(m.cpu.regs.r[13], 0x2000_0FD8);
    assert_eq!(m.cpu.regs.r[14], 0xFFFF_FFF9);
    assert_eq!(m.mem.read32(0x2000_0FD8 + 0x1C) & 0x3FF, 1 << 9, "realigned");
    run(&mut m, 1);
    assert_eq!((m.cpu.regs.r[13], m.cpu.regs.r[15], m.cpu.ipsr), (0x2000_0FFC, CODE + 4 | 1, 0));
}

#[test]
fn the_process_stack_carries_thread_frames() {
    // MSR PSP, r0; MSR CONTROL, r1; SVC
    let mut m = prog(&[0xF380, 0x8809, 0xF381, 0x8814, 0xDF00], &[(11, &[RET])]);
    m.cpu.regs.r[0] = 0x2000_0800;
    m.cpu.regs.r[1] = 3; // nPRIV does not exist
    run(&mut m, 3);
    assert_eq!((m.cpu.regs.r[14], m.cpu.regs.r[13]), (0xFFFF_FFFD, 0x2000_1000));
    run(&mut m, 1);
    assert_eq!((m.cpu.regs.r[13], m.cpu.regs.control), (0x2000_0800, 2));
}

#[test]
fn two_priority_bits_decide_preemption() {
    let mut m = prog(&[], &[]);
    w(&m, 0xE000_E100, 0b111);
    w(&m, 0xE000_E400, 0x7F_BF_FF); // only bits 7:6 exist
    assert_eq!(m.sys.p.read(&m.sys, 0xE000_E400, 4), 0x40_80_C0);
    w(&m, 0xE000_E200, 1);
    run(&mut m, 2);
    assert_eq!(m.cpu.ipsr, 16);
    w(&m, 0xE000_E200, 4);
    run(&mut m, 2);
    assert_eq!(m.cpu.ipsr, 18, "priority 1 preempts 3");
    w(&m, 0xE000_E200, 2);
    run(&mut m, 2);
    assert_eq!(m.cpu.ipsr, 18, "priority 2 waits");
    // ICSR: VECTACTIVE 18, VECTPENDING 17, ISRPENDING.
    assert_eq!(m.sys.p.read(&m.sys, 0xE000_ED04, 4), 18 | 17 << 12 | 1 << 22);
    assert!(errors(&m).is_empty());
}

#[test]
fn primask_holds_interrupts_back_but_not_nmi() {
    let mut m = prog(&[0xB672], &[]);
    run(&mut m, 1);
    w(&m, 0xE000_E100, 1);
    w(&m, 0xE000_E200, 1);
    run(&mut m, 5);
    assert_eq!(m.cpu.ipsr, 0);
    w(&m, 0xE000_ED04, 1 << 31);
    run(&mut m, 2);
    assert_eq!(m.cpu.ipsr, 2);
}

#[test]
fn wfe_sev_and_sevonpend() {
    // SEV; WFE passes; WFE sleeps.
    let mut m = prog(&[0xBF40, 0xBF20, 0xBF20, 0x2001], &[]);
    run(&mut m, 20);
    assert!(m.cpu.sleeping);
    assert_eq!(m.cpu.regs.r[15], CODE + 6 | 1);
    // A disabled interrupt wakes it only with SEVONPEND.
    w(&m, 0xE000_E200, 1);
    run(&mut m, 5);
    assert!(m.cpu.sleeping);
    w(&m, 0xE000_E280, 1);
    w(&m, 0xE000_ED10, 1 << 4);
    w(&m, 0xE000_E200, 1);
    run(&mut m, 5);
    assert!(!m.cpu.sleeping);
    assert_eq!((m.cpu.regs.r[0], m.cpu.ipsr), (1, 0));
}

#[test]
fn wfi_wakes_with_primask_set_without_taking_the_interrupt() {
    let mut m = prog(&[0xB672, 0xBF30, 0x2001], &[]);
    w(&m, 0xE000_E010, 7); // SysTick with reload 0 never fires
    w(&m, 0xE000_E014, 99);
    w(&m, 0xE000_E018, 0);
    run(&mut m, 90);
    assert!(m.cpu.sleeping);
    run(&mut m, 20);
    assert_eq!((m.cpu.regs.r[0], m.cpu.ipsr), (1, 0));
}

#[test]
fn there_is_no_vtor_and_flash_is_at_zero() {
    let m = prog(&[], &[]);
    w(&m, 0xE000_ED08, 0x2000_0000);
    assert_eq!(m.sys.p.read(&m.sys, 0xE000_ED08, 4), 0, "no VTOR");
    let m2 = exec(&[0x6801], &[0], 1);
    assert_eq!(m2.cpu.regs.r[1], 0x2000_1000, "flash at 0");
}

/// SYSCFG of the STM32F0 puts SRAM at address 0, and the vectors with it.
#[cfg(feature = "stm32f0")]
#[test]
fn vectors_follow_the_memory_remap() {
    let mut m = prog_on(&crate::chip::STM32F030C8, &[], &[]);
    m.mem.write32(0x2000_0000 + 16 * 4, HANDLERS + 16 * 20 | 1);
    w(&m, 0x4002_1018, 1);
    w(&m, 0x4001_0000, 3);
    w(&m, 0xE000_E100, 1);
    w(&m, 0xE000_E200, 1);
    run(&mut m, 2);
    assert_eq!((m.cpu.ipsr, m.cpu.regs.r[15]), (16, HANDLERS + 16 * 20 | 1));
}

#[test]
fn a_level_interrupt_pends_again_after_the_return() {
    let mut m = prog(&[], &[(17 + 16, &[RET])]);
    m.cpu.exc_log = Some(vec![]);
    w(&m, 0xE000_E100, 1 << 17);
    m.sys.p.soc.irq_level(&m.sys, 17, 1, true);
    run(&mut m, 10);
    let n = m.cpu.exc_log.as_ref().unwrap().iter().filter(|e| e.0 == 17).count();
    assert!(n > 2, "{n}");
    m.sys.p.soc.irq_level(&m.sys, 17, 1, false);
    run(&mut m, 5);
    assert_eq!(m.cpu.ipsr, 0);
}

#[test]
fn a_busy_flash_stalls_fetches_but_not_ram_code() {
    let mut m = prog(&[0x2001], &[]);
    m.sys.p.soc.core.flash_busy_until.set(100);
    run(&mut m, 100);
    assert_eq!(m.cpu.regs.r[15], CODE | 1);
    run(&mut m, 1);
    assert_eq!(m.cpu.regs.r[0], 1);
    m.mem.write16(0x2000_0000, 0x2002);
    m.mem.write16(0x2000_0002, SPIN);
    m.cpu.regs.r[15] = 0x2000_0001;
    m.sys.p.soc.core.flash_busy_until.set(10_000);
    run(&mut m, 1);
    assert_eq!(m.cpu.regs.r[0], 2);
}

mod scs {
    use super::*;
    use crate::test_util::machine::r;

    #[test]
    fn systick_counts_reloads_and_flags() {
        let mut m = prog(&[], &[(15, &[RET])]);
        assert_eq!(r(&m, 0xE000_E01C), 0x4000_1770);
        w(&m, 0xE000_E014, 99);
        w(&m, 0xE000_E018, 5);
        w(&m, 0xE000_E010, 5);
        run(&mut m, 1);
        assert_eq!(r(&m, 0xE000_E018), 99);
        run(&mut m, 98);
        assert_eq!((r(&m, 0xE000_E018), r(&m, 0xE000_E010)), (1, 5));
        run(&mut m, 1);
        assert_eq!((r(&m, 0xE000_E018), r(&m, 0xE000_E010), r(&m, 0xE000_E010)), (0, 0x1_0005, 5));
        assert_eq!(m.cpu.ipsr, 0, "TICKINT clear");
        w(&m, 0xE000_E010, 3); // HCLK/8 with interrupt
        m.cpu.exc_log = Some(vec![]);
        run(&mut m, 8 * 300 + 20);
        let n = m.cpu.exc_log.as_ref().unwrap().iter().filter(|e| e.0 == -1).count();
        assert_eq!(n, 3);
        assert!(errors(&m).is_empty());
    }

    #[test]
    fn narrow_and_armv7m_registers_are_reported() {
        let m = prog(&[], &[]);
        assert_eq!(r(&m, 0xE000_ED00), 0x410C_C200);
        assert_eq!(r(&m, 0xE000_ED14), 0x208);
        m.sys.p.write(&m.sys, 0xE000_E400, 1, 0xC0);
        assert_eq!(r(&m, 0xE000_E400), 0, "byte write dropped");
        m.sys.p.read(&m.sys, 0xE000_ED23, 1);
        for a in [0xE000_ED28u32, 0xE000_ED2C, 0xE000_ED34, 0xE000_ED38, 0xE000_ED90, 0xE000_1000, 0xE000_0000, 0xE000_E004] {
            r(&m, a);
        }
        assert_eq!(errors(&m).len(), 10, "{:x?}", errors(&m));
        w(&m, 0xE000_ED20, 0xFFFF_FFFF);
        assert_eq!(r(&m, 0xE000_ED20), 0xC0C0_0000);
        w(&m, 0xE000_ED0C, 0x05FA_0004);
        assert_eq!(m.sys.p.soc.reset_request.get(), Some("SYSRESETREQ"));
    }
}
