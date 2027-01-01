//! Rounds that change nothing: Off, Check and Skip must end in the same state.

use super::{mem::Memory, Cpu, FlatMemory, StillRounds};
use crate::system::WasmSystem;
use crate::{init, sys};

const CODE: u32 = 0x0800_0000;
const RAM: u32 = 0x2000_0000;
const STACK: u32 = RAM + 0x180;
const WORD: u32 = RAM + 0x40;

struct Machine {
    cpu: Cpu,
    mem: FlatMemory,
    sys: &'static WasmSystem,
}

/// A fresh system with `code` at `at` and r1 pointing at a zero RAM word.
fn machine(code: &[u16], at: u32, mode: StillRounds) -> Machine {
    crate::test_util::lock();
    init();
    let sys = sys();
    let mut mem = crate::test_util::flat_memory(0x400, 0x200);
    let bytes: Vec<u8> = code.iter().flat_map(|w| w.to_le_bytes()).collect();
    mem.load(&bytes, at);
    let mut cpu = Cpu::new(STACK, at | 1);
    cpu.dsp = false;
    cpu.still = mode;
    cpu.regs.r[1] = WORD;
    sys.set_intr_masks(0, 0);
    Machine { cpu, mem, sys }
}

/// One slice as the runners make it.
fn slice(m: &mut Machine, budget: u32) -> u32 {
    m.sys.intr.borrow_mut().reset_budget();
    let n = m.cpu.run(m.sys, &mut m.mem, budget);
    m.sys.batch_progress_store(0);
    m.sys.advance_instruction_count(u64::from(n));
    n
}

#[derive(Debug, PartialEq)]
struct State {
    done: Vec<u32>,
    r: [u32; 16],
    xpsr: u32,
    it: (u8, u8, u8, u8),
    ipsr: u32,
    s: [u32; 32],
    fpscr: u32,
    ram: Vec<u8>,
    time: u64,
    fault: bool,
    pending: bool,
}

fn state(m: &Machine, done: Vec<u32>) -> State {
    let c = &m.cpu;
    State {
        done,
        r: c.regs.r,
        xpsr: c.regs.xpsr,
        it: (c.it_cond, c.it_mask, c.it_n, c.it_idx),
        ipsr: c.ipsr,
        s: c.regs.s,
        fpscr: c.regs.fpscr,
        ram: m.mem.ram.clone(),
        time: m.sys.instruction_count(),
        fault: c.fault.is_some(),
        pending: m.sys.p.nvic.borrow().has_pending(),
    }
}

/// Run `code` once per mode through the same slices; `before(m, k)` acts
/// between slices. Returns the rounds skipped.
fn same_with(code: &[u16], at: u32, budgets: &[u32], setup: &dyn Fn(&mut Machine), before: &dyn Fn(&mut Machine, usize)) -> u64 {
    let run = |mode| {
        let mut m = machine(code, at, mode);
        setup(&mut m);
        let done = budgets
            .iter()
            .enumerate()
            .map(|(k, &b)| {
                before(&mut m, k);
                slice(&mut m, b)
            })
            .collect();
        assert!(m.cpu.fault.is_none(), "{mode:?}: {:?}", m.cpu.fault);
        (state(&m, done), m.cpu.still_rounds)
    };
    let (off, none) = run(StillRounds::Off);
    let (check, checked) = run(StillRounds::Check);
    let (skip, skipped) = run(StillRounds::Skip);
    assert_eq!(none, 0);
    assert_eq!(off, check, "Check {budgets:?}");
    assert_eq!(off, skip, "Skip {budgets:?}");
    assert_eq!(checked, skipped);
    skipped
}

fn same(code: &[u16], budgets: &[u32], setup: &dyn Fn(&mut Machine)) -> u64 {
    same_with(code, CODE, budgets, setup, &|_, _| {})
}

/// Every budget around a few rounds, then repeated batches: the rounds
/// skipped at budgets 1..=60, and last in the batches.
fn sweep(code: &[u16], setup: &dyn Fn(&mut Machine)) -> Vec<u64> {
    let mut skipped: Vec<u64> = (1..=60).map(|b| same(code, &[b, b, 2, 1, 5], setup)).collect();
    skipped.push(same(code, &[128, 128, 128, 1000], setup));
    skipped
}

/// With 20 instructions in a slice, every short still loop is skipped.
#[track_caller]
fn skips_from_20(skipped: &[u64]) {
    for (i, &n) in skipped.iter().enumerate().skip(19) {
        assert!(n > 0, "budget {}", i + 1);
    }
}

#[track_caller]
fn never_skips(skipped: &[u64]) {
    for (i, &n) in skipped.iter().enumerate() {
        assert_eq!(n, 0, "budget {}", i + 1);
    }
}

fn none(_: &mut Machine) {}

#[test]
fn branch_to_itself() {
    skips_from_20(&sweep(&[0xE7FE], &none));
}

#[test]
fn still_loops_are_skipped() {
    // ldr r0,[r1]; cmp r0,#0; beq
    let poll: &[u16] = &[0x6808, 0x2800, 0xD0FC];
    skips_from_20(&sweep(poll, &none));
    let flash = |m: &mut Machine| {
        m.mem.load(&[0; 4], CODE + 0x100);
        m.cpu.regs.r[1] = CODE + 0x100;
    };
    skips_from_20(&sweep(poll, &flash));
    // cmp r0,#0; it eq; moveq r2,#0; b
    skips_from_20(&sweep(&[0x2800, 0xBF08, 0x2200, 0xE7FB], &none));
    // ldm.w r1,{r2,r3}; b
    skips_from_20(&sweep(&[0xE891, 0x000C, 0xE7FC], &none));
    // ldr r0,[r1]; ldr r2,[r1,#4]; cmp r0,r2; bne.n +0; cmp r0,#0; beq
    skips_from_20(&sweep(&[0x6808, 0x684A, 0x4290, 0xD1FF, 0x2800, 0xD0F9], &none));
}

#[test]
fn calls_inside_the_round() {
    // bl leaf; b; leaf: ldr r0,[r1]; bx lr
    skips_from_20(&sweep(&[0xF000, 0xF801, 0xE7FC, 0x6808, 0x4770], &none));
    // leaf: ldr r0,[r1]; bx lr; entry: bl leaf; b entry
    let below: &[u16] = &[0x6808, 0x4770, 0xF7FF, 0xFFFC, 0xE7FC];
    skips_from_20(&sweep(below, &|m| m.cpu.regs.r[15] = (CODE + 4) | 1));
}

#[test]
fn a_loop_in_a_loop() {
    // movs r2,#3; subs r2,#1; bne; ldr r0,[r1]; b
    let skipped = sweep(&[0x2203, 0x3A01, 0xD1FD, 0x6808, 0xE7FA], &none);
    // Only one place is remembered. An inner target is replaced by each inner
    // arrival, with r2 at 2 and then at 1, so outer rounds (9 instructions)
    // are skipped only in a slice whose first backward jump is the outer one:
    // here in the second slice of four budgets out of nine, from 23 on.
    let by_budget: Vec<u64> = (1..=60).map(|b| if b >= 23 && (b - 23) % 9 < 4 { (b - 23) / 9 + 1 } else { 0 }).collect();
    assert_eq!(skipped[..60], by_budget);
    // The batches [128, 128, 128, 1000].
    assert_eq!(skipped[60], 109);
}

#[test]
fn counting_and_changing_flags_are_not_still() {
    // adds r0,#1; b
    never_skips(&sweep(&[0x3001, 0xE7FD], &none));
    // bcs L; cmp r0,r0; b top; L: cmp r0,#1; b top
    never_skips(&sweep(&[0xD201, 0x4280, 0xE7FC, 0x2801, 0xE7FA], &none));
}

/// Rounds that leave registers and flags alone but do something else.
fn disqualified() -> Vec<(&'static str, Vec<u16>, fn(&mut Machine))> {
    fn at_word(_: &mut Machine) {}
    fn timer(m: &mut Machine) {
        m.cpu.regs.r[1] = 0x4000_0024;
    }
    fn cycles(m: &mut Machine) {
        m.cpu.regs.r[1] = 0xE000_1004;
    }
    fn systick(m: &mut Machine) {
        m.cpu.regs.r[1] = 0xE000_E010;
    }
    fn unmapped(m: &mut Machine) {
        m.cpu.regs.r[1] = 0x3000_0000;
    }
    fn signature(m: &mut Machine) {
        m.cpu.regs.r[1] = 0x1FFF_F7E0;
    }
    fn fpu(m: &mut Machine) {
        m.cpu.fpu = true;
        m.sys.p.write(m.sys, 0xE000_ED88, 4, 0x00F0_0000);
        m.cpu.regs.s[1] = 1.0f32.to_bits();
    }
    let v: Vec<(&'static str, Vec<u16>, fn(&mut Machine))> = vec![
        ("str", vec![0x6008, 0xE7FD], at_word),
        ("strh", vec![0x8008, 0xE7FD], at_word),
        ("strb", vec![0x7008, 0xE7FD], at_word),
        ("str.w", vec![0xF8C1, 0x0000, 0xE7FC], at_word),
        ("strd", vec![0xE9C1, 0x0200, 0xE7FC], at_word),
        ("push pop", vec![0xB401, 0xBC01, 0xE7FC], at_word),
        // push {r0}; ldr r2,[pc]; add sp,#4
        ("push lit", vec![0xB401, 0x4A00, 0xB001, 0xE7FB], at_word),
        // push {r0}; mov r2,r0; add sp,#4
        ("push mov", vec![0xB401, 0x4602, 0xB001, 0xE7FB], at_word),
        // push {r0}; ldr r2,[r1]; add sp,#4
        ("push ldr", vec![0xB401, 0x680A, 0xB001, 0xE7FB], at_word),
        // push {r0}; ldr r2,[pc]; cbz r0,past the nop; nop; add sp,#4
        ("push cbz", vec![0xB401, 0x4A01, 0xB100, 0xBF00, 0xB001, 0xE7F9], at_word),
        ("stm", vec![0xE881, 0x0005, 0xE7FC], at_word),
        ("peripheral", vec![0x6808, 0xE7FD], timer),
        ("peripheral byte", vec![0x7808, 0xE7FD], timer),
        ("peripheral half", vec![0x8808, 0xE7FD], timer),
        ("CYCCNT", vec![0x6808, 0xE7FD], cycles),
        ("SysTick", vec![0x6808, 0xE7FD], systick),
        ("unmapped", vec![0x6808, 0xE7FD], unmapped),
        ("signature", vec![0x7808, 0xE7FD], signature),
        // vadd.f32 s0,s0,s1
        ("vadd", vec![0xEE30, 0x0A20, 0xE7FC], fpu),
        // vcmp.f32 s0,s1
        ("vcmp", vec![0xEEB4, 0x0A60, 0xE7FC], fpu),
        ("msr", vec![0xF380, 0x8810, 0xE7FC], at_word),
        ("cps", vec![0xB662, 0xE7FD], at_word),
        ("sev", vec![0xBF40, 0xE7FD], at_word),
        ("dmb", vec![0xF3BF, 0x8F5F, 0xE7FC], at_word),
        ("clrex", vec![0xF3BF, 0x8F2F, 0xE7FC], at_word),
        ("ldrex", vec![0xE851, 0x0F00, 0xE7FC], at_word),
        ("ldrexb", vec![0xE8D1, 0x0F4F, 0xE7FC], at_word),
        ("ldrexh", vec![0xE8D1, 0x0F5F, 0xE7FC], at_word),
        // strex r2,r0,[r1]: fails, and stores nothing
        ("strex", vec![0xE841, 0x0200, 0xE7FC], at_word),
        ("strexb", vec![0xE8C1, 0x0F42, 0xE7FC], at_word),
        ("strexh", vec![0xE8C1, 0x0F52, 0xE7FC], at_word),
    ];
    v
}

#[test]
fn disqualifying_instructions_mark_the_round() {
    for (name, code, setup) in disqualified() {
        let mut m = machine(&code, CODE, StillRounds::Off);
        setup(&mut m);
        m.mem.touched.set(false);
        slice(&mut m, 8);
        assert!(m.cpu.fault.is_none(), "{name}: {:?}", m.cpu.fault);
        assert!(m.mem.touched.get(), "{name}");
    }
    let mut m = machine(&[0x6808, 0xE7FD], CODE, StillRounds::Off);
    m.mem.touched.set(false);
    slice(&mut m, 8);
    assert!(!m.mem.touched.get(), "a RAM load");
}

#[test]
fn disqualified_rounds_are_not_skipped() {
    for (name, code, setup) in disqualified() {
        for budget in [31, 128] {
            assert_eq!(same(&code, &[budget; 3], &setup), 0, "{name}");
        }
    }
}

/// Vector table entry for IRQ6 and a handler: str r2,[r1]; bx lr.
fn handler(m: &mut Machine) {
    m.mem.load(&(CODE + 0x81).to_le_bytes(), CODE + 22 * 4);
    m.mem.load(&[0x0A, 0x60, 0x70, 0x47], CODE + 0x80);
    m.cpu.deliver_irqs = true;
    m.cpu.regs.r[2] = 1;
    m.sys.p.nvic.borrow_mut().enable_irq(6);
}

fn pend(m: &mut Machine, k: usize) {
    if k == 2 {
        m.sys.p.nvic.borrow_mut().set_intr_pending(6);
    }
}

#[test]
fn an_interrupt_between_slices_ends_the_wait() {
    // At 0x100, clear of the vectors. ldr; cmp; beq; movs r4,#1; b .
    let code: &[u16] = &[0x6808, 0x2800, 0xD0FC, 0x2401, 0xE7FE];
    for budget in [40, 100, 127, 128] {
        let n = same_with(code, CODE + 0x100, &[budget; 5], &handler, &pend);
        assert!(n > 0);
        // Held off by PRIMASK and by BASEPRI: the wait goes on, still skipped.
        let masked = |m: &mut Machine| {
            handler(m);
            m.cpu.regs.primask = 1;
        };
        assert!(same_with(code, CODE + 0x100, &[budget; 5], &masked, &pend) > 0);
        let raised = |m: &mut Machine| {
            handler(m);
            m.sys.p.write(m.sys, 0xE000_E406, 1, 0x80);
            m.cpu.regs.basepri = 0x40;
        };
        assert!(same_with(code, CODE + 0x100, &[budget; 5], &raised, &pend) > 0);
    }
}

#[test]
fn a_pending_flash_operation_stops_the_rule() {
    // A RAM routine waits on a RAM word while the flash is busy.
    let code: &[u16] = &[0x6808, 0x2800, 0xD0FC];
    let busy = |m: &mut Machine| {
        m.sys.p.flash_ready.set(u64::MAX);
    };
    assert_eq!(same_with(code, RAM + 0x80, &[128; 3], &busy, &|_, _| {}), 0);
    // A halfword is programmed while it waits; skipping starts after it.
    let programming = |m: &mut Machine| {
        for (reg, v) in [(0x04, 0x4567_0123), (0x04, 0xCDEF_89AB), (0x10, 1)] {
            m.sys.p.write(m.sys, 0x4002_2000 + reg, 4, v);
        }
        m.mem.write16(CODE + 0x200, 0);
        assert!(m.sys.p.flash_ready.get() > 0);
    };
    assert!(same_with(code, RAM + 0x80, &[128; 60], &programming, &|_, _| {}) > 0);
}

#[test]
fn watchpoints_and_the_mpu_stop_the_rule() {
    let code: &[u16] = &[0x6808, 0x2800, 0xD0FC];
    let watched = |m: &mut Machine| {
        m.sys.swd.add_watch(1, WORD, 4);
    };
    assert_eq!(same(code, &[128; 3], &watched), 0);
    let guarded = |m: &mut Machine| {
        m.sys.p.write(m.sys, 0xE000_ED94, 4, 5);
    };
    assert_eq!(same(code, &[128; 3], &guarded), 0);
}

#[test]
fn v6m_is_left_out() {
    let m0 = |m: &mut Machine| m.cpu.v6m = true;
    assert_eq!(same(&[0xE7FE], &[128; 3], &m0), 0);
}

/// Vectors and a firmware that waits on a RAM word the SysTick handler sets.
fn waiting_firmware() -> Vec<u8> {
    let mut img = vec![0u8; 0x200];
    let mut put = |at: usize, hw: &[u16]| {
        for (i, h) in hw.iter().enumerate() {
            img[at + 2 * i..at + 2 * i + 2].copy_from_slice(&h.to_le_bytes());
        }
    };
    put(0, &[0x1000, 0x2000, 0x0101, 0x0800]);
    put(4 * 15, &[0x0141, 0x0800]);
    // ldr r0,[r1]; cmp r0,#0; beq; movs r0,#0; str r0,[r1]; adds r4,#1; b
    put(0x100, &[0x6808, 0x2800, 0xD0FC, 0x2000, 0x6008, 0x3401, 0xE7F8]);
    // str r2,[r1]; bx lr
    put(0x140, &[0x600A, 0x4770]);
    img
}

const SYSTICK_CTRL: u32 = 0xE000_E010;
const SYSTICK_LOAD: u32 = 0xE000_E014;

#[test]
fn run_until_ends_a_still_wait_as_executing_it_does() {
    let run = |mode| {
        let mut m = crate::mcu::Mcu::new(&crate::chip::bare::CORTEX_M4F);
        m.load(&waiting_firmware(), CODE);
        m.start_at_vector_table(CODE);
        m.sys.p.write(&m.sys, SYSTICK_LOAD, 4, 999);
        m.sys.p.write(&m.sys, SYSTICK_CTRL, 4, 7);
        m.cpu.regs.r[1] = WORD;
        m.cpu.regs.r[2] = 1;
        m.cpu.still = mode;
        m.cpu.exc_log = Some(Vec::new());
        // Odd ends, so that slices stop inside a round.
        for until in [1_003, 5_000, 20_001] {
            m.run_until(until, &mut |_, _| Ok(None));
        }
        assert!(m.cpu.regs.r[4] > 5);
        let s = (m.now(), m.stats.executed, m.stats.slept, m.stats.slices, m.cpu.regs.r, m.cpu.regs.xpsr);
        (s, m.cpu.exc_log.take(), m.mem.ram.clone(), m.cpu.still_rounds)
    };
    let off = run(StillRounds::Off);
    for mode in [StillRounds::Check, StillRounds::Skip] {
        let on = run(mode);
        assert_eq!((&off.0, &off.1, &off.2), (&on.0, &on.1, &on.2), "{mode:?}");
        assert!(on.3 > 0, "{mode:?}");
    }
}

#[cfg(feature = "stm32f1")]
#[test]
fn batches_of_128_end_a_still_wait_as_executing_it_does() {
    let run = |mode| {
        let mut m = crate::Mcu::new();
        m.init();
        m.rustcpu_init(0x2000_1000, CODE + 0x100, 0x1000, 0x1000);
        m.rustcpu_load(&waiting_firmware(), CODE);
        m.periph_write(SYSTICK_LOAD, 4, 999);
        m.periph_write(SYSTICK_CTRL, 4, 7);
        let cpu = &mut m.native.as_mut().unwrap().cpu;
        cpu.regs.r[1] = WORD;
        cpu.regs.r[2] = 1;
        cpu.still = mode;
        let mut ran = Vec::new();
        for _ in 0..200 {
            let n = m.rustcpu_run(128);
            m.process_batch(n);
            m.rustcpu_dispatch();
            ran.push((n, m.instruction_count_now(), m.rustcpu_regs()));
        }
        let e = m.native.as_ref().unwrap();
        assert!(e.cpu.regs.r[4] > 5);
        (ran, e.mem.ram.clone(), e.cpu.still_rounds)
    };
    let off = run(StillRounds::Off);
    for mode in [StillRounds::Check, StillRounds::Skip] {
        let on = run(mode);
        assert_eq!((&off.0, &off.1), (&on.0, &on.1), "{mode:?}");
        assert!(on.2 > 0, "{mode:?}");
    }
}

/// `Check` on a proof made wrong by hiding the marks.
fn check_a_wrong_proof(code: &[u16]) {
    let mut m = machine(code, CODE, StillRounds::Check);
    m.mem.blind.set(true);
    slice(&mut m, 128);
}

#[test]
#[should_panic(expected = "differs: RAM")]
fn check_sees_a_store_the_marks_miss() {
    // ldr r0,[r1]; adds r0,#1; str r0,[r1]; movs r0,#0; b
    check_a_wrong_proof(&[0x6808, 0x3001, 0x6008, 0x2000, 0xE7FA]);
}

#[test]
#[should_panic(expected = "differs: PSP")]
fn check_sees_a_special_register_the_marks_miss() {
    // mrs r0,psp; adds r0,#4; msr psp,r0; movs r0,#0; b
    check_a_wrong_proof(&[0xF3EF, 0x8009, 0x3004, 0xF380, 0x8809, 0x2000, 0xE7F8]);
}

#[test]
fn a_load_through_the_bit_band_alias_is_still() {
    let alias = |m: &mut Machine| m.cpu.regs.r[1] = 0x2200_0000 + (WORD - RAM) * 32;
    // ldr r0,[r1]; cmp r0,#0; beq
    skips_from_20(&sweep(&[0x6808, 0x2800, 0xD0FC], &alias));
}

/// The vector of exception `number` points at a handler of `bx lr` at 0x80.
fn returning_handler(m: &mut Machine, number: u32) {
    m.mem.load(&(CODE + 0x81).to_le_bytes(), CODE + number * 4);
    m.mem.load(&0x4770u16.to_le_bytes(), CODE + 0x80);
}

#[test]
fn rounds_with_svc_are_not_skipped() {
    let svc = |m: &mut Machine| {
        m.cpu.deliver_irqs = true;
        returning_handler(m, 11);
    };
    // svc #0; b
    for budget in [31, 128] {
        assert_eq!(same_with(&[0xDF00, 0xE7FD], CODE + 0x100, &[budget; 3], &svc, &|_, _| {}), 0);
    }
}

#[test]
fn rounds_with_udf_are_not_skipped() {
    // HardFault returns to the UDF, which faults again.
    let udf = |m: &mut Machine| {
        m.cpu.deliver_irqs = true;
        returning_handler(m, 3);
    };
    for budget in [31, 128] {
        assert_eq!(same_with(&[0xDE00], CODE + 0x100, &[budget; 3], &udf, &|_, _| {}), 0);
    }
}

#[test]
fn an_interrupt_inside_a_slice_ends_the_wait() {
    // str r5,[r3] pends IRQ6; ldr r0,[r1]; cmp r0,#0; beq; movs r4,#1; b .
    let code: &[u16] = &[0x601D, 0x6808, 0x2800, 0xD0FC, 0x2401, 0xE7FE];
    let pending = |m: &mut Machine| {
        handler(m);
        m.cpu.regs.r[3] = 0xE000_E200;
        m.cpu.regs.r[5] = 1 << 6;
    };
    assert!(same_with(code, CODE + 0x100, &[128], &pending, &|_, _| {}) > 0);
    let mut m = machine(code, CODE + 0x100, StillRounds::Skip);
    pending(&mut m);
    slice(&mut m, 128);
    assert_eq!((m.cpu.regs.r[4], m.cpu.ipsr, m.mem.read32(WORD)), (1, 0, 1), "entered and returned");
}

#[test]
fn rounds_with_an_fp_load_or_store_are_not_skipped() {
    let fp = |m: &mut Machine| {
        m.cpu.fpu = true;
        m.sys.p.write(m.sys, 0xE000_ED88, 4, 0x00F0_0000);
    };
    // vldr s0,[r1]; b   and   vstr s0,[r1]; b
    for code in [[0xED91, 0x0A00, 0xE7FC], [0xED81, 0x0A00, 0xE7FC]] {
        for budget in [31, 128] {
            assert_eq!(same(&code, &[budget; 3], &fp), 0, "{code:x?}");
        }
    }
}

#[cfg(feature = "stm32f1")]
#[test]
fn the_host_sets_the_rule_on_the_old_road() {
    let mut m = crate::Mcu::new();
    m.init();
    m.rustcpu_init(0x2000_1000, CODE + 0x100, 0x1000, 0x1000);
    for mode in [StillRounds::Skip, StillRounds::Check, StillRounds::Off] {
        m.rustcpu_still(mode);
        let env = std::env::var("CORTEXSIM_STILL").ok();
        let want = match env.as_deref() {
            None => mode,
            Some("off") => StillRounds::Off,
            Some("check") => StillRounds::Check,
            _ => StillRounds::Skip,
        };
        assert_eq!(m.native.as_ref().unwrap().cpu.still, want);
    }
}
