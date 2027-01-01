//! Rounds that change nothing: Off, Check and Skip must end in the same state.

use super::{mem::Memory, Cpu, FlatMemory};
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
fn machine(code: &[u16], at: u32) -> Machine {
    crate::test_util::lock();
    init();
    let sys = sys();
    let mut mem = crate::test_util::flat_memory(0x400, 0x200);
    let bytes: Vec<u8> = code.iter().flat_map(|w| w.to_le_bytes()).collect();
    mem.load(&bytes, at);
    let mut cpu = Cpu::new(STACK, at | 1);
    cpu.dsp = false;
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
        // push {r0}; ldr r2,[pc]; cbz r0,next; add sp,#4
        ("push cbz", vec![0xB401, 0x4A01, 0xB100, 0xB001, 0xE7FA], at_word),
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
        let mut m = machine(&code, CODE);
        setup(&mut m);
        m.mem.touched.set(false);
        slice(&mut m, 8);
        assert!(m.cpu.fault.is_none(), "{name}: {:?}", m.cpu.fault);
        assert!(m.mem.touched.get(), "{name}");
    }
    let mut m = machine(&[0x6808, 0xE7FD], CODE);
    m.mem.touched.set(false);
    slice(&mut m, 8);
    assert!(!m.mem.touched.get(), "a RAM load");
}

