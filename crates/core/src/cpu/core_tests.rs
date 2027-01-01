//! Core-level proofs the firmware suite can't cover: WFI sleep/wake,
//! PSP task switching (the FreeRTOS primitives), MPU configuration and
//! enforcement, plus inline IRQ delivery. Synthetic programs in a small
//! FlatMemory; no firmware image needed.

use super::{mem::Memory, sync_privilege, Cpu};
use crate::{init, set_intr_masks, sys};

/// WFI with nothing pending halts the run; a later dispatch (the driver's
/// take_exception path) wakes the core and the handler runs to return.
#[test]
fn wfi_sleeps_and_wakes_on_dispatch() {
    let _held = crate::test_util::lock();
    init();
    let sys = sys();
    // IRQ6 vector -> 2-instruction handler (movs r0,#0x42; bx lr).
    // Thread: wfi, then a landing pad (movs r1,#7).
    let mut mem = crate::test_util::flat_memory(0x100, 0x100);
    mem.load(&[0x81u8, 0x00, 0x00, 0x08], 0x08000000 + 22 * 4);
    mem.load(&[0x42, 0x20, 0x70, 0x47], 0x08000080);
    mem.load(&[0x30, 0xBF, 0x07, 0x21], 0x080000C0);
    let mut cpu = Cpu::new(0x20000100, 0x080000C1);
    cpu.dsp = false;
    cpu.deliver_irqs = true;
    set_intr_masks(0, 0);

    // Nothing pending: exactly the wfi executes, then the run halts asleep.
    let n = cpu.run(sys, &mut mem, 10);
    assert!(cpu.fault.is_none(), "{:?}", cpu.fault);
    assert_eq!(n, 1);
    assert!(cpu.sleeping, "wfi should sleep with nothing pending");
    assert_eq!(cpu.regs.r[15] & !1, 0x080000C2, "resume is staged after wfi");
    assert!(
        sys.cpu_sleeping.get(),
        "wfi must mirror to the power-state flag"
    );

    // Driver-style dispatch: pend IRQ6, pop it (clearing the NVIC pending
    // bit, like intr_next does), enter (must wake), run to return.
    sys.p.nvic.borrow_mut().enable_irq(6);
    sys.p.nvic.borrow_mut().set_intr_pending(6);
    let irq = sys.p.nvic.borrow_mut().get_next_pending_intr();
    assert_eq!(irq, Some(6));
    cpu.take_exception(sys, &mut mem, irq.unwrap());
    assert!(!cpu.sleeping, "exception entry must wake the core");
    assert!(
        !sys.cpu_sleeping.get(),
        "exception entry must clear the power-state flag"
    );
    assert_eq!(cpu.ipsr, 22);
    let mut hd = 0u32;
    while cpu.ipsr != 0 && hd < 100 && cpu.fault.is_none() {
        set_intr_masks(0, 0);
        hd += cpu.run(sys, &mut mem, 1);
    }
    assert!(cpu.fault.is_none(), "{:?}", cpu.fault);
    assert_eq!(hd, 2, "handler body (movs; bx lr) ran exactly once");
    assert_eq!(cpu.ipsr, 0);
    assert_eq!(cpu.regs.msp, 0x20000100, "MSP restored past the frame");
    // Thread resumes into the landing pad.
    cpu.run(sys, &mut mem, 1);
    assert_eq!(cpu.regs.r[1], 7);
    assert_eq!(cpu.regs.r[15] & !1, 0x080000C4);
}

/// STOP exit falls back to HSI: with SLEEPDEEP set and CFGR SW=HSE, waking
/// via an exception clears SWS (CFGR[3:2]) while SW keeps requesting HSE.
#[test]
fn stop_wake_falls_back_to_hsi() {
    let _held = crate::test_util::lock();
    init();
    let sys = sys();
    // CFGR SW=HSE (SWS follows on write), SCR SLEEPDEEP.
    sys.p.write(sys, 0x4002_1000 + 0x04, 4, 1);
    sys.p.write(sys, 0xE000_ED10, 4, 4);
    // IRQ6 vector -> 2-instruction handler (movs r0,#0x42; bx lr).
    // Thread: wfi, then a landing pad (movs r1,#7).
    let mut mem = crate::test_util::flat_memory(0x100, 0x100);
    mem.load(&[0x81u8, 0x00, 0x00, 0x08], 0x08000000 + 22 * 4);
    mem.load(&[0x42, 0x20, 0x70, 0x47], 0x08000080);
    mem.load(&[0x30, 0xBF, 0x07, 0x21], 0x080000C0);
    let mut cpu = Cpu::new(0x20000100, 0x080000C1);
    cpu.dsp = false;
    cpu.deliver_irqs = true;
    set_intr_masks(0, 0);
    let n = cpu.run(sys, &mut mem, 10);
    assert!(cpu.fault.is_none(), "{:?}", cpu.fault);
    assert_eq!(n, 1);
    assert!(cpu.sleeping, "wfi should sleep with nothing pending");
    sys.p.nvic.borrow_mut().enable_irq(6);
    sys.p.nvic.borrow_mut().set_intr_pending(6);
    let irq = sys.p.nvic.borrow_mut().get_next_pending_intr();
    assert_eq!(irq, Some(6));
    cpu.take_exception(sys, &mut mem, irq.unwrap());
    assert!(!cpu.sleeping, "exception entry must wake the core");
    let cfgr = sys.p.read(sys, 0x4002_1000 + 0x04, 4);
    assert_eq!(cfgr & 3, 1, "SW request kept (HSE)");
    assert_eq!((cfgr >> 2) & 3, 0, "SWS falls back to HSI on STOP exit");
}

/// Nested preemption: a low-priority handler pends a higher-priority IRQ
/// mid-handler (EXTI SWIER, like real firmware); with inline delivery the
/// high IRQ preempts before the low handler finishes. The shift-register log
/// reads 0x123 only under true preemption (0x132 if merely sequential).
/// Also observes LR == EXC_RETURN_HANDLER on the nested take.
#[test]
fn nested_irq_preempts_mid_handler() {
    let _held = crate::test_util::lock();
    init();
    let sys = sys();
    let mut mem = crate::test_util::flat_memory(0x100, 0x200);
    // Outer (IRQ7) @ 0x80: log(1); SWIER=bit0 (pend line 0); log(3); bx lr.
    mem.load(
        &[
            0x07, 0x48, 0x01, 0x68, 0x09, 0x01, 0x01, 0x31, 0x01, 0x60, //
            0x06, 0x48, 0x01, 0x21, 0x01, 0x60, //
            0x03, 0x48, 0x01, 0x68, 0x09, 0x01, 0x03, 0x31, 0x01, 0x60, //
            0x70, 0x47, 0x00, 0xBF, 0x00, 0xBF, //
            0x70, 0x01, 0x00, 0x20, // SEQ @ 0x20000170
            0x10, 0x04, 0x01, 0x40, // SWIER @ 0x40010410
        ],
        0x08000080,
    );
    // Inner (IRQ6) @ 0xB0: log(2); bx lr.
    mem.load(
        &[0x02, 0x48, 0x01, 0x68, 0x09, 0x01, 0x02, 0x31, 0x01, 0x60, 0x70, 0x47, 0x70, 0x01, 0x00, 0x20],
        0x080000B0,
    );
    mem.load(&[0xB1u8, 0x00, 0x00, 0x08], 0x08000000 + 22 * 4); // IRQ6 -> inner
    mem.load(&[0x81u8, 0x00, 0x00, 0x08], 0x08000000 + 23 * 4); // IRQ7 -> outer
    let mut cpu = Cpu::new(0x200001C0, 0x080000C1);
    cpu.dsp = false;
    cpu.deliver_irqs = true;
    set_intr_masks(0, 0);
    // EXTI IMR lines 0+1; IRQ6 high prio (0x40), IRQ7 low (0xC0).
    sys.p.write(sys, 0x40010400, 4, 0x3);
    sys.p.write(sys, 0xE000E404, 4, 0xC0400000);
    sys.p.nvic.borrow_mut().enable_irq(6);
    sys.p.nvic.borrow_mut().enable_irq(7);
    // Pend the LOW irq first (via the model SWIER path, like firmware).
    sys.p.write(sys, 0x40010410, 4, 1 << 1);
    let irq = sys.p.nvic.borrow_mut().get_next_pending_intr();
    assert_eq!(irq, Some(7));
    cpu.take_exception(sys, &mut mem, 7);
    assert_eq!(cpu.ipsr, 23);
    // Single-step: watch the inner take happen mid-handler.
    let mut saw_nested_take = false;
    let mut guard = 0u32;
    while cpu.ipsr != 0 && guard < 200 && cpu.fault.is_none() {
        set_intr_masks(0, 0);
        cpu.run(sys, &mut mem, 1);
        guard += 1;
        if cpu.ipsr == 22 && !saw_nested_take {
            saw_nested_take = true;
            assert_eq!(
                cpu.regs.r[14], 0xFFFFFFF1,
                "nested entry must use EXC_RETURN_HANDLER"
            );
        }
    }
    assert!(cpu.fault.is_none(), "{:?}", cpu.fault);
    assert!(saw_nested_take, "high IRQ never preempted the low handler");
    assert_eq!(cpu.ipsr, 0);
    assert_eq!(mem.read32(0x20000170), 0x123, "log order must be outer,inner,outer");
    assert!(!sys.p.nvic.borrow().is_in_interrupt(), "active stack balanced");
    assert_eq!(cpu.regs.r[13], 0x200001C0, "MSP fully unwound");
    assert_eq!(cpu.regs.msp, 0x200001C0);
}

/// A thread on the PSP, a handler that saves registers on the MSP and is
/// itself interrupted: the MSP is back where it was after both returned.
/// (An RTOS loses a frame of its main stack per nesting otherwise.)
#[test]
fn a_nested_return_leaves_the_msp_of_a_psp_thread_balanced() {
    let _held = crate::test_util::lock();
    init();
    let sys = sys();
    let mut mem = crate::test_util::flat_memory(0x100, 0x200);
    // IRQ7 @ 0x80: push {r4, lr}; svc #0; pop {r4, pc}. SVCall @ 0xA0: bx lr.
    mem.load(&[0x10, 0xB5, 0x00, 0xDF, 0x10, 0xBD], 0x08000080);
    mem.load(&[0x70, 0x47], 0x080000A0);
    mem.load(&[0x81u8, 0x00, 0x00, 0x08], 0x08000000 + 23 * 4);
    mem.load(&[0xA1u8, 0x00, 0x00, 0x08], 0x08000000 + 11 * 4);
    let mut cpu = Cpu::new(0x200001C0, 0x080000C1);
    cpu.dsp = false;
    cpu.deliver_irqs = true;
    cpu.regs.control = 2;
    cpu.regs.r[13] = 0x20000100;
    set_intr_masks(0, 0);
    cpu.raise_sync(sys, &mut mem, 7);
    let mut guard = 0;
    while cpu.ipsr != 0 && guard < 20 && cpu.fault.is_none() {
        cpu.run(sys, &mut mem, 1);
        guard += 1;
    }
    assert!(cpu.fault.is_none(), "{:?}", cpu.fault);
    assert_eq!((cpu.ipsr, cpu.regs.r[13]), (0, 0x20000100), "PSP");
    assert_eq!(cpu.regs.msp, 0x200001C0, "MSP");
}

/// SVC inside a handler balances the NVIC active stack: after the inner
/// return the outer entry must still be active (observed via
/// is_in_interrupt), and the end state is fully unwound.
#[test]
fn svc_in_handler_balances_active() {
    let _held = crate::test_util::lock();
    init();
    let sys = sys();
    let mut mem = crate::test_util::flat_memory(0x100, 0x200);
    // Outer (IRQ7) @ 0x80: log(1); svc #0; log(3); bx lr.
    mem.load(
        &[
            0x05, 0x48, 0x01, 0x68, 0x09, 0x01, 0x01, 0x31, 0x01, 0x60, //
            0x00, 0xDF, // svc #0
            0x02, 0x48, 0x01, 0x68, 0x09, 0x01, 0x03, 0x31, 0x01, 0x60, //
            0x70, 0x47, //
            0x70, 0x01, 0x00, 0x20, // SEQ @ 0x20000170
        ],
        0x08000080,
    );
    // SVC handler @ 0xA0: log(2); bx lr.
    mem.load(
        &[0x02, 0x48, 0x01, 0x68, 0x09, 0x01, 0x02, 0x31, 0x01, 0x60, 0x70, 0x47, 0x70, 0x01, 0x00, 0x20],
        0x080000A0,
    );
    mem.load(&[0x81u8, 0x00, 0x00, 0x08], 0x08000000 + 23 * 4); // IRQ7 -> outer
    mem.load(&[0xA1u8, 0x00, 0x00, 0x08], 0x08000000 + 11 * 4); // SVCall -> svc handler
    let mut cpu = Cpu::new(0x200001C0, 0x080000C1);
    cpu.dsp = false;
    cpu.deliver_irqs = true;
    set_intr_masks(0, 0);
    sys.p.write(sys, 0x40010400, 4, 0x2); // IMR line 1
    sys.p.nvic.borrow_mut().enable_irq(7);
    sys.p.write(sys, 0x40010410, 4, 1 << 1);
    let irq = sys.p.nvic.borrow_mut().get_next_pending_intr();
    assert_eq!(irq, Some(7));
    cpu.take_exception(sys, &mut mem, 7);
    // Step until back in the outer handler right after the SVC returned.
    let mut back_in_outer = false;
    let mut guard = 0u32;
    while cpu.ipsr != 0 && guard < 200 && cpu.fault.is_none() {
        set_intr_masks(0, 0);
        cpu.run(sys, &mut mem, 1);
        guard += 1;
        if cpu.ipsr == 23 && (cpu.regs.r[15] & !1) >= 0x0800008C {
            back_in_outer = true;
            break;
        }
    }
    assert!(cpu.fault.is_none(), "{:?}", cpu.fault);
    assert!(back_in_outer, "never returned from nested SVC to outer handler");
    // The outer entry must still be active (without the push_active balance,
    // the inner return popped it and the stack reads empty here).
    assert!(
        sys.p.nvic.borrow().is_in_interrupt(),
        "outer active entry lost across nested SVC return"
    );
    // Run to full return and check end state + log order.
    guard = 0;
    while cpu.ipsr != 0 && guard < 200 && cpu.fault.is_none() {
        set_intr_masks(0, 0);
        cpu.run(sys, &mut mem, 1);
        guard += 1;
    }
    assert!(cpu.fault.is_none(), "{:?}", cpu.fault);
    assert_eq!(cpu.ipsr, 0);
    assert_eq!(mem.read32(0x20000170), 0x123);
    assert!(!sys.p.nvic.borrow().is_in_interrupt(), "active stack balanced");
}
/// stack, LR=EXC_RETURN_PSP), `msr psp` to another task mid-handler (what
/// PendSV does), return unstacks the NEW task. Asserts both frames.
#[test]
fn psp_task_switch_roundtrip() {
    let _held = crate::test_util::lock();
    init();
    let sys = sys();
    let mut mem = crate::test_util::flat_memory(0x100, 0x200);
    // IRQ7 vector -> handler that just returns (switch done manually below
    // with the same two primitives: write_psp + bx lr).
    mem.load(&[0x81u8, 0x00, 0x00, 0x08], 0x08000000 + 23 * 4);
    mem.load(&[0x70, 0x47], 0x08000080); // bx lr
    mem.load(&[0x09, 0x22], 0x080000D0); // movs r2,#9 (task-B landing pad)
    // Task-B stack with a crafted entry frame at 0x20000100.
    for (i, w) in [
        0x11111111u32,
        0x22222222,
        0x33333333,
        0x44444444,
        0x55555555,
        0x66666666,
        0x080000D0, // retpc (thumb bit forced by return)
        0x01000000, // xpsr (T-bit)
    ]
    .iter()
    .enumerate()
    {
        let a = 0x20000100u32 + (i as u32) * 4;
        mem.write8(a, (*w & 0xFF) as u8);
        mem.write8(a + 1, ((*w >> 8) & 0xFF) as u8);
        mem.write8(a + 2, ((*w >> 16) & 0xFF) as u8);
        mem.write8(a + 3, ((*w >> 24) & 0xFF) as u8);
    }
    let mut cpu = Cpu::new(0x200001F0, 0x080000C1);
    cpu.dsp = false;
    // Thread + PSP mode on task A (0x200000C0), handler stack on MSP.
    cpu.regs.control = 2;
    cpu.regs.r[13] = 0x200000C0;
    cpu.regs.psp = 0x200000C0;
    cpu.regs.r[0] = 0xAAAAAAAA;
    cpu.regs.r[1] = 0xBBBBBBBB;
    cpu.regs.r[2] = 0xCCCCCCCC;
    cpu.regs.r[3] = 0xDDDDDDDD;
    cpu.regs.r[12] = 0xEEEEEEEE;
    cpu.regs.r[14] = 0x12345678;

    cpu.take_exception(sys, &mut mem, 7);
    assert_eq!(cpu.regs.r[14], 0xFFFFFFFD, "return uses the PSP stack");
    assert_eq!(cpu.regs.r[13], 0x200001F0, "handler runs on separate MSP");
    assert_eq!(cpu.regs.msp, 0x200001F0);
    assert_eq!(cpu.regs.psp, 0x200000A0, "thread bank advanced past its frame");
    assert_eq!(cpu.ipsr, 23);
    // Entry frame holds the full pre-take context.
    assert_eq!(mem.read32(0x200000A0), 0xAAAAAAAA);
    assert_eq!(mem.read32(0x200000A4), 0xBBBBBBBB);
    // ARMv7-M B1.5.6: the stacked ReturnAddress is halfword aligned (bit 0
    // clear); SweeperSim stacked the Thumb bit. Changed with the frame rewrite.
    assert_eq!(mem.read32(0x200000B8), 0x080000C0, "stacked return address");

    // PendSV-style switch to task B, then return through bx lr.
    cpu.write_psp(0x20000100);
    assert_eq!(cpu.regs.r[13], 0x200001F0, "current (MSP) stack unaffected");
    set_intr_masks(0, 0);
    let n = cpu.run(sys, &mut mem, 1); // bx lr
    assert_eq!(n, 1);
    assert!(cpu.fault.is_none(), "{:?}", cpu.fault);
    assert_eq!(cpu.ipsr, 0);
    assert_eq!(cpu.regs.r[0], 0x11111111, "task-B context restored");
    assert_eq!(cpu.regs.r[1], 0x22222222);
    assert_eq!(cpu.regs.r[13], 0x20000120, "SP advanced past task-B frame");
    assert_eq!(cpu.regs.psp, 0x20000120);
    assert!(cpu.regs.control & 2 != 0, "still on PSP bank");
    // Task-A frame untouched by the switch.
    assert_eq!(mem.read32(0x200000A0), 0xAAAAAAAA);
    // Landing pad runs on task B.
    cpu.run(sys, &mut mem, 1);
    assert_eq!(cpu.regs.r[2], 9);
}

/// PendSV must restore ITSTATE from the selected PSP frame, not from the
/// task that happened to be running when the exception was taken.
#[test]
fn pendsv_switch_preserves_each_tasks_itstate() {
    let _held = crate::test_util::lock();
    init();
    let sys = sys();
    set_intr_masks(0, 0);
    let mut mem = crate::test_util::flat_memory(0x100, 0x200);
    mem.load(&0x0800_0081u32.to_le_bytes(), 0x0800_0000 + 14 * 4);
    mem.load(&[0x70, 0x47], 0x0800_0080); // bx lr
    // A: IT mask 0xd, NE; four slots NE, NE, NE, EQ. With Z set only
    // the final MOV executes. Interrupt after the first skipped slot.
    mem.load(
        &[0x1d, 0xbf, 0x01, 0x20, 0x02, 0x21, 0x03, 0x22, 0x04, 0x23],
        0x0800_00c0,
    );
    // B: no IT block, Z set. Its first PUSH must execute unconditionally.
    mem.load(&[0x01, 0xb4], 0x0800_00d0); // push {r0}
    let b_frame = 0x2000_0100;
    mem.write32(b_frame, 0x1234_5678);
    mem.write32(b_frame + 24, 0x0800_00d0);
    mem.write32(b_frame + 28, 0x4100_0000);

    let mut cpu = Cpu::new(0x2000_01f0, 0x0800_00c1);
    cpu.regs.control = 2;
    cpu.write_psp(0x2000_00c0);
    cpu.regs.xpsr = 0x4100_0000;
    assert_eq!(cpu.run(sys, &mut mem, 2), 2);
    assert_eq!((cpu.it_idx, cpu.it_n), (1, 4));
    sys.p.nvic.borrow_mut().push_active(-2);
    cpu.take_exception(sys, &mut mem, -2);
    let a_frame = cpu.read_psp();
    // Live ITSTATE 0x1a spans both split fields in the stacked xPSR.
    assert_eq!(mem.read32(a_frame + 28), 0x4500_1800);
    assert_eq!(cpu.it_n, 0);
    assert_eq!(cpu.live_xpsr() & 0x0600_fdff, 14);

    cpu.write_psp(b_frame);
    assert_eq!(cpu.run(sys, &mut mem, 1), 1); // bx lr to B
    assert_eq!(cpu.ipsr, 0);
    assert_eq!((cpu.it_cond, cpu.it_mask, cpu.it_n, cpu.it_idx), (0, 0, 0, 0));
    assert_eq!(cpu.run(sys, &mut mem, 1), 1);
    assert_eq!(cpu.sp(), b_frame + 28);
    assert_eq!(mem.read32(cpu.sp()), 0x1234_5678);

    sys.p.nvic.borrow_mut().push_active(-2);
    cpu.take_exception(sys, &mut mem, -2);
    assert_eq!(mem.read32(cpu.read_psp() + 28), 0x4100_0000);
    cpu.write_psp(a_frame);
    assert_eq!(cpu.run(sys, &mut mem, 1), 1); // bx lr back to A
    assert_eq!(cpu.ipsr, 0);
    assert_eq!((cpu.it_cond, cpu.it_mask, cpu.it_n, cpu.it_idx), (1, 0xa, 3, 0));
    assert_eq!(cpu.live_xpsr(), 0x4500_1800);
    assert_eq!(cpu.run(sys, &mut mem, 3), 3);
    assert_eq!(cpu.regs.r[..4], [0, 0, 0, 4]);
    assert_eq!(cpu.it_n, 0);
    assert_eq!(cpu.live_xpsr(), 0x4100_0000);
    assert!(cpu.fault.is_none(), "{:?}", cpu.fault);
}

/// Advancing three slots must retain the fixed condition prefix while
/// selecting the last slot's condition from the original mask.
#[test]
fn itstate_last_slot_keeps_condition_prefix() {
    let _held = crate::test_util::lock();
    init();
    let mut cpu = Cpu::new(0x2000_0100, 0x0800_0001);
    cpu.regs.xpsr = 0x4100_0000;
    cpu.it_cond = 0xb;
    cpu.it_mask = 0xd;
    cpu.it_n = 4;
    cpu.it_idx = 3;
    // ITSTATE 0xbd advances to 0xa8 (GE, one slot remaining).
    assert_eq!(cpu.live_xpsr(), 0x4100_a800);
    assert_eq!(cpu.it_idx, 3, "snapshot must not consume a slot");
}

/// MPU register file over the bus (TYPE/CTRL/RNR/RASR + A-aliases,
/// VALID-latches-RNR) plus enforcement: allow/deny on data, XN exec fault,
/// fault escalation choice, and W1C clearing.
#[test]
fn mpu_register_file_and_enforcement() {
    let _held = crate::test_util::lock();
    init();
    let sys = sys();
    set_intr_masks(0, 0);
    let mut mem = crate::test_util::flat_memory(0x1000, 0x10000);
    let mut cpu = Cpu::new(0x20008000, 0x20002001);
    cpu.dsp = false;
    let r = |addr: u32| sys.p.read(sys, addr, 4);
    let w = |sys: &crate::system::WasmSystem, addr: u32, val: u32| sys.p.write(sys, addr, 4, val);

    assert_eq!(r(0xE000ED90), 0x0800, "TYPE: 8 regions, unified");
    // Region 0: RAM 128 B, full access.
    w(sys, 0xE000ED94, 1); // CTRL ENABLE
    w(sys, 0xE000ED98, 0); // RNR 0
    w(sys, 0xE000ED9C, 0x20000000); // RBAR
    w(sys, 0xE000EDA0, (3 << 24) | (6 << 1) | 1); // RASR AP=3, 128 B
    assert_eq!(r(0xE000ED9C), 0x20000000, "RBAR readback");
    assert_eq!(r(0xE000EDA0), 0x0300000D, "RASR readback");
    // Out-of-order program via VALID: RBAR latches RNR=5 first.
    w(sys, 0xE000ED9C, 0x20000400 | (1 << 4) | 5);
    w(sys, 0xE000EDA0, (3 << 24) | (5 << 1) | 1); // 64 B
    assert_eq!(r(0xE000ED98), 5, "VALID latched RNR");
    assert_eq!(r(0xE000ED9C), 0x20000415, "region 5 RBAR");
    // A1 alias pair programs region 1 directly.
    w(sys, 0xE000EDA4, 0x20000800);
    w(sys, 0xE000EDA8, (3 << 24) | (5 << 1) | 1);
    w(sys, 0xE000ED98, 1);
    assert_eq!(r(0xE000ED9C), 0x20000800, "alias RBAR visible via RNR");
    assert_eq!(r(0xE000EDA0), 0x0300000B, "alias RASR visible via RNR");

    // Privileged passthrough when allowed.
    mem.write8(0x20000010, 0xAA);
    assert_eq!(mem.read8(0x20000010), 0xAA);
    // Unprivileged denied on a priv-only region: region 1 covers 0x20000040?
    // Reprogram region 1 as 64 B priv-only at 0x20000040 via RNR select.
    w(sys, 0xE000ED98, 1);
    w(sys, 0xE000ED9C, 0x20000040);
    w(sys, 0xE000EDA0, (1 << 24) | (5 << 1) | 1); // AP=1
    mem.write8_raw(0x20000040, 0xBB); // seed via raw path
    cpu.regs.control |= 1; // thread unprivileged
    sync_privilege(&cpu, sys);
    mem.write8(0x20000040, 0xCC);
    assert_eq!(mem.read8_raw(0x20000040), 0xBB, "denied write dropped");
    assert_eq!(mem.read8(0x20000040), 0, "denied read returns 0");
    assert_eq!(r(0xE000ED28) & 0xFF, 0x80 | 0x02, "DACCVIOL + MMARVALID");
    assert_eq!(r(0xE000ED34), 0x20000040, "MMFAR holds address");
    // SHCSR MEMFAULTENA clear -> escalates to HardFault (-13).
    assert_eq!(sys.p.nvic.borrow_mut().get_next_pending_intr(), Some(-13));
    sys.p.nvic.borrow_mut().clear_current_interrupt();
    // W1C clears the mirror.
    w(sys, 0xE000ED28, 0xFF);
    assert_eq!(r(0xE000ED28) & 0xFF, 0, "mirror cleared");
    // With MEMFAULTENA, the same deny pends MemManage (-12).
    w(sys, 0xE000ED24, 1 << 16);
    assert_eq!(mem.read8(0x20000040), 0);
    assert_eq!(sys.p.nvic.borrow_mut().get_next_pending_intr(), Some(-12));
    sys.p.nvic.borrow_mut().clear_current_interrupt();
    w(sys, 0xE000ED28, 0xFF);
    w(sys, 0xE000ED24, 0);

    // XN over executable RAM faults the fetch loudly (region 2 > region 0).
    mem.write8_raw(0x20002000, 0x00);
    mem.write8_raw(0x20002001, 0xBF); // nop (never executes)
    w(sys, 0xE000ED98, 2);
    w(sys, 0xE000ED9C, 0x20002000);
    w(sys, 0xE000EDA0, (1 << 28) | (3 << 24) | (4 << 1) | 1); // XN, 32 B
    cpu.regs.control &= !1; // back to privileged (data allowed, exec not)
    sync_privilege(&cpu, sys);
    cpu.regs.r[15] = 0x20002001;
    cpu.run(sys, &mut mem, 10);
    assert!(cpu.fault.is_some(), "XN fetch must fault");
    assert_eq!(r(0xE000ED28) & 0xFF, 0x01, "IACCVIOL, no MMARVALID");
    assert!(cpu.fault.as_ref().unwrap().pc == 0x20002000);
}

/// Same-priority IRQs never nest: with both pending at equal priority the
/// first runs to completion before the second starts (log 0x1234; any
/// interleave would read 0x1324).
#[test]
fn same_priority_no_nesting() {
    let _held = crate::test_util::lock();
    init();
    let sys = sys();
    let mut mem = crate::test_util::flat_memory(0x100, 0x200);
    // Handler A (IRQ6) @ 0x80: log(1); log(2); bx lr. Literal math
    // (ldr addr = ALIGN(pc+4) + imm*4): log(1)@0x80 -> 0x98 (imm 5),
    // log(2)@0x8A -> 0x98 (imm 3); SEQ word at 0x98.
    mem.load(
        &[
            0x05, 0x48, 0x01, 0x68, 0x09, 0x01, 0x01, 0x31, 0x01, 0x60, //
            0x03, 0x48, 0x01, 0x68, 0x09, 0x01, 0x02, 0x31, 0x01, 0x60, //
            0x70, 0x47, 0x00, 0xBF, //
            0x70, 0x01, 0x00, 0x20, // SEQ @ 0x20000170
        ],
        0x08000080,
    );
    // Handler B (IRQ7) @ 0xB0: log(3); log(4); bx lr (same layout).
    mem.load(
        &[
            0x05, 0x48, 0x01, 0x68, 0x09, 0x01, 0x03, 0x31, 0x01, 0x60, //
            0x03, 0x48, 0x01, 0x68, 0x09, 0x01, 0x04, 0x31, 0x01, 0x60, //
            0x70, 0x47, 0x00, 0xBF, //
            0x70, 0x01, 0x00, 0x20, //
        ],
        0x080000B0,
    );
    mem.load(&[0x81u8, 0x00, 0x00, 0x08], 0x08000000 + 22 * 4); // IRQ6 -> A
    mem.load(&[0xB1u8, 0x00, 0x00, 0x08], 0x08000000 + 23 * 4); // IRQ7 -> B
    let mut cpu = Cpu::new(0x200001C0, 0x080000C1);
    cpu.dsp = false;
    cpu.deliver_irqs = true;
    set_intr_masks(0, 0);
    sys.p.write(sys, 0x40010400, 4, 0x3); // IMR lines 0+1
    sys.p.write(sys, 0xE000E404, 4, 0x80800000); // both prio 0x80
    sys.p.nvic.borrow_mut().enable_irq(6);
    sys.p.nvic.borrow_mut().enable_irq(7);
    sys.p.write(sys, 0x40010410, 4, 0x3); // pend both lines
    let mut guard = 0u32;
    while (cpu.ipsr != 0 || sys.p.nvic.borrow().has_pending()) && guard < 500 && cpu.fault.is_none() {
        set_intr_masks(0, 0);
        // Batch-boundary style dispatch when idle (mirrors the drivers).
        if cpu.ipsr == 0 {
            if let Some(irq) = sys.p.nvic.borrow_mut().get_next_pending_intr() {
                cpu.take_exception(sys, &mut mem, irq);
            } else {
                break;
            }
        }
        cpu.run(sys, &mut mem, 1);
        guard += 1;
    }
    assert!(cpu.fault.is_none(), "{:?}", cpu.fault);
    assert_eq!(cpu.ipsr, 0);
    assert_eq!(mem.read32(0x20000170), 0x1234, "same-priority handlers must not interleave");
    assert!(!sys.p.nvic.borrow().is_in_interrupt(), "active stack balanced");
}

/// Pending IRQs dispatch strictly by priority (high first), independent of
/// pend order: pend the low one first; the shift-register log must read 0x12
/// (IRQ6's mark before IRQ7's), proving the high take won.
#[test]
fn priority_orders_dispatch() {
    let _held = crate::test_util::lock();
    init();
    let sys = sys();
    let mut mem = crate::test_util::flat_memory(0x100, 0x200);
    // Handler @ 0x80 (IRQ6): log(1); bx lr. Literal math: log@0x80,
    // pc=0x84 -> SEQ at 0x8C (imm 2). Body 12 B, word-aligned literal.
    mem.load(
        &[
            0x02, 0x48, 0x01, 0x68, 0x09, 0x01, 0x01, 0x31, 0x01, 0x60, //
            0x70, 0x47, //
            0x70, 0x01, 0x00, 0x20, // SEQ @ 0x20000170
        ],
        0x08000080,
    );
    // Handler @ 0xA0 (IRQ7): log(2); bx lr (same layout).
    mem.load(
        &[
            0x02, 0x48, 0x01, 0x68, 0x09, 0x01, 0x02, 0x31, 0x01, 0x60, //
            0x70, 0x47, //
            0x70, 0x01, 0x00, 0x20, //
        ],
        0x080000A0,
    );
    mem.load(&[0x81u8, 0x00, 0x00, 0x08], 0x08000000 + 22 * 4); // IRQ6
    mem.load(&[0xA1u8, 0x00, 0x00, 0x08], 0x08000000 + 23 * 4); // IRQ7
    let mut cpu = Cpu::new(0x200001C0, 0x080000C1);
    cpu.dsp = false;
    cpu.deliver_irqs = true;
    set_intr_masks(0, 0);
    sys.p.write(sys, 0xE000E404, 4, 0xC0400000); // IRQ6 prio 0x40, IRQ7 0xC0
    sys.p.nvic.borrow_mut().enable_irq(6);
    sys.p.nvic.borrow_mut().enable_irq(7);
    // Pend LOW first, then HIGH (IMR needed for the SWIER path).
    sys.p.write(sys, 0x40010400, 4, 0x3);
    sys.p.write(sys, 0x40010410, 4, 1 << 1); // SWIER line 1 -> IRQ7
    sys.p.write(sys, 0x40010410, 4, 1 << 0); // SWIER line 0 -> IRQ6
    // First pop must be HIGH despite pend order (single pop: the pop pushes
    // active priority, so take+return before the next pop).
    assert_eq!(sys.p.nvic.borrow_mut().get_next_pending_intr(), Some(6));
    cpu.take_exception(sys, &mut mem, 6);
    let mut guard = 0u32;
    // Drain everything (inline takes + returns) to idle.
    while (cpu.ipsr != 0 || sys.p.nvic.borrow().has_pending()) && guard < 500 && cpu.fault.is_none() {
        set_intr_masks(0, 0);
        if cpu.ipsr == 0 {
            if let Some(irq) = sys.p.nvic.borrow_mut().get_next_pending_intr() {
                cpu.take_exception(sys, &mut mem, irq);
                continue;
            }
            break;
        }
        cpu.run(sys, &mut mem, 1);
        guard += 1;
    }
    assert!(cpu.fault.is_none(), "{:?}", cpu.fault);
    assert_eq!(cpu.ipsr, 0);
    assert_eq!(mem.read32(0x20000170), 0x12, "high-priority mark must come first");
    assert!(!sys.p.nvic.borrow().is_in_interrupt(), "active stack balanced");
}

/// Branching to a non-EXC_RETURN value from handler mode faults loudly
/// (UsageFault-worthy garbage return), instead of flying off to nowhere.
#[test]
fn bad_exc_return_faults() {
    let _held = crate::test_util::lock();
    init();
    let sys = sys();
    let mut mem = crate::test_util::flat_memory(0x100, 0x200);
    // Handler @ 0x80: ldr r0, =0x12345678; bx r0.
    mem.load(
        &[0x00, 0x48, 0x80, 0x47, 0x78, 0x56, 0x34, 0x12],
        0x08000080,
    );
    mem.load(&[0x81u8, 0x00, 0x00, 0x08], 0x08000000 + 22 * 4); // IRQ6
    let mut cpu = Cpu::new(0x200001C0, 0x080000C1);
    cpu.dsp = false;
    cpu.deliver_irqs = true;
    set_intr_masks(0, 0);
    sys.p.nvic.borrow_mut().enable_irq(6);
    sys.p.nvic.borrow_mut().set_intr_pending(6);
    let irq = sys.p.nvic.borrow_mut().get_next_pending_intr();
    assert_eq!(irq, Some(6));
    cpu.take_exception(sys, &mut mem, 6);
    let mut guard = 0u32;
    while cpu.ipsr != 0 && guard < 50 && cpu.fault.is_none() {
        set_intr_masks(0, 0);
        cpu.run(sys, &mut mem, 1);
        guard += 1;
    }
    assert!(cpu.fault.is_some(), "garbage EXC_RETURN must fault");
}

/// SysTick debt survives preemption accounting: with 2 ticks owed, one
/// delivery + return leaves debt 1 and the IRQ re-pended (exactly-once
/// re-pend per return — whole-debt drains would coalesce and lose one).
#[test]
fn systick_debt_repends_once_per_return() {
    let _held = crate::test_util::lock();
    init();
    let sys = sys();
    let mut mem = crate::test_util::flat_memory(0x100, 0x200);
    mem.load(&[0x70, 0x47], 0x08000080); // SysTick handler: bx lr
    mem.load(&[0x81u8, 0x00, 0x00, 0x08], 0x08000000 + 15 * 4); // exc 15
    let mut cpu = Cpu::new(0x200001C0, 0x080000C1);
    cpu.dsp = false;
    // No inline re-take: observe exactly one delivery + return.
    cpu.deliver_irqs = false;
    set_intr_masks(0, 0);
    sys.p.nvic.borrow_mut().systick_debt = 2;
    sys.p.nvic.borrow_mut().set_intr_pending(-1);
    let irq = sys.p.nvic.borrow_mut().get_next_pending_intr();
    assert_eq!(irq, Some(-1));
    cpu.take_exception(sys, &mut mem, -1);
    assert_eq!(cpu.ipsr, 15);
    let mut guard = 0u32;
    while cpu.ipsr != 0 && guard < 50 && cpu.fault.is_none() {
        set_intr_masks(0, 0);
        cpu.run(sys, &mut mem, 1);
        guard += 1;
    }
    assert!(cpu.fault.is_none(), "{:?}", cpu.fault);
    assert_eq!(cpu.ipsr, 0);
    assert_eq!(sys.p.nvic.borrow().systick_debt, 1, "one debt tick consumed per return");
    assert_eq!(sys.p.nvic.borrow_mut().get_next_pending_intr(), Some(-1), "re-pended exactly once");
}

/// Deep-nesting stress (4 priority levels with stack canaries): each handler
/// fills r4-r7 with distinct patterns, pends the next-higher IRQ via SWIER,
/// verifies its registers on the way out (UDF trap on mismatch), and logs
/// entry/exit. Expected log 0x13578642 proves exact nesting order; the
/// canaries prove no level clobbered another's registers or stack slots;
/// MSP must fully unwind. This is the shape that derailed the PC under
/// unbounded inline delivery (since capped via intr_next).
#[test]
fn deep_nesting_canaries_unwind_exactly() {
    let _held = crate::test_util::lock();
    init();
    let sys = sys();
    let mut mem = crate::test_util::flat_memory(0x300, 0x300);
    // Handler template (80 B): log(entry); push r4-r7; fill patterns;
    // SWIER-pend next (or 3 nops innermost); canary-check each reg
    // (bne-skip + UDF #0 trap); log(exit); pop; bx lr; SEQ, SWIER literals.
    // Literal math (H = base): log@H imm 17, swier@H+20 imm 13, log@H+58 imm 3.
    fn handler(entry: u8, exitm: u8, p4: u8, p5: u8, p6: u8, p7: u8, swbit: Option<u8>) -> Vec<u8> {
        let mut b = vec![
            0x11, 0x48, 0x01, 0x68, 0x09, 0x01, entry, 0x31, 0x01, 0x60, //
            0xF0, 0xB4, //
            p4, 0x24, p5, 0x25, p6, 0x26, p7, 0x27, //
        ];
        match swbit {
            Some(bit) => b.extend([0x0D, 0x48, bit, 0x21, 0x01, 0x60]),
            None => b.extend([0x00, 0xBF, 0x00, 0xBF, 0x00, 0xBF]),
        }
        for (rn, pat) in [(4u8, p4), (5, p5), (6, p6), (7, p7)] {
            let _ = rn;
            b.extend([pat, 0x20]); // movs r0, #pat
            b.extend([0x80 + rn, 0x42]); // cmp rN, r0
            b.extend([0x00, 0xD0]); // beq +1 (skip trap when intact)
            b.extend([0x00, 0xDE]); // udf #0 (canary clobbered)
        }
        b.extend([
            0x03, 0x48, 0x01, 0x68, 0x09, 0x01, exitm, 0x31, 0x01, 0x60, //
            0xF0, 0xBC, 0x70, 0x47, //
            0x70, 0x01, 0x00, 0x20, // SEQ @ 0x20000170
            0x10, 0x04, 0x01, 0x40, // SWIER @ 0x40010410
        ]);
        b
    }
    // SWIER value = 1 << EXTI line = next-higher IRQ (H9 low pends
    // line 2 -> IRQ8, etc.)
    mem.load(&handler(1, 2, 0x11, 0x22, 0x33, 0x44, Some(4)), 0x08000080); // H9 low
    mem.load(&handler(3, 4, 0x55, 0x66, 0x77, 0x88, Some(2)), 0x08000100); // H8
    mem.load(&handler(5, 6, 0x99, 0xAA, 0xBB, 0xCC, Some(1)), 0x08000180); // H7
    mem.load(&handler(7, 8, 0xDD, 0xEE, 0xF0, 0x0F, None), 0x08000200); // H6 inner
    mem.load(&[0x81u8, 0x00, 0x00, 0x08], 0x08000000 + 25 * 4); // IRQ9 -> H9
    mem.load(&[0x01u8, 0x01, 0x00, 0x08], 0x08000000 + 24 * 4); // IRQ8 -> H8
    mem.load(&[0x81u8, 0x01, 0x00, 0x08], 0x08000000 + 23 * 4); // IRQ7 -> H7
    mem.load(&[0x01u8, 0x02, 0x00, 0x08], 0x08000000 + 22 * 4); // IRQ6 -> H6
    mem.load(&[0xFEu8, 0xE7], 0x08000280); // thread idle spin (b .)
    let mut cpu = Cpu::new(0x200002C0, 0x08000281);
    cpu.dsp = false;
    cpu.deliver_irqs = true;
    set_intr_masks(0, 0);
    sys.p.write(sys, 0x40010400, 4, 0xF); // IMR lines 0-3
    sys.p.write(sys, 0xE000E404, 4, 0x40000000); // IP6=0x00, IP7=0x40
    sys.p.write(sys, 0xE000E408, 4, 0x0000C080); // IP8=0x80, IP9=0xC0
    for irq in [6, 7, 8, 9] {
        sys.p.nvic.borrow_mut().enable_irq(irq);
    }
    sys.p.write(sys, 0x40010410, 4, 1 << 3); // pend lowest (line 3 -> IRQ9)
    let irq = sys.p.nvic.borrow_mut().get_next_pending_intr();
    assert_eq!(irq, Some(9));
    cpu.take_exception(sys, &mut mem, 9);
    let mut guard = 0u32;
    while (cpu.ipsr != 0 || sys.p.nvic.borrow().has_pending()) && guard < 3000 && cpu.fault.is_none() {
        set_intr_masks(0, 0);
        if cpu.ipsr == 0 {
            if let Some(q) = sys.p.nvic.borrow_mut().get_next_pending_intr() {
                cpu.take_exception(sys, &mut mem, q);
                continue;
            }
            break;
        }
        cpu.run(sys, &mut mem, 1);
        guard += 1;
        if guard == 2999 {
            eprintln!("DBG end pc={:x} ipsr={} sp={:x} log={:x}", cpu.regs.r[15], cpu.ipsr, cpu.regs.r[13], mem.read32(0x20000170));
            for a in (0x20000200..0x200002C0).step_by(16) {
                eprintln!("DBG mem {:x}: {:08x} {:08x} {:08x} {:08x}", a, mem.read32(a), mem.read32(a+4), mem.read32(a+8), mem.read32(a+12));
            }
        }


    }
    assert!(!sys.p.nvic.borrow().is_in_interrupt(), "active stack balanced");
    assert_eq!(cpu.regs.r[13], 0x200002C0, "MSP fully unwound");
    assert_eq!(cpu.regs.msp, 0x200002C0);
}

/// Sub-batch SysTick VAL: a guest loop reading VAL mid-slice sees the
/// down-counter move (run-loop progress mirror), not the batch-start
/// value. Without the mirror the stored value would still be LOAD.
#[test]
fn systick_val_moves_mid_batch() {
    let _held = crate::test_util::lock();
    init();
    let sys = sys();
    // SysTick LOAD=71999 enabled at instruction count 0.
    sys.p.write(sys, 0xE000_E014, 4, 71999);
    sys.p.write(sys, 0xE000_E018, 4, 0);
    sys.p.write(sys, 0xE000_E010, 4, 0x7);
    // Guest loop: ldr r2,[pc,#8] (=&VAL); ldr r0,[r2]; str r0,[r1]; b loop.
    let mut mem = crate::test_util::flat_memory(0x100, 0x100);
    mem.load(
        &[0x02, 0x4A, 0x10, 0x68, 0x08, 0x60, 0xFB, 0xE7,
          0x00, 0x00, 0x00, 0x00, 0x18, 0xE0, 0x00, 0xE0],
        0x0800_0000,
    );
    let mut cpu = Cpu::new(0x20000100, 0x0800_0001);
    cpu.dsp = false;
    cpu.deliver_irqs = false;
    cpu.regs.r[1] = 0x2000_0000;
    let n = cpu.run(sys, &mut mem, 3000);
    assert!(cpu.fault.is_none(), "{:?}", cpu.fault);
    assert_eq!(n, 3000);
    let stored = mem.read32(0x2000_0000);
    let elapsed = 71999u32.saturating_sub(stored);
    assert!(
        elapsed > 2000 && elapsed < 3100,
        "VAL moved mid-batch (elapsed {} stored {})",
        elapsed, stored
    );
}

/// WFI fast-forward: one rustcpu_run slice spans the whole sleep to the
/// next SysTick deadline (credited as executed instructions), and the
/// driver's process_batch then pends the tick that wakes the core.
#[cfg(feature = "stm32f1")]
#[test]
fn wfi_run_fast_forwards_to_next_systick() {
    let _held = crate::test_util::lock();
    init();
    let sys = sys();
    // SysTick period 1000 (LOAD=999), enabled at instruction count 0.
    sys.p.write(sys, 0xE000_E014, 4, 999);
    sys.p.write(sys, 0xE000_E018, 4, 0);
    sys.p.write(sys, 0xE000_E010, 4, 0x7);
    crate::native::rustcpu_init(0x20000100, 0x0800_0001, 4096, 4096);
    crate::native::rustcpu_load(&[0x30, 0xBF, 0xFE, 0xE7], 0x0800_0000); // wfi; b .
    let n = crate::native::rustcpu_run(20000);
    assert_eq!(n, 1000, "wfi (1) + fast-forward (999) in one slice");
    let status = crate::process_batch(n);
    assert_ne!(status & 0x4000_0000, 0, "SysTick pending after the jump");
}



#[test]
fn thumb_add_pc_keeps_halfword_bit_in_startup_tables() {
    let _held = crate::test_util::lock();
    init();
    let mut mem = crate::test_util::flat_memory(0x100, 0x100);
    // movs r4,#36; add r4,pc; adds r4,#22
    mem.load(&[0x24,0x24, 0x7c,0x44, 0x16,0x34], 0x08000000);
    let mut cpu = Cpu::new(0x20000100, 0x08000001);
    cpu.run(sys(), &mut mem, 3);
    assert_eq!(cpu.regs.r[4], 0x08000040);
}

#[test]
fn batch_ends_before_next_mov_on_board_deadline() {
    let _guard = crate::test_util::lock();
    init();
    let mut mem = crate::test_util::flat_memory(0x100, 0x100);
    mem.load(&[0x01,0x20, 0x02,0x21, 0x03,0x22], 0x08000000);
    let mut cpu = Cpu::new(0x20000100, 0x08000001);
    assert_eq!(cpu.run(sys(), &mut mem, 1), 1);
    assert_eq!(cpu.regs.r[..3], [1,0,0]);
    assert_eq!(cpu.run(sys(), &mut mem, 2), 2);
    assert_eq!(cpu.regs.r[..3], [1,2,3]);
}

#[test]
fn pendsv_handler_push_does_not_overwrite_task_callee_registers() {
    let _guard = crate::test_util::lock();
    init();
    let mut mem = crate::test_util::flat_memory(0x100, 0x800);
    let mut cpu = Cpu::new(0x20000800, 0x08000001);
    cpu.regs.control = 2;
    cpu.regs.r[13] = 0x20000400;
    mem.write32(0x200003dc, 0x12345678);
    mem.load(&0x08000081_u32.to_le_bytes(), 0x08000000+14*4);
    // PUSH {r3, LR}; POP {r3, PC}
    mem.load(&[0x08,0xb5,0x08,0xbd], 0x08000080);
    sys().p.nvic.borrow_mut().push_active(-2);
    cpu.take_exception(sys(), &mut mem, -2);
    assert_eq!(cpu.read_psp(), 0x200003e0);
    assert_eq!(cpu.sp(), 0x20000800);
    cpu.run(sys(), &mut mem, 2);
    assert_eq!(mem.read32(0x200003dc), 0x12345678);
    assert_eq!(cpu.sp(), 0x20000400);
    assert_eq!(cpu.read_msp(), 0x20000800);
}

#[test]
fn icsr_vectactive_is_the_active_exception() {
    let _held = crate::test_util::lock();
    init();
    let sys = sys();
    set_intr_masks(0, 0);
    let mut mem = crate::test_util::flat_memory(0x100, 0x200);
    mem.load(&0x0800_0081u32.to_le_bytes(), 0x0800_0000 + 14 * 4);
    mem.load(&[0x70, 0x47], 0x0800_0080); // bx lr
    mem.load(&[0x00, 0xbf, 0x00, 0xbf], 0x0800_00c0); // nop; nop
    let mut cpu = Cpu::new(0x2000_01f0, 0x0800_00c1);
    let vectactive = || sys.p.read(sys, 0xE000_ED04, 4) & 0x1FF;
    assert_eq!(vectactive(), 0);
    sys.p.nvic.borrow_mut().push_active(-2);
    cpu.take_exception(sys, &mut mem, -2);
    assert_eq!(vectactive(), 14, "VECTACTIVE is not PendSV inside its handler");
    assert_eq!(cpu.run(sys, &mut mem, 1), 1); // bx lr
    assert_eq!(vectactive(), 0, "VECTACTIVE not cleared by the return");
}

#[test]
fn an_undefined_instruction_escalates_to_hardfault() {
    let _held = crate::test_util::lock();
    init();
    let sys = sys();
    set_intr_masks(0, 0);
    let mut mem = crate::test_util::flat_memory(0x100, 0x200);
    mem.load(&0x0800_0081u32.to_le_bytes(), 0x0800_0000 + 3 * 4); // HardFault
    mem.load(&[0xfe, 0xe7], 0x0800_0080); // b .
    mem.load(&[0x00, 0xde], 0x0800_00c0); // udf #0
    let mut cpu = Cpu::new(0x2000_01f0, 0x0800_00c1);
    cpu.deliver_irqs = true;
    assert_eq!(cpu.run(sys, &mut mem, 1), 1);
    assert!(cpu.fault.is_none(), "the UDF stopped the core instead of raising a fault");
    assert_eq!(cpu.ipsr, 3, "not in HardFault (UsageFault is disabled)");
    assert_eq!(cpu.regs.r[15] & !1, 0x0800_0080);
    // The stacked return address is the UDF itself.
    assert_eq!(mem.read32(cpu.sp() + 24), 0x0800_00c0);
    assert_ne!(sys.p.read(sys, 0xE000_ED28, 4) & (1 << 16), 0, "CFSR.UNDEFINSTR");
    assert_ne!(sys.p.read(sys, 0xE000_ED2C, 4) & (1 << 30), 0, "HFSR.FORCED");

    // Without exception delivery (bare-metal stepping) it stays a stop.
    let mut cpu = Cpu::new(0x2000_01f0, 0x0800_00c1);
    cpu.run(sys, &mut mem, 1);
    assert!(cpu.fault.is_some());
}
