//! A memory-mapped model from outside the crate: it names only `soc` and
//! `board`.
//!
//! New code of this repository.

#![cfg(feature = "stm32f4")]

use cortexsim_core::board::{part, Board, Mcu, Stop};
use cortexsim_core::soc::{Context, Mmio};
use std::cell::RefCell;
use std::rc::Rc;

const BASE: u32 = 0x5005_0000;
const IRQ: u16 = 10;

#[derive(Default)]
struct Log {
    writes: Vec<(u32, u32)>,
    fired: Vec<u64>,
    resets: u32,
}

/// VALUE reads 41. RESULT and DONE record what is written. A write to ARM
/// raises the interrupt that many cycles later; ACK releases it.
struct Model {
    log: Rc<RefCell<Log>>,
    due: Option<u64>,
}

impl Mmio for Model {
    fn read(&mut self, _ctx: &dyn Context, offset: u32) -> u32 {
        if offset == 0x0 { 41 } else { 0 }
    }
    fn write(&mut self, ctx: &dyn Context, offset: u32, value: u32) {
        self.log.borrow_mut().writes.push((offset, value));
        match offset {
            0x8 => {
                self.due = Some(ctx.cycle() + u64::from(value));
                ctx.request_resched();
            }
            0xC => ctx.irq_line(IRQ, BASE, false),
            _ => {}
        }
    }
    fn next_event(&self, _ctx: &dyn Context) -> Option<u64> {
        self.due
    }
    fn service(&mut self, ctx: &dyn Context, now: u64) {
        self.due = None;
        self.log.borrow_mut().fired.push(now);
        ctx.irq_line(IRQ, BASE, true);
    }
    fn reset(&mut self, _ctx: &dyn Context) {
        self.due = None;
        self.log.borrow_mut().resets += 1;
    }
}

/// The vector table and the program at 0x0800_0000:
/// main:    r0 = BASE; RESULT = VALUE + 1; ISER0 = 1 << 10; ARM = 100; b .
/// handler: ACK = 1; DONE = 7; bx lr
fn image() -> Vec<u8> {
    const MAIN: u32 = 0x0800_0080;
    const HANDLER: u32 = 0x0800_00A0;
    let mut image = vec![0u8; 0xC0];
    let mut put = |at: usize, bytes: &[u8]| image[at..at + bytes.len()].copy_from_slice(bytes);
    put(0, &0x2000_1000u32.to_le_bytes());
    put(4, &(MAIN | 1).to_le_bytes());
    put(4 * (16 + usize::from(IRQ)), &(HANDLER | 1).to_le_bytes());
    let main: [u16; 11] = [
        0x4805, // ldr r0, [pc, #20]  ; BASE
        0x6801, // ldr r1, [r0, #0]
        0x3101, // adds r1, #1
        0x6041, // str r1, [r0, #4]
        0x4A04, // ldr r2, [pc, #16]  ; ISER0
        0xF44F, 0x6380, // mov.w r3, #0x400
        0x6013, // str r3, [r2]
        0x2364, // movs r3, #100
        0x6083, // str r3, [r0, #8]
        0xE7FE, // b .
    ];
    let handler: [u16; 6] = [
        0x4802, // ldr r0, [pc, #8]   ; BASE
        0x2101, // movs r1, #1
        0x60C1, // str r1, [r0, #12]
        0x2107, // movs r1, #7
        0x6101, // str r1, [r0, #16]
        0x4770, // bx lr
    ];
    for (i, op) in main.iter().enumerate() {
        put(0x80 + 2 * i, &op.to_le_bytes());
    }
    for (i, op) in handler.iter().enumerate() {
        put(0xA0 + 2 * i, &op.to_le_bytes());
    }
    put(0x98, &BASE.to_le_bytes());
    put(0x9C, &0xE000_E100u32.to_le_bytes());
    put(0xAC, &BASE.to_le_bytes());
    image
}

fn model() -> (Box<Model>, Rc<RefCell<Log>>) {
    let log = Rc::new(RefCell::new(Log::default()));
    (Box::new(Model { log: log.clone(), due: None }), log)
}

#[test]
fn a_mapped_model_is_read_written_scheduled_and_reset() {
    let mut m = Mcu::new(part("STM32F412RE").expect("a known part"));
    let (model, log) = model();
    m.sys.map(BASE, 0x400, model).expect("free");
    m.load(&image(), 0x0800_0000);
    m.start_at_vector_table(0x0800_0000);
    let end = m.cycle_at_ns(100_000);
    assert_eq!(m.run_until(end, &mut |_, _| Ok(None)), Stop::Reached);
    let log_now = log.borrow();
    assert_eq!(log_now.writes, [(0x4, 42), (0x8, 100), (0xC, 1), (0x10, 7)]);
    assert_eq!(log_now.fired.len(), 1);
    drop(log_now);
    m.system_reset(0, None);
    assert_eq!(log.borrow().resets, 1);
}

#[test]
fn a_model_is_placed_only_where_nothing_is() {
    let m = Mcu::new(part("STM32F412RE").expect("a known part"));
    let refused = |at: u32, size: u32| m.sys.map(at, size, model().0).unwrap_err().to_string();
    assert!(m.sys.map(BASE, 0x400, model().0).is_ok());
    assert!(refused(BASE + 0x3FC, 0x400).contains("already"));
    for (at, size) in [(0x2000_0000, 0x400), (0x4200_0000, 0x400), (0xE000_0000, 0x400), (BASE + 0x400, 0), (0x50FF_FF00, 0x400)] {
        assert!(refused(at, size).contains("peripheral"), "{at:#x}");
    }
    assert!(part("no such part").is_none());
}
