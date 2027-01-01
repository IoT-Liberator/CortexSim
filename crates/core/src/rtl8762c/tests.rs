//! Tests of the RTL8762C models through the bus. Expected values come from
//! the documents named in the models, not from the models.

use super::image::*;
use super::rom::*;
use super::*;
use crate::chip::RTL8762CMF;
use crate::cpu::Memory;
use crate::soc::{I2cDevice, SpiDevice};
use crate::mcu::{Mcu, Stop};

const FLASH: u32 = 0x0080_0000;
const RAM: u32 = 0x0020_0000;
const AT: u32 = FLASH + 0xE000;
const CODE: u32 = AT + 0x400 + 0xC0;
const GPIO: u32 = 0x4000_1000;
const TIM: u32 = 0x4000_2000;
const SPI0: u32 = 0x4001_3000;
const SPI1: u32 = 0x4001_3400;
const I2C0: u32 = 0x4001_5000;
const GDMA: u32 = 0x4002_7000;
/// In ROM, chosen freely.
const FAKE_ROM_FN: u32 = 0x0001_2340;

/// Header, vector table (every vector to `vectors`), then `code`.
fn image_with(code: &[u16], vectors: &[(usize, u32)]) -> Vec<u8> {
    let mut d = vec![0u8; 0x400 + 0xC0];
    let mut put = |o: usize, v: u32| d[o..o + 4].copy_from_slice(&v.to_le_bytes());
    put(0x00, 0x0101_0005); // IC type 5, version 0, flags XIP and not-obsolete
    put(0x04, 0x0000_2793);
    put(0x08, 0xC0 + 2 * code.len() as u32);
    put(0x1C, AT + 0x400);
    put(0x20, AT + 0x400);
    put(0x400, RAM + 0x4000);
    put(0x404, CODE | 1);
    for (n, a) in vectors {
        put(0x400 + 4 * n, *a);
    }
    d.extend(code.iter().flat_map(|h| h.to_le_bytes()));
    d
}
fn started(code: &[u16], vectors: &[(usize, u32)]) -> Mcu {
    let mut m = Mcu::new(&RTL8762CMF);
    m.start_rtl_image(&image_with(code, vectors), AT, &StartState::default()).unwrap();
    m
}
/// A core spinning in place; strict errors are collected.
fn chip() -> Mcu {
    let mut m = started(&[0xE7FE], &[]);
    m.stop_on_strict = false;
    m
}
fn r(m: &Mcu, a: u32) -> u32 {
    m.sys.p.read(&m.sys, a, 4)
}
fn w(m: &Mcu, a: u32, v: u32) {
    m.sys.p.write(&m.sys, a, 4, v)
}
fn run(m: &mut Mcu, cycles: u64) -> Stop {
    let until = m.now() + cycles;
    m.run_until(until, &mut |_, _| Ok(None))
}
#[track_caller]
fn go(m: &mut Mcu, cycles: u64) {
    assert_eq!(run(m, cycles), Stop::Reached);
}
fn pending(m: &Mcu, irq: i32) -> bool {
    m.sys.p.nvic.borrow().is_pending(irq)
}
/// The addresses reported since the last call.
fn errors(m: &Mcu) -> Vec<u32> {
    let v = m.sys.strict.errors.borrow_mut().drain(..).map(|e| e.addr).collect();
    v
}
#[track_caller]
fn refused(m: &Mcu, a: u32, v: u32) {
    w(m, a, v);
    assert_eq!(errors(m), [a], "write of {v:#x} to {a:#x}");
}

// ---- memory, core, image, ROM ----------------------------------------------

#[test]
fn the_memory_map_ends_where_the_guide_says() {
    let mut m = chip();
    for a in [RAM, 0x0021_BFFC, 0x0028_0000, 0x0028_7FFC] {
        m.mem.write32(a, 0x1234_5678);
        assert_eq!(m.mem.read32(a), 0x1234_5678);
    }
    assert_eq!(errors(&m), []);
    // Past the ends, the cache RAM, ROM, above the flash, no region.
    for a in [0x0021_C000, 0x0022_0000, 0x0028_8000, 0x0000_0000, 0x0005_FFFC, 0x0088_0000, 0x0188_0000, 0x2000_0000, 0x0100_0000] {
        m.mem.read32(a);
        assert_eq!(errors(&m), [a]);
        m.mem.write32(a, 0);
        assert_eq!(errors(&m), [a]);
    }
}

#[test]
fn cache_ram_exists_only_when_selected() {
    let mut m = chip();
    assert!(!m.map_region("ROM"), "not an optional RAM");
    assert!(m.map_region("CACHE_RAM"));
    assert!(!m.map_region("CACHE_RAM"), "once");
    m.mem.write32(0x0021_FFFC, 7);
    // A word across the border of the two RAMs.
    m.mem.write32(0x0021_BFFE, 0xAABB_CCDD);
    assert_eq!((m.mem.read32(0x0021_FFFC), m.mem.read32(0x0021_BFFE)), (7, 0xAABB_CCDD));
    assert_eq!(errors(&m), []);
}

#[test]
fn the_uncached_window_shows_the_flash_and_stores_are_refused() {
    let mut m = chip();
    let o = AT - FLASH + 0x400;
    assert_eq!(m.mem.read32(0x0180_0000 + o), RAM + 0x4000);
    assert_eq!(m.mem.read16(0x0180_0000 + o + 4), (CODE | 1) as u16);
    assert_eq!(m.mem.read8(0x0180_0000 + o + 6), 0x80);
    assert_eq!(errors(&m), []);
    for a in [FLASH + 0x100, 0x0180_0100] {
        m.mem.write32(a, 0);
        assert_eq!(errors(&m), [a]);
        assert_eq!(m.mem.read32(a), 0xFFFF_FFFF);
    }
}

#[test]
fn unknown_core_options_are_refused() {
    let mut m = chip();
    r(&m, 0x4200_0000);
    w(&m, 0x4200_0000, 1);
    r(&m, 0xE004_2000);
    r(&m, 0xE000_E01C);
    w(&m, 0xE000_E010, 1); // SysTick on the external reference
    w(&m, 0xE000_ED10, 4); // SLEEPDEEP
    m.mem.read32(0x2200_0000);
    m.mem.write32(0x2200_0000, 1);
    assert_eq!(errors(&m), [0x4200_0000, 0x4200_0000, 0xE004_2000, 0xE000_E01C, 0xE000_E010, 0xE000_ED10, 0x2200_0000, 0x2200_0000]);
    assert_eq!(r(&m, 0xE000_E010), 0);
    // What is known: three priority bits, the core, SysTick on its clock.
    w(&m, 0xE000_E400, 0xFFFF_FFFF);
    assert_eq!(r(&m, 0xE000_E400), 0xE0E0_E0E0);
    assert_eq!(r(&m, 0xE000_ED00), 0x410F_C241);
    w(&m, 0xE000_E014, 99);
    w(&m, 0xE000_E010, 5);
    go(&mut m, 100);
    assert_eq!(r(&m, 0xE000_E010), 0x1_0005);
    assert_eq!(errors(&m), []);
}

#[test]
fn blocks_without_a_model_stop_with_their_address() {
    let m = chip();
    // Clock control, pin multiplexer, enhanced timers, watchdog, ADC, UART,
    // infrared, flash controller as the sibling places them.
    for a in [0x4000_0100, 0x4000_0200, 0x4000_0280, 0x4000_3000, 0x4000_6000, 0x4001_0000, 0x4001_1000, 0x4001_2000, 0x4001_5800, 0x4008_0000] {
        r(&m, a);
        w(&m, a, 1);
        assert_eq!(errors(&m), [a, a]);
    }
}

#[test]
fn a_header_is_read_field_by_field() {
    let mut d = image_with(&[0xE7FE], &[]);
    d[6..8].copy_from_slice(&[0x34, 0x12]);
    d[0x24] = 9;
    d[0xC] = 0xAB;
    let h = Header::parse(&d).unwrap();
    assert_eq!((h.ic_type, h.security_version, h.flags, h.image_id, h.crc16), (5, 0, 0x101, 0x2793, 0x1234));
    assert_eq!((h.payload_len, h.exec_base, h.load_base, h.load_len, h.uuid[0]), (0xC2, AT + 0x400, AT + 0x400, 9, 0xAB));
    assert!(!h.integrity_required());
    d[3] |= 2;
    assert!(Header::parse(&d).unwrap().integrity_required());
}

#[test]
fn images_that_cannot_be_started_are_refused() {
    let good = image_with(&[0xE7FE], &[]);
    let with = |at: u32, f: &dyn Fn(&mut Vec<u8>)| {
        let mut d = good.clone();
        f(&mut d);
        Mcu::new(&RTL8762CMF).start_rtl_image(&d, at, &StartState::default())
    };
    assert!(with(AT, &|_| ()).is_ok());
    assert_eq!(with(AT, &|d| d.truncate(0x3FF)), Err(ImageError::Truncated));
    assert_eq!(with(AT, &|d| d.truncate(0x4C1)), Err(ImageError::Truncated));
    assert_eq!(with(AT, &|d| d[8..12].fill(0xFF)), Err(ImageError::Truncated));
    assert_eq!(with(AT, &|d| d[0] = 9), Err(ImageError::IcType(9)));
    assert_eq!(with(AT, &|d| d[2] |= 2), Err(ImageError::Encrypted));
    assert_eq!(with(AT, &|d| d[2] &= !1), Err(ImageError::NotInPlace));
    assert_eq!(with(AT, &|d| d[0x21] ^= 0x10), Err(ImageError::NotInPlace));
    for at in [0, AT + 2, FLASH + 0x8_0000 - 0x400] {
        assert_eq!(with(at, &|_| ()), Err(ImageError::Address(at)));
    }
    assert!(matches!(with(AT, &|d| d[0x404] &= !1), Err(ImageError::Vectors { .. })), "no Thumb bit");
    assert!(matches!(with(AT, &|d| d[0x402] = 0x30), Err(ImageError::Vectors { .. })), "stack outside RAM");
}

#[test]
fn the_start_state_is_what_the_caller_says() {
    let d = image_with(&[0xE7FE], &[]);
    let mut m = Mcu::new(&RTL8762CMF);
    m.start_rtl_image(&d, AT, &StartState::default()).unwrap();
    assert_eq!((r(&m, 0xE000_ED08), m.cpu.regs.r[13], m.cpu.regs.control), (AT + 0x400, RAM + 0x4000, 0));
    go(&mut m, 40);
    assert_eq!(m.ns(), 1000, "40 MHz");

    let mut m = Mcu::new(&RTL8762CMF);
    let st = StartState { vtor: Some(RAM), stack: Stack::Process { msp: RAM + 0x3800, psp: RAM + 0x5000 }, cpu_hz: 20_000_000, ..StartState::default() };
    m.start_rtl_image(&d, AT, &st).unwrap();
    assert_eq!((r(&m, 0xE000_ED08), m.cpu.regs.r[13], m.cpu.regs.msp, m.cpu.regs.control), (RAM, RAM + 0x5000, RAM + 0x3800, 2));
    // Timers keep their own 40 MHz.
    w(&m, TIM, 1000);
    w(&m, TIM + 8, 5);
    go(&mut m, 40);
    assert_eq!((m.ns(), r(&m, TIM + 4)), (2000, 920));
}

/// Which rate each clock line carries after an image start: consumers read
/// them. Lines 0 and 1 are the core's.
#[test]
fn the_clock_lines_keep_their_rates() {
    let st = StartState { cpu_hz: 10, i2c_hz: 20, spi_hz: 30, timer_hz: 40, ..StartState::default() };
    let mut m = Mcu::new(&RTL8762CMF);
    m.start_rtl_image(&image_with(&[0xE7FE], &[]), AT, &st).unwrap();
    let c = m.sys.p.soc.clocks.borrow().current();
    assert_eq!((c.core_hz, c.line_hz), (10, [10, 10, 20, 30, 40, 40]));
}

/// Loads r0-r3 and calls [`FAKE_ROM_FN`], then keeps r0 in r4.
const CALLER: &[u16] = &[
    0x2011, 0x2122, 0x2233, 0x2344, // movs r0..r3
    0xF242, 0x3441, // movw r4, #0x2341
    0xF2C0, 0x0401, // movt r4, #1
    0x47A0, // blx r4
    0x4604, // mov r4, r0
    0xE7FE,
];

#[test]
fn a_call_into_the_rom_stops_with_caller_and_arguments() {
    let mut m = started(CALLER, &[]);
    let want = RomStop { execute: true, addr: FAKE_ROM_FN, name: None, pc: FAKE_ROM_FN, lr: (CODE + 18) | 1, r: [0x11, 0x22, 0x33, 0x44], why: None };
    assert_eq!(run(&mut m, 100), Stop::Rom(want.clone()));
    assert_eq!(run(&mut m, 100), Stop::Rom(want), "it cannot be run past");
    assert_eq!(m.sys.strict.errors.borrow()[0].addr, FAKE_ROM_FN);
    // Also when strict errors do not stop the run.
    let mut m = started(CALLER, &[]);
    m.stop_on_strict = false;
    assert!(matches!(run(&mut m, 100), Stop::Rom(_)));
}

#[test]
fn a_host_function_stands_in_for_rom_code() {
    let mut m = started(CALLER, &[]);
    let t = RomTable::parse("# synthetic\n0x12341 example_fn # Thumb bit set\n\n", 0x6_0000).unwrap();
    m.rom.set_names(&t);
    assert!(!m.rom.on_name("other_fn", |_| RomReturn::Unchanged));
    assert!(m.rom.on_name("example_fn", |c| {
        assert_eq!((c.addr, c.arg(0), c.arg(3)), (FAKE_ROM_FN, 0x11, 0x44));
        c.cycles = 50;
        RomReturn::Value(c.arg(1) + 1)
    }));
    go(&mut m, 200);
    assert_eq!(m.cpu.regs.r[4], 0x23);
    assert_eq!(m.stats.executed, 150, "the call took 50 of the 200 cycles");
    assert_eq!(m.sys.strict_errors(), 0);

    m = started(CALLER, &[]);
    m.rom.set_names(&t);
    m.rom.on(FAKE_ROM_FN | 1, |_| RomReturn::Refuse);
    let Stop::Rom(s) = run(&mut m, 100) else { panic!() };
    assert_eq!(s.name.as_deref(), Some("example_fn"));
    assert!(s.to_string().contains("call into the missing ROM at 0x00012340 (example_fn)"), "{s}");
}

#[test]
fn a_vector_may_point_into_the_rom() {
    let mut m = started(&[0xE7FE], &[(16 + 3, FAKE_ROM_FN | 1)]);
    let n = std::rc::Rc::new(Cell::new(0));
    let k = n.clone();
    m.rom.on(FAKE_ROM_FN, move |c| {
        c.sys.p.read(c.sys, TIM + 3 * 0x14 + 0xC, 4); // end of interrupt
        k.set(k.get() + 1);
        RomReturn::Unchanged
    });
    w(&m, TIM + 3 * 0x14, 99);
    w(&m, TIM + 3 * 0x14 + 8, 3);
    w(&m, 0xE000_E100, 1 << 3);
    go(&mut m, 1050);
    assert_eq!(n.get(), 10);
    assert_eq!((m.cpu.ipsr, m.cpu.regs.r[13]), (0, RAM + 0x4000), "back in the thread");
}

#[test]
fn data_reads_from_the_rom_stop() {
    // movs r0, #64; ldr r1, [r0]; b .
    let mut m = started(&[0x2040, 0x6801, 0xE7FE], &[]);
    let Stop::Rom(s) = run(&mut m, 100) else { panic!() };
    assert_eq!((s.execute, s.addr, s.pc, s.r[0]), (false, 0x40, CODE + 4, 0x40));
}

#[test]
fn rom_tables_with_mistakes_are_refused() {
    for bad in ["12340 a", "0x12340", "0x5FFE0 a", "0x100 a\n0x101 b", "0x100 a\n0x200 a", "0xZZ a"] {
        assert!(RomTable::parse(bad, 0x6_0000).is_err(), "{bad}");
    }
}

// ---- GPIO --------------------------------------------------------------------

#[test]
fn gpio_pins_and_their_interrupt_lines() {
    let m = chip();
    let rtl = &m.sys.p.rtl;
    w(&m, GPIO, 0x8000_0002);
    w(&m, GPIO + 4, 0x8000_0002);
    rtl.drive(&m.sys, 0, Some(true));
    rtl.drive(&m.sys, 1, Some(true)); // an output: its level is its own
    assert_eq!(r(&m, GPIO + 0x50), 0x8000_0003);
    let pins: Vec<_> = m.sys.p.soc.pin_events.borrow().iter().map(|e| (e.pin, e.level)).collect();
    assert_eq!(pins, [(1, true), (31, true)]);
    w(&m, GPIO, 2);
    assert_eq!(r(&m, GPIO + 0x50), 3, "only pin 31 changed");

    // Rising edge on every input in turn: tables 7-1 and 7-4 to 7-7.
    w(&m, GPIO + 4, 0);
    for n in 0..32 {
        rtl.drive(&m.sys, n, Some(false));
    }
    w(&m, GPIO + 0x38, !0);
    w(&m, GPIO + 0x3C, !0);
    w(&m, GPIO + 0x30, !0);
    for n in 0..32 {
        let irq = match n {
            4 => 9,
            5 => 10,
            _ => [30, 29, 27, 26][n as usize % 4],
        };
        assert_eq!(gpio::irq_of(n), irq);
        rtl.drive(&m.sys, n, Some(true));
        assert_eq!(r(&m, GPIO + 0x40), 1 << n);
        let up: Vec<u16> = (0..32).filter(|i| pending(&m, i32::from(*i))).collect();
        assert_eq!(up, [irq], "GPIO {n}");
        w(&m, GPIO + 0x4C, 1 << n);
        assert!(!pending(&m, i32::from(irq)));
    }
    assert_eq!(errors(&m), []);
}

#[test]
fn gpio_levels_edges_mask_and_direction() {
    let m = chip();
    let rtl = &m.sys.p.rtl;
    // Falling edge on 8, low level on 9, both edges on 10, output 11.
    w(&m, GPIO + 0x38, 1 << 8);
    w(&m, GPIO + 0x68, 1 << 10);
    w(&m, GPIO + 4, 1 << 11);
    rtl.drive(&m.sys, 8, Some(true));
    rtl.drive(&m.sys, 9, Some(true));
    w(&m, GPIO + 0x30, 0xF00);
    assert_eq!(r(&m, GPIO + 0x44), 0);
    rtl.drive(&m.sys, 8, Some(false));
    rtl.drive(&m.sys, 9, Some(false));
    assert_eq!(r(&m, GPIO + 0x40), 0x300);
    w(&m, GPIO + 0x4C, 0x300);
    assert_eq!(r(&m, GPIO + 0x40), 0x200, "a level stays");
    rtl.drive(&m.sys, 9, Some(true));
    assert_eq!(r(&m, GPIO + 0x40), 0);
    for l in [true, false] {
        rtl.drive(&m.sys, 10, Some(l));
        assert_eq!(r(&m, GPIO + 0x40), 0x400, "both edges");
        w(&m, GPIO + 0x4C, 0x400);
    }
    w(&m, GPIO + 0x34, 1 << 10);
    rtl.drive(&m.sys, 10, Some(true));
    assert_eq!((r(&m, GPIO + 0x40), r(&m, GPIO + 0x44)), (0, 0x400), "masked");
    assert!(!pending(&m, 27));
    w(&m, GPIO + 0x34, 0);
    assert!(pending(&m, 27));
    w(&m, GPIO + 0x30, 0);
    w(&m, GPIO + 0x30, 1 << 10);
    assert_eq!(r(&m, GPIO + 0x44), 0, "disabling forgets the edge");
    assert_eq!(errors(&m), []);
}

#[test]
fn gpio_refuses_what_it_does_not_model() {
    let m = chip();
    for (o, v) in [(0x08, 1), (0x48, 1), (0x0C, 1), (0x40, 1), (0x50, 0), (0x64, 0), (0x70, 0), (0x60, 2)] {
        refused(&m, GPIO + o, v);
    }
    for o in [0x0C, 0x54, 0x64, 0x6C, 0x70, 0x74] {
        r(&m, GPIO + o);
        assert_eq!(errors(&m), [GPIO + o]);
    }
    for (a, n) in [(GPIO, 1), (GPIO + 1, 1), (GPIO + 2, 2)] {
        m.sys.p.write(&m.sys, a, n, 1);
        assert_eq!((errors(&m), r(&m, GPIO)), (vec![a], 0), "narrow write");
    }
}

// ---- timers ------------------------------------------------------------------

#[test]
fn a_periodic_timer_counts_down_and_repeats() {
    let mut m = chip();
    let t = TIM + 2 * 0x14; // timer 2: line 4
    w(&m, t, 99);
    w(&m, t + 8, 3);
    assert_eq!(r(&m, t + 4), 99);
    go(&mut m, 98);
    assert_eq!((r(&m, t + 4), r(&m, t + 0x10), pending(&m, 4)), (1, 0, false));
    go(&mut m, 1);
    assert_eq!((r(&m, t + 4), r(&m, t + 0x10), pending(&m, 4)), (0, 1, true));
    assert_eq!((r(&m, TIM + 0xA0), r(&m, TIM + 0xA8)), (4, 4));
    assert_eq!((r(&m, t + 0xC), pending(&m, 4)), (0, false), "end of interrupt");
    go(&mut m, 1);
    assert_eq!(r(&m, t + 4), 99, "from the load count again");
    go(&mut m, 98);
    assert!(!pending(&m, 4));
    go(&mut m, 1);
    assert!(pending(&m, 4), "one hundred ticks later");
    assert_eq!(errors(&m), []);
}

#[test]
fn timers_4_to_7_share_line_8() {
    let mut m = chip();
    for n in 4..8 {
        w(&m, TIM + n * 0x14, 10 * n);
        w(&m, TIM + n * 0x14 + 8, 1); // free running: once in 2^32 ticks
    }
    go(&mut m, 200);
    assert_eq!(r(&m, TIM + 0xA0), 0xF0);
    for n in 4..8 {
        assert!(pending(&m, 8));
        r(&m, TIM + n * 0x14 + 0xC);
    }
    assert!(!pending(&m, 8), "gone with the last source");
    assert_eq!(r(&m, TIM + 4 * 0x14 + 4), 0u32.wrapping_sub(160), "wrapped");
    // Timer 3 has line 3, a masked one raises only the raw flag.
    w(&m, TIM + 3 * 0x14, 5);
    w(&m, TIM + 3 * 0x14 + 8, 7);
    w(&m, TIM + 8, 7); // timer 0, masked: allowed
    go(&mut m, 20);
    assert_eq!((r(&m, TIM + 0xA0), r(&m, TIM + 0xA8), pending(&m, 3)), (0, 9, false));
    w(&m, TIM + 3 * 0x14 + 8, 3);
    assert!(pending(&m, 3));
    r(&m, TIM + 0xA4);
    assert_eq!((r(&m, TIM + 0xA8) & 8, pending(&m, 3)), (0, false));
    assert_eq!(errors(&m), []);
}

#[test]
fn timers_refuse_what_is_not_known() {
    let m = chip();
    for n in [0, 1] {
        refused(&m, TIM + n * 0x14 + 8, 3); // no known interrupt line
        assert_eq!(r(&m, TIM + n * 0x14 + 8), 0);
    }
    let t = TIM + 2 * 0x14;
    refused(&m, t + 8, 9); // PWM
    refused(&m, t + 4, 0);
    refused(&m, TIM + 0xB0, 0); // second load count
    r(&m, t + 4); // stopped
    r(&m, TIM + 0xAC); // version
    assert_eq!(errors(&m), [t + 4, TIM + 0xAC]);
    w(&m, t, 1000);
    w(&m, t + 8, 3);
    refused(&m, t, 500); // running
    refused(&m, t + 8, 1); // mode change while running
}

// ---- SPI -----------------------------------------------------------------------

/// Answers with the complement; records bytes, `None` at a deselect.
#[derive(Default)]
struct Spy(Vec<Option<u8>>);
impl SpiDevice for Spy {
    fn transfer(&mut self, _: &dyn crate::soc::Context, b: u8) -> u8 {
        self.0.push(Some(b));
        !b
    }
    fn select(&mut self, _: &dyn crate::soc::Context, on: bool) {
        if !on {
            self.0.push(None);
        }
    }
}
fn spy(m: &Mcu, i: usize) -> Rc<RefCell<Spy>> {
    let d = Rc::new(RefCell::new(Spy::default()));
    m.sys.p.soc.spi_devs.borrow_mut()[i] = Some(d.clone());
    d
}
fn spi_on(m: &Mcu, base: u32, ctrl: u32, baud: u32) {
    w(m, base + 0x2C, 0);
    w(m, base, ctrl);
    w(m, base + 0x14, baud);
    w(m, base + 0x08, 1);
    w(m, base + 0x10, 1);
}

#[test]
fn spi_exchanges_frames_at_the_divided_clock() {
    let mut m = chip();
    let d = spy(&m, 1);
    spi_on(&m, SPI1, 7, 4);
    assert_eq!(r(&m, SPI1 + 0x28), 6, "not full, empty");
    m.sys.p.write(&m.sys, SPI1 + 0x60, 1, 0x5A);
    assert_eq!(r(&m, SPI1 + 0x28), 7, "busy; the frame is in the shifter");
    go(&mut m, 31);
    assert_eq!(r(&m, SPI1 + 0x28) & 9, 1);
    go(&mut m, 1); // eight bits of four clocks
    assert_eq!(r(&m, SPI1 + 0x28) & 9, 8);
    assert_eq!((r(&m, SPI1 + 0x24), r(&m, SPI1 + 0x60), r(&m, SPI1 + 0x24)), (1, 0xA5, 0));
    w(&m, SPI1 + 8, 0);
    spi_on(&m, SPI1, 0xF, 2);
    w(&m, SPI1 + 0x60, 0x1234);
    go(&mut m, 32);
    assert_eq!(r(&m, SPI1 + 0x60), 0xEDCB);
    assert_eq!(d.borrow().0, [Some(0x5A), None, Some(0x12), Some(0x34), None]);
    assert_eq!(errors(&m), []);
}

#[test]
fn spi_transfer_modes() {
    let mut m = chip();
    m.sys.p.rtl.spi_fifo.set(Some(8));
    let d = spy(&m, 0);
    spi_on(&m, SPI0, 1 << 8 | 7, 2); // transmit only
    w(&m, SPI0 + 0x60, 1);
    go(&mut m, 20);
    assert_eq!(r(&m, SPI0 + 0x24), 0);
    for (mode, sent, want) in [(2, 1, vec![0u8, 0, 0]), (3, 2, vec![1, 2, 0, 0, 0])] {
        w(&m, SPI0 + 8, 0);
        d.borrow_mut().0.clear();
        w(&m, SPI0 + 4, 2); // three frames to receive
        w(&m, SPI0 + 0x10, 0);
        w(&m, SPI0, mode << 8 | 7);
        w(&m, SPI0 + 8, 1);
        for b in 1..=sent {
            w(&m, SPI0 + 0x60, b);
        }
        go(&mut m, 200);
        assert_eq!(d.borrow().0, [], "nothing moves without a slave selected");
        w(&m, SPI0 + 0x10, 1);
        go(&mut m, 200);
        let bytes: Vec<u8> = d.borrow().0.iter().flatten().copied().collect();
        assert_eq!((bytes, r(&m, SPI0 + 0x24)), (want, 3));
    }
    assert_eq!(errors(&m), []);
}

#[test]
fn spi_interrupts_and_fifo_limits() {
    let mut m = chip();
    m.sys.p.rtl.spi_fifo.set(Some(4));
    spi_on(&m, SPI0, 7, 2);
    w(&m, SPI0 + 0x1C, 1); // more than one received
    w(&m, SPI0 + 0x2C, 1 << 4);
    w(&m, SPI0 + 0x60, 0);
    go(&mut m, 20);
    assert!(!pending(&m, 14));
    w(&m, SPI0 + 0x60, 0);
    go(&mut m, 20);
    assert_eq!((r(&m, SPI0 + 0x30), pending(&m, 14)), (1 << 4, true));
    r(&m, SPI0 + 0x60);
    assert!(!pending(&m, 14));
    // One in the shifter, four waiting, one too many; then five answers
    // for the three places left.
    for _ in 0..6 {
        w(&m, SPI0 + 0x60, 0);
    }
    assert_eq!((r(&m, SPI0 + 0x20), r(&m, SPI0 + 0x28) & 2, r(&m, SPI0 + 0x34) & 2), (4, 0, 2));
    go(&mut m, 200);
    assert_eq!((r(&m, SPI0 + 0x24), r(&m, SPI0 + 0x28) & 0x10, r(&m, SPI0 + 0x34)), (4, 0x10, 1 | 2 | 8 | 16));
    assert_eq!((r(&m, SPI0 + 0x38), r(&m, SPI0 + 0x3C), r(&m, SPI0 + 0x34) & 0xE), (1, 1, 0));
    for _ in 0..5 {
        r(&m, SPI0 + 0x60);
    }
    assert_eq!((r(&m, SPI0 + 0x34) & 4, r(&m, SPI0 + 0x48), r(&m, SPI0 + 0x34) & 4), (4, 1, 0), "underrun");
    w(&m, SPI0 + 0x18, 4);
    assert_eq!(r(&m, SPI0 + 0x18), 0, "no threshold beyond the FIFO");
    assert_eq!(errors(&m), []);
}

#[test]
fn what_depends_on_the_unknown_fifo_depth_is_refused() {
    let mut m = chip();
    spi_on(&m, SPI0, 7, 2);
    for v in [1, 2, 3] {
        w(&m, SPI0 + 0x60, v);
    }
    assert_eq!(errors(&m), [], "one in the shifter, two waiting");
    refused(&m, SPI0 + 0x60, 4);
    r(&m, SPI0 + 0x28);
    assert_eq!(errors(&m), [SPI0 + 0x28], "full or not?");
    go(&mut m, 100);
    assert_eq!(errors(&m), [SPI0 + 0x60], "the third answer: kept or lost?");
    refused(&m, SPI0 + 0x18, 2);
}

#[test]
fn spi_refuses_other_modes() {
    let m = chip();
    r(&m, SPI0);
    assert_eq!(errors(&m), [SPI0], "reset value unknown");
    refused(&m, SPI0 + 8, 1); // never configured
    // TI format, loopback, slave output, short frame, 32-bit field.
    for v in [0x17, 0x807, 0x407, 2, 0x7_0007] {
        refused(&m, SPI0, v);
    }
    refused(&m, SPI0 + 0x60, 0); // off
    spi_on(&m, SPI0, 7, 2);
    refused(&m, SPI0, 7);
    refused(&m, SPI0 + 0x14, 4);
    refused(&m, SPI0 + 0xF0, 1);
    r(&m, SPI0 + 0x58);
    r(&m, SPI0 + 0x5C);
    assert_eq!(errors(&m), [SPI0 + 0x58, SPI0 + 0x5C]);
}

// ---- I2C -----------------------------------------------------------------------

/// A register file: the first byte written sets the address.
#[derive(Default)]
struct Regs {
    at: Option<u8>,
    mem: [u8; 4],
    log: String,
    refuse: bool,
}
impl I2cDevice for Regs {
    fn start(&mut self, _: &dyn crate::soc::Context, read: bool) -> bool {
        self.log += if read { "R" } else { "W" };
        if !read {
            self.at = None;
        }
        true
    }
    fn write(&mut self, _: &dyn crate::soc::Context, b: u8) -> bool {
        match self.at {
            None => self.at = Some(b),
            Some(a) => {
                self.mem[a as usize & 3] = b;
                self.at = Some(a + 1);
            }
        }
        !self.refuse
    }
    fn read(&mut self, _: &dyn crate::soc::Context) -> u8 {
        let a = self.at.unwrap_or(0);
        self.at = Some(a + 1);
        self.mem[a as usize & 3]
    }
    fn stop(&mut self, _: &dyn crate::soc::Context) {
        self.log += "P";
    }
}
fn i2c(m: &Mcu, target: u32) -> Rc<RefCell<Regs>> {
    let d = Rc::new(RefCell::new(Regs { mem: [0xA0, 0xA1, 0xA2, 0xA3], ..Regs::default() }));
    m.sys.p.soc.i2c_devs.borrow_mut()[0].push((0x50, d.clone()));
    w(m, I2C0, 0x65); // master, fast, repeated START, no slave
    w(m, I2C0 + 4, target);
    w(m, I2C0 + 0x1C, 37);
    w(m, I2C0 + 0x20, 59); // 40 + 60 clocks per bit: 400 kHz
    w(m, I2C0 + 0x30, 0);
    w(m, I2C0 + 0x6C, 1);
    d
}
const CMD: u32 = I2C0 + 0x10;

#[test]
fn i2c_writes_then_reads_with_a_repeated_start() {
    let mut m = chip();
    m.sys.p.rtl.i2c_fifo.set(Some(8));
    let d = i2c(&m, 0x50);
    assert_eq!(r(&m, I2C0 + 0x70), 6);
    for c in [1, 0x55, 0x500, 0x300] {
        w(&m, CMD, c); // address 1, data, restart + read, read + STOP
    }
    assert_eq!(r(&m, I2C0 + 0x70) & 0x21, 0x21, "active");
    // START + address, two bytes, restart + address, two bytes, STOP.
    let bits = 10 + 18 + 10 + 18 + 1;
    go(&mut m, bits * 100 - 1);
    assert_eq!(r(&m, I2C0 + 0x34) & 1 << 9, 0);
    go(&mut m, 1);
    // TX_EMPTY, RX_FULL, ACTIVITY, STOP and START seen.
    assert_eq!(r(&m, I2C0 + 0x34), 0x714);
    assert_eq!(d.borrow().log, "WRP");
    assert_eq!(d.borrow().mem[1], 0x55);
    assert_eq!((r(&m, I2C0 + 0x78), r(&m, CMD), r(&m, CMD)), (2, 0xA2, 0xA3));
    assert_eq!((r(&m, I2C0 + 0x60), r(&m, I2C0 + 0x64), r(&m, I2C0 + 0x5C)), (1, 1, 1));
    assert_eq!(r(&m, I2C0 + 0x34), 1 << 4);
    assert_eq!(errors(&m), []);
}

#[test]
fn i2c_without_an_acknowledge_aborts_and_flushes() {
    let mut m = chip();
    let d = i2c(&m, 0x51); // nobody there
    w(&m, I2C0 + 0x30, 1 << 6);
    w(&m, CMD, 0);
    w(&m, CMD, 0x201);
    go(&mut m, 999);
    assert!(!pending(&m, 16));
    go(&mut m, 101);
    assert!(pending(&m, 16));
    assert_eq!((r(&m, I2C0 + 0x80), r(&m, I2C0 + 0x74), r(&m, I2C0 + 0x2C)), (1, 0, 1 << 6));
    w(&m, CMD, 0x200);
    assert_eq!(r(&m, I2C0 + 0x74), 0, "flushed until cleared");
    assert_eq!((r(&m, I2C0 + 0x54), r(&m, I2C0 + 0x80), pending(&m, 16)), (1, 0, false));
    // A target that refuses data.
    w(&m, I2C0 + 0x6C, 0);
    w(&m, I2C0 + 4, 0x50);
    w(&m, I2C0 + 0x6C, 1);
    d.borrow_mut().refuse = true;
    w(&m, CMD, 0x201);
    go(&mut m, 2000);
    assert_eq!((r(&m, I2C0 + 0x80), d.borrow().log.as_str()), (1 << 3, "WP"));
    assert_eq!(errors(&m), []);
}

#[test]
fn i2c_holds_the_bus_while_the_queue_is_empty() {
    let mut m = chip();
    let d = i2c(&m, 0x50);
    w(&m, CMD, 0);
    go(&mut m, 5000);
    assert_eq!((r(&m, I2C0 + 0x70) & 0x21, d.borrow().log.as_str()), (0x21, "W"));
    refused(&m, I2C0 + 0x6C, 0); // in the middle of a transfer
    w(&m, CMD, 0x207);
    go(&mut m, 1000);
    assert_eq!((r(&m, I2C0 + 0x70) & 0x21, d.borrow().log.as_str(), d.borrow().mem[0]), (0, "WP", 7));
    assert_eq!(errors(&m), []);
}

#[test]
fn i2c_refuses_other_modes() {
    let m = chip();
    refused(&m, I2C0 + 0x6C, 1); // nothing configured
    for o in [0x00, 0x04, 0x1C, 0xF4, 0xF8, 0xFC, 0x98] {
        r(&m, I2C0 + o);
        assert_eq!(errors(&m), [I2C0 + o]);
    }
    i2c(&m, 0x50);
    refused(&m, I2C0 + 0x6C, 3); // user abort
    refused(&m, I2C0 + 4, 0x51); // while enabled
    w(&m, I2C0 + 0x6C, 0);
    // Slave, slave enabled, high speed, 10-bit.
    for con in [0x24, 0x25, 0x67, 0x75] {
        w(&m, I2C0, con);
        refused(&m, I2C0 + 0x6C, 1);
    }
    refused(&m, I2C0 + 4, 0x450); // general call or special
    refused(&m, CMD, 0); // off
}

// ---- GDMA -----------------------------------------------------------------------

/// Program channel `n` and enable it.
fn dma(m: &Mcu, n: u32, src: u32, dst: u32, ctl: u32, items: u32, cfg: (u32, u32)) {
    let c = GDMA + 0x58 * n;
    w(m, GDMA + 0x398, 1);
    for (o, v) in [(0, src), (8, dst), (0x18, ctl), (0x1C, items), (0x40, cfg.0), (0x44, cfg.1)] {
        w(m, c + o, v);
    }
    w(m, GDMA + 0x3A0, 0x101 << n);
}
const W8: u32 = 0;
const W32: u32 = 2;
fn widths(src: u32, dst: u32) -> u32 {
    src << 4 | dst << 1
}

#[test]
fn memory_to_memory_on_every_channel() {
    for n in 0..6 {
        let mut m = chip();
        for i in 0..64 {
            m.mem.write8(RAM + 0x100 + i, i as u8 ^ 0x5A);
        }
        w(&m, GDMA + 0x310, 0x101 << n);
        dma(&m, n, RAM + 0x100, 0x0028_0000, 1 | widths(W8, W32), 64, (0, 0));
        assert_eq!(r(&m, GDMA + 0x3A0), 1 << n);
        go(&mut m, 5);
        assert!((0..64).all(|i| m.mem.read8(0x0028_0000 + i) == i as u8 ^ 0x5A));
        assert_eq!((r(&m, GDMA + 0x3A0), r(&m, GDMA + 0x2C0), r(&m, GDMA + 0x2E8), r(&m, GDMA + 0x360)), (0, 1 << n, 1 << n, 1));
        assert_eq!(r(&m, GDMA + 0x58 * n + 0x1C), 64 | 1 << 12, "count and DONE");
        assert_eq!(r(&m, GDMA + 0x58 * n), RAM + 0x140);
        assert!(pending(&m, 20 + n as i32));
        let clear = r(&m, GDMA + 0x338);
        assert_eq!(clear, 0, "a read-modify-write clears one channel");
        w(&m, GDMA + 0x338, clear | 1 << n);
        assert!(!pending(&m, 20 + n as i32));
        assert_eq!(errors(&m), []);
    }
}

#[test]
fn a_long_copy_splits_words_and_fills_from_a_fixed_address() {
    let mut m = chip();
    let pattern = |i: u32| i.wrapping_mul(0x0101_0101);
    for i in 0..4095 {
        m.mem.write32(RAM + 0x1000 + 4 * i, pattern(i));
    }
    dma(&m, 0, RAM + 0x1000, RAM + 0x8000, widths(W32, W8), 4095, (0, 0));
    go(&mut m, 60); // 1024 bytes per slice
    assert!((0..4095).all(|i| m.mem.read32(RAM + 0x8000 + 4 * i) == pattern(i)));
    assert_eq!(m.mem.read32(RAM + 0x8000 + 4 * 4095), 0);
    // Fixed source, falling destination.
    dma(&m, 1, RAM + 0x1004, RAM + 0x20C, 2 << 9 | 1 << 7 | widths(W32, W32), 3, (0, 0));
    go(&mut m, 5);
    let got: Vec<u32> = (0..5).map(|i| m.mem.read32(RAM + 0x200 + 4 * i)).collect();
    assert_eq!(got, [0, 0x0101_0101, 0x0101_0101, 0x0101_0101, 0]);
    assert!(!pending(&m, 21), "INT_EN clear");
    assert_eq!(errors(&m), []);
}

#[test]
fn spi_transfers_by_dma_with_handshakes_from_the_table() {
    let mut m = chip();
    let d = spy(&m, 0);
    for i in 0..16 {
        m.mem.write8(RAM + 0x100 + i, i as u8);
    }
    spi_on(&m, SPI0, 7, 2);
    w(&m, SPI0 + 0x4C, 3);
    // Memory to peripheral, destination fixed; and the other way round.
    let (tx, rx) = (1 << 20 | 2 << 7, 2 << 20 | 2 << 9);
    dma(&m, 0, RAM + 0x100, SPI0 + 0x60, tx, 16, (0, 5 << 11));
    assert_eq!(errors(&m), [GDMA + 0x3A0], "no handshake numbers known");
    *m.sys.p.rtl.handshakes.borrow_mut() = vec![(5, Req::Spi0Tx), (6, Req::Spi0Rx)];
    dma(&m, 1, SPI0 + 0x60, RAM + 0x200, rx | 1 << 14, 16, (0, 6 << 7)); // burst of 4
    dma(&m, 0, RAM + 0x100, SPI0 + 0x60, tx, 16, (0, 5 << 11));
    go(&mut m, 16 * 16 + 20);
    let sent: Vec<u8> = d.borrow().0.iter().flatten().copied().collect();
    assert_eq!(sent, (0..16).collect::<Vec<u8>>());
    assert!((0..16).all(|i| m.mem.read8(RAM + 0x200 + i) == !(i as u8)));
    assert_eq!((r(&m, GDMA + 0x3A0), r(&m, GDMA + 0x2C0)), (0, 3));
    assert_eq!(errors(&m), []);
}

#[test]
fn i2c_receives_by_dma() {
    let mut m = chip();
    i2c(&m, 0x50);
    *m.sys.p.rtl.handshakes.borrow_mut() = vec![(1, Req::I2c0Tx), (2, Req::I2c0Rx)];
    w(&m, I2C0 + 0x88, 3);
    for (i, c) in [0u16, 0x100, 0x100, 0x300].iter().enumerate() {
        m.mem.write16(RAM + 0x100 + 2 * i as u32, *c);
    }
    dma(&m, 2, CMD, RAM + 0x200, 2 << 20 | 2 << 9, 3, (0, 2 << 7));
    dma(&m, 3, RAM + 0x100, CMD, 1 << 20 | 2 << 7 | widths(1, 1), 4, (0, 1 << 11));
    go(&mut m, 8000);
    assert_eq!(m.mem.read32(RAM + 0x200), 0x00A2_A1A0);
    assert_eq!(errors(&m), []);
}

#[test]
fn a_suspended_channel_waits_and_priority_decides() {
    let mut m = chip();
    m.mem.write32(RAM + 0x100, 1);
    m.mem.write32(RAM + 0x104, 2);
    dma(&m, 0, RAM + 0x100, RAM + 0x200, widths(W32, W32), 1, (1 << 8, 0));
    go(&mut m, 50);
    assert_eq!(r(&m, GDMA + 0x3A0), 1);
    // Both to one place: the more important one first, so the other lasts.
    dma(&m, 1, RAM + 0x104, RAM + 0x200, widths(W32, W32), 1, (7 << 5, 0));
    w(&m, GDMA + 0x40, 0);
    go(&mut m, 5);
    assert_eq!(m.mem.read32(RAM + 0x200), 1);
    assert_eq!(errors(&m), []);
}

#[test]
fn gdma_refuses_what_it_does_not_model() {
    let mut m = chip();
    m.sys.p.rtl.handshakes.borrow_mut().push((0, Req::Spi0Tx));
    let en = GDMA + 0x3A0;
    w(&m, GDMA + 0x398, 1);
    let ok = widths(W32, W32);
    // (control, size, configuration)
    for (ctl, n, cfg) in [
        (ok | 1 << 27, 4, (0, 0)),               // linked list
        (ok | 1 << 17, 4, (0, 0)),               // gather
        (ok | 1 << 23, 4, (0, 0)),               // second master
        (ok, 0, (0, 0)),                         // empty block
        (widths(3, W32), 4, (0, 0)),             // 64 bits
        (ok, 4, (1 << 30, 0)),                   // reload
        (ok | 1 << 20, 4, (1 << 10, 0)),         // software handshake
        (ok | 4 << 20, 4, (0, 0)),               // peripheral flow control
        (widths(W8, W32), 5, (0, 0)),            // not whole words
        (widths(W8, W32) | 1 << 7, 4, (0, 0)),   // falling, packed
    ] {
        dma(&m, 0, RAM, RAM + 0x100, ctl, n, cfg);
        assert_eq!((errors(&m), r(&m, en)), (vec![en], 0), "{ctl:#x} {n} {cfg:x?}");
    }
    dma(&m, 0, RAM + 2, RAM + 0x100, ok, 4, (0, 0));
    assert_eq!(errors(&m), [en], "unaligned");
    refused(&m, GDMA + 0x10, RAM);
    refused(&m, GDMA + 0x1C, 0x2000);
    refused(&m, GDMA + 6 * 0x58, 0); // seventh channel
    refused(&m, en, 0x4040);
    refused(&m, GDMA + 0x320, 0x101); // per-transaction interrupt
    refused(&m, GDMA + 0x368, 1);
    w(&m, GDMA + 0x398, 0);
    refused(&m, en, 0x101); // controller off
    // Reading the missing ROM.
    dma(&m, 0, 0x100, RAM, widths(W8, W8), 1, (0, 0));
    go(&mut m, 5);
    assert_eq!(errors(&m), [0x100]);
}

#[test]
fn a_system_reset_returns_the_blocks_to_their_reset_state() {
    let mut m = chip();
    w(&m, GPIO, 1);
    w(&m, GPIO + 4, 1);
    w(&m, TIM + 0x28, 5);
    w(&m, TIM + 0x30, 3);
    spi_on(&m, SPI0, 7, 2);
    i2c(&m, 0x50);
    w(&m, CMD, 0);
    dma(&m, 0, RAM, RAM + 4, widths(W32, W32), 1, (1 << 8, 0));
    go(&mut m, 100);
    m.system_reset(0, Some(AT + 0x400));
    let read = [GPIO, GPIO + 4, TIM + 0x28, TIM + 0x30, TIM + 0xA8, SPI0 + 8, SPI0 + 0x28, I2C0 + 0x6C, GDMA + 0x3A0].map(|a| r(&m, a));
    assert_eq!(read, [0, 0, 0, 0, 0, 0, 6, 0, 0]);
    go(&mut m, 100);
    assert_eq!(errors(&m), []);
}

/// The variant's sizes: 512 KiB of flash, 160 KiB of RAM with the cache
/// memory counted in.
#[test]
fn the_described_variant_is_the_cmf() {
    let c = &RTL8762CMF;
    let size = |n: &str| c.regions().iter().find(|r| r.name == n).unwrap().size;
    assert_eq!((c.name, c.reset_clocks.core_hz), ("RTL8762CMF", 40_000_000));
    assert_eq!((c.flash_size, size("FLASH_UNCACHED")), (512 << 10, 512 << 10));
    assert_eq!((c.ram_size, size("BUFFER_RAM"), size("CACHE_RAM")), (112 << 10, 32 << 10, 16 << 10));
    assert_eq!(c.ram_size + size("BUFFER_RAM") + size("CACHE_RAM"), 160 << 10);
}

// ---- UART0 and the gates ------------------------------------------------------

const UART: u32 = 0x4001_2000;
const GATES: u32 = 0x4000_0200;

/// Clocked, 115183 Bd, receive threshold 8.
fn uart_ready(m: &Mcu) {
    w(m, GATES + 0x18, 1);
    w(m, GATES + 0x34, 3);
    w(m, UART + 0x0C, 0x80);
    w(m, UART, 20);
    w(m, UART + 4, 0);
    w(m, UART + 0x20, 0xC0);
    w(m, UART + 0x1C, 0x252 << 16);
    w(m, UART + 0x0C, 1);
    w(m, UART + 0x08, 0x809);
}
fn send(m: &Mcu, d: &[u8]) {
    m.sys.p.rtl.uart.borrow_mut().to_chip.extend(d.iter().map(|b| (m.now(), *b)));
    m.sys.request_resched();
}
/// 200 input clocks a bit time times 17 + 4 / 11, for ten bits.
const FRAME: u64 = 3473;

#[test]
fn uart0_needs_its_gates() {
    let m = chip();
    refused(&m, UART + 0x0C, 1);
    w(&m, GATES + 0x18, 1);
    refused(&m, UART + 0x0C, 1);
    w(&m, GATES + 0x34, 3);
    w(&m, UART + 0x0C, 1);
    assert_eq!((errors(&m), r(&m, UART + 0x0C)), (vec![], 1));
    for a in [GATES, GATES + 0x24, GATES + 0x100, 0x4000_6000, 0x4000_6010] {
        refused(&m, a, 1);
    }
    for a in [GATES + 0x0C, GATES + 0x10, GATES + 0x148, 0x4000_600C, 0x4000_6024] {
        w(&m, a, 0x55);
        assert_eq!(r(&m, a), 0x55);
    }
    assert_eq!(errors(&m), []);
}

#[test]
fn uart0_sends_at_the_rate_its_registers_give() {
    let mut m = chip();
    uart_ready(&m);
    assert_eq!(m.sys.p.rtl.uart.borrow().baud, 115_183);
    let t0 = m.now();
    for b in 0..16 {
        w(&m, UART + 0x24, b);
    }
    assert_eq!(r(&m, UART + 0x14), 0, "busy");
    assert_eq!(errors(&m), []);
    w(&m, UART + 0x24, 0);
    assert_eq!(errors(&m), [UART + 0x24], "a seventeenth byte");
    go(&mut m, 16 * FRAME - 1);
    assert_eq!(r(&m, UART + 0x14), 0);
    go(&mut m, 1);
    assert_eq!(r(&m, UART + 0x14), 0x60);
    let line = m.sys.p.rtl.uart.borrow();
    let seen: Vec<_> = line.from_chip.iter().map(|b| ((b.start - t0) / FRAME, (b.end - t0) / FRAME, b.byte)).collect();
    assert_eq!(seen, (0..16).map(|i| (i, i + 1, i as u8)).collect::<Vec<_>>());
}

#[test]
fn uart0_receives_with_threshold_time_out_and_overrun() {
    let mut m = chip();
    uart_ready(&m);
    w(&m, UART + 4, 5);
    let id = |m: &Mcu| (r(m, UART + 8), pending(m, 12));
    send(&m, &[1; 8]);
    go(&mut m, 8 * FRAME - 1);
    assert_eq!(id(&m), (1, false));
    go(&mut m, 1);
    assert_eq!((id(&m), r(&m, UART + 0x14) & 1), ((4, true), 1));
    for _ in 0..5 {
        assert_eq!(r(&m, UART + 0x24), 1);
    }
    assert_eq!(id(&m), (1, false));
    // Three left: after four frame times without anything, a time-out.
    go(&mut m, 4 * FRAME - 2); // 13890.9 clocks in all
    assert_eq!(id(&m), (1, false));
    go(&mut m, 2);
    assert_eq!(id(&m), (0xC, true));
    for _ in 0..3 {
        r(&m, UART + 0x24);
    }
    assert_eq!((id(&m), errors(&m)), ((1, false), vec![]));
    r(&m, UART + 0x24);
    assert_eq!(errors(&m), [UART + 0x24], "nothing to read");
    send(&m, &[2; 17]);
    go(&mut m, 17 * FRAME);
    assert_eq!(id(&m), (6, true));
    assert_eq!((r(&m, UART + 0x14) & 2, r(&m, UART + 0x14) & 2), (2, 0), "told once");
    assert_eq!(m.sys.p.rtl.uart.borrow().overruns, 1);
    w(&m, UART + 8, 0x803);
    assert_eq!((r(&m, UART + 0x14) & 1, id(&m)), (0, (1, false)), "FIFO reset");
}

#[test]
fn uart0_notices_a_quiet_line_once() {
    let mut m = chip();
    uart_ready(&m);
    w(&m, UART + 0x40, 1 << 31 | 1);
    go(&mut m, 10 * FRAME);
    assert_eq!((r(&m, UART + 0x44), pending(&m, 12)), (0, false), "nothing came yet");
    send(&m, &[1, 2]);
    go(&mut m, 4 * FRAME - 1);
    assert_eq!(r(&m, UART + 0x44), 0);
    go(&mut m, 1);
    assert_eq!((r(&m, UART + 0x44), pending(&m, 12)), (1, true));
    w(&m, UART + 0x20, 0xC8);
    w(&m, UART + 0x20, 0xC0);
    assert_eq!((r(&m, UART + 0x44), pending(&m, 12)), (0, false));
    go(&mut m, 10 * FRAME);
    assert_eq!(r(&m, UART + 0x44), 0);
    send(&m, &[3]);
    go(&mut m, 3 * FRAME);
    w(&m, UART + 0x40, 1);
    assert_eq!((r(&m, UART + 0x44), pending(&m, 12)), (1, false), "not enabled");
    w(&m, UART + 0x48, 1);
    assert_eq!((r(&m, UART + 0x44), errors(&m)), (0, vec![]));
    // Writing the flag clears it too.
    send(&m, &[4]);
    go(&mut m, 4 * FRAME);
    assert_eq!(r(&m, UART + 0x44), 1);
    w(&m, UART + 0x44, 1);
    assert_eq!((r(&m, UART + 0x44), errors(&m)), (0, vec![]));
}

#[test]
fn uart0_refuses_what_is_not_known() {
    let m = chip();
    uart_ready(&m);
    // Transmit interrupt, other formats, modem bits, test and DMA bits.
    for (o, v) in [(4, 2), (0x0C, 3), (0x0C, 0x40), (0x10, 1), (0x18, 0), (0x1C, 1), (0x20, 0x100), (0x28, 1), (0x2C, 0), (0x40, 0x10), (0x44, 0), (0x48, 2)] {
        refused(&m, UART + o, v);
    }
    for o in [0, 0x18, 0x2C, 0x4C] {
        r(&m, UART + o);
        assert_eq!(errors(&m), [UART + o]);
    }
    w(&m, UART + 0x0C, 0x81);
    refused(&m, UART + 0x24, 1);
}

#[test]
fn dma_takes_bytes_from_uart0_by_its_own_handshake_number() {
    let mut m = chip();
    uart_ready(&m);
    w(&m, UART + 0x28, 1 << 2 | 1 << 8);
    let c = GDMA + 4 * 0x58;
    let arm = |m: &Mcu, number: u32| {
        w(m, c, UART + 0x24);
        w(m, c + 8, RAM + 0x5000);
        w(m, c + 0x18, 1 | 2 << 9 | 2 << 20);
        w(m, c + 0x1C, 4);
        w(m, c + 0x40, 0);
        w(m, c + 0x44, number << 7);
        w(m, GDMA + 0x398, 1);
        w(m, GDMA + 0x3A0, 0x1010);
    };
    arm(&m, 7);
    assert_eq!(errors(&m), [GDMA + 0x3A0], "nobody has number 7");
    arm(&m, 1);
    assert!(errors(&m).is_empty());
    send(&m, &[0xA1, 0xA2, 0xA3]);
    go(&mut m, 4 * FRAME);
    assert_eq!(r(&m, c + 0x40) & 7, 0, "at work");
    w(&m, c + 0x40, 1 << 8);
    assert_eq!((r(&m, c + 0x40) & 7, r(&m, c + 0x1C) & 0xFFF), (7, 3), "suspended after three");
    assert_eq!(m.mem.read32(RAM + 0x5000), 0x00A3_A2A1);
}
