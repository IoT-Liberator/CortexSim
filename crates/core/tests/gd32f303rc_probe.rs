//! Runs the probe firmware of `probes/gd32f303rc` on the GD32F303RC. The
//! firmware is built here from its source, for thumbv7em-none-eabihf; the
//! test is skipped when that target is not installed.
//!
//! Expected values follow from the GD32F30x User Manual (UM), the
//! GD32F303xx datasheet (DS) and the ARMv7-M architecture manual, not from
//! what the models give. Nothing here was checked on silicon.

#![cfg(feature = "gd32f30x")]

use cortexsim_core::chip::GD32F303RC;
use cortexsim_core::cpu::mem::Memory;
use cortexsim_core::soc::{I2cDevice, SpiDevice, Wave};
use cortexsim_core::gd32f30x::rcu;
use cortexsim_core::mcu::{Mcu, Stop};
use std::cell::RefCell;
use std::path::PathBuf;
use std::process::Command;
use std::rc::Rc;

const FULL: &str = "thumbv7em-none-eabihf";
/// The part an STM32F103 shares, for Cortex-M3.
const SHARED: &str = "thumbv7m-none-eabi";

/// Build the probe; None (with a message) when the target is not installed.
fn build(target: &str) -> Option<Vec<u8>> {
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
    let rustc = std::env::var("RUSTC").unwrap_or_else(|_| "rustc".into());
    let lib = Command::new(rustc).args(["--print", "target-libdir", "--target", target]).output().ok()?;
    let dir = PathBuf::from(String::from_utf8_lossy(&lib.stdout).trim());
    if !lib.status.success() || !dir.is_dir() {
        eprintln!("SKIPPED: target {target} is not installed (rustup target add {target})");
        return None;
    }
    let out = root.join("target/probes/gd32f303rc");
    let s = Command::new(env!("CARGO"))
        .current_dir(root.join("probes/gd32f303rc"))
        .args(["build", "--release", "--offline", "-j2", "--target", target])
        .args(if target == SHARED { &["--features", "shared"][..] } else { &[] })
        .env("CARGO_TARGET_DIR", &out)
        .env_remove("RUSTFLAGS")
        .env_remove("CARGO_ENCODED_RUSTFLAGS")
        .output()
        .expect("cargo runs");
    assert!(s.status.success(), "probe build failed:\n{}", String::from_utf8_lossy(&s.stderr));
    Some(std::fs::read(out.join(target).join("release/probe-gd32f303rc")).expect("probe ELF"))
}

/// Load segments of a 32-bit little-endian ELF: (physical address, bytes).
fn segments(elf: &[u8]) -> Vec<(u32, &[u8])> {
    let w = |o: usize| u32::from_le_bytes(elf[o..o + 4].try_into().unwrap()) as usize;
    let h = |o: usize| u16::from_le_bytes(elf[o..o + 2].try_into().unwrap()) as usize;
    (0..h(44))
        .map(|i| w(28) + i * h(42))
        .filter(|&p| w(p) == 1 && w(p + 16) != 0)
        .map(|p| (w(p + 12) as u32, &elf[w(p + 4)..w(p + 4) + w(p + 16)]))
        .collect()
}

/// Register file: the first byte written is the pointer.
struct Regs {
    mem: [u8; 16],
    ptr: usize,
    first: bool,
}
impl I2cDevice for Regs {
    fn start(&mut self, _: &dyn cortexsim_core::soc::Context, read: bool) -> bool {
        self.first = !read;
        true
    }
    fn write(&mut self, _: &dyn cortexsim_core::soc::Context, b: u8) -> bool {
        if std::mem::take(&mut self.first) {
            self.ptr = b as usize;
        } else {
            self.mem[self.ptr] = b;
            self.ptr += 1;
        }
        true
    }
    fn read(&mut self, _: &dyn cortexsim_core::soc::Context) -> u8 {
        self.ptr += 1;
        self.mem[self.ptr - 1]
    }
    fn stop(&mut self, _: &dyn cortexsim_core::soc::Context) {}
}

/// Answers each byte with its complement.
struct Not(Vec<u8>);
impl SpiDevice for Not {
    fn transfer(&mut self, _: &dyn cortexsim_core::soc::Context, mosi: u8) -> u8 {
        self.0.push(mosi);
        !mosi
    }
}

fn mpeg2_crc(words: &[u32]) -> u32 {
    words.iter().flat_map(|w| w.to_be_bytes()).fold(u32::MAX, |c, b| {
        (0..8).fold(c ^ (b as u32) << 24, |c, _| c << 1 ^ if c >> 31 != 0 { 0x04C1_1DB7 } else { 0 })
    })
}

#[test]
fn the_probe_observes_what_the_manual_says() {
    let Some(elf) = build(FULL) else { return };
    let mut m = Mcu::new(&GD32F303RC);
    let hub = &m.sys.clone().p;
    let (soc, hub) = (&hub.soc, &hub.st);
    hub.hse_hz.set(8_000_000);
    let regs = Rc::new(RefCell::new(Regs { mem: std::array::from_fn(|i| 0x10 + i as u8), ptr: 0, first: false }));
    soc.i2c_devs.borrow_mut()[1].push((0x50, regs.clone()));
    let spi = Rc::new(RefCell::new(Not(Vec::new())));
    soc.spi_devs.borrow_mut()[2] = Some(spi.clone());
    hub.uart_rx.borrow_mut()[1].extend(*b"ping");
    hub.uart_rx.borrow_mut()[3].extend(*b"idle!");
    {
        let mut a = m.sys.p.gd.analog.borrow_mut();
        (a[1], a[10], a[17]) = (0x123, 0xFED, 0x5D1);
    }
    for (a, d) in segments(&elf) {
        m.load(d, a);
    }
    m.start_at_vector_table(0x0800_0000);
    let r = |m: &Mcu, i: u32| m.mem.read32(0x2000_0000 + 4 * i);

    let end = m.cycle_at_ns(3_000_000_000);
    let stop = m.run_until(end, &mut |_, _| Ok(None));
    assert_eq!(stop, Stop::ResetRequest("FWDGT"), "R = {:x?}", (0..64).map(|i| r(&m, i)).collect::<Vec<_>>());
    assert_eq!(r(&m, 0), 0x600D_0001);
    assert_eq!(r(&m, 1), 0, "no wait timed out");

    // UM 1.5.1: 48 KiB SRAM, 256 KiB flash.
    assert_eq!(r(&m, 3), 0x0030_0100);
    // UM 5.3.2: SCSS = PLL, and the configuration written.
    assert_eq!(r(&m, 2), 13 << 18 | 1 << 27 | 1 << 17 | 1 << 16 | 4 << 8 | 2 << 14 | 2 | 2 << 2);
    assert_eq!(r(&m, 60) & 0x0303_0003, 0x0303_0003, "IRC8M, HXTAL, PLL on and stable");
    assert_eq!(r(&m, 61), 1, "bit-band alias of APB2EN.TIMER0EN");
    // 1 ms of the APB1 timer clock (2 x PCLK1) is 120000 HCLK cycles.
    let near = |v: u32, want: u32, tol: u32| v >= want && v <= want + tol;
    assert!(near(r(&m, 5), 120_000, 60), "SysTick {}", r(&m, 5));

    assert_eq!((r(&m, 6), r(&m, 7)), (0x10, 0x10), "GPIO output and pulls");
    // Four priority bits.
    assert_eq!(r(&m, 10), 0xF0);
    // Outer, preempting, rest of the outer, then the less urgent one.
    assert_eq!(r(&m, 8), 0x1234, "order of the nested interrupts");
    assert_eq!(r(&m, 9), 16 + 7, "EXTI1 active, RETTOBASE 0");
    assert_eq!(r(&m, 11), 1, "BASEPRI held EXTI0 pending, nothing ran");
    assert_eq!(r(&m, 12), 5, "TIMER2 updates");
    assert_eq!(r(&m, 13), ((0x1111 * 3 + 0x2222) * 3 + 0x3333) * 3 + 0x4444);
    assert_eq!(r(&m, 14), mpeg2_crc(&[0x1234_5678, 0x9ABC_DEF0]));

    // FP context (ARMv7-M B1.5): extended frame, saved lazily.
    assert_eq!(r(&m, 32), 0, "s0-s31 survive the interrupt");
    assert_eq!(r(&m, 33), 0x00C0_0000, "FPSCR survives");
    assert_eq!(r(&m, 34), 0xFFFF_FFE9, "EXC_RETURN with FP frame, MSP");
    assert_eq!((r(&m, 35), r(&m, 36)), (1, 0), "LSPACT before and after the first FP instruction");
    assert_eq!(f32::from_bits(r(&m, 37)), 3.5);

    // USART0 at 120 MHz / 1042 = 115163 Bd: 86.8 us per frame.
    let tx = hub.uart_tx.borrow()[1].clone();
    assert_eq!(tx.iter().map(|b| b.byte).collect::<Vec<_>>(), b"GD32 probe\r\n");
    assert_eq!(r(&m, 15).to_be_bytes(), *b"ping");
    assert_eq!(r(&m, 16), 0b0111, "GIF, FTFIF, HTFIF");
    assert_eq!(r(&m, 40).to_le_bytes(), *b"idle");
    assert_eq!((r(&m, 41), r(&m, 42)), (b'!' as u32, 3), "IDLE after five of eight");

    // FMC: UM 2.3; times DS table 4-21 (typical).
    assert_eq!(r(&m, 17), 0x80, "locked");
    assert_eq!(r(&m, 18), 0xFFFF_FFFF);
    assert_eq!((r(&m, 20), r(&m, 19)), (0x1234_5678, 0xCAFE_F00D));
    assert_eq!(r(&m, 21), 1 << 5, "ENDF");
    assert_eq!(r(&m, 22), 1 << 18 | 0x5678, "PGERR, data unchanged");
    assert!(near(r(&m, 23), 5_400_000, 60), "page erase 45 ms: {}", r(&m, 23));
    assert!(near(r(&m, 24), 4_500, 60), "programming 37.5 us: {}", r(&m, 24));

    // I2C and SPI.
    assert_eq!(regs.borrow().mem[4..7], [0xC1, 0xC2, 0xC3]);
    assert_eq!((r(&m, 43), r(&m, 44)), (0xC2, 0xC317));
    assert_eq!(r(&m, 45).to_le_bytes(), [0x13, 0xC1, 0xC2, 0xC3]);
    assert_eq!(r(&m, 46) & 0xFFFF, 0x1817);
    assert_eq!(r(&m, 47), 1 << 10, "AERR");
    assert_eq!(r(&m, 25), 0x5AC3 << 8 | 2, "SPI bytes, STAT idle");
    let echoed: Vec<u8> = (48..52).flat_map(|i| r(&m, i).to_le_bytes()).collect();
    assert_eq!(echoed, (1..=16u8).map(|b| !b).collect::<Vec<_>>());
    assert_eq!(r(&m, 52), 0xEDCB);
    assert_eq!(spi.borrow().0[2..], [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 0x12, 0x34]);

    // ADC: three channels; calibration 131 CK_ADC of 6 cycles.
    assert_eq!((r(&m, 53), r(&m, 54)), (0x0FED_0123, 0x5D1));
    assert!(near(r(&m, 55), 131 * 6, 60), "calibration: {}", r(&m, 55));
    assert_eq!((r(&m, 56), r(&m, 57)), (105, 1), "RTC alarm");
    assert_eq!(r(&m, 59), 0x40, "early wake-up at 0x40");

    // PWM as the pins carry it.
    for (pin, period, high) in [(6, 50_000_000, 18_750_000), (8, 20_000_000, 5_000_000)] {
        match hub.pin_wave(0, pin) {
            Wave::Periodic { period_ps, high_ps, .. } => assert_eq!((period_ps, high_ps), (period, high), "PA{pin}"),
            w => panic!("PA{pin}: {w:?}"),
        }
    }

    // The board carries the reset out; the second run finds the cause and
    // the backup register.
    m.system_reset(rcu::FWDGTRSTF, Some(0x0800_0000));
    let end = m.now() + 100_000;
    assert_eq!(m.run_until(end, &mut |_, _| Ok(None)), Stop::Reached);
    assert_eq!(r(&m, 0), 0x600D_0002);
    assert_eq!(r(&m, 4 + 64), 1 << 3, "FWDGTRSTF alone (RSTFC cleared the others)");
    assert_eq!(r(&m, 58), 0x4D47, "BKP_DATA0");
    assert_eq!(m.sys.strict_errors(), 0);
}

/// The shared build on this chip: the reference for the comparison with
/// Renode's STM32F103 (probes/gd32f303rc/renode, docs/chips/GD32F303RC.md).
/// It stays on the 8 MHz reset clock.
#[test]
fn the_shared_part_gives_the_same_results() {
    let Some(elf) = build(SHARED) else { return };
    let mut m = Mcu::new(&GD32F303RC);
    m.sys.p.st.uart_rx.borrow_mut()[1].extend(*b"ping");
    m.sys.p.soc.spi_devs.borrow_mut()[2] = Some(Rc::new(RefCell::new(Not(Vec::new()))));
    for (a, d) in segments(&elf) {
        m.load(d, a);
    }
    m.start_at_vector_table(0x0800_0000);
    let end = m.cycle_at_ns(200_000_000);
    assert_eq!(m.run_until(end, &mut |_, _| Ok(None)), Stop::Reached);
    let r = |i: u32| m.mem.read32(0x2000_0000 + 4 * i);
    assert_eq!((r(0), r(1)), (0x600D_0002, 0));
    let expected = [
        (6, 0x10), (7, 0x10), (8, 0x1234), (9, 23), (10, 0xF0), (11, 1), (12, 5),
        (13, ((0x1111 * 3 + 0x2222) * 3 + 0x3333) * 3 + 0x4444),
        (14, mpeg2_crc(&[0x1234_5678, 0x9ABC_DEF0])),
        (15, u32::from_be_bytes(*b"ping")), (16, 7), (17, 0x80), (18, u32::MAX),
        (20, 0x1234_5678), (21, 0x20), (22, 0x0004_5678), (25, 0x005A_C302),
    ];
    for (i, want) in expected {
        assert_eq!(r(i), want, "R[{i}]");
    }
    assert_eq!(m.sys.strict_errors(), 0);
}
