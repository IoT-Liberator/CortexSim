//! Runs the probe firmware of `probes/stm32f412` on the STM32F412RE. The
//! firmware is built here from its source, for thumbv7em-none-eabihf; the
//! test is skipped when that target is not installed.
//!
//! Expected values follow from RM0402 and DS11139, not from what the models
//! give. Nothing here was checked on silicon.

#![cfg(feature = "stm32f4")]

use cortexsim_core::chip::STM32F412RE;
use cortexsim_core::cpu::mem::Memory;
use cortexsim_core::f4::{I2cDevice, SpiDevice, Wave};
use cortexsim_core::mcu::{Mcu, Stop};
use std::cell::RefCell;
use std::path::PathBuf;
use std::process::Command;
use std::rc::Rc;

const TARGET: &str = "thumbv7em-none-eabihf";

/// Build the probe; None (with a message) when the target is not installed.
fn build() -> Option<Vec<u8>> {
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
    let rustc = std::env::var("RUSTC").unwrap_or_else(|_| "rustc".into());
    let lib = Command::new(rustc).args(["--print", "target-libdir", "--target", TARGET]).output().ok()?;
    let dir = PathBuf::from(String::from_utf8_lossy(&lib.stdout).trim());
    if !lib.status.success() || !dir.is_dir() {
        eprintln!("SKIPPED: target {TARGET} is not installed (rustup target add {TARGET})");
        return None;
    }
    let out = root.join("target/probes/stm32f412");
    let s = Command::new(env!("CARGO"))
        .current_dir(root.join("probes/stm32f412"))
        .args(["build", "--release", "--offline", "-j2", "--target", TARGET])
        .env("CARGO_TARGET_DIR", &out)
        .env_remove("RUSTFLAGS")
        .env_remove("CARGO_ENCODED_RUSTFLAGS")
        .output()
        .expect("cargo runs");
    assert!(s.status.success(), "probe build failed:\n{}", String::from_utf8_lossy(&s.stderr));
    Some(std::fs::read(out.join(TARGET).join("release/probe-stm32f412")).expect("probe ELF"))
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
}

/// Answers each byte with its complement.
struct Not(Vec<u8>);
impl SpiDevice for Not {
    fn transfer(&mut self, _: &dyn cortexsim_core::soc::Context, mosi: u8) -> u8 {
        self.0.push(mosi);
        !mosi
    }
}

fn crc(words: &[u32]) -> u32 {
    words.iter().flat_map(|w| w.to_be_bytes()).fold(u32::MAX, |c, b| {
        (0..8).fold(c ^ (b as u32) << 24, |c, _| c << 1 ^ if c >> 31 != 0 { 0x04C1_1DB7 } else { 0 })
    })
}

#[test]
fn the_probe_observes_what_the_manual_says() {
    let Some(elf) = build() else { return };
    let mut m = Mcu::new(&STM32F412RE);
    let sys = m.sys.clone();
    let (soc, hub) = (&sys.p.soc, &sys.p.st);
    hub.hse_hz.set(8_000_000);
    let regs = Rc::new(RefCell::new(Regs { mem: std::array::from_fn(|i| 0x10 + i as u8), ptr: 0, first: false }));
    soc.i2c_devs.borrow_mut()[1].push((0x50, regs.clone()));
    let spi = Rc::new(RefCell::new(Not(Vec::new())));
    soc.spi_devs.borrow_mut()[1] = Some(spi.clone());
    hub.uart_rx.borrow_mut()[1].extend(*b"ping");
    hub.uart_rx.borrow_mut()[2].extend(*b"idle!");
    hub.sig.adc_mv.borrow_mut()[..2].copy_from_slice(&[825, 1650]);
    for (a, d) in segments(&elf) {
        m.load(d, a);
    }
    m.start_at_vector_table(0x0800_0000);
    let r = |m: &Mcu, i: u32| m.mem.read32(0x2000_0000 + 4 * i);
    let run = |m: &mut Mcu, ms: u64| {
        let end = m.cycle_at_ns(m.ns() + ms * 1_000_000);
        let stop = m.run_until(end, &mut |_, _| Ok(None));
        if stop == Stop::Reached || matches!(stop, Stop::ResetRequest(_)) {
            return stop;
        }
        panic!("{stop:x?}, R = {:x?}", (0..44).map(|i| r(m, i)).collect::<Vec<_>>())
    };

    // Phase 0 ends in the window watchdog's reset.
    assert_eq!(run(&mut m, 3000), Stop::ResetRequest("WWDG"), "R = {:x?}", (0..44).map(|i| r(&m, i)).collect::<Vec<_>>());
    assert_eq!(r(&m, 0), 0x600D_0001);
    assert_eq!(r(&m, 1), 0, "no wait timed out");
    assert_eq!(r(&m, 4), 0x0E, "power-on: POR, PIN, BOR");
    assert_eq!(r(&m, 2), 4 << 10 | 2 << 2 | 2, "SWS = PLL");
    let near = |v: u32, want: u32, tol: u32| v >= want && v <= want + tol;
    assert!(near(r(&m, 5), 96_000, 40), "1 ms of TIM2 in HCLK cycles: {}", r(&m, 5));
    assert_eq!(r(&m, 6), 0x32, "PB0..2 high/pull-up/pull-down, then PB0 reset");
    assert_eq!(r(&m, 7), 0x011, "GPIO lock: not by one write, then locked with MODER0 = 1");
    assert!(r(&m, 8) < 3, "TIM4 counts TIM3's updates as they happen: {}", r(&m, 8));
    assert_eq!(r(&m, 9), 5, "TIM6 updates");
    assert_eq!((r(&m, 40), r(&m, 41)), (1, 0), "software break: one interrupt, MOE cleared");
    assert_eq!(r(&m, 10), crc(&[0x1234_5678, 0x9ABC_DEF0]));
    assert_eq!(r(&m, 11), 1, "two different random words, no error flag");
    assert_eq!((r(&m, 12), r(&m, 13)), (0x0403_0201, 0x100F_0E0D), "FIFO packing");

    let tx: Vec<u8> = hub.uart_tx.borrow()[1].iter().map(|b| b.byte).collect();
    assert_eq!(tx, b"F412 probe\r\n");
    // 10 bits at 96 MHz / 833.
    let t = hub.uart_tx.borrow()[1][..2].iter().map(|b| b.cycle).collect::<Vec<_>>();
    assert_eq!(t[1] - t[0], 8330);
    assert_eq!(r(&m, 14).to_be_bytes(), *b"ping");
    assert_eq!(r(&m, 15).to_le_bytes(), *b"idle");
    assert_eq!((r(&m, 16), r(&m, 17)), (b'!' as u32, 3), "IDLE after five of eight");

    assert_eq!(regs.borrow().mem[4..6], [0xC1, 0xC2]);
    assert_eq!((r(&m, 18), r(&m, 19)), (0xC2, 0xC1C2));
    assert_eq!(r(&m, 20).to_le_bytes(), [0x13, 0xC1, 0xC2, 0x16]);
    assert_eq!(r(&m, 21), 1 << 10, "AF alone");
    assert_eq!(r(&m, 22), 0x5AC3 << 8 | 2, "SPI bytes, SR idle");
    assert_eq!(r(&m, 23), 0xEDCB, "16-bit frame");
    let echoed: Vec<u8> = (24..28).flat_map(|i| r(&m, i).to_le_bytes()).collect();
    assert_eq!(echoed, (1..=16u8).map(|b| !b).collect::<Vec<_>>());

    assert_eq!(r(&m, 28), 1 << 31, "FLASH_CR locked");
    assert_eq!(r(&m, 29), u32::MAX);
    assert_eq!(r(&m, 30), 1 << 6, "PGPERR");
    assert_eq!(r(&m, 31), 0xCAFE_F00D, "the refused store changed nothing");

    // 0.825 V and 1.65 V at 3.3 V: a quarter and half of 4096; VREFINT 1.21 V.
    assert_eq!(r(&m, 34), 2048 << 16 | 1024);
    assert_eq!(r(&m, 35) & 0xFFFF, 1501);
    assert_eq!(r(&m, 37), 1948);

    assert_eq!(r(&m, 32), 0, "after stop: HSI, HSE and PLL off");
    assert_eq!(r(&m, 33), 1, "one wake-up");
    assert!(r(&m, 38) < 500, "TIM2 stood still in stop: {}", r(&m, 38));
    assert_eq!(r(&m, 36), 0x40, "early wake-up of the window watchdog");

    // PWM as the pins carried it: 1 kHz 25 %, 20 kHz with 1 us dead time.
    let pwm = |port, pin| match hub.pin_wave(port, pin) {
        Wave::Periodic { period_ps, high_ps, .. } => (period_ps / 1000, high_ps / 1000),
        w => panic!("{port}/{pin}: {w:?}"),
    };
    assert_eq!(pwm(0, 6), (1_000_000, 250_000));
    assert_eq!(pwm(0, 8), (50_000, 11_500));
    assert_eq!(pwm(1, 13), (50_000, 36_500));

    // Phase 1: the independent watchdog, 40 counts of LSI/4.
    m.system_reset(1 << 30 | 1 << 26, Some(0x0800_0000));
    let from = m.ns();
    assert_eq!(run(&mut m, 100), Stop::ResetRequest("IWDG"));
    assert!((5_000_000..5_100_000).contains(&(m.ns() - from)), "IWDG after {} ns", m.ns() - from);
    assert_eq!((r(&m, 0), r(&m, 4)), (0x600D_0002, 0x44), "WWDGRSTF, PINRSTF");
    // Phase 2: standby until the wake-up timer, 40 counts of LSI/16.
    m.system_reset(1 << 29 | 1 << 26, Some(0x0800_0000));
    let from = m.ns();
    assert_eq!(run(&mut m, 100), Stop::ResetRequest("STANDBY"));
    assert!((20_000_000..20_300_000).contains(&(m.ns() - from)), "standby for {} ns", m.ns() - from);
    // Phase 3: SBF and WUF.
    m.system_reset(0, Some(0x0800_0000));
    assert_eq!(run(&mut m, 1), Stop::Reached);
    assert_eq!((r(&m, 0), r(&m, 3), r(&m, 39)), (0x600D_0004, 3, 3));
    assert_eq!(sys.strict_errors(), 0);
}
