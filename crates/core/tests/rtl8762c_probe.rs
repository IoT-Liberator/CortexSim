//! Builds probes/rtl8762c, starts it as an application image and checks its
//! report. Expected values follow from the DesignWare register model, the
//! Arm manuals and Realtek's public SDK User Guide, not from the models. No
//! silicon has confirmed any of them.

#![cfg(feature = "rtl8762c")]

#[allow(dead_code)]
#[path = "../../../probes/rtl8762c/src/slots.rs"]
mod slots;

use cortexsim_core::chip::RTL8762CMF;
use cortexsim_core::cpu::Memory;
use cortexsim_core::soc::{I2cDevice, SpiDevice};
use cortexsim_core::mcu::{Mcu, Stop};
use cortexsim_core::rtl8762c::image::StartState;
use cortexsim_core::rtl8762c::rom::{RomReturn, RomTable};
use cortexsim_core::rtl8762c::Req;
use std::cell::RefCell;
use std::path::PathBuf;
use std::process::Command;
use std::rc::Rc;

const TARGET: &str = "thumbv7em-none-eabihf";

/// The probe's ELF, or None (with a message) without the target.
fn build() -> Option<Vec<u8>> {
    let has = |lib: std::process::Output| PathBuf::from(String::from_utf8_lossy(&lib.stdout).trim()).is_dir();
    let rustc = std::env::var("RUSTC").unwrap_or_else(|_| "rustc".into());
    if !Command::new(rustc).args(["--print", "target-libdir", "--target", TARGET]).output().is_ok_and(has) {
        eprintln!("SKIPPED: the Rust target {TARGET} is not installed");
        return None;
    }
    let dir = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../probes/rtl8762c");
    let out = dir.join("../../target/probes/rtl8762c");
    let st = Command::new(env!("CARGO"))
        .args(["build", "--release", "--offline", "-j2", "--target", TARGET, "--target-dir"])
        .arg(&out)
        .current_dir(&dir)
        .env_remove("RUSTFLAGS")
        .env_remove("CARGO_ENCODED_RUSTFLAGS")
        .status()
        .expect("cargo");
    assert!(st.success(), "the probe does not build");
    Some(std::fs::read(out.join(TARGET).join("release/probe-rtl8762c")).unwrap())
}

/// The flash image in an ELF: its PT_LOAD segments from `IMAGE` on. (The
/// linker also makes one of the ELF headers, below the flash.)
fn image(elf: &[u8]) -> Vec<u8> {
    let w = |o: usize| u32::from_le_bytes(elf[o..o + 4].try_into().unwrap()) as usize;
    let h = |o: usize| u16::from_le_bytes(elf[o..o + 2].try_into().unwrap()) as usize;
    let (off, size, n) = (w(28), h(42), h(44));
    let mut d = Vec::new();
    for p in (0..n).map(|i| off + i * size) {
        let (kind, at, paddr, len) = (w(p), w(p + 4), w(p + 12), w(p + 16));
        if kind == 1 && len > 0 && paddr >= slots::IMAGE as usize {
            let o = paddr - slots::IMAGE as usize;
            d.resize(d.len().max(o + len), 0);
            d[o..o + len].copy_from_slice(&elf[at..at + len]);
        }
    }
    d
}

/// Reads count up from the register address written first.
struct Regs(u8);
impl I2cDevice for Regs {
    fn start(&mut self, _: &dyn cortexsim_core::soc::Context, _read: bool) -> bool {
        true
    }
    fn write(&mut self, _: &dyn cortexsim_core::soc::Context, b: u8) -> bool {
        self.0 = b;
        true
    }
    fn read(&mut self, _: &dyn cortexsim_core::soc::Context) -> u8 {
        self.0 += 1;
        self.0 - 1
    }
    fn stop(&mut self, _: &dyn cortexsim_core::soc::Context) {}
}

/// Answers the "read ID" command within one selection, else the complement.
#[derive(Default)]
struct FlashChip(Vec<u8>);
impl SpiDevice for FlashChip {
    fn transfer(&mut self, _: &dyn cortexsim_core::soc::Context, b: u8) -> u8 {
        self.0.push(b);
        match (self.0[0], self.0.len()) {
            (0x9F, n @ 2..=4) => [0xC2, 0x20, 0x13][n - 2],
            _ => !b,
        }
    }
    fn select(&mut self, _: &dyn cortexsim_core::soc::Context, on: bool) {
        if !on {
            self.0.clear();
        }
    }
}

/// Run the probe to its end. Returns the machine and a digest of how it got
/// there: instructions, time and every pin change.
fn run(elf: &[u8]) -> (Mcu, String) {
    let mut m = Mcu::new(&RTL8762CMF);
    let h = m.start_rtl_image(&image(elf), slots::IMAGE, &StartState::default()).unwrap();
    assert_eq!((h.image_id, h.integrity_required()), (0x2793, false));
    let sys = m.sys.clone();
    let soc = &sys.p.soc;
    soc.i2c_devs.borrow_mut()[0].push((0x50, Rc::new(RefCell::new(Regs(0)))));
    soc.spi_devs.borrow_mut()[0] = Some(Rc::new(RefCell::new(FlashChip::default())));
    *sys.p.rtl.handshakes.borrow_mut() = vec![(slots::HS_TX as u8, Req::Spi0Tx), (slots::HS_RX as u8, Req::Spi0Rx)];
    // A ROM table as a host would load it, with one stand-in.
    let table = RomTable::parse(&format!("{:#x} example_sum\n", slots::ROM_FN | 1), 0x6_0000).unwrap();
    m.rom.set_names(&table);
    assert!(m.rom.on_name("example_sum", |c| RomReturn::Value((0..5).map(|n| c.arg(n) * 10u32.pow(n)).sum())));

    while m.mem.read32(slots::REPORT) < 2 {
        assert!(m.ns() < 50_000_000, "stuck in step {:#x}", m.mem.read32(slots::REPORT + 4 * slots::STEP));
        let until = m.now() + 400;
        let s = m.run_until(until, &mut |_, _| Ok(None));
        assert_eq!(s, Stop::Reached, "step {}", m.mem.read32(slots::REPORT + 4 * slots::STEP));
        // The wire from the output to the two inputs.
        let l = sys.p.rtl.level(slots::PIN_OUT);
        for n in [slots::PIN_OWN_LINE, slots::PIN_GROUP] {
            if sys.p.rtl.level(n) != l {
                sys.p.rtl.drive(&sys, n, Some(l));
            }
        }
    }
    let pins: Vec<_> = soc.pin_events.borrow().iter().map(|e| (e.cycle, e.pin, e.level)).collect();
    let digest = format!("{} {} {pins:?}", m.stats.executed, m.now());
    (m, digest)
}

#[test]
fn the_probe_measures_what_the_documents_say() {
    let Some(elf) = build() else { return };
    let (m, first) = run(&elf);
    assert_eq!(run(&elf).1, first, "two runs differ");
    let errors = m.sys.strict.errors.borrow();
    assert!(errors.is_empty(), "strict errors: {errors:x?}");

    let get = |s: u32| m.mem.read32(slots::REPORT + 4 * s);
    let is = |s: u32, want: u32, what: &str| assert_eq!(get(s), want, "{what}: {:#x}", get(s));
    let within = |s: u32, lo: u32, hi: u32, what: &str| assert!((lo..=hi).contains(&get(s)), "{what}: {}", get(s));
    is(slots::TIMEOUTS, 0, "waits that timed out");
    is(slots::CPUID, 0x410F_C241, "Cortex-M4 r0p1");
    is(slots::VTOR, slots::IMAGE + 0x400, "vector table behind the header");
    is(slots::FPU, (std::f32::consts::PI * std::f32::consts::PI).to_bits(), "single precision product");
    is(slots::IPR, 0xE0E0_E0E0, "three priority bits");
    is(slots::UNCACHED, 0x0101_0005, "header through the uncached window");
    is(slots::ROM_RESULT, 54321, "five arguments to the ROM stand-in");
    within(slots::SYSTICK_TICKS, 20_000, 20_100, "five SysTick periods");
    is(slots::PIN_EDGES_4, 3, "edges on the line of GPIO 4");
    is(slots::PIN_EDGES_14, 3, "edges on the line of group 2");
    is(slots::PIN_RAW_END, 0, "all acknowledged");
    within(slots::TIM2_TICKS, 40_000, 40_100, "twenty periods of timer 2");
    is(slots::TIM4_IRQS, 4, "timer 4");
    // Timer 5 starts a little after timer 4 and is three times as fast.
    within(slots::TIM5_IRQS, 11, 12, "timer 5 on the same line");
    is(slots::I2C_READ, 0x1011_1213, "I2C registers");
    // TX_EMPTY, ACTIVITY, STOP, START.
    is(slots::I2C_RAW, 0x710, "I2C flags after the read");
    // Two addresses, five bytes and a STOP at 400 kHz, and polling.
    within(slots::I2C_TICKS, (2 * 10 + 5 * 9 + 1) * 100, (2 * 10 + 5 * 9 + 1) * 100 + 600, "I2C time");
    is(slots::I2C_ABORT, 0x750 << 16 | 1, "address not acknowledged");
    is(slots::SPI_ID, 0x00C2_2013, "flash ID");
    within(slots::SPI_TICKS, 4 * 8 * 40, 4 * 8 * 40 + 100, "four frames at 1 MHz");
    is(slots::SPI_SR_END, 6, "SPI idle, FIFOs empty");
    is(slots::DMA_COPY, 16, "words copied");
    is(slots::DMA_IRQS, 2, "GDMA channel 0 interrupts");
    is(slots::DMA_SPI, 8 | 1 << 8, "32 bytes by DMA, not one more");
    is(slots::DMA_RAW, 2, "channel 1 finished, never acknowledged");
}
