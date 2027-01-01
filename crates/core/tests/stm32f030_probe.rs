//! Builds probes/stm32f030 and runs it on the STM32F030C8 with a UART
//! peer, an I2C target, an SPI target and two analog inputs. Expected
//! values follow from RM0360 and the ARMv6-M manual, not from the models.

#![cfg(feature = "stm32f0")]

#[allow(dead_code)]
#[path = "../../../probes/stm32f030/src/slots.rs"]
mod slots;

use cortexsim_core::chip::STM32F030C8;
use cortexsim_core::cpu::Memory;
use cortexsim_core::f0::rcc::CSR_IWDGRSTF;
use cortexsim_core::soc::{I2cDevice, SpiDevice, Wave};
use cortexsim_core::mcu::{Mcu, Stop};
use std::cell::RefCell;
use std::path::PathBuf;
use std::process::Command;
use std::rc::Rc;

const TARGET: &str = "thumbv6m-none-eabi";

/// The probe's ELF, or None (with a message) without the target.
fn build() -> Option<Vec<u8>> {
    let has = |lib: std::process::Output| PathBuf::from(String::from_utf8_lossy(&lib.stdout).trim()).is_dir();
    let rustc = std::env::var("RUSTC").unwrap_or_else(|_| "rustc".into());
    if !Command::new(rustc).args(["--print", "target-libdir", "--target", TARGET]).output().is_ok_and(has) {
        eprintln!("SKIPPED: the Rust target {TARGET} is not installed");
        return None;
    }
    let dir = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../probes/stm32f030");
    let out = dir.join("../../target/probes/stm32f030");
    let st = Command::new(env!("CARGO"))
        .args(["build", "--release", "--offline", "-j2", "--target", TARGET, "--target-dir"])
        .arg(&out)
        .current_dir(&dir)
        .env_remove("RUSTFLAGS")
        .env_remove("CARGO_ENCODED_RUSTFLAGS")
        .status()
        .expect("cargo");
    assert!(st.success(), "the probe does not build");
    Some(std::fs::read(out.join(TARGET).join("release/probe-stm32f030")).unwrap())
}

/// Load the PT_LOAD segments of a 32-bit little-endian ELF.
fn load(m: &mut Mcu, elf: &[u8]) {
    let w = |o: usize| u32::from_le_bytes(elf[o..o + 4].try_into().unwrap()) as usize;
    let h = |o: usize| u16::from_le_bytes(elf[o..o + 2].try_into().unwrap()) as usize;
    let (off, size, n) = (w(28), h(42), h(44));
    for p in (0..n).map(|i| off + i * size) {
        let (kind, at, paddr, len) = (w(p), w(p + 4), w(p + 12), w(p + 16));
        if kind == 1 && len > 0 {
            m.load(&elf[at..at + len], paddr as u32);
        }
    }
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
struct Complement;
impl SpiDevice for Complement {
    fn transfer(&mut self, _: &dyn cortexsim_core::soc::Context, b: u8) -> u8 {
        !b
    }
}

fn crc32_mpeg2(words: &[u32]) -> u32 {
    let mut c = !0u32;
    for w in words {
        c ^= w;
        for _ in 0..32 {
            c = c << 1 ^ if c >> 31 != 0 { 0x04C1_1DB7 } else { 0 };
        }
    }
    c
}

#[test]
fn the_probe_measures_what_the_manual_says() {
    let Some(elf) = build() else { return };
    let mut m = Mcu::new(&STM32F030C8);
    load(&mut m, &elf);
    m.start_at_vector_table(0x0800_0000);
    let sys = m.sys.clone();
    let (soc, hub) = (&sys.p.soc, &sys.p.st);
    soc.i2c_devs.borrow_mut()[1].push((0x50, Rc::new(RefCell::new(Regs(0)))));
    soc.spi_devs.borrow_mut()[1] = Some(Rc::new(RefCell::new(Complement)));
    m.sys.p.f0.adc_in.borrow_mut()[..2].copy_from_slice(&[0x123, 0x456]);

    let mut sent = 0;
    let mut waves = [Wave::Level(false); 3];
    let mut reset = false;
    let get = |m: &Mcu, s: u32| m.mem.read32(slots::REPORT + 4 * s);
    while get(&m, slots::DONE) < 2 {
        assert!(m.ns() < 1_000_000_000, "stuck in step {}", get(&m, slots::STEP));
        let until = m.now() + 2_000;
        match m.run_until(until, &mut |_, _| Ok(None)) {
            Stop::Reached => {}
            Stop::ResetRequest("IWDG") => {
                assert!(!reset, "one watchdog reset");
                reset = true;
                let w = hub.tim_wave.borrow();
                waves = [w[3][0], w[1][0], w[1][4]];
                drop(w);
                assert_eq!(soc.clocks.borrow().current().core_hz, 48_000_000);
                m.system_reset(CSR_IWDGRSTF, Some(0x0800_0000));
            }
            s => panic!("{s:?} in step {}", get(&m, slots::STEP)),
        }
        // Answer each text of eight bytes with four.
        let n = hub.uart_tx.borrow()[1].len();
        if n >= sent + 8 {
            sent = n;
            hub.uart_rx.borrow_mut()[1].extend(*b"ABCD");
            m.sys.p.rx_byte(&m.sys, 0x4001_3800, 0);
        }
    }
    let errors = m.sys.strict.errors.borrow();
    assert!(errors.is_empty(), "strict errors: {errors:x?}");

    let is = |s: u32, want: u32, what: &str| assert_eq!(get(&m, s), want, "{what}: {:#x}", get(&m, s));
    let within = |s: u32, lo: u32, hi: u32, what: &str| {
        assert!((lo..=hi).contains(&get(&m, s)), "{what}: {}", get(&m, s));
    };
    is(slots::DONE, 2, "watchdog reset");
    is(slots::TIMEOUTS, 0, "waits that timed out");
    // DDI 0432 4.3: Cortex-M0 r0p0. RM0360 26.4.4: DEV_ID.
    is(slots::CPUID, 0x410C_C200, "CPUID");
    assert_eq!(get(&m, slots::IDCODE) & 0xFFF, 0x440, "DEV_ID");
    is(slots::FLASH_KB, 64, "flash size");
    is(slots::CFGR_RESET, 0, "RCC_CFGR after reset");
    is(slots::CFGR_PLL, 10 << 18 | 0xA, "PLL x12 from HSI/2, SWS = PLL");
    // RM0360 7.4.10: PORRSTF and V18PWRRSTF after power-on, removed by
    // RMVF; an internal reset also pulls NRST (7.1.1).
    assert_eq!(get(&m, slots::CSR_BOOT) >> 23 & 0x11, 0x11, "power-on flags");
    is(slots::CSR_AFTER, 1 << 29 | 1 << 26, "watchdog flags");
    // DDI 0419: unaligned load and IT are faults; PendSV below SVC.
    is(slots::HARDFAULTS, 2, "HardFaults");
    is(slots::SVCS, 1, "SVC");
    is(slots::PENDSVS, 1, "PendSV");
    is(slots::PENDSV_LATE, 0, "PendSV inside SVC");
    is(slots::REMAP_VECTOR, 1, "vector fetched from remapped SRAM");
    is(slots::GPIO_SET, 1, "PA5 set");
    is(slots::GPIO_CLEARED, 0, "PA5 cleared by BRR");
    is(slots::GPIO_LOCKED, 1 << 16 | 1 << 5, "LCKR");
    is(slots::MODER_AFTER_LOCK, 1, "locked mode");
    within(slots::SYSTICK_US, 4_998, 5_002, "five SysTick periods");
    is(slots::TIM6_UPDATES, 10, "TIM6 updates");
    within(slots::TIM3_CNT_CC, 500, 520, "count just after the compare match");
    is(slots::TIM1_BDTR, 1 << 15 | 48, "TIM1 BDTR");
    // Idle frame and eight frames of ten bits of 417 clocks.
    within(slots::UART_TX_US, 9 * 10 * 417 / 48, 9 * 10 * 417 / 48 + 5, "USART time");
    assert_eq!(get(&m, slots::UART_ISR_IDLE) & 0xFF, 0xD0, "TXE, TC, IDLE");
    is(slots::UART_RX_IRQ, 0x4142_4344, "received by interrupt");
    is(slots::UART_RX_DMA, 0x4443_4241, "received by DMA");
    is(slots::UART_DMA_LEFT, 4, "CNDTR");
    let sent: Vec<u8> = hub.uart_tx.borrow()[1].iter().map(|b| b.byte).collect();
    assert_eq!(sent, b"F030 ok\nF030 ok\n");
    is(slots::I2C_READ, 0x1011, "I2C bytes");
    is(slots::I2C_ISR, 0x21, "STOPF, TXE");
    is(slots::I2C_NACK, 0x31, "NACKF, STOPF, TXE");
    is(slots::SPI_PACKED, 0xDDEE, "two packed frames");
    is(slots::SPI_WORD, 0xCCBB, "16-bit frame");
    is(slots::SPI_DMA, 0xF7F8_F9FA, "SPI by DMA");
    is(slots::SPI_SR_END, 2, "SPI idle, FIFOs empty");
    // 83 clocks of 12 MHz (DS9773, INFERRED).
    within(slots::ADC_CAL_US, 6, 9, "calibration");
    is(slots::ADC_SCAN, 0x0456_0123, "ADC scan");
    assert_eq!(get(&m, slots::ADC_ISR) & 0x1C, 8, "EOS without overrun");
    is(slots::CRC, crc32_mpeg2(&[0x3132_3334, 0x3536_3738]), "CRC");
    is(slots::DMA_COPY, 0x000A_006B, "memory to memory");
    is(slots::DMA_ISR, 7 << 16, "TCIF5, HTIF5, GIF5");
    is(slots::FLASH_LOCKED_CR, 0x80, "FLASH_CR");
    // DS9773 page erase: 20 to 40 ms.
    within(slots::FLASH_ERASE_US, 20_000, 40_000, "page erase");
    is(slots::FLASH_ERASED, 0xFFFF_FFFF, "erased page");
    is(slots::FLASH_SR_OK, 1 << 5, "EOP");
    is(slots::FLASH_SR_BAD, 1 << 2, "PGERR");
    is(slots::FLASH_WORD, 0x1234_BEEF, "programmed word");

    let ps = |cycles: u64| cycles * 1_000_000 / 48;
    let shape = |w: Wave| match w {
        Wave::Periodic { rise_ps, period_ps, high_ps } => (rise_ps, period_ps, high_ps),
        w => panic!("{w:?}"),
    };
    let (_, p, h) = shape(waves[0]);
    assert_eq!((p, h), (ps(1000), ps(250)), "TIM3 CH1: 48 kHz, 25 %");
    let (a, b) = (shape(waves[1]), shape(waves[2]));
    assert_eq!((a.1, a.2, b.1, b.2), (ps(2400), ps(1152), ps(2400), ps(1152)), "TIM1 pair less dead time");
    assert_eq!((b.0 + 2 * a.1 - a.0) % a.1, ps(1200), "CH1N rises half a period later");
}
