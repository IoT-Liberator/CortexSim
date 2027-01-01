//! Register-level tests of the STM32F412 models. Expected values are worked
//! out from RM0402 (section in each test), not read back from the models.
//! The core spins in place on the 16 MHz HSI unless a test says otherwise,
//! so one cycle is 62.5 ns and one timer tick.

use super::{I2cDevice, SpiDevice, Wave};
use crate::chip::STM32F412RE;
use crate::cpu::Memory;
use crate::mcu::{LowPower, Mcu, Stop};
use std::cell::RefCell;
use std::ops::{Deref, DerefMut};
use std::rc::Rc;

const RCC: u32 = 0x4002_3800;
const PWR: u32 = 0x4000_7000;
const EXTI: u32 = 0x4001_3C00;
const FLASH: u32 = 0x4002_3C00;
const GPIOA: u32 = 0x4002_0000;
const TIM1: u32 = 0x4001_0000;
const TIM2: u32 = 0x4000_0000;
const TIM3: u32 = 0x4000_0400;
const TIM4: u32 = 0x4000_0800;
const TIM6: u32 = 0x4000_1000;
const ADC: u32 = 0x4001_2000;
const DMA1: u32 = 0x4002_6000;
const DMA2: u32 = 0x4002_6400;
const SPI1: u32 = 0x4001_3000;
const I2C1: u32 = 0x4000_5400;
const USART1: u32 = 0x4001_1000;
const RTC: u32 = 0x4000_2800;
const IWDG: u32 = 0x4000_3000;
const WWDG: u32 = 0x4000_2C00;
const CRC: u32 = 0x4002_3000;
const RNG: u32 = 0x5006_0800;
const RAM: u32 = 0x2000_0000;

struct Bench(Mcu);
impl Deref for Bench {
    type Target = Mcu;
    fn deref(&self) -> &Mcu {
        &self.0
    }
}
impl DerefMut for Bench {
    fn deref_mut(&mut self) -> &mut Mcu {
        &mut self.0
    }
}

/// A part running `code` (halfwords at 0x08000008).
fn part(code: &[u16]) -> Bench {
    let mut m = Mcu::new(&STM32F412RE);
    let mut img = Vec::new();
    img.extend(0x2000_1000u32.to_le_bytes());
    img.extend(0x0800_0009u32.to_le_bytes());
    code.iter().for_each(|h| img.extend(h.to_le_bytes()));
    m.load(&img, 0x0800_0000);
    m.start_at_vector_table(0x0800_0000);
    Bench(m)
}

/// `b .` with every peripheral clock on.
fn bench() -> Bench {
    let b = part(&[0xE7FE]);
    b.clocks_on();
    b
}

impl Bench {
    fn clocks_on(&self) {
        for (o, v) in [(0x30, 0x0060_10FF), (0x34, 0xC0), (0x40, 0x17E6_CDFF), (0x44, 0x0117_F933)] {
            self.w(RCC + o, v);
        }
    }
    fn w(&self, a: u32, v: u32) {
        self.sys.p.write(&self.sys, a, 4, v);
    }
    fn r(&self, a: u32) -> u32 {
        self.sys.p.read(&self.sys, a, 4)
    }
    fn run(&mut self, cycles: u64) {
        let until = self.now() + cycles;
        assert_eq!(self.run_until(until, &mut |_, _| Ok(None)), Stop::Reached);
    }
    /// Pending in the NVIC.
    fn pend(&self, irq: i32) -> bool {
        self.sys.p.nvic.borrow().is_pending(irq)
    }
    fn strict(&self) -> usize {
        self.sys.strict_errors()
    }
    /// `f` must be reported in strict mode.
    fn reported(&self, f: impl FnOnce()) {
        let n = self.strict();
        f();
        assert!(self.strict() > n, "not reported");
    }
    /// Pin to alternate function `af`.
    fn af(&self, port: u32, pin: u32, af: u32) {
        let g = GPIOA + port * 0x400;
        let (r, s) = (g + 0x20 + 4 * (pin / 8), 4 * (pin % 8));
        self.w(r, self.r(r) & !(0xF << s) | af << s);
        self.w(g, self.r(g) & !(3 << (2 * pin)) | 2 << (2 * pin));
    }
    fn pin(&self, port: u8, pin: u8, level: bool) {
        self.sys.p.st.drive_pin(&self.sys, port, pin, Some(level));
    }
    fn wave(&self, port: u8, pin: u8) -> Wave {
        self.sys.p.st.pin_wave(port, pin)
    }
    /// Period and high time in cycles of what a pin carries.
    fn pwm(&self, port: u8, pin: u8) -> (u64, u64) {
        match self.wave(port, pin) {
            Wave::Periodic { period_ps, high_ps, .. } => (period_ps / 62_500, high_ps / 62_500),
            w => panic!("steady {w:?}"),
        }
    }
    /// Unlock the flash interface.
    fn unlock(&self) {
        self.w(FLASH + 4, 0x4567_0123);
        self.w(FLASH + 4, 0xCDEF_89AB);
    }
}

// ---- RCC (RM0402 §6.3), clock gates ----

/// PM0214 §4.3.4: ISPR pends a line whatever its peripheral does. A
/// register access that leaves the peripheral's request low must not take
/// that request away.
#[test]
fn a_request_pended_by_software_survives_an_idle_peripheral() {
    let b = bench();
    b.w(0xE000_E200, 1 << 5);
    assert!(b.pend(5));
    b.r(RCC + 0x74);
    b.w(RCC + 0x74, 0x0100_0000);
    b.w(RCC + 0x0C, 0);
    assert!(b.pend(5), "RCC took away a request it never made");
    b.w(0xE000_E280, 1 << 5);
    assert!(!b.pend(5));
}

#[test]
fn rcc_reset_values_and_reserved_bits() {
    let b = part(&[0xE7FE]);
    let want = [
        (0x04, 0x2400_3010), (0x08, 0), (0x0C, 0), (0x30, 0), (0x34, 0), (0x40, 0x400), (0x44, 0x8000),
        (0x50, 0x0061_90FF), (0x54, 0xC0), (0x58, 3), (0x60, 0x17E6_CDFF), (0x64, 0x0117_F933),
        (0x74, 0x0E00_0000), (0x84, 0x2400_3010), (0x8C, 0), (0x90, 0), (0x94, 0),
    ];
    for (o, v) in want {
        assert_eq!(b.r(RCC + o), v, "offset {o:#x}");
    }
    for (o, m) in [(0x30, 0x0060_10FF), (0x34, 0xC0), (0x38, 3), (0x40, 0x17E6_CDFF), (0x44, 0x0117_F933), (0x90, 0xFF)] {
        b.w(RCC + o, !0);
        assert_eq!(b.r(RCC + o), m, "mask of {o:#x}");
    }
    assert_eq!(b.strict(), 0);
}

#[test]
fn an_unclocked_peripheral_does_not_answer_and_is_reported() {
    let b = part(&[0xE7FE]);
    b.reported(|| b.w(TIM2 + 0x2C, 100));
    b.reported(|| assert_eq!(b.r(TIM2 + 0x2C), 0));
    b.w(RCC + 0x40, 1);
    let n = b.strict();
    assert_eq!(b.r(TIM2 + 0x2C), 0xFFFF_FFFF, "the write was lost");
    assert_eq!(b.strict(), n);
}

#[test]
fn the_pll_ready_flag_interrupts_and_clears() {
    let mut b = bench();
    b.w(RCC + 0x0C, 1 << 12); // PLLRDYIE
    b.w(RCC + 0x04, 16 | 192 << 6 | 4 << 24 | 2 << 28);
    b.w(RCC, b.r(RCC) | 1 << 24);
    b.run(100);
    assert!(!b.pend(5));
    b.run(16_000);
    assert!(b.pend(5));
    assert_eq!(b.r(RCC + 0x0C) & 0xFF, 1 << 4);
    b.w(RCC + 0x0C, 1 << 12 | 1 << 20);
    assert_eq!(b.r(RCC + 0x0C), 1 << 12);
    assert!(!b.pend(5));
    // 16 MHz / 16 * 192 / Q=4 for the 48 MHz domain; MCO2 = PLL (/2) / 5.
    assert_eq!(b.sys.p.st.sig.pll48_hz.get(), 48_000_000);
    b.w(RCC + 0x08, 3 << 30 | 7 << 27);
    assert_eq!(b.sys.p.st.sig.mco_hz.get(), [16_000_000, 96_000_000 / 5]);
}

#[test]
fn timpre_raises_the_timer_clock() {
    let mut b = bench();
    b.w(TIM2, 1);
    let rate = |b: &mut Bench| {
        let c = b.r(TIM2 + 0x24);
        b.run(1600);
        b.r(TIM2 + 0x24) - c
    };
    assert_eq!(rate(&mut b), 1600);
    // PCLK1 = HCLK/8: timers at twice that, or four times with TIMPRE.
    b.w(RCC + 0x08, 6 << 10);
    assert_eq!(rate(&mut b), 400);
    b.w(RCC + 0x8C, 1 << 24);
    assert_eq!(rate(&mut b), 800);
}

#[test]
fn clock_security_falls_back_to_the_hsi_and_raises_the_nmi() {
    let mut b = bench();
    b.sys.p.st.hse_hz.set(8_000_000);
    b.w(RCC, b.r(RCC) | 1 << 16);
    b.run(20_000);
    b.w(RCC + 0x08, 1);
    b.run(100);
    assert_eq!(b.r(RCC + 0x08) & 0xC, 4, "on the HSE");
    b.w(RCC, b.r(RCC) | 1 << 19);
    assert!(b.sys.p.f4_fail_hse(&b.sys));
    assert_eq!(b.r(RCC + 0x08) & 0xF, 0, "on the HSI");
    assert_eq!(b.r(RCC) & (3 << 16), 0, "HSE off");
    assert_ne!(b.r(RCC + 0x0C) & (1 << 7), 0, "CSSF");
    let nmi = crate::peripherals::nvic::irq::NMI;
    b.sys.p.service_due(&b.sys, b.now());
    assert!(b.pend(nmi));
    b.sys.p.nvic.borrow_mut().clear_pending(nmi);
    b.sys.p.service_due(&b.sys, b.now());
    assert!(b.pend(nmi), "again while CSSF stands");
    b.w(RCC + 0x0C, 1 << 23);
    b.sys.p.nvic.borrow_mut().clear_pending(nmi);
    b.sys.p.service_due(&b.sys, b.now());
    assert!(!b.pend(nmi));
}

// ---- PWR, stop and standby (§5), IWDG (§20), EXTI (§10) ----

#[test]
fn the_voltage_detector_drives_exti_16() {
    let b = bench();
    b.w(PWR, 1 << 4 | 7 << 5); // PVDE, 2.9 V
    b.w(EXTI + 0x08, 1 << 16);
    assert_eq!(b.r(PWR + 4) & 4, 0);
    b.sys.p.f4.set_vdd(&b.sys, 2800);
    assert_eq!(b.r(PWR + 4) & 4, 4, "PVDO");
    assert_eq!(b.r(EXTI + 0x14), 1 << 16);
    b.w(EXTI + 0x14, 1 << 16);
    b.sys.p.f4.set_vdd(&b.sys, 3300);
    assert_eq!(b.r(EXTI + 0x14), 0, "only the rising edge is selected");
}

/// cpsid i; wfi (or wfe); b .
fn sleeper(hint: u16) -> Bench {
    let b = part(&[0xB672, hint, 0xE7FE]);
    b.clocks_on();
    b.w(0xE000_ED10, 4); // SLEEPDEEP
    b
}

#[test]
fn stop_freezes_the_clocks_and_an_exti_line_wakes_on_the_hsi() {
    let mut b = sleeper(0xBF30);
    b.w(TIM2, 1);
    b.w(EXTI, 1 << 3);
    b.w(EXTI + 8, 1 << 3);
    b.w(0xE000_E100, 1 << 9); // EXTI3
    b.run(1000);
    assert_eq!(b.low_power(), Some(LowPower::Stop));
    b.run(1_000_000);
    b.pin(0, 3, true);
    b.run(10_000);
    assert_eq!(b.low_power(), None);
    // Running: the 2 cycles before WFI, then what follows the 12.9 us
    // wake-up (206 cycles, the timer does not see them as stopped).
    let cnt = b.r(TIM2 + 0x24);
    assert!((9_990..=10_010).contains(&cnt), "TIM2 stood still in stop: {cnt}");
    assert_eq!(b.r(RCC + 0x08) & 0xC, 0);
}

#[test]
fn stop_turns_the_hse_off_and_a_pending_line_refuses_it() {
    let mut b = sleeper(0xBF30);
    b.w(EXTI, 1);
    b.w(EXTI + 0x10, 1); // SWIER
    b.run(1000);
    assert_eq!(b.low_power(), None, "EXTI_PR set: no entry");
    assert!(!b.cpu.sleeping);

    let mut b = sleeper(0xBF30);
    b.sys.p.st.hse_hz.set(8_000_000);
    b.w(RCC, b.r(RCC) | 1 << 16);
    b.w(EXTI, 1);
    b.w(EXTI + 8, 1);
    b.w(0xE000_E100, 1 << 6);
    b.run(1000);
    b.pin(0, 0, true);
    b.run(1000);
    assert_eq!(b.r(RCC) & (1 << 16), 0, "HSEON cleared by stop");
}

#[test]
fn an_event_line_wakes_wfe_without_an_interrupt() {
    for (hint, wakes) in [(0xBF20, true), (0xBF30, false)] {
        let mut b = sleeper(hint);
        b.w(EXTI + 4, 1 << 3); // EMR only
        b.w(EXTI + 8, 1 << 3);
        b.run(1000);
        b.pin(0, 3, true);
        b.run(1000);
        assert_eq!(b.low_power().is_none(), wakes, "{hint:#x}");
        assert!(!b.pend(9));
    }
}

#[test]
fn standby_loses_sram_and_ends_in_a_reset_with_its_flags() {
    let mut b = sleeper(0xBF30);
    b.w(PWR, 1 << 1); // PDDS
    b.w(PWR + 4, 1 << 8); // EWUP1
    b.mem.write8(RAM + 0x100, 0x77);
    b.run(10_000);
    assert_eq!(b.low_power(), Some(LowPower::Standby));
    b.pin(0, 0, true);
    let until = b.now() + 100;
    assert_eq!(b.run_until(until, &mut |_, _| Ok(None)), Stop::ResetRequest("STANDBY"));
    b.system_reset(0, Some(0x0800_0000));
    assert_ne!(b.mem.read8(RAM + 0x100), 0x77);
    b.clocks_on();
    assert_eq!(b.r(PWR + 4) & 3, 3, "SBF, WUF");
    b.w(PWR, 3 << 2); // CWUF, CSBF
    assert_eq!(b.r(PWR + 4) & 3, 0);
}

#[test]
fn the_watchdog_counts_the_lsi_also_in_stop() {
    let mut b = sleeper(0xBF30);
    // 4096 counts of 32 kHz / 4: 512 ms.
    b.w(IWDG, 0xCCCC);
    b.w(IWDG, 0xAAAA);
    b.run(511 * 16_000);
    let until = b.now() + 2 * 16_000;
    assert_eq!(b.run_until(until, &mut |_, _| Ok(None)), Stop::ResetRequest("IWDG"));
}

#[test]
fn swier_stays_until_pr_is_cleared() {
    let b = bench();
    b.w(EXTI, !0);
    assert_eq!(b.r(EXTI), 0x0067_FFFF, "lines 19 and 20 do not exist");
    b.w(EXTI + 0x10, 1 << 5);
    assert_eq!((b.r(EXTI + 0x10), b.r(EXTI + 0x14)), (1 << 5, 1 << 5));
    assert!(b.pend(23));
    b.w(EXTI + 0x14, 1 << 5);
    assert_eq!((b.r(EXTI + 0x10), b.r(EXTI + 0x14)), (0, 0));
}

// ---- GPIO (§7.4) ----

#[test]
fn the_gpio_lock_needs_its_key_sequence() {
    let b = bench();
    let lckr = GPIOA + 0x1C;
    let moder = b.r(GPIOA);
    // A single write with LCKK locks nothing.
    b.w(lckr, 1 << 16 | 1);
    assert_eq!(b.r(lckr) >> 16, 0);
    b.w(GPIOA, moder | 1);
    assert_eq!(b.r(GPIOA) & 3, 1);
    for v in [1 << 16 | 1, 1, 1 << 16 | 1] {
        b.w(lckr, v);
    }
    assert_eq!(b.r(lckr), 1 << 16 | 1);
    b.w(GPIOA, moder | 0b1010);
    assert_eq!(b.r(GPIOA) & 0xF, 0b1001, "PA0 kept, PA1 changed");
    b.w(GPIOA + 0x20, 0x77);
    assert_eq!(b.r(GPIOA + 0x20), 0x70);
}

#[test]
fn an_analog_pin_reads_zero() {
    let b = bench();
    b.pin(0, 1, true);
    assert_eq!(b.r(GPIOA + 0x10) & 2, 2);
    b.w(GPIOA, b.r(GPIOA) | 3 << 2);
    assert_eq!(b.r(GPIOA + 0x10) & 2, 0);
}

// ---- SPI (§26) ----

#[derive(Default)]
struct Echo {
    got: Vec<u8>,
    reply: Vec<u8>,
}
impl SpiDevice for Echo {
    fn transfer(&mut self, _ctx: &dyn crate::soc::Context, mosi: u8) -> u8 {
        self.got.push(mosi);
        if self.reply.is_empty() { 0xFF } else { self.reply.remove(0) }
    }
}
fn echo(b: &Bench, reply: &[u8]) -> Rc<RefCell<Echo>> {
    let d = Rc::new(RefCell::new(Echo { got: vec![], reply: reply.to_vec() }));
    b.sys.p.soc.spi_devs.borrow_mut()[1] = Some(d.clone());
    d
}
/// SPE, SSM, SSI, MSTR at PCLK/2.
const MASTER: u32 = 1 << 6 | 3 << 8 | 1 << 2;

#[test]
fn a_sixteen_bit_spi_frame_carries_both_bytes() {
    let mut b = bench();
    let d = echo(&b, &[0xAB, 0xCD, 0x01, 0x80]);
    b.w(SPI1, MASTER | 1 << 11);
    b.w(SPI1 + 0x0C, 0x1234);
    b.run(31);
    assert_eq!(b.r(SPI1 + 8) & 1, 0, "16 bits take 32 cycles");
    b.run(2);
    assert_eq!(b.r(SPI1 + 0x0C), 0xABCD);
    // LSBFIRST: 0x0001 leaves as 1000 0000 0000 0000.
    b.w(SPI1, 0);
    b.w(SPI1, MASTER | 1 << 11 | 1 << 7);
    b.w(SPI1 + 0x0C, 0x0001);
    b.run(40);
    assert_eq!(d.borrow().got, [0x12, 0x34, 0x80, 0x00]);
    assert_eq!(b.r(SPI1 + 0x0C), 0x0180);
}

#[test]
fn the_spi_overrun_keeps_the_first_frame_and_clears_by_dr_then_sr() {
    let mut b = bench();
    echo(&b, &[1, 2]);
    b.w(SPI1 + 4, 1 << 5); // ERRIE
    b.w(SPI1, MASTER);
    b.w(SPI1 + 0x0C, 0);
    b.run(4);
    b.w(SPI1 + 0x0C, 0);
    b.run(40);
    assert!(b.pend(35));
    assert_eq!(b.r(SPI1 + 8), 0x43, "TXE, RXNE, OVR");
    assert_eq!(b.r(SPI1 + 0x0C), 1);
    b.r(SPI1 + 8);
    assert_eq!(b.r(SPI1 + 8), 2);
}

#[test]
fn the_spi_crc_covers_the_frames_and_is_sent_last() {
    let mut b = bench();
    // CRC-8, polynomial 0x07: check value of "123456789" is 0xF4.
    let msg = b"123456789";
    let mut reply = msg.to_vec();
    reply.push(0xF4);
    let d = echo(&b, &reply);
    b.w(SPI1, MASTER | 1 << 13);
    for (i, c) in msg.iter().enumerate() {
        b.w(SPI1 + 0x0C, *c as u32);
        if i == msg.len() - 1 {
            b.w(SPI1, MASTER | 1 << 13 | 1 << 12);
        }
        b.run(16);
        b.r(SPI1 + 0x0C);
    }
    b.run(40);
    assert_eq!(d.borrow().got.last(), Some(&0xF4));
    assert_eq!(b.r(SPI1 + 0x14), 0xF4);
    assert_eq!(b.r(SPI1 + 8) & (1 << 4), 0, "no CRCERR");
}

#[test]
fn spi_mode_fault_and_unmodelled_modes() {
    let b = bench();
    b.w(SPI1, 1 << 9 | 1 << 2 | 1 << 6); // SSM without SSI
    assert_ne!(b.r(SPI1 + 8) & (1 << 5), 0, "MODF");
    assert_eq!(b.r(SPI1) & (1 << 2 | 1 << 6), 0, "MSTR and SPE cleared");
    b.r(SPI1 + 8);
    b.w(SPI1, 0);
    assert_eq!(b.r(SPI1 + 8) & (1 << 5), 0);
    b.reported(|| b.w(SPI1, 1 << 6)); // slave
    b.reported(|| b.w(SPI1 + 4, 1 << 4)); // TI
    b.reported(|| b.w(SPI1 + 0x1C, 1 << 11)); // I2S
}

#[test]
fn spi_receive_only_clocks_until_it_is_switched_off() {
    let mut b = bench();
    let d = echo(&b, &[7, 8, 9]);
    b.w(SPI1, MASTER | 1 << 10);
    b.run(17);
    assert_eq!(b.r(SPI1 + 0x0C), 7);
    b.run(16);
    assert_eq!(b.r(SPI1 + 0x0C), 8);
    b.w(SPI1, 0);
    b.run(100);
    assert_eq!(d.borrow().got.len(), 2);
}

// ---- USART (§25) ----

#[test]
fn usart_parity_replaces_the_top_bit() {
    let mut b = bench();
    let u = USART1;
    b.w(u + 8, 0x10);
    // Even parity in 8-bit words: seven data bits.
    b.w(u + 0x0C, 1 << 13 | 1 << 10 | 3 << 2);
    b.sys.p.st.uart_rx.borrow_mut()[1].extend([0x41u8, 0x43]);
    b.sys.p.rx_byte(&b.sys, u, 0);
    b.run(161);
    assert_eq!(b.r(u + 4), 0x41);
    b.run(161);
    assert_eq!(b.r(u + 4), 0xC3, "three ones: parity 1");
    b.w(u + 4, 0xC3);
    b.run(200);
    assert_eq!(b.sys.p.st.uart_tx.borrow()[1][0].byte, 0x43);
    assert_eq!(b.strict(), 0);
}

// ---- I2C (§24) ----

struct Eeprom {
    next: u8,
    sent: Rc<RefCell<Vec<u8>>>,
}
impl I2cDevice for Eeprom {
    fn start(&mut self, _: &dyn crate::soc::Context, _read: bool) -> bool {
        true
    }
    fn write(&mut self, _: &dyn crate::soc::Context, b: u8) -> bool {
        self.sent.borrow_mut().push(b);
        true
    }
    fn read(&mut self, _: &dyn crate::soc::Context) -> u8 {
        self.next += 1;
        self.sent.borrow_mut().push(self.next);
        self.next
    }
}
/// I2C1 at 100 kHz with a target at 0x50, addressed for reading, ADDR up.
fn reading(cr2: u32) -> (Bench, Rc<RefCell<Vec<u8>>>) {
    let mut b = bench();
    let sent = Rc::new(RefCell::new(vec![]));
    b.sys.p.soc.i2c_devs.borrow_mut()[1].push((0x50, Rc::new(RefCell::new(Eeprom { next: 0, sent: sent.clone() }))));
    b.w(I2C1 + 4, 16 | cr2);
    b.w(I2C1 + 0x1C, 80);
    b.w(I2C1 + 0x20, 17);
    b.w(I2C1, 1 | 1 << 10);
    b.w(I2C1, 1 | 1 << 10 | 1 << 8);
    b.run(400);
    assert_eq!(b.r(I2C1 + 0x14) & 1, 1, "SB");
    b.w(I2C1 + 0x10, 0xA1);
    b.run(9 * 160 + 10);
    assert_eq!(b.r(I2C1 + 0x14) & 2, 2, "ADDR");
    (b, sent)
}
/// 9 bits at 160 cycles.
const I2C_BYTE: u64 = 9 * 160;

#[test]
fn i2c_two_byte_read_with_pos_acknowledges_the_first() {
    // §24.3.3: ACK low and POS high before ADDR is cleared; BTF then means
    // byte 1 in DR and byte 2 in the shift register.
    for late in [false, true] {
        let (mut b, sent) = reading(0);
        if late {
            // ACK cleared right after ADDR.
            b.w(I2C1, 1 | 1 << 11 | 1 << 10);
            b.r(I2C1 + 0x18);
            b.w(I2C1, 1 | 1 << 11);
        } else {
            b.w(I2C1, 1 | 1 << 11);
            b.r(I2C1 + 0x18);
        }
        b.run(10 * I2C_BYTE);
        assert_eq!(b.r(I2C1 + 0x14) & 0x44, 0x44, "RXNE and BTF");
        b.w(I2C1, 1 | 1 << 11 | 1 << 9);
        assert_eq!((b.r(I2C1 + 0x10), b.r(I2C1 + 0x10)), (1, 2));
        b.run(5 * I2C_BYTE);
        assert_eq!(*sent.borrow(), [1, 2], "nothing clocked after the NACK");
        assert_eq!(b.r(I2C1 + 0x18) & 3, 0, "bus released");
    }
}

#[test]
fn i2c_stretched_receive_loses_nothing() {
    let (mut b, sent) = reading(0);
    b.r(I2C1 + 0x18);
    b.run(10 * I2C_BYTE);
    assert_eq!(b.r(I2C1 + 0x14) & 0x44, 0x44);
    assert_eq!(sent.borrow().len(), 2, "stretched");
    // N-2 handling: ACK low, read one, wait for BTF, STOP, read two.
    b.w(I2C1, 1);
    assert_eq!(b.r(I2C1 + 0x10), 1);
    b.run(2 * I2C_BYTE);
    b.w(I2C1, 1 | 1 << 9);
    assert_eq!((b.r(I2C1 + 0x10), b.r(I2C1 + 0x10)), (2, 3));
    b.run(5 * I2C_BYTE);
    assert_eq!(*sent.borrow(), [1, 2, 3]);
}

#[test]
fn i2c_dma_reads_and_last_nacks_the_final_byte() {
    // DMAEN, LAST; I2C1_RX is DMA1 stream 0 channel 1.
    let (mut b, sent) = reading(1 << 11 | 1 << 12);
    let s0 = DMA1 + 0x10;
    b.w(s0 + 4, 4);
    b.w(s0 + 8, I2C1 + 0x10);
    b.w(s0 + 0x0C, RAM + 0x200);
    b.w(s0, 1 << 25 | 1 << 10 | 1);
    b.r(I2C1 + 0x18);
    b.run(10 * I2C_BYTE);
    assert_eq!(b.mem.read32(RAM + 0x200), 0x0403_0201);
    assert_eq!(sent.borrow().len(), 4, "ACK is still set; LAST ended it");
}

// ---- FLASH (§3) ----

#[test]
fn flash_programming_errors_change_nothing() {
    let mut b = bench();
    let a = 0x0800_C000;
    b.unlock();
    let sr = |b: &Bench| {
        let v = b.r(FLASH + 0x0C);
        b.w(FLASH + 0x0C, 0x1F3);
        v & 0x1F3
    };
    b.w(FLASH + 0x10, 1 | 2 << 8); // PG, x32
    b.mem.write16(a, 0x1234);
    assert_eq!(sr(&b), 1 << 6, "PGPERR: size does not match PSIZE");
    b.mem.write32(a, 0x1234_5678);
    assert_ne!(b.r(FLASH + 0x0C) & (1 << 16), 0, "BSY");
    b.run(1000);
    assert_eq!(sr(&b), 0, "EOP only with EOPIE");
    assert_eq!(b.mem.read32(a), 0x1234_5678);
    b.mem.write32(a, 0xFFFF_0000);
    b.run(1000);
    assert_eq!(b.mem.read32(a), 0x1234_0000, "ones cannot be programmed back");
    b.w(FLASH + 0x10, 1 << 25); // PG clear, ERRIE
}

#[test]
fn sub_word_gpio_writes_reach_their_byte_lanes() {
    let b = bench();
    let set = |a: u32, size: u8, v: u32| b.sys.p.write(&b.sys, a, size, v);
    b.w(GPIOA + 0x18, 0x00F0);
    set(GPIOA + 0x1A, 2, 0x0010); // BR4 as a halfword at BSRR+2
    assert_eq!(b.r(GPIOA + 0x14), 0x00E0);
    set(GPIOA + 0x1A, 1, 0x20); // BR5 as a byte
    assert_eq!(b.r(GPIOA + 0x14), 0x00C0);
    set(GPIOA + 0x19, 1, 0x01); // BS8
    assert_eq!(b.r(GPIOA + 0x14), 0x01C0);
    set(GPIOA + 0x15, 1, 0x80); // ODR high byte
    assert_eq!(b.r(GPIOA + 0x14), 0x80C0);
}

#[test]
fn flash_protection_erase_and_option_bytes() {
    let mut b = bench();
    b.w(FLASH + 0x10, 1);
    assert_eq!(b.r(FLASH + 0x10), 1 << 31, "locked: nothing taken");
    let opt = b.r(FLASH + 0x14);
    b.w(FLASH + 0x14, 0);
    assert_eq!(b.r(FLASH + 0x14), opt, "OPTLOCK");
    b.unlock();
    b.w(FLASH + 8, 0x0819_2A3B);
    b.w(FLASH + 8, 0x4C5D_6E7F);
    // Protect sector 3 (0x0800C000) and select the hardware watchdog.
    let opt = b.r(FLASH + 0x14) & !(1 << 19 | 1 << 5);
    b.w(FLASH + 0x14, opt);
    b.w(FLASH + 0x14, opt | 2);
    assert_ne!(b.r(FLASH + 0x0C) & (1 << 16), 0);
    b.run(17_000_000);
    assert_eq!(b.r(FLASH + 0x14) & 2, 0);
    b.w(FLASH + 0x10, 1 | 2 << 8 | 1 << 24 | 1 << 25);
    b.mem.write32(0x0800_C000, 0);
    assert_eq!(b.mem.read32(0x0800_C000), 0xFFFF_FFFF);
    assert_eq!(b.r(FLASH + 0x0C), 1 << 4 | 1 << 1, "WRPERR, OPERR with ERRIE");
    assert!(b.pend(4));
    b.w(FLASH + 0x0C, 0x1F3);
    assert!(!b.pend(4));
    b.mem.write32(0x0800_8000, 0);
    b.run(1000);
    assert_eq!(b.r(FLASH + 0x0C), 1, "EOP");
    // Sector 3 cannot be erased, sector 12 does not exist.
    for s in [3, 12] {
        b.w(FLASH + 0x0C, 0x1F3);
        b.w(FLASH + 0x10, 2 | s << 3 | 1 << 16);
        assert_eq!(b.r(FLASH + 0x0C), 1 << 4, "sector {s}");
    }
    // WDG_SW = 0: the watchdog runs after the next system reset.
    b.system_reset(0, Some(0x0800_0000));
    let until = b.now() + 520 * 16_000;
    assert_eq!(b.run_until(until, &mut |_, _| Ok(None)), Stop::ResetRequest("IWDG"));
}

#[test]
fn a_store_without_pg_is_a_sequence_error() {
    let mut b = bench();
    b.unlock();
    b.stop_on_strict = false;
    let n = b.strict();
    b.mem.write32(0x0800_C000, 0);
    assert!(b.strict() > n);
    assert_eq!(b.r(FLASH + 0x0C), 1 << 7, "PGSERR");
}

#[test]
fn mass_erase_clears_everything() {
    let mut b = bench();
    b.unlock();
    b.w(FLASH + 0x10, 4 | 2 << 8);
    b.w(FLASH + 0x10, 4 | 2 << 8 | 1 << 16);
    b.sys.p.service_due(&b.sys, b.now());
    assert_ne!(b.r(FLASH + 0x0C) & (1 << 16), 0);
    let reqs = b.sys.p.st.flash_erase_req.borrow().clone();
    assert_eq!((reqs[0].0, reqs[0].1), (0x0800_0000, 0x8_0000));
    assert_eq!(reqs[0].3 - reqs[0].2, 8 * 16_000_000, "8 s with x32");
    let _ = &mut b;
}

// ---- RTC (§22) ----

/// RTC on the LSI, registers unlocked.
fn rtc() -> Bench {
    let b = bench();
    b.w(PWR, 1 << 8);
    b.w(RCC + 0x74, 1);
    b.w(RCC + 0x70, 2 << 8 | 1 << 15);
    b.w(RTC + 0x24, 0xCA);
    b.w(RTC + 0x24, 0x53);
    b
}

#[test]
fn the_wake_up_timer_divides_as_wucksel_says() {
    // WUCKSEL 0..3: RTCCLK / 16, 8, 4, 2; at 32 kHz and WUTR = 99.
    for (sel, ms) in [(0, 50), (1, 25), (2, 12), (3, 6)] {
        let mut b = rtc();
        b.w(EXTI, 1 << 22);
        b.w(EXTI + 8, 1 << 22);
        b.w(RTC + 0x14, 99);
        b.w(RTC + 8, sel | 1 << 10 | 1 << 14);
        b.run((ms - 1) * 16_000);
        assert_eq!(b.r(RTC + 0x0C) & (1 << 10), 0, "WUCKSEL {sel}: early");
        assert!(!b.pend(3));
        b.run(2 * 16_000);
        assert_ne!(b.r(RTC + 0x0C) & (1 << 10), 0, "WUCKSEL {sel}: late");
        assert!(b.pend(3));
    }
}

#[test]
fn the_wake_up_line_needs_its_interrupt_enable() {
    let mut b = rtc();
    b.w(EXTI, 1 << 22);
    b.w(EXTI + 8, 1 << 22);
    b.w(RTC + 0x14, 0);
    b.w(RTC + 8, 3 | 1 << 10);
    b.run(16_000);
    assert_ne!(b.r(RTC + 0x0C) & (1 << 10), 0);
    assert!(!b.pend(3), "WUTIE clear");
}

#[test]
fn rtc_clock_stop_preserves_alarm_b_without_counting_stopped_time() {
    let mut b = rtc();
    b.w(RTC + 0x0C, 1 << 7);
    b.run(2_000);
    // 32 kHz / 10 gives a 5,000-cycle SSR tick at 16 MHz.
    b.w(RTC + 0x10, 9 << 16 | 7);
    b.w(RTC + 0x20, 0x8080_8080);
    b.w(RTC + 0x48, 15 << 24);
    b.w(RTC + 8, 1 << 9);
    b.w(RTC + 0x0C, 0);
    b.run(10_000);
    b.w(RCC + 0x70, 2 << 8);
    b.run(80_000);
    b.w(RCC + 0x70, 2 << 8 | 1 << 15);
    b.run(34_999);
    assert_eq!(b.r(RTC + 0x0C) & (1 << 9), 0);
    b.run(1);
    assert_ne!(b.r(RTC + 0x0C) & (1 << 9), 0);
}

#[test]
fn the_rtc_unlock_sequence_works_from_any_state() {
    let b = rtc();
    b.w(RTC + 0x24, 0xCA);
    b.w(RTC + 0x24, 0x53);
    b.w(RTC + 0x14, 5);
    assert_eq!(b.r(RTC + 0x14), 5);
    b.w(RTC + 0x24, 0xFF);
    b.w(RTC + 0x14, 6);
    assert_eq!(b.r(RTC + 0x14), 5, "a wrong key protects");
}

#[test]
fn reading_ssr_locks_the_time_until_the_date_is_read() {
    let mut b = rtc();
    b.w(RTC + 0x0C, 1 << 7);
    b.run(2000);
    b.w(RTC + 0x10, 124 << 16 | 255);
    b.w(RTC, 0x0023_5958);
    b.w(RTC + 4, 0x0024_5231);
    b.w(RTC + 0x0C, 0);
    b.r(RTC + 0x28);
    b.run(48_000_000);
    assert_eq!(b.r(RTC), 0x0023_5958, "locked by SSR");
    assert_eq!(b.r(RTC + 4), 0x0024_5231);
    // A read of TR locks the date only.
    assert_eq!(b.r(RTC), 0x0000_0001);
    b.run(16_000_000);
    assert_eq!(b.r(RTC), 0x0000_0002);
    assert_eq!(b.r(RTC + 4), 0x0025_6101, "Wednesday, 1 January");
}

// ---- CRC (§4), WWDG (§21), RNG (§15) ----

#[test]
fn the_crc_unit_matches_the_published_polynomial() {
    let b = bench();
    b.w(CRC, 0);
    assert_eq!(b.r(CRC), 0xC704_DD7B, "CRC-32/MPEG-2 of four zero bytes");
    b.w(CRC + 4, 0x1AB);
    b.w(CRC + 8, 1);
    assert_eq!((b.r(CRC), b.r(CRC + 4)), (0xFFFF_FFFF, 0xAB), "RESET leaves IDR");
    b.reported(|| b.sys.p.write(&b.sys, CRC, 1, 1));
}

#[test]
fn the_window_watchdog_times_out_and_watches_the_window() {
    // T = 0x7F: 64 ticks of 4096 cycles to 0x3F; EWI one tick before.
    let mut b = bench();
    b.w(WWDG + 4, 0x7F | 1 << 9);
    b.w(WWDG, 0xFF);
    b.run(63 * 4096 - 10);
    assert!(!b.pend(0));
    b.run(20);
    assert!(b.pend(0), "early wake-up at 0x40");
    assert_eq!(b.r(WWDG), 0xC0);
    let until = b.now() + 4096;
    assert_eq!(b.run_until(until, &mut |_, _| Ok(None)), Stop::ResetRequest("WWDG"));
    // Refresh while the counter is above the window.
    let mut b = bench();
    b.w(WWDG + 4, 0x50);
    b.w(WWDG, 0xFF);
    b.run(4096);
    b.w(WWDG, 0xFF);
    let until = b.now() + 10;
    assert_eq!(b.run_until(until, &mut |_, _| Ok(None)), Stop::ResetRequest("WWDG"));
    // Below it: fine.
    let mut b = bench();
    b.w(WWDG + 4, 0x50);
    b.w(WWDG, 0xFF);
    b.run(50 * 4096);
    b.w(WWDG, 0xFF);
    b.run(4096);
}

#[test]
fn the_random_source_is_repeatable_and_needs_its_clock() {
    let words = |seed: u64| {
        let mut b = bench();
        b.sys.p.st.sig.rng_seed.set(seed);
        b.w(RCC + 4, 16 | 192 << 6 | 4 << 24 | 2 << 28);
        b.w(RCC, b.r(RCC) | 1 << 24);
        b.run(16_000);
        b.w(RNG, 1 << 2 | 1 << 3);
        assert_eq!(b.r(RNG + 8), 0, "not ready: 0");
        b.run(100);
        assert!(b.pend(80));
        assert_eq!(b.r(RNG + 4), 1);
        let a = b.r(RNG + 8);
        assert_eq!(b.r(RNG + 4), 0, "DR read clears DRDY");
        b.run(100);
        (a, b.r(RNG + 8))
    };
    assert_eq!(words(1), words(1));
    assert_ne!(words(1), words(2));
    let mut b = bench();
    b.w(RNG, 1 << 2);
    b.run(100);
    assert_eq!(b.r(RNG + 4), 1 << 5 | 1 << 1, "CEIS and CECS without the 48 MHz clock");
}

// ---- ADC (§13): PCLK2/2 = 8 MHz, so one ADC clock is two cycles ----

/// ADC on, channel i at 100*(i+1) mV with VREF 4096 mV (1 mV per step).
fn adc(cr1: u32, cr2: u32) -> Bench {
    let b = bench();
    b.sys.p.st.sig.vref_mv.set(4096);
    for i in 0..16 {
        b.sys.p.st.sig.adc_mv.borrow_mut()[i] = 100 * (i as u32 + 1);
    }
    b.w(ADC + 4, cr1);
    b.w(ADC + 8, cr2 | 1);
    b
}
const SWSTART: u32 = 1 << 30;
const EOCS: u32 = 1 << 10;
/// 3 + 12 ADC clocks.
const CONV: u64 = 30;

#[test]
fn an_adc_conversion_takes_sampling_plus_twelve_clocks() {
    for (smp, clocks) in [(0, 15), (1, 27), (2, 40), (7, 492)] {
        let mut b = adc(1 << 5, 0);
        b.w(ADC + 0x10, smp << 9);
        b.w(ADC + 0x34, 3);
        b.w(ADC + 8, 1 | SWSTART);
        assert_eq!(b.r(ADC) & 0x10, 0x10, "STRT");
        b.run(2 * clocks - 1);
        assert_eq!(b.r(ADC) & 2, 0, "SMP {smp}");
        b.run(1);
        assert_eq!(b.r(ADC) & 2, 2, "SMP {smp}");
        assert!(b.pend(18));
        assert_eq!(b.r(ADC + 0x4C), 400);
        assert_eq!(b.r(ADC) & 2, 0, "DR read clears EOC");
    }
}

#[test]
fn adc_resolution_alignment_and_internal_channels() {
    let one = |cr1: u32, cr2: u32, ch: u32| {
        let mut b = adc(cr1, cr2);
        b.w(ADC + 0x304, 1 << 23);
        b.w(ADC + 0x34, ch);
        b.w(ADC + 8, cr2 | 1 | SWSTART);
        b.run(CONV);
        b.r(ADC + 0x4C)
    };
    assert_eq!(one(0, 0, 9), 1000);
    assert_eq!(one(0, 1 << 11, 9), 1000 << 4);
    assert_eq!(one(1 << 24, 0, 9), 250);
    assert_eq!(one(3 << 24, 1 << 11, 9), (1000 >> 6) << 2);
    assert_eq!(one(0, 0, 17), 1210);
    assert_eq!(one(0, 0, 18), 760, "25 deg C");
    let mut b = adc(0, 0);
    b.w(ADC + 0x304, 3 << 22);
    b.w(ADC + 0x34, 18);
    b.w(ADC + 8, 1 | SWSTART);
    b.run(CONV);
    assert_eq!(b.r(ADC + 0x4C), 825, "VBAT/4 wins");
}

#[test]
fn an_adc_scan_through_circular_dma_with_dds() {
    let mut b = adc(1 << 8, 0);
    // ADC1 is DMA2 stream 0 channel 0; halfwords.
    let s0 = DMA2 + 0x10;
    b.w(s0 + 4, 3);
    b.w(s0 + 8, ADC + 0x4C);
    b.w(s0 + 0x0C, RAM + 0x200);
    b.w(s0, 1 << 13 | 1 << 11 | 1 << 10 | 1 << 8 | 1);
    b.w(ADC + 0x2C, 2 << 20);
    b.w(ADC + 0x34, 5 | 1 << 5 | 7 << 10);
    // CONT, DMA, DDS.
    b.w(ADC + 8, 1 | 2 | 3 << 8 | SWSTART);
    b.run(9 * CONV + 5);
    let got: Vec<u16> = (0..3).map(|i| b.mem.read16(RAM + 0x200 + 2 * i)).collect();
    assert_eq!(got, [600, 200, 800]);
    assert_eq!(b.r(ADC) & 0x20, 0, "no overrun");
    // Without DDS the requests end with the buffer and the ADC overruns.
    let mut b = adc(1 << 8, 0);
    b.w(s0 + 4, 3);
    b.w(s0 + 8, ADC + 0x4C);
    b.w(s0 + 0x0C, RAM + 0x200);
    b.w(s0, 1 << 13 | 1 << 11 | 1 << 10 | 1 << 8 | 1);
    b.w(ADC + 0x2C, 2 << 20);
    b.w(ADC + 0x34, 5 | 1 << 5 | 7 << 10);
    b.w(ADC + 8, 1 | 2 | 1 << 8 | SWSTART);
    b.run(9 * CONV + 5);
    assert_eq!(b.r(s0 + 4), 3, "nothing more was moved");
}

#[test]
fn adc_eocs_and_overrun() {
    // EOCS = 0: EOC once per sequence, no overrun detection without DMA.
    let mut b = adc(1 << 8, 0);
    b.w(ADC + 0x2C, 1 << 20);
    b.w(ADC + 8, 1 | SWSTART);
    b.run(CONV);
    assert_eq!(b.r(ADC) & 2, 0);
    b.run(CONV);
    assert_eq!(b.r(ADC) & 0x22, 2);
    // EOCS = 1: the second conversion overruns; DR keeps the first and the
    // group stops until OVR is cleared.
    let mut b = adc(1 << 8 | 1 << 26, EOCS);
    b.w(ADC + 0x2C, 1 << 20);
    b.w(ADC + 0x34, 2 | 3 << 5);
    b.w(ADC + 8, 1 | EOCS | SWSTART);
    b.run(2 * CONV);
    assert_eq!(b.r(ADC) & 0x22, 0x22);
    assert!(b.pend(18));
    assert_eq!(b.r(ADC + 0x4C), 300);
    b.w(ADC + 8, 1 | EOCS | SWSTART);
    b.run(CONV);
    assert_eq!(b.r(ADC) & 2, 0, "ignored while OVR stands");
    b.w(ADC, !0x20);
    b.w(ADC + 8, 1 | EOCS | SWSTART);
    b.run(CONV);
    assert_eq!(b.r(ADC) & 2, 2);
}

#[test]
fn injected_conversions_interrupt_the_regular_group() {
    let mut b = adc(1 << 8 | 1 << 7, 0);
    b.w(ADC + 0x34, 4);
    // JL = 1: JSQ3 then JSQ4.
    b.w(ADC + 0x38, 1 << 20 | 6 << 10 | 8 << 15);
    b.w(ADC + 0x18, 50); // JOFR2
    b.w(ADC + 8, 1 | SWSTART);
    b.run(CONV / 2);
    b.w(ADC + 8, 1 | 1 << 22);
    b.run(2 * CONV);
    assert_eq!(b.r(ADC) & 6, 4, "JEOC first");
    assert!(b.pend(18));
    assert_eq!((b.r(ADC + 0x3C), b.r(ADC + 0x40)), (700, 850));
    b.run(CONV);
    assert_eq!(b.r(ADC) & 2, 2, "the regular conversion was repeated");
    assert_eq!(b.r(ADC + 0x4C), 500);
    // A result below the offset is negative.
    b.w(ADC + 0x14, 1000);
    b.w(ADC + 8, 1 | 1 << 22);
    b.run(2 * CONV);
    assert_eq!(b.r(ADC + 0x3C), 0xFFFF & -300i32 as u32);
}

#[test]
fn the_analog_watchdog_flags_values_outside_its_window() {
    for (ch, hit) in [(2, false), (4, true), (0, true)] {
        let mut b = adc(1 << 23 | 1 << 6, 0);
        b.w(ADC + 0x24, 400);
        b.w(ADC + 0x28, 200);
        b.w(ADC + 0x34, ch);
        b.w(ADC + 8, 1 | SWSTART);
        b.run(CONV);
        assert_eq!(b.r(ADC) & 1 != 0, hit, "channel {ch}");
        assert_eq!(b.pend(18), hit);
    }
}

#[test]
fn a_timer_trgo_and_an_exti_line_trigger_the_adc() {
    // EXTSEL 8: TIM3_TRGO, rising edge; TRGO = update.
    let mut b = adc(0, 8 << 24 | 1 << 28 | EOCS);
    b.w(TIM3 + 0x2C, 999);
    b.w(TIM3 + 4, 2 << 4);
    b.w(TIM3, 1);
    b.run(990);
    assert_eq!(b.r(ADC) & 0x10, 0);
    b.run(50);
    assert_eq!(b.r(ADC) & 0x12, 0x12);
    // EXTSEL 15: EXTI line 11.
    let mut b = adc(0, 15 << 24 | 1 << 28);
    b.w(EXTI + 4, 1 << 11);
    b.w(EXTI + 8, 1 << 11);
    b.pin(0, 11, true);
    b.run(CONV + 5);
    assert_eq!(b.r(ADC) & 2, 2);
}

#[test]
fn discontinuous_mode_converts_subgroups() {
    // DISCNUM = 1: two channels per trigger, three in the sequence.
    let mut b = adc(1 << 8 | 1 << 11 | 1 << 13, EOCS);
    b.w(ADC + 0x2C, 2 << 20);
    b.w(ADC + 0x34, 1 | 2 << 5 | 3 << 10);
    let mut got = vec![];
    for n in [2, 1, 2] {
        b.w(ADC + 8, 1 | EOCS | SWSTART);
        for _ in 0..3 {
            b.run(CONV);
            if b.r(ADC) & 2 != 0 {
                got.push(b.r(ADC + 0x4C));
            }
        }
        got.push(n);
    }
    assert_eq!(got, [200, 300, 2, 400, 1, 200, 300, 2]);
}

// ---- Timers (§16-§19) ----

#[test]
fn input_capture_measures_a_period_and_a_pulse() {
    // PWM input mode (§17.3.6): TI1 on PA15... TIM2_CH1 is PA5 AF1. CH1
    // rising, CH2 falling on TI1, counter reset by TI1FP1.
    let mut b = bench();
    b.pin(0, 5, false);
    b.af(0, 5, 1);
    b.w(TIM2 + 0x18, 1 | 2 << 8);
    b.w(TIM2 + 0x20, 1 | 1 << 4 | 1 << 5);
    b.w(TIM2 + 8, 5 << 4 | 4);
    b.w(TIM2 + 0x0C, 1 << 1);
    b.w(TIM2, 1);
    for _ in 0..3 {
        b.pin(0, 5, true);
        b.run(300);
        b.pin(0, 5, false);
        b.run(700);
    }
    b.pin(0, 5, true);
    b.run(5);
    assert!(b.pend(28));
    assert_ne!(b.r(TIM2 + 0x10) & (1 << 9), 0, "CC1OF: earlier captures were not read");
    let (t, high) = (b.r(TIM2 + 0x34), b.r(TIM2 + 0x38));
    assert!((998..=1000).contains(&t), "period {t}");
    assert!((298..=300).contains(&high), "high time {high}");
    assert_eq!(b.r(TIM2 + 0x10) & 2, 0, "reading CCR1 cleared CC1IF");
}

#[test]
fn the_encoder_mode_counts_both_ways() {
    // TIM3 CH1 PA6, CH2 PA7 (AF2), SMS = 3: every edge.
    let mut b = bench();
    for p in [6, 7] {
        b.pin(0, p, false);
        b.af(0, p as u32, 2);
    }
    b.w(TIM3 + 0x18, 1 | 1 << 8);
    b.w(TIM3 + 8, 3);
    b.w(TIM3, 1);
    let step = |b: &mut Bench, p: u8, l: bool| {
        b.pin(0, p, l);
        b.run(10);
    };
    for _ in 0..3 {
        for (p, l) in [(6, true), (7, true), (6, false), (7, false)] {
            step(&mut b, p, l);
        }
    }
    assert_eq!(b.r(TIM3 + 0x24), 12);
    assert_eq!(b.r(TIM3) & 0x10, 0);
    for (p, l) in [(7, true), (6, true), (7, false), (6, false)] {
        step(&mut b, p, l);
    }
    assert_eq!(b.r(TIM3 + 0x24), 8);
    assert_ne!(b.r(TIM3) & 0x10, 0, "DIR: down");
}

#[test]
fn complementary_outputs_with_dead_time_and_break() {
    // CH1 PA8, CH1N PB13, BKIN PB12 (AF1); 1000 ticks, 40 %, dead time 50.
    let mut b = bench();
    b.pin(1, 12, false);
    b.af(0, 8, 1);
    b.af(1, 13, 1);
    b.af(1, 12, 1);
    b.w(TIM1 + 0x2C, 999);
    b.w(TIM1 + 0x34, 400);
    b.w(TIM1 + 0x18, 6 << 4 | 1 << 3);
    b.w(TIM1 + 0x20, 1 | 1 << 2);
    b.w(TIM1 + 0x44, 50 | 1 << 12 | 1 << 13 | 1 << 15);
    b.w(TIM1 + 0x0C, 1 << 7);
    b.w(TIM1 + 0x14, 1);
    b.w(TIM1, 1);
    b.run(3000);
    // Each output switches on 50 ticks after the other went off.
    assert_eq!(b.pwm(0, 8), (1000, 350));
    assert_eq!(b.pwm(1, 13), (1000, 550));
    b.pin(1, 12, true);
    b.run(10);
    assert_eq!(b.wave(0, 8), Wave::Level(false));
    assert_eq!(b.wave(1, 13), Wave::Level(false));
    assert_eq!(b.r(TIM1 + 0x44) & (1 << 15), 0, "MOE cleared");
    assert_ne!(b.r(TIM1 + 0x10) & (1 << 7), 0, "BIF");
    assert!(b.pend(24));
}

#[test]
fn bdtr_lock_level_protects_the_dead_time() {
    let b = bench();
    b.w(TIM1 + 0x44, 1 << 8 | 0x20);
    b.w(TIM1 + 0x44, 0x40 | 1 << 15);
    assert_eq!(b.r(TIM1 + 0x44), 1 << 15 | 1 << 8 | 0x20);
}

#[test]
fn center_aligned_counting_and_the_repetition_counter() {
    let mut b = bench();
    b.w(TIM4 + 0x2C, 100);
    b.w(TIM4, 1 | 1 << 5);
    b.run(150);
    // Up 0..100, then down: after 150 ticks at 50.
    assert_eq!(b.r(TIM4 + 0x24), 50);
    assert_ne!(b.r(TIM4) & 0x10, 0);
    // RCR = 2: an update every third overflow.
    b.w(TIM1 + 0x2C, 99);
    b.w(TIM1 + 0x30, 2);
    b.w(TIM1 + 0x14, 1);
    b.w(TIM1 + 0x10, 0);
    b.w(TIM1, 1);
    b.run(290);
    assert_eq!(b.r(TIM1 + 0x10) & 1, 0);
    b.run(15);
    assert_eq!(b.r(TIM1 + 0x10) & 1, 1);
}

#[test]
fn a_basic_timer_counts_and_interrupts() {
    let mut b = bench();
    b.w(TIM6 + 0x28, 15);
    b.w(TIM6 + 0x2C, 99);
    b.w(TIM6 + 0x14, 1);
    b.w(TIM6 + 0x10, 0);
    b.w(TIM6 + 0x0C, 1);
    b.w(TIM6, 1 | 1 << 3); // OPM
    b.run(1590);
    assert!(!b.pend(54));
    b.run(20);
    assert!(b.pend(54));
    assert_eq!(b.r(TIM6) & 1, 0, "one pulse");
    // Registers it does not have.
    assert_eq!(b.r(TIM6 + 0x18), 0);
    b.reported(|| b.w(TIM6 + 0x34, 5));
}

#[test]
fn a_timer_dma_burst_fills_three_compare_registers() {
    // TIM3_UP is DMA1 stream 2 channel 5. DCR: base CCR1 (0x34/4 = 13), 3
    // transfers.
    let mut b = bench();
    for (i, v) in [11u32, 22, 33].iter().enumerate() {
        b.mem.write16(RAM + 0x300 + 2 * i as u32, *v as u16);
    }
    let s2 = DMA1 + 0x10 + 2 * 0x18;
    b.w(s2 + 4, 3);
    b.w(s2 + 8, TIM3 + 0x4C);
    b.w(s2 + 0x0C, RAM + 0x300);
    b.w(s2, 5 << 25 | 1 << 13 | 1 << 11 | 1 << 10 | 1 << 6 | 1);
    b.w(TIM3 + 0x48, 2 << 8 | 13);
    b.w(TIM3 + 0x2C, 99);
    b.w(TIM3 + 0x0C, 1 << 8);
    b.w(TIM3, 1);
    b.run(110);
    assert_eq!([0x34, 0x38, 0x3C].map(|o| b.r(TIM3 + o)), [11, 22, 33]);
}

// ---- DMA (§9) ----

#[test]
fn the_dma_fifo_packs_bytes_into_words() {
    let mut b = bench();
    for i in 0..16 {
        b.mem.write8(RAM + 0x100 + i, i as u8 + 1);
    }
    let s0 = DMA2 + 0x10;
    b.w(s0 + 4, 16);
    b.w(s0 + 8, RAM + 0x100);
    b.w(s0 + 0x0C, RAM + 0x200);
    assert_eq!(b.r(s0 + 0x14), 0x21, "FCR reset: FIFO empty, half threshold");
    b.w(s0 + 0x14, 1 << 2 | 3);
    // Memory to memory, bytes in, words out, bursts of 4 to memory.
    b.w(s0, 1 << 23 | 2 << 13 | 1 << 10 | 1 << 9 | 2 << 6 | 1);
    b.run(50);
    let got: Vec<u8> = (0..16).map(|i| b.mem.read8(RAM + 0x200 + i)).collect();
    assert_eq!(got, (1..=16).collect::<Vec<u8>>());
    assert_eq!(b.r(DMA2) & 0x3D, 1 << 5 | 1 << 4, "TCIF and HTIF only");
    // A burst that does not fit the threshold is refused: FEIF, EN clear.
    b.w(DMA2 + 8, 0x3D);
    b.w(s0 + 0x14, 1 << 2);
    b.w(s0, 1 << 23 | 2 << 13 | 1 << 10 | 1 << 9 | 2 << 6 | 1);
    assert_eq!((b.r(DMA2) & 1, b.r(s0) & 1), (1, 0));
}

#[test]
fn dma_double_buffer_swaps_and_guards_the_active_buffer() {
    let mut b = bench();
    // SPI1_RX: DMA2 stream 0 channel 3.
    let bytes: Vec<u8> = (1..=6).collect();
    echo(&b, &bytes);
    let s0 = DMA2 + 0x10;
    b.w(s0 + 4, 2);
    b.w(s0 + 8, SPI1 + 0x0C);
    b.w(s0 + 0x0C, RAM + 0x100);
    b.w(s0 + 0x10, RAM + 0x200);
    b.w(s0, 3 << 25 | 1 << 18 | 1 << 10 | 1);
    b.w(SPI1 + 4, 1);
    b.w(SPI1, MASTER);
    for i in 0..3 {
        b.w(SPI1 + 0x0C, 0);
        b.run(20);
        assert_eq!(b.r(s0) >> 19 & 1, u32::from(i >= 1), "CT after {} bytes", i + 1);
    }
    assert_eq!(b.mem.read16(RAM + 0x100), 0x0201);
    assert_eq!(b.mem.read8(RAM + 0x200), 3);
    // Buffer 1 is in use: writing its address is an error that stops the
    // stream; buffer 0 may be changed.
    b.w(s0 + 0x0C, RAM + 0x300);
    assert_eq!(b.r(s0) & 1, 1);
    b.w(s0 + 0x10, RAM + 0x400);
    assert_eq!((b.r(s0) & 1, b.r(DMA2) >> 3 & 1), (0, 1), "TEIF");
}

#[test]
fn a_timer_without_its_clock_stands_still() {
    let mut b = bench();
    b.w(TIM2, 1);
    b.run(100);
    b.w(RCC + 0x40, 0x17E6_CDFE);
    b.run(1000);
    b.w(RCC + 0x40, 0x17E6_CDFF);
    b.run(100);
    assert_eq!(b.r(TIM2 + 0x24), 200);
    // Reset while the clock is off, as drivers do before enabling it.
    b.w(RCC + 0x40, 0x17E6_CDFE);
    b.run(1000);
    b.w(RCC + 0x20, 1);
    b.w(RCC + 0x20, 0);
    b.w(RCC + 0x40, 0x17E6_CDFF);
    b.w(TIM2, 1);
    b.run(100);
    assert_eq!(b.r(TIM2 + 0x24), 100);
}

/// The counter is blocked by an auto-reload value of 0 (RM0402), so a
/// preloaded one has no update to load the next value with.
#[test]
fn an_auto_reload_value_of_zero_blocks_until_an_update_is_asked_for() {
    let mut b = bench();
    b.w(TIM3, 0x81);
    b.w(TIM3 + 0x2C, 0);
    b.w(TIM3 + 0x14, 1);
    b.w(TIM3 + 0x2C, 999);
    b.run(500);
    assert_eq!(b.r(TIM3 + 0x24), 0);
    b.w(TIM3 + 0x14, 1);
    b.run(500);
    assert_ne!(b.r(TIM3 + 0x24), 0);
}

#[test]
fn stop_and_a_system_reset_reach_a_timer_without_its_clock() {
    let mut b = sleeper(0xBF30);
    b.w(TIM2, 1);
    b.w(TIM3 + 0x2C, 1234);
    b.w(RCC + 0x40, 0x17E6_CDFC); // TIM2 and TIM3 off
    b.w(EXTI, 1 << 3);
    b.w(EXTI + 8, 1 << 3);
    b.w(0xE000_E100, 1 << 9);
    b.run(1_000_000);
    b.pin(0, 3, true);
    b.run(10_000);
    b.w(RCC + 0x40, 0x17E6_CDFF);
    b.run(100);
    let cnt = b.r(TIM2 + 0x24);
    assert!((100..=110).contains(&cnt), "neither stop nor the gate counts: {cnt}");
    b.w(RCC + 0x40, 0x17E6_CDFC);
    b.system_reset(1 << 28, Some(0x0800_0000));
    b.w(RCC + 0x40, 0x17E6_CDFF);
    assert_eq!((b.r(TIM2), b.r(TIM2 + 0x24), b.r(TIM3 + 0x2C)), (0, 0, 0xFFFF));
}
