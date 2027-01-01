//! TI bq24773, limited to the MCU's register-level interface. TI SLUSC03C
//! §§8.3.9, 8.5.2, 8.6, tables 4, 5 and 14 (10 mΩ shunts, CELL high).
//! https://www.ti.com/lit/ds/symlink/bq24773.pdf
//! The board address and bus are in the robot description.

use crate::{ext_devices::ExtDevice, system::System};

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Limits {
    pub charge_a: f64,
    pub voltage_v: f64,
    /// None when input dynamic power management is disabled.
    pub input_a: Option<f64>,
}

pub struct Charger {
    ticks_per_second: u64,
    regs: [u8; 18],
    pointer: u8,
    addressed: bool,
    tick_offset: u64,
    last_program: u64,
}

impl Charger {
    pub fn new(ticks_per_second: u64) -> Self {
        let mut regs = [0; 18];
        for (i, v) in [
            (0, 0xe14eu16),
            (2, 0x0211),
            (4, 0x4b54),
            (6, 0x8120),
            (8, 0x4140),
            (12, 13504), // MaxChargeVoltage, 3S/4S at power-up
            (16, 0x0080),
        ] {
            regs[i..i + 2].copy_from_slice(&v.to_le_bytes());
        }
        regs[14] = (9216 / 256) as u8;
        regs[15] = (2944 / 64) as u8;
        Self {
            ticks_per_second,
            regs,
            pointer: 0,
            addressed: false,
            tick_offset: 0,
            last_program: 0,
        }
    }
}

impl Charger {
    /// An MCU restart resets its tick counter, not the charger's clock.
    pub fn rebase(&mut self, now: u64, mcu_ticks: u64) {
        self.tick_offset = now.saturating_sub(mcu_ticks);
        self.reset();
    }

    pub fn limits(&self, now: u64) -> Limits {
        let word = |i: usize| u16::from_le_bytes([self.regs[i], self.regs[i + 1]]);
        let option = word(0);
        let timeout = [0, 44, 88, 175][usize::from((option >> 13) & 3)];
        // §8.3.9: suspend charge without erasing the DACs. Disabling
        // the timer or refreshing either set point resumes operation.
        let expired =
            timeout != 0 && now.saturating_sub(self.last_program) >= timeout * self.ticks_per_second;
        let ma = if option & 1 != 0 || expired {
            0
        } else {
            word(10) & 0x1fc0
        };
        Limits {
            charge_a: f64::from(ma) / 1000.,
            voltage_v: f64::from(word(12) & 0x7ff0) / 1000.,
            input_a: (option & 2 != 0).then(|| f64::from(self.regs[15]) * 0.064),
        }
    }
}

impl ExtDevice<(), u8> for Charger {
    fn connect_peripheral(&mut self, peripheral: &str) -> String {
        format!("{peripheral} bq24773")
    }
    fn tx_complete(&self) -> bool {
        true
    }
    fn reset(&mut self) {
        // A START resets the byte phase but preserves the register pointer.
        self.addressed = false;
    }
    fn read(&mut self, _: &System, _: ()) -> u8 {
        let value = self
            .regs
            .get(usize::from(self.pointer))
            .copied()
            .unwrap_or(0);
        self.pointer = self.pointer.wrapping_add(1);
        value
    }
    fn write(&mut self, sys: &System, _: (), byte: u8) {
        if !self.addressed {
            self.addressed = true;
            self.pointer = byte;
            return;
        }
        match self.pointer {
            8 | 9 => {}                  // read-only identification
            15 if byte & 0x80 != 0 => {} // invalid input DAC write
            i @ 10..=13 => {
                self.regs[usize::from(i)] = byte;
                self.last_program = self
                    .tick_offset
                    .saturating_add(sys.effective_instruction_count());
            }
            i => {
                if let Some(r) = self.regs.get_mut(usize::from(i)) {
                    *r = byte;
                }
            }
        }
        self.pointer = self.pointer.wrapping_add(1);
    }
}

#[cfg(all(test, feature = "stm32f1"))]
mod tests {
    use super::*;
    use crate::Mcu;

    fn write(c: &mut Charger, m: &Mcu, reg: u8, data: &[u8]) {
        c.reset();
        c.write(m.sys(), (), reg);
        for &byte in data {
            c.write(m.sys(), (), byte);
        }
    }

    #[test]
    fn address_byte_repeated_start_and_programmed_dacs() {
        let m = Mcu::default();
        let mut c = Charger::new(72_000_000);
        assert_eq!(
            c.limits(0),
            Limits {
                charge_a: 0.,
                voltage_v: 13.504,
                input_a: Some(2.944)
            }
        );
        write(&mut c, &m, 8, &[0, 0]);
        write(&mut c, &m, 8, &[]);
        c.reset();
        assert_eq!([c.read(m.sys(), ()), c.read(m.sys(), ())], [0x40, 0x41]);
        write(&mut c, &m, 10, &[0xff, 0x05, 0x6f, 0x40]);
        write(&mut c, &m, 15, &[8]);
        assert_eq!(
            c.limits(0),
            Limits {
                charge_a: 1.472,
                voltage_v: 16.480,
                input_a: Some(0.512)
            }
        );
        write(&mut c, &m, 15, &[0x81]);
        assert_eq!(c.limits(0).input_a, Some(0.512));
        write(&mut c, &m, 0, &[1]);
        assert_eq!(c.limits(0).charge_a, 0.);
        assert_eq!(c.limits(0).input_a, None);
    }

    #[test]
    fn only_dac_writes_feed_the_watchdog_and_mcu_reset_does_not() {
        let m = Mcu::default();
        let sec = 72_000_000;
        for (option, period) in [(0x20, 44), (0x40, 88), (0x60, 175)] {
            let mut c = Charger::new(72_000_000);
            write(&mut c, &m, 1, &[option]);
            write(&mut c, &m, 10, &[0x80, 2]);
            let deadline = period * sec;
            c.rebase(deadline - 1, 0);
            write(&mut c, &m, 15, &[16]);
            write(&mut c, &m, 10, &[]);
            assert_eq!(c.limits(deadline - 1).charge_a, 0.640);
            assert_eq!(c.limits(deadline).charge_a, 0.);
            c.reset();
            assert_eq!([c.read(m.sys(), ()), c.read(m.sys(), ())], [0x80, 2]);
            c.rebase(deadline, 0);
            write(&mut c, &m, 12, &16480u16.to_le_bytes());
            assert_eq!(c.limits(2 * deadline - 1).charge_a, 0.640);
            assert_eq!(c.limits(2 * deadline).charge_a, 0.);
            write(&mut c, &m, 1, &[0]);
            assert_eq!(c.limits(3 * deadline).charge_a, 0.640);
        }
    }
}
