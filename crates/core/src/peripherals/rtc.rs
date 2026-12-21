use crate::system::System;
use super::Peripheral;

const RTC_IRQ: i32 = 3;

pub struct Rtc {
    crh: u32,
    crl: u32,
    prlh: u32,
    prll: u32,
    divh: u32,
    divl: u32,
    cnth: u32,
    cntl: u32,
    alrh: u32,
    alrl: u32,
    cnt: u32,
    div_counter: u32,
    last_tick: u64,
    last_cnt: u32,
    rate: Option<(u32, u32)>,
    fraction: u64,
}

impl Rtc {
    pub fn new(name: &str) -> Option<Box<dyn Peripheral>> {
        if name == "RTC" {
            Some(Box::new(Rtc {
                crh: 0,
                crl: 0x0020,
                prlh: 0,
                prll: 0x7FFF,
                divh: 0,
                divl: 0,
                cnth: 0,
                cntl: 0,
                alrh: 0xFFFF,
                alrl: 0xFFFF,
                cnt: 0,
                div_counter: 0,
                // Peripherals are built at instruction zero.
                last_tick: 0,
                last_cnt: 0,
                rate: None,
                fraction: 0,
            }))
        } else {
            None
        }
    }

    fn prescaler(&self) -> u64 {
        let p = u64::from((self.prlh << 16) | self.prll);
        // The F1 reload counter includes zero. Boards without an oscillator
        // attached retain the original one-step-per-instruction timebase.
        if self.rate.is_some() { p + 1 } else { p.max(1) }
    }

    fn sync_cnt_regs(&mut self) {
        self.cnth = (self.cnt >> 16) as u32;
        self.cntl = self.cnt as u32;
    }

    fn sync_div_regs(&mut self) {
        let prl = self.prescaler();
        let rem = prl - u64::from(self.div_counter) - u64::from(self.rate.is_some());
        self.divh = (rem >> 16) as u32;
        self.divl = rem as u32;
    }
}

impl Peripheral for Rtc {
    fn rtc_clock(&mut self, rate: Option<(u32, u32)>) {
        self.rate = rate.filter(|&(_, board)| board != 0);
        self.fraction = 0;
    }

    fn rebase_clock(&mut self, _sys: &System, now: u64) {
        self.last_tick = now;
    }

    fn tick(&mut self, sys: &System) {
        if self.crl & (1 << 5) == 0 { return; } // RTOFF — not enabled

        let now = sys.instruction_count();
        let delta = now.wrapping_sub(self.last_tick);
        if delta == 0 { return; }
        self.last_tick = now;
        // Sync the APB shadow on the next RTC batch after firmware clears RSF.
        self.crl |= 1 << 3;

        let prl = u128::from(self.prescaler());
        let steps = if let Some((hz, board)) = self.rate {
            // A 64-bit delta scaled by a 32-bit oscillator needs up to 96 bits.
            let cycles = u128::from(delta) * u128::from(hz) + u128::from(self.fraction);
            self.fraction = (cycles % u128::from(board)) as u64;
            cycles / u128::from(board)
        } else {
            u128::from(delta)
        };

        // Even PRL = u32::MAX has a representable period (2^32). Only
        // the remainder and the hardware's wrapping CNT fit in 32 bits.
        let total = u128::from(self.div_counter) + steps;
        if total < prl {
            self.div_counter = total as u32;
        } else {
            self.div_counter = (total % prl) as u32;
            self.cnt = self.cnt.wrapping_add((total / prl) as u32);
            self.sync_cnt_regs();
            self.sync_div_regs();

            // CRH interrupt enables (RM0008 §18.4.1): bit 0 SECIE, bit 1
            // ALRIE, bit 2 OWIE. CRL status flags SECF/ALRF/OWF (bits 0-2)
            // are set here and cleared by writing 0 (see write path).
            let alarm = ((self.alrh as u32) << 16) | self.alrl as u32;
            if self.crh & 2 != 0 && self.last_cnt < alarm && self.cnt >= alarm {
                self.crl |= 1 << 1; // ALRF
                sys.push_event(crate::system::VmEvent::RtcAlarm { alarm });
                sys.p.nvic.borrow_mut().set_intr_pending(RTC_IRQ);
            }
            if self.crh & 1 != 0 {
                self.crl |= 1 << 0; // SECF: a second elapsed
                sys.p.nvic.borrow_mut().set_intr_pending(RTC_IRQ);
            }
            if self.cnt < self.last_cnt {
                self.crl |= 1 << 2; // OWF: counter wrapped
                if self.crh & 4 != 0 {
                    sys.p.nvic.borrow_mut().set_intr_pending(RTC_IRQ);
                }
            }
            self.last_cnt = self.cnt;
        }
    }

    fn read(&mut self, _sys: &System, offset: u32) -> u32 {
        match offset {
            0x00 => self.crh,
            0x04 => self.crl,
            0x08 => self.prlh,
            0x0C => self.prll,
            0x10 => self.divh,
            0x14 => self.divl,
            0x18 => self.cnth,
            0x1C => self.cntl,
            0x20 => self.alrh,
            0x24 => self.alrl,
            _ => 0,
        }
    }

    fn write(&mut self, sys: &System, offset: u32, value: u32) {
        match offset {
            0x00 => self.crh = value & 0x07, // SECIE/ALRIE/OWIE
            0x04 => {
                // Status flags SECF/ALRF/OWF (bits 0-2): hardware-set here,
                // cleared by writing 0 (writing 1 leaves them).
                self.crl &= value | !0x07;
                // RSF (bit 3): set by hardware after register sync; writing
                // 0 clears (writing 1 has no effect).
                if value & (1 << 3) == 0 {
                    self.crl &= !(1 << 3);
                }
                if value & (1 << 4) != 0 {
                    self.crl |= 1 << 4;
                }
                let rtoff = value & (1 << 5);
                if rtoff != 0 {
                    self.crl = (self.crl & !(1 << 5) & !(1 << 4)) | (value & (1 << 5));
                }
                let was_enabled = self.crl & (1 << 5);
                if (self.crl & (1 << 5)) != 0 && was_enabled == 0 {
                    self.last_tick = sys.instruction_count();
                    self.div_counter = 0;
                }
            }
            0x08 => self.prlh = value & 0xFFFF,
            0x0C => self.prll = value & 0xFFFF,
            0x10 => self.divh = value & 0xFFFF,
            0x14 => self.divl = value & 0xFFFF,
            0x18 => {
                self.cnth = value & 0xFFFF;
                self.cnt = ((self.cnth as u32) << 16) | (self.cntl as u32);
                self.last_cnt = self.cnt;
            }
            0x1C => {
                self.cntl = value & 0xFFFF;
                self.cnt = ((self.cnth as u32) << 16) | (self.cntl as u32);
                self.last_cnt = self.cnt;
            }
            0x20 => self.alrh = value & 0xFFFF,
            0x24 => self.alrl = value & 0xFFFF,
            _ => {}
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn advance(rtc: &mut dyn Peripheral, sys: &System, ticks: u64) -> u32 {
        sys.advance_instruction_count(ticks);
        rtc.tick(sys);
        (rtc.read(sys, 0x18) << 16) | (rtc.read(sys, 0x1c) & 0xffff)
    }

    #[test]
    fn oscillator_includes_reload_zero_and_carries_partial_cycles_across_batches() {
        let sys = System::new();
        let mut rtc = Rtc::new("RTC").unwrap();
        let rtc = rtc.as_mut();
        rtc.rtc_clock(Some((3, 10)));
        rtc.write(&sys, 0x0c, 2); // 3 oscillator cycles per increment
        for _ in 0..9 {
            assert_eq!(advance(rtc, &sys, 1), 0);
        }
        assert_eq!(advance(rtc, &sys, 1), 1);
        assert_eq!(advance(rtc, &sys, 35), 4);
        assert_eq!(advance(rtc, &sys, 5), 5);
        rtc.write(&sys, 0x0c, 0);
        assert_eq!(advance(rtc, &sys, 10), 8);
    }

    #[test]
    fn unconnected_clock_keeps_legacy_instruction_divider() {
        let sys = System::new();
        let mut rtc = Rtc::new("RTC").unwrap();
        let rtc = rtc.as_mut();
        assert_eq!(advance(rtc, &sys, 32766), 0);
        assert_eq!(advance(rtc, &sys, 1), 1);
        rtc.rtc_clock(None);
        assert_eq!(advance(rtc, &sys, 32767), 2);
        rtc.write(&sys, 0x0c, 0);
        assert_eq!(advance(rtc, &sys, 3), 5);
    }

    #[test]
    fn full_width_reload_and_large_tick_deltas_preserve_the_divider_carry() {
        let sys = System::new();
        let mut rtc = Rtc::new("RTC").unwrap();
        let rtc = rtc.as_mut();
        rtc.rtc_clock(Some((1, 1)));
        rtc.write(&sys, 0x08, 0xffff);
        rtc.write(&sys, 0x0c, 0xffff);
        let period = 1u64 << 32;
        assert_eq!(advance(rtc, &sys, period - 1), 0);
        assert_eq!(advance(rtc, &sys, 3), 1);
        assert_eq!(advance(rtc, &sys, 2 * period - 2), 3);
        // Multiply before dividing without losing high bits or overflowing.
        rtc.rtc_clock(Some((u32::MAX, u32::MAX)));
        assert_eq!(advance(rtc, &sys, 2 * period), 5);
    }
}
