use super::Peripheral;
use crate::system::{System, VmEvent};

const RTC_IRQ: i32 = 3;
const RTCEN: u32 = 1 << 15;
const BDRST: u32 = 1 << 16;
const RTOFF: u32 = 1 << 5;
const CNF: u32 = 1 << 4;
const RSF: u32 = 1 << 3;

/// RM0008 §§7, 18. The RTC core, clock selection and backup registers
/// belong to the powered board. CRH/CRL and DBP belong to the APB side.
#[derive(Clone)]
pub struct BackupDomain {
    pub(super) bdcr: u32,
    pub(super) dr: [u16; 10],
    lse_hz: u32,
    clock: Rtc,
}

impl Default for BackupDomain {
    fn default() -> Self {
        Self {
            bdcr: 0,
            dr: [0; 10],
            lse_hz: 32_768,
            clock: Rtc { rate: Some((0, 72_000_000)), ..Rtc::default() },
        }
    }
}

impl BackupDomain {
    /// A fitted and previously initialized battery-backed calendar. This is
    /// the starting state of the S50 fixture, before the first instruction.
    pub fn powered(epoch: u32, marker: u16, lse_hz: u32) -> Self {
        let mut b = Self { bdcr: RTCEN | 0x103, lse_hz, ..Self::default() };
        b.dr[0] = marker;
        b.clock.cnt = epoch;
        b
    }

    pub(super) fn resetting(&self) -> bool { self.bdcr & BDRST != 0 }

    pub(super) fn write_bdcr(&mut self, sys: &System, value: u32, cr: u32, csr: u32, hclk: u32) {
        self.clock.tick(sys);
        if value & BDRST != 0 {
            *self = Self { bdcr: BDRST, lse_hz: self.lse_hz, ..Self::default() };
            self.clock.last_tick = sys.effective_instruction_count();
            return;
        }
        let selected = self.bdcr & 0x300;
        let selection = if selected == 0 { value & 0x300 } else { selected };
        // Once selected, only a backup reset can switch oscillators.
        // Assume immediate startup, as for the other modeled oscillators.
        self.bdcr = selection | (value & (RTCEN | 5)) | ((value & 1) << 1);
        self.reclock(sys, cr, csr, hclk);
    }

    pub(super) fn reclock(&mut self, sys: &System, cr: u32, csr: u32, hclk: u32) {
        self.clock.tick(sys);
        let source = match self.bdcr & (RTCEN | 0x300) {
            0x8100 if self.bdcr & 2 != 0 => self.lse_hz,
            0x8200 if csr & 2 != 0 => 40_000,
            0x8300 if cr & (1 << 17) != 0 => 8_000_000 / 128,
            _ => 0,
        };
        let timebase = sys.p.board_hz.get().unwrap_or(hclk);
        if let Some((_, old)) = self.clock.rate {
            if old != timebase {
                self.clock.fraction = self.clock.fraction * u64::from(timebase) / u64::from(old);
            }
        }
        self.clock.rate = Some((source, timebase.max(1)));
    }
}

impl super::Peripherals {
    /// Explicit clock override retained for standalone oscillator fixtures.
    pub fn rtc_clock(&self, rate: Option<(u32, u32)>) {
        self.backup.borrow_mut().clock.rtc_clock(rate);
    }

    pub fn backup_snapshot(&self) -> BackupDomain {
        self.backup.borrow().clone()
    }

    /// The new APB interface starts locked with no pending RTC interrupt.
    /// The CPU time origin changes, but oscillator and prescaler phase do not.
    pub fn restore_backup(&self, sys: &System, mut saved: BackupDomain) {
        saved.clock.crh = 0;
        saved.clock.crl = RTOFF;
        saved.clock.last_tick = sys.instruction_count();
        saved.reclock(sys, 0, 0, sys.p.rcc_clocks().1); // HSE and LSI are off after a system reset.
        *self.backup.borrow_mut() = saved;
    }
}

/// APB adapter for the retained clock. Unlike a CPU register file this core
/// must survive a complete reconstruction of the peripheral map.
pub(super) struct RtcBus;

impl RtcBus {
    pub fn new(name: &str) -> Option<Box<dyn Peripheral>> {
        (name == "RTC").then(|| Box::new(Self) as Box<dyn Peripheral>)
    }
}

impl Peripheral for RtcBus {
    fn rebase_clock(&mut self, sys: &System, now: u64) {
        sys.p.backup.borrow_mut().clock.last_tick = now;
    }

    fn tick(&mut self, sys: &System) {
        let mut b = sys.p.backup.borrow_mut();
        if b.bdcr & 0x300 == 0x300 && sys.cpu_sleeping.get() && sys.p.in_deep_sleep() {
            b.clock.last_tick = sys.effective_instruction_count(); // HSE stops.
            return;
        }
        b.clock.tick(sys);
    }

    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        let mut b = sys.p.backup.borrow_mut();
        b.clock.tick(sys);
        b.clock.read(sys, offset)
    }

    fn write(&mut self, sys: &System, offset: u32, value: u32) {
        let mut b = sys.p.backup.borrow_mut();
        if !sys.p.dbp.get() || b.resetting() { return; }
        b.clock.tick(sys);
        // F1 has a 20-bit reload. Writes to DIV are ignored.
        match offset {
            0x08..=0x24 if b.clock.crl & CNF == 0 => (),
            0x08 => b.clock.write(sys, offset, value & 15),
            _ => b.clock.write(sys, offset, value),
        }
    }
}

#[derive(Clone)]
pub struct Rtc {
    crh: u32,
    crl: u32,
    reload: u32,
    cnt: u32,
    alarm: u32,
    div_counter: u32,
    last_tick: u64,
    rate: Option<(u32, u32)>,
    fraction: u64,
}

impl Default for Rtc {
    fn default() -> Self {
        Self {
            crh: 0, crl: RTOFF, reload: 0x7fff, cnt: 0, alarm: u32::MAX,
            div_counter: 0, last_tick: 0, rate: None, fraction: 0,
        }
    }
}

impl Rtc {
    pub fn new(name: &str) -> Option<Box<dyn Peripheral>> {
        (name == "RTC").then(|| Box::new(Self::default()) as Box<dyn Peripheral>)
    }

    fn prescaler(&self) -> u64 {
        // Only a standalone counter with no board attached uses the old
        // instruction-based divider. A gated RCC supplies an explicit 0 Hz.
        if self.rate.is_some() { self.reload as u64 + 1 } else { self.reload.max(1) as u64 }
    }

    fn request_irq(&self, sys: &System) {
        if self.crh & self.crl & 7 != 0 {
            sys.p.nvic.borrow_mut().set_intr_pending(RTC_IRQ);
        }
    }
}

impl Peripheral for Rtc {
    fn rtc_clock(&mut self, rate: Option<(u32, u32)>) {
        self.rate = rate.filter(|&(_, board)| board != 0);
        self.fraction = 0;
    }

    fn rebase_clock(&mut self, _sys: &System, now: u64) { self.last_tick = now; }

    fn tick(&mut self, sys: &System) {
        let now = sys.effective_instruction_count();
        let delta = now.saturating_sub(self.last_tick);
        self.last_tick = now;
        if delta == 0 { return; }
        let steps = if let Some((hz, board)) = self.rate {
            if hz == 0 { return; }
            let cycles = u128::from(delta) * u128::from(hz) + u128::from(self.fraction);
            self.fraction = (cycles % u128::from(board)) as u64;
            cycles / u128::from(board)
        } else {
            u128::from(delta)
        };
        if steps == 0 { return; }
        self.crl |= RSF;
        let period = u128::from(self.prescaler());
        let total = u128::from(self.div_counter) + steps;
        self.div_counter = (total % period) as u32;
        let increments = total / period;
        if increments == 0 { return; }

        let old = self.cnt;
        self.cnt = old.wrapping_add(increments as u32);
        self.crl |= 1;
        if u128::from(old) + increments > u128::from(u32::MAX) {
            self.crl |= 4;
        }
        // Distance on a 32-bit circle, excluding old and including new.
        // Rewriting the count to ALR does not itself trigger the alarm.
        let distance = self.alarm.wrapping_sub(old).wrapping_sub(1) as u128 + 1;
        if increments >= distance {
            self.crl |= 2;
            sys.push_event(VmEvent::RtcAlarm { alarm: self.alarm });
            sys.p.exti_line_edge(sys, 17, true);
        }
        self.request_irq(sys);
    }

    fn read(&mut self, _sys: &System, offset: u32) -> u32 {
        let div = self.prescaler() - self.div_counter as u64 - u64::from(self.rate.is_some());
        match offset {
            0x00 => self.crh,
            0x04 => self.crl,
            0x08 => self.reload >> 16,
            0x0C => self.reload & 0xffff,
            0x10 => (div >> 16) as u32,
            0x14 => div as u32 & 0xffff,
            0x18 => self.cnt >> 16,
            0x1C => self.cnt & 0xffff,
            0x20 => self.alarm >> 16,
            0x24 => self.alarm & 0xffff,
            _ => 0,
        }
    }

    fn write(&mut self, sys: &System, offset: u32, value: u32) {
        let half = value & 0xffff;
        match offset {
            0x00 => {
                self.crh = value & 7;
                self.request_irq(sys);
            }
            // Hardware flags are cleared by zero. Complete APB writes
            // immediately rather than simulating the two-cycle handshake.
            0x04 => self.crl = RTOFF | (self.crl & value & 15) | (value & CNF),
            0x08 | 0x0c => {
                self.reload = if offset == 8 {
                    (self.reload & 0xffff) | (half << 16)
                } else {
                    (self.reload & 0xffff_0000) | half
                };
                self.div_counter = 0;
            }
            0x18 => self.cnt = (self.cnt & 0xffff) | (half << 16),
            0x1C => self.cnt = (self.cnt & 0xffff_0000) | half,
            0x20 => self.alarm = (self.alarm & 0xffff) | (half << 16),
            0x24 => self.alarm = (self.alarm & 0xffff_0000) | half,
            _ => {}
        }
    }
}

#[cfg(all(test, feature = "stm32f1"))]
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
