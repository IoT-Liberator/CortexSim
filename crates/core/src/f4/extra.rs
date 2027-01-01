//! Small STM32F4 blocks: CRC unit (RM0402 §4), window watchdog (§21) and
//! random number generator (§15).
//!
//! The random numbers are NOT random: a fixed generator seeded from
//! `Signals::rng_seed` makes every run repeat. Timing and flags follow the
//! manual; seed errors never happen.

use crate::st::Domain;
use crate::peripherals::Peripheral;
use crate::system::System;

/// CRC-32 (polynomial 0x04C11DB7) over words, most significant bit first,
/// no reflection, initial value all ones.
pub struct Crc {
    base: u32,
    dr: u32,
    idr: u32,
}

impl Crc {
    pub fn new(base: u32) -> Self {
        Crc { base, dr: 0xFFFF_FFFF, idr: 0 }
    }
}

pub fn crc32_word(crc: u32, w: u32) -> u32 {
    (0..32).fold(crc ^ w, |c, _| if c >> 31 != 0 { c << 1 ^ 0x04C1_1DB7 } else { c << 1 })
}

impl Peripheral for Crc {
    fn schedules(&self) -> bool {
        false
    }
    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        match offset {
            // The four-cycle computation stalls the read on the part.
            0x00 => self.dr,
            0x04 => self.idr,
            0x08 => 0,
            _ => {
                sys.strict_unmodelled(self.base + offset, false);
                0
            }
        }
    }
    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        match offset {
            0x00 => self.dr = crc32_word(self.dr, v),
            0x04 => self.idr = v & 0xFF,
            0x08 => {
                if v & 1 != 0 {
                    self.dr = 0xFFFF_FFFF;
                }
            }
            _ => sys.strict_unmodelled(self.base + offset, true),
        }
    }
    fn write_sized(&mut self, sys: &System, offset: u32, size: u8, v: u32) {
        if offset == 0 && size != 4 {
            // The unit takes 32-bit words only.
            sys.strict_unmodelled(self.base, true);
        }
        self.write(sys, offset, v);
    }
    fn reset_model(&mut self, _sys: &System) {
        *self = Crc::new(self.base);
    }
}

pub struct Wwdg {
    base: u32,
    irq: u16,
    /// T[6:0] at cycle `at`.
    t: u32,
    wdga: bool,
    cfr: u32,
    ewif: bool,
    /// Cycle of the last whole tick.
    at: u64,
}

impl Wwdg {
    pub fn new(base: u32, irq: u16) -> Self {
        Wwdg { base, irq, t: 0x7F, wdga: false, cfr: 0x7F, ewif: false, at: 0 }
    }
    fn tick_len(&self) -> u64 {
        4096 << ((self.cfr >> 7) & 3)
    }
    fn update_irq(&self, sys: &System) {
        sys.p.soc.irq_level(sys, self.irq, self.base, self.ewif && self.cfr & (1 << 9) != 0);
    }
    fn reset_chip(&mut self, sys: &System) {
        sys.p.soc.reset_request.set(Some("WWDG"));
        self.wdga = false;
        sys.request_resched();
    }
    /// The down-counter runs even while the watchdog is disabled.
    fn advance(&mut self, sys: &System, now: u64) {
        let (n, at) = {
            let c = sys.p.soc.clocks.borrow();
            let n = c.ticks_between(Domain::Pclk1, self.at, now) / self.tick_len();
            (n, if n == 0 { self.at } else { c.cycles_for_ticks(Domain::Pclk1, self.at, n * self.tick_len()) })
        };
        if n == 0 {
            return;
        }
        self.at = at.min(now);
        let to_40 = (self.t.wrapping_sub(0x40) & 0x7F) as u64;
        if n >= if to_40 == 0 { 128 } else { to_40 } {
            self.ewif = true;
        }
        if self.wdga && n > to_40 {
            self.reset_chip(sys);
        }
        self.t = self.t.wrapping_sub(n as u32) & 0x7F;
        self.update_irq(sys);
    }
}

impl Peripheral for Wwdg {
    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        self.advance(sys, crate::soc::Soc::now(sys));
        match offset {
            0x00 => self.t | u32::from(self.wdga) << 7,
            0x04 => self.cfr,
            0x08 => u32::from(self.ewif),
            _ => {
                sys.strict_unmodelled(self.base + offset, false);
                0
            }
        }
    }
    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        let now = crate::soc::Soc::now(sys);
        self.advance(sys, now);
        match offset {
            0x00 => {
                // Refreshing above the window resets; so does a value with
                // T6 clear.
                let early = self.wdga && self.t > self.cfr & 0x7F;
                self.wdga |= v & 0x80 != 0;
                self.t = v & 0x7F;
                if self.wdga && (early || v & 0x40 == 0) {
                    self.reset_chip(sys);
                }
            }
            0x04 => {
                // EWI is set-only.
                self.cfr = (v & 0x3FF) | (self.cfr & (1 << 9));
                self.at = now;
            }
            0x08 => self.ewif &= v & 1 != 0,
            _ => sys.strict_unmodelled(self.base + offset, true),
        }
        self.update_irq(sys);
        sys.request_resched();
    }
    fn next_event(&self, sys: &System) -> Option<u64> {
        // Only what somebody sees: the early wake-up interrupt, the reset.
        let to_40 = (self.t.wrapping_sub(0x40) & 0x7F) as u64;
        let ticks = match (self.wdga, self.cfr & (1 << 9) != 0 && !self.ewif) {
            (_, true) if to_40 > 0 => to_40,
            (true, _) => to_40 + 1,
            _ => return None,
        };
        let c = sys.p.soc.clocks.borrow();
        Some(c.cycles_for_ticks(Domain::Pclk1, self.at, ticks * self.tick_len()))
    }
    fn service(&mut self, sys: &System, now: u64) {
        self.advance(sys, now);
    }
    fn shift_time(&mut self, cycles: u64) {
        self.at += cycles;
    }
    fn reset_model(&mut self, sys: &System) {
        *self = Wwdg::new(self.base, self.irq);
        self.at = crate::soc::Soc::now(sys);
        self.update_irq(sys);
    }
}

pub struct Rng {
    base: u32,
    irq: u16,
    cr: u32,
    /// Interrupt flags CEIS (5) and SEIS (6).
    sr: u32,
    data: Option<u32>,
    due: Option<u64>,
    state: u64,
    seeded: bool,
}

/// RNG clock periods per 32-bit word, and extra ones for the first.
const RNG_WORD: u64 = 42;
const RNG_FIRST: u64 = 4;

impl Rng {
    pub fn new(base: u32, irq: u16) -> Self {
        Rng { base, irq, cr: 0, sr: 0, data: None, due: None, state: 0, seeded: false }
    }
    fn update_irq(&self, sys: &System) {
        let l = self.cr & (1 << 3) != 0 && (self.data.is_some() || self.sr & 0x60 != 0);
        sys.p.soc.irq_level(sys, self.irq, self.base, l);
    }
    /// CECS: clock detection on and the RNG clock below HCLK/16.
    fn clock_error(&self, sys: &System) -> bool {
        let hclk = sys.p.soc.clocks.borrow().current().core_hz as u64;
        self.cr & (1 << 5) == 0 && sys.p.st.sig.pll48_hz.get() as u64 * 16 < hclk
    }
    fn schedule(&mut self, sys: &System, from: u64, clocks: u64) {
        let hz = sys.p.st.sig.pll48_hz.get() as u64;
        let hclk = sys.p.soc.clocks.borrow().current().core_hz as u64;
        self.due = (hz != 0).then(|| from + (clocks * hclk).div_ceil(hz));
        sys.request_resched();
    }
    /// One word of the fixed sequence (SplitMix64).
    fn draw(&mut self, sys: &System) -> u32 {
        if !self.seeded {
            self.state = sys.p.st.sig.rng_seed.get();
            self.seeded = true;
        }
        self.state = self.state.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.state;
        z = (z ^ z >> 30).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ z >> 27).wrapping_mul(0x94D0_49BB_1331_11EB);
        (z ^ z >> 31) as u32
    }
    fn advance(&mut self, sys: &System, now: u64) {
        if self.cr & 4 != 0 && self.clock_error(sys) {
            self.sr |= 1 << 5;
            self.due = None;
        } else if self.cr & 4 != 0 && self.data.is_none() && self.due.is_none() {
            self.schedule(sys, now, RNG_WORD + RNG_FIRST);
        }
        if self.due.is_some_and(|d| now >= d) {
            self.due = None;
            self.data = Some(self.draw(sys));
        }
        self.update_irq(sys);
    }
}

impl Peripheral for Rng {
    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        let now = crate::soc::Soc::now(sys);
        self.advance(sys, now);
        match offset {
            0x00 => self.cr,
            0x04 => {
                let cecs = self.cr & 4 != 0 && self.clock_error(sys);
                self.sr | u32::from(self.data.is_some()) | u32::from(cecs) << 1
            }
            0x08 => {
                // Without DRDY the register reads 0.
                let Some(v) = self.data.take() else { return 0 };
                if self.cr & 4 != 0 {
                    self.schedule(sys, now, RNG_WORD);
                }
                self.update_irq(sys);
                v
            }
            _ => {
                sys.strict_unmodelled(self.base + offset, false);
                0
            }
        }
    }
    fn write(&mut self, sys: &System, offset: u32, v: u32) {
        let now = crate::soc::Soc::now(sys);
        match offset {
            0x00 => {
                self.cr = v & 0x2C;
                if self.cr & 4 == 0 {
                    self.due = None;
                }
            }
            0x04 => self.sr &= v | !0x60,
            0x08 => {}
            _ => sys.strict_unmodelled(self.base + offset, true),
        }
        self.advance(sys, now);
    }
    fn next_event(&self, _sys: &System) -> Option<u64> {
        self.due
    }
    fn service(&mut self, sys: &System, now: u64) {
        self.advance(sys, now);
    }
    fn shift_time(&mut self, cycles: u64) {
        self.due = self.due.map(|d| d + cycles);
    }
    fn reset_model(&mut self, sys: &System) {
        let (state, seeded) = (self.state, self.seeded);
        *self = Rng::new(self.base, self.irq);
        // The sequence goes on: a reset does not repeat it.
        self.state = state;
        self.seeded = seeded;
        self.update_irq(sys);
    }
}
