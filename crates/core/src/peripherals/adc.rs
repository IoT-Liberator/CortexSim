use crate::system::System;
use super::Peripheral;
use std::cell::Cell;

const DMA: u32 = 1 << 8;
const CONT: u32 = 1 << 1;

/// Host-driven ADC inputs of one MCU.
#[derive(Clone)]
pub struct Inputs {
    /// Value every external channel samples unless its pin has an analog
    /// source wired.
    sim_value: Cell<u16>,
    /// Host override for the internal channels 16 (temp), 17 (VREFINT),
    /// 18 (VBAT), which are otherwise fixed nominal values. `u16::MAX`
    /// restores nominal. Lets tests drive e.g. a hot temp sensor.
    internal: [Cell<u16>; 3],
    /// RC sample-and-hold time constant in instructions (ADC cycles).
    /// The sampling capacitor charges toward the pin voltage as
    /// V(t) = Vc0 + (Vpin - Vc0) * (1 - e^(-t/tau)). Default 12 cycles.
    rc_tau: Cell<u16>,
}

impl Default for Inputs {
    fn default() -> Self {
        Self {
            sim_value: Cell::new(0x3FF),
            internal: [Cell::new(u16::MAX), Cell::new(u16::MAX), Cell::new(u16::MAX)],
            rc_tau: Cell::new(12),
        }
    }
}

impl Inputs {
    /// Override an internal channel (16/17/18) with a 12-bit value, or clear
    /// back to nominal with `u16::MAX`. Other channels ignored.
    pub fn set_internal(&self, channel: u8, val: u16) {
        if (16..=18).contains(&channel) {
            self.internal[(channel - 16) as usize].set(val);
        }
    }

    pub fn clear_internal(&self) {
        for o in &self.internal {
            o.set(u16::MAX);
        }
    }

    pub fn set_value(&self, val: u16) {
        self.sim_value.set(val);
    }

    pub fn set_rc_tau(&self, cycles: u16) {
        self.rc_tau.set(if cycles == 0 { 1 } else { cycles });
    }
}

/// Conversion cycles for a sample-time code: Tconv = (SMP + 12.5) ADC cycles.
/// A board clock converts these durations to virtual time below.
fn conv_cycles(smp: u32) -> u32 {
    match smp & 7 {
        0 => 14,   // 1.5
        1 => 20,   // 7.5
        2 => 26,   // 13.5
        3 => 41,   // 28.5
        4 => 54,   // 41.5
        5 => 68,   // 55.5
        6 => 84,   // 71.5
        _ => 252,  // 239.5
    }
}

/// Map an ADC channel to its GPIO pin (F103: ch0-7 = PA0-7, ch8-9 = PB0-1,
/// ch10-15 = PC0-5, 16 = temp sensor, 17 = VREFINT, 18 = VBAT).
fn channel_pin(ch: u8) -> Option<(u8, u8)> {
    match ch {
        0..=7 => Some((0, ch)),
        8..=9 => Some((1, ch - 8)),
        10..=15 => Some((2, ch - 10)),
        _ => None,
    }
}

/// Nominal internal-channel values: temp sensor ~25C (V25 = 1.43 V ->
/// 1.43/3.3*4095 = 1774 = 0x6EE), VREFINT 1.2 V (0x5D2), VBAT (0xC7F) —
/// emulated statistically, not modeled.
fn nominal_channel(ch: u8) -> Option<u32> {
    match ch {
        16 => Some(0x6EE),
        17 => Some(0x5D2),
        18 => Some(0xC7F),
        _ => None,
    }
}

/// Half ADC cycles keep the sample and conversion phases on integral ticks.
/// Accumulate the oscillator remainder across host batches and scans.
#[derive(Default)]
struct Clock {
    last: u64,
    elapsed: u64,
    fraction: u64,
    denominator: u64,
}

impl Clock {
    fn now(&mut self, sys: &System) -> u64 {
        let Some(board) = sys.p.board_hz.get() else {
            // CPU-only fixtures have no board timebase.
            return sys.instruction_count() * 2;
        };
        let now = sys.effective_instruction_count();
        let delta = now.saturating_sub(self.last);
        self.last = now;
        if delta == 0 { return self.elapsed; }
        let Some((source, divisor)) = sys.p.adc_source() else { return self.elapsed };
        let denominator = u64::from(board) * u64::from(divisor);
        if self.denominator != denominator {
            self.fraction = ((u128::from(self.fraction) * u128::from(denominator))
                / u128::from(self.denominator.max(1))) as u64;
            self.denominator = denominator;
        }
        let scaled = u128::from(delta) * 2 * u128::from(source) + u128::from(self.fraction);
        self.elapsed += (scaled / u128::from(denominator)) as u64;
        self.fraction = (scaled % u128::from(denominator)) as u64;
        self.elapsed
    }
}

#[derive(Default, Clone)]
struct Conv {
    end_at: u64,     // ADC half-cycle when the current conversion completes
    pos: usize,      // index into the current sequence
    len: usize,      // sequence length
    cycles: u32,     // conversion cycles for this channel (sample + convert)
    cap_start: u32,  // sampling capacitor voltage at the start of the sample window
    held: Option<(u32, bool)>,
}

impl Default for Adc {
    fn default() -> Self {
        Self {
            sr: 0,
            cr1: 0,
            cr2: 0,
            smpr1: 0,
            smpr2: 0,
            jofr: [0; 4],
            htr: 0x0FFF,
            ltr: 0,
            sqr1: 0,
            sqr2: 0,
            sqr3: 0,
            jsqr: 0,
            jdata: [0; 4],
            dr: 0,
            ofr: [0; 4],
            clock: Clock::default(),
            conv: None,
            jconv: None,
            dma_channel: 0,
            cap_voltage: 0,
            disc_next: 0,
        }
    }
}
pub struct Adc {
    sr: u32,
    cr1: u32,
    cr2: u32,
    smpr1: u32,
    smpr2: u32,
    jofr: [u32; 4],
    htr: u32,
    ltr: u32,
    sqr1: u32,
    sqr2: u32,
    sqr3: u32,
    jsqr: u32,
    jdata: [u32; 4],
    dr: u32,
    #[allow(dead_code)]
    ofr: [u32; 4],
    clock: Clock,
    conv: Option<Conv>,
    jconv: Option<Conv>,
    dma_channel: u8,
    /// Sampling-capacitor voltage (12-bit) held between conversions — the
    /// first sample after reset charges from 0 toward the source voltage.
    cap_voltage: u32,
    /// Discontinuous-mode resume index: next sequence position a trigger
    /// converts from (0 when idle/complete).
    disc_next: usize,
}

impl Adc {
    pub fn new(name: &str) -> Option<Box<dyn Peripheral>> {
        if name.starts_with("ADC") {
            // DMA channels: 1-7 = DMA1, 9-13 = DMA2 (offset by 8)
            // ADC1 -> DMA1 ch1, ADC2 packed via ADC1 in dual mode, ADC3 -> DMA2 ch5=13
            let ch = match name {
                "ADC1" => 1,
                "ADC2" => 2,
                "ADC3" => 13, // DMA2 ch5
                _ => 1,
            };
            Some(Box::new(Adc { dma_channel: ch, ..Self::default() }))
        } else {
            None
        }
    }

    fn adc_on(&self) -> bool { self.cr2 & 1 != 0 }

    fn fire_interrupts(&mut self, sys: &System) {
        let mut any = false;
        if self.sr & 1 != 0 && self.cr1 & (1 << 6) != 0 { any = true; } // AWD + AWDIE
        if self.sr & (1 << 1) != 0 && self.cr1 & (1 << 5) != 0 { any = true; } // EOC + EOCIE
        if self.sr & (1 << 2) != 0 && self.cr1 & (1 << 7) != 0 { any = true; } // JEOC + JEOCIE
        if any {
            sys.p.nvic.borrow_mut().set_intr_pending(if self.adc_num() == 3 { 47 } else { 18 });
        }
    }

    fn sample_time(&self, channel: u8) -> u32 {
        let bits = if channel < 10 {
            (self.smpr2 >> (channel as u32 * 3)) & 7
        } else {
            (self.smpr1 >> ((channel as u32 - 10) * 3)) & 7
        };
        conv_cycles(bits)
    }

    fn regular_channel(&self, pos: usize) -> u8 {
        // F1 regular ranks are packed six per SQR3/SQR2, then four in SQR1.
        let sqr = match pos {
            0..=5 => self.sqr3,
            6..=11 => self.sqr2,
            _ => self.sqr1,
        };
        ((sqr >> ((pos % 6) * 5)) & 0x1F) as u8
    }

    fn injected_channel(&self, pos: usize) -> u8 {
        // JSQ1..JSQ4: JSQR[4:0], [9:5], [14:10], [19:15]
        match pos as u32 {
            0 => (self.jsqr & 0x1F) as u8,
            1 => ((self.jsqr >> 5) & 0x1F) as u8,
            2 => ((self.jsqr >> 10) & 0x1F) as u8,
            _ => ((self.jsqr >> 15) & 0x1F) as u8,
        }
    }

    /// Target voltage (0..4095) for a channel at sample time.
    /// Sources, in precedence order: manually wired pin (gpioSetAnalog),
    /// DAC output on the mapped pin, injected simulation value; internal
    /// channels 16/17/18 use nominal values. Any real source engages the RC
    /// sample-and-hold path.
    fn channel_voltage(&self, sys: &System, ch: u8) -> (u32, bool) {
        if let Some((port, pin)) = channel_pin(ch) {
            // The F103 DAC only drives PA4 and PA5.
            if port == 0 && matches!(pin, 4 | 5) {
                if let Some(v) = sys.p.dac_output(port, pin) {
                    return (v, true);
                }
            }
            // The GPIO port may be mid-write (EXTI trigger inside a BSRR/ODR
            // write); the source is re-read at sample completion anyway.
            if let Ok(gpio) = sys.p.gpio.try_borrow() {
                if let Some(v) = gpio.analog_pin_value(port, pin) {
                    return (v as u32 & 0xFFF, true);
                }
            }
        }
        if let Some(v) = nominal_channel(ch) {
            // Host override wins over nominal (cleared back with u16::MAX).
            if (16..=18).contains(&ch) {
                let o = sys.adc.internal[(ch - 16) as usize].get();
                if o != u16::MAX {
                    return (o as u32 & 0xFFF, true);
                }
            }
            return (v, true);
        }
        (sys.adc.sim_value.get() as u32 & 0xFFF, false)
    }

    /// External trigger sources (F103, RM0008). ch 4 = TRGO (update event).
    /// Regular EXTSEL (CR2 bits 17-19):
    const REG_SOURCES: [(u32, u8); 8] = [
        (0x4001_2C00, 0), // 0: TIM1_CC1
        (0x4001_2C00, 1), // 1: TIM1_CC2
        (0x4001_2C00, 2), // 2: TIM1_CC3
        (0x4000_0000, 1), // 3: TIM2_CC2
        (0x4000_0400, 4), // 4: TIM3_TRGO
        (0x4000_0800, 3), // 5: TIM4_CC4
        (0, 0),           // 6: EXTI11 (handled via adc_exti_trigger)
        (0x4001_2C00, 4), // 7: TIM1_TRGO
    ];
    /// Injected JEXTSEL (CR2 bits 12:14):
    const INJECTED_SOURCES: [(u32, u8); 8] = [
        (0x4001_2C00, 4), // 0: TIM1_TRGO
        (0x4001_2C00, 3), // 1: TIM1_CC4
        (0x4000_0000, 4), // 2: TIM2_TRGO
        (0x4000_0000, 1), // 3: TIM2_CC2
        (0x4000_0400, 3), // 4: TIM3_CC4
        (0x4000_0800, 4), // 5: TIM4_TRGO
        (0, 0),           // 6: EXTI15 (handled via adc_exti_trigger)
        (0x4001_2C00, 4), // 7: TIM1_TRGO
    ];

    /// RC sample-and-hold settle: the cap charges from its held voltage toward
    /// the source during acquisition. Returns the 12-bit
    /// voltage the converter samples and updates the held cap level.
    fn rc_settle(&mut self, sys: &System, from: u32, to: u32, cycles: u32) -> u32 {
        let tau = sys.adc.rc_tau.get() as u32;
        // The F1 disconnects its sample capacitor for 12.5 ADC clocks.
        // CPU-only fixtures keep their original instruction-based model.
        let sample = f64::from(cycles) - if sys.p.board_hz.get().is_some() { 12.5 } else { 0. };
        let frac = 1.0 - (-sample / f64::from(tau)).exp();
        let v = from as f64 + (to as f64 - from as f64) * frac;
        let v = v.round().max(0.0).min(4095.0) as u32;
        self.cap_voltage = v;
        v
    }

    fn start_regular(&mut self, sys: &System) {
        let now = self.clock.now(sys);
        self.start_regular_at(sys, now);
    }

    fn start_regular_at(&mut self, sys: &System, now: u64) {
        if !self.adc_on() || self.conv.is_some() { return; }
        let len = ((self.sqr1 >> 20) & 0xF) as usize + 1;
        // Discontinuous mode (CR1 DISCEN, CONT clear): each trigger converts
        // DISCNUM+1 channels, resuming where the previous chunk stopped.
        let start = if self.cr1 & (1 << 11) != 0 && self.cr2 & CONT == 0 {
            self.disc_next.min(len.saturating_sub(1))
        } else {
            self.disc_next = 0;
            0
        };
        let ch = self.regular_channel(start);
        let cycles = self.sample_time(ch);
        self.conv = Some(Conv {
            end_at: now + 2 * u64::from(cycles),
            pos: start,
            len,
            cycles,
            cap_start: self.cap_voltage,
            held: None,
        });
        // Regular simultaneous mode (ADC1 CR1 DUALMOD == 0110): ADC2
        // converts its own sequence in lockstep; ADC1_DR packs both on
        // completion below. Slave start is a no-op unless idle+on.
        if self.dma_channel == 1 && (self.cr1 >> 16) & 0xF == 6 {
            sys.p.adc_dual_slave_start(sys);
        }
    }

    fn start_injected(&mut self, sys: &System) {
        let now = self.clock.now(sys);
        self.start_injected_at(now);
    }

    fn start_injected_at(&mut self, now: u64) {
        if !self.adc_on() || self.jconv.is_some() { return; }
        let len = ((self.jsqr >> 20) & 0x3) as usize + 1;
        let ch = self.injected_channel(0);
        let cycles = self.sample_time(ch);
        self.jconv = Some(Conv {
            end_at: now + 2 * u64::from(cycles),
            pos: 0,
            len,
            cycles,
            cap_start: self.cap_voltage,
            held: None,
        });
    }

    fn adc_num(&self) -> u8 {
        // dma_channel doubles as the ADC identity (1, 2, 13 = DMA2 ch5);
        // AdcDone reports the ADC number (1..3), not the DMA stream.
        if self.dma_channel == 13 { 3 } else { self.dma_channel }
    }

    /// Complete the conversion `c` and schedule the next one in the sequence.
    fn advance_regular(&mut self, sys: &System, c: &Conv, now: u64) {
        // For any channel the value settles via RC from the cap's held level;
        // the simulation source (adc_set_sim_value) is served exactly, so the
        // legacy tests and firmware keep their deterministic readings.
        let ch = self.regular_channel(c.pos);
        let (target, real) = c.held.unwrap_or_else(|| self.channel_voltage(sys, ch));
        self.dr = if real {
            self.rc_settle(sys, c.cap_start, target, c.cycles)
        } else {
            target
        };
        // Dual simultaneous pack: ADC1_DR = ADC2_DR:ADC1_DR (RM0008 §11.7).
        // The slave converts in lockstep but ticks after us; force its
        // completion first so the packed half is fresh, not stale.
        if self.dma_channel == 1 && (self.cr1 >> 16) & 0xF == 6 {
            sys.p.adc_dual_slave_complete(sys);
            self.dr = (sys.p.adc_slave_data_reg() << 16) | (self.dr & 0xFFFF);
        }
        let last = c.pos + 1 >= c.len;
        self.sr |= 1 << 1; // EOC
        sys.push_event(crate::system::VmEvent::AdcDone { adc: self.adc_num(), chan: ch });
        if c.pos == 0 {
            self.sr |= 1 << 4; // STRT at sequence start
        }
        // Analog watchdog: compare conversion result against HTR/LTR
        if self.cr1 & 1 != 0 && (self.dr > self.htr || self.dr < self.ltr) {
            self.sr |= 1; // AWD
        }
        self.fire_interrupts(sys);
        if self.cr2 & DMA != 0 && self.adc_num() != 2 {
            let dr = if self.adc_num() == 3 { 0x4001_3C4C } else { 0x4001_244C };
            let request = super::dma::Request::Sample { dr, value: self.dr };
            if sys.p.route_dma(sys, self.dma_channel as u32, request) {
                self.sr &= !(1 << 1); // DMA read of ADC_DR clears EOC.
            }
        }
        if last {
            self.conv = None;
            self.disc_next = 0;
            if self.cr2 & CONT != 0 {
                // A hardware scan restarts at EOC. CPU-only fixtures have
                // historically restarted at the host batch boundary.
                if sys.p.board_hz.get().is_some() {
                    self.start_regular_at(sys, now);
                } else {
                    self.start_regular(sys);
                }
            } else if self.cr1 & (1 << 10) != 0 {
                if sys.p.board_hz.get().is_some() {
                    self.start_injected_at(now);
                } else {
                    self.start_injected(sys);
                }
            }
        } else if self.cr1 & (1 << 11) != 0 && self.cr2 & CONT == 0
            && (c.pos + 1) % (((self.cr1 >> 13) & 7) as usize + 1) == 0
        {
            // Discontinuous chunk of DISCNUM+1 complete: suspend until the
            // next trigger (CONT clear; CONT restarts the whole sequence).
            self.conv = None;
            self.disc_next = c.pos + 1;
        } else {
            let ch = self.regular_channel(c.pos + 1);
            let cycles = self.sample_time(ch);
            self.conv = Some(Conv {
                end_at: now + 2 * u64::from(cycles),
                pos: c.pos + 1,
                len: c.len,
                cycles,
                cap_start: self.cap_voltage,
                held: None,
            });
        }
    }

    fn advance_injected(&mut self, sys: &System, c: &Conv, now: u64) {
        let (target, real) = c.held.unwrap_or_else(|| self.channel_voltage(sys, self.injected_channel(c.pos)));
        let dr = if real {
            self.rc_settle(sys, c.cap_start, target, c.cycles)
        } else {
            target
        };
        if c.pos < 4 {
            self.jdata[c.pos] = dr;
        }
        self.sr |= 1 << 2; // JEOC
        sys.push_event(crate::system::VmEvent::AdcDone { adc: self.adc_num(), chan: self.injected_channel(c.pos) });
        if c.pos == 0 {
            self.sr |= 1 << 3; // JSTRT at sequence start
        }
        if self.cr1 & 1 != 0 && (dr > self.htr || dr < self.ltr) {
            self.sr |= 1; // AWD
        }
        self.fire_interrupts(sys);
        let last = c.pos + 1 >= c.len;
        if last {
            self.jconv = None;
            if self.cr2 & CONT != 0 {
                self.start_injected_at(now);
            }
        } else {
            let ch = self.injected_channel(c.pos + 1);
            let cycles = self.sample_time(ch);
            self.jconv = Some(Conv {
                end_at: now + 2 * u64::from(cycles),
                pos: c.pos + 1,
                len: c.len,
                cycles,
                cap_start: self.cap_voltage,
                held: None,
            });
        }
    }
}

impl Peripheral for Adc {
    /// NRST aborts any in-flight conversion (silicon resets the ADC
    /// registers; a CONT-mode conversion started pre-reset must not
    /// complete instantly post-reset off a stale end_at).
    fn rebase_clock(&mut self, _sys: &System, now: u64) {
        self.conv = None;
        self.jconv = None;
        self.clock = Clock { last: now, ..Clock::default() };
        self.disc_next = 0;
    }

    fn tick_frozen(&mut self, sys: &System) {
        self.clock.last = sys.effective_instruction_count();
    }

    fn adc_dual_slave_start(&mut self, sys: &System) {
        // Slave follows the master unconditionally (own DUALMOD/EXTSEL
        // ignored); start_regular no-ops unless on and idle.
        self.start_regular(sys);
    }
    fn adc_dual_slave_complete(&mut self, sys: &System) {
        // Complete an in-flight conversion immediately (dual lockstep:
        // same start and rate as the master, so only sub-tick order).
        if let Some(c) = self.conv.clone() {
            self.advance_regular(sys, &c, c.end_at);
        }
    }
    fn adc_data_reg(&self) -> u32 {
        self.dr & 0xFFFF
    }
    fn adc_timer_trigger(&mut self, sys: &System, tim_base: u32, ch: u8) {
        if self.cr2 & (1 << 20) != 0 { // EXTTRIG
            let sel = (self.cr2 >> 17) & 7;
            if sel != 6 && Adc::REG_SOURCES[sel as usize] == (tim_base, ch) && self.conv.is_none() {
                self.start_regular(sys);
            }
        }
        if self.cr2 & (1 << 15) != 0 { // JEXTTRIG
            let jsel = (self.cr2 >> 12) & 7;
            if jsel != 6 && Adc::INJECTED_SOURCES[jsel as usize] == (tim_base, ch) && self.jconv.is_none() {
                self.start_injected(sys);
            }
        }
    }

    fn adc_exti_trigger(&mut self, sys: &System, line: u32) {
        if line == 11 && self.cr2 & (1 << 20) != 0 && (self.cr2 >> 17) & 7 == 6
            && self.conv.is_none() {
            self.start_regular(sys);
        }
        if line == 15 && self.cr2 & (1 << 15) != 0 && (self.cr2 >> 12) & 7 == 6
            && self.jconv.is_none() {
            self.start_injected(sys);
        }
    }

    fn tick(&mut self, sys: &System) {
        if self.conv.is_none() && self.jconv.is_none() {
            self.fire_interrupts(sys);
            return;
        }
        let now = self.clock.now(sys);
        loop {
            let done = self.conv.as_ref().filter(|c| now >= c.end_at).cloned();
            match done {
                Some(c) => self.advance_regular(sys, &c, c.end_at),
                None => break,
            }
        }
        loop {
            let done = self.jconv.as_ref().filter(|c| now >= c.end_at).cloned();
            match done {
                Some(c) => {
                    let at = if sys.p.board_hz.get().is_some() { c.end_at } else { now };
                    self.advance_injected(sys, &c, at);
                }
                None => break,
            }
        }
        // Latch the source when a board batch reaches the end of sampling.
        // Later GPIO selector changes cannot affect the conversion in progress.
        if sys.p.board_hz.get().is_some() {
            if let Some(c) = self.conv.as_ref().filter(|c| c.held.is_none() && now >= c.end_at - 25) {
                let held = self.channel_voltage(sys, self.regular_channel(c.pos));
                self.conv.as_mut().unwrap().held = Some(held);
            }
            if let Some(c) = self.jconv.as_ref().filter(|c| c.held.is_none() && now >= c.end_at - 25) {
                let held = self.channel_voltage(sys, self.injected_channel(c.pos));
                self.jconv.as_mut().unwrap().held = Some(held);
            }
        }
        self.fire_interrupts(sys);
    }

    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        match offset {
            0x00 => self.sr,
            0x04 => self.cr1,
            0x08 => self.cr2,
            0x0C => self.smpr1,
            0x10 => self.smpr2,
            0x14 => self.jofr[0],
            0x18 => self.jofr[1],
            0x1C => self.jofr[2],
            0x20 => self.jofr[3],
            0x24 => self.htr,
            0x28 => self.ltr,
            0x2C => self.sqr1,
            0x30 => self.sqr2,
            0x34 => self.sqr3,
            0x38 => self.jsqr,
            0x3C => self.jdata[0],
            0x40 => self.jdata[1],
            0x44 => self.jdata[2],
            0x48 => self.jdata[3],
            0x4C => {
                self.sr &= !(1 << 1); // clear EOC on DR read
                self.fire_interrupts(sys);
                self.dr
            }
            _ => 0,
        }
    }

    fn write(&mut self, sys: &System, offset: u32, value: u32) {
        match offset {
            0x00 => self.sr = value & 0x3F,
            0x04 => { self.cr1 = value; self.fire_interrupts(sys); }
            0x08 => {
                // CAL (bit 2) and RSTCAL (bit 3) self-clear on real hardware
                let was_on = self.cr2 & 1 != 0;
                // F1 also starts a regular sequence on a second ADON write
                // when no other CR2 bit changes. SWSTART/JSWSTART self-clear.
                let second_adon = was_on && value == self.cr2;
                self.cr2 = value & !((1 << 2) | (1 << 3) | (1 << 21) | (1 << 22));
                // Powering down aborts any in-flight conversion and resets
                // the discontinuous sequencer.
                if was_on && value & 1 == 0 {
                    self.conv = None;
                    self.disc_next = 0;
                }
                // Calibration runs on the converter itself, so it abandons a
                // sequence in flight. The S50 firmware leaves a continuous
                // scan running into STOP and relies on this to restart at
                // rank 1 after re-arming its DMA buffer. Inferred from that
                // firmware working on the robot; RM0008 does not say.
                if value & (1 << 2) != 0 {
                    self.conv = None;
                    self.jconv = None;
                    self.disc_next = 0;
                }
                if second_adon || value & (1 << 22) != 0 {
                    self.start_regular(sys); // SWSTART
                }
                if value & (1 << 21) != 0 {
                    self.start_injected(sys); // JSWSTART
                }
            }
            0x0C => self.smpr1 = value,
            0x10 => self.smpr2 = value,
            0x14 => self.jofr[0] = value,
            0x18 => self.jofr[1] = value,
            0x1C => self.jofr[2] = value,
            0x20 => self.jofr[3] = value,
            0x24 => self.htr = value & 0xFFF,
            0x28 => self.ltr = value & 0xFFF,
            0x2C => self.sqr1 = value,
            0x30 => self.sqr2 = value,
            0x34 => self.sqr3 = value,
            0x38 => self.jsqr = value,
            _ => {}
        }
    }
}

#[cfg(all(test, feature = "stm32f1"))]
mod board_timing {
    use crate::{Mcu, VmEvent};

    const ADC1: u32 = 0x4001_2400;
    const ADC3: u32 = 0x4001_3c00;
    const CFGR: u32 = 0x4002_1004;
    const PLL72: u32 = (7 << 18) | (1 << 16) | 2;
    const START: u32 = 1 | (1 << 22);

    fn board(cfgr: u32) -> Mcu {
        let mut mcu = Mcu::default();
        mcu.init();
        mcu.sys().p.board_clock(72_000_000);
        mcu.periph_write(CFGR, 4, cfgr);
        mcu
    }

    fn conversions(mcu: &Mcu, ticks: u32) -> [usize; 3] {
        mcu.step_batch(ticks);
        let mut counts = [0; 3];
        for event in mcu.take_events() {
            if let VmEvent::AdcDone { adc, .. } = event {
                counts[adc as usize - 1] += 1;
            }
        }
        counts
    }

    #[test]
    fn adc_board_respects_pclk2_and_all_four_adc_prescalers() {
        for (cfgr, duration) in [
            (0, 41 * 2 * 9), // HSI 8 MHz
            (PLL72 | (2 << 14), 41 * 6),
            (PLL72 | (4 << 11) | (1 << 14), 41 * 2 * 4),
            (PLL72 | (8 << 4) | (3 << 14), 41 * 2 * 8),
        ] {
            let mcu = board(cfgr);
            mcu.periph_write(ADC1 + 16, 4, 3); // 28.5 sample + 12.5 conversion
            mcu.periph_write(ADC1 + 8, 4, START);
            assert_eq!(conversions(&mcu, duration - 1), [0, 0, 0]);
            assert_eq!(conversions(&mcu, 1), [1, 0, 0]);
        }
    }

    #[test]
    fn adc_board_stop_freezes_the_remaining_conversion() {
        let mcu = board(PLL72 | (2 << 14));
        mcu.periph_write(ADC1 + 8, 4, START);
        assert_eq!(conversions(&mcu, 12), [0; 3]);
        mcu.periph_write(0xe000_ed10, 4, 4);
        mcu.sys().cpu_sleeping.set(true);
        assert_eq!(conversions(&mcu, 72_000), [0; 3]);
        mcu.sys().cpu_sleeping.set(false);
        assert_eq!(conversions(&mcu, 71), [0; 3]);
        assert_eq!(conversions(&mcu, 1), [1, 0, 0]);
    }

    /// A continuous scan left running across STOP, then calibrated and
    /// started again, begins at rank 1. Otherwise the circular DMA buffer
    /// the firmware has just re-armed receives every rank rotated.
    #[test]
    fn adc_board_calibration_abandons_the_sequence_in_flight() {
        let mcu = board(PLL72 | (2 << 14));
        const CONTINUOUS: u32 = 1 | (1 << 1);
        mcu.periph_write(ADC1 + 0x2c, 4, 2 << 20); // three conversions
        mcu.periph_write(ADC1 + 0x34, 4, 1 | (2 << 5) | (3 << 10));
        mcu.periph_write(ADC1 + 8, 4, CONTINUOUS);
        mcu.periph_write(ADC1 + 8, 4, CONTINUOUS | (1 << 22));
        let first = |mcu: &Mcu| {
            mcu.step_batch(84); // one 1.5 + 12.5 cycle conversion at PCLK2/6
            let channels: Vec<u8> = mcu
                .take_events()
                .into_iter()
                .filter_map(|e| match e { VmEvent::AdcDone { chan, .. } => Some(chan), _ => None })
                .collect();
            channels
        };
        assert_eq!(first(&mcu), [1]);
        for bit in [3, 2] {
            mcu.periph_write(ADC1 + 8, 4, CONTINUOUS | (1 << bit));
        }
        mcu.periph_write(ADC1 + 8, 4, CONTINUOUS | (1 << 22));
        assert_eq!(first(&mcu), [1]);
    }

    #[test]
    fn adc_board_pa0_holds_the_mux_level_after_the_sample_window() {
        use crate::peripherals::gpio::AnalogMux;
        let mcu = board(PLL72 | (2 << 14));
        mcu.periph_write(0x4001_1404, 4, 0x4444_3434); // PD9, PD11 as outputs
        mcu.sys().p.gpio.borrow_mut().analog_mux = Some(AnalogMux {
            output: [0, 0], select: [[3, 9], [3, 11]], bank: None,
            levels: [[Some(1000), Some(2000), Some(3000), Some(4000)]; 2],
        });
        mcu.periph_write(ADC3 + 16, 4, 7);
        mcu.periph_write(ADC3 + 8, 4, START);
        // 239.5 ADC clocks sample + 12.5 converting, six board ticks each.
        assert_eq!(conversions(&mcu, 1437), [0; 3]);
        mcu.periph_write(0x4001_140c, 4, 1 << 9);
        assert_eq!(conversions(&mcu, 75), [0, 0, 1]);
        assert_eq!(mcu.periph_read(ADC3 + 0x4c, 4), 1000);
        mcu.periph_write(ADC3 + 8, 4, START);
        assert_eq!(conversions(&mcu, 1512), [0, 0, 1]);
        assert_eq!(mcu.periph_read(ADC3 + 0x4c, 4), 3000);
    }

    #[test]
    fn adc_board_uses_only_the_acquisition_time_for_the_capacitor() {
        let mcu = board(PLL72 | (2 << 14));
        mcu.gpio_set_analog(0, 0, 4095);
        mcu.adc_set_rc_tau(12);
        mcu.periph_write(ADC3 + 8, 4, START);
        assert_eq!(conversions(&mcu, 84), [0, 0, 1]);
        // 4095 * (1 - exp(-1.5 / 12)). The other 12.5 cycles hold the charge.
        assert_eq!(mcu.periph_read(ADC3 + 0x4c, 4), 481);
    }

    #[test]
    fn adc_board_continuous_scans_do_not_drift_with_batch_size() {
        for chunk in [128, 72_000] {
            let mcu = board(PLL72 | (2 << 14));
            for base in [ADC1, ADC3] {
                mcu.periph_write(base + 0x2c, 4, 6 << 20);
                mcu.periph_write(base + 0x30, 4, 6);
                mcu.periph_write(base + 0x34, 4, (1 << 5) | (2 << 10) | (3 << 15) | (4 << 20) | (5 << 25));
                let times = if base == ADC1 { 3 * 0o111111 } else { 0o777777 };
                mcu.periph_write(base + 16, 4, times | (7 << 18));
                mcu.periph_write(base + 8, 4, START | super::CONT);
            }
            // In 1 ms at 12 MHz: 12000 ADC clocks. ADC1 = 24 full scans
            // of 498 cycles plus one rank. ADC3 = 6 scans of 1764 plus 5.
            let mut sum = [0; 3];
            let mut remaining = 72_000;
            while remaining != 0 {
                let elapsed = remaining.min(chunk);
                let counts = conversions(&mcu, elapsed);
                for i in 0..3 { sum[i] += counts[i]; }
                remaining -= elapsed;
            }
            assert_eq!(sum, [169, 0, 47]);
        }
    }
}
