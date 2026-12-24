//! An output that only observes a pin: the buzzer (TIM8_CH3 on PC8) and
//! the LEDs (TIM13_CH1 PA6, TIM14_CH1 PA7, TIM3_CH3 PB0). It keeps what the
//! pin carried over time, as the timer drives it (a waveform) or as a plain
//! GPIO output (a level).

use super::{Device, Io};
use cortexsim_core::f4::{PinEvent, Wave, WaveEvent};

pub struct PwmOut {
    pub port: u8,
    pub pin: u8,
    pub wave: Wave,
    /// Every change: (time ps, what the pin carries from then).
    pub history: Vec<(u64, Wave)>,
}

/// The Elite's chime: a pulse on a second line starts each note, and the
/// tone line then keeps toggling at the note's frequency for good. So a note
/// sounds at the end of the pulse and dies away by itself; how long it is
/// heard is not known. INFERRED from what the firmware drives.
pub struct Chime {
    pub strike: (u8, u8),
    tone: PwmOut,
    /// When each note was struck (ps), and its frequency (Hz).
    pub notes: Vec<(u64, f64)>,
    struck: bool,
}

impl Chime {
    pub fn new(tone: (u8, u8), strike: (u8, u8)) -> Self {
        Chime { strike, tone: PwmOut::new(tone.0, tone.1), notes: Vec::new(), struck: false }
    }
    fn pulse(&mut self, t: u64, level: bool) {
        if self.struck && !level {
            self.notes.push((t, self.tone.freq_hz()));
        }
        self.struck = level;
    }
}

impl Device for Chime {
    fn pin(&mut self, io: &Io, e: &PinEvent) {
        self.tone.pin(io, e);
        if (e.port, e.pin) == self.strike {
            self.pulse(io.ps(e.cycle), e.level);
        }
    }
    fn wave(&mut self, io: &Io, e: &WaveEvent) {
        self.tone.wave(io, e);
        // A note whose tone starts right after its pulse.
        if let Some(n) = self.notes.last_mut().filter(|n| io.ps(e.cycle) <= n.0 + 1_000_000_000) {
            n.1 = self.tone.freq_hz();
        }
    }
}

fn toggling(w: &Wave) -> bool {
    matches!(*w, Wave::Periodic { period_ps, high_ps, .. } if high_ps > 0 && high_ps < period_ps)
}

impl PwmOut {
    pub fn new(port: u8, pin: u8) -> Self {
        PwmOut { port, pin, wave: Wave::Level(false), history: vec![(0, Wave::Level(false))] }
    }
    /// A tone (or a dimmed LED): the pin toggles.
    pub fn toggling(&self) -> bool {
        toggling(&self.wave)
    }
    pub fn freq_hz(&self) -> f64 {
        if self.toggling() { self.wave.freq_hz() } else { 0.0 }
    }
    /// Mean level: 0..=1 (LED brightness for an active-high LED).
    pub fn duty(&self) -> f64 {
        self.wave.duty()
    }
    /// Time the pin toggled within [t0, t1).
    pub fn toggling_ps(&self, t0: u64, t1: u64) -> u64 {
        let mut total = 0;
        for (i, (t, w)) in self.history.iter().enumerate() {
            let end = self.history.get(i + 1).map_or(u64::MAX, |n| n.0);
            let (a, b) = ((*t).max(t0), end.min(t1));
            if b > a && toggling(w) {
                total += b - a;
            }
        }
        total
    }
    fn set(&mut self, t: u64, w: Wave) {
        if w != self.wave {
            self.wave = w;
            self.history.push((t, w));
        }
    }
}

impl Device for PwmOut {
    fn pin(&mut self, io: &Io, e: &PinEvent) {
        if (e.port, e.pin) == (self.port, self.pin) {
            self.set(io.ps(e.cycle), Wave::Level(e.level));
        }
    }
    fn wave(&mut self, io: &Io, e: &WaveEvent) {
        if (e.port, e.pin) == (self.port, self.pin) {
            self.set(io.ps(e.cycle), e.wave);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_note_needs_the_pulse_on_the_second_line() {
        let mut c = Chime::new((0, 7), (0, 1));
        let tone = |period_ps| Wave::Periodic { rise_ps: 0, period_ps, high_ps: period_ps / 2 };
        c.tone.set(5, tone(500_000_000));
        assert!(c.notes.is_empty(), "the tone alone is silent");
        c.pulse(10, true);
        assert!(c.notes.is_empty());
        c.pulse(20, false);
        assert_eq!(c.notes, [(20, 2000.0)]);
        c.pulse(30, false);
        assert_eq!(c.notes.len(), 1);
    }
}
