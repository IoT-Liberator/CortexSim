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
    /// The pin carries `w` from time `t` (ps) on; the [`Device`] methods call
    /// this, and a composite observer's tests may.
    pub fn set(&mut self, t: u64, w: Wave) {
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
    fn it_keeps_each_change_and_the_time_the_pin_toggled() {
        let mut o = PwmOut::new(0, 7);
        let tone = Wave::Periodic { rise_ps: 0, period_ps: 500_000_000, high_ps: 125_000_000 };
        assert!(!o.toggling());
        o.set(10, tone);
        o.set(15, tone);
        assert!(o.toggling());
        assert_eq!((o.freq_hz(), o.duty()), (2000.0, 0.25));
        o.set(30, Wave::Level(true));
        assert_eq!((o.freq_hz(), o.duty()), (0.0, 1.0));
        assert_eq!(o.history.len(), 3);
        assert_eq!(o.toggling_ps(0, 100), 20);
        assert_eq!(o.toggling_ps(20, 25), 5);
    }
}
