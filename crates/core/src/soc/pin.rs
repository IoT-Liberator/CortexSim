//! Pin levels and waveforms as a board sees them.

/// A change of a GPIO output level.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PinEvent {
    pub cycle: u64,
    pub port: u8,
    pub pin: u8,
    pub level: bool,
}

/// What a pin carries: a steady level, or a periodic waveform (a timer
/// channel in PWM mode). Times are picoseconds of virtual time.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Wave {
    Level(bool),
    /// High for `high_ps` from each rising edge, one every `period_ps`,
    /// one of them at `rise_ps`.
    Periodic { rise_ps: u64, period_ps: u64, high_ps: u64 },
}

impl Wave {
    pub fn freq_hz(&self) -> f64 {
        match *self {
            Wave::Periodic { period_ps, .. } if period_ps > 0 => 1e12 / period_ps as f64,
            _ => 0.0,
        }
    }
    /// Fraction of time high (0..=1).
    pub fn duty(&self) -> f64 {
        match *self {
            Wave::Level(l) => f64::from(u8::from(l)),
            Wave::Periodic { period_ps, high_ps, .. } => high_ps as f64 / period_ps.max(1) as f64,
        }
    }
    /// Level at time `t_ps` (not before the wave started).
    pub fn level_at(&self, t_ps: u64) -> bool {
        match *self {
            Wave::Level(l) => l,
            Wave::Periodic { rise_ps, period_ps, high_ps } => {
                let p = period_ps.max(1);
                let d = (t_ps as i128 - rise_ps as i128).rem_euclid(p as i128) as u64;
                d < high_ps
            }
        }
    }
}

/// A change of what a timer-capable pin carries.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct WaveEvent {
    pub cycle: u64,
    pub port: u8,
    pub pin: u8,
    pub wave: Wave,
}
