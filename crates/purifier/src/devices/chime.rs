//! A chime made of two lines: a tone, observed with [`PwmOut`], and a
//! strike that starts each note.

use super::{Device, Io, PwmOut};
use cortexsim_core::f4::{PinEvent, WaveEvent};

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

#[cfg(test)]
mod tests {
    use super::*;
    use cortexsim_core::chip::STM32F412RE;
    use cortexsim_core::f4::Wave;
    use cortexsim_core::mcu::Mcu;

    #[test]
    fn a_note_needs_the_pulse_on_the_second_line() {
        let m = Mcu::new(&STM32F412RE);
        let io = Io::new(&m.sys);
        let mut c = Chime::new((0, 7), (0, 1));
        let tone = |period_ps| Wave::Periodic { rise_ps: 0, period_ps, high_ps: period_ps / 2 };
        let strike = |cycle, level| PinEvent { cycle, port: 0, pin: 1, level };
        c.wave(&io, &WaveEvent { cycle: 5, port: 0, pin: 7, wave: tone(500_000_000) });
        assert!(c.notes.is_empty(), "the tone alone is silent");
        c.pin(&io, &strike(10, true));
        assert!(c.notes.is_empty());
        c.pin(&io, &strike(20, false));
        assert_eq!(c.notes, [(io.ps(20), 2000.0)]);
        c.pin(&io, &strike(30, false));
        assert_eq!(c.notes.len(), 1);
    }
}
