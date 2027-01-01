//! What a run did, as a consumer of [`crate::Devices::deliver`] keeps it:
//! the serial bytes by USART, and a fingerprint two runs can be compared by.

use crate::driver::Output;
use cortexsim_core::soc::{Wave, WaveEvent};

/// Deterministic run fingerprint: FNV-1a over every serial byte (port,
/// cycle, value), every pin change (cycle, port, pin, level) and every
/// waveform change.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Trace {
    pub hash: u64,
    pub events: u64,
}

impl Trace {
    pub fn new() -> Self {
        Trace { hash: 0xCBF2_9CE4_8422_2325, events: 0 }
    }
    /// One event, as the words that describe it.
    pub fn add(&mut self, words: &[u64]) {
        for w in words {
            for b in w.to_le_bytes() {
                self.hash = (self.hash ^ b as u64).wrapping_mul(0x0000_0100_0000_01B3);
            }
        }
        self.events += 1;
    }
}

/// Put what the chip did into the trace, and its serial bytes into `serial`
/// under their USART's index, which `serial` must reach.
pub fn record(trace: &mut Trace, serial: &mut [Vec<(u64, u8)>], o: &Output) {
    match *o {
        Output::Uart { port, byte } => {
            trace.add(&[port as u64, byte.cycle, byte.byte as u64]);
            serial[port].push((byte.cycle, byte.byte));
        }
        Output::Pin(e) => trace.add(&[0x100 | e.port as u64, e.cycle, e.pin as u64, e.level as u64]),
        Output::Wave(e) => trace.add(&wave_words(e)),
    }
}

/// The words of a waveform change.
pub fn wave_words(e: &WaveEvent) -> [u64; 5] {
    let (a, b, c) = match e.wave {
        Wave::Level(l) => (u64::from(l), 0, 0),
        Wave::Periodic { rise_ps, period_ps, high_ps } => (rise_ps, period_ps, high_ps),
    };
    [0x200 | (e.port as u64) << 4 | e.pin as u64, e.cycle, a, b, c]
}

#[cfg(test)]
mod tests {
    use super::*;
    use cortexsim_core::soc::{PinEvent, UartByte};

    #[test]
    fn a_trace_is_fnv_1a_over_the_words_of_each_event() {
        let mut t = Trace::new();
        t.add(&[]);
        assert_eq!(t, Trace { hash: 0xCBF2_9CE4_8422_2325, events: 1 });
        // FNV-1a of eight zero bytes.
        t.add(&[0]);
        assert_eq!(t, Trace { hash: 0xA8C7_F832_281A_39C5, events: 2 });
    }

    #[test]
    fn each_output_is_recorded_by_its_words_and_bytes_are_kept_by_usart() {
        let (pin, wave) = (
            PinEvent { cycle: 3, port: 1, pin: 4, level: true },
            WaveEvent { cycle: 5, port: 2, pin: 8, wave: Wave::Periodic { rise_ps: 10, period_ps: 20, high_ps: 7 } },
        );
        let (mut got, mut serial) = (Trace::new(), vec![Vec::new(); 3]);
        record(&mut got, &mut serial, &Output::Uart { port: 2, byte: UartByte { cycle: 9, byte: 7 } });
        record(&mut got, &mut serial, &Output::Pin(&pin));
        record(&mut got, &mut serial, &Output::Wave(&wave));
        let mut want = Trace::new();
        for words in [&[2, 9, 7][..], &[0x101, 3, 4, 1], &[0x228, 5, 10, 20, 7]] {
            want.add(words);
        }
        assert_eq!(got, want);
        assert_eq!(serial, [vec![], vec![], vec![(9, 7)]]);
    }
}
