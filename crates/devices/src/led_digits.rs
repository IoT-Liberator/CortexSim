//! A driver for LED digits behind a bit-banged line, with the command set
//! that the TM1628 family shares: 0x03 and the like choose the display
//! mode, 0x40 writes with a counting address, 0x44 to a fixed one, 0xC0+n
//! sets the address and data bytes follow, 0x88+level switches the display
//! on. 14 bytes of segment data. The parts on the boards are not
//! identified; only what the firmware sends to them is known.
//!
//! Two framings:
//! - [`Wires::Two`]: clock and data. Data falling while the clock is high
//!   starts a frame, rising ends it; bytes go most significant bit first
//!   with a ninth clock, which the driver may answer. This model does not
//!   drive the line.
//! - [`Wires::Three`]: strobe, clock and data. A frame lasts while the
//!   strobe is low; bytes go least significant bit first. Reading keys is
//!   not modelled and counts as an unknown command.
//!
//! Bits are taken on the rising clock edge. The first byte of a frame is a
//! command; what follows an address command is data.

use super::{Device, Io};
use cortexsim_core::f4::PinEvent;

type Pin = (u8, u8);

/// Bytes of segment data.
pub const RAM: usize = 14;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Wires {
    Two { clock: Pin, data: Pin },
    Three { strobe: Pin, clock: Pin, data: Pin },
}

impl Wires {
    pub fn pins(&self) -> Vec<Pin> {
        match *self {
            Wires::Two { clock, data } => vec![clock, data],
            Wires::Three { strobe, clock, data } => vec![strobe, clock, data],
        }
    }
}

pub struct LedDigits {
    wires: Wires,
    clock: bool,
    data: bool,
    /// Inside a frame: the bits of the byte so far, and how many bytes came.
    frame: Option<(u32, u32, usize)>,
    address: usize,
    fixed_address: bool,
    pub ram: [u8; RAM],
    pub on: bool,
    /// Brightness step, 0 to 7.
    pub level: u8,
    /// Low bits of the last display mode command.
    pub mode: u8,
    pub frames: u64,
    pub data_bytes: u64,
    pub unknown_commands: u64,
    /// Data bytes with no address command ahead of them, or beyond the RAM.
    pub ignored_bytes: u64,
}

impl LedDigits {
    /// The lines rest high.
    pub fn new(wires: Wires) -> Self {
        LedDigits {
            wires,
            clock: true,
            data: true,
            frame: None,
            address: RAM,
            fixed_address: false,
            ram: [0; RAM],
            on: false,
            level: 0,
            mode: 0,
            frames: 0,
            data_bytes: 0,
            unknown_commands: 0,
            ignored_bytes: 0,
        }
    }

    /// The supply went: off and dark. A real part's RAM is undefined then.
    pub fn power_cut(&mut self) {
        let old = std::mem::replace(self, LedDigits::new(self.wires));
        self.frames = old.frames;
        self.data_bytes = old.data_bytes;
        self.unknown_commands = old.unknown_commands;
        self.ignored_bytes = old.ignored_bytes;
    }

    fn start(&mut self) {
        self.frame = Some((0, 0, 0));
        self.address = RAM;
        self.frames += 1;
    }

    /// A line changed to `level`.
    fn line(&mut self, pin: Pin, level: bool) {
        match self.wires {
            Wires::Two { clock, data } => {
                if pin == clock && level != self.clock {
                    self.clock = level;
                    if level {
                        self.bit();
                    }
                } else if pin == data && level != self.data {
                    self.data = level;
                    if self.clock {
                        // Start and stop.
                        if level { self.frame = None } else { self.start() }
                    }
                }
            }
            Wires::Three { strobe, clock, data } => {
                if pin == strobe {
                    if level { self.frame = None } else { self.start() }
                } else if pin == clock && level != self.clock {
                    self.clock = level;
                    if level {
                        self.bit();
                    }
                } else if pin == data {
                    self.data = level;
                }
            }
        }
    }

    /// A rising clock edge.
    fn bit(&mut self) {
        let Some((byte, n, count)) = self.frame else { return };
        let d = self.data as u32;
        let (byte, last) = match self.wires {
            Wires::Two { .. } => (if n < 8 { byte << 1 | d } else { byte }, 9),
            Wires::Three { .. } => (byte | d << n, 8),
        };
        self.frame = Some(if n + 1 == last { (0, 0, count + 1) } else { (byte, n + 1, count) });
        // Two wires: the byte is there with its eighth bit.
        if n + 1 == 8 {
            if count == 0 { self.command(byte as u8) } else { self.store(byte as u8) }
        }
    }

    fn command(&mut self, c: u8) {
        match c >> 6 {
            0 if c < 8 => self.mode = c,
            1 if matches!(c, 0x40 | 0x44) => self.fixed_address = c == 0x44,
            2 if c < 0x90 => {
                self.on = c & 8 != 0;
                self.level = c & 7;
            }
            3 if usize::from(c & 0x3F) < RAM => self.address = usize::from(c & 0x3F),
            _ => self.unknown_commands += 1,
        }
    }

    fn store(&mut self, b: u8) {
        if self.address >= RAM {
            self.ignored_bytes += 1;
            return;
        }
        self.ram[self.address] = b;
        self.data_bytes += 1;
        if !self.fixed_address {
            self.address += 1;
        }
    }
}

impl Device for LedDigits {
    fn pin(&mut self, _io: &Io, e: &PinEvent) {
        self.line((e.port, e.pin), e.level);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const S: Pin = (1, 1);
    const C: Pin = (1, 2);
    const D: Pin = (1, 3);

    fn two(d: &mut LedDigits, bytes: &[u8]) {
        d.line(D, false);
        for b in bytes {
            for i in (0..8).rev().map(Some).chain([None]) {
                d.line(C, false);
                d.line(D, i.is_some_and(|i| b >> i & 1 != 0));
                d.line(C, true);
            }
        }
        d.line(C, false);
        d.line(D, false);
        d.line(C, true);
        d.line(D, true);
    }

    fn three(d: &mut LedDigits, bytes: &[u8]) {
        d.line(S, false);
        for b in bytes {
            for i in 0..8 {
                d.line(C, false);
                d.line(D, b >> i & 1 != 0);
                d.line(C, true);
            }
        }
        d.line(S, true);
    }

    fn both(check: impl Fn(&mut LedDigits, &dyn Fn(&mut LedDigits, &[u8]))) {
        check(&mut LedDigits::new(Wires::Two { clock: C, data: D }), &two);
        check(&mut LedDigits::new(Wires::Three { strobe: S, clock: C, data: D }), &three);
    }

    #[test]
    fn a_whole_picture_with_a_counting_address() {
        both(|d, send| {
            let picture: Vec<u8> = (0..14).map(|i| 0x81 + i).collect();
            send(d, &[0x03]);
            send(d, &[0x40]);
            send(d, &[&[0xC0][..], &picture].concat());
            assert!(!d.on);
            send(d, &[0x8D]);
            assert_eq!((d.mode, d.on, d.level, d.ram.to_vec()), (3, true, 5, picture));
            assert_eq!((d.frames, d.data_bytes, d.unknown_commands, d.ignored_bytes), (4, 14, 0, 0));
            send(d, &[0x87]);
            assert_eq!((d.on, d.level), (false, 7));
        });
    }

    #[test]
    fn a_fixed_address_stays() {
        both(|d, send| {
            send(d, &[0x44]);
            send(d, &[0xC5, 0x11, 0x22]);
            assert_eq!((d.ram[5], d.ram[6]), (0x22, 0));
        });
    }

    #[test]
    fn what_it_does_not_know_is_counted() {
        both(|d, send| {
            // Key scan, an address beyond the RAM, data without an address,
            // data beyond the end.
            send(d, &[0x42]);
            send(d, &[0xCE, 1]);
            send(d, &[0x40, 1]);
            assert_eq!((d.unknown_commands, d.ignored_bytes, d.data_bytes), (2, 2, 0));
            send(d, &[0xCD, 1, 2]);
            assert_eq!((d.ram[13], d.ignored_bytes, d.data_bytes), (1, 3, 1));
        });
    }

    #[test]
    fn a_frame_cut_short_leaves_nothing_behind() {
        both(|d, send| {
            // Half a byte, then the end of the frame.
            d.line(if matches!(d.wires, Wires::Two { .. }) { D } else { S }, false);
            for _ in 0..4 {
                d.line(C, false);
                d.line(D, true);
                d.line(C, true);
            }
            d.line(C, false);
            d.line(D, false);
            d.line(C, true);
            d.line(D, true);
            d.line(S, true);
            send(d, &[0x40]);
            send(d, &[0xC1, 0xA5]);
            assert_eq!((d.ram[1], d.unknown_commands), (0xA5, 0));
        });
    }
}
