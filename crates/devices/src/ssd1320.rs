//! SSD1320 OLED controller on SPI (4-wire): CS low selects, D/C high is
//! data, RES# low resets. 160x160 pixels of 4 bits, two to a byte with the
//! left one in the high nibble (80 byte columns); window addressing
//! (0x21/0x22) with horizontal or vertical increment (0x20).
//!
//! The command table was not available: the commands, their parameter
//! counts and their meaning are INFERRED from what a host driver of one
//! such panel sends. Any other command byte is counted in
//! `unknown_commands`. Which part of the RAM a panel shows is the
//! consumer's ([`Ssd1320::ram_frame`]).

use super::{Device, Io};
use cortexsim_core::f4::{PinEvent, SpiDevice};
use cortexsim_core::system::System;

pub const COLUMNS: usize = 80;
pub const ROWS: usize = 160;

pub struct Ssd1320 {
    /// (port, pin) of chip select, data/command and reset.
    pub cs: (u8, u8),
    pub dc: (u8, u8),
    pub reset: (u8, u8),
    pub ram: Vec<u8>,
    pub on: bool,
    pub contrast: u8,
    pub mux: u8,
    /// 0xA4 RAM, 0xA5 all on; 0xA6 normal, 0xA7 inverse.
    pub all_on: bool,
    pub inverse: bool,
    vertical: bool,
    /// Window: first and last byte column, first and last row.
    pub col: (u8, u8),
    pub row: (u8, u8),
    at: (u8, u8),
    pending: u8,
    argc: usize,
    args: Vec<u8>,
    in_reset: bool,
    // Observations.
    pub data_bytes: u64,
    pub cmd_bytes: u64,
    /// The first command bytes (at most 96).
    pub cmd_log: Vec<u8>,
    /// Times the window was filled to its last byte.
    pub windows_filled: u64,
    pub unknown_commands: u64,
    pub ignored_bytes: u64,
    pub resets: u64,
}

impl Ssd1320 {
    pub fn new(cs: (u8, u8), dc: (u8, u8), reset: (u8, u8)) -> Self {
        Ssd1320 {
            cs,
            dc,
            reset,
            ram: vec![0; COLUMNS * ROWS],
            on: false,
            contrast: 0x7F,
            mux: 159,
            all_on: false,
            inverse: false,
            vertical: false,
            col: (0, COLUMNS as u8 - 1),
            row: (0, ROWS as u8 - 1),
            at: (0, 0),
            pending: 0,
            argc: 0,
            args: vec![],
            in_reset: false,
            data_bytes: 0,
            cmd_bytes: 0,
            cmd_log: vec![],
            windows_filled: 0,
            unknown_commands: 0,
            ignored_bytes: 0,
            resets: 0,
        }
    }

    /// RES# low: registers to their reset values, the RAM stays.
    fn reset_registers(&mut self) {
        (self.on, self.contrast, self.mux) = (false, 0x7F, 159);
        (self.all_on, self.inverse, self.vertical) = (false, false, false);
        self.col = (0, COLUMNS as u8 - 1);
        self.row = (0, ROWS as u8 - 1);
        self.at = (0, 0);
        self.argc = 0;
        self.args.clear();
    }

    /// A panel's window into the RAM as 8-bit gray (level * 17): rows
    /// `0..rows` of the `columns` byte columns from `col0` on, so
    /// `2 * columns` pixels wide.
    ///
    /// # Panics
    /// If the window does not lie inside the RAM.
    pub fn ram_frame(&self, col0: usize, columns: usize, rows: usize) -> Vec<u8> {
        let fits = col0.checked_add(columns).is_some_and(|end| end <= COLUMNS) && rows <= ROWS;
        assert!(fits, "window of {columns} columns from {col0} and {rows} rows is outside the {COLUMNS}x{ROWS} RAM");
        (0..rows)
            .flat_map(|y| (0..columns).map(move |c| (y, c)))
            .flat_map(|(y, c)| {
                let b = self.ram[y * COLUMNS + col0 + c];
                [(b >> 4) * 17, (b & 15) * 17]
            })
            .collect()
    }

    fn data(&mut self, b: u8) {
        self.data_bytes += 1;
        let (c, r) = self.at;
        if (c as usize) < COLUMNS && (r as usize) < ROWS {
            self.ram[r as usize * COLUMNS + c as usize] = b;
        }
        let (next_col, next_row) = (c >= self.col.1, r >= self.row.1);
        self.windows_filled += u64::from(next_col && next_row);
        let step_col = if next_col { self.col.0 } else { c + 1 };
        let step_row = if next_row { self.row.0 } else { r + 1 };
        self.at = if self.vertical {
            (if next_row { step_col } else { c }, step_row)
        } else {
            (step_col, if next_col { step_row } else { r })
        };
    }

    fn command(&mut self, b: u8) {
        self.cmd_bytes += 1;
        if self.cmd_log.len() < 96 {
            self.cmd_log.push(b);
        }
        if self.argc > 0 {
            self.args.push(b);
            self.argc -= 1;
            if self.argc == 0 {
                self.apply();
            }
            return;
        }
        self.pending = b;
        self.args.clear();
        match b {
            0x21 | 0x22 => self.argc = 2,
            0x20 | 0x25 | 0x81 | 0xA2 | 0xA8 | 0xAD | 0xBC | 0xD3 | 0xD5 | 0xD9 | 0xDA | 0xDB | 0xFD => self.argc = 1,
            0xA4 | 0xA5 => self.all_on = b & 1 != 0,
            0xA6 | 0xA7 => self.inverse = b & 1 != 0,
            0xAE | 0xAF => self.on = b & 1 != 0,
            // Segment and scan direction, linear gray scale: accepted, no
            // effect on the RAM.
            0xA0 | 0xA1 | 0xC0 | 0xC8 | 0xBF => {}
            _ => self.unknown_commands += 1,
        }
    }

    fn apply(&mut self) {
        let a = &self.args;
        match self.pending {
            0x20 => self.vertical = a[0] & 1 != 0,
            0x21 => {
                self.col = (a[0], a[1]);
                self.at.0 = a[0];
            }
            0x22 => {
                self.row = (a[0], a[1]);
                self.at.1 = a[0];
            }
            0x81 => self.contrast = a[0],
            0xA8 => self.mux = a[0],
            _ => {}
        }
    }
}

impl SpiDevice for Ssd1320 {
    fn transfer(&mut self, sys: &System, mosi: u8) -> u8 {
        let f4 = &sys.p.f4;
        if self.in_reset || f4.level(self.cs.0, self.cs.1) {
            self.ignored_bytes += 1;
        } else if f4.level(self.dc.0, self.dc.1) {
            self.data(mosi);
        } else {
            self.command(mosi);
        }
        0
    }
}

impl Device for Ssd1320 {
    fn pin(&mut self, _io: &Io, e: &PinEvent) {
        if (e.port, e.pin) == self.reset {
            if !e.level && !self.in_reset {
                self.resets += 1;
                self.reset_registers();
            }
            self.in_reset = !e.level;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_window_wraps_and_the_frame_starts_at_its_column() {
        let mut s = Ssd1320::new((1, 12), (1, 14), (2, 6));
        for c in [0x20, 0, 0x21, 16, 17, 0x22, 0, 1, 0x81, 0x50, 0xAF] {
            s.command(c);
        }
        for d in [0x12, 0x34, 0x56, 0x78] {
            s.data(d);
        }
        assert_eq!((s.windows_filled, s.contrast, s.on, s.unknown_commands), (1, 0x50, true, 0));
        assert_eq!(s.ram[COLUMNS + 17], 0x78);
        let f = s.ram_frame(16, 64, 2);
        assert_eq!((f.len(), f[0], f[3], f[128]), (256, 17, 4 * 17, 5 * 17));
        assert_eq!(s.ram_frame(17, 1, 2), [3 * 17, 4 * 17, 7 * 17, 8 * 17]);
        s.data(0x9A);
        assert_eq!(s.ram[16], 0x9A, "back at the start");
        // Vertical increment.
        s.command(0x20);
        s.command(1);
        s.at = (16, 0);
        s.data(1);
        s.data(2);
        s.data(3);
        assert_eq!((s.ram[16], s.ram[COLUMNS + 16], s.ram[17]), (1, 2, 3));
    }

    #[test]
    fn a_frame_window_outside_the_ram_is_refused() {
        let s = Ssd1320::new((1, 12), (1, 14), (2, 6));
        assert_eq!(s.ram_frame(16, 64, ROWS).len(), 128 * ROWS, "up to the edge");
        for (col0, columns, rows) in [(17, 64, 1), (COLUMNS, 1, 1), (0, 1, ROWS + 1), (usize::MAX, 2, 1)] {
            let r = std::panic::catch_unwind(|| s.ram_frame(col0, columns, rows));
            assert!(r.is_err(), "{col0} {columns} {rows}");
        }
    }
}
