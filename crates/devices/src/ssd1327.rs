//! SSD1327 OLED controller on SPI (4-wire): CS low selects, D/C high is
//! data, RES# low resets. 128x128 4-bit display RAM, two pixels a byte
//! with the left pixel in the high nibble; window addressing (0x15/0x75)
//! with horizontal or vertical increment (remap bit 2), and the state a
//! host sets: on/off, contrast, remap, start line, offset, multiplex,
//! display mode. Commands with parameters are parsed by their parameter
//! count (datasheet command table); unknown commands are counted. 0xCB is
//! not in that table; firmware of these boards sends it once among the
//! set-up commands, and here it does nothing (INFERRED: no parameter).
//!
//! Views: [`Ssd1327::ram_frame`] is the RAM as the host addresses it (what
//! the firmware repository's goldens hold); [`Ssd1327::panel_frame`] is
//! what the panel shows with power, display mode, start line and
//! multiplex applied. [`png_gray8`] and [`read_png_gray8`] write
//! and read 8-bit gray PNGs without a compression library (stored deflate
//! blocks, as the goldens are written).

use super::{Device, Io};
use cortexsim_core::f4::{PinEvent, SpiDevice};
use cortexsim_core::system::System;

pub struct Ssd1327 {
    /// (port, pin) of chip select, data/command and reset.
    pub cs: (u8, u8),
    pub dc: (u8, u8),
    pub reset: (u8, u8),
    pub ram: Vec<u8>,
    pub on: bool,
    pub contrast: u8,
    pub remap: u8,
    pub start_line: u8,
    pub offset: u8,
    pub mux: u8,
    pub mode: u8,
    pub col_start: u8,
    pub col_end: u8,
    pub row_start: u8,
    pub row_end: u8,
    col: u8,
    row: u8,
    pending: u8,
    argc: usize,
    args: Vec<u8>,
    in_reset: bool,
    // Observations.
    pub data_bytes: u64,
    pub cmd_bytes: u64,
    pub unknown_commands: u64,
    pub ignored_bytes: u64,
    pub resets: u64,
}

impl Ssd1327 {
    pub fn new(cs: (u8, u8), dc: (u8, u8), reset: (u8, u8)) -> Self {
        let mut s = Ssd1327 {
            cs,
            dc,
            reset,
            ram: vec![0; 128 * 64],
            on: false,
            contrast: 0x7F,
            remap: 0,
            start_line: 0,
            offset: 0,
            mux: 127,
            mode: 0xA4,
            col_start: 0,
            col_end: 63,
            row_start: 0,
            row_end: 127,
            col: 0,
            row: 0,
            pending: 0,
            argc: 0,
            args: vec![],
            in_reset: false,
            data_bytes: 0,
            cmd_bytes: 0,
            unknown_commands: 0,
            ignored_bytes: 0,
            resets: 0,
        };
        s.reset_registers();
        s
    }

    /// RES# low: registers to their reset values (RAM is left as it was;
    /// the datasheet does not clear it).
    fn reset_registers(&mut self) {
        self.on = false;
        self.contrast = 0x7F;
        self.remap = 0;
        self.start_line = 0;
        self.offset = 0;
        self.mux = 127;
        self.mode = 0xA4;
        self.col_start = 0;
        self.col_end = 63;
        self.row_start = 0;
        self.row_end = 127;
        self.col = 0;
        self.row = 0;
        self.argc = 0;
        self.args.clear();
    }

    /// Gray level 0-15 of RAM pixel (x, y) as the host addresses it.
    pub fn gray(&self, x: usize, y: usize) -> u8 {
        let b = self.ram[(y & 127) * 64 + ((x >> 1) & 63)];
        if x & 1 == 0 { b >> 4 } else { b & 15 }
    }

    /// Rows 0..h of the RAM as 8-bit gray (level * 17), 128 wide.
    pub fn ram_frame(&self, h: usize) -> Vec<u8> {
        let mut out = Vec::with_capacity(128 * h);
        for y in 0..h {
            for x in 0..128 {
                out.push(self.gray(x, y) * 17);
            }
        }
        out
    }

    pub fn lit_pixels(&self, h: usize) -> usize {
        self.ram_frame(h).iter().filter(|&&p| p != 0).count()
    }

    /// What the panel shows: `mux + 1` rows of 128 pixels from RAM row
    /// `start_line` on, 8-bit gray, all black when off, display mode
    /// applied (all on, all off, inverse). Remap and display offset are
    /// how the panel's COM and segment lines are wired to the controller;
    /// the 3H panel's wiring is not documented, so this view assumes the
    /// wiring matches the stock settings (remap 0x42, offset 0x60) and
    /// shows the rows as the host addressed them. Contrast is not applied.
    pub fn panel_frame(&self) -> Vec<u8> {
        let rows = self.mux as usize + 1;
        let mut out = vec![0u8; 128 * rows];
        if !self.on {
            return out;
        }
        for r in 0..rows {
            let ram_row = (r + self.start_line as usize) & 127;
            for x in 0..128 {
                let level = self.gray(x, ram_row);
                out[r * 128 + x] = match self.mode {
                    0xA5 => 255,
                    0xA6 => 0,
                    0xA7 => (15 - level) * 17,
                    _ => level * 17,
                };
            }
        }
        out
    }

    fn data(&mut self, b: u8) {
        self.data_bytes += 1;
        self.ram[(self.row as usize & 127) * 64 + (self.col as usize & 63)] = b;
        if self.remap & 0x04 != 0 {
            self.row = self.row.wrapping_add(1);
            if self.row > self.row_end {
                self.row = self.row_start;
                self.col = self.col.wrapping_add(1);
                if self.col > self.col_end {
                    self.col = self.col_start;
                }
            }
        } else {
            self.col = self.col.wrapping_add(1);
            if self.col > self.col_end {
                self.col = self.col_start;
                self.row = self.row.wrapping_add(1);
                if self.row > self.row_end {
                    self.row = self.row_start;
                }
            }
        }
    }

    fn command(&mut self, b: u8) {
        self.cmd_bytes += 1;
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
            0x15 | 0x75 => self.argc = 2,
            0x81 | 0xA0 | 0xA1 | 0xA2 | 0xA8 | 0xAB | 0xB1 | 0xB3 | 0xB6 | 0xBC | 0xBE | 0xD5 | 0xFD => self.argc = 1,
            0xB8 => self.argc = 15,
            0x26 | 0x27 => self.argc = 7,
            0xAE => self.on = false,
            0xAF => self.on = true,
            0xA4..=0xA7 => self.mode = b,
            0xB9 | 0xE3 | 0x2E | 0x2F | 0xCB => {}
            _ => self.unknown_commands += 1,
        }
    }

    fn apply(&mut self) {
        let a = &self.args;
        match self.pending {
            0x15 => {
                self.col_start = a[0] & 63;
                self.col_end = a[1] & 63;
                self.col = self.col_start;
            }
            0x75 => {
                self.row_start = a[0] & 127;
                self.row_end = a[1] & 127;
                self.row = self.row_start;
            }
            0x81 => self.contrast = a[0],
            0xA0 => self.remap = a[0],
            0xA1 => self.start_line = a[0] & 127,
            0xA2 => self.offset = a[0] & 127,
            0xA8 => self.mux = a[0] & 127,
            _ => {}
        }
    }

    /// The register and RAM snapshot of the Renode model: 8 state bytes,
    /// then the RAM.
    pub fn snapshot(&self) -> Vec<u8> {
        let mut v = vec![self.on as u8, self.contrast, self.remap, self.start_line, self.offset, self.mode, self.mux, 0];
        v.extend_from_slice(&self.ram);
        v
    }
}

impl SpiDevice for Ssd1327 {
    fn transfer(&mut self, sys: &System, mosi: u8) -> u8 {
        let f4 = &sys.p.f4;
        if self.in_reset || f4.level(self.cs.0, self.cs.1) {
            self.ignored_bytes += 1;
            return 0;
        }
        if f4.level(self.dc.0, self.dc.1) {
            self.data(mosi);
        } else {
            self.command(mosi);
        }
        0
    }
}

impl Device for Ssd1327 {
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

fn crc32(data: &[u8]) -> u32 {
    let mut c = !0u32;
    for &b in data {
        c ^= b as u32;
        for _ in 0..8 {
            c = if c & 1 != 0 { (c >> 1) ^ 0xEDB8_8320 } else { c >> 1 };
        }
    }
    !c
}

fn adler32(data: &[u8]) -> u32 {
    let (mut a, mut b) = (1u32, 0u32);
    for &d in data {
        a = (a + d as u32) % 65521;
        b = (b + a) % 65521;
    }
    b << 16 | a
}

/// An 8-bit gray PNG (zlib with stored blocks).
pub fn png_gray8(w: usize, h: usize, pixels: &[u8]) -> Vec<u8> {
    let mut raw = Vec::with_capacity((w + 1) * h);
    for y in 0..h {
        raw.push(0);
        raw.extend_from_slice(&pixels[y * w..(y + 1) * w]);
    }
    let mut z = vec![0x78, 0x01];
    let mut chunks = raw.chunks(65535).peekable();
    while let Some(c) = chunks.next() {
        z.push(chunks.peek().is_none() as u8);
        z.extend_from_slice(&(c.len() as u16).to_le_bytes());
        z.extend_from_slice(&(!(c.len() as u16)).to_le_bytes());
        z.extend_from_slice(c);
    }
    z.extend_from_slice(&adler32(&raw).to_be_bytes());
    let mut out = b"\x89PNG\r\n\x1a\n".to_vec();
    let mut chunk = |kind: &[u8], body: &[u8]| {
        out.extend_from_slice(&(body.len() as u32).to_be_bytes());
        let mut kb = kind.to_vec();
        kb.extend_from_slice(body);
        out.extend_from_slice(&kb);
        out.extend_from_slice(&crc32(&kb).to_be_bytes());
    };
    let mut ihdr = vec![];
    ihdr.extend_from_slice(&(w as u32).to_be_bytes());
    ihdr.extend_from_slice(&(h as u32).to_be_bytes());
    ihdr.extend_from_slice(&[8, 0, 0, 0, 0]);
    chunk(b"IHDR", &ihdr);
    chunk(b"IDAT", &z);
    chunk(b"IEND", &[]);
    out
}

/// Read an 8-bit gray PNG written with stored deflate blocks and filter 0
/// (the goldens' encoding). None for anything else.
pub fn read_png_gray8(data: &[u8]) -> Option<(usize, usize, Vec<u8>)> {
    if !data.starts_with(b"\x89PNG\r\n\x1a\n") {
        return None;
    }
    let (mut pos, mut idat, mut size) = (8, vec![], None);
    while pos + 8 <= data.len() {
        let len = u32::from_be_bytes(data[pos..pos + 4].try_into().ok()?) as usize;
        let kind = &data[pos + 4..pos + 8];
        let body = data.get(pos + 8..pos + 8 + len)?;
        match kind {
            b"IHDR" => {
                if body[8] != 8 || body[9] != 0 {
                    return None;
                }
                size = Some((
                    u32::from_be_bytes(body[0..4].try_into().ok()?) as usize,
                    u32::from_be_bytes(body[4..8].try_into().ok()?) as usize,
                ))
            }
            b"IDAT" => idat.extend_from_slice(body),
            _ => {}
        }
        pos += 12 + len;
    }
    let (w, h) = size?;
    // zlib header, then stored blocks only.
    let mut raw = vec![];
    let mut p = 2;
    loop {
        let hdr = *idat.get(p)?;
        if hdr & 0x06 != 0 {
            return None;
        }
        let n = u16::from_le_bytes(idat.get(p + 1..p + 3)?.try_into().ok()?) as usize;
        raw.extend_from_slice(idat.get(p + 5..p + 5 + n)?);
        p += 5 + n;
        if hdr & 1 != 0 {
            break;
        }
    }
    let mut px = Vec::with_capacity(w * h);
    for y in 0..h {
        let row = raw.get(y * (w + 1)..(y + 1) * (w + 1))?;
        if row[0] != 0 {
            return None;
        }
        px.extend_from_slice(&row[1..]);
    }
    Some((w, h, px))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn feed(s: &mut Ssd1327, cmds: &[u8], data: &[u8]) {
        for &c in cmds {
            s.command(c);
        }
        for &d in data {
            s.data(d);
        }
    }

    #[test]
    fn window_writes_and_parameters() {
        let mut s = Ssd1327::new((1, 12), (1, 14), (2, 6));
        feed(&mut s, &[0x15, 2, 3, 0x75, 10, 11, 0x81, 0x80, 0xA0, 0x42, 0xA8, 0x5F, 0xAF], &[0x12, 0x34, 0x56, 0x78, 0x9A]);
        assert_eq!(s.contrast, 0x80);
        assert_eq!((s.remap, s.mux, s.on), (0x42, 0x5F, true));
        assert_eq!(s.gray(7, 10), 4);
        assert_eq!(s.gray(4, 11), 5);
        // The fifth byte wrapped back to the window's first column and row.
        assert_eq!(s.ram[10 * 64 + 2], 0x9A);
        assert_eq!(s.gray(4, 10), 9);
        assert_eq!(s.unknown_commands, 0);
    }

    #[test]
    fn the_undocumented_command_takes_no_parameter() {
        let mut s = Ssd1327::new((1, 12), (1, 14), (2, 6));
        feed(&mut s, &[0xCB, 0xAF], &[]);
        assert!(s.on);
        assert_eq!(s.unknown_commands, 0);
    }

    #[test]
    fn vertical_increment() {
        let mut s = Ssd1327::new((1, 12), (1, 14), (2, 6));
        feed(&mut s, &[0xA0, 0x04, 0x15, 0, 1, 0x75, 0, 1], &[1, 2, 3]);
        assert_eq!(s.ram[0], 1);
        assert_eq!(s.ram[64], 2);
        assert_eq!(s.ram[1], 3);
    }

    #[test]
    fn panel_view_follows_power_mode_and_start_line() {
        let mut s = Ssd1327::new((1, 12), (1, 14), (2, 6));
        s.ram[2 * 64] = 0xF0;
        assert!(s.panel_frame().iter().all(|&p| p == 0), "off: black");
        feed(&mut s, &[0xA8, 0x5F, 0xA1, 2, 0xAF], &[]);
        let p = s.panel_frame();
        assert_eq!(p.len(), 128 * 96);
        assert_eq!((p[0], p[1]), (255, 0));
        feed(&mut s, &[0xA7], &[]);
        assert_eq!(s.panel_frame()[0], 0);
    }

    #[test]
    fn png_round_trip() {
        let px: Vec<u8> = (0..128 * 96).map(|i| (i % 251) as u8).collect();
        let png = png_gray8(128, 96, &px);
        let (w, h, back) = read_png_gray8(&png).unwrap();
        assert_eq!((w, h), (128, 96));
        assert_eq!(back, px);
    }
}
