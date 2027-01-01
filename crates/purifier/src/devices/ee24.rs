//! 24C64-class I2C EEPROM (the board's FT24C64A): 8 KiB, two address
//! bytes, 32-byte pages, after the datasheet:
//! - a write transfer sets the address counter; data bytes go into the
//!   page buffer, wrapping inside the page; the internal write cycle starts
//!   at STOP and lasts `t_wr_us` (5 ms max in the datasheet), during which
//!   the device NACKs its address (acknowledge polling);
//! - a repeated START after the address bytes is a random read (dummy
//!   write); data bytes followed by a repeated START instead of STOP are
//!   discarded (no write cycle);
//! - reads continue from the address counter and roll over at the end of
//!   the array.
//! Contents persist across chip resets (the device lives on the board);
//! [`Ee24::image`]/[`Ee24::load`] carry them across power cycles.
//!
//! Fault injection as in the firmware repository's Renode model:
//! `glitch_on_read = n` inverts the first byte of the n-th read transfer
//! from now, `noisy` changes the first byte of every read transfer.
//! [`Ee24::renode_default`] holds what that model holds after reset.

use cortexsim_core::f4::{F4Hub, I2cDevice};
use cortexsim_core::system::System;

pub struct Ee24 {
    pub memory: Vec<u8>,
    pub page: usize,
    pub t_wr_us: u64,
    ptr: usize,
    /// Bytes of the current write transfer (address first).
    rx: Vec<u8>,
    in_write: bool,
    first_read_byte: bool,
    busy_until_ps: u64,
    // Fault injection.
    pub glitch_on_read: u64,
    pub noisy: bool,
    // Observations.
    pub reads: u64,
    pub read_bytes: u64,
    pub data_writes: u64,
    /// Every page write: (first address, bytes).
    pub write_log: Vec<(usize, Vec<u8>)>,
    pub write_cycles: u64,
    pub busy_nacks: u64,
    pub aborted_writes: u64,
}

fn now_ps(sys: &System) -> u64 {
    sys.p.soc.ps(cortexsim_core::soc::Soc::now(sys))
}

impl Ee24 {
    pub fn new() -> Self {
        Ee24 {
            memory: vec![0xFF; 8192],
            page: 32,
            t_wr_us: 5000,
            ptr: 0,
            rx: Vec::new(),
            in_write: false,
            first_read_byte: false,
            busy_until_ps: 0,
            glitch_on_read: 0,
            noisy: false,
            reads: 0,
            read_bytes: 0,
            data_writes: 0,
            write_log: Vec::new(),
            write_cycles: 0,
            busy_nacks: 0,
            aborted_writes: 0,
        }
    }
    /// Erased, with the ASCII marker `smartmi_air_ma4` at 0x20 (the Renode
    /// model's contents after reset).
    pub fn renode_default() -> Self {
        let mut e = Self::new();
        e.memory[0x20..0x2F].copy_from_slice(b"smartmi_air_ma4");
        e.memory[0x2F] = 0;
        e
    }
    pub fn blank(&mut self) {
        self.memory.fill(0xFF);
    }
    pub fn poke(&mut self, addr: usize, v: u8) {
        let n = self.memory.len();
        self.memory[addr % n] = v;
    }
    pub fn peek(&self, addr: usize) -> u8 {
        self.memory[addr % self.memory.len()]
    }
    /// FNV-1a of the whole array (the Renode model's Digest).
    pub fn digest(&self) -> u32 {
        self.memory.iter().fold(0x811C_9DC5u32, |h, &b| (h ^ b as u32).wrapping_mul(0x0100_0193))
    }
    pub fn image(&self) -> Vec<u8> {
        self.memory.clone()
    }
    pub fn load(&mut self, img: &[u8]) {
        let n = img.len().min(self.memory.len());
        self.memory[..n].copy_from_slice(&img[..n]);
    }
    /// The supply is gone: the transfer under way ends without a write, the
    /// address counter starts over. The contents stay; a page write that
    /// had started counts as finished (on the part that page is undefined).
    pub fn power_cut(&mut self) {
        if self.in_write && self.rx.len() > 2 {
            self.aborted_writes += 1;
        }
        self.in_write = false;
        self.first_read_byte = false;
        self.rx.clear();
        self.ptr = 0;
        self.busy_until_ps = 0;
    }
    pub fn busy(&self, now_ps: u64) -> bool {
        now_ps < self.busy_until_ps
    }

    fn mask(&self) -> usize {
        self.memory.len() - 1
    }

    /// End of a write transfer: `stop` true for STOP, false for a repeated
    /// START.
    fn end_write(&mut self, sys: &System, stop: bool) {
        if !self.in_write {
            return;
        }
        self.in_write = false;
        if self.rx.len() < 2 {
            self.rx.clear();
            return;
        }
        let addr = ((self.rx[0] as usize) << 8 | self.rx[1] as usize) & self.mask();
        self.ptr = addr;
        let data: Vec<u8> = self.rx.drain(..).skip(2).collect();
        if data.is_empty() {
            return;
        }
        if !stop {
            self.aborted_writes += 1;
            return;
        }
        // Page write: the column wraps inside the page; with more bytes
        // than a page the last ones win.
        let base = addr & !(self.page - 1);
        let mut col = addr & (self.page - 1);
        for &b in &data {
            self.memory[base + col] = b;
            self.data_writes += 1;
            col = (col + 1) & (self.page - 1);
        }
        self.write_log.push((addr, data));
        self.ptr = base + col;
        self.write_cycles += 1;
        self.busy_until_ps = now_ps(sys) + self.t_wr_us * 1_000_000;
    }
}

impl Default for Ee24 {
    fn default() -> Self {
        Self::new()
    }
}

impl I2cDevice for Ee24 {
    fn start(&mut self, sys: &System, read: bool) -> bool {
        self.end_write(sys, false);
        if self.busy(now_ps(sys)) {
            self.busy_nacks += 1;
            return false;
        }
        if read {
            self.reads += 1;
            self.first_read_byte = true;
        } else {
            self.in_write = true;
            self.rx.clear();
        }
        true
    }
    fn write(&mut self, _sys: &System, byte: u8) -> bool {
        if self.in_write {
            self.rx.push(byte);
        }
        true
    }
    fn read(&mut self, _sys: &System) -> u8 {
        let mut b = self.memory[self.ptr];
        self.ptr = (self.ptr + 1) & self.mask();
        self.read_bytes += 1;
        if self.first_read_byte {
            self.first_read_byte = false;
            if self.glitch_on_read > 0 {
                self.glitch_on_read -= 1;
                if self.glitch_on_read == 0 {
                    b ^= 0xFF;
                }
            }
            if self.noisy {
                b ^= ((self.reads % 255) + 1) as u8;
            }
        }
        b
    }
    fn stop(&mut self, sys: &System) {
        self.end_write(sys, true);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cortexsim_core::chip::STM32F412RE;
    use cortexsim_core::mcu::Mcu;

    fn write(e: &mut Ee24, sys: &System, addr: u16, data: &[u8]) -> bool {
        if !e.start(sys, false) {
            return false;
        }
        e.write(sys, (addr >> 8) as u8);
        e.write(sys, addr as u8);
        for &d in data {
            e.write(sys, d);
        }
        e.stop(sys);
        true
    }
    fn read(e: &mut Ee24, sys: &System, addr: u16, n: usize) -> Vec<u8> {
        assert!(e.start(sys, false));
        e.write(sys, (addr >> 8) as u8);
        e.write(sys, addr as u8);
        assert!(e.start(sys, true));
        let v = (0..n).map(|_| e.read(sys)).collect();
        e.stop(sys);
        v
    }
    fn mcu() -> Mcu {
        Mcu::new(&STM32F412RE)
    }
    fn wait_us(m: &Mcu, us: u64) {
        // 16 MHz HSI at reset: 16 cycles per us.
        m.sys.advance_instruction_count(us * 16);
    }

    #[test]
    fn page_write_wraps_inside_the_page_and_reads_back() {
        let m = mcu();
        let mut e = Ee24::new();
        assert!(write(&mut e, &m.sys, 0x001E, &[1, 2, 3, 4]));
        assert_eq!(e.write_cycles, 1);
        wait_us(&m, 5000);
        assert_eq!(read(&mut e, &m.sys, 0x001E, 2), vec![1, 2]);
        // 0x20 is the next page: untouched; 3 and 4 wrapped to 0x00/0x01.
        assert_eq!(e.peek(0x20), 0xFF);
        assert_eq!(read(&mut e, &m.sys, 0x0000, 2), vec![3, 4]);
    }

    #[test]
    fn address_is_nacked_during_the_write_cycle() {
        let m = mcu();
        let mut e = Ee24::new();
        assert!(write(&mut e, &m.sys, 0x0100, &[0xAA]));
        wait_us(&m, 4000);
        assert!(!e.start(&m.sys, false), "busy device must NACK");
        assert_eq!(e.busy_nacks, 1);
        wait_us(&m, 1001);
        assert!(e.start(&m.sys, false));
    }

    #[test]
    fn data_ended_by_a_repeated_start_is_not_written() {
        let m = mcu();
        let mut e = Ee24::new();
        assert!(e.start(&m.sys, false));
        for b in [0x00, 0x10, 0x55] {
            e.write(&m.sys, b);
        }
        assert!(e.start(&m.sys, true));
        e.stop(&m.sys);
        assert_eq!(e.peek(0x10), 0xFF);
        assert_eq!(e.aborted_writes, 1);
        assert_eq!(e.write_cycles, 0);
    }

    #[test]
    fn sequential_read_rolls_over_at_the_end() {
        let m = mcu();
        let mut e = Ee24::new();
        e.poke(0x1FFF, 7);
        e.poke(0, 9);
        assert_eq!(read(&mut e, &m.sys, 0x1FFF, 2), vec![7, 9]);
    }

    #[test]
    fn glitch_hits_one_transfer_and_noisy_hits_all() {
        let m = mcu();
        let mut e = Ee24::new();
        e.poke(0, 0x12);
        e.glitch_on_read = 2;
        assert_eq!(read(&mut e, &m.sys, 0, 1)[0], 0x12);
        assert_eq!(e.glitch_on_read, 1);
        assert_eq!(read(&mut e, &m.sys, 0, 1)[0], 0xED);
        assert_eq!(read(&mut e, &m.sys, 0, 1)[0], 0x12);
        e.noisy = true;
        let a = read(&mut e, &m.sys, 0, 1)[0];
        let b = read(&mut e, &m.sys, 0, 1)[0];
        assert_ne!(a, b);
    }

    #[test]
    fn a_power_cut_drops_the_transfer_under_way_and_keeps_the_contents() {
        let m = mcu();
        let mut e = Ee24::new();
        assert!(write(&mut e, &m.sys, 0x0040, &[5]));
        e.power_cut();
        assert!(e.start(&m.sys, false), "no write cycle after the cut");
        for b in [0x00, 0x40, 0x77] {
            e.write(&m.sys, b);
        }
        e.power_cut();
        e.stop(&m.sys);
        assert_eq!((e.peek(0x40), e.write_cycles, e.aborted_writes), (5, 1, 1));
    }

    #[test]
    fn contents_survive_as_an_image() {
        let m = mcu();
        let mut e = Ee24::new();
        assert!(write(&mut e, &m.sys, 0x0040, &[5, 6]));
        let img = e.image();
        let mut f = Ee24::new();
        f.load(&img);
        assert_eq!(f.peek(0x41), 6);
        assert_eq!(f.digest(), e.digest());
    }
}
