//! CLRC663-family RFID reader on I2C with an NTAG213 ([`Ntag`]) in its
//! field, as far as a host uses them for a password-protected tag.
//!
//! What each part rests on:
//!
//! | Behaviour | Source |
//! |---|---|
//! | Address 0x28 ([`ADDRESS`], interface address pins low), Version (0x7F) = 0x18, ACK only with the reset line low | datasheet; observed on hardware |
//! | Register access: register number, STOP, then a 1-byte read | observed on hardware |
//! | Register map (Command 0x00, FIFOControl 0x02, FIFOLength 0x04, FIFOData 0x05, IRQ0 0x06, IRQ1 0x07, Error 0x0A, DrvMod 0x28, TxCrcPreset 0x2C, RxCrcCon 0x2D, TxDataNum 0x2E) | datasheet only |
//! | IRQ0/IRQ1 bit 7 selects set or clear of the bits written | datasheet only |
//! | Commands Idle, Transceive, LoadProtocol, SoftReset; Error cleared when a command starts | datasheet only |
//! | A 4-bit answer raises ErrIRq with MinFrameErr (0x10), its bits left in the FIFO | datasheet, and as a host driver reads it |
//! | Air times: 128/fc per bit, 9 bits per byte, FDT 1172/fc; WRITE 4.1 ms | ISO/IEC 14443-2/3, NTAG213 datasheet; not measured |
//! | Timers T0-T3: control 0x0F + 5n (StopRx: stops after the first 4 bits received; start after Tx, AutoRestart, clock 13.56 MHz, 211.875 kHz or another timer), reload, start and stop by TControl 0x0E, underflow flag n in IRQ1 | datasheet only |
//! | CRC units: TxCrcPreset 0x2C, RxCrcCon 0x2D (enable, invert, type, preset, RxForceCRCWrite), 0x18 after a reset; IntegErr (0x01) and ErrIRQ for a wrong CRC | datasheet only |
//! | An answer of 4 bits has no CRC to check, whatever RxCrcCon says; RxIRQ comes with a wrong CRC too | INFERRED |
//! | IRQ1 bit 6 (GlobalIRQ) reads as the OR of the enabled flags | INFERRED |
//! | LoadProtocol and SoftReset durations | placeholders (`load_us`, 0) |
//!
//! A host may leave the CRC units off and compute CRC_A itself. The units
//! know the 16-bit CRC with its fixed presets; a frame under any other
//! setting is kept in [`Clrc663::unmodelled`] and goes without CRC.
//!
//! The tag is [`Clrc663::tag`]: the consumer puts one in, takes it out or
//! replaces it at any time.
//!
//! Not modelled: the timers' counter values and other start conditions,
//! collisions, a combined write-read (a real part gave wrong values to
//! one).

use super::ntag213::{Answer, Ntag};
use cortexsim_core::f4::{F4Hub, I2cDevice};
use cortexsim_core::system::System;
use std::collections::VecDeque;

pub const ADDRESS: u8 = 0x28;
pub const VERSION: u8 = 0x18;

const PS_PER_US: u64 = 1_000_000;
/// One bit at 106 kbit/s: 128 / 13.56 MHz.
const BIT_PS: u64 = 9_439_528;
/// Frame delay time PCD to PICC: 1172 / fc.
const FDT_PS: u64 = 86_430_000;
/// NTAG213 EEPROM write time.
const WRITE_PS: u64 = 4_100 * PS_PER_US;

const IRQ0_IDLE: u8 = 0x10;
const IRQ0_TX: u8 = 0x08;
const IRQ0_RX: u8 = 0x04;
const IRQ0_ERR: u8 = 0x02;
const MIN_FRAME_ERR: u8 = 0x10;
const INTEG_ERR: u8 = 0x01;

const TX_CRC: u8 = 0x2C;
const RX_CRC: u8 = 0x2D;
/// Both CRC registers after a reset: off, 16 bits, preset 6363.
const CRC_RESET: u8 = 0x18;
const RX_FORCE_CRC_WRITE: u8 = 0x80;

/// Cycle of the 13.56 MHz carrier (ps, times 339 to stay whole).
const CARRIER_PS_339: u64 = 25_000_000;

/// ISO/IEC 14443-3 CRC_A, low byte first.
pub fn crc_a(data: &[u8]) -> [u8; 2] {
    crc16(0x6363, data).to_le_bytes()
}

/// The 16-bit CRC of ISO/IEC 14443 from a preset, sent low byte first.
fn crc16(preset: u16, data: &[u8]) -> u16 {
    let mut crc = preset;
    for &b in data {
        let mut ch = b ^ (crc as u8);
        ch ^= ch << 4;
        crc = (crc >> 8) ^ (u16::from(ch) << 8) ^ (u16::from(ch) << 3) ^ (u16::from(ch) >> 4);
    }
    crc
}

/// What a CRC register asks for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum CrcUnit {
    Off,
    Crc16 { preset: u16, invert: bool },
    Unmodelled,
}

impl CrcUnit {
    fn new(reg: u8) -> Self {
        if reg & 1 == 0 {
            return CrcUnit::Off;
        }
        let preset = match (reg >> 2 & 3, reg >> 4 & 7) {
            (2, 0) => 0x0000,
            (2, 1) => 0x6363,
            (2, 2) => 0xA671,
            (2, 3) => 0xFFFE,
            (2, 7) => 0xFFFF,
            _ => return CrcUnit::Unmodelled,
        };
        CrcUnit::Crc16 { preset, invert: reg & 2 != 0 }
    }
    /// The CRC bytes of `data`; none without a (modelled) CRC.
    fn of(self, data: &[u8]) -> Option<[u8; 2]> {
        let CrcUnit::Crc16 { preset, invert } = self else { return None };
        let crc = crc16(preset, data);
        Some(if invert { !crc } else { crc }.to_le_bytes())
    }
}

/// The end of a command: when, its IRQ0 bits, its error and what it leaves
/// in the FIFO.
struct Due {
    at: u64,
    /// The first 4 bits of an answer are in: StopRx.
    heard: Option<u64>,
    irq: u8,
    error: u8,
    fifo: Vec<u8>,
}

pub struct Clrc663 {
    /// The reset (power-down) line: (port, pin), active high.
    pub reset: (u8, u8),
    /// The tag in the field. One taken out keeps what is written on it; its
    /// protocol state (selected, authenticated) ends when the field goes
    /// off while it is present.
    pub tag: Option<Ntag>,
    /// LoadProtocol time (placeholder).
    pub load_us: u64,
    regs: [u8; 0x80],
    pointer: u8,
    pointer_set: bool,
    fifo: VecDeque<u8>,
    due: Option<Due>,
    /// When each running timer was last loaded (ps).
    timers: [Option<u64>; 4],
    was_in_reset: bool,
    // Observations.
    pub nacked_starts: u64,
    pub transceives: u64,
    pub resets: u64,
    pub field_on_count: u64,
    /// CRC settings (register, value) of frames that this model lacks.
    pub unmodelled: Vec<(u8, u8)>,
    /// Register accesses (ps, write, register, value) when set to Some.
    pub reg_log: Option<Vec<(u64, bool, u8, u8)>>,
}

impl Clrc663 {
    pub fn new(reset: (u8, u8)) -> Self {
        let mut c = Clrc663 {
            reset,
            tag: None,
            load_us: 50,
            regs: [0; 0x80],
            pointer: 0,
            pointer_set: false,
            fifo: VecDeque::new(),
            due: None,
            timers: [None; 4],
            was_in_reset: true,
            nacked_starts: 0,
            transceives: 0,
            resets: 0,
            field_on_count: 0,
            unmodelled: Vec::new(),
            reg_log: None,
        };
        c.reset_regs();
        c
    }
    fn reset_regs(&mut self) {
        self.regs = [0; 0x80];
        self.regs[0x7F] = VERSION;
        self.regs[TX_CRC as usize] = CRC_RESET;
        self.regs[RX_CRC as usize] = CRC_RESET;
        self.fifo.clear();
        self.due = None;
        self.timers = [None; 4];
        if let Some(t) = self.tag.as_mut() {
            t.power_off();
        }
    }
    fn timer_control(&self, n: usize) -> u8 {
        self.regs[0x0F + 5 * n]
    }
    /// From load to underflow of timer `n` (ps). `None`: clocked by a
    /// timer that is itself clocked that way.
    fn timer_period(&self, n: usize, nested: bool) -> Option<u64> {
        let r = 0x10 + 5 * n;
        let ticks = u64::from(u16::from_be_bytes([self.regs[r], self.regs[r + 1]])) + 1;
        // Clock 2 and 3 are the underflows of the lower and the higher
        // numbered of the two other timers among T0 to T2 (T3 as T2).
        let source = |upper: bool| [[1, 2], [0, 2], [0, 1], [0, 1]][n][usize::from(upper)];
        match self.timer_control(n) & 3 {
            0 => Some(ticks * CARRIER_PS_339 / 339),
            1 => Some(ticks * 64 * CARRIER_PS_339 / 339),
            _ if nested => None,
            c => Some(ticks * self.timer_period(source(c == 3), true)?),
        }
    }
    /// Underflows up to `now`.
    fn run_timers(&mut self, now: u64) {
        for n in 0..4 {
            let (Some(loaded), Some(period)) = (self.timers[n], self.timer_period(n, false)) else { continue };
            if now >= loaded + period {
                self.regs[0x07] |= 1 << n;
                let again = self.timer_control(n) & 8 != 0;
                self.timers[n] = again.then(|| now - (now - loaded) % period);
            }
        }
    }
    pub fn field_on(&self) -> bool {
        self.regs[0x28] & 0x08 != 0
    }
    fn now(sys: &System) -> u64 {
        sys.p.f4.ps(F4Hub::now(sys))
    }
    fn settle(&mut self, now: u64) {
        if let Some(t) = self.due.as_mut().and_then(|d| d.heard.take_if(|t| now >= *t)) {
            // Those that ran out before keep their flag.
            self.run_timers(t);
            for n in 0..4 {
                if self.timer_control(n) & 0x80 != 0 {
                    self.timers[n] = None;
                }
            }
        }
        self.run_timers(now);
        if let Some(d) = self.due.take_if(|d| now >= d.at) {
            self.regs[0x06] |= d.irq;
            self.regs[0x0A] = d.error;
            self.fifo.extend(d.fifo);
        }
    }
    /// The CRC unit set up in register `r` for the frame at hand.
    fn crc_unit(&mut self, r: u8) -> CrcUnit {
        let v = self.regs[r as usize];
        let unit = CrcUnit::new(v);
        if unit == CrcUnit::Unmodelled {
            self.unmodelled.push((r, v));
        }
        unit
    }
    fn command(&mut self, now: u64, cmd: u8) {
        self.regs[0x0A] = 0;
        self.due = None;
        match cmd & 0x1F {
            0x00 => {}
            0x1F => {
                // Soft reset: registers to reset values (no busy time modelled).
                self.resets += 1;
                let tag = self.tag.take();
                self.reset_regs();
                self.tag = tag;
                if let Some(t) = self.tag.as_mut() {
                    t.power_off();
                }
            }
            0x0D => {
                // LoadProtocol: two FIFO bytes (receive, transmit protocol).
                self.fifo.pop_front();
                self.fifo.pop_front();
                self.due = Some(Due { at: now + self.load_us * PS_PER_US, heard: None, irq: IRQ0_IDLE, error: 0, fifo: vec![] });
            }
            0x07 => {
                self.transceives += 1;
                let mut tx: Vec<u8> = self.fifo.drain(..).collect();
                if let Some(c) = self.crc_unit(TX_CRC).of(&tx) {
                    tx.extend(c);
                }
                let bits = self.regs[0x2E] & 7;
                let tx_bits = if tx.is_empty() { 0 } else { (tx.len() as u64 - 1) * 9 + if bits == 0 { 9 } else { bits as u64 } };
                let sent = now + tx_bits * BIT_PS;
                for n in 0..4 {
                    if self.timer_control(n) & 0x30 == 0x10 {
                        self.timers[n] = Some(sent);
                    }
                }
                let field = self.field_on();
                let answer = match self.tag.as_mut() {
                    Some(t) if field => t.frame(&tx, bits),
                    _ => None,
                };
                let write = tx.first() == Some(&0xA2);
                match answer {
                    Some(Answer::Bytes(mut b)) => {
                        let begin = sent + FDT_PS;
                        let at = begin + b.len() as u64 * 9 * BIT_PS;
                        let (mut irq, mut error) = (IRQ0_TX | IRQ0_RX | IRQ0_IDLE, 0);
                        let unit = self.crc_unit(RX_CRC);
                        let data = b.len().saturating_sub(2);
                        if let Some(c) = unit.of(&b[..data]) {
                            if b[data..] != c {
                                irq |= IRQ0_ERR;
                                error = INTEG_ERR;
                            }
                            if self.regs[RX_CRC as usize] & RX_FORCE_CRC_WRITE == 0 {
                                b.truncate(data);
                            }
                        }
                        self.due = Some(Due { at, heard: Some(begin + 4 * BIT_PS), irq, error, fifo: b });
                    }
                    Some(Answer::Nibble(n)) => {
                        let at = sent + FDT_PS + if write { WRITE_PS } else { 0 } + 4 * BIT_PS;
                        self.due = Some(Due { at, heard: Some(at), irq: IRQ0_TX | IRQ0_ERR | IRQ0_IDLE, error: MIN_FRAME_ERR, fifo: vec![n & 0x0F] });
                    }
                    // No answer: the receiver waits; only a timer ends it.
                    None => self.regs[0x06] |= IRQ0_TX,
                }
            }
            _ => {}
        }
    }
    fn write_reg(&mut self, now: u64, r: u8, v: u8) {
        self.settle(now);
        match r {
            0x00 => self.command(now, v),
            0x02 => {
                if v & 0x10 != 0 {
                    self.fifo.clear();
                }
                self.regs[2] = v & !0x10;
            }
            0x05 => self.fifo.push_back(v),
            0x06 | 0x07 => {
                let r = r as usize;
                if v & 0x80 != 0 {
                    self.regs[r] |= v & 0x7F;
                } else {
                    self.regs[r] &= !(v & 0x7F);
                }
            }
            0x0E => {
                // StartStopNow (low half) puts a timer in the state its
                // running bit (high half) names.
                for n in (0..4).filter(|n| v >> n & 1 != 0) {
                    self.timers[n] = (v >> (4 + n) & 1 != 0).then_some(now);
                }
            }
            0x28 => {
                let was = self.field_on();
                self.regs[0x28] = v;
                if was && !self.field_on() {
                    if let Some(t) = self.tag.as_mut() {
                        t.power_off();
                    }
                }
                if !was && self.field_on() {
                    self.field_on_count += 1;
                }
            }
            0x7F => {}
            _ => self.regs[r as usize] = v,
        }
    }
    fn read_reg(&mut self, now: u64, r: u8) -> u8 {
        self.settle(now);
        match r {
            0x04 => self.fifo.len().min(255) as u8,
            0x05 => self.fifo.pop_front().unwrap_or(0),
            0x07 => {
                let enabled = self.regs[6] & self.regs[8] & 0x7F != 0 || self.regs[7] & self.regs[9] & 0x3F != 0;
                self.regs[7] | u8::from(enabled) << 6
            }
            0x0E => (0..4).fold(0, |v, n| v | u8::from(self.timers[n].is_some()) << (4 + n)),
            _ => self.regs[r as usize & 0x7F],
        }
    }
}

impl I2cDevice for Clrc663 {
    fn start(&mut self, sys: &System, read: bool) -> bool {
        let in_reset = sys.p.f4.level(self.reset.0, self.reset.1);
        if in_reset {
            self.was_in_reset = true;
            self.nacked_starts += 1;
            return false;
        }
        if self.was_in_reset {
            // Out of power-down: registers at reset values.
            self.was_in_reset = false;
            let tag = self.tag.take();
            self.reset_regs();
            self.tag = tag;
        }
        if !read {
            self.pointer_set = false;
        }
        true
    }
    fn write(&mut self, sys: &System, byte: u8) -> bool {
        if !self.pointer_set {
            self.pointer = byte & 0x7F;
            self.pointer_set = true;
        } else {
            let now = Self::now(sys);
            if let Some(l) = self.reg_log.as_mut() {
                l.push((now, true, self.pointer, byte));
            }
            self.write_reg(now, self.pointer, byte);
            // Register auto-increment, except the FIFO (datasheet).
            if self.pointer != 0x05 {
                self.pointer = (self.pointer + 1) & 0x7F;
            }
        }
        true
    }
    fn read(&mut self, sys: &System) -> u8 {
        let now = Self::now(sys);
        let v = self.read_reg(now, self.pointer);
        if let Some(l) = self.reg_log.as_mut() {
            l.push((now, false, self.pointer, v));
        }
        if self.pointer != 0x05 {
            self.pointer = (self.pointer + 1) & 0x7F;
        }
        v
    }
    fn stop(&mut self, _sys: &System) {
        self.pointer_set = false;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ntag213::tests::{select, tag, UID};
    use crate::ntag213::{NtagConfig, Password};

    #[test]
    fn crc_a_matches_iso_14443_examples() {
        // ISO/IEC 14443-3 Annex B: 00 00 -> A0 1E; 12 34 -> 26 CF.
        assert_eq!(crc_a(&[0x00, 0x00]), [0xA0, 0x1E]);
        assert_eq!(crc_a(&[0x12, 0x34]), [0x26, 0xCF]);
    }

    #[test]
    fn the_reader_answers_only_with_its_reset_line_low() {
        let m = cortexsim_core::mcu::Mcu::new(&cortexsim_core::chip::STM32F412RE);
        let sys = &m.sys;
        let mut r = Clrc663::new((1, 8));
        sys.p.f4.drive_pin(sys, 1, 8, Some(true));
        assert!(!r.start(sys, false));
        assert_eq!(r.nacked_starts, 1);
        sys.p.f4.drive_pin(sys, 1, 8, Some(false));
        assert!(r.start(sys, false));
        assert!(r.write(sys, 0x7F));
        r.stop(sys);
        assert!(r.start(sys, true));
        assert_eq!(r.read(sys), VERSION);
    }

    #[test]
    fn a_chain_of_timers_ends_a_transceive_without_answer() {
        let mut r = Clrc663::new((1, 8));
        r.was_in_reset = false;
        // T2: 13.56 MHz / 13560 = 1 ms, restarting; T1: 20 of those.
        for (reg, v) in [(0x14, 0x93), (0x15, 0), (0x16, 19), (0x19, 0x98), (0x1A, 0x34), (0x1B, 0xF7), (0x09, 0x02)] {
            r.write_reg(0, reg, v);
        }
        r.write_reg(0, 0x0E, 0x66);
        assert_eq!(r.read_reg(1, 0x0E), 0x60);
        assert_eq!(r.read_reg(19_990 * PS_PER_US, 0x07), 0x04, "only T2 so far");
        assert_eq!(r.read_reg(20_010 * PS_PER_US, 0x07), 0x46);
        assert_eq!(r.read_reg(20_010 * PS_PER_US, 0x0E), 0x40, "T1 ran once");
        // Started again by the end of a frame, stopped by its answer.
        r.tag = Some(tag());
        r.write_reg(0, 0x07, 0x7F);
        let t = 30_000 * PS_PER_US;
        for (reg, v) in [(0x28, 0x08), (0x2E, 0x0F), (0x05, 0x26), (0x00, 0x07)] {
            r.write_reg(t, reg, v);
        }
        assert_eq!(r.read_reg(t + 100 * PS_PER_US, 0x0E), 0x60);
        assert_eq!(r.read_reg(t + 900 * PS_PER_US, 0x0E), 0);
        assert_eq!(r.read_reg(t + 900 * PS_PER_US, 0x07) & 2, 0);
    }

    /// A reader with a tag, the field on and timer 1 as the end of the
    /// wait: started by the end of a frame, stopped by an answer.
    fn ready(ticks: u16) -> Clrc663 {
        let mut r = Clrc663::new((1, 8));
        r.was_in_reset = false;
        r.tag = Some(tag());
        let [hi, lo] = (ticks - 1).to_be_bytes();
        for (reg, v) in [(0x14, 0x90), (0x15, hi), (0x16, lo), (0x28, 0x08)] {
            r.write_reg(0, reg, v);
        }
        r
    }
    fn send(r: &mut Clrc663, t: u64, bytes: &[u8], bits: u8) {
        for (reg, v) in [(0x06, 0x7F), (0x07, 0x7F), (0x02, 0x10), (0x2E, 0x08 | bits)] {
            r.write_reg(t, reg, v);
        }
        for &b in bytes {
            r.write_reg(t, 0x05, b);
        }
        r.write_reg(t, 0x00, 0x07);
    }
    fn fifo(r: &mut Clrc663, t: u64) -> Vec<u8> {
        (0..r.read_reg(t, 0x04)).map(|_| r.read_reg(t, 0x05)).collect()
    }
    fn carrier(ps: u64) -> u16 {
        (ps * 339 / CARRIER_PS_339) as u16
    }

    #[test]
    fn stop_rx_acts_on_the_first_bits_of_an_answer() {
        // Longer than the way to the first 4 bits, shorter than ATQA.
        let wait = FDT_PS + 8 * BIT_PS;
        let mut r = ready(carrier(wait));
        send(&mut r, 0, &[0x26], 7);
        let end = 7 * BIT_PS + FDT_PS + 18 * BIT_PS;
        assert_eq!(r.read_reg(end, 0x07) & 2, 0, "ran out during the answer");
        assert_eq!(r.read_reg(end, 0x0E) & 0x20, 0, "still running");
        assert_eq!(fifo(&mut r, end), [0x44, 0x00]);
    }

    #[test]
    fn a_timer_out_before_the_fourth_bit_raises_its_flag() {
        let mut r = ready(carrier(FDT_PS + 3 * BIT_PS));
        send(&mut r, 0, &[0x26], 7);
        let end = 7 * BIT_PS + FDT_PS + 18 * BIT_PS;
        assert_eq!(r.read_reg(end, 0x07) & 2, 2);
        assert_eq!(fifo(&mut r, end), [0x44, 0x00]);
    }

    #[test]
    fn a_four_bit_answer_stops_the_timer_at_its_end() {
        let nak_at = |t: u64| t + 4 * 9 * BIT_PS + FDT_PS + 4 * BIT_PS;
        for (extra, flag) in [(5, 0), (3, 2)] {
            let mut r = ready(carrier(FDT_PS + extra * BIT_PS));
            select(r.tag.as_mut().unwrap());
            // READ with a wrong CRC: NAK.
            send(&mut r, 0, &[0x30, 4, 0, 0], 0);
            assert_eq!(r.read_reg(nak_at(0), 0x07) & 2, flag, "{extra} bits");
            assert_eq!(r.read_reg(nak_at(0), 0x0A), MIN_FRAME_ERR);
            assert_eq!(fifo(&mut r, nak_at(0)), [1]);
        }
    }

    #[test]
    fn the_crc_registers_start_off_with_the_preset_of_type_a() {
        let mut r = ready(1);
        assert_eq!((r.read_reg(0, TX_CRC), r.read_reg(0, RX_CRC)), (0x18, 0x18));
        assert_eq!(CrcUnit::new(0x18), CrcUnit::Off);
        assert_eq!(CrcUnit::new(0x19), CrcUnit::Crc16 { preset: 0x6363, invert: false });
    }

    #[test]
    fn the_reader_adds_and_checks_the_crc_itself() {
        const LATER: u64 = 10_000 * PS_PER_US;
        for (rx, crc_too) in [(0x19, false), (0x99, true)] {
            let mut r = ready(1);
            select(r.tag.as_mut().unwrap());
            r.write_reg(0, TX_CRC, 0x19);
            r.write_reg(0, RX_CRC, rx);
            send(&mut r, 0, &[0x30, 0], 0);
            let irq = r.read_reg(LATER, 0x06);
            assert_eq!((irq & IRQ0_ERR, r.read_reg(LATER, 0x0A)), (0, 0));
            let got = fifo(&mut r, LATER);
            assert_eq!(got.len(), if crc_too { 18 } else { 16 });
            assert_eq!(got[..3], UID[..3]);
        }
    }

    #[test]
    fn a_wrong_crc_is_an_integrity_error() {
        const LATER: u64 = 10_000 * PS_PER_US;
        let mut r = ready(1);
        // ATQA has no CRC: to a checking receiver it is wrong.
        r.write_reg(0, RX_CRC, 0x19);
        send(&mut r, 0, &[0x26], 7);
        assert_ne!(r.read_reg(LATER, 0x06) & IRQ0_ERR, 0);
        assert_eq!(r.read_reg(LATER, 0x0A), INTEG_ERR);
        // Another preset does not match the tag's either.
        let mut r = ready(1);
        select(r.tag.as_mut().unwrap());
        r.write_reg(0, TX_CRC, 0x19);
        r.write_reg(0, RX_CRC, 0x79);
        send(&mut r, 0, &[0x30, 0], 0);
        assert_eq!(r.read_reg(LATER, 0x0A), INTEG_ERR);
        assert!(r.unmodelled.is_empty());
    }

    #[test]
    fn the_crc_presets_and_the_inversion() {
        // ISO/IEC 14443-3 CRC_B: preset FFFF, inverted; 00 00 00 -> CC C6.
        assert_eq!(CrcUnit::new(0x7B).of(&[0, 0, 0]), Some([0xCC, 0xC6]));
        assert_eq!(CrcUnit::new(0x19).of(&[0x12, 0x34]), Some([0x26, 0xCF]));
        for (reg, preset) in [(0x09, 0), (0x29, 0xA671), (0x39, 0xFFFE)] {
            assert_eq!(CrcUnit::new(reg), CrcUnit::Crc16 { preset, invert: false });
        }
    }

    #[test]
    fn other_crcs_are_reported() {
        let mut r = ready(1);
        r.write_reg(0, TX_CRC, 0x15);
        send(&mut r, 0, &[0x26], 7);
        assert_eq!(r.unmodelled, [(TX_CRC, 0x15)]);
    }

    #[test]
    fn a_transceive_answers_after_the_air_time() {
        let mut r = Clrc663::new((1, 8));
        r.was_in_reset = false;
        r.tag = Some(tag());
        r.write_reg(0, 0x28, 0x08);
        r.write_reg(0, 0x2E, 0x08 | 7);
        r.write_reg(0, 0x05, 0x26);
        r.write_reg(0, 0x00, 0x07);
        assert_eq!(r.read_reg(1, 0x06) & IRQ0_RX, 0, "answer before the air time");
        // REQA (7 bits) + FDT + ATQA (2 bytes): about 66 + 86 + 170 us.
        let t = 7 * BIT_PS + FDT_PS + 18 * BIT_PS;
        assert_eq!(r.read_reg(t - 1, 0x06) & IRQ0_RX, 0);
        assert_ne!(r.read_reg(t, 0x06) & IRQ0_RX, 0);
        assert_eq!(r.read_reg(t, 0x04), 2);
    }

    #[test]
    fn a_tag_is_removed_replaced_and_put_back() {
        const STEP: u64 = 10_000 * PS_PER_US;
        /// Cycle the field, ask who is there: ATQA and the first UID level.
        fn who(r: &mut Clrc663, t: u64) -> (Vec<u8>, Vec<u8>) {
            r.write_reg(t, 0x28, 0x00);
            r.write_reg(t, 0x28, 0x08);
            send(r, t, &[0x26], 7);
            let atqa = fifo(r, t + STEP / 2);
            send(r, t + STEP / 2, &[0x93, 0x20], 0);
            (atqa, fifo(r, t + STEP - 1))
        }
        let mut r = ready(1);
        r.tag.as_mut().unwrap().set_word(8, 1234);
        let first = who(&mut r, 0);
        assert_eq!(first.0, [0x44, 0x00]);
        assert_eq!(first.1[1..4], UID[..3]);
        let out = r.tag.take().unwrap();
        assert_eq!(who(&mut r, STEP), (vec![], vec![]));
        let other = [0x04, 0x99, 0x88, 0x77, 0x66, 0x55, 0x44];
        r.tag = Some(Ntag::new(other, Password::Any, NtagConfig::default()));
        assert_eq!(who(&mut r, 2 * STEP).1[1..4], other[..3]);
        r.tag = Some(out);
        assert_eq!(who(&mut r, 3 * STEP), first);
        assert_eq!(r.tag.as_ref().unwrap().word(8), 1234);
    }
}
