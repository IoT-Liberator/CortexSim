//! Seven-bit target transfers (RM0360 §22.4.9). The peer supplies byte
//! boundaries. As on the F1 bus, false/None while stretching means the peer
//! must wait for firmware and retry the byte. There is no SCL edge timing.

use super::{I2c, Phase, System, BUSY, NACKF, RXNE, STOPF, TXE, TXIS};

pub(super) const ADDR: u32 = 1 << 3;
pub(super) const NACK: u32 = 1 << 15; // CR2, distinct from ISR.NACKF
const DIR: u32 = 1 << 16;
const ADDCODE: u32 = 0x7f << 17;
const OAEN: u32 = 1 << 15;
const OA1MODE: u32 = 1 << 10;

#[derive(Clone, Copy, PartialEq, Debug)]
pub(super) enum Target {
    Address,
    Receive,
    Transmit,
    Sent,
    Released,
}

impl I2c {
    pub(super) fn write_own_address(&mut self, sys: &System, offset: u32, v: u32) {
        let first = offset == 8;
        let fields = if first { 0x07ff } else { 0x07fe };
        let slot = &mut self.oar[usize::from(!first)];
        // OA1, OA1MODE, OA2 and OA2MSK can be programmed only while
        // their comparator is disabled, independently of CR1.PE.
        let address = if *slot & OAEN == 0 { v } else { *slot } & fields;
        let enable = v & OAEN;
        let reserved = v & 0xffff & !(OAEN | fields);
        if reserved != 0 || (first && enable != 0 && address & OA1MODE != 0) {
            sys.strict_unmodelled(self.base + offset, true);
        }
        *slot = enable | address;
    }

    fn matches_target(&self, address: u16) -> bool {
        let address = u32::from(address);
        if address > 0x7f {
            return false;
        }
        let [first, second] = self.oar;
        if first & (OAEN | OA1MODE) == OAEN && (first >> 1) & 0x7f == address {
            return true;
        }
        // Only a masked OA2 comparator excludes the reserved 0000xxx and
        // 1111xxx ranges. The status register reports the address on the bus.
        let mask = (second >> 8) & 7;
        second & OAEN != 0
            && (mask == 0 || (8..0x78).contains(&address))
            && ((second >> 1) & 0x7f) >> mask == address >> mask
    }

    pub(super) fn target_start(&mut self, sys: &System, address: u16, read: bool) -> bool {
        if self.cr1 & 1 == 0 {
            return false;
        }
        match self.phase {
            Phase::Idle => {}
            Phase::Target(Target::Address) => return false, // stretching
            Phase::Target(_) => self.release_target(),      // repeated START
            _ => return false,                              // controller transfer in progress
        }
        if !self.matches_target(address) {
            self.update(sys);
            return false;
        }
        self.cr2 &= !NACK;
        self.isr &= !(DIR | ADDCODE);
        self.isr |= ADDR | BUSY | (u32::from(address) << 17) | if read { DIR } else { 0 };
        self.phase = Phase::Target(Target::Address);
        self.update(sys);
        true
    }

    pub(super) fn clear_address(&mut self) {
        self.isr &= !ADDR;
        if self.phase == Phase::Target(Target::Address) {
            if self.isr & DIR != 0 {
                self.phase = Phase::Target(Target::Transmit);
                if self.txdr.is_none() {
                    self.isr |= TXIS;
                }
            } else {
                self.phase = Phase::Target(Target::Receive);
            }
        }
    }

    pub(super) fn target_write(&mut self, sys: &System, byte: u8) -> bool {
        if self.phase != Phase::Target(Target::Receive) || self.isr & RXNE != 0 {
            return false;
        }
        self.rxdr = u32::from(byte);
        self.isr |= RXNE;
        let ack = self.cr2 & NACK == 0;
        if !ack {
            self.cr2 &= !NACK;
            self.release_target();
        }
        self.update(sys);
        ack
    }

    pub(super) fn target_read(&mut self, sys: &System) -> Option<u8> {
        if !matches!(self.phase, Phase::Target(Target::Transmit | Target::Sent)) {
            return None;
        }
        let byte = self.txdr.take()?;
        self.isr |= TXE | TXIS;
        self.phase = Phase::Target(Target::Sent);
        self.update(sys);
        Some(byte)
    }

    fn release_target(&mut self) {
        // The peer API has no ACK argument. Request a possible next byte
        // until STOP or repeated START identifies the last read as NACKed.
        if self.phase == Phase::Target(Target::Sent) {
            self.isr |= NACKF;
        }
        self.isr &= !TXIS;
        self.phase = Phase::Target(Target::Released);
    }

    pub(super) fn target_stop(&mut self, sys: &System) -> bool {
        // STOP, like repeated START, requires SCL high. The selected
        // target holds it low until software clears the address flag.
        match self.phase {
            Phase::Target(Target::Address) => return false,
            Phase::Target(_) => self.release_target(),
            _ => return false,
        }
        self.isr = self.isr & !BUSY | STOPF;
        self.cr2 &= !NACK;
        self.phase = Phase::Idle;
        self.update(sys);
        true
    }
}
