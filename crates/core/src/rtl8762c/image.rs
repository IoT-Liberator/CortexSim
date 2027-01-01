//! Application images: the 1 KiB header in front of the code, and starting
//! one.
//!
//! VENDOR-PUBLIC: the header is 1024 bytes and starts with these fields in
//! this order (SDK User Guide v1.1, 9.2.2). PUBLIC (one shipped firmware):
//! the values of IC type and image ID, and a vector table right behind the
//! header. FW (another firmware): the execution base names a function a
//! little further on, which the boot code calls; so an execution base right
//! behind the header is taken as a vector table, any other as a function.
//!
//! | Offset | Field |
//! |---|---|
//! | 0x00 | IC type (byte), security version (byte), flags (16 bits) |
//! | 0x04 | image ID, CRC-16 (16 bits each) |
//! | 0x08 | payload length, header excluded |
//! | 0x0C | UUID, 16 bytes |
//! | 0x1C | execution base |
//! | 0x20 | load base |
//! | 0x24 | load length |
//!
//! Integrity: the header holds a CRC-16 or a SHA-256, but what they cover
//! and the CRC's parameters are UNKNOWN (C8). Nothing is checked, and
//! [`Header::integrity_required`] tells when the boot code would.
//!
//! New code of this repository.

use crate::cpu::Memory;
use super::clock;
use crate::soc::Rates;
use crate::mcu::Mcu;

/// VENDOR-PUBLIC.
pub const HEADER_LEN: u32 = 0x400;
/// PUBLIC (one sample).
pub const IC_TYPE: u8 = 5;

const XIP: u16 = 1;
const ENCRYPTED: u16 = 1 << 1;
const ENCRYPTED_LOAD: u16 = 1 << 3;
const CHECK_AT_BOOT: u16 = 1 << 9;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Header {
    pub ic_type: u8,
    pub security_version: u8,
    pub flags: u16,
    pub image_id: u16,
    pub crc16: u16,
    pub payload_len: u32,
    pub uuid: [u8; 16],
    pub exec_base: u32,
    pub load_base: u32,
    pub load_len: u32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ImageError {
    /// Shorter than its header, or than the header says.
    Truncated,
    /// Not an image of this chip.
    IcType(u8),
    Encrypted,
    /// Not executed in place, or not right behind its header: how the boot
    /// code copies such an image is not modelled.
    NotInPlace,
    /// Outside the flash window or not word aligned.
    Address(u32),
    /// Started as a function, the image needs a stack from the caller
    /// ([`Stack::Main`]).
    NoStack,
    /// The initial stack pointer or reset vector points nowhere sensible.
    Vectors { sp: u32, pc: u32 },
}

impl Header {
    pub fn parse(d: &[u8]) -> Result<Header, ImageError> {
        if d.len() < HEADER_LEN as usize {
            return Err(ImageError::Truncated);
        }
        let h = |o: usize| u16::from_le_bytes([d[o], d[o + 1]]);
        let w = |o: usize| u32::from(h(o)) | u32::from(h(o + 2)) << 16;
        let v = Header {
            ic_type: d[0],
            security_version: d[1],
            flags: h(2),
            image_id: h(4),
            crc16: h(6),
            payload_len: w(8),
            uuid: d[0xC..0x1C].try_into().unwrap(),
            exec_base: w(0x1C),
            load_base: w(0x20),
            load_len: w(0x24),
        };
        if v.ic_type != IC_TYPE {
            return Err(ImageError::IcType(v.ic_type));
        }
        if v.flags & (ENCRYPTED | ENCRYPTED_LOAD) != 0 {
            return Err(ImageError::Encrypted);
        }
        Ok(v)
    }

    /// The boot code verifies this image before starting it; this emulator
    /// does not.
    pub fn integrity_required(&self) -> bool {
        self.flags & CHECK_AT_BOOT != 0
    }
}

/// The stack an application starts on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Stack {
    /// MSP from the first word of the vector table.
    FromTable,
    /// The boot code's main stack stays in use, at this address.
    Main(u32),
    /// Started from a task: thread mode on PSP.
    Process { msp: u32, psp: u32 },
}

/// The state in which the boot ROM hands over to an application. All of it
/// is UNKNOWN (C2 to C5, E1). The defaults are the plainest choice, not a
/// finding: vector table in place, its stack, every clock at 40 MHz (the
/// CPU's maximum). Not covered, and so as after a core reset: interrupts
/// enabled by the ROM, a running watchdog, SysTick, an MPU set up by the
/// boot code (the FAQ, 7.2.1.7, says the chip runs with one), RAM content.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct StartState {
    /// None: the application's table in flash. On the RTL8752H the live
    /// table is in RAM (SIBLING).
    pub vtor: Option<u32>,
    pub stack: Stack,
    pub cpu_hz: u32,
    /// Input clocks of the blocks (UNKNOWN: E3).
    pub timer_hz: u32,
    pub i2c_hz: u32,
    pub spi_hz: u32,
}

impl Default for StartState {
    fn default() -> Self {
        let hz = crate::chip::RTL8762CMF.reset_clocks.core_hz;
        StartState { vtor: None, stack: Stack::FromTable, cpu_hz: hz, timer_hz: hz, i2c_hz: hz, spi_hz: hz }
    }
}

use super::rom::own;

impl Mcu {
    /// Put an RTL8762C image with its header at flash address `at` and
    /// start it in state `st`, without any of the boot code's checks.
    pub fn start_rtl_image(&mut self, data: &[u8], at: u32, st: &StartState) -> Result<Header, ImageError> {
        let h = Header::parse(data)?;
        let len = u64::from(h.payload_len) + u64::from(HEADER_LEN);
        if (data.len() as u64) < len {
            return Err(ImageError::Truncated);
        }
        let (f0, f1) = (self.chip.flash_base, self.chip.flash_base + self.chip.flash_size);
        if at & 3 != 0 || at < f0 || u64::from(at) + len > u64::from(f1) {
            return Err(ImageError::Address(at));
        }
        let table = at + HEADER_LEN;
        let inside = h.exec_base >= table && u64::from(h.exec_base) < u64::from(at) + len;
        if h.flags & XIP == 0 || !inside || h.load_base != h.exec_base {
            return Err(ImageError::NotInPlace);
        }
        if h.exec_base != table {
            return self.start_as_function(data, at, st, h);
        }
        if h.payload_len < 8 {
            return Err(ImageError::Truncated);
        }
        let word = |o: usize| u32::from_le_bytes(data[o..o + 4].try_into().unwrap());
        let (sp, pc) = (word(HEADER_LEN as usize), word(HEADER_LEN as usize + 4));
        let (r0, r1) = (self.chip.ram_base, self.chip.ram_base + self.chip.ram_size);
        if sp & 3 != 0 || sp <= r0 || sp > r1 || pc & 1 == 0 || pc < table || u64::from(pc) >= u64::from(at) + len {
            return Err(ImageError::Vectors { sp, pc });
        }
        self.load(&data[..len as usize], at);
        self.set_clocks(st);
        self.start_at_vector_table(table);
        if let Some(v) = st.vtor {
            self.sys.p.write(&self.sys, 0xE000_ED08, 4, v);
        }
        let g = &mut self.cpu.regs;
        match st.stack {
            Stack::FromTable => {}
            Stack::Main(sp) => {
                g.msp = sp;
                g.r[13] = sp;
            }
            Stack::Process { msp, psp } => {
                g.msp = msp;
                g.psp = psp;
                g.r[13] = psp;
                g.control = 2;
            }
        }
        debug_assert_eq!(self.mem.read32(table), sp);
        Ok(h)
    }

    fn set_clocks(&mut self, st: &StartState) {
        let mut c = Rates::all(st.cpu_hz);
        for (line, hz) in [(clock::I2C, st.i2c_hz), (clock::SPI, st.spi_hz), (clock::TIMER, st.timer_hz), (clock::TIMER2, st.timer_hz)] {
            c.line_hz[usize::from(line.0)] = hz;
        }
        self.sys.p.soc.clocks.borrow_mut().set(self.now(), c);
    }

    /// The header names a function, not a vector table: call it on the
    /// caller's stack. It returns to the boot code ([`own::BOOT`]), which
    /// [`super::os`] stands in for.
    fn start_as_function(&mut self, data: &[u8], at: u32, st: &StartState, h: Header) -> Result<Header, ImageError> {
        let Stack::Main(sp) = st.stack else { return Err(ImageError::NoStack) };
        self.load(&data[..(h.payload_len + HEADER_LEN) as usize], at);
        self.set_clocks(st);
        self.cpu.reset(&self.sys, sp, h.exec_base);
        self.cpu.regs.r[14] = own::BOOT | 1;
        self.cpu.deliver_irqs = true;
        if let Some(v) = st.vtor {
            self.sys.p.write(&self.sys, 0xE000_ED08, 4, v);
        }
        Ok(h)
    }
}
