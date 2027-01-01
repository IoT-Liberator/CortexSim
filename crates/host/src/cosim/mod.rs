//! What a co-simulation driver needs from a board (docs/COSIM.md): it works
//! on [`CosimBoard`] only. A program with boards of its own lists them as
//! [`BoardEntry`] values and hands the list to [`serve_command_line`] (or
//! to [`serve`] with its own transport).

mod json;
mod server;
mod session;

pub use server::{serve, serve_command_line};
pub use session::PROTOCOL;

use crate::elf::Elf;
use crate::reset::AfterReset;
use cortexsim_core::chip::Family;
use cortexsim_core::mcu::{Mcu, Stop};

/// One board of a registry.
pub struct BoardEntry {
    /// What `open` calls it.
    pub name: &'static str,
    /// What it is, for people.
    pub about: &'static str,
    /// Where the application's vector table is when a loader that is not
    /// in the image hands over to it.
    pub app_vectors: u32,
    pub open: fn(Setup) -> Result<Box<dyn CosimBoard>, String>,
}

/// A memory that keeps its contents without power, as a co-simulation reads
/// and writes it from outside the board: no bus transfer takes place.
/// Addresses are from 0; the driver keeps them inside [`PersistentMemory::size`].
pub trait PersistentMemory {
    /// Bytes it holds.
    fn size(&self) -> usize;
    /// Replace the contents, from address 0.
    fn load(&mut self, image: &[u8]);
    /// `len` bytes from `at`.
    fn read(&self, at: usize, len: usize) -> Vec<u8>;
    /// Put `data` at `at`, at once and across page boundaries.
    fn write(&mut self, at: usize, data: &[u8]);
    /// Back to the erased state.
    fn blank(&mut self);
    /// What the board's own accesses have done so far.
    fn counts(&self) -> MemoryCounts;
}

/// The counters of [`PersistentMemory::counts`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct MemoryCounts {
    /// Read transfers.
    pub reads: u64,
    pub read_bytes: u64,
    /// Bytes written.
    pub data_writes: u64,
    /// Internal write cycles.
    pub write_cycles: u64,
    /// Accesses refused while a write cycle ran.
    pub busy_nacks: u64,
    /// Write transfers that ended without writing.
    pub aborted_writes: u64,
}

/// The unit at power-on.
pub struct Setup {
    /// Everything loaded into memory, at its load address.
    pub image: Elf,
    /// The vector table the core starts from.
    pub start: u32,
    /// What runs after a system reset.
    pub after_reset: AfterReset,
}

/// A board as a co-simulation sees it. The driver keeps the clock, the
/// serial lines and the errors; the board runs and knows its devices.
pub trait CosimBoard {
    fn mcu(&self) -> &Mcu;
    fn mcu_mut(&mut self) -> &mut Mcu;
    /// Run until virtual time reaches `ns`, or a stop. Resets the firmware
    /// asks for are served inside and end up in [`CosimBoard::resets`].
    fn run_until_ns(&mut self, ns: u64) -> Stop;
    /// The board's serial ports: (number of the USART, its base address).
    fn uarts(&self) -> &'static [(usize, u32)];
    /// The USART that leads to the other end of the co-simulation.
    fn link_uart(&self) -> usize;
    /// Everything USART `n` has sent: (cycle the byte ended, byte).
    fn sent(&self, uart: usize) -> &[(u64, u8)];
    /// Resets so far: (virtual ns, cause).
    fn resets(&self) -> &[(u64, &'static str)];
    /// The reset button (NRST) now.
    fn pin_reset(&mut self);
    /// The supply goes and returns now: [`cut_power`] and the devices that
    /// forget something.
    fn power_cut(&mut self);
    /// The memory the `eeprom_*` requests act on, if the board has one: a
    /// handle on the board's own, not a copy.
    fn persistent_memory(&self) -> Option<Box<dyn PersistentMemory>>;
    /// Keys, contacts and sensor values that [`CosimBoard::set_input`] takes.
    fn inputs(&self) -> &'static [&'static str];
    fn set_input(&mut self, name: &str, value: i64) -> Result<(), String>;
    /// What the outputs and devices do: (name, value).
    fn observe(&self) -> Vec<(&'static str, i64)>;
    /// An address with the firmware's symbol, if known.
    fn describe(&self, addr: u32) -> String {
        format!("{addr:#010x}")
    }
}

/// The chip's side of a power cut: flash keeps what it holds (an erase
/// under way is torn, `Mcu::torn_erase`), SRAM reads 0, bytes on their way
/// into the chip are lost, every peripheral starts over with the power-on
/// flags and the core starts from the vector table at `start`.
pub fn cut_power(mcu: &mut Mcu, start: u32) {
    for q in mcu.sys.p.f4.uart_rx.borrow_mut().iter_mut() {
        q.clear();
    }
    // PORRSTF and PINRSTF; the F4 has BORRSTF next to them.
    let flags = if mcu.chip.family == Family::Stm32F4 { 0x0E00_0000 } else { 0x0C00_0000 };
    mcu.system_reset(flags, None);
    let (base, size) = (mcu.chip.ram_base, mcu.chip.ram_size as usize);
    mcu.load(&vec![0; size], base);
    mcu.halted = false;
    mcu.start_at_vector_table(start);
}
