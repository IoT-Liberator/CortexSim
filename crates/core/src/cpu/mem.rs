use std::cell::{Cell, RefCell};
use std::rc::Rc;
use crate::system::WasmSystem;

pub trait Memory {
    fn read8(&self, addr: u32) -> u8;
    fn read16(&self, addr: u32) -> u16;
    fn read32(&self, addr: u32) -> u32;
    fn write8(&mut self, addr: u32, v: u8);
    fn write16(&mut self, addr: u32, v: u16);
    fn write32(&mut self, addr: u32, v: u32);
    /// Raw access bypassing MPU checks (firmware install, DMA as trusted bus
    /// master, driver/debugger reads). Defaults honor checks; FlatMemory
    /// overrides to go straight to the backing bytes.
    fn read8_raw(&self, addr: u32) -> u8 {
        self.read8(addr)
    }
    fn write8_raw(&mut self, addr: u32, v: u8) {
        self.write8(addr, v)
    }
    fn read16_raw(&self, addr: u32) -> u16 {
        self.read16(addr)
    }
}

pub struct MemRegion {
    pub base: u32,
    pub data: Vec<u8>,
}

pub(crate) fn is_periph(addr: u32) -> bool {
    // Fast reject: everything below 0x40000000 (flash, RAM, and below) is
    // never a peripheral — one compare instead of up-to-eight for the
    // entire hot path (fetch + RAM traffic). Peripheral windows pay one
    // extra compare; they are ~0.001 accesses/instruction.
    if addr < 0x40000000 {
        return false;
    }
    (addr < 0x51000000)
        || (addr >= 0x60000000 && addr < 0x62000000)
        || (addr >= 0xA0000000 && addr < 0xA2000000)
        || (addr >= 0xE0000000 && addr < 0xE1000000)
}

/// Flat guest memory for the WASM-native CPU: flash + main SRAM + any number
/// of extra RAM/ROM regions (doom's EXTRAM at 0xC0000000, the WAD image at
/// 0xB8000000, ...). Peripheral addresses route into the Rust model of the
/// system this memory was created for.
///
/// Main flash and its boot alias share one erased, per-instance arena with
/// the FPEC. Only load() and a completed controller operation modify it.
pub struct FlatMemory {
    pub(crate) flash: Rc<[Cell<u8>]>,
    pub ram: Vec<u8>,
    pub extra: Vec<MemRegion>,
    pub flash_base: u32,
    pub ram_base: u32,
    /// Last unmapped access (read or write), for diagnostics. Reads of
    /// unmapped memory return 0; writes are dropped.
    pub bad: Cell<Option<u32>>,
    /// Reads below the flash size at address 0 return flash (the STM32
    /// boot alias with BOOT0 low and SYSCFG_MEMRMP 0). Writes there stay
    /// unmapped.
    pub boot_alias: bool,
    /// Base of a second read window onto the flash (RTL8762C).
    pub flash_mirror: Option<u32>,
    /// Set by everything that keeps a round of a loop from being still: any
    /// store, any peripheral access (loads too, the F103 signature and option
    /// bytes among them), an unmapped access, and any change to CPU state
    /// beyond r0-r15 and xPSR. A new such path must set it. Loads from flash,
    /// RAM, extra regions, the boot alias, the flash mirror and the SRAM
    /// bit-band alias leave it clear: they read memory and do nothing else.
    pub(crate) touched: Cell<bool>,
    /// While set, data loads note the words they read in `reads` (see
    /// `still`). They go through the watchpoint gate, which costs nothing
    /// otherwise.
    recording: Cell<bool>,
    reads: RefCell<Vec<u32>>,
    /// A test's wrong proof: the still-round rule reads no mark.
    #[cfg(test)]
    pub(super) blind: Cell<bool>,
    /// A test's wrong proof: a carried one is believed without a look.
    #[cfg(test)]
    pub(super) deaf: Cell<bool>,
    /// A test's wrong proof: a carried one leaves out bytes in words that
    /// cannot be read whole.
    #[cfg(test)]
    pub(super) holed: Cell<bool>,
    /// How often loads were noted.
    #[cfg(test)]
    pub(super) recordings: Cell<u32>,
    /// The system this memory belongs to: peripheral windows, the MPU and
    /// watchpoints are reached through it.
    pub(crate) sys: Rc<WasmSystem>,
}

impl FlatMemory {
    pub fn new(sys: Rc<WasmSystem>, flash_size: usize, ram_size: usize) -> Self {
        let flash: Rc<[Cell<u8>]> = vec![Cell::new(0xff); flash_size].into();
        sys.p.bind_flash(flash.clone());
        Self {
            flash,
            ram: vec![0; ram_size],
            extra: Vec::new(),
            flash_base: 0x08000000,
            ram_base: 0x20000000,
            bad: Cell::new(None),
            boot_alias: false,
            flash_mirror: None,
            touched: Cell::new(false),
            recording: Cell::new(false),
            reads: RefCell::new(Vec::new()),
            #[cfg(test)]
            blind: Cell::new(false),
            #[cfg(test)]
            deaf: Cell::new(false),
            #[cfg(test)]
            holed: Cell::new(false),
            #[cfg(test)]
            recordings: Cell::new(0),
            sys,
        }
    }

    #[inline(always)]
    pub(super) fn touch(&self) {
        self.touched.set(true);
    }

    /// The mark as the still-round rule reads it.
    #[inline(always)]
    pub(super) fn marked(&self) -> bool {
        #[cfg(test)]
        if self.blind.get() {
            return false;
        }
        self.touched.get()
    }

    /// Start noting loads. No watchpoint is armed.
    pub(super) fn record_loads(&self) {
        #[cfg(test)]
        self.recordings.set(self.recordings.get() + 1);
        self.reads.borrow_mut().clear();
        self.recording.set(true);
        self.sys.swd.watch_gate.set(true);
    }

    /// Stop noting loads; the words noted since [`Self::record_loads`].
    pub(super) fn stop_recording(&self) -> Vec<u32> {
        if !self.recording.replace(false) {
            return Vec::new();
        }
        self.sys.swd.watch_gate.set(self.sys.swd.any_watch());
        self.reads.take()
    }

    /// The gate is closed only to note loads: accesses take their usual way.
    fn only_noting(&self) -> bool {
        self.recording.get() && !self.sys.mpu_gate_on() && !self.sys.swd.any_watch()
    }

    #[cold]
    #[inline(never)]
    fn note(&self, addr: u32, len: u32) {
        if !self.recording.get() {
            return;
        }
        let mut reads = self.reads.borrow_mut();
        for word in [addr & !3, addr.wrapping_add(len - 1) & !3] {
            if reads.len() <= super::still::MAX_READS && !reads.contains(&word) {
                reads.push(word);
            }
        }
    }

    /// Is `addr` in RAM or an extra region, as opposed to flash or an alias
    /// of it.
    pub(super) fn in_writable(&self, addr: u32) -> bool {
        !self.in_flash(addr) && (self.in_ram(addr) || self.extra_idx(addr).is_some())
    }

    /// The `N` bytes of one region at `addr` as a load finds them, where
    /// looking does nothing else.
    pub(super) fn peek<const N: usize>(&self, addr: u32) -> Option<[u8; N]> {
        let mut out = [0; N];
        self.with_bytes(addr, N, |i, b| {
            out[i] = b;
            true
        })
        .then_some(out)
    }

    /// Whether the bytes at `addr` are `then`.
    pub(super) fn holds(&self, addr: u32, then: &[u8]) -> bool {
        self.with_bytes(addr, then.len(), |i, b| then[i] == b)
    }

    /// Give `f` each of `len` bytes of one region at `addr`, resolved as
    /// `read8_raw` does, until it says false. False too when no one region
    /// holds them.
    fn with_bytes(&self, addr: u32, len: usize, mut f: impl FnMut(usize, u8) -> bool) -> bool {
        let within = |base: u32, size: usize| {
            let o = addr.checked_sub(base)? as usize;
            (o < size && len <= size - o).then_some(o)
        };
        if let Some(o) = within(self.flash_base, self.flash.len()) {
            self.flash[o..o + len].iter().enumerate().all(|(i, c)| f(i, c.get()))
        } else if let Some(o) = within(self.ram_base, self.ram.len()) {
            self.ram[o..o + len].iter().enumerate().all(|(i, &b)| f(i, b))
        } else if let Some(r) = self.extra_idx(addr).map(|i| &self.extra[i]) {
            within(r.base, r.data.len()).is_some_and(|o| r.data[o..o + len].iter().enumerate().all(|(i, &b)| f(i, b)))
        } else if let Some(a) = self.alias(addr, len as u32) {
            let o = (a - self.flash_base) as usize;
            self.flash[o..o + len].iter().enumerate().all(|(i, c)| f(i, c.get()))
        } else {
            false
        }
    }

    pub(super) fn in_flash(&self, addr: u32) -> bool {
        addr >= self.flash_base && (addr - self.flash_base) < self.flash.len() as u32
    }
    /// Boot alias, signature and option bytes of the F103 map (no chip
    /// description).
    fn special(&self, addr: u32) -> bool {
        self.sys.p.chip.is_none()
            && (addr < self.flash.len() as u32 || (0x1fff_f7e0..0x1fff_f810).contains(&addr))
    }

    fn in_ram(&self, addr: u32) -> bool {
        addr >= self.ram_base && (addr - self.ram_base) < self.ram.len() as u32
    }

    /// Contiguous-RAM range check for bulk multi-transfer fast paths: the
    /// whole [base, base+4*nwords) must sit in the single RAM vec with no
    /// wraparound (then every word hits the plain-vec path — no per-word
    /// region/MPU/watch/peripheral gates needed; callers still gate those
    /// once up front and take the legacy loop otherwise).
    pub(crate) fn ram_range_ok(&self, base: u32, nwords: u32) -> bool {
        if nwords == 0 {
            return false;
        }
        let last = base.wrapping_add((nwords - 1) * 4);
        last >= base && self.in_ram(base) && self.in_ram(last.wrapping_add(3))
    }
    fn extra_idx(&self, addr: u32) -> Option<usize> {
        self.extra
            .iter()
            .position(|r| addr >= r.base && (addr - r.base) < r.data.len() as u32)
    }

    /// Map a zeroed extra region in bulk. `load()` builds regions byte by
    /// byte (quadratic for megabyte images); pre-mapping makes WAD/EXTRAM
    /// setup O(size) with a fast fill. Matches the JS driver, which zeroes
    /// every extra_ram region at map time.
    pub fn map_extra(&mut self, base: u32, size: usize) {
        self.extra.push(MemRegion { base, data: vec![0; size] });
    }

    /// Load `data` at `base`, writing through flash protection. Bytes landing
    /// in flash or RAM go there; bytes landing anywhere else create (or
    /// extend) an extra region, so ELF segments / WAD images just work.
    pub fn load(&mut self, data: &[u8], base: u32) {
        for (i, &b) in data.iter().enumerate() {
            let a = base.wrapping_add(i as u32);
            if self.in_flash(a) {
                self.flash[(a - self.flash_base) as usize].set(b);
            } else if self.in_ram(a) {
                self.ram[(a - self.ram_base) as usize] = b;
            } else if is_periph(a) {
                // never load firmware into MMIO
            } else if let Some(idx) = self.extra_idx(a) {
                let r = &mut self.extra[idx];
                r.data[(a - r.base) as usize] = b;
            } else {
                // extend backwards into a touching region, else create one
                let mut done = false;
                for r in self.extra.iter_mut() {
                    if a.wrapping_add(1) == r.base {
                        r.base = a;
                        r.data.insert(0, b);
                        done = true;
                        break;
                    }
                    if a == r.base.wrapping_add(r.data.len() as u32) {
                        r.data.push(b);
                        done = true;
                        break;
                    }
                }
                if !done {
                    self.extra.push(MemRegion { base: a, data: vec![b] });
                }
            }
        }
    }

    /// Exact per-byte fallbacks for the wide fast paths below: MPU/watch
    /// armed, region-straddling or unmapped tails. Outlined cold so the
    /// hot skeletons stay JIT-inlinable.
    #[cold]
    #[inline(never)]
    fn read16_slow(&self, addr: u32) -> u16 {
        let lo = self.read8(addr) as u16;
        let hi = self.read8(addr + 1) as u16;
        lo | (hi << 8)
    }
    #[cold]
    #[inline(never)]
    fn read32_slow(&self, addr: u32) -> u32 {
        let b0 = self.read8(addr) as u32;
        let b1 = self.read8(addr + 1) as u32;
        let b2 = self.read8(addr + 2) as u32;
        let b3 = self.read8(addr + 3) as u32;
        b0 | (b1 << 8) | (b2 << 16) | (b3 << 24)
    }
    #[cold]
    #[inline(never)]
    fn write16_slow(&mut self, addr: u32, v: u16) {
        self.write8(addr, (v & 0xFF) as u8);
        self.write8(addr + 1, (v >> 8) as u8);
    }
    #[cold]
    #[inline(never)]
    fn write32_slow(&mut self, addr: u32, v: u32) {
        self.write8(addr, (v & 0xFF) as u8);
        self.write8(addr + 1, ((v >> 8) & 0xFF) as u8);
        self.write8(addr + 2, ((v >> 16) & 0xFF) as u8);
        self.write8(addr + 3, ((v >> 24) & 0xFF) as u8);
    }
}

impl Memory for FlatMemory {
    #[inline(always)]
    fn read8(&self, addr: u32) -> u8 {
        // MPU data-read gate: one mirrored-flag load + branch when disabled
        // (debugger, DMA and firmware-install paths use raw variants instead).
        // The peripheral arm is outlined cold so the hot RAM/flash skeleton
        // stays small enough for the JIT to inline (see MPU_ON docs).
        if self.sys.mpu_gate_on() {
            core::hint::cold_path();
            if !self.sys.mpu_check_data_slow(addr, false) {
                return 0;
            }
        }
        if is_periph(addr) {
            return self.read8_periph_cold(addr);
        }
        // Data watchpoint (GDB Z3/Z4): one mirror load + branch when
        // disarmed. Fetches bypass this entirely via read16_raw/read8_raw.
        if self.sys.watch_on() {
            core::hint::cold_path();
            self.note(addr, 1);
            self.sys.swd.check_watch(addr, 1, false);
        }
        self.read8_raw_unchecked(addr)
    }

    fn read8_raw(&self, addr: u32) -> u8 {
        if is_periph(addr) {
            return self.read8_periph_cold(addr);
        }
        self.read8_raw_unchecked(addr)
    }

    fn read16(&self, addr: u32) -> u16 {
        if is_periph(addr) {
            self.touch();
            return self.sys.p.read(&self.sys, addr, 2) as u16;
        }
        // Gates armed (MPU enforcement / GDB watchpoints): exact per-byte
        // path — permissions can differ across subregions. Otherwise one
        // region resolve serves the whole halfword (the old body re-ran
        // all gates per byte: 2x MPU + 2x periph + 2x watchpoint checks).
        if self.sys.mpu_gate_on() || self.sys.watch_on() {
            core::hint::cold_path();
            if !self.only_noting() {
                return self.read16_slow(addr);
            }
            self.note(addr, 2);
        }
        if self.in_flash(addr) {
            let o = (addr - self.flash_base) as usize;
            if o + 1 < self.flash.len() {
                return (unsafe { self.flash.get_unchecked(o).get() as u16 }) | ((unsafe { self.flash.get_unchecked(o + 1).get() as u16 }) << 8);
            }
            return self.read16_slow(addr);
        } else if self.in_ram(addr) {
            let o = (addr - self.ram_base) as usize;
            if o + 1 < self.ram.len() {
                return (unsafe { *self.ram.get_unchecked(o) as u16 }) | ((unsafe { *self.ram.get_unchecked(o + 1) as u16 }) << 8);
            }
            return self.read16_slow(addr);
        } else if let Some(idx) = self.extra_idx(addr) {
            let r = &self.extra[idx];
            let o = (addr - r.base) as usize;
            if o + 1 < r.data.len() {
                return (unsafe { *r.data.get_unchecked(o) as u16 }) | ((unsafe { *r.data.get_unchecked(o + 1) as u16 }) << 8);
            }
            return self.read16_slow(addr);
        }
        if let Some(a) = self.alias(addr, 2) {
            return self.read16(a);
        }
        if self.special(addr) { return self.read16_slow(addr); }
        // Unmapped: legacy lands bad on the LAST byte touched (addr+1).
        self.mark_bad(addr, 2, false);
        0
    }
    fn read16_raw(&self, addr: u32) -> u16 {
        // Raw fetch decoration (MPU fault records); periph window still
        // routes to the model (a fetch there is diagnosed, not executed).
        // Single region resolve: fetches run every instruction, and the old
        // body paid 3x is_periph + 2x raw byte paths per halfword.
        if is_periph(addr) {
            self.touch();
            return self.sys.p.read(&self.sys, addr, 2) as u16;
        }
        if self.in_flash(addr) {
            let o = (addr - self.flash_base) as usize;
            if o + 1 < self.flash.len() {
                return (unsafe { self.flash.get_unchecked(o).get() as u16 }) | ((unsafe { self.flash.get_unchecked(o + 1).get() as u16 }) << 8);
            }
        } else if self.in_ram(addr) {
            let o = (addr - self.ram_base) as usize;
            if o + 1 < self.ram.len() {
                return (unsafe { *self.ram.get_unchecked(o) as u16 }) | ((unsafe { *self.ram.get_unchecked(o + 1) as u16 }) << 8);
            }
        } else if let Some(idx) = self.extra_idx(addr) {
            let r = &self.extra[idx];
            let o = (addr - r.base) as usize;
            if o + 1 < r.data.len() {
                return (unsafe { *r.data.get_unchecked(o) as u16 }) | ((unsafe { *r.data.get_unchecked(o + 1) as u16 }) << 8);
            }
        }
        let lo = self.read8_raw(addr) as u16;
        let hi = self.read8_raw(addr + 1) as u16;
        lo | (hi << 8)
    }
    #[inline(always)]
    fn read32(&self, addr: u32) -> u32 {
        if (0x2200_0000..0x2400_0000).contains(&addr) {
            if !self.sys.p.policies.has_sram_bitband {
                self.mark_bad(addr, 4, false);
                return 0;
            }
            let (byte, bit) = sram_bit(addr);
            return u32::from((self.read8(byte) >> bit) & 1);
        }
        if is_periph(addr) {
            self.touch();
            return self.sys.p.read(&self.sys, addr, 4);
        }
        // One region resolve per word (old body: 4x gated byte reads).
        if self.sys.mpu_gate_on() || self.sys.watch_on() {
            core::hint::cold_path();
            if !self.only_noting() {
                return self.read32_slow(addr);
            }
            self.note(addr, 4);
        }
        if self.in_flash(addr) {
            let o = (addr - self.flash_base) as usize;
            if o + 3 < self.flash.len() {
                return (unsafe { self.flash.get_unchecked(o).get() as u32 })
                    | ((unsafe { self.flash.get_unchecked(o + 1).get() as u32 }) << 8)
                    | ((unsafe { self.flash.get_unchecked(o + 2).get() as u32 }) << 16)
                    | ((unsafe { self.flash.get_unchecked(o + 3).get() as u32 }) << 24);
            }
            return self.read32_slow(addr);
        } else if self.in_ram(addr) {
            let o = (addr - self.ram_base) as usize;
            if o + 3 < self.ram.len() {
                return (unsafe { *self.ram.get_unchecked(o) as u32 })
                    | ((unsafe { *self.ram.get_unchecked(o + 1) as u32 }) << 8)
                    | ((unsafe { *self.ram.get_unchecked(o + 2) as u32 }) << 16)
                    | ((unsafe { *self.ram.get_unchecked(o + 3) as u32 }) << 24);
            }
            return self.read32_slow(addr);
        } else if let Some(idx) = self.extra_idx(addr) {
            let r = &self.extra[idx];
            let o = (addr - r.base) as usize;
            if o + 3 < r.data.len() {
                return (unsafe { *r.data.get_unchecked(o) as u32 })
                    | ((unsafe { *r.data.get_unchecked(o + 1) as u32 }) << 8)
                    | ((unsafe { *r.data.get_unchecked(o + 2) as u32 }) << 16)
                    | ((unsafe { *r.data.get_unchecked(o + 3) as u32 }) << 24);
            }
            return self.read32_slow(addr);
        }
        if let Some(a) = self.alias(addr, 4) {
            return self.read32(a);
        }
        if self.special(addr) { return self.read32_slow(addr); }
        // Unmapped: legacy lands bad on the LAST byte touched (addr+3).
        self.mark_bad(addr, 4, false);
        0
    }
    fn write8(&mut self, addr: u32, v: u8) {
        self.touch();
        // MPU data-write gate (denials drop the store).
        if self.sys.mpu_gate_on() {
            core::hint::cold_path();
            if !self.sys.mpu_check_data_slow(addr, true) {
                return;
            }
        }
        if is_periph(addr) {
            return self.write8_periph_cold(addr, v);
        }
        // Data watchpoint (GDB Z2/Z4): armed check only; the store still
        // lands — HW halts AFTER the matching instruction completes, and
        // the run loop stops on top of the next one.
        if self.sys.watch_on() {
            core::hint::cold_path();
            self.sys.swd.check_watch(addr, 1, true);
        }
        self.write8_raw_unchecked(addr, v)
    }

    fn write8_raw(&mut self, addr: u32, v: u8) {
        self.touch();
        if is_periph(addr) {
            return self.write8_periph_cold(addr, v);
        }
        self.write8_raw_unchecked(addr, v)
    }

    fn write16(&mut self, addr: u32, v: u16) {
        self.touch();
        if is_periph(addr) {
            self.sys.p.write(&self.sys, addr, 2, v as u32);
            return;
        }
        if self.sys.p.chip.is_none() && (self.in_flash(addr) || (0x1fff_f800..0x1fff_f810).contains(&addr)) {
            if self.sys.mpu_gate_on() &&
                (!self.sys.mpu_check_data_slow(addr, true) || !self.sys.mpu_check_data_slow(addr + 1, true)) {
                return;
            }
            if self.sys.watch_on() { self.sys.swd.check_watch(addr, 2, true); }
            self.sys.p.flash_store(&self.sys, addr, v);
            return;
        }
        // One region resolve per halfword (old body: 2x gated byte stores).
        if self.sys.mpu_gate_on() || self.sys.watch_on() {
            core::hint::cold_path();
            if !self.only_noting() {
                return self.write16_slow(addr, v);
            }
        }
        if self.in_ram(addr) {
            let o = (addr - self.ram_base) as usize;
            if o + 1 < self.ram.len() {
                unsafe { *self.ram.get_unchecked_mut(o) = (v & 0xFF) as u8; }
                unsafe { *self.ram.get_unchecked_mut(o + 1) = (v >> 8) as u8; }
                return;
            }
            return self.write16_slow(addr, v);
        } else if self.in_flash(addr) {
            let o = (addr - self.flash_base) as usize;
            if o + 1 < self.flash.len() {
                return self.flash_store(addr, 2, v as u32);
            }
            return self.write16_slow(addr, v);
        } else if let Some(idx) = self.extra_idx(addr) {
            if self.sysmem_store(idx, addr, 2, v as u32) {
                return;
            }
            let r = &mut self.extra[idx];
            let o = (addr - r.base) as usize;
            if o + 1 < r.data.len() {
                unsafe { *r.data.get_unchecked_mut(o) = (v & 0xFF) as u8; }
                unsafe { *r.data.get_unchecked_mut(o + 1) = (v >> 8) as u8; }
                return;
            }
            return self.write16_slow(addr, v);
        }
        // Unmapped: legacy lands bad on the LAST byte touched (addr+1).
        self.mark_bad(addr, 2, true);
    }
    fn write32(&mut self, addr: u32, v: u32) {
        self.touch();
        if (0x2200_0000..0x2400_0000).contains(&addr) {
            if !self.sys.p.policies.has_sram_bitband {
                return self.mark_bad(addr, 4, true);
            }
            let (byte, bit) = sram_bit(addr);
            let old = self.read8(byte);
            self.write8(byte, (old & !(1 << bit)) | (((v & 1) as u8) << bit));
            return;
        }
        if is_periph(addr) {
            self.sys.p.write(&self.sys, addr, 4, v);
            return;
        }
        // One region resolve per word (old body: 4x gated byte stores).
        if self.sys.mpu_gate_on() || self.sys.watch_on() {
            core::hint::cold_path();
            if !self.only_noting() {
                return self.write32_slow(addr, v);
            }
        }
        if self.in_ram(addr) {
            let o = (addr - self.ram_base) as usize;
            if o + 3 < self.ram.len() {
                unsafe { *self.ram.get_unchecked_mut(o) = (v & 0xFF) as u8; }
                unsafe { *self.ram.get_unchecked_mut(o + 1) = ((v >> 8) & 0xFF) as u8; }
                unsafe { *self.ram.get_unchecked_mut(o + 2) = ((v >> 16) & 0xFF) as u8; }
                unsafe { *self.ram.get_unchecked_mut(o + 3) = ((v >> 24) & 0xFF) as u8; }
                return;
            }
            return self.write32_slow(addr, v);
        } else if self.in_flash(addr) {
            let o = (addr - self.flash_base) as usize;
            if o + 3 < self.flash.len() {
                return self.flash_store(addr, 4, v);
            }
            return self.write32_slow(addr, v);
        } else if let Some(idx) = self.extra_idx(addr) {
            if self.sysmem_store(idx, addr, 4, v) {
                return;
            }
            let r = &mut self.extra[idx];
            let o = (addr - r.base) as usize;
            if o + 3 < r.data.len() {
                unsafe { *r.data.get_unchecked_mut(o) = (v & 0xFF) as u8; }
                unsafe { *r.data.get_unchecked_mut(o + 1) = ((v >> 8) & 0xFF) as u8; }
                unsafe { *r.data.get_unchecked_mut(o + 2) = ((v >> 16) & 0xFF) as u8; }
                unsafe { *r.data.get_unchecked_mut(o + 3) = ((v >> 24) & 0xFF) as u8; }
                return;
            }
            return self.write32_slow(addr, v);
        }
        // Unmapped: legacy lands bad on the LAST byte touched (addr+3).
        self.mark_bad(addr, 4, true);
    }
}

impl FlatMemory {
    /// Fused 32-bit fetch for wide instructions: one call + one region
    /// resolve instead of two read16_raw calls. Returns None unless
    /// pc..pc+3 sits in a single non-peripheral region — the caller then
    /// falls back to two read16_raw fetches, preserving exact bad-record
    /// and model behavior at region edges and peripheral windows (a fetch
    /// there is diagnosed, not executed). No MPU/data gates: the exec gate
    /// in run() already enforced read permission (same contract as
    /// read16_raw). Keep this inline in the native interpreter loop.
    #[inline(always)]
    pub(crate) fn fetch32_raw(&self, pc: u32) -> Option<u32> {
        if is_periph(pc) {
            return None;
        }
        if self.in_flash(pc) {
            let o = (pc - self.flash_base) as usize;
            if o + 3 < self.flash.len() {
                return Some(
                    (unsafe { self.flash.get_unchecked(o).get() as u32 })
                        | ((unsafe { self.flash.get_unchecked(o + 1).get() as u32 }) << 8)
                        | ((unsafe { self.flash.get_unchecked(o + 2).get() as u32 }) << 16)
                        | ((unsafe { self.flash.get_unchecked(o + 3).get() as u32 }) << 24),
                );
            }
            return None;
        } else if self.in_ram(pc) {
            let o = (pc - self.ram_base) as usize;
            if o + 3 < self.ram.len() {
                return Some(
                    (unsafe { *self.ram.get_unchecked(o) as u32 })
                        | ((unsafe { *self.ram.get_unchecked(o + 1) as u32 }) << 8)
                        | ((unsafe { *self.ram.get_unchecked(o + 2) as u32 }) << 16)
                        | ((unsafe { *self.ram.get_unchecked(o + 3) as u32 }) << 24),
                );
            }
            return None;
        } else if let Some(idx) = self.extra_idx(pc) {
            let r = &self.extra[idx];
            let o = (pc - r.base) as usize;
            if o + 3 < r.data.len() {
                return Some(
                    (unsafe { *r.data.get_unchecked(o) as u32 })
                        | ((unsafe { *r.data.get_unchecked(o + 1) as u32 }) << 8)
                        | ((unsafe { *r.data.get_unchecked(o + 2) as u32 }) << 16)
                        | ((unsafe { *r.data.get_unchecked(o + 3) as u32 }) << 24),
                );
            }
            return None;
        }
        None
    }
    /// Third-halfword fetch for triple templates (T1/T2): replicates the
    /// fetch32 containment discipline for pc+4 (single non-peripheral
    /// region, else 0 — and 0 matches no triple-second shape). Never
    /// speculative in practice (a reached pair with a non-branching
    /// second always fetches pc+4 next), but the gate keeps region edges
    /// and peripheral windows exact. Outlined like fetch32_raw: run() is
    /// already huge.
    #[inline(never)]
    pub(crate) fn fetch_third(&self, pc: u32) -> u16 {
        let a = pc.wrapping_add(4);
        if is_periph(a) {
            return 0;
        }
        if self.in_flash(a) {
            let o = (a - self.flash_base) as usize;
            if o + 1 < self.flash.len() {
                return (unsafe { self.flash.get_unchecked(o).get() as u16 })
                    | ((unsafe { self.flash.get_unchecked(o + 1).get() as u16 }) << 8);
            }
            return 0;
        } else if self.in_ram(a) {
            let o = (a - self.ram_base) as usize;
            if o + 1 < self.ram.len() {
                return (unsafe { *self.ram.get_unchecked(o) as u16 })
                    | ((unsafe { *self.ram.get_unchecked(o + 1) as u16 }) << 8);
            }
            return 0;
        } else if let Some(idx) = self.extra_idx(a) {
            let r = &self.extra[idx];
            let o = (a - r.base) as usize;
            if o + 1 < r.data.len() {
                return (unsafe { *r.data.get_unchecked(o) as u16 })
                    | ((unsafe { *r.data.get_unchecked(o + 1) as u16 }) << 8);
            }
            return 0;
        }
        0
    }
    #[inline(always)]
    fn read8_raw_unchecked(&self, addr: u32) -> u8 {
        // Containment is proven by in_flash/in_ram/extra_idx before each
        // index, so unchecked loads are sound — and they keep the JIT from
        // re-emitting a bounds check per byte (the #1 cost in the fetch
        // path after devirtualization).
        if self.in_flash(addr) {
            unsafe { self.flash.get_unchecked((addr - self.flash_base) as usize).get() }
        } else if self.in_ram(addr) {
            unsafe { *self.ram.get_unchecked((addr - self.ram_base) as usize) }
        } else if let Some(idx) = self.extra_idx(addr) {
            let r = &self.extra[idx];
            unsafe { *r.data.get_unchecked((addr - r.base) as usize) }
        } else if let Some(a) = self.alias(addr, 1) {
            unsafe { self.flash.get_unchecked((a - self.flash_base) as usize).get() }
        } else if self.special(addr) {
            if addr < self.flash.len() as u32 {
                self.flash[addr as usize].get()
            } else {
                self.touch();
                self.sys.p.read(&self.sys, addr, 1) as u8
            }
        } else {
            self.mark_bad(addr, 1, false);
            0
        }
    }

    #[inline(always)]
    fn write8_raw_unchecked(&mut self, addr: u32, v: u8) {
        if self.in_flash(addr) {
            // Byte stores never program the halfword-wide F1 flash.
            if self.sys.p.chip.is_some() {
                self.flash_store(addr, 1, v as u32);
            }
        } else if self.in_ram(addr) {
            unsafe { *self.ram.get_unchecked_mut((addr - self.ram_base) as usize) = v; }
        } else if let Some(idx) = self.extra_idx(addr) {
            if self.sysmem_store(idx, addr, 1, v as u32) {
                return;
            }
            let r = &mut self.extra[idx];
            unsafe { *r.data.get_unchecked_mut((addr - r.base) as usize) = v; }
        } else {
            self.mark_bad(addr, 1, true);
        }
    }

    /// The flash address a read of `len` bytes at `addr` aliases, if any.
    #[cold]
    fn alias(&self, addr: u32, len: u32) -> Option<u32> {
        if let Some(o) = self.flash_mirror.and_then(|m| addr.checked_sub(m)) {
            return (o as u64 + len as u64 <= self.flash.len() as u64).then(|| self.flash_base + o);
        }
        (self.boot_alias && (addr as u64 + len as u64) <= self.flash.len() as u64)
            .then(|| self.flash_base + addr)
    }

    /// Record an access of `len` bytes outside every region (strict mode
    /// reports it): by its last byte, or by its first where the policy says so.
    #[cold]
    #[inline(never)]
    fn mark_bad(&self, addr: u32, len: u32, write: bool) {
        self.touch();
        let last = addr.wrapping_add(len - 1);
        self.bad.set(Some(last));
        let addr = if self.sys.p.policies.unmapped_reported_by_first_byte { addr } else { last };
        self.sys.strict_record(addr, write, crate::system::StrictKind::Unmapped);
    }

    /// A CPU store into flash: the chip's flash controller applies its
    /// programming rules.
    #[cold]
    #[inline(never)]
    fn flash_store(&mut self, addr: u32, size: u32, v: u32) {
        let o = (addr - self.flash_base) as usize;
        self.sys.p.chip_flash_store(&self.sys, addr, size, v, &self.flash[o..]);
    }

    /// A CPU store into identification and option bytes that belong to the
    /// flash controller, which decides what changes.
    /// False: not such a store.
    #[cold]
    #[inline(never)]
    fn sysmem_store(&mut self, idx: usize, addr: u32, size: u32, v: u32) -> bool {
        let Some(c) = self.sys.p.chip else { return false };
        if !self.sys.p.policies.sysmem_stores_go_to_flash_controller || addr.wrapping_sub(c.sysmem_base) >= c.sysmem_size {
            return false;
        }
        let r = &mut self.extra[idx];
        let o = (addr - r.base) as usize;
        let cells: Vec<Cell<u8>> = r.data[o..].iter().copied().map(Cell::new).collect();
        self.sys.p.chip_flash_store(&self.sys, addr, size, v, &cells);
        for (b, c) in r.data[o..].iter_mut().zip(&cells) {
            *b = c.get();
        }
        true
    }

    /// Fill `len` bytes at `addr` outside flash and RAM.
    pub fn fill_sysmem(&mut self, addr: u32, len: u32, v: u8) {
        if let Some(idx) = self.extra_idx(addr) {
            let r = &mut self.extra[idx];
            let o = (addr - r.base) as usize;
            let end = (o + len as usize).min(r.data.len());
            r.data[o..end].fill(v);
        }
    }

    /// Erase `len` bytes of flash at `addr` to 0xFF (applied by the driver
    /// when the flash model starts an erase).
    pub fn flash_erase(&mut self, addr: u32, len: u32) {
        for k in 0..len {
            if let Some(o) = (addr + k).checked_sub(self.flash_base) {
                if (o as usize) < self.flash.len() {
                    self.flash[o as usize].set(0xFF);
                }
            }
        }
    }

    #[cold]
    #[inline(never)]
    fn read8_periph_cold(&self, addr: u32) -> u8 {
        self.touch();
        // Single width-1 model read (mirrors the JS memReadHook, which
        // takes the low byte). The model aligns internally.
        self.sys.p.read(&self.sys, addr, 1) as u8
    }

    #[cold]
    #[inline(never)]
    fn write8_periph_cold(&self, addr: u32, v: u8) {
        // Single width-1 model write. Never split a wider guest store
        // into byte RMWs here: each model write can have side effects
        // (a USART DR write emits a UART char), so one guest store must
        // equal exactly one model call, like the JS memWriteHook.
        self.sys.p.write(&self.sys, addr, 1, v as u32);
    }
}

/// Every 32-bit alias word maps to one bit of the first MiB of SRAM.
fn sram_bit(alias: u32) -> (u32, u32) {
    (0x2000_0000 + ((alias - 0x2200_0000) >> 5), (alias >> 2) & 7)
}

#[cfg(all(test, feature = "stm32f1"))]
#[test]
fn sram_bitband_changes_one_bit_in_real_memory() {
    let _guard = crate::test_util::lock();
    crate::init();
    let mut m = crate::test_util::flat_memory(0x100, 0x100);
    m.write8(0x2000_001a, 0x24);
    let alias = 0x2200_0000 + 0x1a * 32 + 3 * 4;
    m.write32(alias, 1);
    assert_eq!(m.read8(0x2000_001a), 0x2c);
    assert_eq!(m.read32(alias), 1);
    m.write32(alias, 2);
    assert_eq!(m.read8(0x2000_001a), 0x24);
}
