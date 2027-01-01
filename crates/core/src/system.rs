use std::cell::RefCell;
use std::cell::Cell;
use std::rc::{Rc, Weak};
use std::collections::HashMap;
use crate::peripherals::{Peripherals, gpio::GpioPorts};
use crate::ext_devices::ExtDevices;

/// A software SPI bus the host queued before the peripherals were built:
/// (name, cs, clk, miso, mosi).
pub type QueuedSoftwareSpi = (String, Option<String>, String, String, String);

/// What a re-init does not touch. All of this used to be process-wide, so it
/// outlived `init()`; an MCU that is re-initialized keeps it the same way.
pub struct Kept {
    /// Text the guest wrote to its USARTs.
    pub uart_output: String,
    /// External devices attached by the host.
    pub ext: ExtDevices,
    pub software_spis: Vec<QueuedSoftwareSpi>,
    pub i2c_start_break: bool,
    pub i2c_start_break_hit: bool,
    pub cpu_sleeping: bool,
    pub intr_primask: u32,
    pub intr_basepri: u32,
    pub watchdog_reset: bool,
    pub iwdg_snapshot: Option<String>,
    /// Watchdog diagnostics already emitted. Bounded across MCU reboots,
    /// including reset loops.
    pub iwdg_records: u8,
    pub dbg_idcode: u32,
    pub boot_pin_high: bool,
    pub adc: crate::peripherals::adc::Inputs,
    pub gpio_slew: u32,
    pub spi_flash_cs_changes: u32,
}

impl Default for Kept {
    fn default() -> Self {
        Self {
            uart_output: String::new(),
            ext: ExtDevices::default(),
            software_spis: Vec::new(),
            i2c_start_break: false,
            i2c_start_break_hit: false,
            cpu_sleeping: false,
            intr_primask: 0,
            intr_basepri: 0,
            watchdog_reset: false,
            iwdg_snapshot: None,
            iwdg_records: 0,
            dbg_idcode: 0x1001_6410,
            boot_pin_high: false,
            adc: crate::peripherals::adc::Inputs::default(),
            gpio_slew: 0,
            spi_flash_cs_changes: 0,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DmaDir { Read, Write, MemCopy }

#[derive(Debug, Clone)]
pub struct DmaTransfer {
    pub direction: DmaDir,
    pub stream_idx: usize,
    pub dma_name: &'static str,
    pub src: u32,
    pub dst: u32,
    pub size: usize,
    pub peri_addr: u32,
    pub peripheral: bool,
    pub peripheral_size: usize,
    pub sample: Option<u32>,
}

impl DmaTransfer {
    pub fn to_u32_vec(&self) -> Vec<u32> {
        vec![
            self.direction as u32,
            self.stream_idx as u32,
            self.src,
            self.dst,
            self.size as u32,
            self.peri_addr,
            self.peripheral as u32,
        ]
    }
}

#[derive(Debug, Clone)]
pub enum VmEvent {
    SpiTransfer { channel: u8, tx: Vec<u8>, rx: Vec<u8>, stamp: u64 },
    I2cStart { channel: u8, addr: u8, read: bool },
    I2cWrite { channel: u8, byte: u8 },
    I2cRead { channel: u8 },
    I2cStop { channel: u8 },
    UartTx { usart: u8, byte: u8 },
    ExtiEdge { line: u8 },
    AdcDone { adc: u8, chan: u8 },
    TimUpdate { tim: u8 },
    DacWrite { chan: u8, value: u32 },
    CrcResult { value: u32 },
    RtcAlarm { alarm: u32 },
    WdogReset { which: u8 },
    CanTx { can: u8, id: u32, len: u8, data: [u8; 8] },
    CanRx { can: u8, id: u32, len: u8, data: [u8; 8] },
    TimCapture { tim: u8, ch: u8, value: u32 },
    FsmcAccess { bank: u8, offset: u32, write: bool, size: u8, value: u32 },
    UsbIn { ep: u8, data: Vec<u8> },
    I2cAlert { channel: u8, asserted: bool },
    /// OTG_FS host-mode OUT/SETUP completion (host -> device bytes).
    HostTx { ch: u8, ep: u8, setup: bool, data: Vec<u8> },
    /// OTG_FS host-mode IN token request (device -> host): feed with
    /// otg_host_feed_in.
    HostRx { ch: u8, ep: u8, len: u32 },
    /// ARM ITM stimulus port 0 byte (firmware printf channel).
    ItmByte { port: u8, byte: u8 },
}

/// ARMv7-M MPU region (RBAR + RASR shadows). Plain Copy data behind one
/// Cell on WasmSystem: config writes are rare, checks are hot.
#[derive(Debug, Clone, Copy, Default)]
pub struct MpuRegion {
    pub rbar: u32,
    pub rasr: u32,
}

/// ARMv7-M MPU state: 8 regions + control + fault mirrors + the CPU's
/// current privilege (maintained by the core on MSR CONTROL and exception
/// transitions — FlatMemory has no CPU context of its own).
/// Semantics: docs/CPU.md "Memory protection"; AP table verified against
/// the ARMv7-M ARM (v7-M 0b111 == 0b110: RO/RO) and CMSIS core_cm3.h.
///
/// Layout note: field-level Cells, NOT Cell<MpuState> — `enabled()` must stay
/// a single load. (Measured: the per-access cost was the sys()+call overhead,
/// not struct copies; the hot path avoids calls entirely via MPU_ON above.)
#[derive(Debug)]
pub struct MpuState {
    pub ctrl: Cell<u32>,
    pub rnr: Cell<u8>,
    pub privileged: Cell<bool>,
    pub mmfsr: Cell<u8>,
    pub mmfar: Cell<u32>,
    pub mmfar_valid: Cell<bool>,
    pub regions: [Cell<MpuRegion>; 8],
}

impl Default for MpuState {
    fn default() -> Self {
        Self {
            ctrl: Cell::new(0),
            rnr: Cell::new(0),
            privileged: Cell::new(true), // reset state is privileged
            mmfsr: Cell::new(0),
            mmfar: Cell::new(0),
            mmfar_valid: Cell::new(false),
            regions: std::array::from_fn(|_| Cell::new(MpuRegion::default())),
        }
    }
}

/// Private Peripheral Bus: always privileged-accessible, unprivileged-
/// inaccessible and non-executable, regardless of MPU configuration.
fn in_ppb(addr: u32) -> bool {
    (0xE000_0000..0xE001_0000).contains(&addr)
}

impl MpuState {
    #[inline(always)]
    pub fn enabled(&self) -> bool {
        self.ctrl.get() & 1 != 0
    }

    pub(crate) fn sel(&self) -> usize {
        (self.rnr.get() & 7) as usize
    }

    #[cfg(feature = "stm32f1")]
    /// Test-only region programmer (bypasses RBAR/RASR ordering).
    #[cfg(test)]
    fn set_region(&self, idx: usize, rbar: u32, rasr: u32) {
        self.regions[idx].set(MpuRegion { rbar, rasr });
    }

    /// Highest-numbered enabled region containing `addr`: (base, size,
    /// rasr). A subregion disabled via SRD does not match (falls through to
    /// lower regions). Sizes < 32 B (SIZE field 0/1, reserved) never match.
    fn match_region(&self, addr: u64) -> Option<(u64, u64, u32)> {
        for slot in self.regions.iter().rev() {
            let r = slot.get();
            if r.rasr & 1 == 0 {
                continue;
            }
            let size_field = (r.rasr >> 1) & 0x1F;
            if size_field < 2 {
                continue;
            }
            let size: u64 = 1u64 << (size_field + 1);
            let base: u64 = (r.rbar as u64) & !(size - 1);
            if addr.wrapping_sub(base) >= size {
                continue;
            }
            if size >= 256 {
                let sub = ((addr - base) / (size / 8)) as u32;
                if (r.rasr >> (8 + sub)) & 1 != 0 {
                    continue;
                }
            }
            return Some((base, size, r.rasr));
        }
        None
    }

    /// AP[2:0] gate for the current privilege. Table (ARMv7-M):
    /// 000 none; 001 priv-RW; 010 priv-RW/user-RO; 011 full; 100 reserved
    /// (deny); 101 priv-RO; 110/111 RO/RO.
    fn ap_allows(&self, ap: u32, write: bool) -> bool {
        let priv_ = self.privileged.get();
        if write {
            // Writable: full(3), or any priv-RW bit with privilege.
            ap == 3 || (priv_ && (ap == 1 || ap == 2))
        } else {
            // Readable: everything except none(0)/reserved(4); 1 and 5 need priv.
            match ap {
                0 | 4 => false,
                1 | 5 => priv_,
                _ => true,
            }
        }
    }

    fn region_allows(&self, rasr: u32, write: bool) -> bool {
        self.ap_allows((rasr >> 24) & 7, write)
    }

    /// Data access gate. Unmatched addresses use the background map, which
    /// needs PRIVDEFENA + privilege.
    pub fn data_allow(&self, addr: u32, write: bool) -> bool {
        if !self.enabled() {
            return true;
        }
        if in_ppb(addr) {
            return self.privileged.get();
        }
        match self.match_region(addr as u64) {
            Some((_, _, rasr)) => self.region_allows(rasr, write),
            None => self.privileged.get() && (self.ctrl.get() & 4 != 0),
        }
    }

    /// Instruction-fetch gate: needs read permission for the current
    /// privilege plus XN clear (executable implies readable on v7-M).
    /// PPB is never executable.
    pub fn exec_allow(&self, addr: u32) -> bool {
        if !self.enabled() {
            return true;
        }
        if in_ppb(addr) {
            return false;
        }
        match self.match_region(addr as u64) {
            Some((_, _, rasr)) => self.region_allows(rasr, false) && (rasr & (1 << 28)) == 0,
            None => self.privileged.get() && (self.ctrl.get() & 4 != 0),
        }
    }
}

pub struct WasmSystem {
    pub p: Rc<Peripherals>,
    pub pending_dma: RefCell<Vec<DmaTransfer>>,
    pub absorb_buf: RefCell<Vec<u8>>,
    dma_completions: Cell<u32>,
    /// Only the upstream peripheral demo assumes that CCR.EN forces
    /// transfer without a hardware request and auto-clears at completion.
    #[cfg(test)]
    pub(crate) demo_dma_on_enable: Cell<bool>,
    /// Virtual-peripheral transaction event queue (SPI/I2C/USART), drained by the host.
    pub event_queue: RefCell<Vec<VmEvent>>,
    /// Injected MISO bytes per SPI channel (virtual device -> MCU).
    pub spi_miso: RefCell<HashMap<u8, Vec<u8>>>,
    /// Channels a host has served via spi_inject_miso (bitmask).
    /// The SPI DR-write handler batch-breaks on queue-empty writes to
    /// such channels so the host's per-byte response lands before the
    /// guest's DR read (without the break the guest reads the stale
    /// queue head / anchor fallback — SD CMD8 echo shifts by a batch).
    pub spi_virtual: std::cell::Cell<u32>,
    /// Injected RX bytes per I2C channel (virtual device -> MCU).
    pub i2c_rx: RefCell<HashMap<u8, Vec<u8>>>,
    /// Interrupt-dispatch policy state (batch budget) — shared by every
    /// driver loop so dispatch stays identical.
    pub intr: RefCell<crate::interrupts::IntrDispatch>,
    /// ARMv7-M MPU state (registers live in the SCB delegate to this).
    pub mpu: MpuState,
    /// ARM debug-port slice (SWD DP + MEM-AP + DHCSR/DCRSR/DCRDR/DEMCR +
    /// watchpoints + JTAG TAP). Registers live in the SCB delegate here.
    pub swd: crate::peripherals::swd::SwdState,
    /// Set when I2C1 DR is written with the R-bit set; the native driver
    /// drains it per batch for the hi2c Mode RAM patch. Taken (cleared) on read.
    pub i2c_dr_hook: Cell<bool>,

    // ---- Everything below was a process-wide static. One per MCU now. ----
    /// Text the guest wrote to its USARTs.
    pub uart_output: RefCell<String>,
    /// External devices attached by the host.
    pub ext: RefCell<ExtDevices>,
    pub software_spis: RefCell<Vec<QueuedSoftwareSpi>>,
    /// Instructions executed up to the last batch boundary.
    count: Cell<u64>,
    /// Instructions executed so far in the current CPU slice, mirrored by
    /// `Cpu::run` on every op. Guest reads of sub-batch clocks (SysTick VAL,
    /// DWT CYCCNT) add it so polls move mid-batch instead of jumping at its
    /// end. Zero between batches.
    progress: Cell<u32>,
    /// Set when an I2C START (address phase) is generated; the CPU run loop
    /// breaks the batch at the next op boundary so the host can answer the
    /// I2cStart event (inject RX bytes) before the guest's first DR read.
    i2c_start_break: Cell<bool>,
    /// Set when the CPU loop actually broke for a pending start-break.
    /// `process_batch` reports it so the host defers IRQ dispatch for that
    /// batch: dispatching first would run the guest's ADDR/RXNE ISRs, which
    /// read DR, before the host injects RX bytes.
    i2c_start_break_hit: Cell<bool>,
    /// Live WFI/WFE sleep mirror for power-state queries: set when the core
    /// halts in WFI/WFE, cleared on exception entry and reset.
    pub cpu_sleeping: Cell<bool>,
    /// The exception the core is handling (IPSR), for ICSR.VECTACTIVE.
    pub vect_active: Cell<u32>,
    /// Interrupt masks copied from the CPU on each batch, and the
    /// pending hint, shared with the interrupt controller.
    pub irq: Rc<crate::peripherals::nvic::IrqShared>,
    pub(crate) watchdog_reset: Cell<bool>,
    /// One pending watchdog expiry snapshot, consumed by the bench before reset.
    iwdg_snapshot: RefCell<Option<String>>,
    iwdg_records: Cell<u8>,
    /// MPU-enable mirror for the per-access fast path: one load and a branch
    /// when the MPU is off. Synced on build and on every MPU CTRL write.
    mpu_on: Cell<bool>,
    /// Debug MCU IDCODE reported at 0xE0042000 (STM32F103 by default;
    /// GD32F103 reports 0x2BA01477).
    pub(crate) dbg_idcode: Cell<u32>,
    /// BOOT0 strap: false boots main flash, true the system-memory bootloader.
    pub(crate) boot_pin_high: Cell<bool>,
    /// Peripheral write tap: records (address, size, value) while enabled.
    pub(crate) write_tap: Cell<bool>,
    /// The driver's (JS) watchers want `write_log`.
    pub(crate) js_tap: Cell<bool>,
    pub(crate) write_log: RefCell<Vec<u32>>,
    /// A test harness's watch on an address range: (lo, hi, writes as
    /// (cycle, address, value)).
    pub(crate) write_watch: RefCell<Option<(u32, u32, Vec<(u64, u32, u32)>)>>,
    pub(crate) adc: crate::peripherals::adc::Inputs,
    /// Optional GPIO output slew delay in instructions, 0 = instant.
    pub(crate) gpio_slew: Cell<u32>,
    /// Pin-change events: flat [port, pin, level, tcount] quads.
    pub(crate) gpio_pin_events: RefCell<Vec<u32>>,
    /// Control handle of the board's Bosch IMU, if it has one.
    pub(crate) imu: RefCell<Weak<RefCell<crate::peripherals::bosch::Bosch>>>,
    pub(crate) bootloader: RefCell<crate::peripherals::bootloader::State>,
    pub(crate) spi_flash_cs_changes: Cell<u32>,
    /// Loaded image windows ((flash_base, len), (ram_base, len)) once the
    /// CPU and its memory exist.
    pub(crate) mem_ranges: Cell<Option<((u32, u32), (u32, u32))>>,
    /// Guest memory, lent for the duration of a host call that may reach the
    /// bootloader responder (see `with_guest_memory`).
    guest_mem: Cell<*mut crate::cpu::mem::FlatMemory>,
    /// Strict-access bookkeeping (see [`StrictState`]).
    pub strict: StrictState,
    /// The chip this system was built from, when built from a description.
    pub chip: Option<&'static crate::chip::ChipDesc>,
}

/// One access the models could not serve faithfully: an address no model
/// covers, or a register a model does not implement.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct StrictError {
    pub addr: u32,
    pub write: bool,
    /// Instruction count when it happened.
    pub at: u64,
    pub kind: StrictKind,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StrictKind {
    /// No model and no memory covers the address.
    Unmapped,
    /// A model covers the address but does not implement that register.
    Unmodelled,
}

/// Strict mode: every unmapped or unmodelled access is recorded instead of
/// silently reading 0 or dropping the write. The run loop stops on the
/// first record when `stop` is set.
pub struct StrictState {
    pub on: Cell<bool>,
    pub errors: RefCell<Vec<StrictError>>,
    /// FPEXC.EN (bit 30): FP enabled; reset set.
    pub fpexc_en: Cell<bool>,
    /// A model changed its scheduling: the runner must end the slice and
    /// recompute the next event.
    pub resched: Cell<bool>,
}

impl Default for StrictState {
    fn default() -> Self {
        Self { on: Cell::new(false), errors: RefCell::new(Vec::new()), fpexc_en: Cell::new(true), resched: Cell::new(false) }
    }
}

impl WasmSystem {
    /// Record a strict-mode violation (no-op when strict mode is off).
    pub fn strict_record(&self, addr: u32, write: bool, kind: StrictKind) {
        if self.strict.on.get() {
            let at = self.effective_instruction_count();
            let mut e = self.strict.errors.borrow_mut();
            if e.len() < 4096 {
                e.push(StrictError { addr, write, at, kind });
            }
            // End the slice after this instruction so the runner sees the
            // error with the CPU right behind the access.
            self.strict.resched.set(true);
        }
    }
    /// A model covers `addr` but does not implement the register.
    pub fn strict_unmodelled(&self, addr: u32, write: bool) {
        self.strict_record(addr, write, StrictKind::Unmodelled);
    }
    /// Ask the runner to end the slice and recompute the next event.
    pub fn request_resched(&self) {
        self.strict.resched.set(true);
    }
    pub fn take_resched(&self) -> bool {
        self.strict.resched.replace(false)
    }
    pub fn strict_errors(&self) -> usize {
        self.strict.errors.borrow().len()
    }

    pub fn new() -> Self {
        Self::build(Kept::default(), None)
    }

    pub fn new_svd(svd_xml: &str) -> Self {
        Self::build(Kept::default(), Some(svd_xml))
    }

    /// Build the peripherals and a system around them. `kept` carries what a
    /// re-init leaves alone (see [`Kept`]); a first build passes the default.
    pub fn build(kept: Kept, svd_xml: Option<&str>) -> Self {
        let gpio = GpioPorts::default();
        let p = Rc::new(match svd_xml {
            Some(xml) => Peripherals::from_svd(xml, gpio, &kept.ext),
            None => Peripherals::new_wasm(gpio, &kept.ext),
        });
        Self::register_software_spis(&p, &kept.software_spis, &kept.ext);
        Self::register_touchscreen_gpios(&p, &kept.ext);
        let imu = p.gpio.borrow().imu.clone();
        let irq = p.nvic.borrow().shared.clone();
        Self::build_with(kept, p, irq, imu)
    }

    fn build_with(
        kept: Kept,
        p: Rc<Peripherals>,
        irq: Rc<crate::peripherals::nvic::IrqShared>,
        imu: Weak<RefCell<crate::peripherals::bosch::Bosch>>,
    ) -> Self {
        irq.primask.set(kept.intr_primask);
        irq.basepri.set(kept.intr_basepri);
        let sys = WasmSystem {
            p,
            pending_dma: RefCell::new(Vec::new()),
            dma_completions: Cell::new(0),
            absorb_buf: RefCell::new(Vec::new()),
            #[cfg(test)]
            demo_dma_on_enable: Cell::new(false),
            event_queue: RefCell::new(Vec::new()),
            spi_miso: RefCell::new(HashMap::new()),
            spi_virtual: std::cell::Cell::new(0),
            i2c_rx: RefCell::new(HashMap::new()),
            intr: RefCell::new(crate::interrupts::IntrDispatch::default()),
            i2c_dr_hook: Cell::new(false),
            mpu: MpuState::default(),
            swd: crate::peripherals::swd::SwdState::default(),
            uart_output: RefCell::new(kept.uart_output),
            ext: RefCell::new(kept.ext),
            software_spis: RefCell::new(kept.software_spis),
            count: Cell::new(0),
            progress: Cell::new(0),
            i2c_start_break: Cell::new(kept.i2c_start_break),
            i2c_start_break_hit: Cell::new(kept.i2c_start_break_hit),
            cpu_sleeping: Cell::new(kept.cpu_sleeping),
            vect_active: Cell::new(0),
            irq,
            watchdog_reset: Cell::new(kept.watchdog_reset),
            iwdg_snapshot: RefCell::new(kept.iwdg_snapshot),
            iwdg_records: Cell::new(kept.iwdg_records),
            mpu_on: Cell::new(false),
            dbg_idcode: Cell::new(kept.dbg_idcode),
            boot_pin_high: Cell::new(kept.boot_pin_high),
            write_tap: Cell::new(false),
            js_tap: Cell::new(false),
            write_log: RefCell::new(Vec::new()),
            write_watch: RefCell::new(None),
            adc: kept.adc,
            gpio_slew: Cell::new(kept.gpio_slew),
            gpio_pin_events: RefCell::new(Vec::new()),
            imu: RefCell::new(imu),
            bootloader: RefCell::new(Default::default()),
            spi_flash_cs_changes: Cell::new(kept.spi_flash_cs_changes),
            mem_ranges: Cell::new(None),
            guest_mem: Cell::new(std::ptr::null_mut()),
            strict: StrictState::default(),
            chip: None,
        };
        sys.sync_mpu_gate();
        sys
    }

    /// A system built from a chip description: its memory map, interrupt
    /// count, core peripherals and the models of its family. Strict mode on.
    pub fn new_chip(chip: &'static crate::chip::ChipDesc) -> Self {
        let kept = Kept::default();
        let gpio = GpioPorts::default();
        let p = Rc::new(Peripherals::from_chip(chip, gpio, &kept.ext));
        let irq = p.nvic.borrow().shared.clone();
        let imu = p.gpio.borrow().imu.clone();
        let mut sys = Self::build_with(kept, p, irq, imu);
        sys.chip = Some(chip);
        sys.dbg_idcode.set(chip.idcode);
        sys.strict.on.set(true);
        sys
    }

    /// Take out what a re-init keeps, leaving this system spent.
    pub fn into_kept(&self) -> Kept {
        Kept {
            uart_output: self.uart_output.take(),
            ext: self.ext.take(),
            software_spis: self.software_spis.take(),
            i2c_start_break: self.i2c_start_break.get(),
            i2c_start_break_hit: self.i2c_start_break_hit.get(),
            cpu_sleeping: self.cpu_sleeping.get(),
            intr_primask: self.irq.primask.get(),
            intr_basepri: self.irq.basepri.get(),
            watchdog_reset: self.watchdog_reset.get(),
            iwdg_snapshot: self.iwdg_snapshot.take(),
            iwdg_records: self.iwdg_records.get(),
            dbg_idcode: self.dbg_idcode.get(),
            boot_pin_high: self.boot_pin_high.get(),
            adc: self.adc.clone(),
            gpio_slew: self.gpio_slew.get(),
            spi_flash_cs_changes: self.spi_flash_cs_changes.get(),
        }
    }

    // ---- Virtual time -------------------------------------------------

    #[inline(always)]
    pub fn instruction_count(&self) -> u64 {
        self.count.get()
    }

    /// Boundary count plus this slice's progress.
    #[inline(always)]
    pub fn effective_instruction_count(&self) -> u64 {
        self.count.get() + self.progress.get() as u64
    }

    #[inline(always)]
    pub fn batch_progress_store(&self, v: u32) {
        self.progress.set(v);
    }

    pub fn advance_instruction_count(&self, n: u64) {
        self.count.set(self.count.get().wrapping_add(n));
        if self.p.chip.is_none() && self.cpu_sleeping.get() && self.p.in_deep_sleep() {
            // SysTick uses an absolute epoch. Shift it with board time so
            // a wake does not charge the scheduler for a stopped clock.
            let mut nvic = self.p.nvic.borrow_mut();
            nvic.last_systick_trigger = nvic.last_systick_trigger.wrapping_add(n);
        }
    }

    #[cfg(feature = "stm32f1")]
    pub(crate) fn set_instruction_count(&self, n: u64) {
        self.count.set(n);
    }

    // ---- I2C start break ----------------------------------------------

    pub fn request_i2c_start_break(&self) {
        self.i2c_start_break.set(true);
    }

    /// The CPU polls this at every instruction boundary.
    #[inline(always)]
    pub fn take_i2c_start_break(&self) -> bool {
        self.i2c_start_break.get() && self.i2c_start_break.replace(false)
    }

    pub fn note_i2c_start_break_hit(&self) {
        self.i2c_start_break_hit.set(true);
    }

    pub fn take_i2c_start_break_hit(&self) -> bool {
        self.i2c_start_break_hit.replace(false)
    }

    // ---- Watchdog -----------------------------------------------------

    pub fn is_watchdog_reset_requested(&self) -> bool {
        self.watchdog_reset.replace(false)
    }

    pub fn request_watchdog_reset(&self) {
        self.watchdog_reset.set(true);
    }

    pub(crate) fn record_iwdg_expiry(&self, snapshot: impl FnOnce() -> String) {
        if self.iwdg_records.get() >= 8 {
            return;
        }
        let mut pending = self.iwdg_snapshot.borrow_mut();
        if pending.is_none() {
            *pending = Some(snapshot());
            self.iwdg_records.set(self.iwdg_records.get() + 1);
        }
    }

    pub fn take_iwdg_diag(&self) -> Option<String> {
        self.iwdg_snapshot.borrow_mut().take()
    }

    // ---- Hot-path mirrors ---------------------------------------------

    /// Fast-path MPU gate: true only while the MPU is enabled.
    #[inline(always)]
    pub(crate) fn mpu_gate_on(&self) -> bool {
        self.mpu_on.get()
    }

    /// Sync the mirror from live CTRL state. Call after any CTRL write.
    pub(crate) fn sync_mpu_gate(&self) {
        self.mpu_on.set(self.mpu.enabled());
    }

    /// Hot-loop halt check (cpu run + dispatch entry).
    #[inline(always)]
    pub(crate) fn debug_halted(&self) -> bool {
        self.swd.halt.get()
    }

    #[cfg(feature = "stm32f1")]
    pub(crate) fn set_debug_halt(&self, h: bool) {
        self.swd.halt.set(h);
    }

    #[cfg(feature = "stm32f1")]
    /// Sync halt from DHCSR C bits: halted = C_DEBUGEN && C_HALT.
    pub(crate) fn sync_debug_halt_from_dhcsr(&self, dhcsr: u32) {
        self.swd.halt.set(dhcsr & 3 == 3);
    }

    /// Hot-path watch gate (FlatMemory read8/write8).
    #[inline(always)]
    pub(crate) fn watch_on(&self) -> bool {
        self.swd.watch_gate.get()
    }

    /// Hot-loop poll gate: maybe an IRQ is pending.
    #[inline(always)]
    pub(crate) fn nvic_pending_hint(&self) -> bool {
        self.irq.hint.get()
    }

    pub(crate) fn nvic_drop_hint(&self) {
        self.irq.hint.set(false);
    }

    /// Copy PRIMASK and BASEPRI from the CPU.
    #[inline(always)]
    pub fn set_intr_masks(&self, primask: u32, basepri: u32) {
        self.irq.primask.set(primask);
        self.irq.basepri.set(basepri);
    }

    // ---- Peripheral write tap -----------------------------------------

    pub(crate) fn record_write(&self, addr: u32, size: u8, value: u32) {
        if self.js_tap.get() {
            self.write_log.borrow_mut().extend_from_slice(&[addr, size as u32, value]);
        }
        if let Some((lo, hi, log)) = self.write_watch.borrow_mut().as_mut() {
            if (*lo..*hi).contains(&addr) {
                log.push((self.effective_instruction_count(), addr, value));
            }
        }
    }

    /// Record every peripheral write to `lo..hi` from now on, with the
    /// cycle it happened at (an observer, as a Renode model watching the
    /// bus is). None stops watching.
    pub fn watch_writes(&self, range: Option<(u32, u32)>) {
        *self.write_watch.borrow_mut() = range.map(|(lo, hi)| (lo, hi, Vec::new()));
        self.write_tap.set(self.js_tap.get() || range.is_some());
    }

    /// The watched writes so far, as (cycle, address, value); clears them.
    pub fn take_watched_writes(&self) -> Vec<(u64, u32, u32)> {
        self.write_watch.borrow_mut().as_mut().map(|w| std::mem::take(&mut w.2)).unwrap_or_default()
    }

    // ---- Guest memory for the bootloader responder ----------------------

    #[cfg(feature = "stm32f1")]
    /// Run `f` with the guest memory reachable from peripheral code. Only the
    /// system-memory bootloader needs it, when a host call feeds it a byte.
    pub(crate) fn with_guest_memory<R>(
        &self,
        mem: Option<&mut crate::cpu::mem::FlatMemory>,
        f: impl FnOnce() -> R,
    ) -> R {
        struct Lend<'a>(&'a Cell<*mut crate::cpu::mem::FlatMemory>, *mut crate::cpu::mem::FlatMemory);
        impl Drop for Lend<'_> {
            fn drop(&mut self) {
                self.0.set(self.1);
            }
        }
        let lent = mem.map_or(std::ptr::null_mut(), |m| m as *mut _);
        let _restore = Lend(&self.guest_mem, self.guest_mem.replace(lent));
        f()
    }

    /// The guest memory lent by `with_guest_memory`, if any.
    pub(crate) fn guest_memory<R>(
        &self,
        f: impl FnOnce(&mut crate::cpu::mem::FlatMemory) -> R,
    ) -> Option<R> {
        let mem = self.guest_mem.replace(std::ptr::null_mut());
        if mem.is_null() {
            return None;
        }
        // The lender holds the only other path to this memory and does not
        // use it until `with_guest_memory` returns. Taking the pointer out
        // for the call keeps a nested use from aliasing it.
        let out = f(unsafe { &mut *mem });
        self.guest_mem.set(mem);
        Some(out)
    }

    /// Record the CPU's current privilege for MPU checks (FlatMemory has no
    /// CPU context of its own). Called on MSR CONTROL, exception entry
    /// (always privileged) and exception return.
    pub fn set_privileged(&self, priv_: bool) {
        self.mpu.privileged.set(priv_);
    }

    /// MPU-gated CPU data access. Fast no-op unless the MPU is enabled.
    /// Denials record MMFSR/MMFAR + pend MemManage (escalating to HardFault
    /// without MEMFAULTENA) and report false (readers return 0, writers drop).
    /// Inlined hot path: one flag load + branch when the MPU is off
    /// (the common case) — the region scan lives in the cold outline below
    /// so the per-access cost collapses to ~2 wasm ops after inlining.
    #[inline(always)]
    pub fn mpu_check_data(&self, addr: u32, write: bool) -> bool {
        if !self.mpu.enabled() {
            return true;
        }
        Self::mpu_check_data_slow(self, addr, write)
    }

    #[cold]
    #[inline(never)]
    pub(crate) fn mpu_check_data_slow(&self, addr: u32, write: bool) -> bool {
        if self.mpu.data_allow(addr, write) {
            return true;
        }
        self.report_memmanage(addr, false);
        false
    }

    /// MPU-gated instruction fetch. Denials report like data faults (IACCVIOL,
    /// no MMFAR) and report false; the core then halts loudly via CpuFault
    /// instead of silently running forbidden code.
    /// Inlined hot path (see mpu_check_data): one flag load + branch.
    #[inline(always)]
    pub fn mpu_check_exec(&self, addr: u32) -> bool {
        if !self.mpu.enabled() {
            return true;
        }
        Self::mpu_check_exec_slow(self, addr)
    }

    #[cold]
    #[inline(never)]
    pub(crate) fn mpu_check_exec_slow(&self, addr: u32) -> bool {
        if self.mpu.exec_allow(addr) {
            return true;
        }
        self.report_memmanage(addr, true);
        false
    }

    fn report_memmanage(&self, addr: u32, exec: bool) {
        if exec {
            self.mpu.mmfsr.set(self.mpu.mmfsr.get() | (1 << 0)); // IACCVIOL
        } else {
            self.mpu.mmfsr.set(self.mpu.mmfsr.get() | (1 << 1) | (1 << 7)); // DACCVIOL + MMARVALID
            self.mpu.mmfar.set(addr);
            self.mpu.mmfar_valid.set(true);
        }
        // Escalate to HardFault unless the MemManage handler is enabled.
        let shcsr = self.p.read(self, 0xE000ED24, 4);
        let irq = if shcsr & (1 << 16) != 0 { -12 } else { -13 };
        self.p.nvic.borrow_mut().set_intr_pending(irq);
    }

    fn register_software_spis(p: &Peripherals, configs: &[QueuedSoftwareSpi], ext_devices: &ExtDevices) {
        use crate::peripherals::sw_spi::{SoftwareSpi, SoftwareSpiConfig};
        for (name, cs, clk, miso, mosi) in configs.iter() {
            let config = SoftwareSpiConfig {
                name: name.clone(),
                cs: cs.clone(),
                clk: clk.clone(),
                miso: miso.clone(),
                mosi: mosi.clone(),
            };
            SoftwareSpi::register(config, &mut p.gpio.borrow_mut(), ext_devices);
        }
    }

    fn register_touchscreen_gpios(p: &Peripherals, ext_devices: &ExtDevices) {
        for ts in &ext_devices.touchscreens {
            ts.borrow_mut().setup_gpio(&mut p.gpio.borrow_mut());
        }
    }

    pub fn queue_dma_transfer(&self, t: DmaTransfer) {
        self.pending_dma.borrow_mut().push(t);
    }

    pub fn pending_dma_count(&self) -> usize {
        self.pending_dma.borrow().len()
    }

    pub fn take_pending_dma_transfer(&self, index: usize) -> Option<DmaTransfer> {
        let mut pending = self.pending_dma.borrow_mut();
        if index < pending.len() {
            Some(pending.remove(index))
        } else {
            None
        }
    }

    pub fn take_pending_dma_transfers(&self) -> Vec<DmaTransfer> {
        let mut pending = self.pending_dma.borrow_mut();
        std::mem::take(&mut *pending)
    }

    /// DMA pump helper: absorb `size` bytes from the peripheral at `addr`
    /// (periph_read chunks <= 4, little-endian packed) into the side buffer.
    /// Returns the byte offset for dma_absorb_take(). Absorbs immediately so
    /// JS only writes the result to RAM once per transfer.
    pub fn dma_absorb_store(&self, addr: u32, size: usize) -> usize {
        let mut buf = self.absorb_buf.borrow_mut();
        let off = buf.len();
        let mut j = 0u32;
        while (j as usize) < size {
            let chunk = std::cmp::min(4, size as u32 - j);
            let val = self.p.read(&*self, addr, chunk as u8);
            for k in 0..chunk {
                buf.push(((val >> (k * 8)) & 0xFF) as u8);
            }
            j += chunk;
        }
        off
    }

    /// Fetch [offset, offset+len) of the absorbed bytes. One pump can absorb
    /// for SEVERAL periph->mem transfers, each taken with its own offset, so
    /// the buffer is only released once the take reaches its end — clearing on
    /// the first take dropped every later transfer's bytes. dma_pump_all()
    /// clears it up front, so an abandoned plan cannot leak into the next pump.
    pub fn dma_absorb_take(&self, offset: usize, len: usize) -> Vec<u8> {
        let mut buf = self.absorb_buf.borrow_mut();
        if offset >= buf.len() {
            return Vec::new();
        }
        let end = buf.len().min(offset.saturating_add(len));
        let out = buf[offset..end].to_vec();
        if end >= buf.len() {
            buf.clear();
        }
        out
    }

    /// Drop any bytes left over from a previous pump (see dma_absorb_take).
    pub fn dma_absorb_reset(&self) {
        self.absorb_buf.borrow_mut().clear();
    }

    #[cfg(feature = "stm32f1")]
    /// Pump ADC and UART RX snapshots directly into SRAM. A mixed batch,
    /// MMIO target or unsupported width still uses the general two-stage
    /// plan so that all device reads precede any writes. The direct path
    /// cannot re-enter a peripheral, and retains the queue allocation.
    pub(crate) fn dma_pump(&self, mem: &mut crate::cpu::mem::FlatMemory) {
        let mut pending = self.pending_dma.borrow_mut();
        if pending.is_empty() {
            return;
        }
        let fits = pending.iter().all(|t| {
            t.direction == DmaDir::Read && t.sample.is_some()
                && matches!(t.size, 1 | 2 | 4) && matches!(t.peripheral_size, 1 | 2 | 4)
                && t.dst >= mem.ram_base
                && (t.dst - mem.ram_base) as usize + t.size <= mem.ram.len()
        });
        if !fits {
            drop(pending);
            let plan = self.dma_build_plan();
            self.dma_exec_plan(mem, &plan);
            return;
        }
        self.dma_absorb_reset();
        for t in pending.drain(..) {
            let at = (t.dst - mem.ram_base) as usize;
            let mask = u32::MAX >> (32 - 8 * t.peripheral_size);
            let bytes = (t.sample.unwrap() & mask).to_le_bytes();
            mem.ram[at..at + t.size].copy_from_slice(&bytes[..t.size]);
            self.mark_dma_completed(t.stream_idx, true);
        }
    }

    /// One data operation followed by a completion for each accepted beat.
    /// No peripheral RefCell is held across an MMIO read/write. In particular,
    /// the device being written can request its next beat during execution.
    pub fn dma_build_plan(&self) -> Vec<u32> {
        self.dma_absorb_reset();
        let mut plan = Vec::new();
        for t in self.take_pending_dma_transfers() {
            let memory = t.size as u32;
            let peripheral = t.peripheral_size as u32;
            let widths = memory | (peripheral << 8);
            match t.direction {
                DmaDir::MemCopy => {
                    let widths = if t.src == t.peri_addr {
                        peripheral | (memory << 8)
                    } else { widths };
                    plan.extend([0, t.src, t.dst, widths]);
                }
                DmaDir::Read => {
                    let value = t.sample.unwrap_or_else(|| {
                        self.p.read(self, t.peri_addr, peripheral as u8)
                    });
                    let mask = u32::MAX >> (32 - 8 * peripheral);
                    plan.extend([1, t.dst, memory, value & mask]);
                }
                DmaDir::Write => plan.extend([2, t.src, widths, t.peri_addr]),
            }
            plan.extend([3, t.stream_idx as u32, 0, 0]);
        }
        plan
    }

    /// The DMA master accesses memory independently of the CPU MPU.
    pub fn dma_exec_plan(&self, mem: &mut dyn crate::cpu::mem::Memory, plan: &[u32]) {
        fn load(mem: &dyn crate::cpu::mem::Memory, addr: u32, width: u32) -> u32 {
            (0..width).fold(0, |v, i| v | ((mem.read8_raw(addr.wrapping_add(i)) as u32) << (8 * i)))
        }
        fn store(mem: &mut dyn crate::cpu::mem::Memory, addr: u32, width: u32, value: u32) {
            for i in 0..width {
                mem.write8_raw(addr.wrapping_add(i), (value >> (8 * i)) as u8);
            }
        }
        for item in plan.chunks_exact(4) {
            let (op, a, b, c) = (item[0], item[1], item[2], item[3]);
            match op {
                0 => {
                    let value = load(mem, a, c & 0xFF);
                    store(mem, b, c >> 8, value);
                }
                1 => store(mem, a, b, c),
                2 => {
                    let width = b >> 8;
                    let value = load(mem, a, b & 0xFF) & (u32::MAX >> (32 - 8 * width));
                    self.p.write(self, c, width as u8, value);
                }
                3 => self.mark_dma_completed(a as usize, true),
                _ => unreachable!("invalid DMA operation"),
            }
        }
    }

    pub fn mark_dma_completed(&self, stream_idx: usize, success: bool) {
        if stream_idx < 12 {
            self.dma_completions.set(self.dma_completions.get() | (1 << stream_idx));
            self.p.dma_completed(self, stream_idx, success);
        }
    }

    pub fn dma_check_completion(&self, stream_idx: usize) -> bool {
        stream_idx < 12 && self.dma_take_completions_masked(1 << stream_idx) != 0
    }

    pub fn dma_take_completions(&self) -> u32 {
        self.dma_completions.replace(0)
    }

    pub fn dma_take_completions_masked(&self, mask: u32) -> u32 {
        let old = self.dma_completions.get();
        self.dma_completions.set(old & !mask);
        old & mask
    }

    /// Append a virtual-peripheral event to the drain queue.
    pub fn push_event(&self, e: VmEvent) {
        self.event_queue.borrow_mut().push(e);
    }

    /// Take (and clear) all buffered virtual-peripheral events.
    pub fn take_events(&self) -> Vec<VmEvent> {
        std::mem::take(&mut *self.event_queue.borrow_mut())
    }

    /// Queue injected MISO bytes for a SPI channel (virtual device -> MCU).
    pub fn spi_inject_miso(&self, channel: u8, bytes: &[u8]) {
        self.spi_virtual.set(self.spi_virtual.get() | (1u32 << (channel & 31)));
        self.spi_miso.borrow_mut().entry(channel).or_default().extend_from_slice(bytes);
    }

    /// True once a JS host has served this SPI channel (see spi_virtual).
    pub fn spi_virtual_served(&self, channel: u8) -> bool {
        (self.spi_virtual.get() >> (channel & 31)) & 1 != 0
    }

    /// Number of queued injected MISO bytes for a SPI channel.
    pub fn spi_miso_len(&self, channel: u8) -> usize {
        self.spi_miso.borrow().get(&channel).map(|v| v.len()).unwrap_or(0)
    }

    /// Drop all queued MISO bytes for a channel (stale responses to
    /// writes the guest never read — hardware overwrites RXBUF unread,
    /// so stale injections must not head the queue ahead of the
    /// current write's response at DR-read resolution).
    pub fn spi_clear_miso(&self, channel: u8) {
        if let Some(v) = self.spi_miso.borrow_mut().get_mut(&channel) {
            v.clear();
        }
    }

    /// Pop the next injected MISO byte for a SPI channel, if any.
    pub fn spi_take_miso(&self, channel: u8) -> Option<u8> {
        let mut m = self.spi_miso.borrow_mut();
        m.get_mut(&channel).and_then(|v| { if v.is_empty() { None } else { Some(v.remove(0)) } })
    }

    /// Queue injected RX bytes for an I2C channel (virtual device -> MCU).
    pub fn i2c_inject_rx(&self, channel: u8, bytes: &[u8]) {
        self.i2c_rx.borrow_mut().entry(channel).or_default().extend_from_slice(bytes);
    }

    /// Pop the next injected RX byte for an I2C channel, if any.
    pub fn i2c_take_rx(&self, channel: u8) -> Option<u8> {
        let mut m = self.i2c_rx.borrow_mut();
        m.get_mut(&channel).and_then(|v| { if v.is_empty() { None } else { Some(v.remove(0)) } })
    }

    /// Number of queued injected RX bytes for an I2C channel. A non-empty
    /// queue is a virtual host's claim on the next addressed transfer
    /// (JS-only slave ACK), and bounds the master-RX BTF tail arming.
    pub fn i2c_rx_len(&self, channel: u8) -> usize {
        self.i2c_rx.borrow().get(&channel).map(|v| v.len()).unwrap_or(0)
    }

    /// Return an unconsumed queue-sourced byte to the FRONT of the queue
    /// (back-to-back transfers preserve FIFO order).
    pub fn i2c_push_front_rx(&self, channel: u8, byte: u8) {
        self.i2c_rx.borrow_mut().entry(channel).or_default().insert(0, byte);
    }

    /// Drop all queued injected RX bytes for an I2C channel (virtual device
    /// -> MCU). Reactive runners clear-then-prefill at read-START (the
    /// pointer is already drained into the model by then), so stale
    /// leftovers from previous transactions never poison the front and
    /// every transaction is exact regardless of execute-batch timing.
    /// Clearing drops queued bytes only, never the host's address
    /// registration: a registered address keeps ACKing while dry (reads serve
    /// 0xFF). An address no host ever served still NACKs the address phase
    /// (bus-scan/error semantics unchanged); in-flight DR-held bytes are
    /// untouched.
    pub fn i2c_clear_rx(&self, channel: u8) {
        if let Some(v) = self.i2c_rx.borrow_mut().get_mut(&channel) {
            v.clear();
        }
    }

    pub fn tick(&self) {
        let p = self.p.clone();
        let deep = self.cpu_sleeping.get() && p.in_deep_sleep();
        let bus = p.bus.borrow();
        for &idx in bus.tick_indices() {
            if deep {
                // STOP/STANDBY: only LSI/LSE-clocked peripherals keep running
                // (IWDG @ 0x40003000, RTC @ 0x40002800); everything else freezes.
                let base = bus.slot_at(idx).start;
                if base != 0x4000_3000 && base != 0x4000_2800 {
                    bus.slot_at(idx).peripheral.borrow_mut().tick_frozen(self);
                    continue;
                }
            }
            bus.slot_at(idx).peripheral.borrow_mut().tick(self);
        }
        drop(bus);
        // SysTick runs off HCLK: frozen in STOP/STANDBY.
        if !deep {
            p.nvic.borrow_mut().maybe_set_systick_intr_pending(self.instruction_count());
        }
    }

    pub fn addr_desc(&self, addr: u32) -> String {
        self.p.addr_desc(addr)
    }
}

pub type System = WasmSystem;


#[cfg(all(test, feature = "stm32f1"))]
mod tests {
    use super::MpuState;
    use crate::test_util::with_sys;

    /// DMA1 channel 1 CMAR — a plain 32-bit register to absorb known bytes from.
    const MAR: u32 = 0x4002_0014;

    #[test]
    fn absorb_buffer_serves_every_transfer_in_a_pump() {
        with_sys(|sys| {
            sys.p.write(sys, MAR, 4, 0xAABB_CCDD);

            // One pump can absorb for several periph->mem transfers; JS takes
            // each one by its own offset, in plan order.
            let first = sys.dma_absorb_store(MAR, 4);
            let second = sys.dma_absorb_store(MAR, 4);
            assert_eq!((first, second), (0, 4), "offsets are sequential");

            assert_eq!(sys.dma_absorb_take(first, 4), vec![0xDD, 0xCC, 0xBB, 0xAA]);
            // Taking the first slice must NOT discard the rest.
            assert_eq!(sys.dma_absorb_take(second, 4), vec![0xDD, 0xCC, 0xBB, 0xAA]);

            // The final take releases the buffer.
            assert!(sys.dma_absorb_take(0, 4).is_empty());
        });
    }

    #[test]
    fn absorb_buffer_is_reset_between_pumps() {
        with_sys(|sys| {
            sys.p.write(sys, MAR, 4, 0x1122_3344);
            sys.dma_absorb_store(MAR, 4);
            // An abandoned plan (JS threw before taking) must not shift the
            // offsets of the next pump.
            sys.dma_absorb_reset();
            assert_eq!(sys.dma_absorb_store(MAR, 4), 0);
            assert_eq!(sys.dma_absorb_take(0, 4), vec![0x44, 0x33, 0x22, 0x11]);
        });
    }

    #[test]
    fn absorb_take_clamps_out_of_range_requests() {
        with_sys(|sys| {
            sys.dma_absorb_store(MAR, 4);
            assert!(sys.dma_absorb_take(8, 4).is_empty(), "offset past the end");
            assert_eq!(sys.dma_absorb_take(2, 99).len(), 2, "length past the end");
        });
    }

    /// AP[2:0] matrix (ARMv7-M): 000 none; 001 priv-RW; 010 priv-RW/user-RO;
    /// 011 full; 100 reserved (deny); 101 priv-RO; 110/111 RO/RO.
    #[test]
    fn mpu_ap_matrix() {
        // (ap, priv, read_ok, write_ok)
        let rows = [
            (0, true, false, false),
            (0, false, false, false),
            (1, true, true, true),
            (1, false, false, false),
            (2, true, true, true),
            (2, false, true, false),
            (3, true, true, true),
            (3, false, true, true),
            (4, true, false, false),
            (4, false, false, false),
            (5, true, true, false),
            (5, false, false, false),
            (6, true, true, false),
            (6, false, true, false),
            (7, true, true, false),
            (7, false, true, false),
        ];
        for (ap, priv_, r, w) in rows {
            let m = MpuState::default();
            m.ctrl.set(1); // enabled, no background
            m.privileged.set(priv_);
            // Region 0: RAM 128 B, given AP, enabled.
            m.set_region(0, 0x20000000, (ap << 24) | (6 << 1) | 1);
            assert_eq!(m.data_allow(0x20000010, false), r, "ap={ap} priv={priv_} read");
            assert_eq!(m.data_allow(0x20000010, true), w, "ap={ap} priv={priv_} write");
            // Exec needs read permission plus XN clear.
            assert_eq!(m.exec_allow(0x20000010), r, "ap={ap} priv={priv_} exec");
            { let r = m.regions[0].get().rasr; m.set_region(0, m.regions[0].get().rbar, r | (1 << 28)); } // XN
            assert!(!m.exec_allow(0x20000010), "ap={ap} XN must deny exec");
            assert_eq!(m.data_allow(0x20000010, false), r, "XN keeps data perms");
        }
    }

    /// Overlap priority (highest region number wins), subregion disable,
    /// reserved sizes, RBAR base masking.
    #[test]
    fn mpu_match_priority_subregions() {
        let m = MpuState::default();
        m.ctrl.set(1);
        m.privileged.set(true);
        // Regions 0 (allow) and 2 (deny) both cover 0x20000000/256: 2 wins.
        m.set_region(0, 0x20000000, (3 << 24) | (7 << 1) | 1);
        m.set_region(2, 0x20000000, (0 << 24) | (7 << 1) | 1);
        assert!(!m.data_allow(0x20000010, false));
        // Disabling region 2 falls back to region 0.
        m.set_region(2, 0, 0);
        assert!(m.data_allow(0x20000010, false));
        // Subregion 0 (0x100-0x11F of a 256 B region) disabled; region 0 is
        // switched off so only region 3 can match here.
        m.set_region(0, 0, 0);
        m.set_region(3, 0x20000100, (3 << 24) | (1 << 8) | (7 << 1) | 1);
        assert!(!m.data_allow(0x20000100, false), "disabled subregion denies");
        assert!(!m.data_allow(0x2000011F, false));
        assert!(m.data_allow(0x20000120, false), "next subregion allows");
        // Reserved SIZE fields (0/1) never match.
        m.set_region(4, 0x20000200, (3 << 24) | (1 << 1) | 1);
        // (region 0 covers 0x20000000/256 only, so 0x20000200 is unmatched)
        assert!(!m.data_allow(0x20000200, false), "no background without PRIVDEFENA");
        // Misaligned RBAR base masks to size (region 3 off: no overlap).
        m.set_region(3, 0, 0);
        m.set_region(4, 0x20000213, (3 << 24) | (7 << 1) | 1);
        assert!(m.data_allow(0x20000200, false), "base masks to 0x20000200");
        assert!(m.data_allow(0x200002FF, false));
        assert!(!m.data_allow(0x200001FF, false), "below masked base");
    }

    /// Background map + PPB rules: unmatched needs PRIVDEFENA + privilege;
    /// PPB is always priv-only and never executable.
    #[test]
    fn mpu_background_and_ppb() {
        let m = MpuState::default();
        m.ctrl.set(1); // enabled, no PRIVDEFENA
        m.privileged.set(true);
        assert!(!m.data_allow(0x20000000, false), "no background without PRIVDEFENA");
        m.ctrl.set(1 | 4); // + PRIVDEFENA
        assert!(m.data_allow(0x20000000, false), "priv background allows");
        assert!(m.data_allow(0x40010000, true), "priv background allows periph");
        assert!(m.exec_allow(0x08000000), "priv background executes");
        m.privileged.set(false);
        assert!(!m.data_allow(0x20000000, false), "unpriv background denies");
        assert!(!m.exec_allow(0x08000000), "unpriv background denies exec");
        // PPB overrides everything, even with background on.
        m.privileged.set(true);
        assert!(m.data_allow(0xE000E100, false), "priv PPB reads");
        assert!(!m.exec_allow(0xE000E100), "PPB never executes");
        m.privileged.set(false);
        assert!(!m.data_allow(0xE000E100, false), "unpriv PPB denies");
        // A region claiming unpriv PPB access still loses.
        m.set_region(7, 0xE000E000, (3 << 24) | (11 << 1) | 1); // 4K, full
        assert!(!m.data_allow(0xE000E100, false), "PPB override beats regions");
        assert!(!m.exec_allow(0xE000E100), "PPB XN beats regions");
    }
}
