//! Native STM32F1 model: a Cortex-M3 core, its memory and the peripherals.
//!
//! An [`Mcu`] owns all of it. Nothing is process-wide, so a process can hold
//! several and each runs on whichever thread created it. An `Mcu` is not
//! `Send`: its parts share state through `Rc` and `Cell`.

#[cfg(feature = "stm32f1")]
use std::rc::Rc;

pub mod chip;
#[cfg(feature = "stm32f0")]
pub mod f0;
#[cfg(feature = "stm32f4")]
pub mod f4;
pub mod board;
pub mod family;
#[cfg(feature = "gd32f30x")]
pub mod gd32f30x;
#[cfg(feature = "rtl8762c")]
pub mod rtl8762c;
pub mod soc;
#[cfg(feature = "st")]
pub mod st;
pub mod mcu;
pub mod system;
pub mod bus;
mod interrupts;
pub mod peripherals;
pub mod ext_devices;
pub mod cpu;
#[cfg(feature = "stm32f1")]
pub mod native;

#[cfg(feature = "stm32f1")]
use system::WasmSystem;
pub use system::VmEvent;

pub(crate) fn console_warn(msg: &str) {
    log::warn!("{msg}");
}

/// One emulated STM32F1.
#[cfg(feature = "stm32f1")]
pub struct Mcu {
    sys: Rc<WasmSystem>,
    /// CPU and guest memory, once `rustcpu_init` has created them.
    native: Option<native::NativeEmu>,
}

#[cfg(feature = "stm32f1")]
impl Default for Mcu {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(feature = "stm32f1")]
impl Mcu {
    /// A board with the hardcoded F103 peripheral map and no external
    /// devices. Attach devices with the `add_*` calls, then `init()` again
    /// to build the peripherals around them.
    pub fn new() -> Self {
        Self { sys: Rc::new(WasmSystem::new()), native: None }
    }

    /// The system: peripherals, events and virtual time.
    #[inline(always)]
    pub fn sys(&self) -> &WasmSystem {
        &self.sys
    }

    fn rebuild(&mut self, svd_xml: Option<&str>) {
        // The CPU and its memory belong to the old system.
        self.native = None;
        let kept = self.sys.into_kept();
        self.sys = Rc::new(WasmSystem::build(kept, svd_xml));
    }

    /// Initialize the emulator with the hardcoded peripheral map.
    /// Must be called after adding all ext devices (add_spi_flash,
    /// add_i2c_eeprom). Can be called again to reset emulator state: the
    /// peripherals, the CPU, guest memory and virtual time start over, while
    /// attached devices, UART output not yet collected and host-set inputs
    /// (see [`system::Kept`]) stay.
    pub fn init(&mut self) {
        self.sys.dbg_idcode.set(0x1001_6410);
        self.rebuild(None);
    }

    /// Initialize the emulator from an SVD XML string (e.g., STM32F407.svd).
    /// Must be called after adding all ext devices (add_spi_flash, add_i2c_eeprom).
    pub fn init_svd(&mut self, svd_xml: &str) {
        self.rebuild(Some(svd_xml));
    }

    /// Select the emulated chip's debug IDCODE, reported at 0xE0042000
    /// (STM32F103 by default; GD32F103 reports 0x2BA01477). Call after
    /// init(). Timing stays instruction-budget based regardless of the
    /// chip's rated MHz.
    pub fn set_dbg_idcode(&self, code: u32) {
        self.sys.dbg_idcode.set(code);
    }

    /// NRST press: full model reset — virtual time to zero (all
    /// instruction-delta peripherals rebase; without this a post-reset tick
    /// sees now=0 against a stale last_tick and every peripheral tries to
    /// catch up at once), model-wide NVIC/DMA/event state cleared, pins,
    /// bootloader claim, debug mirrors.
    /// NOTE: the host owns CPU and RAM initialization and firmware reload;
    /// this only resets the map-independent model state. Returns 1 when the
    /// bootloader path is taken, else 0.
    pub fn board_nrst(&self) -> u32 {
        let sys = self.sys();
        let boot = sys.boot_pin_high.get();
        // Fresh model state (mirrors init(): counters, pins, bootloader).
        sys.p.restore_flash_profile(sys.p.flash_profile());
        sys.set_instruction_count(0);
        sys.batch_progress_store(0);
        sys.gpio_pin_events.borrow_mut().clear();
        peripherals::bootloader::reset(sys);
        peripherals::bootloader::set_enabled(sys, boot);
        sys.set_debug_halt(false);
        sys.swd.watch_gate.set(false);
        // Model-wide NVIC state (its pending/active/priority/debt/SysTick
        // phase from the pre-reset run would wedge the next tick/dispatch:
        // USART1 TXE re-pends forever into a raised active-priority
        // ceiling). NVIC/SysTick have no guest-visible reset hook, so clear
        // here.
        {
            // Rebase FIRST (borrows each peripheral slot one at a time; the
            // NVIC borrow below must not be held across it — rebase itself
            // touches sys.p.nvic for the SysTick phase).
            sys.p.rebase_clocks(sys, 0);
            let mut nvic = sys.p.nvic.borrow_mut();
            // The masks and the pending hint are shared with the system and
            // outlive the controller state.
            let shared = nvic.shared.clone();
            *nvic = crate::peripherals::nvic::Nvic::default();
            nvic.shared = shared;
            sys.pending_dma.borrow_mut().clear();
            sys.absorb_buf.borrow_mut().clear();
            sys.event_queue.borrow_mut().clear();
            sys.i2c_dr_hook.set(false);
        }
        // NOTE: the peripheral map itself is NOT rebuilt here (the active
        // map — hardcoded F103 vs F105 SVD — is chosen at init; rebuilding
        // the wrong one would silently switch an F105 board to F103).
        if boot { 1 } else { 0 }
    }

    /// Clear all registered ext devices (spi flash, eeprom, oled, lcd, touchscreen,
    /// fsmc, software spi). Call BEFORE adding devices for a new emulator instance —
    /// otherwise devices from a previous init (stale CS pins reading low on the
    /// fresh GPIO) shadow the new ones during SPI/I2C device selection.
    pub fn reset_ext_devices(&self) {
        let mut ext = self.sys().ext.borrow_mut();
        ext.spi_flashes.clear();
        ext.i2c_eeproms.clear();
        ext.usart_probes.clear();
        ext.lcds.clear();
        ext.touchscreens.clear();
        ext.displays.clear();
        ext.i2c_oleds.clear();
        ext.fsmc_nors.clear();
        ext.sd_cards.clear();
        drop(ext);
        self.sys().software_spis.borrow_mut().clear();
    }

    /// Inspect without performing a guest bus transaction, even for status registers.
    pub fn periph_peek(&self, addr: u32) -> Option<u32> {
        let bus = Some(self.sys())?.p.bus.try_borrow().ok()?;
        let slot = bus.iter().find(|p| p.start <= addr && addr < p.end)?;
        let periph = slot.peripheral.try_borrow().ok()?;
        periph.peek(addr - slot.start)
    }

    pub fn periph_read(&self, addr: u32, width: u32) -> u32 {
        self.sys().p.read(self.sys(), addr, width as u8)
    }

    pub fn periph_write(&self, addr: u32, width: u32, value: u32) {
        self.sys().p.write(self.sys(), addr, width as u8, value);
    }

    /// DMA periph->mem pump: pop `size` bytes from the peripheral at `addr` via
    /// the normal periph_read path (chunks <= 4, little-endian packed), so the host only
    /// writes the result to RAM once per transfer instead of one crossing per chunk.
    pub fn dma_absorb_periph(&self, addr: u32, size: u32) -> Vec<u8> {
        let mut out = Vec::with_capacity(size as usize);
        let mut j = 0u32;
        while j < size {
            let chunk = std::cmp::min(4, size - j);
            let val = self.sys().p.read(self.sys(), addr, chunk as u8);
            for k in 0..chunk {
                out.push(((val >> (k * 8)) & 0xFF) as u8);
            }
            j += chunk;
        }
        out
    }

    /// DMA mem->periph pump: push `data` bytes into the peripheral at `addr` via
    /// the normal periph_write path (chunks <= 4, little-endian unpacked), so the host
    /// only reads RAM once per transfer instead of one crossing per chunk.
    pub fn dma_push_periph(&self, addr: u32, data: &[u8]) {
        let mut j = 0usize;
        while j < data.len() {
            let chunk = std::cmp::min(4, data.len() - j);
            let mut val = 0u32;
            for k in 0..chunk {
                val |= (data[j + k] as u32) << (k * 8);
            }
            self.sys().p.write(self.sys(), addr, chunk as u8, val);
            j += chunk;
        }
    }

    pub fn tick(&self) {
        self.sys().batch_progress_store(0);
        self.sys().advance_instruction_count(1);
        self.sys().tick();
    }

    /// Combined per-instruction step: sets masks, ticks peripherals, checks conditions.
    /// Returns: 0=continue, 1=watchdog reset, 2=DMA pending, 3=interrupt pending.
    pub fn step(&self, primask: u32, basepri: u32) -> u32 {
        self.sys().irq.primask.set(primask);
        self.sys().irq.basepri.set(basepri);
        self.sys().batch_progress_store(0);
        self.sys().advance_instruction_count(1);
        self.sys().intr.borrow_mut().reset_budget();
        self.sys().tick();
        if self.is_watchdog_reset_requested() { return 1; }
        if self.sys().pending_dma_count() > 0 { return 2; }
        if self.sys().p.nvic.borrow().has_pending_masked(primask, basepri) { return 3; }
        0
    }

    /// Advance peripheral time by a batch of N instructions.
    /// Peripheral ticks are instruction-delta based (each reads the instruction count
    /// and accumulates elapsed time), so one tick after advancing the count by N
    /// is equivalent to N per-instruction ticks — but ~N× cheaper (self.tick() was
    /// ~55% of runtime via 100K iterations per batch).
    /// Returns: 0=continue, 1=watchdog reset.
    pub fn step_batch(&self, count: u32) -> u32 {
        let sys = self.sys();
        self.sys().batch_progress_store(0);
        self.sys().advance_instruction_count(count as u64);
        sys.intr.borrow_mut().reset_budget();
        sys.tick();
        if self.is_watchdog_reset_requested() { 1 } else { 0 }
    }

    /// Raw engine instruction counter (same domain as pin-event tcounts).
    /// The facade-level instCount does NOT credit IRQ-handler instructions,
    /// so the two counters diverge under interrupt load — host observers must
    /// measure edge ages in THIS domain (now - tcount), never by mixing with
    /// facade counts. Returns the full u64 counter.
    pub fn instruction_count_now(&self) -> u64 {
        self.sys().instruction_count()
    }

    /// One-call batch processor: advance the instruction count, reset the IRQ
    /// dispatch budget, tick all peripherals, then report watchdog status and
    /// whether any IRQ is pending — so the host needs one crossing per batch instead of
    /// three (step_batch + a pending probe + the watchdog poll).
    /// Returns:
    ///   0x8000_0000  = watchdog reset requested (stop the run)
    ///   0x4000_0000  = at least one IRQ pending (dispatch via intr_next loop)
    ///   0x2000_0000  = batch ended at an I2C START break — the host
    ///                  must drain the I2cStart event (and let the host
    ///                  inject RX) BEFORE dispatching IRQs this batch, or
    ///                  the guest's ADDR/RXNE ISRs read DR ahead of the
    ///                  injection. Deferred dispatch lands next batch.
    ///   0            = nothing pending
    /// The pending probe is EXACTLY equivalent to the first intr_next() call
    /// (same copied masks + same find_highest_pending), minus the pop —
    /// the actual pop still happens after the host pumps DMA, preserving dispatch
    /// order. Watchdog requests made *during* IRQ handlers are still caught by
    /// the host watchdog poll after dispatch.
    pub fn process_batch(&self, count: u32) -> u32 {
        let sys = self.sys();
        self.sys().batch_progress_store(0);
        self.sys().advance_instruction_count(count as u64);
        sys.intr.borrow_mut().reset_budget();
        sys.tick();
        // I2C START break hit this batch (CPU loop break, or the request was
        // still pending when the budget ended right after the address
        // write). Consume both flags here so the deferral fires exactly once.
        let start_break = self.sys().take_i2c_start_break_hit() || self.sys().take_i2c_start_break();
        let break_bit = if start_break { 0x2000_0000 } else { 0 };
        if self.is_watchdog_reset_requested() {
            return 0x8000_0000 | break_bit;
        }
        let primask = self.sys().irq.primask.get();
        let basepri = self.sys().irq.basepri.get();
        if sys.p.nvic.borrow().has_pending_masked(primask, basepri) {
            0x4000_0000 | break_bit
        } else {
            break_bit
        }
    }

    /// Check if any interrupt is pending, respecting PRIMASK/BASEPRI.
    pub fn has_pending_interrupt(&self) -> bool {
        let primask = self.sys().irq.primask.get();
        let basepri = self.sys().irq.basepri.get();
        self.sys().p.nvic.borrow().has_pending_masked(primask, basepri)
    }

    pub fn get_next_pending_interrupt(&self) -> i32 {
        self.sys().p.nvic.borrow_mut().get_next_pending_intr()
            .unwrap_or(-255)
    }

    /// Set PRIMASK and BASEPRI values from CPU state.
    pub fn set_intr_masks(&self, primask: u32, basepri: u32) {
        self.sys().irq.primask.set(primask);
        self.sys().irq.basepri.set(basepri);
    }

    /// Call after an ISR returns to pop the active priority stack AND clear
    /// this entry's IABR active bit (set on dispatch). The old pop-only return
    /// left the bit set forever (phantom-active IRQs); the native
    /// `exception_return` path clears both, so this matches it.
    pub fn clear_current_interrupt(&self) {
        let irq = self.sys().p.nvic.borrow_mut().last_popped_clear_take();
        if let Some(q) = irq {
            self.sys().p.nvic.borrow_mut().clear_active_bit(q);
        }
        self.sys().p.nvic.borrow_mut().clear_current_interrupt();
    }

    /// Call after an ISR returns: pops the active priority stack, and for SysTick
    /// (irq == -1) also drains any unconsumed 1ms debt ticks internally (re-pends
    /// each), so the host needs no nvic_systick_take loop.
    pub fn finish_interrupt(&self, irq: i32) {
        let mut nvic = self.sys().p.nvic.borrow_mut();
        nvic.clear_current_interrupt();
        if irq == -1 {
            while nvic.systick_take() {}
        }
    }

    pub fn dma_get_pending_count(&self) -> u32 {
        self.sys().pending_dma_count() as u32
    }

    /// Rust-side DMA pump: pops ALL pending transfers, performs the peripheral
    /// byte absorb/push internally (periph_read/periph_write chunked), and returns
    /// a flat op plan for the host:
    ///   [op, a, b, c] quadruples:
    ///     op 0 = RAM memcpy (a=src, b=dst, c=size)          -> mem_read + mem_write
    ///     op 1 = write absorbed bytes (a=dst, b=size, c=off) -> mem_write(self.dma_take_absorbed(off,size))
    ///     op 2 = read RAM then push to periph (a=src, b=size, c=periAddr) -> mem_read + dma_push_periph
    ///     op 3 = done (a=completed stream bits)             -> self.dma_set_completed_many(a)
    /// The plan is built in queue order; absorbed bytes land in a side buffer
    /// fetched with self.dma_take_absorbed(). Completion is signaled LAST so DMA IRQs
    /// fire only after every RAM move has landed.
    pub fn dma_pump_all(&self) -> Vec<u32> {
        self.sys().dma_build_plan()
    }

    /// Fetch a slice of the bytes absorbed by the last self.dma_pump_all() (offset,
    /// length) so the host can mem_write them into RAM. Clears the whole buffer.
    pub fn dma_take_absorbed(&self, offset: u32, len: u32) -> Vec<u8> {
        self.sys().dma_absorb_take(offset as usize, len as usize)
    }

    pub fn dma_get_pending(&self, index: u32) -> Vec<u32> {
        self.sys().take_pending_dma_transfer(index as usize)
            .map(|t| t.to_u32_vec())
            .unwrap_or_default()
    }

    pub fn dma_get_all_pending(&self) -> Vec<u32> {
        self.sys().take_pending_dma_transfers()
            .iter()
            .flat_map(|t| t.to_u32_vec())
            .collect()
    }

    pub fn dma_set_completed(&self, stream_idx: u32, success: bool) {
        self.sys().mark_dma_completed(stream_idx as usize, success);
    }

    pub fn dma_set_completed_many(&self, bits: u32) {
        // Streams are global across both DMAs (DMA1 ch0-6 -> 0-6, DMA2 ch0-4 ->
        // 7-11); the host pump passes the plan's done bits straight through.
        for stream in 0..12 {
            if bits & (1 << stream) != 0 {
                self.sys().mark_dma_completed(stream, true);
            }
        }
    }

    pub fn gpio_read_output(&self, port: u32, pin: u32) -> bool {
        self.sys().p.gpio.borrow_mut().read_output_pin(self.sys(), port as u8, pin as u8)
    }

    /// Set the GPIO output slew delay in instructions (0 = instant). Affects IDR
    /// readback only; device callbacks stay instant.
    pub fn gpio_set_slew(&self, inst: u32) {
        self.sys().gpio_slew.set(inst);
    }

    pub fn gpio_set_input(&self, port: u32, pin: u32, value: bool) {
        let sys = self.sys();
        sys.p.gpio.borrow_mut().set_input_pin(&sys, port as u8, pin as u8, value);
    }

    pub fn gpio_read_input(&self, port: u32, pin: u32) -> bool {
        self.sys().p.gpio.borrow().read_input_pin(port as u8, pin as u8)
    }

    /// Drain buffered pin-change events as a flat [port, pin, level, ...] array
    /// (chip-driven output level changes only). Cleared on the next init().
    pub fn gpio_take_pin_events(&self) -> Vec<u32> {
        peripherals::gpio::take_pin_events(self.sys())
    }

    /// Consume all pending peripheral events in the order the model produced them.
    pub fn take_events(&self) -> Vec<VmEvent> {
        Some(self.sys()).map_or_else(Vec::new, WasmSystem::take_events)
    }

    /// Swap out the entire ordered event queue, recycling the consumer's
    /// previous allocation. Callers may access the board again during iteration.
    pub fn take_events_into(&self, buffer: &mut Vec<VmEvent>) {
        buffer.clear();
        if let Some(sys) = Some(self.sys()) {
            std::mem::swap(buffer, &mut sys.event_queue.borrow_mut());
        }
    }

    /// Drain virtual-peripheral transaction events as a flat i32 array.
    /// Encoding (discriminant first):
    ///   1 SpiTransfer  [1, channel, txLen, rxLen, tx bytes..., rx bytes..., stampLo, stampHi]
    ///   2 I2cStart     [2, channel, addr, read]
    ///   3 I2cWrite     [3, channel, byte]
    ///   4 I2cRead      [4, channel]
    ///   5 I2cStop      [5, channel]
    ///   6 UartTx       [6, usart, byte]
    ///   7 ExtiEdge     [7, line]
    ///   8 AdcDone      [8, adc, chan]
    ///   9 TimUpdate    [9, tim]
    ///  10 DacWrite     [10, chan, value]
    ///  11 CrcResult    [11, value]
    ///  12 RtcAlarm     [12, alarm]
    ///  13 WdogReset    [13, which]   (1=IWDG, 2=WWDG)
    ///  14 CanTx        [14, can, id, len, d0..d7]
    ///  15 CanRx        [15, can, id, len, d0..d7]
    ///  16 TimCapture    [16, tim, ch, value]   (input-capture latch)
    ///  17 FsmcAccess    [17, bank, offset, write, size, value]
    ///  18 UsbIn         [18, ep, len, bytes...]   (device->host IN completion)
    ///  19 I2cAlert      [19, channel, asserted] (SMBus SMBA drive edge)
    ///  20 HostTx        [20, ch, ep, setup, len, bytes...] (host OUT/SETUP done)
    ///  21 HostRx        [21, ch, ep, len]       (host IN token: feed an answer)
    ///  22 ItmByte       [22, port, byte]        (ITM stimulus printf channel)
    pub fn drain_events(&self) -> Vec<i32> {
        match Some(self.sys()) {
            Some(sys) => {
                let events = sys.take_events();
                let mut out: Vec<i32> = Vec::with_capacity(events.len() * 4);
                for e in &events {
                    match e {
                        VmEvent::SpiTransfer { channel, tx, rx, stamp } => {
                            out.push(1);
                            out.push(*channel as i32);
                            out.push(tx.len() as i32);
                            out.push(rx.len() as i32);
                            for &b in tx { out.push(b as i32); }
                            for &b in rx { out.push(b as i32); }
                            out.push((*stamp & 0xFFFF_FFFF) as u32 as i32);
                            out.push(((*stamp >> 32) & 0xFFFF_FFFF) as u32 as i32);
                        }
                        VmEvent::I2cStart { channel, addr, read } => { out.push(2); out.push(*channel as i32); out.push(*addr as i32); out.push(if *read { 1 } else { 0 }); }
                        VmEvent::I2cWrite { channel, byte } => { out.push(3); out.push(*channel as i32); out.push(*byte as i32); }
                        VmEvent::I2cRead { channel } => { out.push(4); out.push(*channel as i32); }
                        VmEvent::I2cStop { channel } => { out.push(5); out.push(*channel as i32); }
                        VmEvent::UartTx { usart, byte } => { out.push(6); out.push(*usart as i32); out.push(*byte as i32); }
                        VmEvent::ExtiEdge { line } => { out.push(7); out.push(*line as i32); }
                        VmEvent::AdcDone { adc, chan } => { out.push(8); out.push(*adc as i32); out.push(*chan as i32); }
                        VmEvent::TimUpdate { tim } => { out.push(9); out.push(*tim as i32); }
                        VmEvent::DacWrite { chan, value } => { out.push(10); out.push(*chan as i32); out.push(*value as i32); }
                        VmEvent::CrcResult { value } => { out.push(11); out.push(*value as i32); }
                        VmEvent::RtcAlarm { alarm } => { out.push(12); out.push(*alarm as i32); }
                        VmEvent::WdogReset { which } => { out.push(13); out.push(*which as i32); }
                        VmEvent::CanTx { can, id, len, data } => {
                            out.push(14); out.push(*can as i32); out.push(*id as i32); out.push(*len as i32);
                            for &b in data { out.push(b as i32); }
                        }
                        VmEvent::CanRx { can, id, len, data } => {
                            out.push(15); out.push(*can as i32); out.push(*id as i32); out.push(*len as i32);
                            for &b in data { out.push(b as i32); }
                        }
                        VmEvent::TimCapture { tim, ch, value } => { out.push(16); out.push(*tim as i32); out.push(*ch as i32); out.push(*value as i32); }
                        VmEvent::FsmcAccess { bank, offset, write, size, value } => {
                            out.push(17); out.push(*bank as i32); out.push(*offset as i32); out.push(if *write { 1 } else { 0 }); out.push(*size as i32); out.push(*value as i32);
                        }
                        VmEvent::UsbIn { ep, data } => {
                            out.push(18);
                            out.push(*ep as i32);
                            out.push(data.len() as i32);
                            for &b in data { out.push(b as i32); }
                        }
                        VmEvent::I2cAlert { channel, asserted } => {
                            out.push(19);
                            out.push(*channel as i32);
                            out.push(if *asserted { 1 } else { 0 });
                        }
                        VmEvent::HostTx { ch, ep, setup, data } => {
                            out.push(20);
                            out.push(*ch as i32);
                            out.push(*ep as i32);
                            out.push(if *setup { 1 } else { 0 });
                            out.push(data.len() as i32);
                            for &b in data { out.push(b as i32); }
                        }
                        VmEvent::HostRx { ch, ep, len } => {
                            out.push(21);
                            out.push(*ch as i32);
                            out.push(*ep as i32);
                            out.push(*len as i32);
                        }
                        VmEvent::ItmByte { port, byte } => {
                            out.push(22);
                            out.push(*port as i32);
                            out.push(*byte as i32);
                        }
                    }
                }
                out
            }
            None => Vec::new(),
        }
    }

    /// Host-driven USB bus reset (SE0): device address clears, endpoints
    /// reset, RESET event + IRQ — what a real plug-in sends. Returns false
    /// with no USB peripheral mapped.
    pub fn usb_bus_reset(&self) -> bool {
        match Some(self.sys()) {
            Some(sys) => sys.p.usb_bus_reset(sys),
            None => false,
        }
    }

    /// Inject a USB SETUP packet (8 bytes) into EP0's RX buffer (host -> device).
    /// `addr` selects hardware address filtering (None = correctly-addressed
    /// host). Returns false when NAKed/filtered or the address is bad.
    pub fn usb_inject_setup(&self, data: &[u8], addr: Option<u8>) -> bool {
        if data.len() != 8 {
            return false;
        }
        match Some(self.sys()) {
            Some(sys) => sys.p.usb_inject(sys, 0, data, true, addr),
            None => false,
        }
    }

    /// Inject a USB OUT packet into an endpoint's RX buffer (host -> device).
    /// `addr` selects hardware address filtering (None = correctly-addressed
    /// host). Returns false when NAKed/filtered or the address is bad.
    pub fn usb_inject_out(&self, ep: u8, data: &[u8], addr: Option<u8>) -> bool {
        match Some(self.sys()) {
            Some(sys) => sys.p.usb_inject(sys, ep as usize, data, false, addr),
            None => false,
        }
    }

    /// Host disconnect (pull-up off): tokens stop, IN never completes, SOF
    /// freezes; the next bus reset reattaches. Returns false with no USB
    /// peripheral mapped.
    pub fn usb_detach(&self) -> bool {
        match Some(self.sys()) {
            Some(sys) => sys.p.usb_detach(sys),
            None => false,
        }
    }

    /// Inject a USB OTG_FS SETUP packet (8 bytes) into EP0's RX FIFO (host ->
    /// device). `addr` selects hardware address filtering (None =
    /// correctly-addressed host). Returns false when dropped.
    pub fn otg_inject_setup(&self, data: &[u8], addr: Option<u8>) -> bool {
        if data.len() != 8 {
            return false;
        }
        match Some(self.sys()) {
            Some(sys) => sys.p.otg_inject(sys, 0, data, true, addr),
            None => false,
        }
    }

    /// Inject a USB OTG_FS OUT packet into an endpoint's RX FIFO (host ->
    /// device). `addr` selects hardware address filtering (None =
    /// correctly-addressed host). Returns false when dropped.
    pub fn otg_inject_out(&self, ep: u8, data: &[u8], addr: Option<u8>) -> bool {
        match Some(self.sys()) {
            Some(sys) => sys.p.otg_inject(sys, ep as usize, data, false, addr),
            None => false,
        }
    }

    /// Host-driven OTG_FS bus reset (SE0): endpoints + FIFOs + address reset,
    /// USBRST + ENUMDNE events. Returns false with no OTG peripheral mapped.
    pub fn otg_bus_reset(&self) -> bool {
        match Some(self.sys()) {
            Some(sys) => sys.p.otg_bus_reset(sys),
            None => false,
        }
    }

    /// Host disconnect on OTG_FS (pull-up off). Returns false with no OTG
    /// peripheral mapped.
    pub fn otg_detach(&self) -> bool {
        match Some(self.sys()) {
            Some(sys) => sys.p.otg_detach(sys),
            None => false,
        }
    }

    /// Answer a pending OTG_FS host IN token on `ep` with `data` (or a STALL
    /// handshake when `stall`). Returns false when no IN token is waiting.
    pub fn otg_host_feed_in(&self, ep: u8, data: &[u8], stall: bool) -> bool {
        match Some(self.sys()) {
            Some(sys) => sys.p.otg_host_feed_in(sys, ep as usize, data, stall),
            None => false,
        }
    }

    /// Virtual-device attach/detach on the OTG_FS host port (HPRT PCSTS
    /// follows, edges raise PCDET + HPRTINT).
    pub fn otg_host_attach(&self, present: bool) -> bool {
        match Some(self.sys()) {
            Some(sys) => sys.p.otg_host_attach(sys, present),
            None => false,
        }
    }

    /// Queue injected MISO bytes for a SPI channel (virtual device -> MCU).
    pub fn spi_inject_miso(&self, channel: u8, bytes: &[u8]) {
        if let Some(sys) = Some(self.sys()) { sys.spi_inject_miso(channel, bytes); }
    }

    /// Queue injected RX bytes for an I2C channel (virtual device -> MCU).
    pub fn i2c_inject_rx(&self, channel: u8, bytes: &[u8]) {
        if let Some(sys) = Some(self.sys()) { sys.i2c_inject_rx(channel, bytes); }
    }

    /// Drop all queued injected RX bytes for an I2C channel. Reactive runners
    /// clear-then-prefill at read-START so stale leftovers never poison the
    /// front (empty queue still NACKs the address phase, as before).
    pub fn i2c_clear_rx(&self, channel: u8) {
        if let Some(sys) = Some(self.sys()) { sys.i2c_clear_rx(channel); }
    }

    /// Host-side I2C slave transactions: address this peripheral as a slave
    /// from an external host (see `I2C1`/`I2C2` slave docs). Start NACKs when
    /// the peripheral is disabled/busy/unmatched; write NACKs when not in
    /// slave-RX, RXNE unread or ACK cleared; read returns -1 when not in
    /// slave-TX or DR empty (stretch equivalents).
    pub fn i2c_inject_start(&self, channel: u8, addr: u16, is_read: bool) -> bool {
        match Some(self.sys()) {
            Some(sys) => sys.p.i2c_inject_start(sys, channel as u32, addr, is_read),
            None => false,
        }
    }
    pub fn i2c_inject_write(&self, channel: u8, byte: u8) -> bool {
        match Some(self.sys()) {
            Some(sys) => sys.p.i2c_inject_write(sys, channel as u32, byte),
            None => false,
        }
    }
    pub fn i2c_inject_read(&self, channel: u8) -> i32 {
        match Some(self.sys()) {
            Some(sys) => sys.p.i2c_inject_read(sys, channel as u32).map(|b| b as i32).unwrap_or(-1),
            None => -1,
        }
    }
    pub fn i2c_inject_stop(&self, channel: u8) -> bool {
        match Some(self.sys()) {
            Some(sys) => sys.p.i2c_inject_stop(sys, channel as u32),
            None => false,
        }
    }

    /// SMBus ALERT input: peer pulled SMBA low on this channel → SR1 SMBALERT
    /// flag (+ error IRQ when ITERREN). Returns false when disabled/no channel.
    pub fn i2c_inject_alert(&self, channel: u8) -> bool {
        match Some(self.sys()) {
            Some(sys) => sys.p.i2c_inject_alert(sys, channel as u32),
            None => false,
        }
    }

    /// Set an analog wire voltage on a GPIO pin (12-bit, 0xFFFF clears it).
    /// ADC channels mapped to the pin then sample this voltage with an RC
    /// sample-and-hold model instead of the injected simulation value.
    pub fn gpio_set_analog(&self, port: u32, pin: u32, level: u32) {
        self.sys().p.gpio.borrow_mut().set_analog(port as u8, pin as u8, level as u16);
    }

    /// RC sample-and-hold time constant in ADC cycles (1 instr = 1 cycle).
    pub fn adc_set_rc_tau(&self, cycles: u32) {
        self.sys().adc.set_rc_tau(cycles.min(0xFFFF) as u16);
    }

    /// Configured SYSCLK in Hz decoded from RCC CFGR (HSE assumed 8 MHz).
    /// Timing stays instruction-budget based; for drivers computing dividers.
    pub fn rcc_sysclk_hz(&self) -> u32 {
        match Some(self.sys()) {
            Some(sys) => sys.p.rcc_clocks().0,
            None => 8_000_000,
        }
    }

    /// Full configured clock tree (sysclk, hclk, pclk1, pclk2) in Hz decoded
    /// from RCC CFGR HPRE/PPRE1/PPRE2 (HSE assumed 8 MHz). Audit surface for
    /// the divider half of the tree; timing stays instruction-budget based.
    pub fn rcc_clocks_hz(&self) -> Vec<u32> {
        match Some(self.sys()) {
            Some(sys) => {
                let (s, h, p1, p2) = sys.p.rcc_clocks();
                vec![s, h, p1, p2]
            }
            None => vec![8_000_000, 8_000_000, 8_000_000, 8_000_000],
        }
    }

    /// MCO pin output in Hz from CFGR[26:24] (0 = no clock output).
    pub fn rcc_mco_hz(&self) -> u32 {
        match Some(self.sys()) {
            Some(sys) => sys.p.rcc_mco(),
            None => 0,
        }
    }

    /// Current PWM duty (0-100) of a timer channel; 0 if addr is not a timer.
    pub fn pwm_duty(&self, addr: u32, channel: u32) -> u32 {
        self.sys().p.pwm_duty(addr, channel)
    }

    /// PWM output pin for a timer channel (1-based timer number, 0-based
    /// channel): packed (port << 4 | pin) with the live AFIO remap applied
    /// (port 0=A .. 3=D), or -1 when the timer/channel has no output pin.
    /// E.g. self.tim_chan_pin(3, 0) = 0x06 (PA6) by default. Read-only observation
    /// helper for servo/LED/buzzer wiring; -1 before init too.
    pub fn tim_chan_pin(&self, timer: u8, channel: u8) -> i32 {
        match Some(self.sys()) {
            Some(sys) => sys.p.tim_chan_pin(timer as u32, channel as u32),
            None => -1,
        }
    }

    pub fn is_watchdog_reset_requested(&self) -> bool {
        self.sys().is_watchdog_reset_requested()
    }

    /// Restore the RCC_CSR reset-cause latch when the board is reinitialized.
    pub fn rcc_reset_flags(&self, flags: u32) {
        self.sys().p.rcc_reset_flags(flags);
    }

    /// Inject a received byte into the UART at the given peripheral base address.
    /// Returns true if a peripheral was found at that address.
    pub fn uart_rx_byte(&mut self, addr: u32, byte: u8) -> bool {
        // The system-memory bootloader, when it has claimed USART1, reads
        // and writes guest memory while it handles the byte.
        let Self { sys, native } = self;
        sys.with_guest_memory(native.as_mut().map(|n| &mut n.mem), || sys.p.rx_byte(sys, addr, byte))
    }

    /// Inject a LIN break (13 low bits) into the UART at the given peripheral
    /// base address: LBD in LIN mode, framing error + 0x00 byte otherwise.
    /// Returns true if a peripheral was found at that address.
    pub fn uart_inject_break(&self, addr: u32) -> bool {
        self.sys().p.rx_break(self.sys(), addr)
    }

    /// Number of unread bytes still queued in the UART RX buffer at addr.
    pub fn uart_rx_pending(&self, addr: u32) -> u32 {
        self.sys().p.rx_pending(addr)
    }

    /// Inject a CAN message into the CAN peripheral at the given address.
    /// Returns true if the message was accepted (matched a filter and placed in a FIFO).
    pub fn can_inject_message(&self, addr: u32, tir: u32, tdtr: u32, tdlr: u32, tdhr: u32) -> bool {
        self.sys().p.can_inject_message(self.sys(), addr, tir, tdtr, tdlr, tdhr)
    }

    /// Inject an HSE clock failure (test entry point for the CSS path):
    /// HSERDY clears; with CSSON set this raises CSSF, pends an NMI and falls
    /// back to HSI. Returns true when CSS fired.
    pub fn rcc_fail_hse(&self) -> bool {
        self.sys().p.rcc_fail_hse(self.sys())
    }

    /// Set the modeled PWR supply in mV (test entry point for PVD ramps
    /// across the PLS thresholds, default 3300). Returns the new PVDO level.
    pub fn pwr_set_supply_mv(&self, mv: u32) -> bool {
        self.sys().p.pwr_set_supply(self.sys(), mv)
    }

    /// Enable/disable the system-memory bootloader responder (AN3155 USART
    /// protocol on USART1). While enabled it claims USART1 RX and answers the
    /// host flashing flow instead of the USART model.
    pub fn bootloader_enable(&self, on: bool) {
        peripherals::bootloader::set_enabled(self.sys(), on);
    }

    /// Last GO target address issued to the bootloader, or -1 when none.
    pub fn bootloader_go_addr(&self) -> i32 {
        peripherals::bootloader::go_addr(self.sys()).map(|a| a as i32).unwrap_or(-1)
    }

    /// Set the BOOT0 strap level (page BOOT0 jumper / host-driven probe).
    pub fn board_boot0(&self, high: bool) {
        self.sys().boot_pin_high.set(high);
    }

    /// Read back the BOOT0 strap level.
    pub fn board_boot0_get(&self) -> bool {
        self.sys().boot_pin_high.get()
    }

    /// Live power state from the model (0=RUN, 1=SLEEP, 2=STOP, 3=STANDBY).
    /// Truthful mode tracking for tests and host tools; current-draw numbers
    /// stay a documented estimate (DS5319-typical, uncalibrated — see
    /// docs/PERIPHERALS.md), not a modeled quantity.
    pub fn pwr_mode(&self) -> u32 {
        match Some(self.sys()) {
            Some(sys) => {
                let sleeping = self.sys().cpu_sleeping.get();
                pwr_mode_of(sleeping, sys.p.in_deep_sleep(), sys.p.pwr_standby())
            }
            None => 0,
        }
    }

    /// Live current-draw estimate in µA (see `pwr_estimate_ua` for the caveats).
    pub fn pwr_estimate(&self) -> u32 {
        match Some(self.sys()) {
            Some(sys) => {
                let sleeping = self.sys().cpu_sleeping.get();
                let mode = pwr_mode_of(sleeping, sys.p.in_deep_sleep(), sys.p.pwr_standby());
                pwr_estimate_ua(mode, sys.p.rcc_clocks().0, sys.p.pwr_low_power_reg())
            }
            None => 0,
        }
    }

    /// Collect UART output since last call.
    pub fn get_uart_output(&self) -> String {
        use std::mem::take;
        take(&mut *self.sys().uart_output.borrow_mut())
    }

    /// Add an SPI flash device. Must be called before init().
    pub fn add_spi_flash(&self, peripheral: &str, jedec_id: u32, data: &[u8], cs: Option<String>) {    use crate::ext_devices::spi_flash::{SpiFlash, SpiFlashConfig};
        let config = SpiFlashConfig {
            peripheral: peripheral.to_string(),
            jedec_id,
            content: data.to_vec(),
            size: data.len(),
            cs,
        };
        let flash = SpiFlash::new(config);
        self.sys().ext.borrow_mut().spi_flashes
            .push(std::rc::Rc::new(std::cell::RefCell::new(flash)));
    }

    /// Add an I2C EEPROM device. Must be called before init().
    pub fn add_i2c_eeprom(&self, peripheral: &str, address: u8, data: &[u8]) {
        use crate::ext_devices::i2c_eeprom::{I2cEeprom, I2cEepromConfig};
        let config = I2cEepromConfig {
            peripheral: peripheral.to_string(),
            address,
            content: data.to_vec(),
            size: data.len(),
        };
        let eeprom = I2cEeprom::new(config);
        self.sys().ext.borrow_mut().i2c_eeproms
            .push(std::rc::Rc::new(std::cell::RefCell::new(eeprom)));
    }

    /// Raise a fault (kind: 0=fetch, 1=data read, 2=data write, 3=undef instruction).
    /// Sets SCB CFSR/HFSR/BFAR and pends the fault exception (with SHCSR escalation
    /// to HardFault when the specific fault handler is disabled).
    pub fn raise_fault(&self, kind: u32, addr: u32) {
        self.sys().p.raise_fault(self.sys(), kind, addr);
    }

    /// Add an SD card image for the SDIO peripheral (SDHC, 512 B sectors).
    /// Must be called before init().
    pub fn add_sd_card(&self, peripheral: &str, data: &[u8]) {
        use crate::ext_devices::sd_card::SdCard;
        let card = std::rc::Rc::new(std::cell::RefCell::new(SdCard::new(peripheral, data)));
        self.sys().ext.borrow_mut().sd_cards.push(card);
    }

    /// Add an FSMC NOR/PSRAM memory device backed by `data` (byte image).
    /// `name` must be FSMC.BANK1..4 (NE1-4), FSMC.BANK5..6 (NAND), or FSMC.BANK7
    /// (PC Card). Must be called before init().
    pub fn add_fsmc_bank(&self, name: &str, data: &[u8]) {
        use crate::ext_devices::fsmc_nor::FsmcNor;
        let bank = std::rc::Rc::new(std::cell::RefCell::new(FsmcNor::new(name, data)));
        self.sys().ext.borrow_mut().fsmc_nors.push(bank);
    }

    /// Write a byte directly into an FSMC backing image (bypasses the peripheral
    /// bus — no events, no side effects).  Returns true on success.
    /// Use this from virtual peripherals to feed read-back data to the MCU.
    pub fn fsmc_write_byte(&self, name: &str, offset: u32, value: u8) -> bool {
        let ext = self.sys().ext.borrow_mut();
        for bank in &ext.fsmc_nors {
            if bank.borrow().name() == name {
                let mut b = bank.borrow_mut();
                let i = offset as usize;
                if i < b.data.len() {
                    b.data[i] = value;
                    return true;
                }
                return false;
            }
        }
        false
    }

    /// Read a byte from an FSMC backing image (bypasses the peripheral bus).
    /// Returns the byte value (0..255) or -1 if the bank/offset is invalid.
    pub fn fsmc_read_byte(&self, name: &str, offset: u32) -> i32 {
        let ext = self.sys().ext.borrow_mut();
        for bank in &ext.fsmc_nors {
            if bank.borrow().name() == name {
                let b = bank.borrow();
                let i = offset as usize;
                if i < b.data.len() {
                    return b.data[i] as i32;
                }
                return -1;
            }
        }
        -1
    }

    pub fn adc_set_sim_value(&self, val: u16) {
        self.sys().adc.set_value(val);
    }

    /// Override an internal ADC channel (16=temp, 17=VREFINT, 18=VBAT) with a
    /// 12-bit value; pass 65535 (u16::MAX) to clear back to nominal.
    pub fn adc_set_internal(&self, channel: u8, val: u16) {
        self.sys().adc.set_internal(channel, val);
    }

    /// Register a software SPI device. Must be called before init().
    pub fn add_software_spi(&self, name: &str, cs: Option<String>, clk: &str, miso: &str, mosi: &str) {
        self.sys().software_spis.borrow_mut()
            .push((name.to_string(), cs, clk.to_string(), miso.to_string(), mosi.to_string()));
    }

    /// Add an SPI LCD display device (e.g. ST7789, ILI9341). Must be called before init().
    pub fn add_lcd(&self, peripheral: &str, cs: Option<String>) {
        use crate::ext_devices::lcd::{Lcd, LcdConfig};
        let config = LcdConfig {
            peripheral: peripheral.to_string(),
            framebuffer: String::new(),
            cs,
        };
        let lcd = Lcd::new(config);
        self.sys().ext.borrow_mut().lcds
            .push(std::rc::Rc::new(std::cell::RefCell::new(lcd)));
    }

    /// Add an I2C OLED display device (e.g. SSD1306). Must be called before init().
    pub fn add_i2c_oled(&self, peripheral: &str, address: u8, width: u16, height: u16) {
        use crate::ext_devices::i2c_oled::{I2cOled, I2cOledConfig};
        let config = I2cOledConfig {
            peripheral: peripheral.to_string(),
            address,
            width,
            height,
        };
        let oled = I2cOled::new(config);
        self.sys().ext.borrow_mut().i2c_oleds
            .push(std::rc::Rc::new(std::cell::RefCell::new(oled)));
    }

    /// Register a touchscreen device. Must be called before init().
    pub fn add_touchscreen(&self, peripheral: &str, touch_detected_pin: Option<String>, cs: Option<String>) {
        use crate::ext_devices::touchscreen::{Touchscreen, TouchscreenConfig};
        let config = TouchscreenConfig {
            peripheral: peripheral.to_string(),
            framebuffer: String::new(),
            flip_x: None,
            flip_y: None,
            swap_x_y: None,
            touch_detected_pin,
            scale_down: None,
            cs,
        };
        let ts = Touchscreen::new(config);
        self.sys().ext.borrow_mut().touchscreens
            .push(std::rc::Rc::new(std::cell::RefCell::new(ts)));
    }

    /// Set touch coordinates on a touchscreen device. Must be called after init().
    pub fn touchscreen_set_touch(&self, peripheral: &str, x: u16, y: u16, pressure: u16) {
        let et = self.sys().ext.borrow_mut();
        for ts in &et.touchscreens {
            if ts.borrow().config.peripheral == peripheral {
                ts.borrow_mut().set_touch(x, y, pressure);
                break;
            }
        }
    }

    /// Read back an SPI LCD display's framebuffer (128x64, 1 byte per pixel).
    pub fn lcd_fb(&self, peripheral: &str) -> Vec<u8> {
        let et = self.sys().ext.borrow_mut();
        for d in &et.lcds {
            if d.borrow().config.peripheral == peripheral {
                return d.borrow().fb.clone();
            }
        }
        Vec::new()
    }

    /// Read back an I2C OLED display's framebuffer (page-major, 1 byte per column).
    pub fn i2c_oled_fb(&self, peripheral: &str, address: u32) -> Vec<u8> {
        let et = self.sys().ext.borrow_mut();
        for d in &et.i2c_oleds {
            if d.borrow().config.peripheral == peripheral && d.borrow().config.address as u32 == address {
                return d.borrow().framebuffer().to_vec();
            }
        }
        Vec::new()
    }

    /// Debug: bytes the I2C OLED device received (should be ~1K+ for a full frame).
    pub fn i2c_oled_writes(&self, peripheral: &str, address: u32) -> u64 {
        let et = self.sys().ext.borrow_mut();
        for d in &et.i2c_oleds {
            if d.borrow().config.peripheral == peripheral && d.borrow().config.address as u32 == address {
                return d.borrow().write_count;
            }
        }
        0
    }
}

/// Board identity block (BOOT/RST buttons + LED + clock note). One call
/// replaces per-board docs lookups for drivers: the model only knows
/// reset/boot *semantics* (BOOT0 held at reset → bootloader on USART1;
/// NRST → AIRCR SYSRESETREQ), but a widget layer needs the hardware
/// facts too (which LED lights, which user button exists per board).
///
/// `chip`: 0=f103c8/cb pill, 1=maple_mini, 2=nucleo_f103rb,
/// 3=f103rc, 4=f105, 5=gd32 pills. Returns
/// [led_port, led_pin, btn_port, btn_pin, btn_level, boot_present,
///  nrst_present, crystal_hz, max_sysclk_mhz]:
/// - LED: (port 0=A/1=B/2=C, pin) driven by firmware.
/// - BTN: user button (port, pin, active level); Maple BUT=PB8/LOW,
///   Nucleo B1=PC13/HIGH, pills have NO user button (port = 0xFF).
/// - boot_present/nrst_present: every board in the table has both.
/// - crystal/fonts: 8 MHz HSE everywhere modeled; max SYSCLK 72 MHz
///   (instruction-budget timing — see `rcc_clocks_hz`).
#[cfg(feature = "stm32f1")]
pub fn board_info(chip: u32) -> Vec<u32> {
    match chip {
        1 => vec![1, 1, 1, 8, 0, 1, 1, 8_000_000, 72], // PB1 LED, PB8 BUT
        2 => vec![0, 5, 2, 13, 1, 1, 1, 8_000_000, 72], // PA5 LD2, PC13 B1
        _ => vec![2, 13, 0xFF, 0xFF, 0, 1, 1, 8_000_000, 72], // PC13 LED, no BTN
    }
}

/// Power-state mapping (pure, unit-tested): 0=RUN, 1=SLEEP (WFI, no deep),
/// 2=STOP (WFI + SLEEPDEEP), 3=STANDBY (WFI + SLEEPDEEP + PWR PDDS).
#[cfg(feature = "stm32f1")]
pub fn pwr_mode_of(sleeping: bool, deep: bool, standby_sel: bool) -> u32 {
    match (sleeping, deep, standby_sel) {
        (true, true, true) => 3,
        (true, true, false) => 2,
        (true, false, _) => 1,
        (false, _, _) => 0,
    }
}

/// Current-draw estimate in µA (pure formula, unit-tested). DS5319-typical
/// orders, NOT calibrated: RUN scales ~linearly with SYSCLK on a 4 mA base,
/// SLEEP keeps 70% (peripherals clocked, CPU gated), STOP depends on the
/// regulator (LPDS), STANDBY is RTC-domain leakage. Treat ±2× as honest.
#[cfg(feature = "stm32f1")]
pub fn pwr_estimate_ua(mode: u32, sysclk_hz: u32, lpds: bool) -> u32 {
    let run = 4_000 + (32_000u64 * sysclk_hz.min(72_000_000) as u64 / 72_000_000) as u32;
    match mode {
        3 => 4,
        2 => {
            if lpds {
                15
            } else {
                40
            }
        }
        1 => run * 70 / 100,
        _ => run,
    }
}

/// The crate's tests were written against a process-wide emulator: free
/// functions such as `init()` and `sys()`. Here each test thread gets a
/// system of its own behind those same names, so the tests run unchanged and
/// no longer need a lock to keep them apart. With the F103 road it is the one
/// of an [`Mcu`]; without, a bare system with the same peripheral map.
#[cfg(test)]
#[allow(dead_code)]
pub(crate) mod test_util {
    use crate::cpu::mem::FlatMemory;
    use crate::system::WasmSystem;
    use std::cell::RefCell;
    use std::rc::Rc;

    thread_local! {
        /// The system `flat_memory` attaches new guest memory to.
        static SYSTEM: RefCell<Option<Rc<WasmSystem>>> = const { RefCell::new(None) };
    }

    fn adopt(sys: &Rc<WasmSystem>) {
        // A reference a test still holds to an older system must stay valid.
        std::mem::forget(sys.clone());
        SYSTEM.with(|slot| *slot.borrow_mut() = Some(sys.clone()));
    }

    pub(crate) fn sys() -> &'static WasmSystem {
        let sys = current();
        adopt(&sys);
        unsafe { &*Rc::as_ptr(&sys) }
    }

    /// Start the test from a brand-new emulator. Used to take the lock that
    /// serialized tests of the process-wide one.
    pub(crate) fn lock() {
        renew();
        sys();
    }

    /// Run `f` against a freshly built system of its own.
    pub(crate) fn with_sys<R>(f: impl FnOnce(&WasmSystem) -> R) -> R {
        let sys = Rc::new(WasmSystem::new());
        let before = SYSTEM.with(|slot| slot.borrow_mut().replace(sys.clone()));
        let out = f(&sys);
        SYSTEM.with(|slot| *slot.borrow_mut() = before);
        out
    }

    /// Guest memory attached to the system the test is working on.
    pub(crate) fn flat_memory(flash_size: usize, ram_size: usize) -> FlatMemory {
        let sys = SYSTEM.with(|slot| slot.borrow().clone()).unwrap_or_else(|| {
            sys();
            SYSTEM.with(|slot| slot.borrow().clone()).unwrap()
        });
        FlatMemory::new(sys, flash_size, ram_size)
    }

    pub(crate) fn init() {
        reinit();
        sys();
    }

    /// Next pending IRQ within the batch budget.
    pub(crate) fn intr_next() -> i32 {
        let sys = sys();
        sys.intr.borrow_mut().next(sys)
    }

    pub(crate) fn set_intr_masks(primask: u32, basepri: u32) {
        sys().set_intr_masks(primask, basepri)
    }

    /// Helpers for tests that drive a described chip.
    pub(crate) mod machine {
        use crate::mcu::{Mcu, Stop};

        pub fn r(m: &Mcu, a: u32) -> u32 {
            m.sys.p.read(&m.sys, a, 4)
        }
        pub fn w(m: &Mcu, a: u32, v: u32) {
            m.sys.p.write(&m.sys, a, 4, v)
        }
        pub fn run(m: &mut Mcu, cycles: u64) {
            let until = m.now() + cycles;
            assert_eq!(m.run_until(until, &mut |_, _| Ok(None)), Stop::Reached);
        }
        pub fn errors(m: &Mcu) -> Vec<u32> {
            m.sys.strict.errors.borrow().iter().map(|e| e.addr).collect()
        }
    }

    #[cfg(not(feature = "stm32f1"))]
    use bare::{current, reinit, renew};

    #[cfg(not(feature = "stm32f1"))]
    mod bare {
        use crate::system::WasmSystem;
        use std::cell::RefCell;
        use std::rc::Rc;

        thread_local! {
            static CURRENT: RefCell<Rc<WasmSystem>> = RefCell::new(Rc::new(WasmSystem::new()));
        }

        pub(super) fn current() -> Rc<WasmSystem> {
            CURRENT.with(|slot| slot.borrow().clone())
        }

        pub(super) fn renew() {
            CURRENT.with(|slot| *slot.borrow_mut() = Rc::new(WasmSystem::new()));
        }

        /// As `Mcu::init`: the peripherals start over, what the host set stays.
        pub(super) fn reinit() {
            let old = current();
            old.dbg_idcode.set(0x1001_6410);
            let sys = Rc::new(WasmSystem::build(old.into_kept(), None));
            CURRENT.with(|slot| *slot.borrow_mut() = sys);
        }
    }

    #[cfg(feature = "stm32f1")]
    pub(crate) use f103::*;

    /// The F103 road: the free functions of its `Mcu`.
    #[cfg(feature = "stm32f1")]
    mod f103 {
        use crate::system::WasmSystem;
        use crate::{Mcu, VmEvent};
        use std::cell::Cell;
        use std::rc::Rc;

        thread_local! {
            static CURRENT: Cell<*mut Mcu> = const { Cell::new(std::ptr::null_mut()) };
        }

        /// This test thread's emulator. Created on first use and never freed:
        /// tests keep `'static` references into it, as they did into the global.
        pub(crate) fn mcu() -> &'static mut Mcu {
            CURRENT.with(|current| {
                if current.get().is_null() {
                    current.set(Box::leak(Box::new(Mcu::new())));
                }
                unsafe { &mut *current.get() }
            })
        }

        pub(super) fn current() -> Rc<WasmSystem> {
            mcu().sys.clone()
        }

        pub(super) fn renew() {
            CURRENT.with(|current| current.set(Box::leak(Box::new(Mcu::new()))));
        }

        pub(super) fn reinit() {
            mcu().init();
        }

        pub(crate) fn init_svd(svd_xml: &str) {
            mcu().init_svd(svd_xml);
            super::sys();
        }

        pub(crate) fn set_dbg_idcode(code: u32) {
            mcu().set_dbg_idcode(code)
        }
        pub(crate) fn board_nrst() -> u32 {
            mcu().board_nrst()
        }
        pub(crate) fn reset_ext_devices() {
            mcu().reset_ext_devices()
        }
        pub(crate) fn periph_peek(addr: u32) -> Option<u32> {
            mcu().periph_peek(addr)
        }
        pub(crate) fn periph_read(addr: u32, width: u32) -> u32 {
            mcu().periph_read(addr, width)
        }
        pub(crate) fn periph_write(addr: u32, width: u32, value: u32) {
            mcu().periph_write(addr, width, value)
        }
        pub(crate) fn dma_absorb_periph(addr: u32, size: u32) -> Vec<u8> {
            mcu().dma_absorb_periph(addr, size)
        }
        pub(crate) fn dma_push_periph(addr: u32, data: &[u8]) {
            mcu().dma_push_periph(addr, data)
        }
        pub(crate) fn tick() {
            mcu().tick()
        }
        pub(crate) fn step(primask: u32, basepri: u32) -> u32 {
            mcu().step(primask, basepri)
        }
        pub(crate) fn step_batch(count: u32) -> u32 {
            mcu().step_batch(count)
        }
        pub(crate) fn instruction_count_now() -> u64 {
            mcu().instruction_count_now()
        }
        pub(crate) fn process_batch(count: u32) -> u32 {
            mcu().process_batch(count)
        }
        pub(crate) fn has_pending_interrupt() -> bool {
            mcu().has_pending_interrupt()
        }
        pub(crate) fn get_next_pending_interrupt() -> i32 {
            mcu().get_next_pending_interrupt()
        }
        pub(crate) fn clear_current_interrupt() {
            mcu().clear_current_interrupt()
        }
        pub(crate) fn finish_interrupt(irq: i32) {
            mcu().finish_interrupt(irq)
        }
        pub(crate) fn dma_get_pending_count() -> u32 {
            mcu().dma_get_pending_count()
        }
        pub(crate) fn dma_pump_all() -> Vec<u32> {
            mcu().dma_pump_all()
        }
        pub(crate) fn dma_take_absorbed(offset: u32, len: u32) -> Vec<u8> {
            mcu().dma_take_absorbed(offset, len)
        }
        pub(crate) fn dma_get_pending(index: u32) -> Vec<u32> {
            mcu().dma_get_pending(index)
        }
        pub(crate) fn dma_get_all_pending() -> Vec<u32> {
            mcu().dma_get_all_pending()
        }
        pub(crate) fn dma_set_completed(stream_idx: u32, success: bool) {
            mcu().dma_set_completed(stream_idx, success)
        }
        pub(crate) fn dma_set_completed_many(bits: u32) {
            mcu().dma_set_completed_many(bits)
        }
        pub(crate) fn gpio_read_output(port: u32, pin: u32) -> bool {
            mcu().gpio_read_output(port, pin)
        }
        pub(crate) fn gpio_set_slew(inst: u32) {
            mcu().gpio_set_slew(inst)
        }
        pub(crate) fn gpio_set_input(port: u32, pin: u32, value: bool) {
            mcu().gpio_set_input(port, pin, value)
        }
        pub(crate) fn gpio_read_input(port: u32, pin: u32) -> bool {
            mcu().gpio_read_input(port, pin)
        }
        pub(crate) fn gpio_take_pin_events() -> Vec<u32> {
            mcu().gpio_take_pin_events()
        }
        pub(crate) fn take_events() -> Vec<VmEvent> {
            mcu().take_events()
        }
        pub(crate) fn take_events_into(buffer: &mut Vec<VmEvent>) {
            mcu().take_events_into(buffer)
        }
        pub(crate) fn drain_events() -> Vec<i32> {
            mcu().drain_events()
        }
        pub(crate) fn usb_bus_reset() -> bool {
            mcu().usb_bus_reset()
        }
        pub(crate) fn usb_inject_setup(data: &[u8], addr: Option<u8>) -> bool {
            mcu().usb_inject_setup(data, addr)
        }
        pub(crate) fn usb_inject_out(ep: u8, data: &[u8], addr: Option<u8>) -> bool {
            mcu().usb_inject_out(ep, data, addr)
        }
        pub(crate) fn usb_detach() -> bool {
            mcu().usb_detach()
        }
        pub(crate) fn otg_inject_setup(data: &[u8], addr: Option<u8>) -> bool {
            mcu().otg_inject_setup(data, addr)
        }
        pub(crate) fn otg_inject_out(ep: u8, data: &[u8], addr: Option<u8>) -> bool {
            mcu().otg_inject_out(ep, data, addr)
        }
        pub(crate) fn otg_bus_reset() -> bool {
            mcu().otg_bus_reset()
        }
        pub(crate) fn otg_detach() -> bool {
            mcu().otg_detach()
        }
        pub(crate) fn otg_host_feed_in(ep: u8, data: &[u8], stall: bool) -> bool {
            mcu().otg_host_feed_in(ep, data, stall)
        }
        pub(crate) fn otg_host_attach(present: bool) -> bool {
            mcu().otg_host_attach(present)
        }
        pub(crate) fn spi_inject_miso(channel: u8, bytes: &[u8]) {
            mcu().spi_inject_miso(channel, bytes)
        }
        pub(crate) fn i2c_inject_rx(channel: u8, bytes: &[u8]) {
            mcu().i2c_inject_rx(channel, bytes)
        }
        pub(crate) fn i2c_clear_rx(channel: u8) {
            mcu().i2c_clear_rx(channel)
        }
        pub(crate) fn i2c_inject_start(channel: u8, addr: u16, is_read: bool) -> bool {
            mcu().i2c_inject_start(channel, addr, is_read)
        }
        pub(crate) fn i2c_inject_write(channel: u8, byte: u8) -> bool {
            mcu().i2c_inject_write(channel, byte)
        }
        pub(crate) fn i2c_inject_read(channel: u8) -> i32 {
            mcu().i2c_inject_read(channel)
        }
        pub(crate) fn i2c_inject_stop(channel: u8) -> bool {
            mcu().i2c_inject_stop(channel)
        }
        pub(crate) fn i2c_inject_alert(channel: u8) -> bool {
            mcu().i2c_inject_alert(channel)
        }
        pub(crate) fn gpio_set_analog(port: u32, pin: u32, level: u32) {
            mcu().gpio_set_analog(port, pin, level)
        }
        pub(crate) fn adc_set_rc_tau(cycles: u32) {
            mcu().adc_set_rc_tau(cycles)
        }
        pub(crate) fn rcc_sysclk_hz() -> u32 {
            mcu().rcc_sysclk_hz()
        }
        pub(crate) fn rcc_clocks_hz() -> Vec<u32> {
            mcu().rcc_clocks_hz()
        }
        pub(crate) fn rcc_mco_hz() -> u32 {
            mcu().rcc_mco_hz()
        }
        pub(crate) fn pwm_duty(addr: u32, channel: u32) -> u32 {
            mcu().pwm_duty(addr, channel)
        }
        pub(crate) fn tim_chan_pin(timer: u8, channel: u8) -> i32 {
            mcu().tim_chan_pin(timer, channel)
        }
        pub(crate) fn is_watchdog_reset_requested() -> bool {
            mcu().is_watchdog_reset_requested()
        }
        pub(crate) fn rcc_reset_flags(flags: u32) {
            mcu().rcc_reset_flags(flags)
        }
        pub(crate) fn uart_rx_byte(addr: u32, byte: u8) -> bool {
            mcu().uart_rx_byte(addr, byte)
        }
        pub(crate) fn uart_inject_break(addr: u32) -> bool {
            mcu().uart_inject_break(addr)
        }
        pub(crate) fn uart_rx_pending(addr: u32) -> u32 {
            mcu().uart_rx_pending(addr)
        }
        pub(crate) fn can_inject_message(addr: u32, tir: u32, tdtr: u32, tdlr: u32, tdhr: u32) -> bool {
            mcu().can_inject_message(addr, tir, tdtr, tdlr, tdhr)
        }
        pub(crate) fn rcc_fail_hse() -> bool {
            mcu().rcc_fail_hse()
        }
        pub(crate) fn pwr_set_supply_mv(mv: u32) -> bool {
            mcu().pwr_set_supply_mv(mv)
        }
        pub(crate) fn bootloader_enable(on: bool) {
            mcu().bootloader_enable(on)
        }
        pub(crate) fn bootloader_go_addr() -> i32 {
            mcu().bootloader_go_addr()
        }
        pub(crate) fn board_boot0(high: bool) {
            mcu().board_boot0(high)
        }
        pub(crate) fn board_boot0_get() -> bool {
            mcu().board_boot0_get()
        }
        pub(crate) fn pwr_mode() -> u32 {
            mcu().pwr_mode()
        }
        pub(crate) fn pwr_estimate() -> u32 {
            mcu().pwr_estimate()
        }
        pub(crate) fn get_uart_output() -> String {
            mcu().get_uart_output()
        }
        pub(crate) fn add_spi_flash(peripheral: &str, jedec_id: u32, data: &[u8], cs: Option<String>) {
            mcu().add_spi_flash(peripheral, jedec_id, data, cs)
        }
        pub(crate) fn add_i2c_eeprom(peripheral: &str, address: u8, data: &[u8]) {
            mcu().add_i2c_eeprom(peripheral, address, data)
        }
        pub(crate) fn raise_fault(kind: u32, addr: u32) {
            mcu().raise_fault(kind, addr)
        }
        pub(crate) fn add_sd_card(peripheral: &str, data: &[u8]) {
            mcu().add_sd_card(peripheral, data)
        }
        pub(crate) fn add_fsmc_bank(name: &str, data: &[u8]) {
            mcu().add_fsmc_bank(name, data)
        }
        pub(crate) fn fsmc_write_byte(name: &str, offset: u32, value: u8) -> bool {
            mcu().fsmc_write_byte(name, offset, value)
        }
        pub(crate) fn fsmc_read_byte(name: &str, offset: u32) -> i32 {
            mcu().fsmc_read_byte(name, offset)
        }
        pub(crate) fn adc_set_sim_value(val: u16) {
            mcu().adc_set_sim_value(val)
        }
        pub(crate) fn adc_set_internal(channel: u8, val: u16) {
            mcu().adc_set_internal(channel, val)
        }
        pub(crate) fn add_software_spi(name: &str, cs: Option<String>, clk: &str, miso: &str, mosi: &str) {
            mcu().add_software_spi(name, cs, clk, miso, mosi)
        }
        pub(crate) fn add_lcd(peripheral: &str, cs: Option<String>) {
            mcu().add_lcd(peripheral, cs)
        }
        pub(crate) fn add_i2c_oled(peripheral: &str, address: u8, width: u16, height: u16) {
            mcu().add_i2c_oled(peripheral, address, width, height)
        }
        pub(crate) fn add_touchscreen(peripheral: &str, touch_detected_pin: Option<String>, cs: Option<String>) {
            mcu().add_touchscreen(peripheral, touch_detected_pin, cs)
        }
        pub(crate) fn touchscreen_set_touch(peripheral: &str, x: u16, y: u16, pressure: u16) {
            mcu().touchscreen_set_touch(peripheral, x, y, pressure)
        }
        pub(crate) fn lcd_fb(peripheral: &str) -> Vec<u8> {
            mcu().lcd_fb(peripheral)
        }
        pub(crate) fn i2c_oled_fb(peripheral: &str, address: u32) -> Vec<u8> {
            mcu().i2c_oled_fb(peripheral, address)
        }
        pub(crate) fn i2c_oled_writes(peripheral: &str, address: u32) -> u64 {
            mcu().i2c_oled_writes(peripheral, address)
        }

        /// The former `native` free functions.
        pub(crate) mod native {
            use super::mcu;

            pub(crate) fn rustcpu_init(sp: u32, pc: u32, flash_size: u32, ram_size: u32) {
                mcu().rustcpu_init(sp, pc, flash_size, ram_size)
            }
            pub(crate) fn rustcpu_load(data: &[u8], base: u32) {
                mcu().rustcpu_load(data, base)
            }
            pub(crate) fn rustcpu_run(slice: u32) -> u32 {
                mcu().rustcpu_run(slice)
            }
            pub(crate) fn rustcpu_dispatch() -> u32 {
                mcu().rustcpu_dispatch()
            }
            pub(crate) fn rustcpu_fault() -> Vec<u32> {
                mcu().rustcpu_fault()
            }
            pub(crate) fn rustcpu_fault_clear() {
                mcu().rustcpu_fault_clear()
            }
            pub(crate) fn rustcpu_regs() -> Vec<u32> {
                mcu().rustcpu_regs()
            }
            pub(crate) fn live_regs() -> Vec<u32> {
                mcu().live_regs()
            }
            pub(crate) fn rustcpu_pc() -> u32 {
                mcu().rustcpu_pc()
            }
            pub(crate) fn rustcpu_set_pc(pc: u32) {
                mcu().rustcpu_set_pc(pc)
            }
            pub(crate) fn rustcpu_set_reg(i: u32, v: u32) {
                mcu().rustcpu_set_reg(i, v)
            }
            pub(crate) fn rustcpu_mem_write_raw(addr: u32, data: &[u8]) {
                mcu().rustcpu_mem_write_raw(addr, data)
            }
            pub(crate) fn rustcpu_mem_read(addr: u32, len: u32) -> Vec<u8> {
                mcu().rustcpu_mem_read(addr, len)
            }
            pub(crate) fn rustcpu_mem_write(addr: u32, data: &[u8]) {
                mcu().rustcpu_mem_write(addr, data)
            }
            pub(crate) fn rustcpu_dma_pump() {
                mcu().rustcpu_dma_pump()
            }
            pub(crate) fn rustcpu_i2c_hook_fired() -> bool {
                mcu().rustcpu_i2c_hook_fired()
            }
            pub(crate) fn rustcpu_write_tap(on: bool) {
                mcu().rustcpu_write_tap(on)
            }
            pub(crate) fn rustcpu_take_writes() -> Vec<u32> {
                mcu().rustcpu_take_writes()
            }
            pub(crate) fn swd_dp_read(addr: u32) -> u32 {
                mcu().swd_dp_read(addr)
            }
            pub(crate) fn swd_dp_write(addr: u32, value: u32) {
                mcu().swd_dp_write(addr, value)
            }
            pub(crate) fn swd_ap_read(bank: u32, reg: u32) -> u32 {
                mcu().swd_ap_read(bank, reg)
            }
            pub(crate) fn swd_ap_write(bank: u32, reg: u32, value: u32) {
                mcu().swd_ap_write(bank, reg, value)
            }
            pub(crate) fn swd_add_watchpoint(kind: u32, addr: u32, len: u32) -> i32 {
                mcu().swd_add_watchpoint(kind, addr, len)
            }
            pub(crate) fn swd_remove_watchpoint(slot: u32) {
                mcu().swd_remove_watchpoint(slot)
            }
            pub(crate) fn swd_take_trip() -> Vec<u32> {
                mcu().swd_take_trip()
            }
            pub(crate) fn swd_halted() -> bool {
                mcu().swd_halted()
            }
            pub(crate) fn swd_halt() {
                mcu().swd_halt()
            }
            pub(crate) fn swd_resume() {
                mcu().swd_resume()
            }
            pub(crate) fn swd_step() -> u32 {
                mcu().swd_step()
            }
            pub(crate) fn swd_reg_read(idx: u32) -> u32 {
                mcu().swd_reg_read(idx)
            }
            pub(crate) fn swd_reg_write(idx: u32, value: u32) {
                mcu().swd_reg_write(idx, value)
            }
            pub(crate) fn swd_jtag_reset() {
                mcu().swd_jtag_reset()
            }
            pub(crate) fn swd_jtag_ir(ir: u32) {
                mcu().swd_jtag_ir(ir)
            }
            pub(crate) fn swd_jtag_idcode() -> u32 {
                mcu().swd_jtag_idcode()
            }
            pub(crate) fn swd_jtag_dp(addr: u32, rnw: bool, wdata: u32) -> u32 {
                mcu().swd_jtag_dp(addr, rnw, wdata)
            }
            pub(crate) fn swd_jtag_ap(bank: u32, reg: u32, rnw: bool, wdata: u32) -> u32 {
                mcu().swd_jtag_ap(bank, reg, rnw, wdata)
            }
            pub(crate) fn board_step(slice: u32) -> u32 {
                mcu().board_step(slice)
            }
        }
    }

    #[cfg(feature = "stm32f1")]
    use f103::{current, reinit, renew};
}

#[cfg(test)]
#[allow(unused_imports)]
pub(crate) use test_util::*;

#[cfg(all(test, feature = "stm32f1"))]
mod lib_tests {
    use crate::Mcu;

    /// DMA1 channel 1 CMAR: a plain 32-bit register.
    const MAR: u32 = 0x4002_0014;

    fn program(mcu: &mut Mcu, code: &[u16]) {
        let bytes: Vec<u8> = code.iter().flat_map(|word| word.to_le_bytes()).collect();
        mcu.init();
        mcu.rustcpu_init(0x2000_1000, 0x0800_0000, 0x1000, 0x1000);
        mcu.rustcpu_load(&bytes, 0x0800_0000);
    }

    #[test]
    fn two_mcus_in_one_process_share_nothing() {
        let mut a = Mcu::new();
        let mut b = Mcu::new();

        // Peripheral registers.
        a.periph_write(MAR, 4, 0x1111_1111);
        b.periph_write(MAR, 4, 0x2222_2222);
        assert_eq!(a.periph_read(MAR, 4), 0x1111_1111);
        assert_eq!(b.periph_read(MAR, 4), 0x2222_2222);

        // Virtual time.
        a.step_batch(1000);
        assert_eq!(a.instruction_count_now(), 1000);
        assert_eq!(b.instruction_count_now(), 0);

        // Host-driven inputs and attached devices.
        a.adc_set_sim_value(0x123);
        a.add_i2c_eeprom("I2C1", 0x50, &[0xAA; 16]);
        assert_eq!(a.sys().ext.borrow().i2c_eeproms.len(), 1);
        assert_eq!(b.sys().ext.borrow().i2c_eeproms.len(), 0);

        // CPU and memory: `movs r0, #n` then `b .`, interleaved.
        program(&mut a, &[0x2007, 0xE7FE]);
        program(&mut b, &[0x2009, 0xE7FE]);
        assert_eq!(a.rustcpu_run(1), 1);
        assert_eq!(b.rustcpu_run(3), 3);
        assert_eq!(a.rustcpu_run(2), 2);
        assert_eq!(a.rustcpu_regs()[0], 7);
        assert_eq!(b.rustcpu_regs()[0], 9);
        assert!(a.rustcpu_fault().is_empty() && b.rustcpu_fault().is_empty());

        // A re-init keeps what the host attached, on that MCU only.
        assert_eq!(a.sys().ext.borrow().i2c_eeproms.len(), 1);
        assert_eq!(a.instruction_count_now(), 0, "init restarts virtual time");
    }

    #[test]
    fn mcus_run_on_different_threads_at_the_same_time() {
        // `adds r0, #1` then a branch back to it: two instructions a lap.
        let lap = [0x3001u16, 0xE7FD];
        let start = std::sync::Barrier::new(2);
        let laps = std::thread::scope(|scope| {
            let run = |instructions: u32| {
                let start = &start;
                scope.spawn(move || {
                    let mut mcu = Mcu::new();
                    program(&mut mcu, &lap);
                    start.wait();
                    let mut done = 0;
                    while done < instructions {
                        let ran = mcu.rustcpu_run((instructions - done).min(1000));
                        mcu.process_batch(ran);
                        done += ran;
                    }
                    assert!(mcu.rustcpu_fault().is_empty());
                    (mcu.rustcpu_regs()[0], mcu.instruction_count_now())
                })
            };
            let (a, b) = (run(2_000_000), run(600_000));
            (a.join().unwrap(), b.join().unwrap())
        });
        assert_eq!(laps, ((1_000_000, 2_000_000), (300_000, 600_000)));
    }

    use super::pwr_mode_of;

    #[test]
    fn reusable_batch_preserves_order_and_leaves_no_stale_events() {
        use super::{init, periph_write, take_events_into, test_util, VmEvent};
        let _guard = test_util::lock();
        init();
        let mut batch = Vec::new();
        for byte in [0x7E, 0x7E, 0x00, 0xFF] {
            periph_write(0x4000_4404, 2, byte);
            periph_write(0x4000_380C, 2, byte);
            periph_write(0x4001_3804, 2, byte);
            take_events_into(&mut batch);
            assert!(matches!(&batch[..], [
                VmEvent::UartTx { usart: 2, byte: a },
                VmEvent::SpiTransfer { channel: 2, tx, rx, .. },
                VmEvent::UartTx { usart: 1, byte: b },
            ] if *a == byte as u8 && a == b && tx == &[*a] && rx == &[0xFF]));
        }
        take_events_into(&mut batch);
        assert!(batch.is_empty());
    }

    #[test]
    fn power_state_mapping() {
        assert_eq!(pwr_mode_of(false, false, false), 0); // RUN
        assert_eq!(pwr_mode_of(false, true, true), 0); // awake beats config
        assert_eq!(pwr_mode_of(true, false, false), 1); // SLEEP
        assert_eq!(pwr_mode_of(true, false, true), 1); // PDDS irrelevant awake-shallow
        assert_eq!(pwr_mode_of(true, true, false), 2); // STOP
        assert_eq!(pwr_mode_of(true, true, true), 3); // STANDBY
    }

    #[test]
    fn power_estimate_ordering() {
        use super::pwr_estimate_ua;
        let run = pwr_estimate_ua(0, 72_000_000, false);
        let sleep = pwr_estimate_ua(1, 72_000_000, false);
        let stop = pwr_estimate_ua(2, 72_000_000, false);
        let stop_lp = pwr_estimate_ua(2, 72_000_000, true);
        let standby = pwr_estimate_ua(3, 72_000_000, false);
        assert!(standby < stop_lp && stop_lp < stop && stop < sleep && sleep < run);
        assert_eq!(run, 36_000);
        // RUN scales ~linearly with SYSCLK.
        assert!(pwr_estimate_ua(0, 8_000_000, false) < run);
        assert_eq!(pwr_estimate_ua(0, 8_000_000, false), 4_000 + 32_000 * 8 / 72);
    }
}
