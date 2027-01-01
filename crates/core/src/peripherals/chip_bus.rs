//! Building a peripheral bus from a [`ChipDesc`] and driving its
//! event-driven models. New code of this repository.

use super::{fpu_regs::FpuRegs, scb::Scb, Peripheral, Peripherals};
use crate::chip::{ChipDesc, Model};
use crate::ext_devices::ExtDevices;
use crate::f4;
use crate::bus::Bus;
use crate::system::System;
use std::cell::RefCell;

impl Peripherals {
    /// The bus of a described chip: the Cortex-M core peripherals (NVIC,
    /// SysTick, SCB with the chip's CPUID/CCR, DWT, ITM, FPU registers on
    /// M4F) plus one model per table entry. Every other address is
    /// unmapped and reported in strict mode.
    pub fn from_chip(chip: &'static ChipDesc, gpio: super::gpio::GpioPorts, ext: &ExtDevices) -> Self {
        let family = crate::family::of(chip.family);
        debug_assert_eq!(family.identity(), chip.family);
        let policies = family.policies(chip);
        let mut ps = Peripherals {
            bus: RefCell::new(Bus::new()),
            nvic: RefCell::new({
                let mut n = super::nvic::Nvic::default();
                n.strict_order = true;
                n
            }),
            gpio: RefCell::new(gpio),
            rcc_enrs: RefCell::new((0, 0, 0)),
            backup: RefCell::default(),
            flash: RefCell::default(),
            flash_ready: core::cell::Cell::new(0),
            dbp: core::cell::Cell::new(false),
            board_hz: core::cell::Cell::new(None),
            actrl: core::cell::Cell::new(0),
            f4: Default::default(),
            st: crate::st::StHub::new(Some(chip), family.st_hooks()),
            soc: crate::soc::Soc::new(chip.reset_clocks),
            f0: crate::f0::F0Hub::new(Some(chip)),
            gd: Default::default(),
            rtl: crate::rtl8762c::Shared::new(Some(chip)),
            policies,
            chip: Some(chip),
            fpexc: core::cell::Cell::new(true),
        };
        ps.st.timer_pins.set(chip.timer_pins);
        {
            let mut ports = ps.st.ports.borrow_mut();
            for (i, port) in ports.iter_mut().enumerate() {
                *port = family.port_reset_state(i as u8);
            }
        }
        family.power_on(&ps);
        ps.nvic.get_mut().set_chip_rules(chip);
        let bus = ps.bus.get_mut();
        let core: [(&str, u32, u32); 4] = [
            ("ITM", 0xE000_0000, 0x1000),
            ("DWT", 0xE000_1000, 0x1000),
            ("NVIC", 0xE000_E000, 0x10),
            ("SysTick", 0xE000_E010, 0x10),
        ];
        let m0 = chip.core == crate::chip::CoreKind::M0;
        if m0 {
            // ARMv6-M: one model for the whole system control space, no
            // ITM or DWT. SysTick calibration: RM0360 §11.1.2.
            let scs = super::scs_v6m::ScsV6m::new(chip.cpuid, 0x4000_1770);
            bus.register(0xE000_E000, 0xE000_F000, false, Box::new(scs));
        }
        for (name, base, size) in core.into_iter().filter(|_| !m0) {
            let mut g = super::gpio::GpioPorts::default();
            if let Some(p) = Self::build_peripheral(name, ext, &mut g) {
                bus.register(base, base + size, false, p);
            }
        }
        if !m0 {
            bus.register(0xE000_ED00, 0xE000_EE00, false, Box::new(Scb::for_chip(chip.cpuid, chip.ccr_reset)));
        }
        if chip.core == crate::chip::CoreKind::M4F {
            bus.register(0xE000_EF30, 0xE000_EF50, false, Box::new(FpuRegs::default()));
        }
        for d in chip.periphs {
            let irq = |i: usize| d.irqs.get(i).copied().unwrap_or(0xFFFF);
            let p: Box<dyn Peripheral> = match d.model {
                Model::F4Rcc => Box::new(f4::rcc::Rcc::new()),
                Model::F4Flash => Box::new(f4::flash::Flash::new()),
                Model::GpioV2 { port } => Box::new(crate::st::gpio::GpioPort::new(port, d.base)),
                Model::F4Syscfg => Box::new(f4::exti::Syscfg::new(d.base)),
                Model::Exti { lines } => Box::new(crate::st::exti::Exti::new(d.base, lines)),
                Model::UsartV1 { index } => Box::new(crate::st::usart::Usart::new(index, d.base, irq(0))),
                Model::I2cV1 { index, .. } => Box::new(f4::i2c::I2c::new(index, d.base, irq(0), irq(1))),
                Model::SpiV1 { index } => Box::new(f4::spi::Spi::new(index, d.base, irq(0))),
                Model::Tim { index, bits, channels, advanced } => {
                    let up = irq(0);
                    let cc = if d.irqs.len() > 1 { irq(1) } else { up };
                    let mut t = crate::st::tim::Tim::new(index, d.base, bits == 32, channels, advanced, up, cc);
                    // Advanced timers: break, then trigger and commutation.
                    t.set_break_irqs(irq(2), irq(3));
                    t.run_at_zero(policies.timers_run_with_zero_reload);
                    Box::new(t)
                }
                Model::Iwdg => Box::new(f4::misc::Iwdg::new(d.base)),
                Model::F4Pwr => Box::new(f4::misc::Pwr::new(d.base)),
                Model::F4Rtc => Box::new(crate::st::rtc::Rtc::new(d.base, irq(0), irq(1))),
                Model::F4Dma { index } => Box::new(f4::dma::Dma::new(index, d.base, d.irqs)),
                Model::F4Adc => Box::new(f4::adc::Adc::new(d.base, irq(0))),
                Model::F4Crc => Box::new(f4::extra::Crc::new(d.base)),
                Model::F4Wwdg => Box::new(f4::extra::Wwdg::new(d.base, irq(0))),
                Model::F4Rng => Box::new(f4::extra::Rng::new(d.base, irq(0))),
                Model::F0(k) => crate::f0::build(k, d, chip),
                Model::F4Dbgmcu => Box::new(crate::st::dbgmcu::Dbgmcu::new(d.base, chip.idcode)),
                Model::Gd32F30x(b) => crate::gd32f30x::build(b, d, chip),
                Model::Rtl(k) => crate::rtl8762c::build(k, d, &ps.rtl),
            };
            let p = family.adapt(d, chip, p);
            bus.register(d.base, d.base + d.size, false, p);
        }
        bus.finish_assert_no_overlap();
        family.bus_built(&ps);
        ps
    }

    /// The clock enable register `idx` of the RCC now reads `enr`: mark
    /// the peripherals it gates. An RCC model that never calls this leaves
    /// every peripheral clocked. A model without its clock stands still.
    pub fn chip_gates(&self, now: u64, idx: u8, enr: u32) {
        let Some(chip) = self.chip else { return };
        self.soc.scheduled.borrow_mut().clear();
        let bus = self.bus.borrow();
        for g in chip.gates.iter().filter(|g| g.reg == idx) {
            if let Some(s) = chip.find(g.name).and_then(|d| bus.get(d.base)) {
                let off = enr & (1 << g.bit) == 0;
                let was = s.unclocked.replace(off);
                if off && !was {
                    s.unclocked_at.set(now);
                } else if was && !off {
                    if let Ok(mut p) = s.peripheral.try_borrow_mut() {
                        p.shift_time(now - s.unclocked_at.get());
                    }
                }
            }
        }
    }

    /// A model reset now starts from now, also without its clock.
    fn restart_off_time(&self, name: &str, now: u64) {
        let bus = self.bus.borrow();
        if let Some(s) = self.chip.and_then(|c| c.find(name)).and_then(|d| bus.get(d.base)) {
            s.unclocked_at.set(now);
        }
    }

    /// Bring one model of the chip to now.
    pub fn f4_service(&self, sys: &System, name: &str) {
        if let Some(raw) = self.slot_by_name(name) {
            if let Ok(mut p) = unsafe { &*raw }.try_borrow_mut() {
                p.service(sys, crate::soc::Soc::now(sys));
            }
        }
    }

    /// In stop and standby only the RTC and the IWDG run: their earliest
    /// event.
    pub fn f4_stopped_next_event(&self, sys: &System) -> Option<u64> {
        let next = |n| self.slot_by_name(n).and_then(|raw| unsafe { &*raw }.borrow().next_event(sys));
        [next("RTC"), next("IWDG")].into_iter().flatten().min()
    }

    /// Service them at `now`; signals to stopped models are lost.
    pub fn f4_stopped_service(&self, sys: &System, now: u64) {
        for n in ["RTC", "IWDG"] {
            if let Some(raw) = self.slot_by_name(n) {
                let mut p = unsafe { &*raw }.borrow_mut();
                if p.next_event(sys).is_some_and(|t| t <= now) {
                    p.service(sys, now);
                }
            }
        }
        self.st.sig.discard();
    }

    /// PWR_CSR as software would read it.
    pub fn f4_pwr_csr(&self, sys: &System) -> u32 {
        self.slot_by_name("PWR").map_or(0, |raw| unsafe { &*raw }.borrow_mut().read(sys, 4))
    }

    /// Leave stop mode after `cycles`: everything clocked from the system
    /// clock stood still for that long, and the HSI is the clock now.
    pub fn f4_leave_stop(&self, sys: &System, cycles: u64) {
        let running: Vec<u32> = ["RTC", "IWDG", "FLASH"].iter().filter_map(|n| self.chip?.find(n)).map(|d| d.base).collect();
        self.each_slot(|base, p| {
            if !running.contains(&base) {
                p.borrow_mut().shift_time(cycles);
            }
        });
        self.nvic.borrow_mut().last_systick_trigger += cycles;
        if let Some(raw) = self.slot_by_name("RCC") {
            unsafe { &*raw }.borrow_mut().rcc_wake_from_stop(sys);
        }
    }

    /// The HSE crystal of the board stops (see `Rcc::fail_hse`).
    pub fn f4_fail_hse(&self, sys: &System) -> bool {
        self.slot_by_name("RCC").is_some_and(|raw| unsafe { &*raw }.borrow_mut().rcc_fail_hse(sys))
    }

    /// The RTC runs on RTCCLK; its gate only covers the register access.
    fn is_running(&self, s: &super::PeripheralSlot<RefCell<Box<dyn Peripheral>>>) -> bool {
        !s.unclocked.get() || self.chip.and_then(|c| c.find("RTC")).is_some_and(|d| d.base == s.start)
    }

    /// Run `f` on every slot that may have events (see `Signals::scheduled`).
    fn each_scheduled(&self, mut f: impl FnMut(&RefCell<Box<dyn Peripheral>>)) {
        if self.soc.scheduled.borrow().is_empty() {
            let bus = self.bus.borrow();
            // The core models have no events, but the ARMv6-M system space
            // includes its SysTick.
            let m0 = self.chip.is_some_and(|c| c.core == crate::chip::CoreKind::M0);
            let on = |i: &usize| {
                let s = bus.slot_at(*i);
                self.is_running(s) && (s.start < 0xE000_0000 || m0) && s.peripheral.borrow().schedules()
            };
            *self.soc.scheduled.borrow_mut() = (0..bus.len()).filter(on).collect();
        }
        let mut k = 0;
        loop {
            // Not held across `f`: a model may change a clock gate.
            let raw: *const RefCell<Box<dyn Peripheral>> = match self.soc.scheduled.borrow().get(k) {
                Some(&i) => &self.bus.borrow().slot_at(i).peripheral,
                None => return,
            };
            // SAFETY: as in `each_slot`.
            f(unsafe { &*raw });
            k += 1;
        }
    }

    /// Run `f` on every clocked bus slot without holding the bus borrow across the
    /// call (models reach sibling state through `sys`).
    fn each_slot(&self, mut f: impl FnMut(u32, &RefCell<Box<dyn Peripheral>>)) {
        let n = self.bus.borrow().len();
        for i in 0..n {
            let (start, raw): (u32, *const RefCell<Box<dyn Peripheral>>) = {
                let bus = self.bus.borrow();
                let s = bus.slot_at(i);
                if s.unclocked.get() && !self.is_running(s) {
                    continue;
                }
                (s.start, &s.peripheral as *const _)
            };
            // SAFETY: slots are never removed after construction; the
            // pointer stays valid while `self` lives.
            f(start, unsafe { &*raw });
        }
    }

    fn slot_by_name(&self, name: &str) -> Option<*const RefCell<Box<dyn Peripheral>>> {
        let d = self.chip?.find(name)?;
        let bus = self.bus.borrow();
        bus.get(d.base).map(|s| &s.peripheral as *const _)
    }

    /// Earliest event of any model (SysTick included), if any.
    pub fn next_event(&self, sys: &System) -> Option<u64> {
        let mut best: Option<u64> = None;
        self.each_scheduled(|p| {
            if let Ok(p) = p.try_borrow() {
                if let Some(t) = p.next_event(sys) {
                    best = Some(best.map_or(t, |b| b.min(t)));
                }
            }
        });
        let nvic = self.nvic.borrow();
        if let Some(period) = nvic.systick_period {
            let t = nvic.last_systick_trigger + period.max(1) as u64;
            best = Some(best.map_or(t, |b| b.min(t)));
        }
        best
    }

    /// Service every model whose event is due at `now`, then SysTick.
    pub fn service_due(&self, sys: &System, now: u64) {
        self.each_scheduled(|p| {
            let due = p.borrow().next_event(sys).is_some_and(|t| t <= now);
            if due {
                p.borrow_mut().service(sys, now);
            }
        });
        self.deliver_signals(sys);
        self.nvic.borrow_mut().maybe_set_systick_intr_pending(now);
    }

    /// Hand queued signals (`st::signals`) to the models listening.
    fn deliver_signals(&self, sys: &System) {
        // A ring of timers triggering each other within a cycle would never
        // end; the bound only cuts such a ring.
        for _ in 0..10_000 {
            let Some((cycle, ev)) = self.st.sig.pop() else { return };
            let mut i = 0;
            while let Some((base, bits)) = self.st.sig.listener(i) {
                i += 1;
                if bits & ev.bit() == 0 {
                    continue;
                }
                let raw = self.bus.borrow().get(base).filter(|s| self.is_running(s)).map(|s| &s.peripheral as *const RefCell<Box<dyn Peripheral>>);
                if let Some(raw) = raw {
                    // SAFETY: as in `each_slot`.
                    if let Ok(mut p) = unsafe { &*raw }.try_borrow_mut() {
                        p.hw_event(sys, cycle, ev);
                    }
                }
            }
        }
    }

    /// RCC reset bits rising in register `idx` (AHB1/AHB2/AHB3/APB1/APB2).
    pub fn f4_reset_gated(&self, sys: &System, idx: usize, bits: u32) {
        let Some(chip) = self.chip else { return };
        for g in chip.gates.iter().filter(|g| usize::from(g.reg) == idx && bits & (1 << g.bit) != 0) {
            if let Some(raw) = self.slot_by_name(g.name) {
                if let Ok(mut p) = unsafe { &*raw }.try_borrow_mut() {
                    p.reset_model(sys);
                    self.restart_off_time(g.name, crate::soc::Soc::now(sys));
                }
            }
        }
    }

    /// A peripheral behind one of the gates `bits` of enable register `idx`
    /// is running.
    pub fn gated_running(&self, sys: &System, idx: usize, bits: u32) -> bool {
        let Some(chip) = self.chip else { return false };
        chip.gates.iter().filter(|g| usize::from(g.reg) == idx && bits & (1 << g.bit) != 0).any(|g| {
            self.slot_by_name(g.name)
                .and_then(|raw| unsafe { &*raw }.try_borrow().ok().map(|p| {
                    let usart = chip.find(g.name).is_some_and(|d| matches!(d.model, Model::UsartV1 { .. }));
                    p.is_enabled() || (usart && p.next_event(sys).is_some())
                }))
                .unwrap_or(false)
        })
    }

    /// `addr` is in a mask ROM without content, which the host stands in for.
    pub fn in_host_rom(&self, addr: u32) -> bool {
        self.policies.host_rom.is_some_and(|(base, size)| addr.wrapping_sub(base) < size)
    }

    /// Called where a fetch found no mapped memory: a fetch from the host's
    /// ROM enters the host.
    #[cold]
    pub(crate) fn enters_host_rom(&self, pc: u32) -> bool {
        let yes = self.in_host_rom(pc);
        if yes {
            self.soc.rom_entry.set(Some(pc));
        }
        yes
    }

    /// A CPU store into flash on a family with its own programming rules.
    pub fn chip_flash_store(&self, sys: &System, addr: u32, size: u32, v: u32, cells: &[core::cell::Cell<u8>]) {
        if let Some(raw) = self.chip.and_then(|c| self.slot_by_name(c.flash_name())) {
            if let Ok(mut p) = unsafe { &*raw }.try_borrow_mut() {
                p.flash_store(sys, addr, size, v, cells);
            }
        } else {
            // No model of the flash controller (RTL8762C).
            sys.strict_unmodelled(addr, true);
        }
    }

    /// FPU access gate: CP10/CP11 enabled in CPACR (privilege checked by
    /// the caller through the access bits) and FPEXC.EN.
    pub fn fpu_cpacr(&self) -> u32 {
        self.bus
            .borrow()
            .get(0xE000_ED00)
            .and_then(|s| s.peripheral.try_borrow().ok().and_then(|p| p.peek(0x88)))
            .unwrap_or(0)
    }

    /// (CP10/CP11 privileged access, FPEXC.EN, CP10/CP11 full access).
    /// ARMv7-M has no FPEXC: the bit stays set; the cell exists for the
    /// ported decoder's VMSR/VMRS FPEXC arms.
    pub fn fpu_gate_fast(&self) -> (bool, bool, bool) {
        let c = self.fpu_cpacr();
        let cp10 = (c >> 20) & 3;
        let cp11 = (c >> 22) & 3;
        (cp10 != 0 && cp11 != 0 && cp10 != 2 && cp11 != 2, self.fpexc.get(), cp10 == 3 && cp11 == 3)
    }
    pub fn fpu_fpexc_en(&self) -> bool {
        self.fpexc.get()
    }
    pub fn set_fpu_fpexc_en(&self, on: bool) {
        self.fpexc.set(on);
    }
}

impl Peripherals {
    /// Bring every timer that is not currently borrowed to `now` (before a
    /// master timer changes its TRGO level).
    pub fn f4_sync_timers(&self, sys: &System, now: u64) {
        let Some(chip) = self.chip else { return };
        for d in chip.periphs {
            if let Model::Tim { .. } = d.model {
                if let Some(raw) = self.slot_by_name(d.name) {
                    if let Ok(mut p) = unsafe { &*raw }.try_borrow_mut() {
                        p.service(sys, now);
                    }
                }
            }
        }
    }
}

impl Peripherals {
    /// A system reset of the chip (RM0402 §6.1.2): every model goes back
    /// to its reset state, except those in another reset domain (DBGMCU,
    /// the debug blocks ITM/DWT, the backup domain). `flags` are the RCC_CSR
    /// flags of the cause. Timers go first so their pins stop before the
    /// GPIO ports return to inputs; RCC goes last so models see the reset
    /// clock tree from then on. The NVIC, SysTick, SCB and FPU registers
    /// return to their reset values; the core registers are the caller's.
    pub fn f4_system_reset(&self, sys: &System, flags: u32) {
        let Some(chip) = self.chip else { return };
        sys.p.st.reset_flags.set(flags);
        let mut ds: Vec<_> = chip.periphs.iter().collect();
        ds.sort_by_key(|d| d.model.reset_order());
        for d in ds {
            if let Some(raw) = self.slot_by_name(d.name) {
                if let Ok(mut p) = unsafe { &*raw }.try_borrow_mut() {
                    p.system_reset(sys);
                    self.restart_off_time(d.name, crate::soc::Soc::now(sys));
                }
            }
        }
        {
            let mut n = self.nvic.borrow_mut();
            let shared = n.shared.clone();
            *n = super::nvic::Nvic::default();
            n.shared = shared;
            n.set_chip_rules(chip);
        }
        sys.set_intr_masks(0, 0);
        if chip.core == crate::chip::CoreKind::M0 {
            if let Some(s) = self.bus.borrow().get(0xE000_E000) {
                s.peripheral.borrow_mut().reset_model(sys);
            }
            sys.request_resched();
            return;
        }
        let replace = |addr: u32, p: Box<dyn Peripheral>| {
            let bus = self.bus.borrow();
            if let Some(s) = bus.get(addr) {
                *s.peripheral.borrow_mut() = p;
            }
        };
        if let Some(st) = super::systick::SysTick::new("SysTick") {
            replace(0xE000_E010, st);
        }
        let mut scb = Scb::for_chip(chip.cpuid, chip.ccr_reset);
        scb.set_vtor(0);
        replace(0xE000_ED00, Box::new(scb));
        if chip.core == crate::chip::CoreKind::M4F {
            replace(0xE000_EF30, Box::new(FpuRegs::default()));
        }
        sys.request_resched();
    }
}

impl Peripherals {
    /// The next DMA access any controller can make now: (controller slot
    /// name, access).
    pub fn f4_dma_next(&self, sys: &System) -> Option<(&'static str, crate::soc::dma::Step)> {
        let req = sys.p.soc.dma_requests.get();
        for name in self.chip?.dma_names() {
            if let Some(raw) = self.slot_by_name(name) {
                if let Ok(mut p) = unsafe { &*raw }.try_borrow_mut() {
                    if let Some(b) = p.dma_step(sys, req) {
                        return Some((name, b));
                    }
                }
            }
        }
        None
    }

    /// A FIFO access of controller `name` finished.
    pub fn f4_dma_fifo_done(&self, sys: &System, name: &str, op: crate::soc::dma::FifoOp, value: u32) {
        if let Some(raw) = self.slot_by_name(name) {
            if let Ok(mut p) = unsafe { &*raw }.try_borrow_mut() {
                p.dma_fifo_done(sys, op, value);
            }
        }
    }

    /// An item of `stream` on controller `name` moved.
    pub fn f4_dma_done(&self, sys: &System, name: &str, stream: u8) {
        if let Some(raw) = self.slot_by_name(name) {
            if let Ok(mut p) = unsafe { &*raw }.try_borrow_mut() {
                p.dma_done(sys, stream as usize);
            }
        }
    }
}


impl Peripherals {
    /// Deliver every F0 clock edge, even if a different peripheral in the
    /// same register cannot model the transition.
    pub fn f0_clock_gates(&self, sys: &System, reg: usize, old: u32, new: u32) -> bool {
        let Some(chip) = self.chip else { return true };
        let mut supported = true;
        for g in chip.gates {
            let bit = 1 << g.bit;
            if usize::from(g.reg) != reg || (old ^ new) & bit == 0 {
                continue;
            }
            let Some(raw) = self.slot_by_name(g.name) else { continue };
            // SAFETY: as in `each_slot`.
            supported &= unsafe { &*raw }.try_borrow_mut()
                .is_ok_and(|mut p| p.clock_gate(sys, new & bit != 0));
        }
        supported
    }

    /// The system space of an ARMv6-M chip: no bit-band, no byte lanes.
    pub(super) fn v6m_slot(&self, sys: &System, addr: u32, size: u8, write: Option<u32>) -> u32 {
        let bus = self.bus.borrow();
        match (bus.get(addr), write) {
            (Some(s), None) => s.peripheral.borrow_mut().read_sized(sys, addr - s.start, size),
            (Some(s), Some(v)) => {
                s.peripheral.borrow_mut().write_sized(sys, addr - s.start, size, v);
                0
            }
            (None, w) => {
                sys.strict_record(addr, w.is_some(), crate::system::StrictKind::Unmapped);
                0
            }
        }
    }
}
