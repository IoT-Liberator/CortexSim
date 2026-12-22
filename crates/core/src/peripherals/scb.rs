use crate::system::System;
use super::Peripheral;

pub struct Scb {
    vtor: u32,       // 0x08
    icsr: u32,       // 0x04
    aircr: u32,      // 0x0C
    scr: u32,        // 0x10
    ccr: u32,        // 0x14
    shcsr: u32,      // 0x24
    cfsr: u32,       // 0x28
    hfsr: u32,       // 0x2C
    dfsr: u32,       // 0x30
    mmfar: u32,      // 0x34
    bfar: u32,       // 0x38
    afsr: u32,       // 0x3C
    cpacr: u32,      // 0x88
    /// CPUID value (Cortex-M3 r1p0 unless a chip description sets it).
    cpuid: u32,
    /// Implemented VTOR bits.
    vtor_mask: u32,
}

impl Default for Scb {
    fn default() -> Self {
        Self {
            vtor: 0x0800_0000,
            aircr: 0xFA05_0000,
            shcsr: 0x0000_0000,
            cpuid: 0x411F_C230,
            vtor_mask: 0xFFFF_FC00,
            ..unsafe { std::mem::zeroed() }
        }
    }
}

impl Scb {
    pub fn new(name: &str) -> Option<Box<dyn Peripheral>> {
        if name == "SCB" || name == "SCB_Trusted" { Some(Box::new(Self::default())) } else { None }
    }

    pub fn vtor(&self) -> u32 { self.vtor }
    pub fn set_vtor(&mut self, v: u32) { self.vtor = v & self.vtor_mask; }

    /// SCB of a described chip: its CPUID, CCR reset value, and VTOR
    /// TBLOFF bits [29:7] (ARMv7-M B3.2.5; the table must still be aligned
    /// to its size, which firmware guarantees).
    pub fn for_chip(cpuid: u32, ccr: u32) -> Self {
        Self { cpuid, ccr, vtor_mask: 0x3FFF_FF80, ..Self::default() }
    }

    // SHPR1 begins at exception 4. NVIC owns the priorities, including
    // reserved lanes and the unimplemented low bits of each byte.
    fn read_shpr(sys: &System, offset: u32) -> u32 {
        let nvic = sys.p.nvic.borrow();
        let first = (offset - 0x18) as i32 + 4;
        u32::from_le_bytes(std::array::from_fn(|i| {
            nvic.exception_priority(first + i as i32 - 16)
        }))
    }

    fn write_shpr(sys: &System, offset: u32, value: u32) {
        let mut nvic = sys.p.nvic.borrow_mut();
        let first = (offset - 0x18) as usize + 4;
        for (i, priority) in value.to_le_bytes().into_iter().enumerate() {
            nvic.set_sys_handler_prio(first + i, priority);
        }
    }

    fn write_aircr(&mut self, sys: &System, value: u32) {
        // VECTKEY occupies the upper halfword. Reads expose VECTKEYSTAT
        // and PRIGROUP, which the OEM uses to encode NVIC priorities.
        if value >> 16 == 0x05fa {
            self.aircr = 0xfa05_0000 | (value & 0x700);
            if value & (1 << 2) != 0 {
                sys.request_watchdog_reset();
            }
        }
    }

    fn write_icsr(&mut self, value: u32, sys: &System) {
        use crate::peripherals::nvic::irq;
        // Set-pending
        if value & (1 << 28) != 0 {
            sys.p.nvic.borrow_mut().set_intr_pending(irq::PENDSV);
        }
        if value & (1 << 26) != 0 {
            sys.p.nvic.borrow_mut().set_intr_pending(irq::SYSTICK);
        }
        // Clear-pending
        if value & (1 << 25) != 0 {
            sys.p.nvic.borrow_mut().clear_pending(irq::SYSTICK);
        }
        if value & (1 << 27) != 0 {
            sys.p.nvic.borrow_mut().clear_pending(irq::PENDSV);
        }
        self.icsr = (self.icsr & 0xE01F_FFFF) | (value & 0x1FE0_0000) | (value & 0x1FF);
    }
}

impl Peripheral for Scb {
    fn peek(&self, offset: u32) -> Option<u32> {
        match offset {
            0x08 => Some(self.vtor),
            0x14 => Some(self.ccr),
            0x88 => Some(self.cpacr),
            _ => None,
        }
    }

    /// STOP/STANDBY: SCR SLEEPDEEP (bit 2) selects deep sleep on WFI/WFE.
    fn in_deep_sleep(&self) -> bool {
        self.scr & (1 << 2) != 0
    }

    /// Raise a fault with full SCB bookkeeping and NVIC escalation.
    /// kind: 0 = instruction fetch, 1 = data read, 2 = data write, 3 = undefined instruction.
    /// The fault status (CFSR/BFAR) is always recorded; the pending target
    /// depends on the SHCSR enable bits (else the fault escalates to HardFault).
    fn raise_fault(&mut self, sys: &System, kind: u32, addr: u32) {
        use crate::peripherals::nvic::irq;
        let (target, enabled) = match kind {
            0 | 1 | 2 => {
                self.cfsr |= if kind == 0 { 1 << 8 } else { 1 << 9 }; // IBUSERR | PRECISERR
                self.bfar = addr;
                self.cfsr |= 1 << 15; // BFARVALID
                (irq::BUS_FAULT, self.shcsr & (1 << 18) != 0) // BUSFAULTENA
            }
            _ => {
                self.cfsr |= 1 << 16; // UNDEFINSTR
                (irq::USAGE_FAULT, self.shcsr & (1 << 16) != 0) // USGFAULTENA
            }
        };
        let mut nvic = sys.p.nvic.borrow_mut();
        if enabled {
            nvic.set_intr_pending(target);
        } else {
            // fault exception disabled: escalate to HardFault
            self.hfsr |= 1 << 30; // FORCED
            nvic.set_intr_pending(irq::HARD_FAULT);
        }
    }

    fn read(&mut self, _sys: &System, offset: u32) -> u32 {
        match offset {
            0x00 => self.cpuid,
            0x04 => {
                use crate::peripherals::nvic::irq;
                let nvic = _sys.p.nvic.borrow();
                // VECTACTIVE is the core's IPSR (read-only).
                _sys.vect_active.get()
                    | (nvic.get_pending_vector() << 12)
                    | (u32::from(nvic.has_external_pending()) << 22)
                    | (u32::from(nvic.is_pending(irq::SYSTICK)) << 26)
                    | (u32::from(nvic.is_pending(irq::PENDSV)) << 28)
                    | (u32::from(nvic.is_pending(irq::NMI)) << 31)
            }
            0x08 => self.vtor,
            0x0C => self.aircr,
            0x10 => self.scr,
            0x14 => self.ccr,
            0x18 | 0x1C | 0x20 => Self::read_shpr(_sys, offset),
            0x24 => self.shcsr,
            0x28 => self.cfsr | _sys.mpu.mmfsr.get() as u32,
            0x2C => self.hfsr,
            0x30 => self.dfsr,
            0x34 => {
                if _sys.mpu.mmfar_valid.get() {
                    _sys.mpu.mmfar.get()
                } else {
                    self.mmfar
                }
            }
            0x38 => self.bfar,
            0x3C => self.afsr,
            // 0x40-0x84 reserved
            0x88 => self.cpacr,
            // MPU (delegated to WasmSystem state; see docs/CPU.md).
            0x90 => 0x0800, // TYPE: 8 regions, unified
            0x94 => _sys.mpu.ctrl.get(),
            0x98 => _sys.mpu.rnr.get() as u32,
            0x9C => _sys.mpu.regions[_sys.mpu.sel()].get().rbar,
            0xA0 => _sys.mpu.regions[_sys.mpu.sel()].get().rasr,
            0xA4 => _sys.mpu.regions[1].get().rbar,
            0xA8 => _sys.mpu.regions[1].get().rasr,
            0xAC => _sys.mpu.regions[2].get().rbar,
            0xB0 => _sys.mpu.regions[2].get().rasr,
            0xB4 => _sys.mpu.regions[3].get().rbar,
            0xB8 => _sys.mpu.regions[3].get().rasr,
            // Cortex debug (DHCSR/DCRSR/DCRDR/DEMCR): owned by the SWD
            // slice (see swd.rs) — routed here so both maps answer without
            // touching any bus window (STIR/ACTRL/IDCODE precedent).
            0xF0 | 0xF4 | 0xF8 | 0xFC => super::swd::scb_debug_read(_sys, offset).unwrap_or(0),
            _ => {
                _sys.strict_unmodelled(0xE000_ED00 + offset, false);
                0
            }
        }
    }

    fn write(&mut self, sys: &System, offset: u32, value: u32) {
        match offset {
            0x04 => self.write_icsr(value, sys),
            0x08 => self.vtor = value & self.vtor_mask,
            0x0C => self.write_aircr(sys, value),
            0x10 => self.scr = value & 0x1E,
            0x14 => self.ccr = value & 0xFFFF,
            0x18 | 0x1C | 0x20 => Self::write_shpr(sys, offset, value),
            0x24 => self.shcsr = value & 0x7FFFF,
            0x28 => {
                // CFSR is write-1-to-clear (real HW semantics).
                self.cfsr &= !value;
                sys.mpu.mmfsr.set(sys.mpu.mmfsr.get() & !(value as u8));
                if sys.mpu.mmfsr.get() == 0 {
                    sys.mpu.mmfar_valid.set(false);
                }
            }
            0x2C => self.hfsr = value & 0x7FFF,
            0x30 => self.dfsr = value & 0xFFFF,
            0x34 => self.mmfar = value,
            0x38 => self.bfar = value,
            0x3C => self.afsr = value,
            // CP10 (bits 21:20) and CP11 (bits 23:22); the vendored mask
            // kept bits 27:24, so enabling the FPU never took effect.
            0x88 => self.cpacr = value & 0x00F0_0000,
            // MPU register file (state lives on WasmSystem; RNR-selected
            // plus A1-A3 aliases, VALID latches RNR first per ARM ordering).
            0x94 => {
                sys.mpu.ctrl.set(value & 7);
                sys.sync_mpu_gate();
            }
            0x98 => sys.mpu.rnr.set((value & 7) as u8),
            0x9C | 0xA4 | 0xAC | 0xB4 => {
                let idx = match offset {
                    0x9C => {
                        if value & (1 << 4) != 0 {
                            sys.mpu.rnr.set((value & 7) as u8);
                        }
                        sys.mpu.sel()
                    }
                    0xA4 => 1,
                    0xAC => 2,
                    _ => 3,
                };
                let mut r = sys.mpu.regions[idx].get();
                r.rbar = value;
                sys.mpu.regions[idx].set(r);
            }
            0xA0 | 0xA8 | 0xB0 | 0xB8 => {
                let idx = match offset {
                    0xA0 => sys.mpu.sel(),
                    0xA8 => 1,
                    0xB0 => 2,
                    _ => 3,
                };
                let mut r = sys.mpu.regions[idx].get();
                r.rasr = value;
                sys.mpu.regions[idx].set(r);
            }
            // Cortex debug block: owned by the SWD slice (no-op here when
            // the offset is not a debug register).
            0xF0 | 0xF4 | 0xF8 | 0xFC => {
                super::swd::scb_debug_write(sys, offset, value);
            }
            _ => sys.strict_unmodelled(0xE000_ED00 + offset, true),
        }
    }
}
