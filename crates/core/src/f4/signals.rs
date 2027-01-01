//! The STM32F4's supply voltage detector, which raises an internal EXTI line.
//!
//! New code of this repository.

pub use crate::soc::signals::Edge;
pub use crate::st::signals::HwEvent;
use super::F4Hub;
use crate::st::StHub;
use crate::system::System;

/// PVD threshold in millivolts for PWR_CR.PLS (RM0402 §5.4.1).
fn pvd_mv(pls: u32) -> u32 {
    2200 + 100 * pls
}

impl F4Hub {
    /// PVDO: the PVD is on and VDD is below its threshold. The hysteresis
    /// (about 100 mV) is left out.
    pub fn pvdo(&self, st: &StHub) -> bool {
        let cr = st.sig.pwr_cr.get();
        cr & (1 << 4) != 0 && st.sig.vdd_mv.get() < pvd_mv((cr >> 5) & 7)
    }

    /// Change the supply voltage; a crossing of the PVD threshold is an
    /// edge on EXTI line 16 (rising when the supply drops below it).
    pub fn set_vdd(&self, sys: &System, mv: u32) {
        let old = self.pvdo(&sys.p.st);
        sys.p.st.sig.vdd_mv.set(mv);
        self.pvd_changed(sys, old);
    }

    pub(crate) fn pvd_changed(&self, sys: &System, old: bool) {
        let new = self.pvdo(&sys.p.st);
        if new != old {
            exti_level(&sys.p.st, sys, 16, new);
        }
    }
}

/// An internal EXTI input changed to `level`.
fn exti_level(st: &StHub, sys: &System, line: u8, level: bool) {
    let sel = {
        let e = st.exti.borrow();
        if level { e.rtsr } else { e.ftsr }
    };
    if sel & (1 << line) != 0 {
        st.exti_raise(sys, line);
    }
}
