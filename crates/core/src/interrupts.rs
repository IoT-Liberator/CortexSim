use crate::system::WasmSystem;

/// Interrupt-dispatch policy state: the per-batch 64-IRQ budget shared by
/// every driver loop (cli.mjs, emulator.js, the native backend). SVC needs
/// no mirror anymore: the native core stacks_take/returns on the real stack
/// inline (there is no second CPU that can't do Cortex-M entry/return).
#[derive(Default)]
pub struct IntrDispatch {
    /// IRQs served so far this batch (reset by step/step_batch). Caps the
    /// dispatch loop at 64 per batch so one hot IRQ can't starve others.
    budget: u32,
}

impl IntrDispatch {
    pub fn reset_budget(&mut self) {
        self.budget = 0;
    }

    /// Return the next pending IRQ number, honoring the 64-IRQ-per-batch
    /// fairness cap (-255 when exhausted or nothing pending). The cap counts
    /// TAKES, not polls, so a hot-but-masked pending bit can't burn it.
    pub fn next(&mut self, sys: &WasmSystem) -> i32 {
        if self.budget >= 64 {
            return -255;
        }
        let irq = sys.p.nvic.borrow_mut()
            .get_next_pending_intr()
            .unwrap_or(-255);
        if irq > -100 {
            self.budget += 1;
        }
        irq
    }
}


#[cfg(all(test, feature = "stm32f1"))]
pub(crate) use crate::test_util::intr_next;
