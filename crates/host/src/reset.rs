//! What a board does when its firmware resets the chip.

/// What runs after a system reset, when the image holds the application
/// only and the loader that started it is not in it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AfterReset {
    /// The core stays halted with every peripheral at its reset value: how
    /// a loader looks from outside while it waits for an update.
    Halt,
    /// The application starts again from its vector table, as a loader does
    /// when there is no update to take.
    Boot,
}
