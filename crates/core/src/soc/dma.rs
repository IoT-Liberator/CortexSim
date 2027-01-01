//! One DMA transaction, as a controller asks the runner to do it.

/// One item to move: read `size` bytes at `src` (`src_periph`: through the
/// bus) and write them at `dst` (`dst_periph`: through the bus).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Beat {
    pub stream: u8,
    pub src: u32,
    pub dst: u32,
    pub src_size: u32,
    pub dst_size: u32,
    pub src_periph: bool,
    pub dst_periph: bool,
}

/// One bus access between a stream's FIFO and memory or a peripheral.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FifoOp {
    pub stream: u8,
    pub addr: u32,
    pub size: u32,
    /// Peripheral port (else memory port).
    pub periph: bool,
    /// Data for a write; None: a read into the FIFO.
    pub write: Option<u32>,
}

/// What a controller does next.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Step {
    Beat(Beat),
    Fifo(FifoOp),
}
