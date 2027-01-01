//! A programmable UART peer (an instrument): the consumer queues bytes, which
//! arrive on the chip's UART at the given baud rate; what the chip sends to
//! it is kept in [`UartPeer::received`].

use super::{Device, Io};
use std::collections::VecDeque;

pub struct UartPeer {
    pub uart: usize,
    pub uart_base: u32,
    pub baud: u32,
    tx: VecDeque<(u64, u8)>,
    line_free_ps: u64,
    pub received: Vec<u8>,
}

impl UartPeer {
    pub fn new(uart: usize, uart_base: u32, baud: u32) -> Self {
        UartPeer { uart, uart_base, baud, tx: VecDeque::new(), line_free_ps: 0, received: vec![] }
    }
    /// Queue bytes from `now_ps` on, one character time (8N1) apart. The
    /// receiver paces them; each is offered at the start of its character.
    pub fn send(&mut self, now_ps: u64, bytes: &[u8]) {
        let mut t = self.line_free_ps.max(now_ps);
        for &b in bytes {
            self.tx.push_back((t, b));
            t += 10_000_000_000_000 / u64::from(self.baud);
        }
        self.line_free_ps = t;
    }
}

impl Device for UartPeer {
    fn uart(&mut self, _io: &Io, index: usize, byte: u8, _cycle: u64) {
        if index == self.uart {
            self.received.push(byte);
        }
    }
    fn next_ps(&self) -> Option<u64> {
        self.tx.front().map(|b| b.0)
    }
    fn act(&mut self, io: &Io, now_ps: u64) {
        while self.tx.front().is_some_and(|b| b.0 <= now_ps) {
            let (_, b) = self.tx.pop_front().unwrap();
            io.uart_send(self.uart, self.uart_base, b);
        }
    }
}
