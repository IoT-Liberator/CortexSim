//! Signals between models: the listen and emit mechanics.

use super::Context;
use std::cell::{Cell, RefCell};
use std::collections::VecDeque;

/// Shape of a signal change. A pulse is a rising and a falling edge at once.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Edge {
    Rise,
    Fall,
    Pulse,
}

impl Edge {
    pub fn rises(self) -> bool {
        self != Edge::Fall
    }
    pub fn falls(self) -> bool {
        self != Edge::Rise
    }
}

/// An event one model raises for others, beside the bus.
pub trait Signal: Copy {
    /// The interest bit a listener sets to receive it.
    fn bit(&self) -> u128;
}

/// Who listens to which events, and the events not yet delivered. An event
/// nobody listens to costs one test and is dropped.
pub struct SignalQueue<E> {
    /// Interest of every listener (peripheral base address, bits) and the
    /// OR of all of them.
    listeners: RefCell<Vec<(u32, u128)>>,
    any: Cell<u128>,
    /// Counts changes of `any`.
    version: Cell<u32>,
    queue: RefCell<VecDeque<(u64, E)>>,
}

impl<E> Default for SignalQueue<E> {
    fn default() -> Self {
        SignalQueue { listeners: RefCell::default(), any: Cell::new(0), version: Cell::new(0), queue: RefCell::default() }
    }
}

impl<E: Signal> SignalQueue<E> {
    /// Set the events the peripheral at `base` listens to.
    pub fn listen(&self, base: u32, bits: u128) {
        let mut l = self.listeners.borrow_mut();
        match l.iter().position(|e| e.0 == base) {
            Some(i) if l[i].1 == bits => return,
            Some(i) => l[i].1 = bits,
            None if bits == 0 => return,
            None => l.push((base, bits)),
        }
        self.any.set(l.iter().fold(0, |a, e| a | e.1));
        self.version.set(self.version.get().wrapping_add(1));
    }

    pub fn version(&self) -> u32 {
        self.version.get()
    }

    #[inline]
    pub fn wanted(&self, bits: u128) -> bool {
        self.any.get() & bits != 0
    }

    pub fn emit(&self, ctx: &(impl Context + ?Sized), cycle: u64, ev: E) {
        if self.wanted(ev.bit()) {
            self.queue.borrow_mut().push_back((cycle, ev));
            ctx.request_resched();
        }
    }

    pub fn pop(&self) -> Option<(u64, E)> {
        self.queue.borrow_mut().pop_front()
    }

    /// Drop everything queued: the models are stopped.
    pub fn discard(&self) {
        self.queue.borrow_mut().clear();
    }

    /// Listener `i` (base address, interest).
    pub fn listener(&self, i: usize) -> Option<(u32, u128)> {
        self.listeners.borrow().get(i).copied()
    }
}
