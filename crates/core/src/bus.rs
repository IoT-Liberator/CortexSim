//! Memory-mapped peripheral bus (rp2040js-style registry).
//!
//! Peripherals are registered with a `[start, end)` address range; accesses
//! are routed with a binary search over the (sorted) slot list. New
//! peripherals can be added at runtime with `Bus::register`.

use std::cell::{RefCell, Cell};


use crate::peripherals::{Peripheral, PeripheralSlot};

/// Sorted registry of peripheral slots with tick bookkeeping.
pub struct Bus {
    slots: Vec<PeripheralSlot<RefCell<Box<dyn Peripheral>>>>,
    tick_indices: Vec<usize>,
    /// One candidate per hashed KiB page. Every hit checks the current
    /// range, including after a registration reorders or replaces slots.
    page_index: [Cell<usize>; 256],
}

impl Default for Bus {
    fn default() -> Self {
        Self::new()
    }
}

impl Bus {
    pub fn new() -> Self {
        Bus {
            slots: Vec::new(),
            tick_indices: Vec::new(),
            page_index: [const { Cell::new(0) }; 256],
        }
    }

    /// Register a peripheral covering `[start, end)`. Re-registering an
    /// overlapping range replaces the old slot (rp2040js semantics: last
    /// registration wins), so custom peripherals can shadow built-ins.
    pub fn register(&mut self, start: u32, end: u32, tick: bool, p: Box<dyn Peripheral>) {
        if start >= end {
            crate::console_warn(&format!(
                "Bus::register ignored empty range 0x{:08x}-0x{:08x}", start, end));
            return;
        }
        let plain_write = p.plain_word_write();
        let slot = PeripheralSlot { start, end, tick, plain_write, unclocked: Cell::new(false), unclocked_at: Cell::new(0), peripheral: RefCell::new(p) };
        self.slots.retain(|s| s.end <= start || s.start >= end);
        self.slots.push(slot);
        self.slots.sort_by_key(|s| s.start);
        self.rebuild_tick_indices();
    }

    /// Builder-time overlap check (used by the board constructors).
    pub fn finish_assert_no_overlap(&self) {
        for w in self.slots.windows(2) {
            assert!(w[0].end <= w[1].start,
                "Overlap: 0x{:08x}-0x{:08x} vs 0x{:08x}-0x{:08x}",
                w[0].start, w[0].end, w[1].start, w[1].end);
        }
    }

    fn rebuild_tick_indices(&mut self) {
        self.tick_indices = self.slots.iter().enumerate()
            .filter(|(_, s)| s.tick)
            .map(|(i, _)| i)
            .collect();
    }

    /// A single last-hit cache thrashes between the DMA controllers,
    /// RCC and SCB on every peripheral tick. Their page indices differ.
    #[inline(always)]
    pub fn get(&self, addr: u32) -> Option<&PeripheralSlot<RefCell<Box<dyn Peripheral>>>> {
        let page = &self.page_index[((addr >> 10) & 255) as usize];
        if let Some(slot) = self.slots.get(page.get()) {
            if addr >= slot.start && addr < slot.end {
                return Some(slot);
            }
        }
        self.lookup(addr, page)
    }

    #[inline(never)]
    fn lookup(&self, addr: u32, page: &Cell<usize>) -> Option<&PeripheralSlot<RefCell<Box<dyn Peripheral>>>> {
        let index = self.slots.partition_point(|p| p.start <= addr).checked_sub(1)?;
        let slot = &self.slots[index];
        if addr >= slot.end {
            return None;
        }
        page.set(index);
        Some(slot)
    }

    pub fn iter(&self) -> impl Iterator<Item = &PeripheralSlot<RefCell<Box<dyn Peripheral>>>> {
        self.slots.iter()
    }

    pub fn slot_at(&self, idx: usize) -> &PeripheralSlot<RefCell<Box<dyn Peripheral>>> {
        &self.slots[idx]
    }

    pub fn tick_indices(&self) -> &[usize] {
        &self.tick_indices
    }

    pub fn len(&self) -> usize {
        self.slots.len()
    }

    pub fn is_empty(&self) -> bool {
        self.slots.is_empty()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::System;

    struct Dummy;
    impl Peripheral for Dummy {
        fn read(&mut self, _sys: &System, _offset: u32) -> u32 { 0 }
        fn write(&mut self, _sys: &System, _offset: u32, _value: u32) {}
    }

    fn bus_with(ranges: &[(u32, u32)]) -> Bus {
        let mut bus = Bus::new();
        for &(start, end) in ranges {
            bus.register(start, end, false, Box::new(Dummy));
        }
        bus
    }

    #[test]
    fn decodes_range_as_half_open() {
        // Two slots with a gap between them, mirroring GPIOD (ends 0x40011800)
        // and ADC1 (starts 0x40012400) in the hardcoded map.
        let bus = bus_with(&[(0x4001_1400, 0x4001_1800), (0x4001_2400, 0x4001_2800)]);

        assert_eq!(bus.get(0x4001_1400).map(|s| s.start), Some(0x4001_1400));
        assert_eq!(bus.get(0x4001_17FF).map(|s| s.start), Some(0x4001_1400));
        // `end` is exclusive: this address is in the gap, not in the first slot.
        assert!(bus.get(0x4001_1800).is_none());
        assert!(bus.get(0x4001_2000).is_none());
        assert_eq!(bus.get(0x4001_2400).map(|s| s.start), Some(0x4001_2400));
        assert!(bus.get(0x3FFF_FFFF).is_none());
    }

    #[test]
    fn adjacent_slots_do_not_bleed() {
        let bus = bus_with(&[(0x4000_0000, 0x4000_0400), (0x4000_0400, 0x4000_0800)]);
        assert_eq!(bus.get(0x4000_03FF).map(|s| s.start), Some(0x4000_0000));
        assert_eq!(bus.get(0x4000_0400).map(|s| s.start), Some(0x4000_0400));
    }

    #[test]
    fn page_collisions_and_replacements_preserve_exact_ranges() {
        let mut bus = bus_with(&[(0x1000, 0x1010), (0x1020, 0x1030), (0x41000, 0x41400)]);
        for addr in [0x1001, 0x1022, 0x41001, 0x1000] {
            let slot = bus.get(addr).unwrap();
            assert!(slot.start <= addr && addr < slot.end);
        }
        assert!(bus.get(0x1010).is_none());
        bus.register(0x0800, 0x0900, false, Box::new(Dummy));
        assert_eq!(bus.get(0x1001).unwrap().start, 0x1000);
        bus.register(0x1008, 0x1040, false, Box::new(Dummy));
        assert!(bus.get(0x1001).is_none());
        assert_eq!(bus.get(0x1022).unwrap().start, 0x1008);
    }

    #[test]
    fn last_registration_wins_on_overlap() {
        let mut bus = bus_with(&[(0x4000_0000, 0x4000_0400)]);
        bus.register(0x4000_0200, 0x4000_0600, false, Box::new(Dummy));
        assert_eq!(bus.len(), 1);
        assert_eq!(bus.get(0x4000_0300).map(|s| s.start), Some(0x4000_0200));
        assert!(bus.get(0x4000_0100).is_none());
    }
}
