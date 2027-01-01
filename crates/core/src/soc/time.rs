//! Virtual time over core cycles, and its conversion to clock domains.

/// A clock configuration, as the layer that owns the clock tree describes it.
pub trait ClockRates: Copy + PartialEq + std::fmt::Debug {
    /// Names one of its clock domains; `soc` only hands it back to `hz`.
    type Domain: Copy;
    /// Rate of the core clock, which drives the cycle count.
    fn core_hz(&self) -> u32;
    fn hz(&self, domain: Self::Domain) -> u32;
}

/// Clock lines beside the core clock.
pub const LINES: usize = 6;

/// One clock line of a chip; the layers above name them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Line(pub u8);

/// The rates of one clock configuration, in Hz.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Rates {
    /// The core clock, which drives the cycle count.
    pub core_hz: u32,
    /// By [`Line`].
    pub line_hz: [u32; LINES],
}

impl Rates {
    /// Everything at `hz`.
    pub const fn all(hz: u32) -> Rates {
        Rates { core_hz: hz, line_hz: [hz; LINES] }
    }
    pub fn hz(&self, line: impl Into<Line>) -> u32 {
        self.line_hz[usize::from(line.into().0)]
    }
}

impl ClockRates for Rates {
    type Domain = Line;
    fn core_hz(&self) -> u32 {
        self.core_hz
    }
    fn hz(&self, line: Line) -> u32 {
        Rates::hz(self, line)
    }
}

#[derive(Clone, Copy, Debug)]
struct Segment<C> {
    start_cycle: u64,
    /// Picoseconds elapsed at `start_cycle`.
    start_ps: u128,
    clocks: C,
}

/// Piecewise clock configuration over core cycles (one instruction per cycle
/// of the core clock). A configuration change opens a new segment at the cycle
/// it takes effect.
#[derive(Debug)]
pub struct ClockTree<C: ClockRates> {
    segs: Vec<Segment<C>>,
    /// Counts the changes, for models that cache times.
    version: u64,
}

impl<C: ClockRates> ClockTree<C> {
    pub fn new(reset: C) -> Self {
        Self { segs: vec![Segment { start_cycle: 0, start_ps: 0, clocks: reset }], version: 0 }
    }

    pub fn version(&self) -> u64 {
        self.version
    }

    pub fn current(&self) -> C {
        self.segs.last().unwrap().clocks
    }

    /// Change the configuration from `cycle` on.
    pub fn set(&mut self, cycle: u64, clocks: C) {
        let last = *self.segs.last().unwrap();
        if last.clocks == clocks {
            return;
        }
        self.version += 1;
        let ps = Self::ps_in(&last, cycle);
        if cycle <= last.start_cycle {
            let l = self.segs.last_mut().unwrap();
            l.clocks = clocks;
        } else {
            self.segs.push(Segment { start_cycle: cycle, start_ps: ps, clocks });
        }
    }

    fn ps_in(seg: &Segment<C>, cycle: u64) -> u128 {
        let dc = cycle.saturating_sub(seg.start_cycle) as u128;
        seg.start_ps + dc * 1_000_000_000_000u128 / seg.clocks.core_hz() as u128
    }

    fn seg_for(&self, cycle: u64) -> &Segment<C> {
        let i = self.segs.partition_point(|s| s.start_cycle <= cycle);
        &self.segs[i.saturating_sub(1)]
    }

    /// Virtual time in picoseconds at `cycle`.
    pub fn ps(&self, cycle: u64) -> u128 {
        Self::ps_in(self.seg_for(cycle), cycle)
    }

    /// Virtual time in nanoseconds at `cycle`.
    pub fn ns(&self, cycle: u64) -> u64 {
        (self.ps(cycle) / 1000) as u64
    }

    /// First cycle at or after which virtual time reaches `ps`.
    pub fn cycle_at_ps(&self, ps: u128) -> u64 {
        let i = self.segs.partition_point(|s| s.start_ps <= ps);
        let s = &self.segs[i.saturating_sub(1)];
        let d = ps - s.start_ps;
        let num = d * s.clocks.core_hz() as u128;
        let den = 1_000_000_000_000u128;
        s.start_cycle + ((num + den - 1) / den) as u64
    }

    /// Ticks of `domain` elapsed from cycle `from` to cycle `to` (`to` >=
    /// `from`), exact across segments (floor of the elapsed time).
    pub fn ticks_between(&self, d: impl Into<C::Domain>, from: u64, to: u64) -> u64 {
        let d = d.into();
        // Domain ticks are counted as floor(time * f), with time measured
        // from `from`; within one segment this is (to-from)*f/core_hz.
        let mut acc_num: u128 = 0; // sum of cycles*f over segments, /core_hz each
        let mut total: u64 = 0;
        let mut c = from;
        let i0 = self.segs.partition_point(|s| s.start_cycle <= from).saturating_sub(1);
        for (k, s) in self.segs.iter().enumerate().skip(i0) {
            let end = self.segs.get(k + 1).map(|n| n.start_cycle).unwrap_or(u64::MAX).min(to);
            if end <= c {
                continue;
            }
            let n = (end - c) as u128;
            let f = s.clocks.hz(d) as u128;
            let h = s.clocks.core_hz() as u128;
            acc_num += n * f;
            total += (acc_num / h) as u64;
            acc_num %= h;
            c = end;
            if c >= to {
                break;
            }
        }
        total
    }

    /// Smallest cycle `c >= from` with `ticks_between(d, from, c) >= ticks`,
    /// assuming the configuration current at `from` stays (events are
    /// rescheduled when the clock tree changes).
    pub fn cycles_for_ticks(&self, d: impl Into<C::Domain>, from: u64, ticks: u64) -> u64 {
        let d = d.into();
        let s = self.seg_for(from);
        let f = s.clocks.hz(d) as u128;
        let h = s.clocks.core_hz() as u128;
        if f == 0 {
            return u64::MAX;
        }
        let need = ticks as u128 * h;
        from + ((need + f - 1) / f) as u64
    }
}
