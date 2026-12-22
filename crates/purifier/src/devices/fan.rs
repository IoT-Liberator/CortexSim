//! Fan with its driver: commanded by the frequency of the clock waveform on
//! its PWM input (the AC-M6-B01 fan driver runs at a speed set by the clock
//! frequency, 50 % duty), answering with tach (FG) pulses, with a brake
//! input. The model sees the pins only, never the timer registers.
//!
//! Physics (all [`FanParams`], board parameters):
//! - steady FG rate = clock Hz x `fg_per_clock`; rotor speed in rpm =
//!   FG rate x 60 / `pulses_per_rev`;
//! - nothing moves for `start_delay_ms` after the clock starts;
//! - the FG rate follows its target with first-order lags: `tau_up_ms`
//!   while speeding up, `tau_coast_ms` when slowing with the brake
//!   released, `tau_brake_ms` with the brake applied (0: at once);
//! - a stalled rotor stands still and gives no pulses;
//! - each FG pulse is high for half its period (at most `max_pulse_us`).
//!
//! Observations follow the Renode FanModel of the firmware repository so
//! that the suites' checks translate one to one (ClockHz, RunEpisodes,
//! FgPulses, LastStart/LastStop, LongestRun, brake edges and order).

use super::{Device, Io};
use cortexsim_core::f4::{PinEvent, Wave, WaveEvent};
use std::collections::VecDeque;

const PS_PER_US: u64 = 1_000_000;
const PS_PER_MS: u64 = 1_000_000_000;

#[derive(Clone, Copy, Debug)]
pub struct FanParams {
    /// Steady FG pulses per clock period.
    pub fg_per_clock: f64,
    pub pulses_per_rev: u32,
    pub start_delay_ms: u32,
    pub tau_up_ms: f64,
    pub tau_coast_ms: f64,
    pub tau_brake_ms: f64,
    pub max_pulse_us: u64,
    /// Brake input: active level low (PC2 low = braking).
    pub brake_active_low: bool,
    /// Whether the brake input is connected (the brake firmware variant).
    pub brake_enabled: bool,
}

impl FanParams {
    /// The Renode FanModel placeholders of the firmware repository (FG one
    /// tenth of the clock, 100 ms before the first pulse, no inertia), for
    /// comparing scenarios with its suites.
    pub fn renode_sim() -> Self {
        FanParams {
            fg_per_clock: 0.1,
            pulses_per_rev: 15,
            start_delay_ms: 100,
            tau_up_ms: 0.0,
            tau_coast_ms: 0.0,
            tau_brake_ms: 0.0,
            max_pulse_us: 1000,
            brake_active_low: true,
            brake_enabled: false,
        }
    }
    /// The 3H fan as far as the bench knows it: FG rate equal to the clock
    /// (97 Hz clock, about 97 pulses/s), 15 pulses per revolution
    /// (4 rpm per clock Hz). Inertia and delays are PLACEHOLDERS, not
    /// measured.
    pub fn bench_3h() -> Self {
        FanParams {
            fg_per_clock: 1.0,
            pulses_per_rev: 15,
            start_delay_ms: 100,
            tau_up_ms: 600.0,
            tau_coast_ms: 2500.0,
            tau_brake_ms: 200.0,
            max_pulse_us: 1000,
            brake_active_low: true,
            brake_enabled: false,
        }
    }
}

pub struct Fan {
    pub params: FanParams,
    /// Clock input (port, pin) and FG output (port, pin); brake input.
    clock_pin: (u8, u8),
    fg_pin: (u8, u8),
    brake_pin: (u8, u8),
    // Inputs.
    pub stalled: bool,
    clock_hz: f64,
    // Rotor: FG rate (pulses/s), phase in pulses, time of the state.
    rate: f64,
    phase: f64,
    t_ps: u64,
    run_since_ps: Option<u64>,
    /// FG edges still to drive: (time, level).
    edges: VecDeque<(u64, bool)>,
    fg_level: bool,
    /// Rotor state at the last action, before pulses were computed ahead:
    /// (time, rate, phase). An input change rewinds to it.
    checkpoint: (u64, f64, f64),
    // Observations (microseconds of virtual time).
    pub run_episodes: u64,
    pub fg_pulses: u64,
    pub last_start_us: u64,
    pub last_stop_us: u64,
    pub longest_run_us: u64,
    pub brake_level: bool,
    pub brake_edges: u64,
    pub last_brake_assert_us: u64,
    pub last_brake_release_us: u64,
    pub brake_order_violations: u64,
    pub clock_changes: u64,
}

impl Fan {
    pub fn new(params: FanParams, clock_pin: (u8, u8), fg_pin: (u8, u8), brake_pin: (u8, u8)) -> Self {
        Fan {
            params,
            clock_pin,
            fg_pin,
            brake_pin,
            stalled: false,
            clock_hz: 0.0,
            rate: 0.0,
            phase: 0.0,
            t_ps: 0,
            run_since_ps: None,
            edges: VecDeque::new(),
            fg_level: false,
            checkpoint: (0, 0.0, 0.0),
            run_episodes: 0,
            fg_pulses: 0,
            last_start_us: 0,
            last_stop_us: 0,
            longest_run_us: 0,
            brake_level: false,
            brake_edges: 0,
            last_brake_assert_us: 0,
            last_brake_release_us: 0,
            brake_order_violations: 0,
            clock_changes: 0,
        }
    }

    /// The fan clock frequency as the Renode model reports it (integer Hz).
    pub fn clock_hz(&self) -> u32 {
        self.clock_hz.round() as u32
    }
    pub fn brake_asserted(&self) -> bool {
        self.brake_level != self.params.brake_active_low
    }
    /// Rotor speed now (rpm).
    pub fn rpm(&self) -> f64 {
        self.rate * 60.0 / self.params.pulses_per_rev as f64
    }
    /// FG pulse rate now (pulses/s).
    pub fn fg_rate(&self) -> f64 {
        self.rate
    }

    fn braking(&self) -> bool {
        self.params.brake_enabled && self.brake_asserted()
    }

    fn target(&self, t_ps: u64) -> f64 {
        if self.stalled || self.clock_hz == 0.0 {
            return 0.0;
        }
        match self.run_since_ps {
            Some(s) if t_ps >= s + self.params.start_delay_ms as u64 * PS_PER_MS => self.clock_hz * self.params.fg_per_clock,
            _ => 0.0,
        }
    }

    fn tau_ms(&self, target: f64) -> f64 {
        if target > self.rate {
            self.params.tau_up_ms
        } else if self.braking() {
            self.params.tau_brake_ms
        } else {
            self.params.tau_coast_ms
        }
    }

    /// Advance the rotor to `to_ps`, queueing the FG edges of the interval.
    fn advance(&mut self, to_ps: u64) {
        if self.rate == 0.0 && self.clock_hz == 0.0 && self.t_ps < to_ps {
            self.t_ps = to_ps;
            return;
        }
        while self.t_ps < to_ps {
            // Segments end at whole milliseconds and at the start-delay end.
            let mut end = (self.t_ps / PS_PER_MS + 1) * PS_PER_MS;
            if let Some(s) = self.run_since_ps {
                let d = s + self.params.start_delay_ms as u64 * PS_PER_MS;
                if d > self.t_ps && d < end {
                    end = d;
                }
            }
            let end = end.min(to_ps);
            let target = self.target(self.t_ps);
            if self.stalled {
                self.rate = 0.0;
            } else {
                let tau = self.tau_ms(target);
                if tau <= 0.0 {
                    self.rate = target;
                }
            }
            let dt = (end - self.t_ps) as f64 / 1e12;
            if self.rate > 0.0 {
                let mut next = self.phase.floor() + 1.0;
                while self.phase + self.rate * dt >= next {
                    let at = self.t_ps + ((next - self.phase) / self.rate * 1e12) as u64;
                    let half = ((0.5 / self.rate * 1e12) as u64).min(self.params.max_pulse_us * PS_PER_US).max(PS_PER_US);
                    self.edges.push_back((at, true));
                    self.edges.push_back((at + half, false));
                    next += 1.0;
                }
                self.phase += self.rate * dt;
                if self.phase > 1e9 {
                    self.phase -= self.phase.floor();
                }
            }
            // First-order approach to the target over the segment.
            let tau = self.tau_ms(target);
            if !self.stalled && tau > 0.0 {
                let k = (-(dt * 1000.0) / tau).exp();
                self.rate = target + (self.rate - target) * k;
                if target == 0.0 && self.rate < 0.05 {
                    self.rate = 0.0;
                }
            }
            self.t_ps = end;
        }
        // Edges come out of order when a long high time overlaps the next
        // pulse: keep them sorted.
        self.edges.make_contiguous().sort_by_key(|e| e.0);
    }

    /// Bring the rotor to `now_ps` exactly, dropping the pulses computed
    /// ahead of it with the old inputs.
    fn rewind_to(&mut self, now_ps: u64) {
        if self.t_ps > now_ps {
            let (t, rate, phase) = self.checkpoint;
            let keep_fall = if self.fg_level { self.edges.iter().find(|e| !e.1).copied() } else { None };
            self.edges.clear();
            self.t_ps = t.min(now_ps);
            self.rate = rate;
            self.phase = phase;
            self.advance(now_ps);
            // Only edges at or before now from the recomputation stand.
            self.edges.retain(|&(et, _)| et <= now_ps);
            if let Some(f) = keep_fall {
                if !self.edges.iter().any(|e| !e.1) {
                    self.edges.push_back(f);
                }
            }
            self.edges.make_contiguous().sort_by_key(|e| e.0);
        } else {
            self.advance(now_ps);
        }
    }

    fn set_clock(&mut self, now_ps: u64, hz: f64) {
        self.rewind_to(now_ps);
        let us = now_ps / PS_PER_US;
        if self.clock_hz == 0.0 && hz != 0.0 {
            self.run_episodes += 1;
            self.last_start_us = us;
            self.run_since_ps = Some(now_ps);
            if self.params.brake_enabled && self.brake_asserted() {
                self.brake_order_violations += 1;
            }
        } else if self.clock_hz != 0.0 && hz == 0.0 {
            self.last_stop_us = us;
            self.longest_run_us = self.longest_run_us.max(us - self.last_start_us);
            self.run_since_ps = None;
        } else if hz != 0.0 && hz != self.clock_hz && self.params.brake_enabled && self.brake_asserted() {
            self.brake_order_violations += 1;
        }
        if hz != self.clock_hz {
            self.clock_changes += 1;
        }
        self.clock_hz = hz;
    }

    /// Set or clear a blocked rotor at `now_ps`.
    pub fn set_stalled(&mut self, now_ps: u64, stalled: bool) {
        self.rewind_to(now_ps);
        self.stalled = stalled;
        if stalled {
            self.rate = 0.0;
        }
    }

    /// Inject `count` FG pulses 100 us apart from `now_ps` (noise).
    pub fn pulse_fg(&mut self, now_ps: u64, count: u32) {
        for i in 0..count as u64 {
            let at = now_ps + i * 100 * PS_PER_US + 1;
            self.edges.push_back((at, true));
            self.edges.push_back((at + 50 * PS_PER_US, false));
        }
        self.edges.make_contiguous().sort_by_key(|e| e.0);
    }
}

impl Device for Fan {
    fn wave(&mut self, io: &Io, e: &WaveEvent) {
        if (e.port, e.pin) != self.clock_pin {
            return;
        }
        // A steady level is no clock; a periodic one is, at its frequency.
        let hz = match e.wave {
            Wave::Periodic { .. } => e.wave.freq_hz(),
            Wave::Level(_) => 0.0,
        };
        self.set_clock(io.ps(e.cycle), hz);
    }

    fn pin(&mut self, io: &Io, e: &PinEvent) {
        if (e.port, e.pin) != self.brake_pin || e.level == self.brake_level {
            return;
        }
        let now = io.ps(e.cycle);
        self.rewind_to(now);
        self.brake_level = e.level;
        self.brake_edges += 1;
        let us = now / PS_PER_US;
        if self.brake_asserted() {
            self.last_brake_assert_us = us;
            if self.params.brake_enabled && self.clock_hz != 0.0 {
                self.brake_order_violations += 1;
            }
        } else {
            self.last_brake_release_us = us;
        }
    }

    fn next_ps(&self) -> Option<u64> {
        let edge = self.edges.front().map(|e| e.0);
        // While anything moves or is about to, act again where the pulses
        // computed ahead end.
        let moving = self.rate > 0.0 || self.clock_hz != 0.0;
        let step = moving.then_some(self.t_ps);
        match (edge, step) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (a, b) => a.or(b),
        }
    }

    fn act(&mut self, io: &Io, now_ps: u64) {
        while let Some(&(t, level)) = self.edges.front() {
            if t > now_ps {
                break;
            }
            self.edges.pop_front();
            if level != self.fg_level {
                self.fg_level = level;
                if level {
                    self.fg_pulses += 1;
                }
                io.drive(self.fg_pin.0, self.fg_pin.1, Some(level));
            }
        }
        if self.t_ps < now_ps {
            self.advance(now_ps);
        }
        if self.rate > 0.0 || self.clock_hz != 0.0 {
            if self.t_ps <= now_ps {
                // Compute ahead: 20 ms while the speed is steady, else 1 ms.
                self.checkpoint = (self.t_ps, self.rate, self.phase);
                let steady = self.rate == self.target(self.t_ps)
                    && self.run_since_ps.map_or(true, |s| self.t_ps >= s + self.params.start_delay_ms as u64 * PS_PER_MS);
                let ahead = if steady { 20 } else { 1 };
                let horizon = (now_ps / PS_PER_MS + ahead) * PS_PER_MS;
                self.advance(horizon);
            }
        } else {
            self.checkpoint = (self.t_ps, self.rate, self.phase);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(f: &mut Fan, until_ps: u64) -> Vec<(u64, bool)> {
        // Drive the model without a chip: act at each requested time.
        let mut out = vec![];
        loop {
            let Some(t) = f.next_ps() else { break };
            if t > until_ps {
                break;
            }
            let t = t.max(f.checkpoint.0);
            while let Some(&(et, l)) = f.edges.front() {
                if et > t {
                    break;
                }
                f.edges.pop_front();
                if l != f.fg_level {
                    f.fg_level = l;
                    if l {
                        f.fg_pulses += 1;
                    }
                    out.push((et, l));
                }
            }
            if f.t_ps < t {
                f.advance(t);
            }
            if f.rate > 0.0 || f.clock_hz != 0.0 {
                if f.t_ps <= t {
                    f.checkpoint = (f.t_ps, f.rate, f.phase);
                    f.advance((t / PS_PER_MS + 1) * PS_PER_MS);
                }
            } else {
                f.checkpoint = (f.t_ps, f.rate, f.phase);
            }
        }
        // Settle the rotor at the end time.
        f.rewind_to(until_ps.max(f.checkpoint.0));
        f.checkpoint = (f.t_ps, f.rate, f.phase);
        out
    }

    fn fan(p: FanParams) -> Fan {
        Fan::new(p, (0, 1), (0, 0), (2, 2))
    }

    #[test]
    fn renode_profile_gives_a_tenth_of_the_clock_after_100_ms() {
        let mut f = fan(FanParams::renode_sim());
        f.set_clock(0, 1000.0);
        run(&mut f, 1100 * PS_PER_MS);
        // 100 pulses/s from 100 ms: 100 pulses in the next second.
        assert!((99..=101).contains(&f.fg_pulses), "{}", f.fg_pulses);
        assert_eq!(f.run_episodes, 1);
    }

    #[test]
    fn nothing_before_the_start_delay() {
        let mut f = fan(FanParams::renode_sim());
        f.set_clock(0, 1000.0);
        let e = run(&mut f, 99 * PS_PER_MS);
        assert!(e.is_empty());
    }

    #[test]
    fn stall_stops_pulses_and_clearing_it_resumes() {
        let mut f = fan(FanParams::renode_sim());
        f.set_clock(0, 1000.0);
        run(&mut f, 500 * PS_PER_MS);
        let n = f.fg_pulses;
        f.set_stalled(500 * PS_PER_MS, true);
        run(&mut f, 1500 * PS_PER_MS);
        assert!(f.fg_pulses <= n + 1);
        f.set_stalled(1500 * PS_PER_MS, false);
        run(&mut f, 2500 * PS_PER_MS);
        assert!(f.fg_pulses > n + 90);
    }

    #[test]
    fn inertia_spins_up_and_coasts() {
        let mut f = fan(FanParams::bench_3h());
        f.set_clock(0, 97.0);
        run(&mut f, 3000 * PS_PER_MS);
        assert!((f.fg_rate() - 97.0).abs() < 1.0, "rate {}", f.fg_rate());
        assert!((f.rpm() - 388.0).abs() < 5.0, "rpm {}", f.rpm());
        let n = f.fg_pulses;
        f.set_clock(3000 * PS_PER_MS, 0.0);
        assert_eq!(f.run_episodes, 1);
        run(&mut f, 4000 * PS_PER_MS);
        // Still coasting a second after the clock stopped.
        assert!(f.fg_pulses > n + 20, "{} -> {}", n, f.fg_pulses);
        assert!(f.fg_rate() > 5.0 && f.fg_rate() < 97.0);
        run(&mut f, 30_000 * PS_PER_MS);
        assert_eq!(f.fg_rate(), 0.0);
        assert_eq!(f.longest_run_us, 3_000_000);
    }

    #[test]
    fn brake_shortens_the_coast() {
        let mut p = FanParams::bench_3h();
        p.brake_enabled = true;
        let mut a = fan(p);
        let mut b = fan(p);
        for f in [&mut a, &mut b] {
            f.set_clock(0, 97.0);
            run(f, 3000 * PS_PER_MS);
            f.set_clock(3000 * PS_PER_MS, 0.0);
        }
        // a: brake released (PC2 high); b: asserted (low).
        a.brake_level = true;
        b.brake_level = false;
        run(&mut a, 3500 * PS_PER_MS);
        run(&mut b, 3500 * PS_PER_MS);
        assert!(b.fg_rate() < a.fg_rate() / 2.0, "{} vs {}", b.fg_rate(), a.fg_rate());
    }

    #[test]
    fn noise_pulses_are_counted() {
        let mut f = fan(FanParams::renode_sim());
        f.pulse_fg(0, 50);
        run(&mut f, 10 * PS_PER_MS);
        assert_eq!(f.fg_pulses, 50);
        assert_eq!(f.run_episodes, 0);
    }

    #[test]
    fn clock_change_while_running_is_one_episode() {
        let mut f = fan(FanParams::renode_sim());
        f.set_clock(0, 1000.0);
        f.set_clock(PS_PER_MS * 500, 2000.0);
        assert_eq!(f.run_episodes, 1);
        assert_eq!(f.clock_hz(), 2000);
    }
}
