use super::Peripheral;
use crate::system::{System, VmEvent};

/// `S50_IWDG_DIAG=1` makes the watchdog record a snapshot when it expires.
fn diag_enabled() -> bool {
    std::env::var("S50_IWDG_DIAG").as_deref() == Ok("1")
}

// STM32F1 RM0008 §19, table 96. This is the nominal independent oscillator,
// not a measured frequency for a particular board.
const LSI_HZ: u64 = 40_000;

#[derive(Default)]
struct IwdgDiag {
    start_tick: Option<u64>,
    last_refresh: Option<u64>,
    refresh_count: u64,
}

pub struct Iwdg {
    kr: u32,
    pr: u32,
    rlr: u32,
    enabled: bool,
    remaining: u32,
    last_tick: u64,
    // Fractions of an LSI cycle have HCLK as their denominator. Keep the
    // prescaler remainder between batches, even across a CPU clock switch.
    hclk_hz: u64,
    phase: u64,
    updates: [u64; 2],
    diag: Option<IwdgDiag>,
}

impl Iwdg {
    pub fn new(name: &str) -> Option<Box<dyn Peripheral>> {
        if name != "IWDG" {
            return None;
        }
        Some(Box::new(Self {
            kr: 0,
            pr: 0,
            rlr: 0xfff,
            enabled: false,
            remaining: 4096,
            last_tick: 0,
            hclk_hz: 8_000_000,
            phase: 0,
            updates: [0; 2],
            diag: diag_enabled().then(IwdgDiag::default),
        }))
    }

    fn advance(&mut self, sys: &System) {
        let now = sys.effective_instruction_count();
        let delta = now.saturating_sub(self.last_tick);
        self.last_tick = now;
        let running = self.enabled || sys.p.flash_wdg_hw();
        if !running && self.updates == [0; 2] {
            return;
        }

        // The robot board advances on a fixed virtual timeline, including
        // STOP and its HSI wake-up. A CPU-only bench still counts HCLK cycles.
        let hz = u64::from(sys.p.board_hz.get().unwrap_or_else(|| sys.p.rcc_clocks().1));
        if self.hclk_hz != hz {
            self.phase = self.phase * hz / self.hclk_hz;
            for busy in &mut self.updates {
                *busy = *busy * hz / self.hclk_hz;
            }
            self.hclk_hz = hz;
        }
        let elapsed = delta * LSI_HZ;
        for busy in &mut self.updates {
            *busy = busy.saturating_sub(elapsed);
        }
        if !running || self.remaining == 0 {
            return;
        }
        if !self.enabled {
            // Hardware start credits the first running interval, even without KR writes.
            if let Some(diag) = &mut self.diag {
                diag.start_tick.get_or_insert(now.saturating_sub(delta));
            }
        }

        // PR codes 6 and 7 both divide by 256. An RLR of zero lasts one
        // full divided clock, and 0xfff lasts 4096 clocks.
        let period = hz * (4 << self.pr.min(6));
        let total = self.phase + elapsed;
        self.phase = total % period;
        let ticks = total / period;
        if ticks >= u64::from(self.remaining) {
            if let Some(diag) = &self.diag {
                sys.record_iwdg_expiry(|| {
                    let since_refresh = diag.last_refresh.map(|at| now.saturating_sub(at));
                    format!(
                        "tick={now} start_tick={:?} last_aaaa_tick={:?} aaaa_count={} \
                         since_aaaa_ticks={since_refresh:?} pr={} rlr={} enabled={} hw={} \
                         hclk_hz={hz} delta_ticks={delta} elapsed={elapsed} phase={} period={period} \
                         divided_ticks={ticks} remaining_before={} remaining=0",
                        diag.start_tick,
                        diag.last_refresh,
                        diag.refresh_count,
                        self.pr,
                        self.rlr,
                        self.enabled,
                        sys.p.flash_wdg_hw(),
                        self.phase,
                        self.remaining,
                    )
                });
            }
            self.remaining = 0;
            sys.push_event(VmEvent::WdogReset { which: 1 });
            sys.request_watchdog_reset();
        } else {
            self.remaining -= ticks as u32;
        }
    }
}

impl Peripheral for Iwdg {
    fn tick(&mut self, sys: &System) {
        self.advance(sys);
    }

    fn rebase_clock(&mut self, _sys: &System, now: u64) {
        self.last_tick = now;
    }

    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        self.advance(sys);
        match offset {
            0x04 => self.pr,
            0x08 => self.rlr,
            0x0c => u32::from(self.updates[0] != 0) | (u32::from(self.updates[1] != 0) << 1),
            _ => 0,
        }
    }

    fn write(&mut self, sys: &System, offset: u32, value: u32) {
        self.advance(sys);
        match offset {
            0x00 => {
                self.kr = value & 0xffff;
                if self.kr == 0xcccc || self.kr == 0xaaaa {
                    if let Some(diag) = &mut self.diag {
                        if self.kr == 0xcccc {
                            diag.start_tick.get_or_insert(self.last_tick);
                        } else {
                            diag.last_refresh = Some(self.last_tick);
                            diag.refresh_count = diag.refresh_count.saturating_add(1);
                        }
                    }
                    self.enabled |= self.kr == 0xcccc;
                    self.remaining = self.rlr + 1;
                    self.phase = 0;
                }
            }
            0x04 | 0x08 if self.kr == 0x5555 => {
                let index = usize::from(offset == 0x08);
                if index == 0 {
                    self.pr = value & 7;
                } else {
                    self.rlr = value & 0xfff;
                }
                // PVU/RVU are cleared by hardware. Model the documented
                // five-LSI-clock upper limit independently for each write.
                self.updates[index] = 5 * self.hclk_hz;
            }
            _ => {}
        }
    }
}

#[cfg(all(test, feature = "stm32f1"))]
mod tests {
    use crate::{periph_read, periph_write, step_batch, take_events, VmEvent};

    const KR: u32 = 0x4000_3000;
    const SR: u32 = KR + 0x0c;
    const RCC: u32 = 0x4002_1000;

    fn start(pr: u32, reload: u32) {
        crate::init();
        periph_write(RCC, 4, 0x0101_0083);
        periph_write(RCC + 4, 4, 0x001d_8402);
        periph_write(KR, 2, 0x5555);
        periph_write(KR + 4, 2, pr);
        periph_write(KR + 8, 2, reload);
        periph_write(KR, 2, 0xcccc);
    }

    #[test]
    fn nominal_72mhz_timeout_uses_reload_plus_one_and_preserves_phase() {
        let _held = crate::test_util::lock();
        start(0, 9); // 10 × 4 / 40 kHz = 1 ms
        for _ in 0..562 {
            assert_eq!(step_batch(128), 0);
        }
        assert_eq!(step_batch(63), 0);
        assert_eq!(step_batch(1), 1);
        assert!(matches!(take_events().as_slice(), [VmEvent::WdogReset { which: 1 }]));
    }

    #[test]
    fn refresh_extends_full_timeout_and_status_reads_do_not_clear_flags() {
        let _held = crate::test_util::lock();
        start(0, 0xfff);
        assert_eq!(periph_read(SR, 2), 3);
        assert_eq!(step_batch(8_999), 0);
        assert_eq!(periph_read(SR, 2), 3);
        assert_eq!(step_batch(1), 0);
        assert_eq!(periph_read(SR, 2), 0);
        const PERIOD: u32 = 29_491_200; // 409.6 ms
        assert_eq!(step_batch(PERIOD - 9_001), 0);
        periph_write(KR, 2, 0xaaaa);
        assert_eq!(step_batch(PERIOD - 1), 0);
        assert_eq!(step_batch(1), 1);
    }

    #[test]
    fn independent_clock_retains_partial_tick_across_pll_to_hsi() {
        let _held = crate::test_util::lock();
        start(7, 0); // 256 LSI cycles = 6.4 ms
        assert_eq!(step_batch(230_400), 0); // 3.2 ms at 72 MHz
        periph_write(RCC + 4, 4, 0);
        assert_eq!(step_batch(25_599), 0); // remaining 3.2 ms at 8 MHz
        assert_eq!(step_batch(1), 1);
    }
}
