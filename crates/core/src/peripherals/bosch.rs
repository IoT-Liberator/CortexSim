//! SPI2 BMI160 register, clock and sample state. Board physics supplies
//! observations at the configured rate. No fusion or calibration inference.
use super::gpio::{GpioPorts, Pin};
use crate::{ext_devices::ExtDevice, system::System};
use std::cell::RefCell;
use std::rc::Rc;

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Stats {
    pub id_reads: u64,
    pub status_reads: u64,
    /// Number of individual register reads in 0x0c..=0x17, not DRDY events.
    pub data_bytes: u64,
}

pub(crate) struct Bosch {
    enabled: bool,
    cs_low: bool,
    command: Option<u8>,
    regs: [u8; 128],
    miso: u8,
    stats: Stats,
    epoch: u64,
    modes: [u8; 2],
    ready_at: [u64; 2],
    sample_id: [u64; 2],
    shadow_id: [u64; 2],
    shadow: [u8; 15],
}

// The device lives in the board's SPI2. The board's system keeps a weak
// control handle for the harness, handed over through the GPIO ports that
// both the SPI constructor and the system builder can reach.
pub(super) fn attach(gpio: &mut GpioPorts) -> Rc<RefCell<Bosch>> {
    let sensor = Rc::new(RefCell::new(Bosch {
        enabled: false,
        cs_low: false,
        command: None,
        regs: [0; 128],
        miso: 0,
        stats: Stats::default(),
        epoch: 0,
        modes: [0; 2],
        ready_at: [0; 2],
        sample_id: [0; 2],
        shadow_id: [0; 2],
        shadow: [0; 15],
    }));
    gpio.imu = Rc::downgrade(&sensor);
    let dev = sensor.clone();
    gpio.add_write_callback(Pin::new(1, 12), move |sys, high| {
        dev.borrow_mut().cs_changed(sys, !high);
    });
    sensor
}

fn imu(sys: &System) -> Rc<RefCell<Bosch>> {
    sys.imu
        .borrow()
        .upgrade()
        .expect("this board has no Bosch IMU")
}

/// Enable the fitted BMI160, initially suspended. Each board owns its clock.
pub fn enable(sys: &System) {
    let sensor = imu(sys);
    let mut device = sensor.borrow_mut();
    device.enabled = true;
    device.reset(sys.effective_instruction_count());
}

pub fn disconnect(sys: &System) {
    let sensor = imu(sys);
    let mut device = sensor.borrow_mut();
    device.enabled = false;
    device.command = None;
    device.regs[STATUS] = 0;
    device.regs[INT_STATUS] = 0;
}

const GYR: u8 = 0x40;
const ACC: u8 = 0x80;
const STATUS: usize = 0x1b;
const INT_STATUS: usize = 0x1d;
const DRDY: u8 = 0x10;

fn hz(sys: &System) -> u64 {
    u64::from(sys.p.board_hz.get().unwrap_or(72_000_000))
}

/// GYR first, ACC second. A zero period is a suspended or invalid ODR.
/// The S50 supplies both sensor channels on the same board time grid.
#[derive(Clone, Copy, Default)]
pub struct Stream {
    periods: [u64; 2],
    pub starting: bool,
    pub period: Option<u64>,
    pub irq_high: Option<bool>,
    pub asserted: bool,
    pub nominal_ranges: bool,
}

impl Stream {
    fn due(self, n: u64) -> u8 {
        if self.starting {
            return 0;
        }
        let Some(fastest) = self.period else {
            return 0;
        };
        let mut due = 0;
        for (i, p) in self.periods.into_iter().enumerate() {
            if p != 0 && n % (p / fastest) == 0 {
                due |= [GYR, ACC][i];
            }
        }
        due
    }
}

pub fn stream(sys: &System) -> Stream {
    let sensor = imu(sys);
    let mut device = sensor.borrow_mut();
    device.settle(sys.effective_instruction_count());
    device.stream(hz(sys))
}

/// Direct, unscaled test input for isolated SPI/IRQ checks.
pub fn load_sample(sys: &System, gyro_xyz: [i16; 3], accel_xyz: [i16; 3]) {
    imu(sys).borrow_mut().latch(GYR | ACC, gyro_xyz, accel_xyz);
}

/// Update only the channels due at this sample. Retain the last words of
/// slower channels. The S50 transducer uses ±2000 °/s and ±2g full scale.
pub fn measure(
    sys: &System,
    index: u64,
    mut g: [i16; 3],
    mut a: [i16; 3],
) -> Option<([i16; 3], [i16; 3])> {
    let sensor = imu(sys);
    let mut device = sensor.borrow_mut();
    device.settle(sys.effective_instruction_count());
    let due = device.stream(hz(sys)).due(index);
    if due == 0 {
        return None;
    }
    let r = &device.regs;
    for i in 0..3 {
        if r[0x77] & 0x80 != 0 {
            let hi = (r[0x77] >> (2 * i)) & 3;
            let bits = i16::from_le_bytes([r[0x74 + i], hi]);
            g[i] = g[i].saturating_add((bits << 6) >> 6); // signed ten-bit, 0.061 °/s
        }
        if r[0x77] & 0x40 != 0 {
            let bias = r[0x71 + i] as i8;
            a[i] = a[i].saturating_add(i16::from(bias) * 64); // 1/256 g
        }
    }
    device.latch(due, g, a);
    let words = |base: usize| {
        std::array::from_fn(|i| {
            let p = base + 2 * i;
            i16::from_le_bytes([device.regs[p], device.regs[p + 1]])
        })
    };
    Some((words(0x0c), words(0x12)))
}

pub fn stats(sys: &System) -> Stats {
    imu(sys).borrow().stats
}

impl Bosch {
    pub(super) fn selected(&self) -> bool {
        self.enabled && self.cs_low
    }

    fn reset(&mut self, now: u64) {
        self.epoch = now;
        self.regs.fill(0);
        self.regs[0] = 0xd1; // BMI160 chip ID
        self.regs[0x40..=0x43].copy_from_slice(&[0x28, 3, 0x28, 0]);
        self.modes = [0; 2];
        self.ready_at = [0; 2];
    }

    fn settle(&mut self, now: u64) {
        for (i, shift) in [2, 4].into_iter().enumerate() {
            if now >= self.ready_at[i] {
                self.regs[3] = (self.regs[3] & !(3 << shift)) | (self.modes[i] << shift);
            }
        }
    }

    // BST-BMI160-DS000-09 §2.11, Table 24. Nominal PMU times, not measurements.
    fn command(&mut self, cmd: u8, now: u64, hz: u64) {
        let (i, mode, us) = match cmd {
            0x10 => (1, 0, 0),
            0x11 => (1, 1, 3200),
            0x12 if self.regs[0x40] & 0x80 != 0 => (1, 2, 3200),
            0x14 => (0, 0, 0),
            0x15 => (0, 1, 55_000),
            0x17 => (0, 3, 55_000),
            0xb6 => return self.reset(now),
            _ => return,
        };
        if mode == self.modes[i] {
            return;
        }
        self.modes[i] = mode;
        let boot = self.epoch + (hz * 300).div_ceil(1_000_000);
        self.ready_at[i] = if mode == 0 {
            now
        } else {
            now.max(boot) + (hz * us).div_ceil(1_000_000)
        };
        self.regs[STATUS] &= ![GYR, ACC][i];
        if self.regs[STATUS] & (ACC | GYR) == 0 {
            self.regs[INT_STATUS] &= !DRDY;
        }
        self.settle(now);
    }

    fn stream(&self, hz: u64) -> Stream {
        if !self.enabled {
            return Stream::default();
        }
        let r = &self.regs;
        let mut periods = [0; 2];
        let mut starting = false;
        for (i, reg) in [0x42, 0x40].into_iter().enumerate() {
            let code = r[reg] & 15;
            let valid = if i == 0 {
                (6..=13).contains(&code)
            } else {
                (1..=12).contains(&code)
            };
            if !valid || !matches!(self.modes[i], 1 | 2) {
                continue;
            }
            periods[i] = (hz * 256).div_ceil(100u64 << code);
            starting |= (r[3] >> (2 + 2 * i)) & 3 != self.modes[i];
        }
        // Both outputs have the same DRDY polarity/mapping on the S50.
        // Assume INT1 is wired to PA15. INT_LATCH excludes new-data events.
        let enabled = r[0x51] & DRDY != 0 && r[0x53] & 8 != 0 && r[0x56] & 0x80 != 0;
        Stream {
            period: periods.into_iter().filter(|p| *p > 0).min(),
            periods,
            starting,
            irq_high: enabled.then_some(r[0x53] & 2 != 0),
            asserted: r[INT_STATUS] & DRDY != 0,
            nominal_ranges: r[0x41] & 15 == 3 && r[0x43] & 7 == 0,
        }
    }

    fn latch(&mut self, due: u8, g: [i16; 3], a: [i16; 3]) {
        for (i, axes) in [g, a].into_iter().enumerate() {
            if due & [GYR, ACC][i] == 0 {
                continue;
            }
            self.sample_id[i] = self.sample_id[i].wrapping_add(1);
            let start = 0x0c + 6 * i;
            for (dst, axis) in self.regs[start..start + 6].chunks_exact_mut(2).zip(axes) {
                dst.copy_from_slice(&axis.to_le_bytes());
            }
        }
        self.regs[STATUS] |= due;
        if self.regs[0x51] & DRDY != 0 {
            self.regs[INT_STATUS] |= DRDY;
        }
    }

    fn exchange(&mut self, sys: &System, byte: u8) -> u8 {
        let now = sys.effective_instruction_count();
        self.settle(now);
        let Some(command) = self.command else {
            self.command = Some(byte);
            if byte & 0x80 != 0 {
                // Capture data and the 25.6 kHz counter together for a burst.
                let elapsed = u128::from(now.saturating_sub(self.epoch));
                let st = (elapsed * 25_600 / u128::from(hz(sys))) as u32;
                self.shadow[..12].copy_from_slice(&self.regs[0x0c..0x18]);
                self.shadow[12..].copy_from_slice(&st.to_le_bytes()[..3]);
                self.shadow_id = self.sample_id;
            }
            return 0;
        };
        let addr = usize::from(command & 0x7f);
        let direction = command & 0x80;
        self.command = Some(direction | (command.wrapping_add(1) & 0x7f));
        if direction == 0 {
            match addr {
                0x7e => self.command(byte, now, hz(sys)),
                0x40..=0x77 => {
                    self.regs[addr] = byte;
                    if addr == 0x51 && byte & DRDY == 0 {
                        self.regs[INT_STATUS] &= !DRDY;
                    }
                    // Without undersampling the accelerometer returns to normal.
                    if addr == 0x40 && byte & 0x80 == 0 && self.modes[1] == 2 {
                        self.modes[1] = 1;
                        self.settle(now);
                    }
                }
                _ => (),
            }
            return 0;
        }
        match addr {
            0 => self.stats.id_reads += 1,
            0x0c..=0x17 => {
                self.stats.data_bytes += 1;
                let i = usize::from(addr >= 0x12);
                if self.shadow_id[i] == self.sample_id[i] {
                    self.regs[STATUS] &= ![GYR, ACC][i];
                    self.regs[INT_STATUS] &= !DRDY;
                }
                return self.shadow[addr - 0x0c];
            }
            0x18..=0x1a => return self.shadow[addr - 0x0c],
            STATUS => self.stats.status_reads += 1,
            _ => {}
        }
        self.regs[addr]
    }
}

impl ExtDevice<(), u8> for Bosch {
    fn connect_peripheral(&mut self, name: &str) -> String {
        format!("{name} Bosch IMU")
    }

    fn cs_changed(&mut self, _: &System, selected: bool) {
        self.cs_low = selected;
        if !selected {
            self.command = None;
        }
    }

    fn write(&mut self, sys: &System, _: (), byte: u8) {
        self.miso = self.exchange(sys, byte);
    }

    fn read(&mut self, _: &System, _: ()) -> u8 {
        self.miso
    }
}

#[cfg(all(test, feature = "stm32f1"))]
mod tests {
    use super::*;
    use crate::test_util::with_sys;

    const GPIO_B: u32 = 0x4001_0c00;
    const DR: u32 = 0x4000_380c;
    const CS: u32 = 1 << 12;

    fn start(sys: &System) {
        sys.p.write(sys, GPIO_B + 4, 4, 0x4443_4444);
        sys.p.write(sys, GPIO_B + 0x10, 4, CS);
        sys.p.write(sys, DR - 12, 2, 0x0344);
    }

    fn transfer(sys: &System, byte: u8) -> u8 {
        sys.p.write(sys, DR, 2, byte as u32);
        sys.p.read(sys, DR, 2) as u8
    }

    fn transaction(sys: &System, tx: &[u8]) -> Vec<u8> {
        sys.p.write(sys, GPIO_B + 0x14, 4, CS);
        let rx = tx.iter().map(|&byte| transfer(sys, byte)).collect();
        sys.p.write(sys, GPIO_B + 0x10, 4, CS);
        rx
    }

    #[test]
    fn disabled_on_each_new_board_and_only_listens_with_pb12_low() {
        with_sys(|sys| {
            start(sys);
            assert_eq!(transaction(sys, &[0x80, 0]), [0xff, 0xff]);
            enable(sys);
            assert_eq!(transfer(sys, 0x80), 0xff);
            assert_eq!(transaction(sys, &[0x80, 0]), [0, 0xd1]);
            assert_eq!(stats(sys).id_reads, 1);
        });
        with_sys(|sys| {
            start(sys);
            assert_eq!(transaction(sys, &[0x80, 0]), [0xff, 0xff]);
            assert_eq!(stats(sys), Stats::default());
        });
    }

    #[test]
    fn consecutive_register_io_preserves_chip_id() {
        with_sys(|sys| {
            start(sys);
            enable(sys);
            transaction(sys, &[0, 0x99]);
            transaction(sys, &[0x40, 0x28, 0x04]);
            assert_eq!(transaction(sys, &[0x80, 0]), [0, 0xd1]);
            assert_eq!(transaction(sys, &[0xc0, 0, 0]), [0, 0x28, 0x04]);
        });
    }

    #[test]
    fn two_drdy_edges_and_two_complete_little_endian_bursts() {
        const EXTI: u32 = 0x4001_0400;
        const LINE: u32 = 1 << 15;
        with_sys(|sys| {
            start(sys);
            enable(sys);
            sys.p.write(sys, EXTI, 4, LINE);
            sys.p.write(sys, EXTI + 8, 4, LINE);
            for (index, (gx, ax)) in [(0x1234_u16, 0x5678_u16), (0xabcd, 0xdef0)]
                .into_iter()
                .enumerate()
            {
                load_sample(sys, [gx as i16, -2, 3], [ax as i16, -4, 5]);
                assert_eq!(stats(sys).data_bytes, index as u64 * 12);
                assert_eq!(sys.p.read(sys, EXTI + 0x14, 4) & LINE, 0);
                sys.p.gpio.borrow_mut().set_input_pin(sys, 0, 15, true);
                assert_eq!(sys.p.read(sys, EXTI + 0x14, 4) & LINE, LINE);
                assert_eq!(transaction(sys, &[0x9b, 0]), [0, 0xc0]);
                let mut tx = [0; 13];
                tx[0] = 0x8c;
                let [gl, gh] = gx.to_le_bytes();
                let [al, ah] = ax.to_le_bytes();
                assert_eq!(
                    transaction(sys, &tx),
                    [0, gl, gh, 0xfe, 0xff, 3, 0, al, ah, 0xfc, 0xff, 5, 0]
                );
                sys.p.gpio.borrow_mut().set_input_pin(sys, 0, 15, false);
                sys.p.write(sys, EXTI + 0x14, 4, LINE);
            }
            assert_eq!(stats(sys).status_reads, 2);
            assert_eq!(stats(sys).data_bytes, 24);
        });
    }

    #[test]
    fn sensor_power_up_requires_the_command_delay_and_reset_discards_settings() {
        with_sys(|sys| {
            start(sys);
            enable(sys);
            sys.p.board_clock(72_000_000);
            sys.advance_instruction_count(21_600); // initial 300 us
            assert_eq!(transaction(sys, &[0x83, 0])[1] & 0x3c, 0);
            transaction(sys, &[0x7e, 0x15]);
            sys.advance_instruction_count(3_959_999);
            assert_eq!(transaction(sys, &[0x83, 0])[1] & 12, 0);
            sys.advance_instruction_count(1);
            assert_eq!(transaction(sys, &[0x83, 0])[1] & 12, 4);
            transaction(sys, &[0x7e, 0x11]);
            sys.advance_instruction_count(230_399);
            assert_eq!(transaction(sys, &[0x83, 0])[1] & 0x30, 0);
            sys.advance_instruction_count(1);
            assert_eq!(transaction(sys, &[0x83, 0])[1] & 0x30, 16);
            transaction(sys, &[0x40, 0x29]);
            transaction(sys, &[0x7e, 0xb6]);
            sys.advance_instruction_count(21_600);
            assert_eq!(transaction(sys, &[0xc0, 0, 0, 0, 0]), [0, 0x28, 3, 0x28, 0]);
            assert_eq!(transaction(sys, &[0x83, 0])[1] & 0x3c, 0);
            assert_eq!(transaction(sys, &[0x80, 0])[1], 0xd1);
        });
    }

    #[test]
    fn data_reads_ack_each_stream_independently_and_preserve_stale_values() {
        with_sys(|sys| {
            start(sys);
            enable(sys);
            load_sample(sys, [230, 0, 0], [45, 0, 0]);
            assert_eq!(transaction(sys, &[0x9b, 0])[1], 0xc0);
            assert_eq!(transaction(sys, &[0x9b, 0])[1], 0xc0);
            assert_eq!(transaction(sys, &[0x8c, 0])[1], 230);
            assert_eq!(transaction(sys, &[0x9b, 0])[1], 0x80);
            assert_eq!(transaction(sys, &[0x92, 0])[1], 45);
            assert_eq!(transaction(sys, &[0x9b, 0])[1], 0);
            transaction(sys, &[0x0c, 0x55]);
            assert_eq!(transaction(sys, &[0x8c, 0])[1], 230);
        });
    }

    #[test]
    fn sensor_time_advances_even_when_suspended_and_wraps_at_24_bits() {
        with_sys(|sys| {
            start(sys);
            enable(sys);
            sys.p.board_clock(72_000_000);
            sys.advance_instruction_count(72_000_000);
            assert_eq!(transaction(sys, &[0x98, 0, 0, 0]), [0, 0, 100, 0]);
            sys.advance_instruction_count((1u64 << 24) * 2_812_500 / 1000);
            assert_eq!(transaction(sys, &[0x98, 0, 0, 0]), [0, 0, 100, 0]);
        });
    }
    fn powered(sys: &System) {
        start(sys);
        enable(sys);
        sys.p.board_clock(72_000_000);
        sys.advance_instruction_count(21_600);
        transaction(sys, &[0x7e, 0x11]);
        sys.advance_instruction_count(230_400);
        transaction(sys, &[0x7e, 0x15]);
        sys.advance_instruction_count(3_960_000);
    }

    #[test]
    fn data_ready_belongs_to_int_status_one_and_requires_enable() {
        with_sys(|sys| {
            powered(sys);
            measure(sys, 0, [0; 3], [0; 3]).unwrap();
            assert_eq!(transaction(sys, &[0x9c, 0, 0]), [0, 0, 0]);
            transaction(sys, &[0x51, 0x10]);
            measure(sys, 1, [0; 3], [0; 3]).unwrap();
            assert_eq!(transaction(sys, &[0x9c, 0, 0]), [0, 0, 0x10]);
            transaction(sys, &[0x51, 0]);
            assert_eq!(transaction(sys, &[0x9c, 0, 0]), [0, 0, 0]);
        });
    }

    #[test]
    fn odr_power_route_and_disconnection_control_conversion_and_pulses() {
        with_sys(|sys| {
            powered(sys);
            assert!(stream(sys).nominal_ranges);
            assert_eq!(stream(sys).period, Some(720_000));
            assert_eq!(stream(sys).irq_high, None);
            transaction(sys, &[0x51, 0x10]);
            transaction(sys, &[0x53, 0x0a]);
            transaction(sys, &[0x56, 0x80]);
            assert_eq!(stream(sys).irq_high, Some(true));
            transaction(sys, &[0x42, 0x29]); // 200 Hz gyro, 100 Hz accel
            assert_eq!(stream(sys).period, Some(360_000));
            assert_eq!(measure(sys, 0, [1; 3], [2; 3]), Some(([1; 3], [2; 3])));
            assert!(stream(sys).asserted);
            transaction(sys, &[0x8c, 0]);
            assert!(!stream(sys).asserted);
            transaction(sys, &[0x92, 0]);
            assert_eq!(measure(sys, 1, [3; 3], [4; 3]), Some(([3; 3], [2; 3])));
            assert_eq!(transaction(sys, &[0x9b, 0])[1], GYR);
            transaction(sys, &[0x7e, 0x14]);
            assert_eq!(stream(sys).period, Some(720_000));
            assert_eq!(measure(sys, 2, [5; 3], [6; 3]), Some(([3; 3], [6; 3])));
            transaction(sys, &[0x7e, 0x10]);
            assert_eq!(measure(sys, 3, [7; 3], [8; 3]), None);
            assert_eq!(transaction(sys, &[0x92, 0])[1], 6);
            disconnect(sys);
            assert_eq!(transaction(sys, &[0x80, 0]), [0xff, 0xff]);
            assert_eq!(measure(sys, 4, [9; 3], [9; 3]), None);
            assert_eq!(stream(sys).period, None);
        });
    }

    #[test]
    fn signed_offsets_are_independent_saturating_and_applied_before_latching() {
        with_sys(|sys| {
            powered(sys);
            transaction(sys, &[0x71, 1, 0xff, 2, 0xfe, 1, 2, 3]);
            let (g, a) = ([7, -6, 32_767], [2, -3, 32_767]);
            assert_eq!(measure(sys, 0, g, a), Some((g, a)));
            transaction(sys, &[0x77, 0xc3]);
            assert_eq!(
                measure(sys, 1, g, a),
                Some(([5, -5, 32_767], [66, -67, 32_767]))
            );
            assert_eq!(transaction(sys, &[0x8c, 0, 0]), [0, 5, 0]);
            assert_eq!(transaction(sys, &[0x92, 0, 0]), [0, 66, 0]);
        });
    }

    #[test]
    fn burst_is_coherent_when_a_sample_arrives_mid_transaction() {
        with_sys(|sys| {
            powered(sys);
            measure(sys, 0, [0x1234; 3], [0; 3]).unwrap();
            sys.p.write(sys, GPIO_B + 0x14, 4, CS);
            transfer(sys, 0x8c);
            assert_eq!(transfer(sys, 0), 0x34);
            measure(sys, 1, [0x5678; 3], [1; 3]).unwrap();
            assert_eq!(transfer(sys, 0), 0x12);
            sys.p.write(sys, GPIO_B + 0x10, 4, CS);
            assert_eq!(transaction(sys, &[0x9b, 0])[1], 0xc0);
            assert_eq!(transaction(sys, &[0x8c, 0, 0]), [0, 0x78, 0x56]);
        });
    }
}
