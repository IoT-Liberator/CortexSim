//! SPI2 register profile for the S50 Bosch IMU. The harness schedules PA15
//! separately. This models neither sensor fusion nor autonomous sampling.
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
    }));
    gpio.imu = Rc::downgrade(&sensor);
    let dev = sensor.clone();
    gpio.add_write_callback(Pin::new(1, 12), move |sys, high| {
        dev.borrow_mut().cs_changed(sys, !high);
    });
    sensor
}

fn imu(sys: &System) -> Rc<RefCell<Bosch>> {
    sys.imu.borrow().upgrade().expect("this board has no Bosch IMU")
}

/// Enable the external device for this board. A new board starts disconnected.
pub fn enable(sys: &System) {
    let sensor = imu(sys);
    let mut device = sensor.borrow_mut();
    device.enabled = true;
    device.regs[0] = 0xd1;
}

/// Latch one raw XYZ pair in the data registers and mark both streams ready.
/// Drive PA15 explicitly with gpio_set_input after this call to generate DRDY.
pub fn load_sample(sys: &System, gyro_xyz: [i16; 3], accel_xyz: [i16; 3]) {
    let sensor = imu(sys);
    let mut device = sensor.borrow_mut();
    for (dst, axis) in device.regs[0x0c..0x18]
        .chunks_exact_mut(2)
        .zip(gyro_xyz.into_iter().chain(accel_xyz))
    {
        dst.copy_from_slice(&axis.to_le_bytes());
    }
    device.regs[0x1b] = 0xc0;
}

pub fn stats(sys: &System) -> Stats {
    imu(sys).borrow().stats
}

impl Bosch {
    pub(super) fn selected(&self) -> bool {
        self.enabled && self.cs_low
    }

    fn exchange(&mut self, byte: u8) -> u8 {
        let Some(command) = self.command else {
            self.command = Some(byte);
            return 0;
        };
        let addr = usize::from(command & 0x7f);
        let direction = command & 0x80;
        self.command = Some(direction | (command.wrapping_add(1) & 0x7f));
        if direction == 0 {
            if addr != 0 {
                self.regs[addr] = byte;
            }
            return 0;
        }
        match addr {
            0 => self.stats.id_reads += 1,
            0x0c..=0x17 => self.stats.data_bytes += 1,
            0x1b => self.stats.status_reads += 1,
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

    fn write(&mut self, _: &System, _: (), byte: u8) {
        self.miso = self.exchange(byte);
    }

    fn read(&mut self, _: &System, _: ()) -> u8 {
        self.miso
    }
}

#[cfg(test)]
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
}
