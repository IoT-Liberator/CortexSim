use crate::{system::System, ext_devices::{ExtDevice, SpiDeviceEntry, ExtDevices}};
use super::Peripheral;
use crate::peripherals::gpio::{Pin, GpioPorts};
use std::{rc::Rc, cell::RefCell};

#[derive(Default)]
pub struct Spi {
    pub name: String,
    pub cr1: u32,
    pub cr2: u32,
    pub srm: u32,
    pub crcpr: u32,
    pub rxcrcr: u32,
    pub txcrcr: u32,
    pub rx_buffer: u32,
    pub txe: bool,
    pub rxne: bool,
    /// CRC error latch (SR bit 4): set on CRCNEXT-phase mismatch, cleared
    /// on the next DR read (documented choice; HW says "cleared by SW").
    pub crcerr: bool,
    pub i2s_sr_toggle: bool,
    pub i2scfgr: u32,
    pub i2spr: u32,
    wave_counter: u16,
    devices: Vec<SpiDeviceEntry>,
    bosch: Option<Rc<RefCell<super::bosch::Bosch>>>,
    /// DMA channel: 0=none, 2/3=SPI1_RX/TX, 4/5=SPI2_RX/TX
    dma_channel_tx: u8,
    dma_channel_rx: u8,
    /// Last driven NSS-output level (master, SSOE). Idle high; only
    /// transitions emit pin events.
    nss_level: bool,
    /// RX byte not yet taken from the MISO queue at DR-write time (JS
    /// host answers per-byte after the batch break). Resolved at the
    /// guest's DR read: queued host byte wins over the stale latch.
    rx_inject_pending: bool,
}

impl Spi {
    pub fn new(name: &str, ext_devices: &ExtDevices, gpio: &mut GpioPorts) -> Option<Box<dyn Peripheral>> {
        if name.starts_with("SPI") {
            let mut devices = ext_devices.find_serial_devices(name);
            if devices.is_empty() {
                if let Some(d) = ext_devices.find_serial_device(name) {
                    let n = d.borrow_mut().connect_peripheral(name);
                    devices.push(SpiDeviceEntry { cs: None, device: d, name: n.clone() });
                }
            } else {
                for d in &mut devices {
                    d.name = d.device.borrow_mut().connect_peripheral(&d.name);
                }
            }
            for d in &devices {
                if let Some((port, pin)) = d.cs {
                    let dev = d.device.clone();
                    gpio.add_write_callback(Pin::new(port, pin), move |sys, v| {
                        dev.borrow_mut().cs_changed(sys, !v);
                    });
                }
            }
            Some(Box::new(Self {
                name: name.to_string(),
                devices,
                bosch: (name == "SPI2").then(|| super::bosch::attach(gpio)),
                txe: true,
                // DMA channels: 1-7 = DMA1, 8-12 = DMA2 (offset by 8)
                dma_channel_tx: match name {
                    "SPI1" => 3, "SPI2" => 5,
                    "SPI3" => 10, // DMA2 ch2
                    _ => 0
                },
                dma_channel_rx: match name {
                    "SPI1" => 2, "SPI2" => 4,
                    "SPI3" => 11, // DMA2 ch3
                    _ => 0
                },
                nss_level: true, // NSS output idles high
                ..Default::default()
            }))
        } else { None }
    }

    pub fn is_16bits(&self) -> bool { self.cr1 & (1 << 11) != 0 }

    fn crc_enabled(&self) -> bool { self.cr1 & (1 << 13) != 0 }
    fn crc_next(&self) -> bool { self.cr1 & (1 << 12) != 0 }

    fn spi_channel(&self) -> u8 {
        self.name.trim_start_matches("SPI").parse::<u8>().unwrap_or(0)
    }
    /// TI frame format (SPI_CR2 FRF, bit 4): NSS pulses once per frame and
    /// CPOL/CPHA are don't-care. Transfers complete synchronously with no
    /// edge surface, so the shifted bit content is identical to Motorola
    /// mode — decoded here so the mode is explicit and pinned by test.
    fn is_ti_mode(&self) -> bool { self.cr2 & (1 << 4) != 0 }
    fn is_i2s(&self) -> bool { self.i2scfgr & 1 != 0 } // I2SMOD

    /// Default NSS-output pin (master, SSOE): SPI1→PA4, SPI2→PB12,
    /// SPI3→PA15. (SPI3 AFIO-remapped NSS on PA4 is not tracked.)
    fn nss_pin(&self) -> Option<(u8, u8)> {
        match self.name.as_str() {
            "SPI1" => Some((0, 4)),
            "SPI2" => Some((1, 12)),
            "SPI3" => Some((0, 15)),
            _ => None,
        }
    }

    /// NSS hardware output (CR2 SSOE, bit 2): driven low while the
    /// peripheral is enabled, released high otherwise. Only transitions
    /// emit pin events. Slave-mode NSS input (SSI/MODF, multimaster only)
    /// is not modeled.
    fn update_nss(&mut self, sys: &System) {
        let want_high = !((self.cr2 & (1 << 2)) != 0 && (self.cr1 & (1 << 6)) != 0);
        if want_high == self.nss_level {
            return;
        }
        self.nss_level = want_high;
        if let Some((port, pin)) = self.nss_pin() {
            sys.p.gpio.borrow_mut().write_port(sys, port, pin, want_high, true);
            sys.p.gpio_exti_trigger(sys, port, pin, want_high);
        }
    }

    fn active_device(&self, sys: &System) -> Option<Rc<RefCell<dyn ExtDevice<(), u8>>>> {
        if let Some(sensor) = &self.bosch {
            if sensor.borrow().selected() {
                return Some(sensor.clone());
            }
        }
        let mut gpio = sys.p.gpio.borrow_mut();
        for d in &self.devices {
            let selected = match d.cs {
                Some((port, pin)) => !gpio.read_pin_effective(sys, port, pin),
                None => true,
            };
            if selected { return Some(d.device.clone()); }
        }
        self.devices.first().map(|d| d.device.clone())
    }

    fn generate_i2s_audio(&mut self) -> u32 {
        let idx = self.wave_counter;
        self.wave_counter = self.wave_counter.wrapping_add(1);
        let phase = idx & 0xFF;
        let sample = if phase < 128 { phase } else { 255 - phase };
        let sample_16 = ((sample as u32) << 7) | (sample as u32);
        if idx & 1 != 0 { sample_16 } else { sample_16 ^ 0x8000 }
    }

    fn status(&self) -> u32 {
        (u32::from(self.txe) << 1) | u32::from(self.rxne) | (u32::from(self.crcerr) << 4)
    }

    fn fire_interrupts(&mut self, sys: &System) {
        if self.name.starts_with("SPI") && !self.is_i2s() {
            let irq = match self.name.as_str() {
                "SPI1" | "SPI4" => Some(35),
                "SPI2" | "SPI5" => Some(36),
                "SPI3" | "SPI6" => Some(51),
                _ => None,
            };
            if let Some(irq) = irq {
                let txeie = (self.cr2 >> 1) & 1;
                let rxneie = self.cr2 & 1;
                if (txeie != 0 && self.txe) || (rxneie != 0 && self.rxne) {
                    sys.p.nvic.borrow_mut().set_intr_pending(irq);
                }
            }
        }
    }
}

/// STM32 SPI CRC update, MSB-first, no reflection: 8-bit frames use
/// poly[7:0] with init 0xFF, 16-bit frames poly[15:0] with init 0xFFFF
/// (CRCPR reset 0x0007). Returns the updated running value (masked).
fn spi_crc_update(mut crc: u32, bytes: &[u8], poly: u32, bits: u32) -> u32 {
    let mask = if bits >= 32 { 0xFFFF_FFFF } else { (1u32 << bits) - 1 };
    for &b in bytes {
        for i in (0..8).rev() {
            let bit = (b as u32 >> i) & 1;
            let msb = (crc >> (bits - 1)) & 1;
            crc = ((crc << 1) ^ if msb ^ bit != 0 { poly } else { 0 }) & mask;
        }
    }
    crc & mask
}

impl Peripheral for Spi {
    fn peek(&self, offset: u32) -> Option<u32> {
        match offset {
            0 => Some(self.cr1),
            4 => Some(self.cr2),
            8 if !self.is_i2s() => Some(self.status()),
            _ => None,
        }
    }

    fn periph_remap(&self, sys: &System) -> Option<u32> {
        sys.p.afio_remap_status(&self.name)
    }

    fn read(&mut self, sys: &System, offset: u32) -> u32 {
        match offset {
            0x0000 => self.cr1,
            0x0004 => self.cr2,
            0x0008 => {
                if self.is_i2s() {
                    self.i2s_sr_toggle = !self.i2s_sr_toggle;
                    if self.i2s_sr_toggle { 0b11 } else { 0 }
                } else {
                    let sr = self.status();
                    self.fire_interrupts(sys);
                    sr
                }
            }
            0x000C => {
                if self.is_i2s() {
                    self.generate_i2s_audio()
                } else {
                    // Late-inject wins: a host response injected after
                    // the DR write (batch break) replaces the stale latch.
                    if self.rx_inject_pending {
                        self.rx_inject_pending = false;
                        if let Some(b) = sys.spi_take_miso(self.spi_channel()) {
                            self.rx_buffer = b as u32;
                        }
                    }
                    let v = self.rx_buffer;
                    self.rx_buffer = 0;
                    self.rxne = false;
                    self.crcerr = false; // CRCERR clears on DR read
                    v
                }
            }
             0x0010 => self.crcpr,
             0x0014 => self.rxcrcr,
             0x0018 => self.txcrcr,
             0x001C => self.i2scfgr,
             0x0020 => self.i2spr,
            _ => 0
        }
    }

    fn write(&mut self, sys: &System, offset: u32, value: u32) {
        match offset {
            0x0000 => {
                // CRCEN 0->1 resets both calculators to all-ones.
                if value & (1 << 13) != 0 && self.cr1 & (1 << 13) == 0 {
                    self.txcrcr = 0xFFFF;
                    self.rxcrcr = 0xFFFF;
                    self.crcerr = false;
                }
                self.cr1 = value;
                self.update_nss(sys);
            }
            0x0004 => {
                self.cr2 = value;
                self.update_nss(sys);
                self.fire_interrupts(sys);
            }
            0x000C => {
                if self.is_i2s() {
                    self.rx_buffer = self.generate_i2s_audio();
                } else {
                    self.txe = false;
                    let channel = self.spi_channel();
                    let stamp = sys.effective_instruction_count();
                    // A selected on-board Bosch owns MISO synchronously. A previous
                    // host injection on SPI2 must not override its response at
                    // DR read time, or the trace would disagree with the guest.
                    let onboard = self.bosch.as_ref().is_some_and(|imu| imu.borrow().selected());
                    // JS-hosted slave: discard stale queued responses
                    // (writes the guest never read — hardware overwrites
                    // RXBUF unread) and break the batch so the facade
                    // drains this transfer, the host exchange computes
                    // THIS byte's response, and it lands before the
                    // guest's DR read (resolved above). Breaking only
                    // on an empty queue lost the current response
                    // behind stale FFs accumulated during TX-only
                    // phases (SD CMD24 status byte read as 0xFF).
                    // 8-bit only (16-bit keeps the legacy latch path);
                    // channels never served by a host never break.
                    let inject_pending = !onboard && !self.is_16bits() && sys.spi_virtual_served(channel);
                    if inject_pending {
                        sys.spi_clear_miso(channel);
                        sys.request_i2c_start_break();
                    }
                    self.rx_inject_pending = inject_pending;
                    let device = self.active_device(sys);
                    // TI mode changes only NSS phasing (no edge surface
                    // here); the data path below is shared with Motorola
                    // mode by construction, CPOL/CPHA unread in both.
                    let _ti_frame = self.is_ti_mode();
                    let crc_phase = self.crc_enabled() && self.crc_next();
                    // In a CRCNEXT phase the shifter clocks out TXCRC
                    // instead of data (per DFF width, MSB first).
                    let tx_word = if crc_phase {
                        if self.is_16bits() { self.txcrcr & 0xFFFF } else { self.txcrcr & 0xFF }
                    } else {
                        value
                    };
                    if let Some(ref d) = device {
                        let mut d = d.borrow_mut();
                        let mut exchange = |byte: u8| {
                            d.write(sys, (), byte);
                            if onboard {
                                d.read(sys, ())
                            } else {
                                sys.spi_take_miso(channel).unwrap_or_else(|| d.read(sys, ()))
                            }
                        };
                        self.rx_buffer = if self.is_16bits() {
                            let [hi, lo] = (tx_word as u16).to_be_bytes();
                            u16::from_be_bytes([exchange(hi), exchange(lo)]) as u32
                        } else {
                            exchange(tx_word as u8) as u32
                        };
                    } else {
                        self.rx_buffer = if self.is_16bits() { 0xFFFF } else { 0xFF };
                    }
                    // CRC calculators (RM0008 §25.3.7): normal transfers
                    // feed TX then RX; the CRCNEXT transfer compares the
                    // received check word against RXCRC (no accumulate)
                    // and re-arms both calculators.
                    if self.crc_enabled() {
                        let bits = if self.is_16bits() { 16 } else { 8 };
                        let poly = self.crcpr & if self.is_16bits() { 0xFFFF } else { 0xFF };
                        if crc_phase {
                            let rxw = self.rx_buffer & if self.is_16bits() { 0xFFFF } else { 0xFF };
                            let expect = self.rxcrcr & if self.is_16bits() { 0xFFFF } else { 0xFF };
                            if rxw != expect {
                                self.crcerr = true;
                            }
                            self.txcrcr = 0xFFFF;
                            self.rxcrcr = 0xFFFF;
                        } else {
                            // 16-bit frames feed the whole word MSB-first.
                            if self.is_16bits() {
                                let txb = [(tx_word >> 8) as u8, tx_word as u8];
                                self.txcrcr = spi_crc_update(self.txcrcr, &txb, poly, bits);
                                let rxb = [(self.rx_buffer >> 8) as u8, self.rx_buffer as u8];
                                self.rxcrcr = spi_crc_update(self.rxcrcr, &rxb, poly, bits);
                            } else {
                                let txb = [tx_word as u8];
                                self.txcrcr = spi_crc_update(self.txcrcr, &txb, poly, bits);
                                let rxb = [self.rx_buffer as u8];
                                self.rxcrcr = spi_crc_update(self.rxcrcr, &rxb, poly, bits);
                            }
                        }
                    }
                    self.txe = true;
                    self.rxne = true;
                    // Fire DMA requests when TXDMAEN/RXDMAEN are set
                    if self.cr2 & (1 << 1) != 0 && self.dma_channel_tx != 0 {
                        sys.p.dma_request(sys, self.dma_channel_tx as u32);
                    }
                    if self.cr2 & 1 != 0 && self.dma_channel_rx != 0 {
                        sys.p.dma_request(sys, self.dma_channel_rx as u32);
                    }
                    // One record per DR write, including dummy bytes and repeated
                    // values. CRCNEXT transmits the CRC word, not the written value.
                    let wire_bytes = |word: u32| {
                        if self.is_16bits() { (word as u16).to_be_bytes().to_vec() }
                        else { vec![word as u8] }
                    };
                    sys.push_event(crate::system::VmEvent::SpiTransfer {
                        channel,
                        tx: wire_bytes(tx_word),
                        rx: wire_bytes(self.rx_buffer),
                        stamp,
                    });
                }
            }
             0x0010 => self.crcpr = value,
             0x0014 => self.rxcrcr = value,
             0x0018 => self.txcrcr = value,
             0x001C => self.i2scfgr = value & 0xFFF,
             0x0020 => self.i2spr = value & 0x3FF,
            _ => {}
        }
    }
}

#[cfg(all(test, feature = "stm32f1"))]
mod trace_tests {
    use crate::peripherals::bosch;
    use crate::system::{System, VmEvent};
    use crate::test_util::with_sys;

    const SPI2: u32 = 0x4000_3800;
    const PB: u32 = 0x4001_0C00;

    fn select(sys: &System, cr1: u32) {
        bosch::enable(sys);
        sys.p.write(sys, PB + 4, 4, 0x4443_4444);
        sys.p.write(sys, PB + 0x10, 4, 1 << 12);
        sys.p.write(sys, SPI2, 2, cr1);
        sys.p.write(sys, PB + 0x14, 4, 1 << 12);
    }

    fn trace(sys: &System) -> Vec<(u8, Vec<u8>, Vec<u8>, u64)> {
        sys.take_events().into_iter().filter_map(|event| match event {
            VmEvent::SpiTransfer { channel, tx, rx, stamp } => Some((channel, tx, rx, stamp)),
            _ => None,
        }).collect()
    }

    #[test]
    fn inspector_does_not_trigger_irq_or_consume_bosch_response() {
        let _held = crate::test_util::lock();
        crate::init();
        let sys = crate::sys();
        select(sys, 0x0344 | (1 << 11));
        sys.p.write(sys, SPI2 + 4, 2, 1);
        sys.p.write(sys, SPI2 + 12, 2, 0x8000);
        sys.p.nvic.borrow_mut().clear_pending(36);
        for _ in 0..3 {
            assert_eq!(crate::periph_peek(SPI2), Some(0x0B44));
            assert_eq!(crate::periph_peek(SPI2 + 4), Some(1));
            assert_eq!(crate::periph_peek(SPI2 + 8).unwrap() & 1, 1);
            assert_eq!(crate::periph_peek(SPI2 + 12), None);
            assert!(!sys.p.nvic.borrow().is_pending(36));
        }
        assert_eq!(sys.p.read(sys, SPI2 + 12, 2), 0x00D1);
        assert_eq!(trace(sys).len(), 1);
    }

    #[test]
    fn spi2_bosch_burst_keeps_all_dummy_bytes_miso_and_sub_batch_time() {
        with_sys(|sys| {
            select(sys, 0x0344);
            bosch::load_sample(sys, [0x1234, -2, 0], [0x5678, -4, 5]);
            let tx = [0x8C, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
            let rx = [0, 0x34, 0x12, 0xFE, 0xFF, 0, 0, 0x78, 0x56, 0xFC, 0xFF, 5, 0];
            let base = sys.instruction_count();
            let mut observed = Vec::new();
            for (i, &byte) in tx.iter().enumerate() {
                sys.batch_progress_store(3 + 5 * i as u32);
                sys.p.write(sys, SPI2 + 12, 2, byte as u32);
                observed.push(sys.p.read(sys, SPI2 + 12, 2) as u8);
            }
            sys.batch_progress_store(0);
            assert_eq!(observed, rx);
            let records = trace(sys);
            assert_eq!(records.len(), tx.len());
            for (i, record) in records.into_iter().enumerate() {
                assert_eq!(record, (2, vec![tx[i]], vec![rx[i]], base + 3 + 5 * i as u64));
            }
            assert!(trace(sys).is_empty());
        });
    }

    #[test]
    fn spi2_selected_bosch_owns_miso_and_records_the_shifted_crc() {
        with_sys(|sys| {
            select(sys, 0x0344 | (1 << 11));
            sys.spi_inject_miso(2, &[0xA5, 0x55]);
            sys.p.write(sys, SPI2 + 12, 2, 0x8000);
            assert_eq!(sys.p.read(sys, SPI2 + 12, 2), 0x00D1);
            sys.p.write(sys, SPI2, 2, 0x0344 | (1 << 12) | (1 << 13));
            sys.p.write(sys, SPI2 + 12, 2, 0x42);
            let records = trace(sys);
            assert_eq!(records.len(), 2);
            assert_eq!(records[0].1, [0x80, 0]);
            assert_eq!(records[0].2, [0, 0xD1]);
            assert_eq!(records[1].1, [0xFF]);
        });
    }
}
