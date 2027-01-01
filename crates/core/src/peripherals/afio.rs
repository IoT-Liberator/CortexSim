use crate::system::System;
use super::Peripheral;

pub struct Afio {
    evcr: u32,
    mapr: u32,
    exticr: [u32; 4],
    mapr2: u32,
}

impl Afio {
    pub fn new(name: &str) -> Option<Box<dyn Peripheral>> {
        if name == "AFIO" {
            Some(Box::new(Self {
                evcr: 0, mapr: 0, exticr: [0; 4], mapr2: 0,
            }))
        } else {
            None
        }
    }

    /// Returns the MAPR register value.
    pub fn mapr_value(&self) -> u32 { self.mapr }

    /// SWJ_CFG debug-port mode (MAPR[26:24]): 000 full SWJ, 001 full SWJ
    /// without NJTRST, 010 JTAG-DP off + SW-DP on, 100 everything off.
    pub fn swj_cfg(&self) -> u32 { (self.mapr >> 24) & 7 }
}

impl Peripheral for Afio {
    fn swj_cfg(&self) -> u32 { self.swj_cfg() }
    fn remap_status(&self, name: &str) -> Option<u32> {
        let bits = match name {
            "SPI1" => (self.mapr >> 0) & 0x1,
            "I2C1" => (self.mapr >> 1) & 0x1,
            "USART1" => (self.mapr >> 2) & 0x1,
            "USART2" => (self.mapr >> 3) & 0x1,
            "TIM1" => (self.mapr >> 6) & 0x3,
            "TIM2" => (self.mapr >> 8) & 0x3,
            "TIM3" => (self.mapr >> 10) & 0x3,
            "TIM4" => (self.mapr >> 12) & 0x1,
            "CAN" | "CAN1" => (self.mapr >> 22) & 0x1,
            _ => return None,
        };
        Some(bits)
    }

    fn exti_port(&self, line: u32) -> Option<char> {
        if line >= 16 { return None; }
        let idx = (line / 4) as usize;
        let shift = (line % 4) * 4;
        let port_code = (self.exticr[idx] >> shift) & 0x7;
        match port_code {
            0 => Some('A'), 1 => Some('B'), 2 => Some('C'),
            3 => Some('D'), 4 => Some('E'),
            _ => None,
        }
    }

    fn read(&mut self, _sys: &System, offset: u32) -> u32 {
        match offset {
            0x00 => self.evcr,
            0x04 => self.mapr,
            0x08..=0x14 => {
                let i = ((offset - 0x08) / 4) as usize;
                self.exticr.get(i).copied().unwrap_or(0)
            }
            0x1C => self.mapr2,
            _ => 0,
        }
    }

    fn write(&mut self, _sys: &System, offset: u32, value: u32) {
        match offset {
            0x00 => self.evcr = value & 0xFF,
            0x04 => {
                // SWJ_CFG is write-only. A read/modify/write of unrelated
                // remap bits can present a reserved debug encoding. Keep
                // the last valid mux in that case, still applying the remap.
                const SWJ: u32 = 7 << 24;
                self.mapr = match (value >> 24) & 7 {
                    0 | 1 | 2 | 4 => value,
                    _ => (value & !SWJ) | (self.mapr & SWJ),
                };
            }
            0x08..=0x14 => {
                let i = ((offset - 0x08) / 4) as usize;
                if let Some(r) = self.exticr.get_mut(i) { *r = value; }
            }
            0x1C => self.mapr2 = value & 0x07,
            _ => {}
        }
    }
}

#[cfg(all(test, feature = "stm32f1"))]
mod tests {
    use crate::test_util::with_sys;

    #[test]
    fn panel_jtag_release_survives_reserved_debug_bits_while_remapping() {
        with_sys(|sys| {
            const MAPR: u32 = 0x4001_0004;
            sys.p.write(sys, 0x4002_1018, 4, 9); // GPIOB and AFIO
            sys.p.write(sys, MAPR, 4, 2 << 24);
            sys.p.write(sys, MAPR, 4, (7 << 24) | (3 << 8));
            assert_eq!(sys.p.afio_swj_cfg(), 2);
            assert_eq!(sys.p.tim_chan_pin(2, 1), 0x13);
            let crl = 0x4001_0c00;
            let v = sys.p.read(sys, crl, 4);
            sys.p.write(sys, crl, 4, (v & !0xf000) | 0xb000);
            assert_eq!(sys.p.read(sys, crl, 4) & 0xf000, 0xb000);
            sys.p.write(sys, MAPR, 4, 0);
            assert_eq!(sys.p.afio_swj_cfg(), 0);
        });
    }

    #[test]
    fn panel_full_and_partial_tim2_remaps_keep_different_pads() {
        with_sys(|sys| {
            for (code, expected) in [
                [0x00, 0x01, 0x02, 0x03], [0x0f, 0x13, 0x02, 0x03],
                [0x00, 0x01, 0x1a, 0x1b], [0x0f, 0x13, 0x1a, 0x1b],
            ].into_iter().enumerate() {
                sys.p.write(sys, 0x4001_0004, 4, (code as u32) << 8);
                assert_eq!([0, 1, 2, 3].map(|i| sys.p.tim_chan_pin(2, i)), expected);
            }
        });
    }
}
