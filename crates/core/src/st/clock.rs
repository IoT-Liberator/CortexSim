//! The clock domains ST's parts count in, and their names.

use crate::soc::time::{Line, Rates};

/// Clock domains a model can count in.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Domain {
    Sysclk,
    Hclk,
    Pclk1,
    Pclk2,
    /// Timer kernel clock of APB1 (x2 when APB1 is divided).
    Tim1,
    /// Timer kernel clock of APB2.
    Tim2,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Clocks {
    pub sysclk: u32,
    pub hclk: u32,
    pub pclk1: u32,
    pub pclk2: u32,
    pub tim1: u32,
    pub tim2: u32,
}

impl Clocks {
    pub const HSI_16MHZ: Clocks = Clocks {
        sysclk: 16_000_000,
        hclk: 16_000_000,
        pclk1: 16_000_000,
        pclk2: 16_000_000,
        tim1: 16_000_000,
        tim2: 16_000_000,
    };
    pub fn hz(&self, d: Domain) -> u32 {
        match d {
            Domain::Sysclk => self.sysclk,
            Domain::Hclk => self.hclk,
            Domain::Pclk1 => self.pclk1,
            Domain::Pclk2 => self.pclk2,
            Domain::Tim1 => self.tim1,
            Domain::Tim2 => self.tim2,
        }
    }
}

impl From<Domain> for Line {
    fn from(d: Domain) -> Line {
        Line(d as u8)
    }
}

impl Clocks {
    /// As the clock tree keeps them: the core runs from HCLK, and the lines
    /// are in the order of [`Domain`].
    pub const fn rates(self) -> Rates {
        Rates { core_hz: self.hclk, line_hz: [self.sysclk, self.hclk, self.pclk1, self.pclk2, self.tim1, self.tim2] }
    }
}

impl From<Rates> for Clocks {
    fn from(r: Rates) -> Clocks {
        let [sysclk, hclk, pclk1, pclk2, tim1, tim2] = r.line_hz;
        Clocks { sysclk, hclk, pclk1, pclk2, tim1, tim2 }
    }
}

pub type ClockTree = crate::soc::time::ClockTree<Rates>;
