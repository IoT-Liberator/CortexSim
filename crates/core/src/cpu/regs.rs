#[derive(Clone, Copy, Debug)]
pub struct Regs {
    pub r: [u32; 16],
    pub xpsr: u32,
    pub primask: u32,
    pub basepri: u32,
    pub control: u32,
    /// Banked stacks. `r[13]` always mirrors the CURRENT SP (MSP in handler
    /// mode; MSP or PSP per CONTROL.SPSEL in thread mode). FreeRTOS switches
    /// tasks by writing PSP via MRS/MSR while in handler mode.
    pub msp: u32,
    pub psp: u32,
    /// FPv4-SP register file S0-S31 (D0-D15 alias consecutive pairs).
    pub s: [u32; 32],
    /// Floating-point status and control register.
    pub fpscr: u32,
}

impl Regs {
    pub fn new(sp: u32, pc: u32) -> Self {
        let mut r = [0u32; 16];
        r[13] = sp;
        r[14] = 0xFFFFFFFD;
        r[15] = pc | 1;
        Self { r, xpsr: 0x01000000, primask: 0, basepri: 0, control: 0, msp: sp, psp: 0, s: [0; 32], fpscr: 0 }
    }
}

impl Regs {
    /// D register `n` (D0-D15 alias S(2n), S(2n+1)); FPv4-SP has no D16-D31.
    pub fn d_read(&self, n: usize) -> u64 {
        if n < 16 { (self.s[2 * n] as u64) | ((self.s[2 * n + 1] as u64) << 32) } else { 0 }
    }
    pub fn d_write(&mut self, n: usize, v: u64) {
        if n < 16 {
            self.s[2 * n] = v as u32;
            self.s[2 * n + 1] = (v >> 32) as u32;
        }
    }
}
