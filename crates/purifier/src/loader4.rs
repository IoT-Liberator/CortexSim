//! A stand-in for the loader of the Xiaomi 4 Pro (vb4), for tests of what
//! sends an MCU image to it. **It is not that loader**, whose content is not
//! known. What it takes for certain comes from the outside: the offer, the
//! block format and the length that an original ESP32 sends, and the mark that
//! an application leaves. The rest is a guess, taken from the 3H's loader, and
//! each guess is a field of [`Guess`], so that a test can run both sides.
//!
//! No I/O and no clock of its own: feed it the time and the received bytes. It
//! notes in [`Loader::complaints`] what a strict receiver could refuse, even if
//! it goes on.

/// First flash byte of the application.
pub const BASE: u32 = 0x0800_8000;
/// Page of the mark, below the application.
pub const MARK_PAGE: u32 = 0x0800_7800;
/// Payload, then one byte of sum and one of xor.
pub const PAYLOAD: usize = 0x3_77FC;
/// What a sender transfers: the file without its CRC-32.
pub const SENT: usize = PAYLOAD + 2;
/// Blocks of 128 bytes in a complete transfer.
pub const BLOCKS: usize = SENT.div_ceil(BLOCK);
const BLOCK: usize = 128;

const SOH: u8 = 0x01;
const EOT: u8 = 0x04;
const ACK: u8 = 0x06;
const NAK: u8 = 0x15;
const CAN: u8 = 0x18;

/// What only the loader itself could tell. The default follows the 3H.
#[derive(Clone, Debug)]
pub struct Guess {
    /// Polls before it gives up and starts a good application. None: for ever.
    pub polls: Option<u32>,
    /// Time from one poll to the next.
    pub poll_ms: u64,
    /// The application is erased before the first block is asked for. Otherwise
    /// each block erases the page it begins.
    pub erase_first: bool,
    /// How long erasing everything takes.
    pub erase_ms: u64,
    /// Requests with `C` before it asks for the 8-bit sum.
    pub crc_requests: u32,
    /// Longest wait for a byte.
    pub byte_ms: u64,
    /// Waits without a block before it gives a transfer up.
    pub block_waits: u32,
    /// A second transfer without a reset starts at the beginning again. The
    /// 3H's loader writes it behind the first one.
    pub rewinds: bool,
    /// The mark goes when a transfer starts. Otherwise when one is complete.
    pub mark_cleared_early: bool,
    /// It looks at sum and xor before it starts an application.
    pub checks_sum: bool,
}

impl Default for Guess {
    fn default() -> Self {
        Guess {
            polls: Some(100),
            poll_ms: 200,
            erase_first: true,
            erase_ms: 1500,
            crc_requests: 32,
            byte_ms: 500,
            block_waits: 32,
            rewinds: false,
            mark_cleared_early: false,
            checks_sum: true,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// Asks the host for something to do.
    Polling,
    /// Said that it is ready; the host's `ok` is due.
    Answered,
    Erasing,
    /// Asks for the first block.
    Asking,
    Receiving,
    /// The application runs.
    Started,
    /// Nothing to start and nobody to ask.
    Dead,
}

pub struct Loader {
    pub guess: Guess,
    pub state: State,
    /// From [`BASE`] on.
    pub flash: Vec<u8>,
    /// The application asked for an update.
    pub mark: bool,
    pub complaints: Vec<String>,
    /// Blocks written since power on.
    pub written: usize,
    rx: Vec<u8>,
    line: Vec<u8>,
    due: u64,
    count: u32,
    at: usize,
    expected: u8,
    first: bool,
    sum8: bool,
    cancels: u8,
}

fn crc16(data: &[u8]) -> u16 {
    data.iter().fold(0, |crc, &b| {
        (0..8).fold(crc ^ u16::from(b) << 8, |c: u16, _| if c & 0x8000 != 0 { c << 1 ^ 0x1021 } else { c << 1 })
    })
}

/// Whether `flash` holds an application whose sum and xor are right.
pub fn complete(flash: &[u8]) -> bool {
    let body = &flash[..PAYLOAD];
    let sum = body.iter().fold(0u8, |a, &b| a.wrapping_add(b));
    let xor = body.iter().fold(0u8, |a, &b| a ^ b);
    flash[PAYLOAD..SENT] == [sum, xor]
}

impl Loader {
    /// After a reset at `now`, with the application that is in flash.
    pub fn new(guess: Guess, flash: &[u8], mark: bool, now: u64) -> Self {
        let mut all = vec![0xFF; BLOCKS * BLOCK];
        let n = flash.len().min(all.len());
        all[..n].copy_from_slice(&flash[..n]);
        let mut l = Loader {
            guess,
            state: State::Polling,
            flash: all,
            mark,
            complaints: vec![],
            written: 0,
            rx: vec![],
            line: vec![],
            due: now,
            count: 0,
            at: 0,
            expected: 1,
            first: true,
            sum8: false,
            cancels: 0,
        };
        l.power_on(now);
        l
    }

    /// A reset, or the power back after a cut: only flash and the mark last.
    pub fn power_on(&mut self, now: u64) {
        (self.at, self.count, self.due) = (0, 0, now);
        self.rx.clear();
        self.line.clear();
        self.state = if !self.mark && self.startable() { State::Started } else { State::Polling };
    }

    fn startable(&self) -> bool {
        if self.guess.checks_sum { complete(&self.flash) } else { self.flash[..8] != [0xFF; 8] }
    }

    fn poll_again(&mut self, now: u64) {
        (self.state, self.due) = (State::Polling, now + self.guess.poll_ms);
        self.rx.clear();
        self.line.clear();
    }

    fn give_up_polling(&mut self) {
        self.mark = false;
        self.state = if self.startable() { State::Started } else { State::Dead };
    }

    fn ask(&mut self, now: u64, out: &mut Vec<u8>) {
        if self.count == 2 * self.guess.crc_requests {
            self.count = 0;
            return self.poll_again(now);
        }
        self.sum8 = self.count >= self.guess.crc_requests;
        out.push(if self.sum8 { NAK } else { b'C' });
        self.count += 1;
        self.due = now + self.guess.byte_ms;
    }

    /// One text line of the host.
    fn heard(&mut self, now: u64, out: &mut Vec<u8>) {
        let line = String::from_utf8_lossy(&std::mem::take(&mut self.line)).into_owned();
        match (self.state, line.as_str()) {
            (State::Polling, "down update_fw" | "down update_fw force" | "down update_fw auto") => {
                out.extend(b"result \"ready\"\r");
                (self.state, self.due) = (State::Answered, now + 2000);
            }
            (State::Polling, "down none" | "error" | "") => {}
            (State::Answered, "ok") => self.begin(now),
            (_, other) => self.complaints.push(format!("unexpected line {other:?} while {:?}", self.state)),
        }
    }

    fn begin(&mut self, now: u64) {
        if self.guess.mark_cleared_early {
            self.mark = false;
        }
        if self.guess.rewinds {
            self.at = 0;
        }
        if self.guess.erase_first {
            self.flash.fill(0xFF);
        }
        (self.count, self.expected, self.first, self.cancels) = (0, 1, true, 0);
        (self.state, self.due) = (State::Erasing, now + if self.guess.erase_first { self.guess.erase_ms } else { 0 });
    }

    /// Advance to `now` with the bytes that came since. Gives the bytes sent.
    pub fn step(&mut self, now: u64, bytes: &[u8]) -> Vec<u8> {
        let mut out = vec![];
        for &b in bytes {
            match self.state {
                State::Polling | State::Answered => match b {
                    b'\r' => self.heard(now, &mut out),
                    b'\n' => {}
                    _ => self.line.push(b),
                },
                State::Asking | State::Receiving => {
                    self.rx.push(b);
                    self.block(now, &mut out);
                }
                State::Erasing => self.complaints.push(format!("byte {b:#04x} while erasing")),
                State::Started | State::Dead => {}
            }
        }
        if now < self.due {
            return out;
        }
        match self.state {
            State::Polling if self.guess.polls.is_some_and(|n| self.count >= n) => self.give_up_polling(),
            State::Polling => {
                out.extend(b"get_down\r");
                self.count += 1;
                self.due = now + self.guess.poll_ms;
            }
            State::Answered => {
                self.complaints.push("no ok after ready".into());
                self.begin(now);
            }
            State::Erasing => {
                self.state = State::Asking;
                self.ask(now, &mut out);
            }
            State::Asking => {
                self.rx.clear();
                self.ask(now, &mut out);
            }
            State::Receiving => {
                // A block that stopped half way is asked for again.
                if !self.rx.is_empty() {
                    self.rx.clear();
                    out.push(NAK);
                }
                self.count += 1;
                self.due = now + self.guess.byte_ms;
                if self.count >= self.guess.block_waits {
                    out.extend([CAN, CAN]);
                    self.count = 0;
                    self.poll_again(now);
                }
            }
            State::Started | State::Dead => {}
        }
        out
    }

    fn block(&mut self, now: u64, out: &mut Vec<u8>) {
        self.due = now + self.guess.byte_ms;
        match self.rx[0] {
            SOH => {}
            CAN => {
                self.rx.clear();
                self.cancels += 1;
                if self.cancels == 2 {
                    out.push(ACK);
                    self.count = 0;
                    self.poll_again(now);
                }
                return;
            }
            EOT => return self.finish(out),
            other => {
                self.complaints.push(format!("{other:#04x} where a block begins"));
                return self.rx.clear();
            }
        }
        self.cancels = 0;
        if self.rx.len() < 3 + BLOCK + if self.sum8 { 1 } else { 2 } {
            return;
        }
        let rx = std::mem::take(&mut self.rx);
        let data = &rx[3..3 + BLOCK];
        let good = if self.sum8 {
            rx[3 + BLOCK] == data.iter().fold(0u8, |a, &b| a.wrapping_add(b))
        } else {
            rx[3 + BLOCK..] == crc16(data).to_be_bytes()
        };
        (self.state, self.count) = (State::Receiving, 0);
        if !good || rx[1] != !rx[2] {
            return out.push(NAK);
        }
        if !self.first && rx[1] == self.expected.wrapping_sub(1) {
            return out.push(ACK); // The last one again: its ACK was lost.
        }
        if rx[1] != self.expected {
            self.complaints.push(format!("block {} instead of {}", rx[1], self.expected));
            return out.push(NAK);
        }
        self.first = false;
        self.expected = self.expected.wrapping_add(1);
        if self.at + BLOCK <= self.flash.len() {
            if !self.guess.erase_first && self.at % 2048 == 0 {
                let end = (self.at + 2048).min(self.flash.len());
                self.flash[self.at..end].fill(0xFF);
            }
            self.flash[self.at..self.at + BLOCK].copy_from_slice(data);
            self.written += 1;
        } else {
            self.complaints.push("more than the application's room".into());
        }
        self.at += BLOCK;
        out.push(ACK);
    }

    fn finish(&mut self, out: &mut Vec<u8>) {
        self.rx.clear();
        out.push(ACK);
        if self.at != BLOCKS * BLOCK {
            self.complaints.push(format!("{} bytes instead of {}", self.at, BLOCKS * BLOCK));
        }
        let tail = &self.flash[SENT..];
        if tail[0] != 0x1A || tail[1..].iter().any(|&b| b != 0xFF) {
            self.complaints.push(format!("padding {tail:02x?}"));
        }
        self.mark = false;
        self.state = if self.startable() { State::Started } else { State::Polling };
        self.count = 0;
    }
}
