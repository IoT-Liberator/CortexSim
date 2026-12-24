//! The stand-in for the 4 Pro's loader, against a small sender: whole and
//! broken transfers, a power cut, and both sides of each guess.

use cortexsim_purifier::loader4::*;

fn image(seed: u8) -> Vec<u8> {
    let mut v: Vec<u8> = (0..PAYLOAD).map(|i| if i < 150_000 { (i as u32).wrapping_mul(31 + u32::from(seed)) as u8 } else { 0xFF }).collect();
    let (sum, xor) = v.iter().fold((0u8, 0u8), |(s, x), &b| (s.wrapping_add(b), x ^ b));
    v.extend([sum, xor]);
    assert!(complete(&v));
    v
}

struct Sender {
    /// What goes out, padding included.
    data: Vec<u8>,
    says_ok: bool,
    /// Break off for good behind this block.
    stop_after: Option<usize>,
    /// Damage the first try of this block.
    damage: Option<usize>,
    /// Behave as if the ACK of this block were lost.
    lose_ack: Option<usize>,
    /// Do not answer `C`, only NAK.
    sum_only: bool,
    block: usize,
    sent: bool,
    line: Vec<u8>,
}

impl Sender {
    fn new(file: &[u8]) -> Self {
        let mut data = file.to_vec();
        data.push(0x1A);
        data.resize(data.len().next_multiple_of(128), 0xFF);
        Sender { data, says_ok: true, stop_after: None, damage: None, lose_ack: None, sum_only: false, block: 0, sent: false, line: vec![] }
    }
    fn packet(&mut self, sum8: bool) -> Vec<u8> {
        let Some(d) = self.data.chunks(128).nth(self.block) else { return vec![0x04] };
        let n = (self.block + 1) as u8;
        let mut p = vec![0x01, n, !n];
        p.extend(d);
        if sum8 {
            p.push(d.iter().fold(0u8, |a, &b| a.wrapping_add(b)));
        } else {
            let crc = d.iter().fold(0u16, |c, &b| (0..8).fold(c ^ u16::from(b) << 8, |c: u16, _| if c & 0x8000 != 0 { c << 1 ^ 0x1021 } else { c << 1 }));
            p.extend(crc.to_be_bytes());
        }
        if self.damage == Some(self.block) {
            self.damage = None;
            p[40] ^= 0x10;
        }
        p
    }
    fn answer(&mut self, bytes: &[u8], sum8: &mut bool) -> Vec<u8> {
        let mut out = vec![];
        for &b in bytes {
            if self.stop_after.is_some_and(|n| self.block > n) {
                return out;
            }
            match b {
                b'C' if !self.sent && self.line.is_empty() && !self.sum_only => out.extend(self.start(sum8, false)),
                0x15 if !self.sent && self.line.is_empty() => out.extend(self.start(sum8, true)),
                0x06 if self.sent => {
                    if self.lose_ack == Some(self.block) {
                        self.lose_ack = None;
                    } else {
                        self.block += 1;
                    }
                    if self.block <= self.data.len() / 128 && self.stop_after.is_none_or(|n| self.block <= n) {
                        out.extend(self.packet(*sum8));
                    }
                }
                0x15 => out.extend(self.packet(*sum8)),
                b'\r' => {
                    let l = std::mem::take(&mut self.line);
                    match l.as_slice() {
                        b"get_down" => out.extend(b"down update_fw\r"),
                        b"result \"ready\"" if self.says_ok => out.extend(b"ok\r"),
                        _ => {}
                    }
                }
                b'C' | 0x06 => {}
                _ => self.line.push(b),
            }
        }
        out
    }
    fn start(&mut self, sum8: &mut bool, sum: bool) -> Vec<u8> {
        (*sum8, self.sent) = (sum, true);
        self.packet(sum)
    }
}

/// Run both until the application starts, the loader is dead, or `ms` passed.
fn run(l: &mut Loader, mut s: Option<&mut Sender>, now: &mut u64, ms: u64) {
    let (end, mut to_loader, mut sum8) = (*now + ms, vec![], false);
    while *now < end && !matches!(l.state, State::Started | State::Dead) {
        *now += 1;
        let out = l.step(*now, &std::mem::take(&mut to_loader));
        if let Some(s) = s.as_deref_mut() {
            to_loader = s.answer(&out, &mut sum8);
        }
    }
}

#[test]
fn a_whole_transfer_starts_the_new_application() {
    let (old, new) = (image(1), image(2));
    for erase_first in [true, false] {
        for sum_only in [false, true] {
            let mut l = Loader::new(Guess { erase_first, ..Guess::default() }, &old, true, 0);
            let mut s = Sender::new(&new);
            (s.damage, s.lose_ack, s.sum_only) = (Some(300), Some(700), sum_only);
            run(&mut l, Some(&mut s), &mut 0, 120_000);
            assert_eq!((l.state, l.mark, l.written), (State::Started, false, BLOCKS));
            assert!(l.flash[..SENT] == new[..]);
            assert!(l.complaints.is_empty(), "{:?}", l.complaints);
        }
    }
}

#[test]
fn no_mark_or_no_offer_starts_the_old_application() {
    let old = image(1);
    assert_eq!(Loader::new(Guess::default(), &old, false, 0).state, State::Started);
    let (mut l, mut now) = (Loader::new(Guess::default(), &old, true, 0), 0);
    run(&mut l, None, &mut now, 60_000);
    assert_eq!((l.state, now / 1000), (State::Started, 20));
    let mut l = Loader::new(Guess { polls: None, ..Guess::default() }, &old, true, 0);
    run(&mut l, None, &mut 0, 60_000);
    assert_eq!(l.state, State::Polling);
}

#[test]
fn a_broken_transfer_leaves_no_application() {
    let (old, new) = (image(1), image(2));
    for rewinds in [false, true] {
        let guess = Guess { rewinds, polls: None, ..Guess::default() };
        let (mut l, mut now) = (Loader::new(guess, &old, true, 0), 0);
        let mut s = Sender::new(&new);
        s.stop_after = Some(900);
        run(&mut l, Some(&mut s), &mut now, 40_000);
        assert!(!complete(&l.flash) && l.state == State::Polling && l.mark);
        // The next one in the same session, and after a reset.
        run(&mut l, Some(&mut Sender::new(&new)), &mut now, 60_000);
        assert_eq!(l.state == State::Started, rewinds, "{:?}", l.complaints);
        if !rewinds {
            l.power_on(now);
            run(&mut l, Some(&mut Sender::new(&new)), &mut now, 60_000);
            assert_eq!(l.state, State::Started);
        }
        assert!(l.flash[..SENT] == new[..]);
    }
}

#[test]
fn a_loader_that_stops_asking_is_dead_without_an_application() {
    let (mut l, mut now) = (Loader::new(Guess::default(), &image(1), true, 0), 0);
    let mut s = Sender::new(&image(2));
    s.stop_after = Some(10);
    run(&mut l, Some(&mut s), &mut now, 120_000);
    assert_eq!(l.state, State::Dead);
}

#[test]
fn a_power_cut_in_the_middle_is_mended_by_another_transfer() {
    let new = image(2);
    for mark_cleared_early in [false, true] {
        for at in [500, 2000, 3000] {
            let guess = Guess { mark_cleared_early, ..Guess::default() };
            let (mut l, mut now) = (Loader::new(guess, &image(1), true, 0), 0);
            run(&mut l, Some(&mut Sender::new(&new)), &mut now, at);
            assert!(l.mark != mark_cleared_early && !complete(&l.flash), "cut at {at}");
            l.power_on(now);
            assert_eq!(l.state, State::Polling);
            run(&mut l, Some(&mut Sender::new(&new)), &mut now, 60_000);
            assert!(l.state == State::Started && l.flash[..SENT] == new[..]);
        }
    }
}

#[test]
fn it_tells_what_a_strict_receiver_could_refuse() {
    let new = image(2);
    let complaints = |f: &dyn Fn(&mut Sender)| {
        let mut l = Loader::new(Guess::default(), &image(1), true, 0);
        let mut s = Sender::new(&new);
        f(&mut s);
        run(&mut l, Some(&mut s), &mut 0, 60_000);
        l.complaints.join("; ")
    };
    assert!(complaints(&|s| s.says_ok = false).contains("no ok after ready"));
    assert!(complaints(&|s| *s.data.last_mut().unwrap() = 0x1A).contains("padding"));
    assert!(complaints(&|s| s.data.truncate(100 * 128)).contains("bytes instead of"));
    // The file with its CRC-32 still on it.
    let with_crc = complaints(&|s| {
        let mut v = new.clone();
        v.extend([1, 2, 3, 4]);
        s.data = Sender::new(&v).data;
    });
    assert!(with_crc.contains("more than"), "{with_crc}");
}
