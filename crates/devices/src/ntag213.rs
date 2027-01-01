//! NTAG213 tag (ISO/IEC 14443-3 A): what a reader's field reaches.
//!
//! | Behaviour | Source |
//! |---|---|
//! | ATQA 44 00, SAK 00, 7-byte UID, CC E1 10 12 00 | NTAG213 datasheet; observed on hardware |
//! | ISO/IEC 14443-3 A states, cascade levels, BCC, CRC_A | ISO/IEC 14443-3 |
//! | READ / WRITE / PWD_AUTH, AUTH0, PROT, PWD/PACK read as 0, NAK codes | NTAG213 datasheet only |
//!
//! Not modelled: AUTHLIM, the originality signature.
//!
//! The UID, the protection settings and the password are the consumer's:
//! [`Password::Any`] accepts the first PWD_AUTH and keeps it, so a host's
//! own password derivation is exercised without the consumer knowing it;
//! [`Password::Fixed`] refuses others.

use super::clrc663::crc_a;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Password {
    /// Accept the first PWD_AUTH and keep that password.
    Any,
    Fixed([u8; 4]),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum TagState {
    Idle,
    Ready1,
    Ready2,
    Active,
    Authenticated,
    Halt,
}

/// What the consumer configures on a tag. The default is an NTAG213 as
/// delivered (datasheet): no page protected, password acknowledge 00 00.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct NtagConfig {
    /// AUTH0: the first page that needs the password; past the last page
    /// (0xFF), none does.
    pub auth0: u8,
    /// The ACCESS byte. Bit 7 (PROT): reading needs the password too, not
    /// only writing.
    pub access: u8,
    /// PACK: the tag's answer to the right password.
    pub pack: [u8; 2],
}

impl Default for NtagConfig {
    fn default() -> Self {
        NtagConfig { auth0: 0xFF, access: 0x00, pack: [0x00, 0x00] }
    }
}

/// NTAG213: 45 pages of 4 bytes.
pub struct Ntag {
    pub pages: [[u8; 4]; 45],
    pub password: Password,
    pub pack: [u8; 2],
    state: TagState,
    // Observations.
    pub reads: u64,
    pub writes: Vec<(u8, [u8; 4])>,
    pub auths: u64,
    pub failed_auths: u64,
}

pub const PAGE_CFG0: usize = 0x29;
pub const PAGE_ACCESS: usize = 0x2A;
pub const PAGE_PWD: usize = 0x2B;
pub const PAGE_PACK: usize = 0x2C;

/// A tag answer: bytes, or a 4-bit ACK/NAK; after a delay.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) enum Answer {
    Bytes(Vec<u8>),
    Nibble(u8),
}

impl Ntag {
    /// A tag with `uid` (7 bytes, the first the maker code), protected as
    /// `config` says by `password`. User pages are zero.
    pub fn new(uid: [u8; 7], password: Password, config: NtagConfig) -> Self {
        let mut pages = [[0u8; 4]; 45];
        let bcc0 = 0x88 ^ uid[0] ^ uid[1] ^ uid[2];
        let bcc1 = uid[3] ^ uid[4] ^ uid[5] ^ uid[6];
        pages[0] = [uid[0], uid[1], uid[2], bcc0];
        pages[1] = [uid[3], uid[4], uid[5], uid[6]];
        pages[2] = [bcc1, 0x48, 0x00, 0x00];
        pages[3] = [0xE1, 0x10, 0x12, 0x00];
        pages[PAGE_CFG0] = [0x04, 0x00, 0x00, config.auth0];
        pages[PAGE_ACCESS] = [config.access, 0x05, 0x00, 0x00];
        if let Password::Fixed(p) = password {
            pages[PAGE_PWD] = p;
        }
        Ntag { pages, password, pack: config.pack, state: TagState::Idle, reads: 0, writes: Vec::new(), auths: 0, failed_auths: 0 }
    }
    pub fn uid(&self) -> [u8; 7] {
        let (a, b) = (self.pages[0], self.pages[1]);
        [a[0], a[1], a[2], b[0], b[1], b[2], b[3]]
    }
    /// The little-endian word at `page`.
    pub fn word(&self, page: usize) -> u32 {
        u32::from_le_bytes(self.pages[page])
    }
    pub fn set_word(&mut self, page: usize, v: u32) {
        self.pages[page] = v.to_le_bytes();
    }
    fn auth0(&self) -> usize {
        self.pages[PAGE_CFG0][3] as usize
    }
    fn read_protected(&self) -> bool {
        self.pages[PAGE_ACCESS][0] & 0x80 != 0
    }
    fn authenticated(&self) -> bool {
        self.state == TagState::Authenticated
    }
    /// The field went off: the tag loses power and its state.
    pub(crate) fn power_off(&mut self) {
        self.state = TagState::Idle;
    }

    /// One frame from the reader (`bits` valid bits in the last byte, 0
    /// for 8). None: no answer.
    pub(crate) fn frame(&mut self, f: &[u8], bits: u8) -> Option<Answer> {
        use TagState::*;
        let crc_ok = |f: &[u8]| f.len() >= 3 && crc_a(&f[..f.len() - 2]) == [f[f.len() - 2], f[f.len() - 1]];
        if bits == 7 && f.len() == 1 {
            let wake = match f[0] {
                0x26 => matches!(self.state, Idle),
                0x52 => matches!(self.state, Idle | Halt),
                _ => false,
            };
            if wake {
                self.state = Ready1;
                return Some(Answer::Bytes(vec![0x44, 0x00]));
            }
            return None;
        }
        let uid = self.uid();
        let cl = |sel: u8| -> [u8; 5] {
            if sel == 0x93 {
                [0x88, uid[0], uid[1], uid[2], 0x88 ^ uid[0] ^ uid[1] ^ uid[2]]
            } else {
                [uid[3], uid[4], uid[5], uid[6], uid[3] ^ uid[4] ^ uid[5] ^ uid[6]]
            }
        };
        match (self.state, f) {
            (Ready1, [0x93, 0x20]) | (Ready2, [0x95, 0x20]) => Some(Answer::Bytes(cl(f[0]).to_vec())),
            (Ready1 | Ready2, [sel @ (0x93 | 0x95), 0x70, ..]) if f.len() == 9 => {
                let level_ok = (self.state == Ready1) == (*sel == 0x93);
                if !level_ok || !crc_ok(f) || f[2..7] != cl(*sel) {
                    self.state = Idle;
                    return None;
                }
                let sak = if *sel == 0x93 {
                    self.state = Ready2;
                    0x04
                } else {
                    self.state = Active;
                    0x00
                };
                let c = crc_a(&[sak]);
                Some(Answer::Bytes(vec![sak, c[0], c[1]]))
            }
            (Active | Authenticated, [0x50, 0x00, ..]) => {
                self.state = Halt;
                None
            }
            (Active | Authenticated, [0x30, page, _, _]) => {
                if !crc_ok(f) {
                    return Some(Answer::Nibble(0x1));
                }
                let page = *page as usize;
                if page >= self.pages.len() {
                    self.state = Idle;
                    return Some(Answer::Nibble(0x0));
                }
                if self.read_protected() && page >= self.auth0() && !self.authenticated() {
                    self.state = Idle;
                    return Some(Answer::Nibble(0x0));
                }
                self.reads += 1;
                let mut data = Vec::with_capacity(18);
                for i in 0..4 {
                    let p = (page + i) % self.pages.len();
                    let hidden = p == PAGE_PWD || p == PAGE_PACK
                        || (self.read_protected() && p >= self.auth0() && !self.authenticated());
                    data.extend_from_slice(if hidden { &[0; 4] } else { &self.pages[p] });
                }
                let c = crc_a(&data);
                data.extend_from_slice(&c);
                Some(Answer::Bytes(data))
            }
            (Active | Authenticated, [0xA2, page, d0, d1, d2, d3, _, _]) => {
                if !crc_ok(f) {
                    return Some(Answer::Nibble(0x1));
                }
                let page = *page as usize;
                let allowed = (2..self.pages.len()).contains(&page) && (page < self.auth0() || self.authenticated());
                if !allowed {
                    self.state = Idle;
                    return Some(Answer::Nibble(0x0));
                }
                let data = [*d0, *d1, *d2, *d3];
                self.pages[page] = data;
                self.writes.push((page as u8, data));
                Some(Answer::Nibble(0xA))
            }
            (Active | Authenticated, [0x1B, p0, p1, p2, p3, _, _]) => {
                if !crc_ok(f) {
                    return Some(Answer::Nibble(0x1));
                }
                let given = [*p0, *p1, *p2, *p3];
                let ok = match self.password {
                    Password::Any => {
                        self.password = Password::Fixed(given);
                        self.pages[PAGE_PWD] = given;
                        true
                    }
                    Password::Fixed(p) => p == given,
                };
                if ok {
                    self.auths += 1;
                    self.state = Authenticated;
                    let c = crc_a(&self.pack);
                    Some(Answer::Bytes(vec![self.pack[0], self.pack[1], c[0], c[1]]))
                } else {
                    self.failed_auths += 1;
                    self.state = Idle;
                    Some(Answer::Nibble(0x0))
                }
            }
            _ => {
                // Anything else outside the protocol: back to IDLE, silent.
                if self.state != Halt {
                    self.state = Idle;
                }
                None
            }
        }
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    /// A tag whose pages from 4 on need the password, to read and to write.
    const PROTECTED: NtagConfig = NtagConfig { auth0: 4, access: 0x80, pack: [0xAA, 0x55] };

    pub(crate) fn tag() -> Ntag {
        Ntag::new(UID, Password::Any, PROTECTED)
    }

    pub(crate) const UID: [u8; 7] = [0x04, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66];

    pub(crate) fn select(t: &mut Ntag) {
        assert_eq!(t.frame(&[0x26], 7), Some(Answer::Bytes(vec![0x44, 0x00])));
        let Some(Answer::Bytes(cl1)) = t.frame(&[0x93, 0x20], 0) else { panic!() };
        assert_eq!(cl1[0], 0x88);
        let mut f = vec![0x93, 0x70];
        f.extend_from_slice(&cl1);
        f.extend_from_slice(&crc_a(&f));
        let Some(Answer::Bytes(sak)) = t.frame(&f, 0) else { panic!() };
        assert_eq!(sak[0], 0x04);
        let Some(Answer::Bytes(cl2)) = t.frame(&[0x95, 0x20], 0) else { panic!() };
        let mut f = vec![0x95, 0x70];
        f.extend_from_slice(&cl2);
        f.extend_from_slice(&crc_a(&f));
        let Some(Answer::Bytes(sak)) = t.frame(&f, 0) else { panic!() };
        assert_eq!(sak[..1], [0x00]);
        assert_eq!(crc_a(&sak[..1]), [sak[1], sak[2]]);
    }

    fn cmd(c: &[u8]) -> Vec<u8> {
        let mut f = c.to_vec();
        f.extend_from_slice(&crc_a(c));
        f
    }

    #[test]
    fn protected_pages_need_the_password() {
        let mut t = Ntag::new(UID, Password::Fixed([1, 2, 3, 4]), PROTECTED);
        t.set_word(8, 1234);
        select(&mut t);
        let Some(Answer::Bytes(p0)) = t.frame(&cmd(&[0x30, 0]), 0) else { panic!() };
        assert_eq!(p0[..4], [0x04, 0x11, 0x22, 0x88 ^ 0x04 ^ 0x11 ^ 0x22]);
        assert_eq!(t.frame(&cmd(&[0x30, 8]), 0), Some(Answer::Nibble(0)));
        select(&mut t);
        assert_eq!(t.frame(&cmd(&[0x1B, 9, 9, 9, 9]), 0), Some(Answer::Nibble(0)));
        assert_eq!(t.failed_auths, 1);
        select(&mut t);
        assert!(matches!(t.frame(&cmd(&[0x1B, 1, 2, 3, 4]), 0), Some(Answer::Bytes(_))));
        let Some(Answer::Bytes(p8)) = t.frame(&cmd(&[0x30, 8]), 0) else { panic!() };
        assert_eq!(u32::from_le_bytes(p8[..4].try_into().unwrap()), 1234);
        assert_eq!(t.frame(&cmd(&[0xA2, 8, 7, 0, 0, 0]), 0), Some(Answer::Nibble(0xA)));
        assert_eq!(t.word(8), 7);
    }

    #[test]
    fn any_password_is_learned_once() {
        let mut t = tag();
        select(&mut t);
        assert!(matches!(t.frame(&cmd(&[0x1B, 5, 6, 7, 8]), 0), Some(Answer::Bytes(_))));
        assert_eq!(t.password, Password::Fixed([5, 6, 7, 8]));
        t.power_off();
        select(&mut t);
        assert_eq!(t.frame(&cmd(&[0x1B, 1, 1, 1, 1]), 0), Some(Answer::Nibble(0)));
    }

    #[test]
    fn a_bad_crc_is_refused() {
        let mut t = tag();
        select(&mut t);
        assert_eq!(t.frame(&[0x30, 4, 0, 0], 0), Some(Answer::Nibble(1)));
    }

    #[test]
    fn a_tag_as_delivered_protects_nothing() {
        let mut t = Ntag::new(UID, Password::Fixed([1, 2, 3, 4]), NtagConfig::default());
        t.set_word(8, 1234);
        select(&mut t);
        let Some(Answer::Bytes(p8)) = t.frame(&cmd(&[0x30, 8]), 0) else { panic!() };
        assert_eq!(u32::from_le_bytes(p8[..4].try_into().unwrap()), 1234);
        assert_eq!(t.frame(&cmd(&[0xA2, 8, 7, 0, 0, 0]), 0), Some(Answer::Nibble(0xA)));
    }

    #[test]
    fn the_configured_pack_answers_the_password() {
        let mut t = tag();
        select(&mut t);
        let Some(Answer::Bytes(a)) = t.frame(&cmd(&[0x1B, 1, 2, 3, 4]), 0) else { panic!() };
        assert_eq!(a[..2], [0xAA, 0x55]);
    }
}
