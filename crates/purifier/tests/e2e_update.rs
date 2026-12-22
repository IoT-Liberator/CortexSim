//! e2e_update.robot: the whole MCU update, both ways, from the ESP32's
//! update code to the bootloader's copy. The MCU is this emulator, booting
//! from its own flash: the stand-in bootloader of the firmware repository's
//! `sim/standin` in sectors 0-1, the mode flag, a slot image in the primary
//! slot. The ESP32's side is the process `sim/e2e/build-host.sh` builds
//! from the ESP32 firmware's own sources. This test is the wire and the
//! clock between them, as `sim/renode/tests/E2eUpdate.py` is in Renode:
//! run the MCU for one step of virtual time, hand the process the bytes
//! USART1 sent with the time, put its answer on USART1.
//!
//! Inputs (all built from the firmware repository, none of them stock
//! code; skipped when unset):
//! - `PEMU_E2E_STANDIN_DIR`: the build directory of `sim/standin`
//!   (`boot-standin`, `stock-app-standin`);
//! - `PEMU_E2E_APP_SLOT`: `app-3h-sim.signed.slot.bin` (the sim build,
//!   packed and signed, as `sim/e2e/run.sh` makes it);
//! - `PEMU_E2E_APP_KEY`: the public point it is signed with (130 hex
//!   digits, or a file that holds them);
//! - `PEMU_E2E_HOST`: the `update-host` executable.
//!
//! `PEMU_E2E_TRACE=1` prints every exchange and status change.


use cortexsim_core::cpu::Memory;
use cortexsim_core::mcu::Stop;
use cortexsim_purifier::board::{AfterReset, Board, Options};
use std::io::{BufRead, BufReader, Write};
use std::path::{Path, PathBuf};
use std::process::{Child, ChildStdin, ChildStdout, Command, Stdio};

const FLASH_BASE: u32 = 0x0800_0000;
const FLASH_SIZE: usize = 0x8_0000;
const PRIMARY: u32 = 0x0800_C000;
const SECONDARY: u32 = 0x0804_0000;
const FLAG: u32 = 0x0800_8000;
const APP_VECTORS: u32 = 0x0800_C200;
/// The bootloader's write to the middle of this project's image while it
/// copies it from staging (e2e_update.robot's COPY_MIDDLE).
const COPY_MIDDLE: u32 = 0x0801_5C00;
const RAM: u32 = 0x2000_0000;
const RAM_BYTES: usize = 0x4_0000;
const QUANTUM_MS: u64 = 20;
const TRANSFER_QUANTUM_MS: u64 = 2;

const LINK_PHASE: [&str; 5] = ["idle", "handover", "transfer", "ended", "refused"];
const EXT_STATE: [&str; 4] = ["unknown", "probing", "armed", "absent"];
const BOOT: [&str; 6] = ["not-run", "waiting", "not-seen", "observed", "confirmed", "mismatch"];
const SENDER_PHASE: [&str; 6] = ["wait-poll", "offered", "blocks", "ending", "sent", "stopped"];
const SENDER_ERROR: [&str; 8] = ["ok", "no-poll", "not-accepted", "cancelled", "no-reply", "source", "not-confirmed", "timeout"];

// ---------------------------------------------------------------- images
// sim/stock-bootloader/stockboot/{image,standin}.py, in Rust.

fn crc(data: &[u8]) -> u32 {
    let mut v = 0u32;
    for &b in data {
        let mut x = (v ^ b as u32) & 0xff;
        for _ in 0..8 {
            x = (x >> 1) ^ if x & 1 != 0 { 0xEDB8_8320 } else { 0 };
        }
        v = (v >> 8) ^ x;
    }
    v
}

fn u32le(d: &[u8], o: usize) -> u32 {
    u32::from_le_bytes(d[o..o + 4].try_into().unwrap())
}

/// The file-backed load segments of an ELF32 inside [base, base + size)
/// at their physical addresses, erased (0xFF) elsewhere; and the end of
/// the last one.
fn flat(elf: &[u8], base: u32, size: usize) -> (Vec<u8>, usize) {
    assert_eq!(&elf[..6], b"\x7fELF\x01\x01", "expected a little-endian ELF32");
    let phoff = u32le(elf, 28) as usize;
    let phentsize = u16::from_le_bytes([elf[42], elf[43]]) as usize;
    let phnum = u16::from_le_bytes([elf[44], elf[45]]) as usize;
    let mut out = vec![0xFF; size];
    let mut end = 0;
    for i in 0..phnum {
        let h = phoff + i * phentsize;
        let (kind, offset, paddr, filesz) = (u32le(elf, h), u32le(elf, h + 4) as usize, u32le(elf, h + 12), u32le(elf, h + 16) as usize);
        if kind != 1 || filesz == 0 {
            continue;
        }
        assert!(paddr >= base && (paddr - base) as usize + filesz <= size, "segment at {paddr:08X} leaves the region");
        let o = (paddr - base) as usize;
        out[o..o + filesz].copy_from_slice(&elf[offset..offset + filesz]);
        end = end.max(o + filesz);
    }
    assert!(end > 0, "no loadable segment");
    (out, end)
}

/// A slot image of an application linked at the primary slot's vectors.
fn standin_slot(elf: &[u8]) -> Vec<u8> {
    let (body, end) = flat(elf, PRIMARY + 0x200, 0x34000 - 0x200);
    let mut length = (0x200 + end).max(0x1001);
    length += (4 - length % 4) % 4;
    let mut out = vec![0xFF; 0x200];
    out.extend_from_slice(&body[..length - 0x200]);
    out[4..8].copy_from_slice(&(length as u32).to_le_bytes());
    let c = crc(&out[8..]);
    assert_ne!(c, 0, "a CRC field of zero switches the integrity check off");
    out[0..4].copy_from_slice(&c.to_le_bytes());
    out
}

fn build_flash(boot: &[u8], flag: u8, primary: &[u8]) -> Vec<u8> {
    assert_eq!(boot.len(), 0x8000);
    let mut f = vec![0xFF; FLASH_SIZE];
    f[..0x8000].copy_from_slice(boot);
    f[(FLAG - FLASH_BASE) as usize] = flag;
    let o = (PRIMARY - FLASH_BASE) as usize;
    f[o..o + primary.len()].copy_from_slice(primary);
    f
}

#[derive(Clone, Copy, PartialEq, Debug)]
enum Img {
    Stock,
    App,
}

struct Images {
    boot: Vec<u8>,
    stock: Vec<u8>,
    app: Vec<u8>,
    app_path: String,
    key: String,
    host: String,
}

impl Images {
    fn get(&self, i: Img) -> &[u8] {
        match i {
            Img::Stock => &self.stock,
            Img::App => &self.app,
        }
    }
}

fn inputs() -> Option<Images> {
    let var = |n: &str| match std::env::var(n) {
        Ok(v) => Some(v),
        Err(_) => {
            eprintln!("skipped: {n} is not set");
            None
        }
    };
    let dir = PathBuf::from(var("PEMU_E2E_STANDIN_DIR")?);
    let app_path = var("PEMU_E2E_APP_SLOT")?;
    let key = var("PEMU_E2E_APP_KEY")?;
    let host = var("PEMU_E2E_HOST")?;
    let read = |p: &Path| std::fs::read(p).unwrap_or_else(|e| panic!("{}: {e}", p.display()));
    let key = if Path::new(&key).is_file() { String::from_utf8(read(Path::new(&key))).unwrap().trim().to_string() } else { key };
    let boot = flat(&read(&dir.join("boot-standin")), FLASH_BASE, 0x8000).0;
    let stock = standin_slot(&read(&dir.join("stock-app-standin")));
    let app = read(Path::new(&app_path));
    for (name, s) in [("stock", &stock), ("app", &app)] {
        assert_eq!(u32le(s, 4) as usize, s.len(), "{name}: length field");
        assert_eq!(u32le(s, 0), crc(&s[8..]), "{name}: CRC");
    }
    assert_ne!(app, stock);
    Some(Images { boot, stock, app, app_path, key, host })
}

// ---------------------------------------------------------------- the rig

/// What the ESP32-side process reports after each step.
#[derive(Default, Debug, Clone)]
struct Status {
    ext: usize,
    caps: u32,
    phase: usize,
    sender: usize,
    error: usize,
    started: u32,
    percent: u32,
    version: String,
    image: String,
    boot: usize,
}

struct E2e {
    im: Images,
    b: Board,
    host: Child,
    stdin: ChildStdin,
    stdout: BufReader<ChildStdout>,
    scratch: PathBuf,
    now_ms: u64,
    /// USART1 bytes already handed to the process.
    seen: usize,
    /// Everything the MCU has sent since the last mark.
    sent: Vec<u8>,
    st: Status,
    flowing: bool,
    trap: Option<i32>,
    trapped: u32,
    last_status: String,
    /// After a transfer: the image the bootloader copies next.
    copy_pending: Option<Img>,
    offered: Img,
}

impl Drop for E2e {
    fn drop(&mut self) {
        let _ = writeln!(self.stdin, "quit");
        let _ = self.host.wait();
        let _ = std::fs::remove_dir_all(&self.scratch);
    }
}

fn count(hay: &[u8], needle: &[u8]) -> usize {
    hay.windows(needle.len()).filter(|w| *w == needle).count()
}

impl E2e {
    /// Prepare Unit, then Power On With `image`: the primary slot holds
    /// it, the core starts from the reset vector and the bootloader
    /// verifies the slot and hands off.
    fn power_on_with(image: Img, test: &str) -> Option<E2e> {
        let im = inputs()?;
        let scratch = std::env::temp_dir().join(format!("cortexsim-e2e-{}-{test}", std::process::id()));
        std::fs::create_dir_all(&scratch).unwrap();
        let stock_path = scratch.join("stock-standin.slot.bin");
        std::fs::write(&stock_path, &im.stock).unwrap();
        let mut host = Command::new(&im.host)
            .args([im.app_path.as_str(), stock_path.to_str().unwrap(), im.key.as_str()])
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .spawn()
            .expect("the ESP32-side process");
        let stdin = host.stdin.take().unwrap();
        let stdout = BufReader::new(host.stdout.take().unwrap());
        // No MIIO host of our own: the process is the other end of USART1.
        let opts = Options { host_step_ms: 0, after_reset: AfterReset::Boot, ..Options::default() };
        let b = Board::from_flash_image(&build_flash(&im.boot, 0, im.get(image)), opts).expect("board");
        // The stand-ins poll RXNE once per 1 ms tick and lose bytes on the
        // part's single receive register; they were written against
        // Renode's UART, which queues them (RENODE_COMPARISON.md).
        b.mcu.sys.p.f4.uart_rx_fifo.set(1 << 1);
        Some(E2e { im, b, host, stdin, stdout, scratch, now_ms: 0, seen: 0, sent: Vec::new(), st: Status::default(), flowing: false, trap: None, trapped: 0, last_status: String::new(), copy_pending: None, offered: Img::App })
    }

    fn ask(&mut self, line: &str) -> String {
        writeln!(self.stdin, "{line}").unwrap();
        self.stdin.flush().unwrap();
        let mut answer = String::new();
        self.stdout.read_line(&mut answer).unwrap();
        assert!(!answer.is_empty(), "the ESP32-side process ended");
        answer.trim().to_string()
    }

    fn quantum(&mut self) {
        let ms = if self.flowing { TRANSFER_QUANTUM_MS } else { QUANTUM_MS };
        if self.trapped == 0 || self.trap.is_none() {
            let target = self.b.now_ms() + ms;
            while self.b.now_ms() < target {
                match self.b.run_ms(target - self.b.now_ms()) {
                    Stop::Watch(..) => {
                        // Halted on its write (models/WriteTrap.cs): the
                        // core stays stopped, the clock of the rig goes on.
                        self.trapped += 1;
                        break;
                    }
                    Stop::Reached => {}
                    other => panic!("MCU stopped: {other:?}"),
                }
            }
        }
        self.now_ms += ms;
        let received: Vec<u8> = self.b.serial[1][self.seen..].iter().map(|&(_, b)| b).collect();
        self.seen = self.b.serial[1].len();
        self.sent.extend_from_slice(&received);
        let hex: String = if received.is_empty() { "-".into() } else { received.iter().map(|b| format!("{b:02x}")).collect() };
        let answer = self.ask(&format!("step {} {hex}", self.now_ms));
        let tail = answer.split_once(' ').map_or("", |t| t.1).to_string();
        if std::env::var_os("PEMU_E2E_TRACE").is_some() && tail != self.last_status {
            eprintln!("{:>7} status {tail}", self.now_ms);
        }
        self.last_status = tail;
        if std::env::var_os("PEMU_E2E_TRACE").is_some() && (!received.is_empty() || !answer.starts_with('-')) {
            eprintln!("{:>7} mcu {:?} | esp32 {}", self.now_ms, String::from_utf8_lossy(&received), answer);
        }
        let mut fields = answer.split_whitespace();
        let out = fields.next().unwrap_or("-").to_string();
        if out != "-" {
            let bytes: Vec<u8> = (0..out.len()).step_by(2).map(|i| u8::from_str_radix(&out[i..i + 2], 16).unwrap()).collect();
            let sys = self.b.mcu.sys.clone();
            sys.p.f4.uart_rx.borrow_mut()[1].extend(bytes);
            sys.p.rx_byte(&sys, 0x4001_1000, 0);
        }
        let mut st = Status::default();
        for f in fields {
            let (k, v) = f.split_once('=').unwrap();
            let n = || v.parse::<u32>().unwrap();
            match k {
                "ext" => st.ext = n() as usize,
                "caps" => st.caps = n(),
                "phase" => st.phase = n() as usize,
                "sender" => st.sender = n() as usize,
                "error" => st.error = n() as usize,
                "started" => st.started = n(),
                "percent" => st.percent = n(),
                "version" => st.version = v.to_string(),
                "image" => st.image = v.to_string(),
                "boot" => st.boot = n() as usize,
                _ => {}
            }
        }
        self.flowing = !received.is_empty() && out != "-" && st.sender == 2;
        self.st = st;
    }

    // What the conditions see (E2eUpdate.py `_namespace`).
    fn link(&self) -> &str {
        LINK_PHASE[self.st.phase]
    }
    fn sender(&self) -> &str {
        SENDER_PHASE[self.st.sender]
    }
    fn error(&self) -> &str {
        SENDER_ERROR[self.st.error]
    }
    fn probe(&self) -> &str {
        EXT_STATE[self.st.ext]
    }
    fn verdict(&self) -> &str {
        BOOT[self.st.boot]
    }
    fn polls(&self) -> usize {
        count(&self.sent, b"get_down\r")
    }
    fn byte(&self, a: u32) -> u8 {
        self.b.mcu.mem.read8(a)
    }
    fn word(&self, a: u32) -> u32 {
        if a >= 0xE000_0000 {
            let sys = &self.b.mcu.sys;
            sys.p.read(sys, a, 4)
        } else {
            self.b.mcu.mem.read32(a)
        }
    }
    fn state(&self) -> String {
        let tail = &self.sent[self.sent.len().saturating_sub(64)..];
        format!(
            "link={} sender={} error={} probe={} verdict={} started={} percent={} caps={} image={} version={} polls={} flag={:#04x} vtor={:#010x} now={} ms; the MCU last sent {:?}",
            self.link(), self.sender(), self.error(), self.probe(), self.verdict(), self.st.started, self.st.percent,
            self.st.caps, self.st.image, self.st.version, self.polls(), self.byte(FLAG), self.word(0xE000_ED08), self.now_ms,
            String::from_utf8_lossy(tail)
        )
    }

    fn run_until(&mut self, what: &str, limit_ms: u64, cond: impl Fn(&Self) -> bool) {
        let end = self.now_ms + limit_ms;
        while self.now_ms < end {
            self.quantum();
            if cond(self) {
                return;
            }
        }
        panic!("not reached within {limit_ms} ms: {what}; {}", self.state());
    }
    fn should(&self, what: &str, ok: bool) {
        assert!(ok, "{what} does not hold; {}", self.state());
    }
    fn mark(&mut self) {
        self.sent.clear();
    }

    // The ESP32's side.
    fn request_install(&mut self, what: Img) {
        self.offered = what;
        let a = self.ask(&format!("install {} {}", name(what), self.now_ms));
        assert_eq!(a, "ok", "the update was not started");
    }
    fn install_should_be_refused(&mut self, what: Img) {
        let a = self.ask(&format!("install {} {}", name(what), self.now_ms));
        assert_eq!(a, "refused", "the update was started");
    }
    fn esp32_restarts(&mut self) {
        assert_eq!(self.ask(&format!("restart {}", self.now_ms)), "ok");
    }
    fn esp32_trusts_another_key(&mut self) {
        assert_eq!(self.ask(&format!("rekey {}", self.now_ms)), "ok");
    }

    // The MCU.
    /// Power is cut and returns: flash keeps what it holds (an erase under
    /// way is torn, see `Mcu::torn_erase`), RAM reads 0, every peripheral
    /// starts over and the core starts at the reset vector.
    fn mcu_loses_power(&mut self) {
        let sys = self.b.mcu.sys.clone();
        if let Some(slot) = self.trap.take() {
            sys.swd.remove_watch(slot as u32);
            self.b.mcu.resume_watch();
        }
        sys.p.f4.uart_rx.borrow_mut()[1].clear();
        // PORRSTF | PINRSTF | BORRSTF.
        self.b.mcu.system_reset(0x0E00_0000, Some(FLASH_BASE));
        self.b.mcu.load(&vec![0; RAM_BYTES], RAM);
        self.b.mcu.start_at_vector_table(FLASH_BASE);
        self.b.reset_log.push((self.b.mcu.ns(), "power"));
    }
    fn arm_trap(&mut self, addr: u32) {
        let slot = self.b.mcu.sys.swd.add_watch(1, addr, 1);
        assert!(slot >= 0, "no free watchpoint");
        self.trap = Some(slot);
    }

    fn expected(&self, slot: &str, image: Img) -> (u32, Vec<u8>) {
        let (base, room) = match slot {
            "primary" => (PRIMARY, 0x34000),
            _ => (SECONDARY, 0x40000),
        };
        let mut c = self.im.get(image).to_vec();
        if slot == "staging" {
            // The last 128-byte block of the transfer is filled with 0x1A.
            let pad = (128 - c.len() % 128) % 128;
            c.extend(std::iter::repeat_n(0x1A, pad));
        }
        c.resize(room, 0xFF);
        (base, c)
    }
    fn flash(&self, base: u32, len: usize) -> Vec<u8> {
        (0..len as u32).map(|i| self.b.mcu.mem.read8(base + i)).collect()
    }
    fn slot_holds(&self, slot: &str, image: Img) -> bool {
        let (base, e) = self.expected(slot, image);
        self.flash(base, e.len()) == e
    }
    fn slot_should_hold(&self, slot: &str, image: Img) {
        let (base, e) = self.expected(slot, image);
        let a = self.flash(base, e.len());
        let d: Vec<usize> = (0..e.len()).filter(|&i| a[i] != e[i]).collect();
        assert!(d.is_empty(), "the {slot} slot does not hold the {image:?} image: {} bytes differ, from offset {:#X} to {:#X}", d.len(), d[0], d[d.len() - 1]);
    }
    fn slot_should_be_erased(&self, slot: &str) {
        let (base, e) = self.expected(slot, Img::Stock);
        assert!(self.flash(base, e.len()).iter().all(|&b| b == 0xFF), "the {slot} slot is not erased");
    }
    /// S9: nothing writes sectors 0-1; in sector 2 only the flag byte.
    fn bootloader_sectors_should_be_untouched(&self) {
        assert!(self.flash(FLASH_BASE, 0x8000) == self.im.boot, "sectors 0-1 changed");
        assert!(self.flash(FLAG + 1, 0x3FFF).iter().all(|&b| b == 0xFF), "sector 2 holds more than the flag");
    }

    // Keywords of the suite.
    /// The stand-in stock application: it polls and never answers service
    /// 91, so the ESP32 stays on plain MIIO with it.
    fn stock_application_should_be_running(&mut self) {
        self.mark();
        let limit = 3000 + self.copy_margin();
        self.run_until("polls >= 3 and VTOR at the application", limit, |s| s.polls() >= 3 && s.word(0xE000_ED08) == APP_VECTORS);
        self.should("probe != armed and no 91 report", self.probe() != "armed" && count(&self.sent, b"properties_changed 91") == 0);
        self.slot_should_hold("primary", Img::Stock);
        self.should("flag == 0", self.byte(FLAG) == 0);
    }
    /// This project's firmware: it answers the probe of 91:1 and reports
    /// its version (91:5) and capabilities (91:2, bit 0: pairing code).
    fn this_firmware_should_be_running(&mut self) {
        self.mark();
        let limit = 15000 + self.copy_margin();
        self.run_until("probe armed and a version", limit, |s| s.probe() == "armed" && s.st.version != "-");
        self.should("caps & 1", self.st.caps & 1 != 0);
        self.slot_should_hold("primary", Img::App);
        self.should("flag == 0", self.byte(FLAG) == 0);
    }
    /// The time the bootloader's copy after the last transfer adds to the
    /// suite's limits (RENODE_COMPARISON.md, e2e_update).
    fn copy_margin(&mut self) -> u64 {
        self.copy_pending.take().map_or(0, |i| copy_ms(self.im.get(i)))
    }
    fn transfer_should_complete(&mut self) {
        self.run_until("link ended", 90000, |s| s.link() == "ended");
        self.copy_pending = Some(self.offered);
        self.should("sent, ok, started once, 100 %", self.sender() == "sent" && self.error() == "ok" && self.st.started == 1 && self.st.percent == 100);
    }
}

/// What the bootloader's copy of `image` takes on the part, and Renode
/// not at all: sectors 3, 4 and 5 erased (x8, typical) and every byte
/// programmed on its own (16 us each, `flash.rs`).
fn copy_ms(image: &[u8]) -> u64 {
    use cortexsim_core::f4::flash::erase_us;
    ((3..=5).map(|s| erase_us(s, 0)).sum::<u64>() + image.len() as u64 * 16) / 1000
}

fn name(i: Img) -> &'static str {
    match i {
        Img::Stock => "stock",
        Img::App => "app",
    }
}

// ---------------------------------------------------------------- scenarios

/// First installation: a stock MCU on MIIO. The sender answers its poll
/// with the offer; the application enters its bootloader; the bootloader
/// takes the image, copies it and starts it.
///
/// Fails here at `verdict confirmed`: the copy takes ~6.4 s on the part,
/// the ESP32's probe of service 91 times out after 4 s (MIOT_RPC_MS)
/// while the MCU is silent, and the verdict `mismatch` then stands
/// (RENODE_COMPARISON.md, e2e_update). Run with `--ignored`.
#[test]
#[ignore = "verdict mismatch: the ESP32 decides during the bootloader's copy (RENODE_COMPARISON.md)"]
fn upgrade_from_the_stock_application_to_this_firmware() {
    let Some(mut s) = E2e::power_on_with(Img::Stock, "upgrade") else { return };
    s.stock_application_should_be_running();
    s.mark();
    s.request_install(Img::App);
    s.transfer_should_complete();
    // The offer went out twice: to the application, then to the bootloader.
    s.should("two results and a C", count(&s.sent, b"result ") == 2 && count(&s.sent, b"C") >= 1);
    s.this_firmware_should_be_running();
    // The new firmware reports the image it runs (91:4, 91:5).
    s.run_until("verdict confirmed", 15000, |s| s.verdict() == "confirmed");
    s.slot_should_hold("staging", Img::App);
    s.bootloader_sectors_should_be_untouched();
}

/// The way back: `down update_fw` answers a poll, the firmware stops the
/// fan, writes the flag and resets, the bootloader takes the stock image.
#[test]
fn downgrade_from_this_firmware_to_the_stock_application() {
    let Some(mut s) = E2e::power_on_with(Img::App, "downgrade") else { return };
    s.this_firmware_should_be_running();
    s.mark();
    s.request_install(Img::Stock);
    s.run_until("link transfer", 10000, |s| s.link() == "transfer");
    s.run_until("flag != 0", 2000, |s| s.byte(FLAG) != 0);
    s.transfer_should_complete();
    // This firmware says nothing after `down update_fw`: one `result`.
    s.should("one result", count(&s.sent, b"result ") == 1);
    s.stock_application_should_be_running();
    // A firmware that does not report an image: seen, not confirmed.
    s.run_until("verdict observed", 15000, |s| s.verdict() == "observed");
    s.slot_should_hold("staging", Img::Stock);
    s.bootloader_sectors_should_be_untouched();
}

#[test]
fn round_trip_without_a_power_cycle() {
    let Some(mut s) = E2e::power_on_with(Img::Stock, "roundtrip") else { return };
    s.stock_application_should_be_running();
    s.request_install(Img::App);
    s.transfer_should_complete();
    s.this_firmware_should_be_running();
    s.request_install(Img::Stock);
    s.transfer_should_complete();
    s.stock_application_should_be_running();
    s.request_install(Img::App);
    s.transfer_should_complete();
    s.this_firmware_should_be_running();
    s.bootloader_sectors_should_be_untouched();
}

/// The ESP32 restarts with a firmware that trusts another key: nothing is
/// offered, the bootloader opens no session, nothing is erased or written.
#[test]
fn an_image_signed_with_another_key_is_refused_before_anything_is_erased() {
    let Some(mut s) = E2e::power_on_with(Img::Stock, "rekey") else { return };
    s.stock_application_should_be_running();
    s.esp32_trusts_another_key();
    s.install_should_be_refused(Img::App);
    s.mark();
    s.run_until("polls >= 5", 5000, |s| s.polls() >= 5);
    s.should("idle, no result, flag 0", s.link() == "idle" && count(&s.sent, b"result") == 0 && s.byte(FLAG) == 0);
    s.stock_application_should_be_running();
    s.slot_should_be_erased("staging");
    s.bootloader_sectors_should_be_untouched();
}

/// The sender runs out of retries, the bootloader's window reopens because
/// the flag is still set, closes, and the old firmware starts.
#[test]
fn mcu_power_cut_during_the_transfer_keeps_the_old_firmware_and_a_repeat_succeeds() {
    let Some(mut s) = E2e::power_on_with(Img::App, "cut-transfer") else { return };
    s.this_firmware_should_be_running();
    s.request_install(Img::Stock);
    s.run_until("transfer at 40 %", 30000, |s| s.link() == "transfer" && s.st.percent >= 40);
    s.mcu_loses_power();
    s.should("flag 0xFF", s.byte(FLAG) == 0xFF);
    s.run_until("link ended", 40000, |s| s.link() == "ended");
    s.should("stopped, no-reply, started once", s.sender() == "stopped" && s.error() == "no-reply" && s.st.started == 1);
    // The window (about 20 s) closes; then the old firmware is back.
    s.run_until("flag 0", 30000, |s| s.byte(FLAG) == 0);
    s.this_firmware_should_be_running();
    s.should("staging does not hold stock", !s.slot_holds("staging", Img::Stock));
    s.request_install(Img::Stock);
    s.transfer_should_complete();
    s.stock_application_should_be_running();
    s.bootloader_sectors_should_be_untouched();
}

/// The copy from staging can be cut at any point; staging is not modified
/// by it, so a later start finishes the job.
#[test]
fn mcu_power_cut_during_the_copy_still_ends_with_the_new_firmware() {
    let Some(mut s) = E2e::power_on_with(Img::Stock, "cut-copy") else { return };
    s.stock_application_should_be_running();
    s.request_install(Img::App);
    s.transfer_should_complete();
    // The bootloader waits 100 ms after its reset before it looks at the
    // slots: time to arm the trap on its write to the middle of the image.
    s.arm_trap(COPY_MIDDLE);
    // Renode allows 2000 ms; the three sector erases come first here.
    let erases = (3..=5).map(|n| cortexsim_core::f4::flash::erase_us(n, 0)).sum::<u64>() / 1000;
    s.run_until("trapped", 2000 + erases, |s| s.trapped == 1);
    s.copy_pending = None;
    s.should(
        "staging holds the app, primary neither",
        s.slot_holds("staging", Img::App) && !s.slot_holds("primary", Img::App) && !s.slot_holds("primary", Img::Stock),
    );
    s.mcu_loses_power();
    s.this_firmware_should_be_running();
    s.slot_should_hold("staging", Img::App);
    s.bootloader_sectors_should_be_untouched();
}

/// The receiver gives up after 32 waits, goes back to polling, its window
/// closes and the old firmware starts. A second transfer waits for that.
#[test]
fn esp32_restart_during_the_transfer_keeps_the_old_firmware_and_a_repeat_succeeds() {
    let Some(mut s) = E2e::power_on_with(Img::Stock, "esp32-restart") else { return };
    s.stock_application_should_be_running();
    s.request_install(Img::App);
    s.run_until("transfer at 30 %", 30000, |s| s.link() == "transfer" && s.st.percent >= 30);
    s.esp32_restarts();
    s.mark();
    // 32 waits of 500 ms, three cancel bytes, the rest of the window.
    s.run_until("three CAN", 20000, |s| count(&s.sent, b"\x18") >= 3);
    s.run_until("flag 0", 30000, |s| s.byte(FLAG) == 0);
    s.stock_application_should_be_running();
    s.should("staging does not hold the app", !s.slot_holds("staging", Img::App));
    s.request_install(Img::App);
    s.transfer_should_complete();
    s.this_firmware_should_be_running();
    s.bootloader_sectors_should_be_untouched();
}
