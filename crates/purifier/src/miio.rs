//! The host side of the MIIO serial link, answering the MCU the way the
//! Wi-Fi module does (the same rules as the firmware repository's
//! MiioHost.py): `ok` to identity lines, reports, results and events,
//! the network state to `net`, `0` to `time posix`, and a queued `down`
//! line or `down none` to each `get_down`. Lines end with `\r`.

use std::collections::VecDeque;

pub struct MiioHost {
    carry: Vec<u8>,
    /// Every line the MCU sent, with the virtual time (ms) it was seen.
    pub lines: Vec<(u64, String)>,
    pub queue: VecDeque<String>,
    pub network: String,
    pub polls: u64,
    pub silent: bool,
}

impl MiioHost {
    pub fn new() -> Self {
        MiioHost { carry: vec![], lines: vec![], queue: VecDeque::new(), network: "offline".into(), polls: 0, silent: false }
    }

    fn answer(&mut self, line: &str) -> Option<String> {
        let words: Vec<&str> = line.split(' ').collect();
        match words[0] {
            "model" | "ble_config" | "mcu_version" | "restore" | "properties_changed" | "result" => {
                return Some("ok".into())
            }
            "event_occured" if words.len() == 3 => return Some("ok".into()),
            _ => {}
        }
        match line {
            "net" => Some(self.network.clone()),
            "time posix" => Some("0".into()),
            "get_down" => {
                self.polls += 1;
                Some(self.queue.pop_front().unwrap_or_else(|| "down none".into()))
            }
            _ => None,
        }
    }

    /// Feed bytes the MCU sent; returns the bytes to send back.
    pub fn pump(&mut self, now_ms: u64, bytes: &[u8]) -> Vec<u8> {
        self.carry.extend_from_slice(bytes);
        let mut out = Vec::new();
        while let Some(p) = self.carry.iter().position(|&b| b == b'\r') {
            let raw: Vec<u8> = self.carry.drain(..=p).collect();
            let line = String::from_utf8_lossy(&raw[..raw.len() - 1]).trim_start_matches('\n').to_string();
            if line.is_empty() {
                continue;
            }
            self.lines.push((now_ms, line.clone()));
            if let Some(r) = self.answer(&line) {
                if !self.silent {
                    out.extend_from_slice(r.as_bytes());
                    out.push(b'\r');
                }
            }
        }
        out
    }

    pub fn first(&self, prefix: &str) -> Option<&(u64, String)> {
        self.lines.iter().find(|(_, l)| l.starts_with(prefix))
    }
}
