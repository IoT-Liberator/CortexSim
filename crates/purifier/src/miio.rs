//! The host side of the MIIO serial link, answering the MCU the way the
//! Wi-Fi module does (the same rules as the firmware repository's
//! MiioHost.py): `ok` to identity lines, reports, results and events
//! (unless told otherwise per event), the network state to `net`, `0` to
//! `time posix`, and a queued `down` line, `down update_fw` or `down none`
//! to each `get_down`. Lines end with `\r`.
//!
//! Everything the MCU says is kept: the lines, the property values from
//! `properties_changed` and `result` (latest and history), the result
//! lines and the events.

use std::collections::{HashMap, VecDeque};

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum EventAnswer {
    Ok,
    Error,
    None,
}

pub struct MiioHost {
    pub carry: Vec<u8>,
    /// Every line the MCU sent, with the virtual time (ms) it was seen.
    pub lines: Vec<(u64, String)>,
    pub queue: VecDeque<String>,
    pub network: String,
    /// What `country_code` is answered with (None: no answer), after the
    /// same word unless [`MiioHost::bare_country`].
    pub country: Option<String>,
    /// The controller takes the code alone.
    pub bare_country: bool,
    /// What `mac` is answered with (None: no answer).
    pub mac: Option<String>,
    pub polls: u64,
    pub silent: bool,
    /// Answer every poll with `down update_fw` instead of `down none`.
    pub poll_update: bool,
    pub event_answers: HashMap<(u32, u32), EventAnswer>,
    pub props: HashMap<(u32, u32), String>,
    pub history: Vec<(u64, (u32, u32), String)>,
    pub results: Vec<(u64, String)>,
    pub events: Vec<(u64, u32, u32)>,
    /// What the last `down` asked: Some(true) get, Some(false) set.
    asked_get: Option<bool>,
    now: u64,
    /// Every answer written, with the time.
    pub sent: Vec<(u64, String)>,
}

impl Default for MiioHost {
    fn default() -> Self {
        Self::new()
    }
}

/// Split on spaces, joining a quoted value back together.
pub fn tokens(words: &[&str]) -> Vec<String> {
    let mut out = Vec::new();
    let mut cur: Option<String> = None;
    for w in words {
        if let Some(c) = cur.as_mut() {
            c.push(' ');
            c.push_str(w);
            if w.ends_with('"') {
                out.push(cur.take().unwrap());
            }
            continue;
        }
        if w.starts_with('"') && (w.len() == 1 || !w.ends_with('"')) {
            cur = Some(w.to_string());
            continue;
        }
        out.push(w.to_string());
    }
    if let Some(c) = cur {
        out.push(c);
    }
    out
}

impl MiioHost {
    pub fn new() -> Self {
        MiioHost {
            carry: vec![],
            lines: vec![],
            queue: VecDeque::new(),
            network: "offline".into(),
            country: None,
            bare_country: false,
            mac: None,
            polls: 0,
            silent: false,
            poll_update: false,
            event_answers: HashMap::new(),
            props: HashMap::new(),
            history: vec![],
            results: vec![],
            events: vec![],
            asked_get: None,
            now: 0,
            sent: vec![],
        }
    }

    fn take_values(&mut self, words: &[&str], with_code: bool) {
        let t = tokens(words);
        let reading = self.asked_get == Some(true);
        let mut i = 0;
        while i + 1 < t.len() {
            let (Ok(s), Ok(p)) = (t[i].parse::<u32>(), t[i + 1].parse::<u32>()) else { return };
            i += 2;
            if with_code {
                let Some(code) = t.get(i).and_then(|c| c.parse::<i64>().ok()) else { return };
                i += 1;
                if code != 0 || !reading {
                    continue;
                }
            }
            let Some(v) = t.get(i) else { return };
            self.props.insert((s, p), v.clone());
            self.history.push((self.now, (s, p), v.clone()));
            i += 1;
        }
    }

    fn answer(&mut self, line: &str) -> Option<String> {
        let words: Vec<&str> = line.split(' ').collect();
        match words[0] {
            "model" | "ble_config" | "mcu_version" | "restore" | "set_mcu_auto_ota" => return Some("ok".into()),
            "properties_changed" => {
                self.take_values(&words[1..], false);
                return Some("ok".into());
            }
            "result" => {
                self.results.push((self.now, line.to_string()));
                self.take_values(&words[1..], true);
                self.asked_get = None;
                return Some("ok".into());
            }
            "event_occured" if words.len() == 3 => {
                let (Ok(s), Ok(e)) = (words[1].parse(), words[2].parse()) else { return Some("ok".into()) };
                self.events.push((self.now, s, e));
                return match self.event_answers.get(&(s, e)).copied().unwrap_or(EventAnswer::Ok) {
                    EventAnswer::Ok => Some("ok".into()),
                    EventAnswer::Error => Some("error".into()),
                    EventAnswer::None => None,
                };
            }
            _ => {}
        }
        match line {
            // The Elite's controller starts with this one.
            "echo off" => Some("ok".into()),
            "mac" => self.mac.clone(),
            "country_code" => self.country.as_ref().map(|c| if self.bare_country { c.clone() } else { format!("country_code {c}") }),
            "net" => Some(self.network.clone()),
            "time posix" => Some("0".into()),
            "get_down" => {
                self.polls += 1;
                if let Some(d) = self.queue.pop_front() {
                    self.asked_get = match d.split(' ').nth(1) {
                        Some("get_properties") => Some(true),
                        Some("set_properties") => Some(false),
                        _ => None,
                    };
                    return Some(d);
                }
                Some(if self.poll_update { "down update_fw" } else { "down none" }.into())
            }
            _ => None,
        }
    }

    /// Feed bytes the MCU sent; returns the bytes to send back.
    pub fn pump(&mut self, now_ms: u64, bytes: &[u8]) -> Vec<u8> {
        self.now = now_ms;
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
                    self.sent.push((now_ms, r.clone()));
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
    pub fn value(&self, siid: u32, piid: u32) -> Option<&str> {
        self.props.get(&(siid, piid)).map(|s| s.as_str())
    }
    /// Every value the MCU gave for `siid piid` since `since` ms.
    pub fn values_since(&self, siid: u32, piid: u32, since: u64) -> Vec<String> {
        self.history.iter().filter(|(t, k, _)| *k == (siid, piid) && *t >= since).map(|h| h.2.clone()).collect()
    }
    pub fn events_since(&self, siid: u32, eiid: u32, since: u64) -> Vec<u64> {
        self.events.iter().filter(|e| e.0 >= since && (e.1, e.2) == (siid, eiid)).map(|e| e.0).collect()
    }
    pub fn lines_since(&self, prefix: &str, since: u64) -> Vec<String> {
        self.lines.iter().filter(|l| l.0 >= since && l.1.starts_with(prefix)).map(|l| l.1.clone()).collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn answers_and_keeps_values() {
        let mut h = MiioHost::new();
        let r = h.pump(5, b"properties_changed 2 2 true 13 6 \"a b\"\r");
        assert_eq!(r, b"ok\r");
        assert_eq!(h.value(2, 2), Some("true"));
        assert_eq!(h.value(13, 6), Some("\"a b\""));
        h.queue.push_back("down get_properties 3 8".into());
        assert_eq!(h.pump(6, b"get_down\r"), b"down get_properties 3 8\r");
        h.pump(7, b"result 3 8 0 21.5\r");
        assert_eq!(h.value(3, 8), Some("21.5"));
        h.event_answers.insert((5, 1), EventAnswer::None);
        assert_eq!(h.pump(8, b"event_occured 5 1\r"), b"");
        assert_eq!(h.events_since(5, 1, 0), vec![8]);
        assert_eq!(h.pump(9, b"echo off\r"), b"ok\r");
        assert_eq!(h.pump(10, b"mac\rcountry_code\r"), b"");
        (h.mac, h.country) = (Some("020000000001".into()), Some("de".into()));
        assert_eq!(h.pump(11, b"mac\rcountry_code\r"), b"020000000001\rcountry_code de\r");
        h.bare_country = true;
        assert_eq!(h.pump(12, b"country_code\r"), b"de\r");
    }
}
