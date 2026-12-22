//! A small decoder for the defmt log stream a firmware writes on a UART
//! (rzCOBS framing, defmt 1.x wire format), enough for the formats the
//! purifier firmware logs: integers with display hints, bool, str, byte
//! slices, nested `{}` arguments, `Option`, and the timestamp. Format
//! strings come from the `.defmt` symbols of the firmware's ELF.
//!
//! Unknown parameter types end the decoding of that frame; the text up to
//! there is kept with a `<?>` marker.

use std::collections::HashMap;

pub struct Table {
    /// index -> (tag, format string)
    pub entries: HashMap<u16, (String, String)>,
    pub timestamp: Option<String>,
}

fn json_field(s: &str, key: &str) -> Option<String> {
    let pat = format!("\"{key}\":\"");
    let start = s.find(&pat)? + pat.len();
    let mut out = String::new();
    let mut chars = s[start..].chars();
    while let Some(c) = chars.next() {
        match c {
            '"' => return Some(out),
            '\\' => match chars.next()? {
                'n' => out.push('\n'),
                't' => out.push('\t'),
                'u' => {
                    let h: String = chars.by_ref().take(4).collect();
                    out.push(char::from_u32(u32::from_str_radix(&h, 16).ok()?)?);
                }
                o => out.push(o),
            },
            c => out.push(c),
        }
    }
    None
}

impl Table {
    /// Build from an ELF32 image's symbol table.
    pub fn from_elf(b: &[u8]) -> Option<Table> {
        let u16_at = |o: usize| u16::from_le_bytes([b[o], b[o + 1]]);
        let u32_at = |o: usize| u32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]]);
        let shoff = u32_at(32) as usize;
        let shentsize = u16_at(46) as usize;
        let shnum = u16_at(48) as usize;
        let mut entries = HashMap::new();
        let mut timestamp = None;
        for i in 0..shnum {
            let o = shoff + i * shentsize;
            if u32_at(o + 4) != 2 {
                continue;
            }
            let off = u32_at(o + 16) as usize;
            let size = u32_at(o + 20) as usize;
            let link = u32_at(o + 24) as usize;
            let stro = u32_at(shoff + link * shentsize + 16) as usize;
            for k in 0..size / 16 {
                let s = off + k * 16;
                let name = u32_at(s) as usize;
                let value = u32_at(s + 4);
                let end = b[stro + name..].iter().position(|&c| c == 0)?;
                let n = std::str::from_utf8(&b[stro + name..stro + name + end]).ok()?;
                if !n.starts_with("{\"package\"") {
                    continue;
                }
                let tag = json_field(n, "tag")?;
                let data = json_field(n, "data")?;
                if tag == "defmt_timestamp" {
                    timestamp = Some(data.clone());
                }
                entries.insert(value as u16, (tag, data));
            }
        }
        Some(Table { entries, timestamp })
    }

    /// Decode a byte stream into log lines ("LEVEL text").
    pub fn decode_stream(&self, bytes: &[u8]) -> Vec<String> {
        bytes
            .split(|&b| b == 0)
            .filter(|f| !f.is_empty())
            .filter_map(|f| rzcobs_decode(f))
            .map(|frame| self.decode_frame(&frame))
            .collect()
    }

    pub fn decode_frame(&self, frame: &[u8]) -> String {
        let mut r = Reader { b: frame, pos: 0 };
        let Some(idx) = r.u16() else { return "<short frame>".into() };
        let Some((tag, fmt)) = self.entries.get(&idx) else { return format!("<unknown index {idx}>") };
        let level = tag.trim_start_matches("defmt_").to_uppercase();
        let mut ts = String::new();
        if let Some(t) = &self.timestamp {
            ts = self.format(t, &mut r).unwrap_or_default();
            ts.push(' ');
        }
        let text = self.format(fmt, &mut r).unwrap_or_else(|t| t + "<?>");
        format!("{ts}{level} {text}")
    }

    /// Render `fmt` with arguments from `r`; Err carries the partial text.
    fn format(&self, fmt: &str, r: &mut Reader) -> Result<String, String> {
        // A top-level `|` makes the format an enum: a discriminant picks
        // the variant.
        if let Some(variants) = split_top(fmt) {
            let d = if variants.len() <= 256 { r.u8().map(u32::from) } else { r.u16().map(u32::from) };
            let Some(v) = d.and_then(|d| variants.get(d as usize)) else { return Err(String::new()) };
            return self.format(v, r);
        }
        let mut out = String::new();
        let mut chars = fmt.char_indices().peekable();
        while let Some((i, c)) = chars.next() {
            if c == '{' {
                if fmt[i + 1..].starts_with('{') {
                    chars.next();
                    out.push('{');
                    continue;
                }
                let close = fmt[i..].find('}').map(|x| i + x).ok_or(out.clone())?;
                let param = &fmt[i + 1..close];
                while chars.peek().is_some_and(|&(j, _)| j <= close) {
                    chars.next();
                }
                match self.param(param, r) {
                    Some(s) => out.push_str(&s),
                    None => return Err(out),
                }
            } else if c == '}' && fmt[i + 1..].starts_with('}') {
                chars.next();
                out.push('}');
            } else {
                out.push(c);
            }
        }
        Ok(out)
    }

    fn param(&self, param: &str, r: &mut Reader) -> Option<String> {
        // [pos][=type][:hint]
        let (ty, hint) = match param.find('=') {
            Some(e) => {
                let rest = &param[e + 1..];
                match rest.find(':') {
                    Some(c) => (&rest[..c], &rest[c + 1..]),
                    None => (rest, ""),
                }
            }
            None => ("?", param.split(':').nth(1).unwrap_or("")),
        };
        let int = |v: u128, neg: Option<i128>| -> String {
            if let Some(n) = neg {
                return n.to_string();
            }
            fmt_hint(v, hint)
        };
        Some(match ty {
            "?" => {
                let idx = r.u16()?;
                let (_, f) = self.entries.get(&idx)?;
                let f = f.clone();
                // Primitive formats carry the hint of the outer parameter.
                let f = if !hint.is_empty() && f.starts_with("{=") && !f.contains(':') {
                    format!("{}:{}}}", &f[..f.len() - 1], hint)
                } else {
                    f
                };
                self.format(&f, r).ok()?
            }
            "u8" => int(r.u8()? as u128, None),
            "u16" => int(r.u16()? as u128, None),
            "u32" | "usize" => int(r.u32()? as u128, None),
            "u64" => int(r.u64()? as u128, None),
            "i8" => int(0, Some(r.u8()? as i8 as i128)),
            "i16" => int(0, Some(r.u16()? as i16 as i128)),
            "i32" | "isize" => int(0, Some(r.u32()? as i32 as i128)),
            "i64" => int(0, Some(r.u64()? as i64 as i128)),
            "bool" => (r.u8()? != 0).to_string(),
            "f32" => f32::from_bits(r.u32()?).to_string(),
            "str" => {
                let n = r.u32()? as usize;
                String::from_utf8_lossy(r.take(n)?).into_owned()
            }
            "__internal_Display" => {
                // Display2Format: the formatted text, then 0xFF (no length;
                // defmt export::display).
                let mut t = vec![];
                loop {
                    match r.u8()? {
                        0xFF => break,
                        c => t.push(c),
                    }
                }
                String::from_utf8_lossy(&t).into_owned()
            }
            "[u8]" => {
                let n = r.u32()? as usize;
                bytes_hint(r.take(n)?, hint)
            }
            t if t.starts_with("[u8;") => {
                let n: usize = t[4..t.len() - 1].trim().parse().ok()?;
                bytes_hint(r.take(n)?, hint)
            }
            "[?]" => {
                // Length (usize, 4 bytes), the element format once, then
                // the elements' data.
                let n = r.u32()? as usize;
                let idx = r.u16()?;
                let f = self.entries.get(&idx)?.1.clone();
                let f = if !hint.is_empty() && f.starts_with("{=") && !f.contains(':') {
                    format!("{}:{}}}", &f[..f.len() - 1], hint)
                } else {
                    f
                };
                let mut parts = vec![];
                for _ in 0..n {
                    parts.push(self.format(&f, r).ok()?);
                }
                format!("[{}]", parts.join(", "))
            }
            _ => return None,
        })
    }
}

fn fmt_hint(v: u128, hint: &str) -> String {
    let h = hint.trim_start_matches('#');
    let alt = hint.starts_with('#');
    let (width, kind) = match h.find(|c: char| c.is_ascii_alphabetic()) {
        Some(p) => (h[..p].trim_start_matches('0').parse::<usize>().unwrap_or(0), &h[p..]),
        None => (0, h),
    };
    match kind {
        "x" => format!("{}{:0w$x}", if alt { "0x" } else { "" }, v, w = width),
        "X" => format!("{}{:0w$X}", if alt { "0x" } else { "" }, v, w = width),
        "b" => format!("{}{:0w$b}", if alt { "0b" } else { "" }, v, w = width),
        "us" => format!("{}.{:06}", v / 1_000_000, v % 1_000_000),
        "ms" => format!("{}.{:03}", v / 1000, v % 1000),
        _ => v.to_string(),
    }
}

fn bytes_hint(b: &[u8], hint: &str) -> String {
    match hint {
        "a" => format!("b\"{}\"", b.iter().map(|&c| if c.is_ascii_graphic() || c == b' ' { (c as char).to_string() } else { format!("\\x{c:02x}") }).collect::<String>()),
        "" => format!("{b:?}"),
        h => format!("[{}]", b.iter().map(|&x| fmt_hint(x as u128, h)).collect::<Vec<_>>().join(", ")),
    }
}

/// Variants of an enum format (`A|B({=u8})`), if `|` appears outside braces.
fn split_top(fmt: &str) -> Option<Vec<&str>> {
    let mut depth = 0;
    let mut parts = vec![];
    let mut start = 0;
    for (i, c) in fmt.char_indices() {
        match c {
            '{' => depth += 1,
            '}' => depth -= 1,
            '|' if depth == 0 => {
                parts.push(&fmt[start..i]);
                start = i + 1;
            }
            _ => {}
        }
    }
    if parts.is_empty() {
        return None;
    }
    parts.push(&fmt[start..]);
    Some(parts)
}

struct Reader<'a> {
    b: &'a [u8],
    pos: usize,
}

impl<'a> Reader<'a> {
    fn take(&mut self, n: usize) -> Option<&'a [u8]> {
        let s = self.b.get(self.pos..self.pos + n)?;
        self.pos += n;
        Some(s)
    }
    fn u8(&mut self) -> Option<u8> {
        self.take(1).map(|s| s[0])
    }
    fn u16(&mut self) -> Option<u16> {
        self.take(2).map(|s| u16::from_le_bytes([s[0], s[1]]))
    }
    fn u32(&mut self) -> Option<u32> {
        self.take(4).map(|s| u32::from_le_bytes(s.try_into().unwrap()))
    }
    fn u64(&mut self) -> Option<u64> {
        self.take(8).map(|s| u64::from_le_bytes(s.try_into().unwrap()))
    }
}

/// rzCOBS decoding of one frame (without its 0x00 separator).
pub fn rzcobs_decode(data: &[u8]) -> Option<Vec<u8>> {
    let mut res = vec![];
    let mut it = data.iter().rev().copied();
    while let Some(x) = it.next() {
        match x {
            0 => return None,
            0x01..=0x7F => {
                for i in 0..7 {
                    if x & (1 << (6 - i)) == 0 {
                        res.push(it.next()?);
                    } else {
                        res.push(0);
                    }
                }
            }
            0x80..=0xFE => {
                let n = (x & 0x7F) as usize + 7;
                res.push(0);
                for _ in 0..n {
                    res.push(it.next()?);
                }
            }
            0xFF => {
                for _ in 0..134 {
                    res.push(it.next()?);
                }
            }
        }
    }
    res.reverse();
    Some(res)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rzcobs_vectors_of_the_defmt_encoder() {
        let cases: &[(&[u8], &[u8])] = &[
            (&[0x01], &[0x01, 0x7e]),
            (&[0x00, 0x01], &[0x01, 0x7d]),
            (&[0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x00], &[0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x40]),
            (&[0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88], &[0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88, 0x81]),
        ];
        for (plain, enc) in cases {
            let d = rzcobs_decode(enc).unwrap();
            assert!(d.starts_with(plain), "{enc:02x?} -> {d:02x?}");
            assert!(d[plain.len()..].iter().all(|&b| b == 0));
        }
    }

    fn entries_slice(t: &Table) {
        let mut t2 = Table { entries: t.entries.clone(), timestamp: None };
        t2.entries.insert(5, ("defmt_info".into(), "s {}".into()));
        t2.entries.insert(6, ("defmt_prim".into(), "{=[?]}".into()));
        let f = [5, 0, 6, 0, 2, 0, 0, 0, 2, 0, 1, 0, 0x34, 0x12];
        assert_eq!(t2.decode_frame(&f), "INFO s [1, 4660]");
    }

    #[test]
    fn formats_with_hints_and_enums() {
        let mut entries = HashMap::new();
        entries.insert(1, ("defmt_info".into(), "a={} b={=u32:08x} c={=[u8]:02x}".into()));
        entries.insert(2, ("defmt_prim".into(), "{=u16}".into()));
        entries.insert(3, ("defmt_prim".into(), "None|Some({=?})".into()));
        entries.insert(4, ("defmt_warn".into(), "opt {}".into()));
        let t = Table { entries, timestamp: None };
        let f = [1, 0, 2, 0, 7, 0, 0xEF, 0xBE, 0, 0, 2, 0, 0, 0, 0xA, 0xB];
        assert_eq!(t.decode_frame(&f), "INFO a=7 b=0000beef c=[0a, 0b]");
        // A slice of a Format type: length, the element format once, data.
        entries_slice(&t);
        let f = [4, 0, 3, 0, 1, 2, 0, 9, 0];
        assert_eq!(t.decode_frame(&f), "WARN opt Some(9)");
    }

    #[test]
    fn display2format_is_text_ended_by_0xff() {
        // defmt::error!("fault: panic {}", Display2Format(info)): the
        // argument's own format, then the text and 0xFF, no length.
        let mut entries = HashMap::new();
        entries.insert(1, ("defmt_error".into(), "fault: panic {}".into()));
        entries.insert(2, ("defmt_prim".into(), "{=__internal_Display}".into()));
        let t = Table { entries, timestamp: None };
        let mut f = vec![1, 0, 2, 0];
        f.extend_from_slice(b"injected");
        f.push(0xFF);
        assert_eq!(t.decode_frame(&f), "ERROR fault: panic injected");
    }
}
