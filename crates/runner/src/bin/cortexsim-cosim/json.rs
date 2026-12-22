//! The JSON of the co-simulation protocol: one value per line, integers
//! only (no fractions, no exponents), objects in the order written. Small
//! enough to have here instead of a dependency.

use std::fmt::Write;

#[derive(Clone, Debug, PartialEq)]
pub enum Json {
    Null,
    Bool(bool),
    Int(i64),
    Str(String),
    Arr(Vec<Json>),
    Obj(Vec<(String, Json)>),
}

/// Nesting beyond this is refused (no request needs more than three).
const DEPTH: u32 = 16;

impl Json {
    pub fn parse(text: &str) -> Result<Json, String> {
        let mut p = Parser { s: text.as_bytes(), i: 0 };
        let v = p.value(0)?;
        p.space();
        if p.i != p.s.len() {
            return Err(format!("text after the value at byte {}", p.i));
        }
        Ok(v)
    }

    #[cfg(test)]
    pub fn get(&self, key: &str) -> Option<&Json> {
        match self {
            Json::Obj(f) => f.iter().find(|(k, _)| k == key).map(|(_, v)| v),
            _ => None,
        }
    }

    fn write(&self, o: &mut String) {
        match self {
            Json::Null => o.push_str("null"),
            Json::Bool(b) => o.push_str(if *b { "true" } else { "false" }),
            Json::Int(n) => write!(o, "{n}").unwrap(),
            Json::Str(s) => quote(s, o),
            Json::Arr(v) => {
                o.push('[');
                for (i, x) in v.iter().enumerate() {
                    if i > 0 {
                        o.push(',');
                    }
                    x.write(o);
                }
                o.push(']');
            }
            Json::Obj(f) => {
                o.push('{');
                for (i, (k, x)) in f.iter().enumerate() {
                    if i > 0 {
                        o.push(',');
                    }
                    quote(k, o);
                    o.push(':');
                    x.write(o);
                }
                o.push('}');
            }
        }
    }
}

impl std::fmt::Display for Json {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let mut o = String::new();
        self.write(&mut o);
        f.write_str(&o)
    }
}

impl From<u64> for Json {
    fn from(n: u64) -> Json {
        Json::Int(n as i64)
    }
}
impl From<&str> for Json {
    fn from(s: &str) -> Json {
        Json::Str(s.into())
    }
}
impl From<String> for Json {
    fn from(s: String) -> Json {
        Json::Str(s)
    }
}

pub fn obj(fields: Vec<(&str, Json)>) -> Json {
    Json::Obj(fields.into_iter().map(|(k, v)| (k.to_string(), v)).collect())
}

/// ASCII only, so a reader needs no idea of the encoding.
fn quote(s: &str, o: &mut String) {
    o.push('"');
    for c in s.chars() {
        match c {
            '"' => o.push_str("\\\""),
            '\\' => o.push_str("\\\\"),
            ' '..='~' => o.push(c),
            _ => {
                for u in c.encode_utf16(&mut [0; 2]) {
                    write!(o, "\\u{u:04x}").unwrap();
                }
            }
        }
    }
    o.push('"');
}

struct Parser<'a> {
    s: &'a [u8],
    i: usize,
}

impl Parser<'_> {
    fn space(&mut self) {
        while matches!(self.s.get(self.i), Some(b' ' | b'\t' | b'\r' | b'\n')) {
            self.i += 1;
        }
    }
    fn eat(&mut self, c: u8) -> bool {
        self.space();
        let hit = self.s.get(self.i) == Some(&c);
        self.i += usize::from(hit);
        hit
    }
    fn expect(&mut self, c: u8) -> Result<(), String> {
        if self.eat(c) {
            Ok(())
        } else {
            Err(format!("expected {:?} at byte {}", c as char, self.i))
        }
    }
    fn word(&mut self, w: &str, v: Json) -> Result<Json, String> {
        if self.s[self.i..].starts_with(w.as_bytes()) {
            self.i += w.len();
            Ok(v)
        } else {
            Err(format!("not a JSON value at byte {}", self.i))
        }
    }

    fn value(&mut self, depth: u32) -> Result<Json, String> {
        if depth > DEPTH {
            return Err("nested too deeply".into());
        }
        self.space();
        match self.s.get(self.i) {
            None => Err("the line ends inside a value".into()),
            Some(b'n') => self.word("null", Json::Null),
            Some(b't') => self.word("true", Json::Bool(true)),
            Some(b'f') => self.word("false", Json::Bool(false)),
            Some(b'"') => Ok(Json::Str(self.string()?)),
            Some(b'[') => {
                self.i += 1;
                let mut v = Vec::new();
                if self.eat(b']') {
                    return Ok(Json::Arr(v));
                }
                loop {
                    v.push(self.value(depth + 1)?);
                    if !self.eat(b',') {
                        break;
                    }
                }
                self.expect(b']')?;
                Ok(Json::Arr(v))
            }
            Some(b'{') => {
                self.i += 1;
                let mut f: Vec<(String, Json)> = Vec::new();
                if self.eat(b'}') {
                    return Ok(Json::Obj(f));
                }
                loop {
                    self.space();
                    if self.s.get(self.i) != Some(&b'"') {
                        return Err(format!("expected a field name at byte {}", self.i));
                    }
                    let k = self.string()?;
                    if f.iter().any(|(n, _)| *n == k) {
                        return Err(format!("field {k:?} is given twice"));
                    }
                    self.expect(b':')?;
                    f.push((k, self.value(depth + 1)?));
                    if !self.eat(b',') {
                        break;
                    }
                }
                self.expect(b'}')?;
                Ok(Json::Obj(f))
            }
            Some(b'-' | b'0'..=b'9') => {
                let from = self.i;
                self.i += 1;
                while matches!(self.s.get(self.i), Some(b'0'..=b'9' | b'.' | b'e' | b'E' | b'+' | b'-')) {
                    self.i += 1;
                }
                let t = std::str::from_utf8(&self.s[from..self.i]).unwrap();
                t.parse().map(Json::Int).map_err(|_| format!("{t} is not a 64-bit integer"))
            }
            Some(_) => Err(format!("not a JSON value at byte {}", self.i)),
        }
    }

    fn hex4(&mut self) -> Result<u32, String> {
        let t = self.s.get(self.i..self.i + 4).and_then(|b| std::str::from_utf8(b).ok()).filter(|t| t.bytes().all(|b| b.is_ascii_hexdigit()));
        let v = t.and_then(|t| u32::from_str_radix(t, 16).ok()).ok_or(format!("bad \\u escape at byte {}", self.i))?;
        self.i += 4;
        Ok(v)
    }

    /// At the opening quote.
    fn string(&mut self) -> Result<String, String> {
        self.i += 1;
        let mut out: Vec<u8> = Vec::new();
        loop {
            let c = *self.s.get(self.i).ok_or("the line ends inside a string")?;
            self.i += 1;
            match c {
                b'"' => return String::from_utf8(out).map_err(|_| "a string is not UTF-8".into()),
                b'\\' => {
                    let e = *self.s.get(self.i).ok_or("the line ends inside a string")?;
                    self.i += 1;
                    let ch = match e {
                        b'"' | b'\\' | b'/' => e as char,
                        b'n' => '\n',
                        b't' => '\t',
                        b'r' => '\r',
                        b'b' => '\u{8}',
                        b'f' => '\u{c}',
                        b'u' => {
                            let mut u = self.hex4()?;
                            if (0xD800..0xDC00).contains(&u) && self.s[self.i..].starts_with(b"\\u") {
                                self.i += 2;
                                let low = self.hex4()?;
                                if (0xDC00..0xE000).contains(&low) {
                                    u = 0x1_0000 + ((u - 0xD800) << 10) + (low - 0xDC00);
                                }
                            }
                            char::from_u32(u).ok_or("a \\u escape is half a surrogate pair")?
                        }
                        _ => return Err(format!("unknown escape \\{}", e as char)),
                    };
                    out.extend_from_slice(ch.encode_utf8(&mut [0; 4]).as_bytes());
                }
                0..=0x1F => return Err("a control character inside a string".into()),
                _ => out.push(c),
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn what_is_written_reads_back() {
        let v = obj(vec![
            ("a", Json::Int(-3)),
            ("b", Json::Arr(vec![Json::Null, Json::Bool(true), Json::Bool(false), Json::Arr(vec![])])),
            ("c", Json::from("tab\t quote\" back\\ \u{103} \u{1F600}")),
            ("d", obj(vec![])),
        ]);
        let t = v.to_string();
        assert!(t.is_ascii() && !t.contains('\n'));
        assert_eq!(Json::parse(&t), Ok(v));
    }

    #[test]
    fn spaces_and_escapes() {
        let v = Json::parse(" { \"op\" : \"run\" , \"x\" : [ 1 , \"\\u0041\\n\\ud83d\\ude00\" ] } ").unwrap();
        assert_eq!(v.get("op"), Some(&Json::from("run")));
        assert_eq!(v.get("x"), Some(&Json::Arr(vec![Json::Int(1), Json::from("A\n\u{1F600}")])));
    }

    #[test]
    fn broken_lines_are_errors() {
        for t in [
            "", "{", "[1,", "{\"a\"}", "{\"a\":1,}", "{a:1}", "tru", "1 2", "1.5", "1e3", "99999999999999999999", "\"x", "\"\\q\"",
            "\"\\u12\"", "\"\\ud800\"", "{\"a\":1,\"a\":2}", "\"\u{1}\"", "nul",
        ] {
            assert!(Json::parse(t).is_err(), "{t}");
        }
        assert!(Json::parse(&"[".repeat(5000)).is_err());
    }
}
