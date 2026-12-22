//! Minimal ELF32 little-endian reader: the PT_LOAD segments at their load
//! (physical) addresses and the symbol table, for loading firmware and
//! naming addresses in reports.

pub struct Segment {
    pub paddr: u32,
    pub data: Vec<u8>,
}

pub struct Elf {
    pub entry: u32,
    pub segments: Vec<Segment>,
    /// (address, size, name) of function and object symbols, sorted.
    pub symbols: Vec<(u32, u32, String)>,
    /// (name, value) of untyped symbols (linker-script names).
    pub markers: Vec<(String, u32)>,
}

fn u16_at(b: &[u8], o: usize) -> u16 {
    u16::from_le_bytes([b[o], b[o + 1]])
}
fn u32_at(b: &[u8], o: usize) -> u32 {
    u32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]])
}

impl Elf {
    pub fn parse(b: &[u8]) -> Result<Elf, String> {
        if b.len() < 52 || &b[0..4] != b"\x7fELF" || b[4] != 1 || b[5] != 1 {
            return Err("not a little-endian ELF32 file".into());
        }
        let entry = u32_at(b, 24);
        let phoff = u32_at(b, 28) as usize;
        let shoff = u32_at(b, 32) as usize;
        let phentsize = u16_at(b, 42) as usize;
        let phnum = u16_at(b, 44) as usize;
        let shentsize = u16_at(b, 46) as usize;
        let shnum = u16_at(b, 48) as usize;
        let mut segments = Vec::new();
        for i in 0..phnum {
            let o = phoff + i * phentsize;
            if u32_at(b, o) != 1 {
                continue;
            }
            let off = u32_at(b, o + 4) as usize;
            let paddr = u32_at(b, o + 12);
            let filesz = u32_at(b, o + 16) as usize;
            if filesz == 0 {
                continue;
            }
            let data = b.get(off..off + filesz).ok_or("segment outside the file")?.to_vec();
            segments.push(Segment { paddr, data });
        }
        let mut symbols = Vec::new();
        let mut markers = Vec::new();
        for i in 0..shnum {
            let o = shoff + i * shentsize;
            if u32_at(b, o + 4) != 2 {
                continue; // SHT_SYMTAB
            }
            let off = u32_at(b, o + 16) as usize;
            let size = u32_at(b, o + 20) as usize;
            let link = u32_at(b, o + 24) as usize;
            let stro = u32_at(b, shoff + link * shentsize + 16) as usize;
            for k in 0..size / 16 {
                let s = off + k * 16;
                let name = u32_at(b, s) as usize;
                let value = u32_at(b, s + 4);
                let sz = u32_at(b, s + 8);
                let ty = b[s + 12] & 0xF;
                if (ty <= 2) && value != 0 {
                    let end = b[stro + name..].iter().position(|&c| c == 0).unwrap_or(0);
                    let n = String::from_utf8_lossy(&b[stro + name..stro + name + end]).into_owned();
                    if ty == 0 {
                        // Linker-script symbols (`_stack_start`): by name
                        // only, never as the symbol containing an address.
                        if !n.is_empty() && !n.starts_with('$') {
                            markers.push((n, value));
                        }
                    } else {
                        symbols.push((value & !1, sz, n));
                    }
                }
            }
        }
        symbols.sort();
        Ok(Elf { entry, segments, symbols, markers })
    }

    /// Address of a symbol by name.
    pub fn symbol(&self, name: &str) -> Option<u32> {
        self.symbols.iter().find(|s| s.2 == name).map(|s| s.0).or_else(|| self.markers.iter().find(|m| m.0 == name).map(|m| m.1))
    }

    /// The symbol containing `addr`, with the offset into it.
    pub fn symbolize(&self, addr: u32) -> Option<(&str, u32)> {
        let i = self.symbols.partition_point(|s| s.0 <= addr);
        let (a, sz, n) = self.symbols.get(i.checked_sub(1)?)?;
        if addr < a + (*sz).max(1) { Some((n.as_str(), addr - a)) } else { None }
    }
}
