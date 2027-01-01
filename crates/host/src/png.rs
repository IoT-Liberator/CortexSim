//! 8-bit gray PNGs without a compression library (stored deflate blocks):
//! what a display shows, written to a file and read back for comparison.

fn crc32(data: &[u8]) -> u32 {
    let mut c = !0u32;
    for &b in data {
        c ^= b as u32;
        for _ in 0..8 {
            c = if c & 1 != 0 { (c >> 1) ^ 0xEDB8_8320 } else { c >> 1 };
        }
    }
    !c
}

fn adler32(data: &[u8]) -> u32 {
    let (mut a, mut b) = (1u32, 0u32);
    for &d in data {
        a = (a + d as u32) % 65521;
        b = (b + a) % 65521;
    }
    b << 16 | a
}

/// An 8-bit gray PNG (zlib with stored blocks).
pub fn png_gray8(w: usize, h: usize, pixels: &[u8]) -> Vec<u8> {
    let mut raw = Vec::with_capacity((w + 1) * h);
    for y in 0..h {
        raw.push(0);
        raw.extend_from_slice(&pixels[y * w..(y + 1) * w]);
    }
    let mut z = vec![0x78, 0x01];
    let mut chunks = raw.chunks(65535).peekable();
    while let Some(c) = chunks.next() {
        z.push(chunks.peek().is_none() as u8);
        z.extend_from_slice(&(c.len() as u16).to_le_bytes());
        z.extend_from_slice(&(!(c.len() as u16)).to_le_bytes());
        z.extend_from_slice(c);
    }
    z.extend_from_slice(&adler32(&raw).to_be_bytes());
    let mut out = b"\x89PNG\r\n\x1a\n".to_vec();
    let mut chunk = |kind: &[u8], body: &[u8]| {
        out.extend_from_slice(&(body.len() as u32).to_be_bytes());
        let mut kb = kind.to_vec();
        kb.extend_from_slice(body);
        out.extend_from_slice(&kb);
        out.extend_from_slice(&crc32(&kb).to_be_bytes());
    };
    let mut ihdr = vec![];
    ihdr.extend_from_slice(&(w as u32).to_be_bytes());
    ihdr.extend_from_slice(&(h as u32).to_be_bytes());
    ihdr.extend_from_slice(&[8, 0, 0, 0, 0]);
    chunk(b"IHDR", &ihdr);
    chunk(b"IDAT", &z);
    chunk(b"IEND", &[]);
    out
}

/// Read an 8-bit gray PNG written with stored deflate blocks and filter 0
/// (as [`png_gray8`] writes it). None for anything else.
pub fn read_png_gray8(data: &[u8]) -> Option<(usize, usize, Vec<u8>)> {
    if !data.starts_with(b"\x89PNG\r\n\x1a\n") {
        return None;
    }
    let (mut pos, mut idat, mut size) = (8, vec![], None);
    while pos + 8 <= data.len() {
        let len = u32::from_be_bytes(data[pos..pos + 4].try_into().ok()?) as usize;
        let kind = &data[pos + 4..pos + 8];
        let body = data.get(pos + 8..pos + 8 + len)?;
        match kind {
            b"IHDR" => {
                if body[8] != 8 || body[9] != 0 {
                    return None;
                }
                size = Some((
                    u32::from_be_bytes(body[0..4].try_into().ok()?) as usize,
                    u32::from_be_bytes(body[4..8].try_into().ok()?) as usize,
                ))
            }
            b"IDAT" => idat.extend_from_slice(body),
            _ => {}
        }
        pos += 12 + len;
    }
    let (w, h) = size?;
    // zlib header, then stored blocks only.
    let mut raw = vec![];
    let mut p = 2;
    loop {
        let hdr = *idat.get(p)?;
        if hdr & 0x06 != 0 {
            return None;
        }
        let n = u16::from_le_bytes(idat.get(p + 1..p + 3)?.try_into().ok()?) as usize;
        raw.extend_from_slice(idat.get(p + 5..p + 5 + n)?);
        p += 5 + n;
        if hdr & 1 != 0 {
            break;
        }
    }
    let mut px = Vec::with_capacity(w * h);
    for y in 0..h {
        let row = raw.get(y * (w + 1)..(y + 1) * (w + 1))?;
        if row[0] != 0 {
            return None;
        }
        px.extend_from_slice(&row[1..]);
    }
    Some((w, h, px))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn png_round_trip() {
        let px: Vec<u8> = (0..128 * 96).map(|i| (i % 251) as u8).collect();
        let png = png_gray8(128, 96, &px);
        let (w, h, back) = read_png_gray8(&png).unwrap();
        assert_eq!((w, h), (128, 96));
        assert_eq!(back, px);
    }
}
