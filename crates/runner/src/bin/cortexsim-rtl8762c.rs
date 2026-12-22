//! cortexsim-rtl8762c: run an RTL8762C application image and print how far
//! it got, without anything of the image's content (see
//! `cortexsim_core::rtl8762c::report`).
//!
//! cortexsim-rtl8762c --image FILE --at HEXADDR [--skip N] [--rom-table FILE]
//!          [--profile FILE] [--ms N] [--vtor HEXADDR] [--continue] [--cache-ram]
//!
//! `--skip`: bytes (hexadecimal) in front of the chip's own header.

use cortexsim_core::rtl8762c::app::Profile;
use cortexsim_core::rtl8762c::image::StartState;
use cortexsim_core::rtl8762c::report::{run, Options};
use cortexsim_core::rtl8762c::rom::RomTable;
use std::process::ExitCode;

const USAGE: &str = "usage: cortexsim-rtl8762c --image FILE --at HEXADDR [--skip HEX] [--rom-table FILE] [--profile FILE] [--ms N] [--vtor HEXADDR] [--continue] [--cache-ram]";
/// The ROM's size: a table names nothing beyond it.
const ROM: u32 = 0x6_0000;

fn go() -> Result<String, String> {
    let (mut image, mut table, mut at, mut skip, mut profile) = (None, RomTable::default(), None, 0, None);
    let mut o = Options { at: 0, start: StartState::default(), ms: 1000, go_on: false, cache_ram: false };
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        let mut value = || args.next().ok_or(format!("{a} needs a value"));
        let hex = |v: String| u32::from_str_radix(v.trim_start_matches("0x"), 16).map_err(|_| "not a hexadecimal address".to_string());
        match a.as_str() {
            // Messages name the option, not the path.
            "--image" => image = Some(std::fs::read(value()?).map_err(|e| format!("--image: {}", e.kind()))?),
            "--rom-table" => {
                let text = std::fs::read_to_string(value()?).map_err(|e| format!("--rom-table: {}", e.kind()))?;
                table = RomTable::parse(&text, ROM).map_err(|e| format!("--rom-table: {e}"))?;
            }
            "--profile" => {
                let text = std::fs::read_to_string(value()?).map_err(|e| format!("--profile: {}", e.kind()))?;
                profile = Some(Profile::parse(&text)?);
            }
            "--skip" => skip = hex(value()?)? as usize,
            "--at" => at = Some(hex(value()?)?),
            "--vtor" => o.start.vtor = Some(hex(value()?)?),
            "--ms" => o.ms = value()?.parse().map_err(|_| "--ms needs a number")?,
            "--continue" => o.go_on = true,
            "--cache-ram" => o.cache_ram = true,
            _ => return Err(USAGE.into()),
        }
    }
    let (Some(image), Some(at)) = (image, at) else { return Err(USAGE.into()) };
    o.at = at;
    let image = image.get(skip..).ok_or("--skip: beyond the end of the file")?;
    Ok(run(image, &table, profile.as_ref(), &o))
}

fn main() -> ExitCode {
    match go() {
        Ok(s) => {
            print!("{s}");
            ExitCode::SUCCESS
        }
        Err(e) => {
            eprintln!("{e}");
            ExitCode::FAILURE
        }
    }
}
