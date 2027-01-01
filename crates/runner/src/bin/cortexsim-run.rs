//! cortexsim-run: boot a described chip from an ELF, with nothing attached
//! to its pins, and report where it stopped.
//!
//! cortexsim-run --chip NAME [--ms N] [--vtor HEXADDR] [--hse-hz N]
//!          [--log-uart N] <elf>
//!
//! The core starts from the vector table at `--vtor`; without it, at the
//! start of the flash if the ELF has something there, else at its lowest
//! load address in the flash. A reset the firmware asks for ends the run.
//! If the ELF has a defmt table, what USART `--log-uart` sent (without it,
//! the first that sent anything) is decoded.

use cortexsim_core::chip::{ChipDesc, GD32F303RC, GD32F303RE, RTL8762CMF, STM32F030C8, STM32F412RE};
use cortexsim_core::mcu::{Mcu, Stop};
use cortexsim_core::system::System;
use cortexsim_devices::{Devices, Output};
use cortexsim_host::defmt::Table;
use cortexsim_host::elf::Elf;
use std::process::ExitCode;
use std::time::Instant;

const CHIPS: [&ChipDesc; 5] = [&STM32F030C8, &STM32F412RE, &GD32F303RC, &GD32F303RE, &RTL8762CMF];

fn usage() -> String {
    let names: Vec<_> = CHIPS.iter().map(|c| c.name).collect();
    format!("usage: cortexsim-run --chip NAME [--ms N] [--vtor HEXADDR] [--hse-hz N] [--log-uart N] <elf>\nchips: {}", names.join(", "))
}

fn go() -> Result<(), String> {
    let (mut chip, mut path, mut vtor, mut log_uart, mut ms, mut hse_hz) = (None, None, None, None, 1000u64, None);
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        let mut value = || args.next().ok_or(format!("{a} needs a value"));
        let number = |v: String| v.parse::<u64>().map_err(|_| format!("{v:?} is not a number"));
        match a.as_str() {
            "--chip" => {
                let name = value()?;
                chip = Some(*CHIPS.iter().find(|c| c.name.eq_ignore_ascii_case(&name)).ok_or_else(usage)?);
            }
            "--ms" => ms = number(value()?)?,
            "--hse-hz" => hse_hz = Some(u32::try_from(number(value()?)?).map_err(|_| "--hse-hz is too high")?),
            "--log-uart" => log_uart = Some(number(value()?)? as usize),
            "--vtor" => {
                let v = value()?;
                vtor = Some(u32::from_str_radix(v.trim_start_matches("0x"), 16).map_err(|_| format!("{v:?} is not a hexadecimal address"))?);
            }
            _ if path.is_none() && !a.starts_with('-') => path = Some(a),
            _ => return Err(usage()),
        }
    }
    let (Some(chip), Some(path)) = (chip, path) else { return Err(usage()) };
    let bytes = std::fs::read(&path).map_err(|e| format!("{path}: {e}"))?;
    let elf = Elf::parse(&bytes).map_err(|e| format!("{path}: {e}"))?;

    let mut mcu = Mcu::new(chip);
    let within = |addr: u32, len: usize, base: u32, size: u32| addr >= base && (addr - base) as usize + len <= size as usize;
    let in_flash = |addr, len| within(addr, len, chip.flash_base, chip.flash_size);
    for s in &elf.segments {
        let (at, len) = (s.paddr, s.data.len());
        let known = in_flash(at, len) || within(at, len, chip.ram_base, chip.ram_size) || chip.regions().iter().any(|r| within(at, len, r.base, r.size));
        if !known {
            return Err(format!("{len} bytes at {at:#010x} are outside the memory of the {}", chip.name));
        }
        mcu.load(&s.data, at);
    }
    let lowest = elf.segments.iter().filter(|s| in_flash(s.paddr, s.data.len())).map(|s| s.paddr).min();
    let vtor = vtor.or(lowest).ok_or("nothing of the ELF is in the flash; give --vtor")?;
    if let Some(hz) = hse_hz {
        mcu.sys.p.st.hse_hz.set(hz);
    }
    mcu.start_at_vector_table(vtor);

    // No devices: the driver only takes what the chip sends and drives.
    let none = Devices::default();
    let mut serial: Vec<Vec<u8>> = Vec::new();
    let mut hook = |sys: &System, _now: u64| -> Result<Option<u64>, ()> {
        none.deliver(sys, |o| {
            if let Output::Uart { port, byte } = o {
                serial.resize(serial.len().max(port + 1), Vec::new());
                serial[port].push(byte.byte);
            }
        });
        Ok(None)
    };
    let target_ns = ms.saturating_mul(1_000_000);
    let started = Instant::now();
    let stop = loop {
        // The clock tree can change while running: aim at the target time
        // under the current clocks and go again until reached.
        let until = mcu.cycle_at_ns(target_ns);
        let st = mcu.run_until(until, &mut hook);
        if st != Stop::Reached || mcu.ns() >= target_ns {
            break st;
        }
    };
    let wall = started.elapsed();
    // What was sent in the last slice.
    let _ = hook(&mcu.sys, mcu.now());

    let pc = mcu.cpu.regs.r[15] & !1;
    let at = elf.symbolize(pc).map_or(String::new(), |(n, off)| format!(" <{n}+{off:#x}>"));
    println!("stop: {stop:?}");
    println!("pc: {pc:#010x}{at}");
    println!("instructions: {}", mcu.stats.executed);
    println!("time: {:.3} ms simulated, {:.3} ms wall", mcu.ns() as f64 / 1e6, wall.as_secs_f64() * 1e3);
    for (n, sent) in serial.iter().enumerate().filter(|(_, s)| !s.is_empty()) {
        println!("uart {n}: {} bytes", sent.len());
    }
    if let Some(table) = Table::from_elf(&bytes).filter(|t| !t.entries.is_empty()) {
        let log = log_uart.or_else(|| serial.iter().position(|s| !s.is_empty()));
        for line in log.and_then(|n| serial.get(n)).map(|s| table.decode_stream(s)).unwrap_or_default() {
            println!("defmt: {line}");
        }
    }
    Ok(())
}

fn main() -> ExitCode {
    match go() {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("{e}");
            ExitCode::FAILURE
        }
    }
}
