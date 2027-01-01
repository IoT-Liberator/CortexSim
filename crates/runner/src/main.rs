//! cortexsim-run: boot app-3h on the AC-M6-B01 board model and report.
//!
//! cortexsim-run <elf | --flash-image bin> [--ms N] [--eeprom FILE] [--no-stop-on-strict] [--no-host]
//!          [--log-usart2 FILE] [--watch HEXADDR]
//! cortexsim-run --board <meb1|mb4|mb4a|mb5|mb5a|rmb1|vb4|za1> <elf | transfer file> ...: see product.rs

mod product;

use cortexsim_core::cpu::Memory;
use cortexsim_core::mcu::Stop;
use cortexsim_purifier::board::{Board, Options};
use std::time::Instant;

fn main() {
    let args: Vec<String> = std::env::args().collect();
    if args.iter().any(|a| a == "--board") {
        return product::run(&args[1..]);
    }
    let mut elf = None;
    let mut ms = 5000u64;
    let mut opts = Options::default();
    let mut stop_on_strict = true;
    let mut log2 = None;
    let mut defmt = false;
    let mut flash_image = false;
    let mut watch: Vec<u32> = Vec::new();
    let mut i = 1;
    while i < args.len() {
        match args[i].as_str() {
            "--ms" => {
                i += 1;
                ms = args[i].parse().expect("--ms N");
            }
            "--eeprom" => {
                i += 1;
                opts.eeprom = Some(std::fs::read(&args[i]).expect("eeprom image"));
            }
            "--no-stop-on-strict" => stop_on_strict = false,
            // Benchmark aid: no MIIO host (nobody answers on USART1).
            "--no-host" => opts.host_step_ms = 0,
            "--flash-image" => flash_image = true,
            "--defmt" => defmt = true,
            "--bench-fan" => opts.fan = cortexsim_purifier::devices::fan::FanParams::bench_3h(),
            "--watch" => {
                i += 1;
                watch.push(u32::from_str_radix(args[i].trim_start_matches("0x"), 16).expect("hex address"));
            }
            "--log-usart2" => {
                i += 1;
                log2 = Some(args[i].clone());
            }
            a => elf = Some(a.to_string()),
        }
        i += 1;
    }
    let elf = elf.expect("usage: cortexsim-run <elf> [--ms N]");
    let bytes = std::fs::read(&elf).expect("read elf");
    let mut b = if flash_image { Board::from_flash_image(&bytes, opts) } else { Board::new(&bytes, opts) }.expect("board");
    b.mcu.stop_on_strict = stop_on_strict;
    for w in &watch {
        b.mcu.sys.swd.add_watch(1, *w, 4);
    }
    if std::env::var("PEMU_EXC_LOG").is_ok() {
        b.mcu.cpu.exc_log = Some(Vec::new());
    }
    if let Ok(v) = std::env::var("PEMU_STEP_FROM") {
        let from: u64 = v.parse().unwrap();
        let until = from;
        let mut h = |_: &cortexsim_core::system::System, _: u64| -> Result<Option<u64>, ()> { Ok(None) };
        let st = b.mcu.run_until(until, &mut h);
        println!("stepping from {} ({:?})", b.mcu.now(), st);
        for _ in 0..200 {
            let r = b.mcu.cpu.regs.r;
            println!("{:>8} {:<70} r0 {:08x} r1 {:08x} r2 {:08x} r3 {:08x} r4 {:08x} r5 {:08x} r12 {:08x} sp {:08x}", b.mcu.now(), b.describe(r[15] & !1).chars().take(70).collect::<String>(), r[0], r[1], r[2], r[3], r[4], r[5], r[12], r[13]);
            if b.mcu.step() == 0 || b.mcu.sys.strict_errors() > 0 { break; }
        }
        return;
    }
    let rfid_log = std::env::var("PEMU_RFID_LOG").is_ok();
    if rfid_log {
        b.rfid.borrow_mut().reg_log = Some(Vec::new());
    }
    if std::env::var("PEMU_PROFILE").is_ok() {
        b.mcu.profile = Some(Default::default());
    }
    let t0 = Instant::now();
    let end_ms = ms;
    let mut stop = b.run_ms(ms);
    while let Stop::Watch(a, _) = stop {
        let r = &b.mcu.cpu.regs.r;
        println!("watch {:#x} written, now {:#010x}; pc {} r0-3 {:#x} {:#x} {:#x} {:#x} lr {}", a, b.mcu.mem.read32(a & !3), b.describe(r[15] & !1), r[0], r[1], r[2], r[3], b.describe(r[14] & !1));
        b.mcu.resume_watch();
        let left = end_ms.saturating_sub(b.now_ms());
        stop = b.run_ms(left.max(1));
    }
    let wall = t0.elapsed();
    let st = b.mcu.stats;
    println!("stop: {:?}", stop);
    match &stop {
        Stop::Fault { pc, .. } => println!("  at {}", b.describe(*pc)),
        Stop::Strict(_) => println!("  pc {}", b.describe(b.mcu.cpu.regs.r[15] & !1)),
        _ => {}
    }
    println!("virtual: {} ms   wall: {:.3} s   ratio: {:.2}x real time", b.now_ms(), wall.as_secs_f64(), b.now_ms() as f64 / 1000.0 / wall.as_secs_f64());
    println!("cycles: executed {} slept {} slices {}  MIPS {:.1}", st.executed, st.slept, st.slices, st.executed as f64 / wall.as_secs_f64() / 1e6);
    let cpu = &b.mcu.cpu;
    if cpu.still != cortexsim_core::cpu::StillRounds::Off {
        println!("still rounds: {} ({} instructions)", cpu.still_rounds, cpu.still_instructions);
    }
    let errs = b.mcu.sys.strict.errors.borrow();
    println!("pc: {}  lr: {}  sp: {:#x}", b.describe(b.mcu.cpu.regs.r[15] & !1), b.describe(b.mcu.cpu.regs.r[14] & !1), b.mcu.cpu.regs.r[13]);
    if std::env::var("PEMU_DUMP_SP").is_ok() {
        let sp = b.mcu.cpu.regs.r[13];
        for k in 0..16u32 {
            print!("{:#010x} ", b.mcu.mem.read32(sp + 4 * k));
        }
        println!();
    }
    if let Some(l) = &b.mcu.cpu.exc_log {
        println!("exceptions: {}", l.len());
        for (irq, pc, sp) in l.iter().rev().take(24).rev() {
            println!("  {:>6} pc {} sp {:#x}", irq, b.describe(pc & !1), sp);
        }
    }
    let sys = b.mcu.sys.clone();
    let rd = |a: u32| sys.p.read(&sys, a, 4);
    println!("RCC CR {:#010x} PLLCFGR {:#010x} CFGR {:#010x} APB1ENR {:#010x} APB2ENR {:#010x} clocks {:?}", rd(0x40023800), rd(0x40023804), rd(0x40023808), rd(0x40023840), rd(0x40023844), cortexsim_core::st::Clocks::from(sys.p.soc.clocks.borrow().current()));
    println!("NVIC ISER {:#010x} {:#010x} {:#010x} ISPR {:#010x} {:#010x} {:#010x} primask {} basepri {:#x}", rd(0xE000E100), rd(0xE000E104), rd(0xE000E108), rd(0xE000E200), rd(0xE000E204), rd(0xE000E208), b.mcu.cpu.regs.primask, b.mcu.cpu.regs.basepri);
    for (name, base) in [("DMA1", 0x4002_6000u32), ("DMA2", 0x4002_6400)] {
        print!("{name} LISR {:#x} HISR {:#x}", rd(base), rd(base + 4));
        for n in 0..8 {
            let sb = base + 0x10 + 0x18 * n;
            if rd(sb) != 0 {
                print!("  S{n} CR {:#x} NDTR {} PAR {:#x} M0AR {:#x}", rd(sb), rd(sb + 4), rd(sb + 8), rd(sb + 12));
            }
        }
        println!();
    }
    println!("TIM2 CR1 {:#x} DIER {:#x} SR {:#x} CNT {:#x} PSC {} ARR {:#x} CCR1 {:#x} CCR2 {:#x}", rd(0x40000000), rd(0x4000000C), rd(0x40000010), rd(0x40000024), rd(0x40000028), rd(0x4000002C), rd(0x40000034), rd(0x40000038));
    println!("strict errors: {}", errs.len());
    for e in errs.iter().take(20) {
        println!("  {:?} {} {:#010x} at cycle {}", e.kind, if e.write { "write" } else { "read" }, e.addr, e.at);
    }
    if errs.len() > 20 {
        // Distinct addresses, by 1 KiB block (one peripheral each on the F4).
        let mut by: std::collections::BTreeMap<u32, std::collections::BTreeSet<u32>> = Default::default();
        for e in errs.iter() {
            by.entry(e.addr & !0x3FF).or_default().insert(e.addr);
        }
        for (block, addrs) in by {
            let list: Vec<String> = addrs.iter().take(12).map(|a| format!("{:#x}", a - block)).collect();
            println!("  block {block:#010x}: {} addresses, offsets {}", addrs.len(), list.join(" "));
        }
    }
    for (ns, why) in &b.reset_log {
        println!("reset at {:.3} ms: {why}", *ns as f64 / 1e6);
    }
    drop(errs);
    println!("trace: {:016x} ({} events)", b.trace.hash, b.trace.events);
    println!("miio lines: {}  polls answered: {}", b.host.lines.len(), b.host.polls);
    for (t, l) in b.host.lines.iter().take(12) {
        println!("  {t:>6} ms  {l}");
    }
    if rfid_log {
        let r = b.rfid.borrow();
        println!("rfid nacked starts {} resets {} transceives {}", r.nacked_starts, r.resets, r.transceives);
        drop(r);
        for (ps, w, r, v) in b.rfid.borrow().reg_log.as_ref().unwrap().iter().take(400) {
            println!("rfid {:>10.3} ms {} {:#04x} {:#04x}", *ps as f64 / 1e9, if *w { "W" } else { "R" }, r, v);
        }
    }
    if let Some(p) = b.mcu.profile.take() {
        // Instructions per function (symbol of the chunk's first PC).
        let mut by: std::collections::HashMap<String, u64> = Default::default();
        let total: u64 = p.values().sum();
        for (pc, n) in p {
            let d = b.describe(pc);
            let name = d.split('<').nth(1).map(|x| x.split('+').next().unwrap_or(x).to_string()).unwrap_or(d);
            *by.entry(name).or_default() += n;
        }
        let mut v: Vec<_> = by.into_iter().collect();
        v.sort_by(|a, b| b.1.cmp(&a.1));
        println!("profile: {} instructions", total);
        for (name, n) in v.iter().take(30) {
            println!("  {:>11} {:5.1}%  {}", n, *n as f64 * 100.0 / total as f64, name);
        }
    }
    if defmt {
        let t = cortexsim_purifier::defmt::Table::from_elf(&bytes).expect("defmt table");
        let data: Vec<u8> = b.serial[2].iter().map(|x| x.1).collect();
        for l in t.decode_stream(&data) {
            println!("defmt: {l}");
        }
    }
    if let Some(p) = log2 {
        let data: Vec<u8> = b.serial[2].iter().map(|x| x.1).collect();
        std::fs::write(p, data).expect("write usart2 log");
    }
    {
        let f = b.fan.borrow();
        println!("fan: clock {} Hz  episodes {}  fg pulses {}  rpm {:.0}  last start {} us stop {} us  brake edges {}", f.clock_hz(), f.run_episodes, f.fg_pulses, f.rpm(), f.last_start_us, f.last_stop_us, f.brake_edges);
    }
    println!("usart bytes: 1={} 2={} 6={}", b.serial[1].len(), b.serial[2].len(), b.serial[6].len());
}
