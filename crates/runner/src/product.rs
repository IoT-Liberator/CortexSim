//! `cortexsim-run --board <meb1|mb4|mb4a|mb5|mb5a|rmb1|vb4|za1> <elf | transfer file>`: the
//! boards of the other purifiers. An ELF is loaded as such, anything else
//! is taken for a transfer file.
//!
//! [--ms N] [--ask MS LINE] [--pms-control] [--no-stop-on-strict] [--log UART FILE] [--frame FILE.png]

use cortexsim_purifier::board::AfterReset;
use cortexsim_purifier::devices::ssd1327::png_gray8;
use cortexsim_purifier::product::{Display, Product, ProductBoard, ProductOptions};

pub fn run(args: &[String]) {
    let (mut id, mut file, mut ms, mut strict) = (None, None, 5000u64, true);
    let (mut asks, mut log, mut frame) = (Vec::<(u64, String)>::new(), None, None);
    let mut opts = ProductOptions { after_reset: AfterReset::Boot, ..Default::default() };
    let mut it = args.iter().cloned();
    while let Some(a) = it.next() {
        let mut next = || it.next().unwrap_or_else(|| panic!("{a} needs a value"));
        match a.as_str() {
            "--board" => id = Some(next()),
            "--ms" => ms = next().parse().expect("--ms N"),
            "--ask" => asks.push((next().parse().expect("--ask MS LINE"), next())),
            "--pms-control" => opts.pms_control = true,
            "--no-stop-on-strict" => strict = false,
            "--log" => log = Some((next().parse::<usize>().expect("--log UART FILE"), next())),
            "--frame" => frame = Some(next()),
            _ => file = Some(a),
        }
    }
    let product = id.as_deref().and_then(Product::by_id).expect("--board meb1, mb4, mb4a, mb5, mb5a, rmb1, vb4 or za1");
    let bytes = std::fs::read(file.expect("a firmware image")).expect("read image");
    let is_elf = bytes.starts_with(b"\x7fELF");
    let b = if is_elf { ProductBoard::new(product, &bytes, opts) } else { ProductBoard::from_transfer(product, &bytes, opts) };
    let mut b = b.expect("board");
    b.mcu.stop_on_strict = strict;
    asks.sort();
    let mut stop = cortexsim_core::mcu::Stop::Reached;
    for (at, line) in asks.into_iter().map(|(t, l)| (t, Some(l))).chain([(ms, None)]) {
        stop = b.run_ms(at.min(ms).saturating_sub(b.now_ms()));
        if stop != cortexsim_core::mcu::Stop::Reached {
            break;
        }
        b.host.queue.extend(line);
    }

    println!("{} on {}: {stop:?} at {} ms, pc {}", product.name, product.chip.name, b.now_ms(), b.describe(b.mcu.cpu.regs.r[15] & !1));
    println!("clocks: {:?}", cortexsim_core::st::Clocks::from(b.mcu.sys.p.soc.clocks.borrow().current()));
    let errors = b.mcu.sys.strict.errors.borrow();
    println!("strict errors: {}", errors.len());
    let mut seen = std::collections::BTreeMap::new();
    for e in errors.iter() {
        *seen.entry((e.addr, e.write, format!("{:?}", e.kind))).or_insert(0) += 1;
    }
    for ((addr, write, kind), n) in seen.iter().take(40) {
        println!("  {kind} {} {addr:#010x} x{n}", if *write { "write" } else { "read" });
    }
    for (ns, why) in &b.reset_log {
        println!("reset at {:.3} ms: {why}", *ns as f64 / 1e6);
    }
    println!("trace: {:016x} ({} events)", b.trace.hash, b.trace.events);
    println!("miio: {} lines, {} polls answered", b.host.lines.len(), b.host.polls);
    for (t, l) in b.host.lines.iter().filter(|l| l.1 != "get_down").take(60) {
        println!("  {t:>6} ms  {l}");
    }
    let f = b.fan.borrow();
    println!("fan: clock {} Hz, {:.0} rpm, {} starts, {} tach pulses, last start {} us, stop {} us", f.clock_hz(), f.rpm(), f.run_episodes, f.fg_pulses, f.last_start_us, f.last_stop_us);
    println!("display: on {}, (data, unknown commands, ignored) {:?}", b.display.on(), b.display.counts());
    println!("particle frames: {}", b.pms.borrow().frames_sent);
    let e = b.ee.borrow();
    println!("eeprom: {} bytes read, {} written", e.read_bytes, e.data_writes);
    if let Some(r) = &b.rfid {
        let r = r.borrow();
        println!("reader: {} exchanges, {} resets, {} refused starts", r.transceives, r.resets, r.nacked_starts);
    }
    if let Some(g) = &b.gas {
        let g = g.borrow();
        println!("gas: {} measurements, {} humidity commands, {} refused, {} unknown", g.measurements, g.compensations, g.nacks, g.unknown_commands);
    }
    println!("uart bytes: {:?}", b.serial.iter().map(Vec::len).collect::<Vec<_>>());
    if let Some((uart, path)) = log {
        std::fs::write(path, b.serial[uart].iter().map(|x| x.1).collect::<Vec<u8>>()).expect("write log");
    }
    if let Display::Digits(d) = &b.display {
        let d = d.borrow();
        println!("digits: brightness step {}, segments {:02x?}", d.level, d.ram);
    } else if let Some(path) = frame {
        std::fs::write(path, png_gray8(128, 96, &b.display.frame())).expect("write frame");
    }
}
