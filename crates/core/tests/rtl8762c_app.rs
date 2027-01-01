//! Builds probes/rtl8762c-app and runs it the way a board simulator would:
//! through the boot sequence, on the ROM stand-ins, with a wire on UART0.
//! It checks the emulator against its own description; no silicon has
//! confirmed either.

#![cfg(feature = "rtl8762c")]

#[allow(dead_code)]
#[path = "../../../probes/rtl8762c-app/src/plan.rs"]
mod plan;

use cortexsim_core::cpu::Memory;
use cortexsim_core::mcu::Stop;
use cortexsim_core::rtl8762c::app::{App, Profile};
use cortexsim_core::rtl8762c::image::StartState;
use cortexsim_core::rtl8762c::os::Owner;
use cortexsim_core::rtl8762c::report::{self, Options};
use cortexsim_core::rtl8762c::rom::RomTable;
use plan::*;
use std::path::PathBuf;
use std::process::Command;
use std::sync::OnceLock;

const TARGET: &str = "thumbv7em-none-eabihf";
const MS: u64 = 1_000_000;

/// The image, or None (with a message) without the target. Built once.
fn image() -> Option<&'static [u8]> {
    static IMAGE_BYTES: OnceLock<Option<Vec<u8>>> = OnceLock::new();
    IMAGE_BYTES.get_or_init(build).as_deref()
}
fn build() -> Option<Vec<u8>> {
    let rustc = std::env::var("RUSTC").unwrap_or_else(|_| "rustc".into());
    let has = |o: std::process::Output| PathBuf::from(String::from_utf8_lossy(&o.stdout).trim()).is_dir();
    if !Command::new(rustc).args(["--print", "target-libdir", "--target", TARGET]).output().is_ok_and(has) {
        eprintln!("SKIPPED: the Rust target {TARGET} is not installed");
        return None;
    }
    let dir = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../probes/rtl8762c-app");
    let out = dir.join("../../target/probes/rtl8762c-app");
    let st = Command::new(env!("CARGO"))
        .args(["build", "--release", "--offline", "-j2", "--target", TARGET, "--target-dir"])
        .arg(&out)
        .current_dir(&dir)
        .env_remove("RUSTFLAGS")
        .env_remove("CARGO_ENCODED_RUSTFLAGS")
        .status()
        .expect("cargo");
    assert!(st.success(), "the application does not build");
    let elf = std::fs::read(out.join(TARGET).join("release/probe-rtl8762c-app")).unwrap();
    // The loadable segments from the image's start on.
    let w = |o: usize| u32::from_le_bytes(elf[o..o + 4].try_into().unwrap()) as usize;
    let h = |o: usize| u16::from_le_bytes(elf[o..o + 2].try_into().unwrap()) as usize;
    let mut d = Vec::new();
    for p in (0..h(44)).map(|i| w(28) + i * h(42)) {
        let (kind, from, at, len) = (w(p), w(p + 4), w(p + 12), w(p + 16));
        if kind == 1 && len > 0 && at >= IMAGE as usize {
            let o = at - IMAGE as usize;
            d.resize(d.len().max(o + len), 0);
            d[o..o + len].copy_from_slice(&elf[from..from + len]);
        }
    }
    Some(d)
}

fn table() -> RomTable {
    // With the notes a real table may carry, and a line that is no ROM.
    let mut t: String = FUNCTIONS.iter().map(|(n, a)| format!("{a:#x} {n} calls=1 boot\n")).collect();
    t += "0x2000000 nowhere\n";
    RomTable::parse(&t, 0x6_0000).unwrap()
}
const PROFILE: &str = "
    stack 0x202C00
    heap 0x20C000 0x214000
    hook 0x201000
    hook 0x201004
    ram8 0x201008 1        # normal start
    default_vector 0x30F01
    irq_record 0 1 2
    stub made_up 77
    bind nameless_1 service_add
    bind nameless_2 memory_allocate
";
fn profile() -> Profile {
    Profile::parse(PROFILE).unwrap()
}
fn app() -> Option<App> {
    Some(App::new(image()?, IMAGE, &table(), &profile(), None).unwrap())
}
#[track_caller]
fn run(a: &mut App, ns: u64) {
    let s = a.run_until(ns);
    assert_eq!(s, Stop::Reached);
}
fn get(a: &App, slot: u32) -> u32 {
    a.mcu.mem.read32(REPORT + 4 * slot)
}

#[test]
fn the_application_reaches_its_main_loop() {
    let Some(mut a) = app() else { return };
    run(&mut a, 20 * MS);
    let is = |s: u32, v: u32, what: &str| assert_eq!(get(&a, s), v, "{what}");
    is(STATE_FIRST, u32::MAX, "state word before");
    is(STATE_AFTER, 0x0F0F_0004, "state word written");
    is(MADE_UP, 77, "constant answer from the profile");
    is(EMPTY, 0, "nothing in the queue");
    is(ITEMS, 1, "one item");
    is(ITEM_SUM, 41, "parameter 7 and the item");
    is(PING, 41, "the more urgent task ran first");
    is(FULL, 0, "no room");
    is(TAKE_TIMEOUT, 0, "gave up");
    // Waits end on a tick: the counter has just started over.
    for s in [TIMEOUT_TICKS, DELAY_TICKS] {
        assert!((39_000..40_000).contains(&get(&a, s)), "slot {s}: {}", get(&a, s));
    }
    is(FLOAT_ERRORS, 0, "floating point across task switches");
    let os = a.os.borrow();
    assert_eq!(os.stubbed["made_up"], (77, 1));
    assert_eq!(os.tasks.iter().filter(|t| t.owner == Owner::Application && t.wait.is_some()).count(), 2, "both tasks wait");
    is(NEVER_STORED, 1, "nothing stored yet");
    is(SERVICE_NUMBER, 1, "first service");
    assert!((0x20_C000..0x21_4000).contains(&get(&a, MEMORY)));
    assert_eq!((os.pads[&26].function, os.pads[&27].setup), (Some(0x23), Some([1, 1, 1, 0, 1])));
    assert!(a.mcu.sys.strict.errors.borrow().is_empty());
}

#[test]
fn messages_on_the_wire_are_echoed_with_real_timing() {
    let Some(mut a) = app() else { return };
    run(&mut a, 20 * MS);
    assert_eq!(a.uart_baud(), 115_183);
    // Shorter, exactly as long and longer than a block of the DMA.
    let mut at = 20 * MS;
    for n in [1u8, 5, 23, 63, 0] {
        let msg: Vec<u8> = (0..if n == 0 { 40 } else { n }).map(|i| i.wrapping_mul(7).wrapping_add(n)).collect();
        a.uart_send(at, &msg);
        run(&mut a, at + 20 * MS);
        let out = a.uart_take();
        let bytes: Vec<u8> = out.iter().map(|b| b.1.wrapping_sub(1)).collect();
        assert_eq!(bytes, msg);
        // 86.8 us a frame: the echo starts after the message and a quiet
        // time of two frames.
        let frame = 86_818;
        let first = out[0].0 - at;
        let least = (u64::from(msg.len() as u32) + 2 + 1) * frame;
        assert!((least..least + 60_000).contains(&first), "{first} {least}");
        assert!(out.windows(2).all(|w| w[1].0 - w[0].0 >= frame - 100), "bytes overlap");
        at += 20 * MS;
    }
    // A whole block ends with the DMA's own interrupt.
    a.uart_send(at, &[9; 64]);
    run(&mut a, at + 20 * MS);
    assert_eq!(get(&a, DMA_BLOCKS), 1);
    assert_eq!(get(&a, REFUSED_WAIT), 0);
    assert_eq!(get(&a, FLOAT_ERRORS), 0);
    assert_eq!(*a.mcu.sys.p.rtl.handshakes.borrow(), [(1, cortexsim_core::rtl8762c::Req::Uart0Rx)]);
}

#[test]
fn a_reset_boots_again_and_keeps_flash_and_stored_data() {
    let Some(mut a) = app() else { return };
    a.drive(3, Some(true));
    run(&mut a, 20 * MS);
    let first = get(&a, BOOTS);
    a.set_reset(true);
    run(&mut a, 50 * MS);
    assert_eq!(a.ns(), 50 * MS);
    a.uart_send(30 * MS, &[1]); // lost
    a.set_reset(false);
    assert_eq!(a.ns(), 50 * MS);
    assert!(a.level(3), "the pin is still driven");
    run(&mut a, 70 * MS);
    assert_eq!(get(&a, STATE_FIRST), 0x0F0F_0004, "written before the reset");
    assert_eq!(get(&a, BOOTS), first.wrapping_add(1) & 0xFF | first & !0xFF);
    a.uart_send(70 * MS, &[5]);
    run(&mut a, 80 * MS);
    let out = a.uart_take();
    assert_eq!((out.len(), out[0].1), (1, 6));
    assert!((70 * MS..80 * MS).contains(&out[0].0));
    // The area can be carried into another run.
    let nv = a.nv();
    let mut b = App::new(image().unwrap(), IMAGE, &table(), &profile(), Some(nv)).unwrap();
    run(&mut b, 20 * MS);
    assert_eq!(get(&b, BOOTS) & 0xFF, (first & 0xFF) + 2 & 0xFF);
}

#[test]
fn the_host_can_stand_in_for_the_stack_and_two_runs_agree() {
    let Some(mut a) = app() else { return };
    let mut b = app().unwrap();
    for m in [&mut a, &mut b] {
        run(m, 20 * MS);
        assert!(m.post(0, &[1, 0, 0, 0, 2, 0, 0, 0]));
        assert!(!m.post(0, &[1]), "wrong size");
        assert!(!m.post(5, &[1]), "no such queue");
        m.uart_send(21 * MS, b"abc");
        run(m, 40 * MS);
        assert_eq!((get(m, ITEMS), get(m, ITEM_SUM)), (2, 41 + 9));
    }
    assert_eq!(a.uart_take(), b.uart_take());
    assert_eq!(a.mcu.stats.executed, b.mcu.stats.executed);
}

#[test]
fn the_profile_posts_items_at_their_time() {
    let Some(img) = image() else { return };
    let start = |line: &str| App::new(img, IMAGE, &table(), &Profile::parse(&format!("{PROFILE}\n{line}")).unwrap(), None).unwrap();
    let mut a = start("post 20 0 1 0 0 0 2 0 0 0");
    let mut b = app().unwrap();
    run(&mut a, 19 * MS);
    run(&mut b, 19 * MS);
    let before = get(&b, ITEMS);
    assert_eq!(get(&a, ITEMS), before);
    run(&mut a, 25 * MS);
    run(&mut b, 25 * MS);
    assert_eq!((get(&a, ITEMS), get(&b, ITEMS)), (before + 1, before));
    // Another size, or a queue that is not there: the run says so.
    for line in ["post 20 0 1", "post 20 7 1 0 0 0 2 0 0 0"] {
        let mut a = start(line);
        assert_ne!(a.run_until(25 * MS), Stop::Reached, "{line}");
    }
}

#[test]
fn the_service_task_calls_the_application() {
    let Some(mut a) = app() else { return };
    run(&mut a, 200 * MS);
    // Created after some 8 ms, then every 10.
    assert_eq!(get(&a, TIMER_RUNS), 19);
    let f = get(&a, CALLBACK);
    a.call(f, [1, 2, 3, 4]);
    run(&mut a, 201 * MS);
    assert_eq!(get(&a, CALLED_WITH), 0x0403_0201);
    assert_eq!(a.os.borrow().calls_made, 20);
    // The same from the profile, at its time.
    let p = Profile::parse(&format!("{PROFILE}\ncall 50 {f:#x} 9 8")).unwrap();
    let mut b = App::new(image().unwrap(), IMAGE, &table(), &p, None).unwrap();
    run(&mut b, 49 * MS);
    assert_eq!(get(&b, CALLED_WITH), 0);
    run(&mut b, 52 * MS);
    assert_eq!(get(&b, CALLED_WITH), 0x0809);
}

#[test]
fn the_report_says_where_it_stopped_and_nothing_of_the_image() {
    let Some(img) = image() else { return };
    let o = Options { at: IMAGE, start: StartState::default(), ms: 20, go_on: false, cache_ram: false };
    let ok = report::run(img, &table(), Some(&profile()), &o);
    for want in ["stop: time is up", "scheduler: running", "waits for an item in queue 0", "made_up x1", "1 lines with an address outside", "UART0: 115183 Bd"] {
        assert!(ok.contains(want), "{want}\n{ok}");
    }
    // Without its answer the unknown function stops the run.
    let mut p = profile();
    p.stubs.clear();
    let s = report::run(img, &table(), Some(&p), &o);
    assert!(s.contains("stop: call of missing ROM function 0x00001000, name made_up"), "{s}");
    assert!(s.contains("scheduler: not started"), "{s}");
    assert!(!s.contains("main") && !s.contains("link"), "text of the image");
    // Without the layout of the interrupt record its function refuses.
    p = profile();
    p.irq_record = None;
    let s = report::run(img, &table(), Some(&p), &o);
    assert!(s.contains("name irq_configure\nreason: where the fields"), "{s}");
    // Without a profile there is no stack to start on.
    let s = report::run(img, &table(), None, &o);
    assert!(s.contains("it needs a profile"), "{s}");
    let s = report::run(&img[4..], &table(), Some(&p), &o);
    assert!(s.contains("image: refused, made for another chip type"), "{s}");
}

#[test]
fn profiles_with_mistakes_name_the_line() {
    let good = "stack 0x202C00\nheap 0x20C000 0x214000\n";
    assert!(Profile::parse(good).is_ok());
    for bad in ["stack", "ram8 0x200000 256", "tick_ms 0", "returns queue_receive 1", "returns nobody 1", "returns nv_load 1", "bind x nobody", "call 1", "call 1 2 3 4 5 6 7", "post 1 0", "post 1 0 256", "what 1", "hook 12z"] {
        let e = Profile::parse(&format!("{good}{bad}")).unwrap_err();
        assert_eq!(e, "profile line 3: not understood", "{bad}");
    }
    assert!(Profile::parse("stack 0x202C00").is_err());
    assert!(Profile::parse(&format!("{good}returns nv_store 1")).is_ok());
}
