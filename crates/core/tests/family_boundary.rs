//! No module outside a family names that family: its module, its state on the
//! bus (`p.f0`) or its variant of `chip::Family`. The places that may name all
//! of them are the registry (`family.rs`) and the chip descriptions
//! (`chip/`). A family names no other family.
//!
//! New code of this repository.

use std::path::Path;

/// (module, field of `Peripherals` that holds its state, variant of `Family`)
const FAMILIES: [(&str, &str, &str); 4] =
    [("f4", "f4", "Stm32F4"), ("f0", "f0", "Stm32F0"), ("gd32f30x", "gd", "Gd32F30x"), ("rtl8762c", "rtl", "Rtl8762c")];

/// What still names a family from outside, by file.
const EXCEPTIONS: &[(&str, &[&str])] = &[
    // The instance's state: every bus has the four, and builds them.
    ("peripherals/mod.rs", &[
        "pub f4: crate::f4::F4Hub", "pub f0: crate::f0::F0Hub", "pub gd: crate::gd32f30x::Shared",
        "pub rtl: crate::rtl8762c::Shared", "f0: crate::f0::F0Hub::new(None)",
    ]),
    ("peripherals/chip_bus.rs", &["f0: crate::f0::F0Hub::new(Some(chip))", "rtl: crate::rtl8762c::Shared::new(Some(chip))"]),
    // The ARMv6-M interpreter reads the F0's bus state, until the board and
    // host interface gives it a neutral one.
    ("cpu/v6m.rs", &[
        "p.f0.mem_mode", "p.f0.flash_busy_until", "p.f0.bus_error", "p.f0.option_read", "p.f0.event",
        "crate::f0::flash::SYSMEM_BASE", "crate::f0::exti::asserts",
    ]),
    // The runner's public surface carries the RTL8762C's ROM calls.
    ("mcu.rs", &["crate::rtl8762c::rom::RomStop", "crate::rtl8762c::rom::RomHooks"]),
];

fn code(line: &str) -> &str {
    line.split("//").next().unwrap()
}

/// The fields a destructuring pattern of `Peripherals` takes apart.
fn destructured(code: &str) -> Vec<&str> {
    let Some(at) = code.find("Peripherals {") else { return Vec::new() };
    let lead = &code[..at];
    // A literal has its `=` before the name, a pattern after the braces.
    if !lead.rfind("let ").is_some_and(|l| !lead[l..].contains('=')) {
        return Vec::new();
    }
    let inner = code[at..].split(['{', '}']).nth(1).unwrap_or("");
    inner.split(',').map(|f| f.split(':').next().unwrap().trim().trim_start_matches("ref ")).collect()
}

/// The families `line` names, comments aside. "Family::" stands for a use of
/// the enum that does not say which.
fn named(line: &str) -> Vec<&'static str> {
    let ident = |c: char| c.is_ascii_alphanumeric() || c == '_';
    let code = code(line);
    // A group names its modules without `::` beside them.
    let group = code.contains("crate::{") || code.contains("super::{");
    let word_at = |word: &str, fits: &dyn Fn(&str, &str) -> bool| {
        code.match_indices(word).any(|(at, m)| {
            let (before, after) = (&code[..at], &code[at + m.len()..]);
            !before.ends_with(ident) && !after.starts_with(ident) && fits(before, after)
        })
    };
    let fields = destructured(code);
    let mut found = Vec::new();
    for (module, field, _) in FAMILIES {
        if word_at(module, &|before, after| group || before.ends_with("::") || after.starts_with("::"))
            || word_at(field, &|before, _| before.ends_with('.'))
            || fields.contains(&field)
        {
            found.push(module);
        }
    }
    for (at, m) in code.match_indices("Family") {
        let after = &code[at + m.len()..];
        if code[..at].ends_with(ident) || after.starts_with(ident) {
            continue;
        }
        let which = match after.strip_prefix("::") {
            Some(rest) => {
                let variant: String = rest.chars().take_while(|&c| ident(c)).collect();
                FAMILIES.iter().find(|f| f.2 == variant).map_or("Family::", |f| f.0)
            }
            // Renamed, its variants no longer show the word.
            None if after.starts_with(" as ") => "Family::",
            None => continue,
        };
        if !found.contains(&which) {
            found.push(which);
        }
    }
    found
}

/// The lines of a source, a wrapped `use` or destructuring `let` joined into
/// one, each with the number it starts at.
fn statements(text: &str) -> Vec<(usize, String)> {
    let lines: Vec<&str> = text.lines().collect();
    let mut out = Vec::new();
    let mut n = 0;
    while n < lines.len() {
        let next = lines.get(n + 1).copied().unwrap_or("");
        if lines[n] == "#[cfg(test)]" && next.starts_with("mod ") && next.ends_with('{') {
            break;
        }
        let start = n;
        let mut joined = code(lines[n]).to_string();
        n += 1;
        let t = joined.trim_start();
        let wraps = ["use ", "pub use ", "pub(crate) use "].iter().any(|u| t.starts_with(u))
            || (t.starts_with("let ") && t.contains("Peripherals {"));
        while wraps && !joined.contains(';') && n < lines.len() {
            joined.push(' ');
            joined.push_str(code(lines[n]).trim());
            n += 1;
        }
        // `crate::{ f4, }` reads like the unwrapped group.
        out.push((start + 1, joined.replace("{ ", "{")));
    }
    out
}

/// The sources under `dir`, without test files and inline test modules:
/// (path from `src`, line number, line).
fn sources(src: &Path, dir: &Path, out: &mut Vec<(String, usize, String)>) {
    for entry in std::fs::read_dir(dir).expect("sources") {
        let path = entry.expect("entry").path();
        if path.is_dir() {
            sources(src, &path, out);
            continue;
        }
        let file = path.strip_prefix(src).unwrap().to_str().unwrap().replace('\\', "/");
        if file.ends_with("tests.rs") {
            continue;
        }
        let text = std::fs::read_to_string(&path).expect("source");
        out.extend(statements(&text).into_iter().map(|(n, line)| (file.clone(), n, line)));
    }
}

fn all_sources() -> Vec<(String, usize, String)> {
    let src = Path::new(env!("CARGO_MANIFEST_DIR")).join("src");
    let mut out = Vec::new();
    sources(&src, &src, &mut out);
    assert!(out.len() > 1000);
    out
}

#[test]
fn only_the_registry_and_the_chips_name_the_families() {
    let mut found = Vec::new();
    let mut unused: Vec<(&str, &str)> = EXCEPTIONS.iter().flat_map(|(f, all)| all.iter().map(move |e| (*f, *e))).collect();
    for (file, n, mut line) in all_sources() {
        let top = file.split(['/', '.']).next().unwrap();
        if top == "chip" || top == "family" || FAMILIES.iter().any(|f| f.0 == top) {
            continue;
        }
        for &(at, allowed) in EXCEPTIONS.iter().filter(|(f, _)| *f == file).flat_map(|(f, all)| all.iter().map(move |e| (*f, *e))).collect::<Vec<_>>().iter() {
            if line.contains(allowed) {
                unused.retain(|u| *u != (at, allowed));
                line = line.replace(allowed, "");
            }
        }
        found.extend(named(&line).iter().map(|f| format!("{file}:{n}: {f}")));
    }
    assert!(found.is_empty(), "named from outside:\n{}", found.join("\n"));
    assert!(unused.is_empty(), "exceptions no longer needed: {unused:?}");
}

#[test]
fn no_family_names_another() {
    let mut found = Vec::new();
    for (file, n, line) in all_sources() {
        let top = file.split('/').next().unwrap();
        if !FAMILIES.iter().any(|f| f.0 == top) {
            continue;
        }
        let others = named(&line).into_iter().filter(|f| *f != top);
        found.extend(others.map(|f| format!("{file}:{n}: {f}")));
    }
    assert!(found.is_empty(), "a family names another:\n{}", found.join("\n"));
}

#[test]
fn the_scanner_sees_a_family_however_it_is_named() {
    assert_eq!(named("if self.rtl.on {}"), ["rtl8762c"]);
    assert_eq!(named("sys.p.f0.event.take()"), ["f0"]);
    assert_eq!(named("sys.p.gd.en[0]"), ["gd32f30x"]);
    assert_eq!(named("use crate::f4;"), ["f4"]);
    assert_eq!(named("use crate::{soc, f4};"), ["f4"]);
    assert_eq!(named("Box::new(f4::rcc::Rcc::new())"), ["f4"]);
    assert_eq!(named("crate::gd32f30x::adapt(d)"), ["gd32f30x"]);
    assert_eq!(named("c.family == Family::Stm32F0"), ["f0"]);
    assert_eq!(named("Family::Stm32F4 => 1, Family::Gd32F30x => 2,"), ["f4", "gd32f30x"]);
    assert_eq!(named("use crate::chip::Family::{self, Stm32F0};"), ["Family::"]);
    assert_eq!(named("use crate::chip::Family as F;"), ["Family::"]);
    assert_eq!(named("let Peripherals { f0, .. } = ps;"), ["f0"]);
    assert_eq!(named("let Peripherals { ref gd, rtl: r, .. } = *ps;"), ["gd32f30x", "rtl8762c"]);
    assert!(named("let p = Peripherals { f0: hub, bus };").is_empty());
    let joined = |text: &str| statements(text).iter().flat_map(|(_, l)| named(l)).collect::<Vec<_>>();
    assert_eq!(joined("use crate::{\n    f4,\n    soc,\n};\n"), ["f4"]);
    assert_eq!(joined("let Peripherals {\n    rtl,\n    ..\n} = ps;\n"), ["rtl8762c"]);
    assert_eq!(statements("use a::{\n b,\n};\nfn f() {}\n")[1].0, 4);
    assert!(named("pub mod f4; let f0 = 1; sys.p.f4_dma_next(); x.gdb; self.family").is_empty());
    assert!(named("/// See `crate::f4` and `p.rtl`.").is_empty());
    assert!(named("use crate::family::Policies; crate::chip::Model::F4(b)").is_empty());
}
