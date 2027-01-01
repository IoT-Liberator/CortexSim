//! No module outside a family names that family: its module, its state on the
//! bus (`p.f0`), its variant of `chip::Family` or `chip::Model`, or one of its
//! parts. The places that may name all
//! of them are the registry (`family.rs`) and the chip descriptions
//! (`chip/`). A family names no other family.
//!
//!
//! Not seen: a macro that builds a name, an alias of `Peripherals` or of a
//! family's type, a destructuring that lists every field instead of ending
//! in `..` or goes through `Self`, and a family reached through what another
//! function returns.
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
        "pub rtl: crate::rtl8762c::Shared",
    ]),
    ("peripherals/chip_bus.rs", &["ps.rtl = crate::rtl8762c::Shared::new(Some(chip))"]),
    // The runner's public surface carries the RTL8762C's ROM calls.
    ("mcu.rs", &["crate::rtl8762c::rom::RomStop", "crate::rtl8762c::rom::RomHooks"]),
];

fn code(line: &str) -> &str {
    line.split("//").next().unwrap()
}

/// (how a family's blocks and parts are written, its module)
const BLOCKS_AND_PARTS: [(&str, &str); 8] = [
    ("Model::F4", "f4"), ("Model::F0", "f0"), ("Model::Gd32F30x", "gd32f30x"), ("Model::Rtl", "rtl8762c"),
    ("STM32F412", "f4"), ("STM32F030", "f0"), ("GD32F303", "gd32f30x"), ("RTL8762C", "rtl8762c"),
];

/// The families whose state a pattern takes out of `Peripherals`, with the
/// line: in a `let`, a match arm, a parameter or nested in another. A pattern
/// is known by its last item, the rest `..`, which no literal ends with.
fn taken_apart(text: &str) -> Vec<(usize, &'static str)> {
    let code = text.lines().map(code).collect::<Vec<_>>().join("\n");
    let mut found = Vec::new();
    for (at, m) in code.match_indices("Peripherals {") {
        let mut depth = 0;
        let mut items = vec![String::new()];
        for c in code[at + m.len()..].chars() {
            match c {
                '}' if depth == 0 => break,
                '{' | '(' | '[' => depth += 1,
                '}' | ')' | ']' => depth -= 1,
                ',' if depth == 0 => {
                    items.push(String::new());
                    continue;
                }
                _ => {}
            }
            items.last_mut().unwrap().push(c);
        }
        let items: Vec<&str> = items.iter().map(|i| i.trim()).filter(|i| !i.is_empty()).collect();
        if items.last() != Some(&"..") {
            continue;
        }
        let line = code[..at].matches('\n').count() + 1;
        for item in items {
            let field = item.split(':').next().unwrap().trim().trim_start_matches("ref ").trim_start_matches("mut ");
            found.extend(FAMILIES.iter().filter(|f| f.1 == field).map(|f| (line, f.0)));
        }
    }
    found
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
    let mut found = Vec::new();
    for (module, field, _) in FAMILIES {
        if word_at(module, &|before, after| group || before.ends_with("::") || after.starts_with("::"))
            || word_at(field, &|before, _| before.ends_with('.'))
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
    for (written, module) in BLOCKS_AND_PARTS {
        if code.contains(written) && !found.contains(&module) {
            found.push(module);
        }
    }
    // A group, a glob or another name for `Model` hides which block is meant.
    if ["Model::{", "Model::*", "Model as "].iter().any(|w| code.contains(w)) {
        found.push("Model::");
    }
    found
}

/// A source with its inline test modules blanked, the lines kept.
fn without_test_modules(text: &str) -> String {
    let lines: Vec<&str> = text.lines().collect();
    let mut out = String::new();
    let mut inside = false;
    for (n, &line) in lines.iter().enumerate() {
        let next = lines.get(n + 1).copied().unwrap_or("");
        let test_only = line == "#[cfg(test)]" || line.starts_with("#[cfg(all(test,");
        inside |= test_only && next.contains("mod ") && next.ends_with('{');
        if !inside {
            out.push_str(line);
        }
        out.push('\n');
        // The module is at the margin, and so is the brace that ends it.
        inside &= line != "}";
    }
    out
}

/// The lines of a source, a wrapped `use` joined into one, each with the
/// number it starts at.
fn statements(text: &str) -> Vec<(usize, String)> {
    let lines: Vec<&str> = text.lines().collect();
    let mut out = Vec::new();
    let mut n = 0;
    while n < lines.len() {
        let start = n;
        let mut joined = code(lines[n]).to_string();
        n += 1;
        let t = joined.trim_start();
        let wraps = ["use ", "pub use ", "pub(crate) use "].iter().any(|u| t.starts_with(u));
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
/// (path from `src`, text).
fn sources(src: &Path, dir: &Path, out: &mut Vec<(String, String)>) {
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
        out.push((file, without_test_modules(&text)));
    }
}

fn all_sources() -> Vec<(String, String)> {
    let src = Path::new(env!("CARGO_MANIFEST_DIR")).join("src");
    let mut out = Vec::new();
    sources(&src, &src, &mut out);
    assert!(out.len() > 100);
    out
}

#[test]
fn only_the_registry_and_the_chips_name_the_families() {
    let mut found = Vec::new();
    let mut unused: Vec<(&str, &str)> = EXCEPTIONS.iter().flat_map(|(f, all)| all.iter().map(move |e| (*f, *e))).collect();
    for (file, text) in all_sources() {
        let top = file.split(['/', '.']).next().unwrap();
        if top == "chip" || top == "family" || FAMILIES.iter().any(|f| f.0 == top) {
            continue;
        }
        found.extend(taken_apart(&text).iter().map(|(n, f)| format!("{file}:{n}: {f}")));
        for (n, mut line) in statements(&text) {
            for &(at, all) in EXCEPTIONS.iter().filter(|(f, _)| *f == file) {
                for &allowed in all {
                    if line.contains(allowed) {
                        unused.retain(|u| *u != (at, allowed));
                        line = line.replace(allowed, "");
                    }
                }
            }
            found.extend(named(&line).iter().map(|f| format!("{file}:{n}: {f}")));
        }
    }
    assert!(found.is_empty(), "named from outside:\n{}", found.join("\n"));
    assert!(unused.is_empty(), "exceptions no longer needed: {unused:?}");
}

#[test]
fn no_family_names_another() {
    let mut found = Vec::new();
    for (file, text) in all_sources() {
        let top = file.split('/').next().unwrap();
        if !FAMILIES.iter().any(|f| f.0 == top) {
            continue;
        }
        let lines = statements(&text);
        let named = lines.iter().flat_map(|(n, line)| named(line).into_iter().map(move |f| (*n, f)));
        let others = named.chain(taken_apart(&text)).filter(|(_, f)| *f != top);
        found.extend(others.map(|(n, f)| format!("{file}:{n}: {f}")));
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
    let joined = |text: &str| statements(text).iter().flat_map(|(_, l)| named(l)).collect::<Vec<_>>();
    assert_eq!(joined("use crate::{\n    f4,\n    soc,\n};\n"), ["f4"]);
    assert_eq!(statements("use a::{\n b,\n};\nfn f() {}\n")[1].0, 4);
    assert!(named("pub mod f4; let f0 = 1; sys.p.dma_next(); x.gdb; self.family").is_empty());
    assert!(named("/// See `crate::f4` and `p.rtl`.").is_empty());
    assert!(named("use crate::family::Policies; crate::chip::Model::St(b)").is_empty());
}

#[test]
fn the_scanner_sees_a_block_or_a_part_of_a_family() {
    assert_eq!(named("Model::F0(k) => {}"), ["f0"]);
    assert_eq!(named("matches!(d.model, crate::chip::Model::F4(_) | Model::Rtl(_))"), ["f4", "rtl8762c"]);
    assert_eq!(named("Model::Gd32F30x(b)"), ["gd32f30x"]);
    assert_eq!(named("Mcu::new(&STM32F412RE)"), ["f4"]);
    assert_eq!(named("if chip.name == \"GD32F303RC\" {}"), ["gd32f30x"]);
    assert_eq!(named("use crate::chip::Model::{self, F0};"), ["Model::"]);
    assert_eq!(named("use crate::chip::Model as M;"), ["Model::"]);
    assert!(named("// as on the STM32F412").is_empty());
}

#[test]
fn the_scanner_sees_the_bus_taken_apart() {
    let taken = |text: &str| taken_apart(text).into_iter().map(|(_, f)| f).collect::<Vec<_>>();
    assert_eq!(taken("let Peripherals { f0, .. } = ps;"), ["f0"]);
    assert_eq!(taken("let Peripherals { ref gd, rtl: r, .. } = *ps;"), ["gd32f30x", "rtl8762c"]);
    assert_eq!(taken("match ps {\n    Peripherals {\n        rtl,\n        ..\n    } => {}\n}"), ["rtl8762c"]);
    assert_eq!(taken("fn f(Peripherals { f4, .. }: &Peripherals) {}"), ["f4"]);
    assert_eq!(taken("Some(Peripherals { f0: F0Hub { event, .. }, .. }) => {}"), ["f0"]);
    assert!(taken("let p = Peripherals { f0: hub, bus };").is_empty());
    assert!(taken("let p = Peripherals { f0: hub, ..other };").is_empty());
    assert!(taken("let Peripherals { bus, .. } = ps;").is_empty());
    assert_eq!(taken_apart("fn f() {}\nlet Peripherals { f0, .. } = ps;"), [(2, "f0")]);
}

#[test]
fn the_scanner_reads_on_past_an_inline_test_module() {
    let text = "use a;\n#[cfg(test)]\nmod tests {\n    use crate::f4;\n    fn f() {\n    }\n}\nuse crate::f0;\n";
    let found: Vec<_> = statements(&without_test_modules(text)).iter().flat_map(|(n, l)| named(l).into_iter().map(|f| (*n, f))).collect();
    assert_eq!(found, [(8, "f0")]);
    let gated = text.replace("#[cfg(test)]", "#[cfg(all(test, feature = \"stm32f4\"))]");
    assert_eq!(without_test_modules(&gated).matches("use crate::f4").count(), 0);
}
