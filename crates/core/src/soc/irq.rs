//! Level-sensitive interrupt lines with several sources.

/// Note in `asserted`, a list of (irq, source), that `source` asserts or
/// releases `irq`. Returns whether any source held the line before, and
/// whether any holds it now.
pub fn set_source(asserted: &mut Vec<(u16, u32)>, irq: u16, source: u32, level: bool) -> (bool, bool) {
    let was = asserted.iter().any(|&(i, _)| i == irq);
    let pos = asserted.iter().position(|&(i, s)| i == irq && s == source);
    match (level, pos) {
        (true, None) => asserted.push((irq, source)),
        (false, Some(p)) => {
            asserted.swap_remove(p);
        }
        _ => {}
    }
    (was, asserted.iter().any(|&(i, _)| i == irq))
}
