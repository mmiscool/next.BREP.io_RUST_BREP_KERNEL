//! Bounds at the Part 21 boundary. Keep the legacy reader selectable until
//! the malformed-input switch is promoted.
use super::Value;

pub(super) fn guarded() -> bool {
    crate::switch!("BREP_STEP_MALFORMED_GUARD", true)
}

pub(super) fn arg<'a>(args: &'a [Value], index: usize, record: &str) -> Result<&'a Value, String> {
    match args.get(index) {
        Some(value) => Ok(value),
        None if guarded() => Err(format!(
            "step_import: {record} missing argument {}",
            index + 1
        )),
        None => Ok(&args[index]),
    }
}

/// Unwind only across a fresh import, never across a borrowed caller's
/// mutable state. Keep typed kernel errors and ordinary parse errors intact.
pub(super) fn boundary<T, E: From<String>>(
    read: impl FnOnce() -> Result<T, E> + std::panic::UnwindSafe,
) -> Result<T, E> {
    if !guarded() {
        return read();
    }
    std::panic::catch_unwind(read)
        .unwrap_or_else(|_| Err(E::from("step_import: malformed STEP data".to_owned())))
}

// Stack overflow and allocation failure do not unwind. Bound recursive
// lists and geometry references before descending, and bound knot expansion
// by the largest valid knot count for this control polygon.
pub(super) fn check_depth(depth: usize) -> Result<(), String> {
    if depth >= 64 && guarded() {
        return Err("step_import: excessive nesting or cyclic geometry reference".into());
    }
    Ok(())
}

pub(super) fn check_net(net: &[Value]) -> Result<(), String> {
    if guarded() {
        let width = net
            .first()
            .and_then(|v| v.as_list().ok())
            .map_or(0, <[_]>::len);
        if width == 0
            || net
                .iter()
                .any(|row| !row.as_list().is_ok_and(|r| r.len() == width))
        {
            return Err("step_import: ragged or empty control net".into());
        }
    }
    Ok(())
}

pub(super) fn check_degree(degree: usize, poles: usize) -> Result<(), String> {
    if degree >= poles && guarded() {
        return Err("step_import: spline degree must be less than the number of poles".into());
    }
    Ok(())
}
