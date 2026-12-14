//! On a tangent generator, crossing the two surface normals gives
//! roundoff. The straight edge is its own exact continuation.
use std::cell::Cell;

thread_local! {
    static GENERATOR: Cell<Option<u64>> = const { Cell::new(None) };
}

pub(in crate::blend) fn along<T>(id: u64, build: impl FnOnce() -> T) -> T {
    struct Reset(Option<u64>);
    impl Drop for Reset {
        fn drop(&mut self) {
            GENERATOR.with(|edge| edge.set(self.0));
        }
    }
    let _guard = Reset(GENERATOR.with(|edge| edge.replace(Some(id))));
    build()
}

pub(super) fn exact(id: u64) -> bool {
    GENERATOR.with(Cell::get) == Some(id)
}
