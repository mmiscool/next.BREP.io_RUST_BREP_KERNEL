//! [`WallNames`]: the one spelling of a sweep-style feature's wall names.

/// The wall names of every sweep-style feature: the one place a wall is spelled,
/// beside the caps' `CapNames`.
///
/// `tag` is the feature's id followed by `:` (empty for a feature with no id),
/// `edge` the profile edge's own name: a sketch edge `{sketch}:G{gid}`, a face
/// edge's name, or [`WallNames::unnamed_edge`] when it has none. Naming a wall
/// after its edge is what keeps the name on the same wall when another edge of
/// the profile is added, removed or moved.
pub struct WallNames;

impl WallNames {
    /// The suffix every sweep wall ends in (face roles are stamped by it).
    pub const SUFFIX: &'static str = "_SW";

    /// `{tag}{edge}_SW`: the wall a profile edge sweeps.
    pub fn wall(tag: &str, edge: &str) -> String {
        format!("{tag}{edge}{}", Self::SUFFIX)
    }

    /// `{tag}{edge}:{segment}_SW`: the wall one path segment sweeps it along.
    pub fn segment_wall(tag: &str, edge: &str, segment: &str) -> String {
        format!("{tag}{edge}:{segment}{}", Self::SUFFIX)
    }

    /// `{tag}{edge}:RIM_SW`: the wall of a face boundary that is one closed
    /// edge. Its own name, never `{edge}_SW`: documents saved when such a
    /// boundary was swept as two halves hold `{edge}_SW` for one of them, and a
    /// piece a later cut leaves would answer to the other's `_SW_1`.
    pub fn rim(tag: &str, edge: &str) -> String {
        Self::segment_wall(tag, edge, Self::RIM)
    }

    /// What stands for the whole of a one-edge boundary in a wall's name.
    pub const RIM: &'static str = "RIM";

    /// The edge token of a profile edge that has no name: `EDGE_{index}`.
    pub fn unnamed_edge(index: usize) -> String {
        format!("EDGE_{index}")
    }
}
