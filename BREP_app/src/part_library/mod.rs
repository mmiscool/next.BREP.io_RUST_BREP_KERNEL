//! Part library sources for Add component: where a part comes from when it is
//! not a document the user already has.
//!
//! * [`kicad_online`]: KiCad's official libraries, fetched one part at a time
//!   from KiCad's own GitLab repositories when the user picks it, and kept in
//!   a per-user cache. Nothing is bundled, mirrored or relayed.
//! * The user's installed KiCad libraries, read off the disk by the same code
//!   (`kicad_online::Library::installed`), with no network at all.
//!
//! The picker that shows them is `panels::part_library_picker`, inside the
//! Insert component modal.

pub mod kicad_online;
