//! The names a feature type may be written under. Saved documents and tests
//! use long and class names ("CHAMFER", "PATH SWEEP") beside the short ones
//! the features register. The dispatcher and the face-naming updater both read
//! this list, so a type one of them knows is known to the other.

/// Each short type name with the other names it goes by.
const ALIASES: &[(&str, &[&str])] = &[
    ("P.CU", &["CUBE"]),
    ("P.S", &["SPHERE"]),
    ("P.CY", &["CYLINDER"]),
    ("P.CO", &["CONE"]),
    ("P.T", &["TORUS"]),
    ("P.PY", &["PYRAMID"]),
    ("NS", &["NURBS SOLID", "NURBSSOLID"]),
    ("E", &["EXTRUDE"]),
    ("R", &["REVOLVE"]),
    ("FILL", &["FILL SURFACE", "FILLSURFACE"]),
    ("SW", &["SWEEP"]),
    ("SWP", &["PATH SWEEP", "PATHSWEEP"]),
    ("TU", &["TUBE"]),
    ("B", &["BOOLEAN"]),
    ("M", &["MIRROR"]),
    ("SPL", &["SPLIT"]),
    ("SPF", &["SPLIT FACE", "SPLITFACE"]),
    ("EMB", &["EMBOSS"]),
    ("XFORM", &["TRANSFORM"]),
    ("F", &["FILLET"]),
    ("CH", &["CHAMFER"]),
    ("O.S", &["OFFSET SHELL", "OFFSETSHELL"]),
    ("O.F", &["OFFSET FACE", "OFFSETFACE"]),
    ("PF", &["PUSHFACE", "PUSH FACE"]),
    ("TF", &["TRANSFORMFACE", "TRANSFORM FACE"]),
    ("DF", &["DELETE FACE", "DELETEFACE"]),
    ("RFS", &["REFIT FACES", "REFITFACES"]),
    ("DFF", &["DEFORM FACE", "DEFORMFACE"]),
    ("SEW", &["SEW TO SOLID", "SEWTOSOLID"]),
    ("THK", &["THICKEN"]),
    ("H", &["HOLE"]),
    ("ACOMP", &["ASSEMBLY COMPONENT"]),
    ("APAT", &["PATTERN COMPONENT"]),
    ("D", &["DATUM", "DATIUM"]),
    ("P", &["PLANE"]),
    ("S", &["SKETCH"]),
    ("S3D", &["SKETCH3D", "3D SKETCH"]),
    ("SP", &["SPLINE"]),
    ("WP", &["WAYPOINT"]),
    ("HX", &["HELIX"]),
];

/// The short name `feature_type` stands for; a name with no other spelling is
/// its own.
pub fn canonical_type(feature_type: &str) -> &str {
    ALIASES.iter().find(|(_, others)| others.contains(&feature_type)).map_or(feature_type, |(short, _)| short)
}

