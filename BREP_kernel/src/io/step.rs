use crate::analytic_surface::curve_scale;
use crate::analytic_surface::{circumcenter, AnalyticSurface};
use crate::topology::{BrepSolid, CoedgeRecord, EdgeRecord, FaceRecord, VertexRecord};
use crate::{make_arc, KernelTolerances, NurbsCurve, NurbsSurface, Vec3};
use rustc_hash::FxHashMap as HashMap;

#[path = "step/distinct_vertex_edges.rs"]
mod distinct_vertex_edges;
#[path = "step/export_lookup.rs"]
mod export_lookup;
use export_lookup::ExportLookup;
#[path = "step/file_timestamp.rs"]
mod file_timestamp;
#[path = "step/lossless_real.rs"]
mod lossless_real;
#[path = "step/pcurve.rs"]
pub(crate) mod pcurve;
use pcurve::{build_pcurve, EmittedCurve, EmittedFrame, EmittedSurface, Pcurve2d, StoredSector};
#[path = "step/partial_spline_revolution.rs"]
mod partial_spline_revolution;
#[path = "step/ring_torus.rs"]
mod ring_torus;
#[path = "step/whole_surface.rs"]
pub(crate) mod whole_surface;
use brep_geometry::{
    PartialConeTorus, PartialConeTorusKind, RevolutionFrame, partial_cone_torus_output_mode,
    partial_cylinder_output_mode, recognize_partial_cone_torus, recognize_partial_cylinder,
};
#[path = "step/pmi.rs"]
pub(crate) mod pmi;
pub use pmi::StepPmi;
#[path = "step/assembly.rs"]
pub mod assembly;
pub use assembly::{
    export_step_assembly, export_step_assembly_report, StepAssemblyExport, StepExportOccurrence,
    StepExportProduct,
};
#[path = "step/export_tree.rs"]
mod export_tree;
pub use export_tree::{assembly_export_tree, PART_ATTRIBUTES, PART_NUMBER};
#[path = "step/styles.rs"]
pub(crate) mod styles;
pub use styles::StepColors;

pub use crate::step_matrix::Mat4;
pub(crate) use crate::step_matrix::{mat4_mul, MAT4_IDENTITY};

pub(crate) fn transform_point(matrix: &Mat4, point: Vec3) -> Vec3 {
    crate::AffineTransform {
        elements: *matrix,
    }
    .point(point)
}

pub(crate) fn step_string(value: &str) -> String {
    value.replace('\'', "''")
}

pub(crate) fn real(value: f64) -> Result<String, String> {
    let mut out = String::with_capacity(24);
    real_into(&mut out, value)?;
    Ok(out)
}

/// [`real`] appended to `out`, the same bytes, without the formatting
/// machinery: a value with a fraction below 2^53 is `m · 2^-s` (`m` its 53-bit
/// significand), so `m · 10^15` fits in 128 bits and one shift with the
/// remainder against the half gives `{:.15}`'s correctly rounded digits
/// (ties to even, as the standard formatter rounds them). Anything else (an
/// integer from 10^15, too large for the shift) takes [`real_formatted`].
pub(crate) fn real_into(out: &mut String, value: f64) -> Result<(), String> {
    if !value.is_finite() {
        return Err(format!("export_step: non-finite number {value}"));
    }
    if lossless_real::enabled() {
        lossless_real::append(out, value);
        return Ok(());
    }
    if value == 0.0 {
        out.push_str("0.");
        return Ok(());
    }
    let magnitude = value.abs();
    if value.fract() == 0.0 && magnitude < 1e15 {
        // `{:.0}.` of an integer below 10^15: its decimal digits and a point.
        use std::fmt::Write;
        let _ = write!(out, "{}", value as i64);
        out.push('.');
        return Ok(());
    }
    if !(magnitude < 9_007_199_254_740_992.0) {
        out.push_str(&real_formatted(value));
        return Ok(());
    }
    let bits = value.to_bits();
    let exponent = ((bits >> 52) & 0x7ff) as i64;
    let fraction = bits & ((1u64 << 52) - 1);
    let (significand, power) = if exponent == 0 { (fraction, -1074i64) } else { (fraction | (1u64 << 52), exponent - 1075) };
    // A value with a fraction below 2^53 has a negative binary exponent.
    if power >= 0 {
        out.push_str(&real_formatted(value));
        return Ok(());
    }
    let shift = (-power) as u32;
    let scaled = significand as u128 * 1_000_000_000_000_000u128;
    let rounded = if shift >= 128 {
        0
    } else {
        let quotient = scaled >> shift;
        let remainder = scaled - (quotient << shift);
        let half = 1u128 << (shift - 1);
        if remainder > half || (remainder == half && quotient & 1 == 1) { quotient + 1 } else { quotient }
    };
    if rounded == 0 {
        // `0.000…` and `-0.000…` both read back as "0.0".
        out.push_str("0.0");
        return Ok(());
    }
    if value < 0.0 {
        out.push('-');
    }
    const SCALE: u64 = 1_000_000_000_000_000;
    let (whole, mut part) = match u64::try_from(rounded) {
        Ok(small) => ((small / SCALE) as u128, small % SCALE),
        Err(_) => (rounded / SCALE as u128, (rounded % SCALE as u128) as u64),
    };
    // The whole part's digits, most significant first.
    let mut digits_of_whole = [0u8; 40];
    let mut at = digits_of_whole.len();
    let mut rest = whole;
    loop {
        at -= 1;
        digits_of_whole[at] = b'0' + (rest % 10) as u8;
        rest /= 10;
        if rest == 0 {
            break;
        }
    }
    push_ascii(out, &digits_of_whole[at..]);
    out.push('.');
    if part == 0 {
        out.push('0');
        return Ok(());
    }
    let mut digits = 15usize;
    while part % 10 == 0 {
        part /= 10;
        digits -= 1;
    }
    let mut buffer = [b'0'; 15];
    for slot in buffer[..digits].iter_mut().rev() {
        *slot = b'0' + (part % 10) as u8;
        part /= 10;
    }
    push_ascii(out, &buffer[..digits]);
    Ok(())
}

/// Append ASCII digit bytes.
fn push_ascii(out: &mut String, digits: &[u8]) {
    out.reserve(digits.len());
    for &digit in digits {
        out.push(char::from(digit));
    }
}

/// Append `value` in decimal.
fn push_decimal(out: &mut String, mut value: usize) {
    let mut digits = [0u8; 20];
    let mut at = digits.len();
    loop {
        at -= 1;
        digits[at] = b'0' + (value % 10) as u8;
        value /= 10;
        if value == 0 {
            break;
        }
    }
    push_ascii(out, &digits[at..]);
}

/// The reference formatting [`real_into`] reproduces: `{:.15}`, trailing
/// zeros dropped, a bare point given one zero, `-0.0` read as `0.0`.
pub(crate) fn real_formatted(value: f64) -> String {
    if value == 0.0 {
        return "0.".into();
    }
    // Analytic frame axes come from cross products that can round to -0.0;
    // normalize so directions never print a negative zero component.
    if value.fract() == 0.0 && value.abs() < 1e15 {
        return format!("{value:.0}.");
    }
    let mut output = format!("{value:.15}");
    while output.ends_with('0') {
        output.pop();
    }
    if output.ends_with('.') {
        output.push('0');
    }
    if output == "-0.0" {
        output = "0.0".into();
    }
    output
}

fn knot_runs(knots: &[f64]) -> (Vec<f64>, Vec<usize>) {
    let mut values = Vec::new();
    let mut multiplicities = Vec::new();
    for &knot in knots {
        if values
            .last()
            .is_some_and(|previous: &f64| (*previous - knot).abs() <= 1e-12)
        {
            *multiplicities.last_mut().unwrap() += 1;
        } else {
            values.push(knot);
            multiplicities.push(1);
        }
    }
    (values, multiplicities)
}
pub(crate) use crate::edge_subcurve::edge_subcurve;


/// The DATA section as it is written: one buffer, the entities `#id=body;`
/// one per line in id order. (One `String` per entity cost an allocation
/// for every point, direction and curve of the file.)
#[derive(Default)]
pub(crate) struct StepWriter {
    text: String,
    count: usize,
}

impl StepWriter {
    pub(crate) fn add(&mut self, body: impl AsRef<str>) -> usize {
        let body = body.as_ref();
        self.add_with(body.len(), |line| {
            line.push_str(body);
            Ok(())
        })
        .expect("a body that is already built")
    }

    /// [`Self::add`] of a `format_args!` body, formatted straight into the buffer.
    pub(crate) fn add_fmt(&mut self, body: std::fmt::Arguments<'_>) -> usize {
        self.add_with(64, |line| {
            use std::fmt::Write;
            line.write_fmt(body).map_err(|error| error.to_string())
        })
        .expect("formatting into a string does not fail")
    }

    /// Add the entity whose body `build` writes into the buffer (after
    /// `#id=`, before `;`), so no body string is built on its own. A body
    /// that fails leaves the buffer as it was.
    pub(crate) fn add_with(&mut self, capacity: usize, build: impl FnOnce(&mut String) -> Result<(), String>) -> Result<usize, String> {
        let id = self.count + 1;
        let mark = self.text.len();
        self.text.reserve(capacity + 13);
        if self.count > 0 {
            self.text.push('\n');
        }
        self.text.push('#');
        push_decimal(&mut self.text, id);
        self.text.push('=');
        if let Err(error) = build(&mut self.text) {
            self.text.truncate(mark);
            return Err(error);
        }
        self.text.push(';');
        self.count = id;
        Ok(id)
    }

    fn data(&self) -> &str {
        &self.text
    }
}

pub(crate) fn write_point(writer: &mut StepWriter, point: Vec3) -> Result<usize, String> {
    writer.add_with(80, |line| {
        line.push_str("CARTESIAN_POINT('',(");
        real_into(line, point.x)?;
        line.push(',');
        real_into(line, point.y)?;
        line.push(',');
        real_into(line, point.z)?;
        line.push_str("))");
        Ok(())
    })
}

pub(crate) fn id_list(ids: &[usize]) -> String {
    let mut out = String::with_capacity(2 + 8 * ids.len());
    out.push('(');
    for (index, &id) in ids.iter().enumerate() {
        if index > 0 {
            out.push(',');
        }
        out.push('#');
        push_decimal(&mut out, id);
    }
    out.push(')');
    out
}

pub(crate) fn write_direction(writer: &mut StepWriter, direction: Vec3) -> Result<usize, String> {
    writer.add_with(72, |line| {
        line.push_str("DIRECTION('',(");
        real_into(line, direction.x)?;
        line.push(',');
        real_into(line, direction.y)?;
        line.push(',');
        real_into(line, direction.z)?;
        line.push_str("))");
        Ok(())
    })
}

pub(crate) fn write_placement(
    writer: &mut StepWriter,
    origin: Vec3,
    axis: Vec3,
    ref_direction: Vec3,
) -> Result<usize, String> {
    let origin = write_point(writer, origin)?;
    let axis = write_direction(writer, axis)?;
    let ref_direction = write_direction(writer, ref_direction)?;
    Ok(writer.add_fmt(format_args!(
        "AXIS2_PLACEMENT_3D('',#{origin},#{axis},#{ref_direction})"
    )))
}

fn cylinder_chart(frame: &brep_geometry::RevolutionFrame, radius: f64) -> EmittedSurface {
    EmittedSurface::Cylinder {
        frame: EmittedFrame {
            origin: frame.origin,
            x_axis: frame.x_axis,
            y_axis: frame.y_axis,
            axis: frame.axis,
            azimuth_sign: 1.0,
            sector: None,
        },
        radius,
    }
}

fn write_cylinder(
    writer: &mut StepWriter,
    frame: &brep_geometry::RevolutionFrame,
    radius: f64,
    flipped: bool,
) -> Result<(usize, bool, EmittedSurface), String> {
    let placement = write_placement(writer, frame.origin, frame.axis, frame.x_axis)?;
    let id = writer.add_fmt(format_args!("CYLINDRICAL_SURFACE('',#{placement},{})", real(radius)?));
    Ok((id, flipped, cylinder_chart(frame, radius)))
}

fn cone_chart(
    frame: &RevolutionFrame,
    radius: f64,
    slope: f64,
    sector: Option<StoredSector>,
) -> EmittedSurface {
    // STEP semi-angles are positive; the placement axis points to increasing radius.
    let sign = if slope >= 0.0 { 1.0 } else { -1.0 };
    let axis = if slope >= 0.0 { frame.axis } else { frame.axis.scale(-1.0) };
    EmittedSurface::Cone {
        frame: EmittedFrame {
            origin: frame.origin,
            x_axis: frame.x_axis,
            y_axis: axis.cross(frame.x_axis),
            axis,
            azimuth_sign: sign,
            sector,
        },
        radius,
        semi_angle: slope.abs().atan(),
    }
}

fn torus_chart(
    frame: &RevolutionFrame,
    major_radius: f64,
    minor_radius: f64,
    sector: Option<StoredSector>,
) -> EmittedSurface {
    EmittedSurface::Torus {
        frame: EmittedFrame {
            origin: frame.origin,
            x_axis: frame.x_axis,
            y_axis: frame.y_axis,
            axis: frame.axis,
            azimuth_sign: 1.0,
            sector,
        },
        major_radius,
        minor_radius,
    }
}

fn write_cone_or_torus(
    writer: &mut StepWriter,
    chart: EmittedSurface,
    flipped: bool,
) -> Result<(usize, bool, EmittedSurface), String> {
    let id = match &chart {
        EmittedSurface::Cone { frame, radius, semi_angle } => {
            let placement = write_placement(writer, frame.origin, frame.axis, frame.x_axis)?;
            writer.add_fmt(format_args!(
                "CONICAL_SURFACE('',#{placement},{},{})", real(*radius)?, real(*semi_angle)?
            ))
        }
        EmittedSurface::Torus { frame, major_radius, minor_radius } => {
            let placement = write_placement(writer, frame.origin, frame.axis, frame.x_axis)?;
            writer.add_fmt(format_args!(
                "TOROIDAL_SURFACE('',#{placement},{},{})", real(*major_radius)?, real(*minor_radius)?
            ))
        }
        _ => unreachable!("expected a conical or toroidal chart"),
    };
    Ok((id, flipped, chart))
}

fn cone_clears_reader_apex(radius0: f64, radius1: f64, height: f64, slope: f64) -> bool {
    // Keep the bounded net when a reader's axial padding could reach the apex.
    let apex_margin = 2.0 * (1e-4 * height.abs().max(1.0) + 1e-9) * slope.abs();
    radius0.min(radius1) > apex_margin
}

/// The chart of a part cone or torus; `to_apex` also for a cone that reaches
/// its apex, which a STEP file does not get (see [`cone_clears_reader_apex`]).
fn partial_cone_torus_chart(carrier: &PartialConeTorus, to_apex: bool) -> Option<EmittedSurface> {
    let angular_is_u = carrier.angular_is_u;
    match carrier.kind {
        PartialConeTorusKind::Cone { radius0, radius1, height } => {
            let slope = (radius1 - radius0) / height;
            if !to_apex && !cone_clears_reader_apex(radius0, radius1, height, slope) {
                return None;
            }
            let angular_end = carrier.sweep.copysign(slope);
            Some(cone_chart(&carrier.frame, radius0, slope, Some(StoredSector {
                angular_is_u, angular_end, meridian: None,
            })))
        }
        PartialConeTorusKind::Torus { major, minor, meridian_start, meridian_sweep } => {
            Some(torus_chart(&carrier.frame, major, minor, Some(StoredSector {
                angular_is_u, angular_end: carrier.sweep, meridian: Some((meridian_start, meridian_sweep)),
            })))
        }
    }
}

/// Emit the analytic AP242 surface entity (PLANE / CYLINDRICAL_SURFACE /
/// CONICAL_SURFACE / SPHERICAL_SURFACE / TOROIDAL_SURFACE) for a recognized
/// carrier, or `None` when the surface must stay a B-spline. The second value
/// reports whether the STEP-standard orientation of the emitted entity (plane
/// normal along the placement axis; revolution normal outward) is the REVERSE
/// of the stored NURBS orientation, so ADVANCED_FACE can invert `same_sense`
/// and the face normal survives the round trip. The third describes the
/// emitted entity's own (u,v) parameterization for the pcurve writer.
fn write_analytic_surface(
    writer: &mut StepWriter,
    surface: &NurbsSurface,
) -> Result<Option<(usize, bool, EmittedSurface)>, String> {
    let Some(analytic) = surface.analytic() else {
        if let Some(extrusion) = surface.linear_extrusion() {
            let magnitude = extrusion.direction.length();
            let axis = extrusion.direction.normalized()?;
            // A swept entity's reader rebuilds the finite axial band from
            // its boundary. That coordinate is unambiguous for a profile
            // in an axis-normal plane. An advancing profile (for example
            // a helix) can project onto itself on several turns; retain
            // the original finite NURBS chart rather than lose its turn.
            let anchor = extrusion.profile.control_points[0].point()?;
            let points = extrusion.profile.control_points.iter().map(|p|p.point()).collect::<Result<Vec<_>,_>>()?;
            let extent = points.iter().map(|p|p.sub(anchor).length()).fold(magnitude,f64::max);
            let coordinate = points.iter().map(|p|p.length()).fold(anchor.length(),f64::max);
            let band = 1e-11*extent + 32.0*f64::EPSILON*coordinate;
            if points.iter().any(|p|p.sub(anchor).dot(axis).abs()>band) { return Ok(None); }
            let profile = write_curve(writer,&extrusion.profile)?;
            let direction = write_direction(writer,axis)?;
            let vector = writer.add_fmt(format_args!("VECTOR('',#{direction},1.)"));
            let entity = writer.add_fmt(format_args!("SURFACE_OF_LINEAR_EXTRUSION('',#{profile},#{vector})"));
            return Ok(Some((entity,!extrusion.profile_is_u,EmittedSurface::Extrusion {
                profile:extrusion.profile.clone(), direction:axis,
                profile_is_u:extrusion.profile_is_u, sweep_start:extrusion.sweep_domain[0], magnitude,
            })));
        }
        return Ok(None);
    };
    match analytic {
        AnalyticSurface::Plane {
            origin,
            u_dir,
            v_dir,
            ..
        } => {
            // STEP planes are unbounded; the importer re-sizes the patch from
            // the face's edges, so only origin/normal/ref matter.
            let (Ok(normal), Ok(x_axis)) = (u_dir.cross(*v_dir).normalized(), u_dir.normalized())
            else {
                return Ok(None);
            };
            let placement = write_placement(writer, *origin, normal, x_axis)?;
            // The reader derives the plane's second parameter axis as
            // normal × ref_direction, so S(x,y) = origin + x·x̂ + y·ŷ with
            // those exact vectors — an orthonormal frame regardless of how the
            // stored patch scaled or sheared its own u_dir/v_dir.
            Ok(Some((
                writer.add_fmt(format_args!("PLANE('',#{placement})")),
                false,
                EmittedSurface::Plane {
                    origin: *origin,
                    x_axis,
                    y_axis: normal.cross(x_axis),
                },
            )))
        }
        AnalyticSurface::RuledRevolution {
            frame,
            rho0,
            rho1,
            height,
        } => {
            // The recognizer allows height < 0 (descending generatrix), whose
            // normal is the reverse of the standard outward convention the
            // importer reconstructs; report that so the face sense compensates.
            let flipped = *height < 0.0;
            let radius_scale = 1.0 + rho0.abs().max(rho1.abs());
            if (rho1 - rho0).abs() <= 1e-9 * radius_scale {
                if *rho0 <= 0.0 {
                    return Ok(None);
                }
                return write_cylinder(writer, frame, *rho0, flipped).map(Some);
            }
            let slope = (rho1 - rho0) / height;
            if !cone_clears_reader_apex(*rho0, *rho1, *height, slope) {
                return Ok(None);
            }
            write_cone_or_torus(writer, cone_chart(frame, *rho0, slope, None), flipped).map(Some)
        }
        AnalyticSurface::Sphere { frame, radius } => {
            // Recognition template and importer reconstruction share the same
            // south-to-north meridian construction, so the rebuild is exact.
            let placement = write_placement(writer, frame.origin, frame.axis, frame.x_axis)?;
            Ok(Some((
                writer.add_fmt(format_args!(
                    "SPHERICAL_SURFACE('',#{placement},{})",
                    real(*radius)?
                )),
                false,
                EmittedSurface::Sphere {
                    frame: EmittedFrame {
                        origin: frame.origin,
                        x_axis: frame.x_axis,
                        y_axis: frame.y_axis,
                        axis: frame.axis,
                        azimuth_sign: 1.0,
                        sector: None,
                    },
                    radius: *radius,
                },
            )))
        }
        AnalyticSurface::Torus { frame, major_radius, minor_radius } => {
            write_cone_or_torus(writer, torus_chart(frame, *major_radius, *minor_radius, None), false)
                .map(Some)
        }
        // Specific analytic carriers take precedence over the optional
        // spline-revolution writer, which is tried before the B-spline fallback.
        AnalyticSurface::Revolution { frame, generatrix, .. } => {
            let Some((center, radius, reversed)) = polar_meridian_sphere(frame, generatrix) else {
                if !crate::switch!("BREP_STEP_RING_TORUS", true) {
                    return Ok(None);
                }
                let Some(carrier) = ring_torus::recognize(surface) else { return Ok(None); };
                let Some(chart) = partial_cone_torus_chart(&carrier, false) else { return Ok(None); };
                if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
                    eprintln!("STEP ring torus: {:?}", carrier.kind);
                }
                return write_cone_or_torus(writer, chart, carrier.reversed()).map(Some);
            };
            let placement = write_placement(writer, center, frame.axis, frame.x_axis)?;
            Ok(Some((
                writer.add_fmt(format_args!(
                    "SPHERICAL_SURFACE('',#{placement},{})",
                    real(radius)?
                )),
                reversed,
                EmittedSurface::Sphere {
                    frame: EmittedFrame {
                        origin: center,
                        x_axis: frame.x_axis,
                        y_axis: frame.y_axis,
                        axis: frame.axis,
                        azimuth_sign: 1.0,
                        sector: None,
                    },
                    radius,
                },
            )))
        }
    }
}

/// The analytic carrier the writer puts a surface on (a B-spline for one it
/// does not recognise) and whether its normal is the reverse of the stored
/// one: what a writer of another format needs to use [`pcurve::build_pcurve`].
/// A cone is one here up to its apex.
pub(crate) fn emitted_carrier(surface: &NurbsSurface) -> Result<(bool, EmittedSurface), String> {
    if let Some(cylinder) = recognize_partial_cylinder(surface) {
        return Ok((cylinder.reversed(), cylinder_chart(&cylinder.frame, cylinder.radius)));
    }
    if let Some(carrier) = recognize_partial_cone_torus(surface) {
        if let Some(chart) = partial_cone_torus_chart(&carrier, true) {
            return Ok((carrier.reversed(), chart));
        }
    }
    let written = write_analytic_surface(&mut StepWriter { text: String::new(), count: 0 }, surface)?;
    if let (None, Some(AnalyticSurface::RuledRevolution { frame, rho0, rho1, height })) = (&written, surface.analytic()) {
        // A cone that reaches its apex.
        if rho0.min(*rho1) >= 0.0 && (rho1 - rho0).abs() > 1e-9 * (1.0 + rho0.max(*rho1)) {
            return Ok((*height < 0.0, cone_chart(frame, *rho0, (rho1 - rho0) / height, None)));
        }
    }
    Ok(written.map_or((false, EmittedSurface::Spline), |(_, flipped, chart)| (flipped, chart)))
}

/// The curve the writer puts an edge's subcurve on, as [`emitted_carrier`].
pub(crate) fn emitted_curve(curve: &NurbsCurve) -> Result<EmittedCurve, String> {
    let written = write_analytic_curve(&mut StepWriter { text: String::new(), count: 0 }, curve)?;
    Ok(written.map_or_else(|| EmittedCurve::Spline { curve: curve.clone() }, |(_, emitted)| emitted))
}

/// The centre and radius of the sphere a general revolution lies on when its
/// generatrix is an arc of a circle centred on the axis, in the meridian
/// half-plane, and whether the arc runs north to south there, which makes the
/// stored normal point inward. A part turn of a half circle about its own
/// chord is such a surface: a lune between the two poles, which a reader can
/// bound on a sphere but not on a B-spline patch whose two pole sides have no
/// length.
///
/// The arc is read span by span, so a piece split out of a longer circle
/// (knots and end weights no longer `make_arc`'s) is taken too: each rational
/// quadratic span is a circular arc about `centre` exactly when its ends are
/// at the radius, its middle control point is where the end tangents meet,
/// and its weights satisfy w1² = w0·w2·cos²(half the span's angle). Such a
/// revolution is written as a SPHERICAL_SURFACE, whatever its sweep, whichever
/// way the arc runs and whether or not it reaches a pole.
fn polar_meridian_sphere(
    frame: &crate::analytic_surface::RevolutionFrame,
    generatrix: &NurbsCurve,
) -> Option<(Vec3, f64, bool)> {
    let controls = &generatrix.control_points;
    let count = controls.len();
    if generatrix.degree != 2 || count < 3 || count % 2 == 0 || generatrix.knots.len() != count + 3 {
        return None;
    }
    // Bezier spans: every interior knot twice.
    let knots = &generatrix.knots;
    let span_knots = (count - 1) / 2;
    for span in 1..span_knots {
        if (knots[1 + 2 * span] - knots[2 + 2 * span]).abs() > 1e-12 {
            return None;
        }
    }
    let scale = curve_scale(generatrix);
    let tolerance = 1e-9 * scale.max(1.0);
    let mut points = Vec::with_capacity(count);
    for control in controls {
        if control.w <= 0.0 {
            return None;
        }
        let point = control.point().ok()?;
        // in the meridian half-plane the frame's x axis and its axis span
        let d = point.sub(frame.origin);
        if d.dot(frame.y_axis).abs() > tolerance || d.dot(frame.x_axis) < -tolerance {
            return None;
        }
        points.push(point);
    }
    // The centre is on the axis at height `t` above the frame's origin; every
    // span gives linear conditions on it (ends equidistant, end tangents
    // square to the radii).
    let (mut num, mut den) = (0.0, 0.0);
    for span in 0..span_knots {
        let (p0, p1, p2) = (points[2 * span], points[2 * span + 1], points[2 * span + 2]);
        for (direction, through) in [
            (p2.sub(p0), p0.add(p2).scale(0.5)),
            (p1.sub(p0), p0),
            (p1.sub(p2), p2),
        ] {
            // direction · (through − origin − t·axis) = 0
            let a = direction.dot(frame.axis);
            let b = direction.dot(through.sub(frame.origin));
            num += a * b;
            den += a * a;
        }
    }
    if den <= tolerance * tolerance {
        return None;
    }
    let center = frame.origin.add(frame.axis.scale(num / den));
    let radius = points[0].sub(center).length();
    if radius <= tolerance {
        return None;
    }
    let mut turn = 0.0;
    for span in 0..span_knots {
        let (p0, p1, p2) = (points[2 * span], points[2 * span + 1], points[2 * span + 2]);
        let (r0, r1, r2) = (p0.sub(center), p1.sub(center), p2.sub(center));
        if (r0.length() - radius).abs() > tolerance
            || (r2.length() - radius).abs() > tolerance
            || p1.sub(p0).dot(r0).abs() > tolerance * radius
            || p1.sub(p2).dot(r2).abs() > tolerance * radius
        {
            return None;
        }
        // cos(half the span's angle) = radius / |r1|
        let cos_half = radius / r1.length();
        let (w0, w1, w2) = (controls[2 * span].w, controls[2 * span + 1].w, controls[2 * span + 2].w);
        if !(cos_half > 1e-6) || (w1 * w1 / (w0 * w2) - cos_half * cos_half).abs() > 1e-9 {
            return None;
        }
        // which way the span turns in the (x, axis) half-plane
        let cross = r0.dot(frame.x_axis) * r2.dot(frame.axis) - r0.dot(frame.axis) * r2.dot(frame.x_axis);
        if cross.abs() <= tolerance * radius || (turn != 0.0 && cross.signum() != turn) {
            return None;
        }
        turn = cross.signum();
    }
    Some((center, radius, turn < 0.0))
}

/// A curve recognized as an exact `make_arc` product: a circular arc of
/// `radius` about `axis`, starting at angle 0 on `x_axis` and travelling
/// counterclockwise through `sweep` — exactly the CIRCLE parameterization the
/// importer trims between the edge's vertices.
pub(crate) struct CircularArc {
    pub(crate) center: Vec3,
    pub(crate) axis: Vec3,
    pub(crate) x_axis: Vec3,
    /// axis × x_axis — the second placement axis a STEP reader derives, so the
    /// emitted parameterization is C(a) = center + r(cos a·x̂ + sin a·ŷ).
    pub(crate) y_axis: Vec3,
    pub(crate) radius: f64,
    /// Total swept angle: the emitted entity's parameter range is [0, sweep].
    pub(crate) sweep: f64,
    /// Rational-quadratic span count of the kernel arc this was recognized
    /// from — the bridge from the emitted ANGLE back to the kernel's own
    /// parameter, which a fitted pcurve on a B-spline carrier needs.
    spans: usize,
}



/// Homogeneous-net equality to a scale-relative tolerance (the same
/// reconstruction contract analytic_surface.rs uses): matching nets mean the
/// curves are the SAME exact rational arc, not merely close.
fn curves_match(a: &NurbsCurve, b: &NurbsCurve, scale: f64) -> bool {
    if a.degree != b.degree
        || a.knots.len() != b.knots.len()
        || a.control_points.len() != b.control_points.len()
    {
        return false;
    }
    if a.knots
        .iter()
        .zip(&b.knots)
        .any(|(x, y)| (x - y).abs() > 1e-12)
    {
        return false;
    }
    let tolerance = 1e-9 * scale.max(1.0);
    a.control_points
        .iter()
        .zip(&b.control_points)
        .all(|(p, q)| {
            (p.x - q.x).abs() <= tolerance
                && (p.y - q.y).abs() <= tolerance
                && (p.z - q.z).abs() <= tolerance
                && (p.w - q.w).abs() <= 1e-9
        })
}

/// Recognition by exact reconstruction: extract a candidate circle from three
/// curve points, rebuild it with `make_arc`, and demand the identical net.
/// Split subranges of a circle (whose knots are no longer the pristine
/// make_arc pattern) are rejected and honestly stay NURBS.
pub(crate) fn recognize_circular_arc(curve: &NurbsCurve) -> Option<CircularArc> {
    if curve.degree != 2
        || curve.control_points.len() < 3
        || curve.control_points.len() % 2 == 0
        || (curve.control_points.len() - 1) / 2 > 4
    {
        return None;
    }
    let [t0, t1] = curve.domain().ok()?;
    let at = |fraction: f64| curve.evaluate(t0 + (t1 - t0) * fraction);
    // Three points at < 74% of the sweep apart, so consecutive pairs subtend
    // less than pi and the cross product below gives the travel direction.
    let p0 = at(0.0).ok()?;
    let pa = at(0.35).ok()?;
    let pb = at(0.7).ok()?;
    let center = circumcenter(p0, pa, pb)?;
    let radial = p0.sub(center);
    let radius = radial.length();
    let scale = curve_scale(curve);
    if radius <= 1e-9 * scale.max(1.0) {
        return None;
    }
    let x_axis = radial.scale(1.0 / radius);
    let axis = radial.cross(pa.sub(center)).normalized().ok()?;
    let y_axis = axis.cross(x_axis);
    let p_end = at(1.0).ok()?;
    let sweep = if p_end.sub(p0).length() <= 1e-9 * (1.0 + radius) {
        std::f64::consts::TAU
    } else {
        let closing = p_end.sub(center);
        let mut angle = closing.dot(y_axis).atan2(closing.dot(x_axis));
        if angle < 0.0 {
            angle += std::f64::consts::TAU;
        }
        angle
    };
    let rebuilt = make_arc(center, x_axis, y_axis, radius, 0.0, sweep).ok()?;
    curves_match(curve, &rebuilt, scale).then_some(CircularArc {
        center,
        axis,
        x_axis,
        y_axis,
        radius,
        sweep,
        spans: (curve.control_points.len() - 1) / 2,
    })
}

/// Emit LINE or CIRCLE for a recognized analytic edge curve (already oriented
/// start-to-end by `edge_subcurve`), or `None` for the B-spline fallback.
///
/// The second value describes the parameterization ISO 10303-42 gives the
/// entity that was written, because a pcurve on this edge has to share THAT
/// parameter — not the kernel's knot values (see `step/pcurve.rs`).
fn write_analytic_curve(
    writer: &mut StepWriter,
    curve: &NurbsCurve,
) -> Result<Option<(usize, EmittedCurve)>, String> {
    if curve.degree == 1
        && curve.control_points.len() == 2
        && curve
            .control_points
            .iter()
            .all(|control| (control.w - 1.0).abs() <= 1e-12)
    {
        let start = curve.control_points[0].point()?;
        let end = curve.control_points[1].point()?;
        let Ok(direction) = end.sub(start).normalized() else {
            return Ok(None);
        };
        let point = write_point(writer, start)?;
        let step_direction = write_direction(writer, direction)?;
        let vector = writer.add_fmt(format_args!(
            "VECTOR('',#{step_direction},{})",
            real(end.sub(start).length())?
        ));
        return Ok(Some((
            writer.add_fmt(format_args!("LINE('',#{point},#{vector})")),
            // The VECTOR carries the full chord length, so the STEP parameter
            // of this line is the fraction along the chord: C(s) = start +
            // s·(end − start) over [0, 1].
            EmittedCurve::Line { start, end },
        )));
    }
    if let Some(arc) = recognize_circular_arc(curve) {
        // ref_direction points at the edge's start vertex and the arc runs
        // counterclockwise about the axis, so the importer's vertex-trimmed
        // CCW rebuild reproduces the same directed curve with sense .T.
        let placement = write_placement(writer, arc.center, arc.axis, arc.x_axis)?;
        return Ok(Some((
            writer.add_fmt(format_args!("CIRCLE('',#{placement},{})", real(arc.radius)?)),
            EmittedCurve::Circle {
                center: arc.center,
                x_axis: arc.x_axis,
                y_axis: arc.y_axis,
                radius: arc.radius,
                sweep: arc.sweep,
                spans: arc.spans,
            },
        )));
    }
    Ok(None)
}

fn write_curve(writer: &mut StepWriter, curve: &NurbsCurve) -> Result<usize, String> {
    let points = curve
        .control_points
        .iter()
        .map(|control| write_point(writer, control.point()?))
        .collect::<Result<Vec<_>, _>>()?;
    write_bspline_curve(writer, curve, &points)
}

fn write_edge_geometry(
    writer: &mut StepWriter,
    edge: &EdgeRecord,
) -> Result<(usize, EmittedCurve), String> {
    let subcurve = edge_subcurve(edge)?;
    if let Some(pair) = write_analytic_curve(writer, &subcurve)? {
        Ok(pair)
    } else {
        Ok((
            write_curve(writer, &subcurve)?,
            EmittedCurve::Spline { curve: subcurve },
        ))
    }
}

fn write_spline_revolution(
    writer: &mut StepWriter,
    chart: &EmittedSurface,
) -> Result<usize, String> {
    let EmittedSurface::SplineRevolution { frame, profile, .. } = chart else {
        unreachable!("expected a spline-revolution chart");
    };
    let profile = write_curve(writer, profile)?;
    let origin = write_point(writer, frame.origin)?;
    let direction = write_direction(writer, frame.axis)?;
    let placement = writer.add_fmt(format_args!("AXIS1_PLACEMENT('',#{origin},#{direction})"));
    Ok(writer.add_fmt(format_args!("SURFACE_OF_REVOLUTION('',#{profile},#{placement})")))
}

/// The B_SPLINE_CURVE_WITH_KNOTS entity (or its rational complex form) over
/// control points that have ALREADY been written — shared by the 3D edge
/// curves and by the 2D pcurves, whose CARTESIAN_POINTs carry two coordinates
/// instead of three but whose degree/knots/weights are written identically.
fn write_bspline_curve(
    writer: &mut StepWriter,
    curve: &NurbsCurve,
    points: &[usize],
) -> Result<usize, String> {
    let (knot_values, multiplicities) = knot_runs(&curve.knots);
    let rational = curve
        .control_points
        .iter()
        .any(|control| (control.w - 1.0).abs() > 1e-12);
    let capacity = 160 + 8 * points.len() + 24 * knot_values.len() + if rational { 24 * points.len() } else { 0 };
    writer.add_with(capacity, |line| {
        let id_list_into = |line: &mut String| {
            line.push('(');
            for (index, &id) in points.iter().enumerate() {
                if index > 0 {
                    line.push(',');
                }
                line.push('#');
                push_decimal(line, id);
            }
            line.push(')');
        };
        let multiplicities_into = |line: &mut String| {
            line.push('(');
            for (index, &count) in multiplicities.iter().enumerate() {
                if index > 0 {
                    line.push(',');
                }
                push_decimal(line, count);
            }
            line.push(')');
        };
        let reals_into = |line: &mut String, values: &mut dyn Iterator<Item = f64>| -> Result<(), String> {
            line.push('(');
            for (index, value) in values.enumerate() {
                if index > 0 {
                    line.push(',');
                }
                real_into(line, value)?;
            }
            line.push(')');
            Ok(())
        };
        if !rational {
            line.push_str("B_SPLINE_CURVE_WITH_KNOTS('',");
            push_decimal(line, curve.degree);
            line.push(',');
            id_list_into(line);
            line.push_str(",.UNSPECIFIED.,.F.,.F.,");
            multiplicities_into(line);
            line.push(',');
            reals_into(line, &mut knot_values.iter().copied())?;
            line.push_str(",.UNSPECIFIED.)");
            return Ok(());
        }
        line.push_str("(BOUNDED_CURVE()B_SPLINE_CURVE(");
        push_decimal(line, curve.degree);
        line.push(',');
        id_list_into(line);
        line.push_str(",.UNSPECIFIED.,.F.,.F.)B_SPLINE_CURVE_WITH_KNOTS(");
        multiplicities_into(line);
        line.push(',');
        reals_into(line, &mut knot_values.iter().copied())?;
        line.push_str(",.UNSPECIFIED.)CURVE()GEOMETRIC_REPRESENTATION_ITEM()RATIONAL_B_SPLINE_CURVE(");
        reals_into(line, &mut curve.control_points.iter().map(|control| control.w))?;
        line.push_str(")REPRESENTATION_ITEM(''))");
        Ok(())
    })
}

fn write_point_2d(writer: &mut StepWriter, point: [f64; 2]) -> Result<usize, String> {
    writer.add_with(56, |line| {
        line.push_str("CARTESIAN_POINT('',(");
        real_into(line, point[0])?;
        line.push(',');
        real_into(line, point[1])?;
        line.push_str("))");
        Ok(())
    })
}

fn write_direction_2d(writer: &mut StepWriter, direction: [f64; 2]) -> Result<usize, String> {
    writer.add_with(48, |line| {
        line.push_str("DIRECTION('',(");
        real_into(line, direction[0])?;
        line.push(',');
        real_into(line, direction[1])?;
        line.push_str("))");
        Ok(())
    })
}

/// Write the 2D geometry of one pcurve.
///
/// The `VECTOR` of a 2D LINE carries its TRUE magnitude rather than being
/// normalized to 1: ISO 10303-42 parameterizes a line as pnt + u·(magnitude ×
/// orientation), so the magnitude is what makes the 2D parameter equal the 3D
/// entity's parameter exactly.  (Normalizing every VECTOR loses that agreement
/// wherever the two speeds differ — a cone's ruling pcurves would be off by
/// cos(semi-angle) — so this is strictly the more faithful of the two
/// conventions, and identical wherever the speeds agree.)
fn write_pcurve_geometry(writer: &mut StepWriter, curve: &Pcurve2d) -> Result<usize, String> {
    match curve {
        Pcurve2d::Line { point, vector } => {
            let magnitude = vector[0].hypot(vector[1]);
            if magnitude <= 0.0 {
                return Err("export_step: degenerate 2D line pcurve".into());
            }
            let point_id = write_point_2d(writer, *point)?;
            let direction =
                write_direction_2d(writer, [vector[0] / magnitude, vector[1] / magnitude])?;
            let vector_id = writer.add_fmt(format_args!(
                "VECTOR('',#{direction},{})",
                real(magnitude)?
            ));
            Ok(writer.add_fmt(format_args!("LINE('',#{point_id},#{vector_id})")))
        }
        Pcurve2d::Circle {
            center,
            ref_direction,
            radius,
        } => {
            let center_id = write_point_2d(writer, *center)?;
            let direction = write_direction_2d(writer, *ref_direction)?;
            let placement = writer.add_fmt(format_args!(
                "AXIS2_PLACEMENT_2D('',#{center_id},#{direction})"
            ));
            Ok(writer.add_fmt(format_args!("CIRCLE('',#{placement},{})", real(*radius)?)))
        }
        Pcurve2d::Spline(spline) => {
            let points = spline
                .control_points
                .iter()
                .map(|control| {
                    let point = control.point()?;
                    write_point_2d(writer, [point.x, point.y])
                })
                .collect::<Result<Vec<_>, String>>()?;
            write_bspline_curve(writer, spline, &points)
        }
    }
}

/// `PCURVE('', surface, DEFINITIONAL_REPRESENTATION('', (2d curve), ctx))` —
/// the association of one 2D curve with the surface it parameterizes.
fn write_pcurve_entity(
    writer: &mut StepWriter,
    surface_id: usize,
    context_2d: usize,
    curve: &Pcurve2d,
) -> Result<usize, String> {
    let geometry = write_pcurve_geometry(writer, curve)?;
    let representation = writer.add_fmt(format_args!(
        "DEFINITIONAL_REPRESENTATION('',(#{geometry}),#{context_2d})"
    ));
    Ok(writer.add_fmt(format_args!("PCURVE('',#{surface_id},#{representation})")))
}

fn write_surface(writer: &mut StepWriter, surface: &NurbsSurface) -> Result<usize, String> {
    let rows = surface
        .control_points
        .iter()
        .map(|row| {
            row.iter()
                .map(|control| write_point(writer, control.point()?))
                .collect::<Result<Vec<_>, _>>()
                .map(|ids| id_list(&ids))
        })
        .collect::<Result<Vec<_>, _>>()?;
    let grid = format!("({})", rows.join(","));
    let (u_values, u_multiplicities) = knot_runs(&surface.knots_u);
    let (v_values, v_multiplicities) = knot_runs(&surface.knots_v);
    let multiplicities = |values: &[usize]| {
        format!(
            "({})",
            values
                .iter()
                .map(usize::to_string)
                .collect::<Vec<_>>()
                .join(",")
        )
    };
    let knots = |values: &[f64]| -> Result<String, String> {
        Ok(format!(
            "({})",
            values
                .iter()
                .map(|value| real(*value))
                .collect::<Result<Vec<_>, _>>()?
                .join(",")
        ))
    };
    let u_mults = multiplicities(&u_multiplicities);
    let v_mults = multiplicities(&v_multiplicities);
    let u_knots = knots(&u_values)?;
    let v_knots = knots(&v_values)?;
    let rational = surface
        .control_points
        .iter()
        .flatten()
        .any(|control| (control.w - 1.0).abs() > 1e-12);
    if !rational {
        return Ok(writer.add_fmt(format_args!(
            "B_SPLINE_SURFACE_WITH_KNOTS('',{},{},{grid},.UNSPECIFIED.,.F.,.F.,.F.,\
             {u_mults},{v_mults},{u_knots},{v_knots},.UNSPECIFIED.)",
            surface.degree_u, surface.degree_v,
        )));
    }
    let weights = format!(
        "({})",
        surface
            .control_points
            .iter()
            .map(|row| {
                row.iter()
                    .map(|control| real(control.w))
                    .collect::<Result<Vec<_>, _>>()
                    .map(|values| format!("({})", values.join(",")))
            })
            .collect::<Result<Vec<_>, _>>()?
            .join(",")
    );
    Ok(writer.add_fmt(format_args!(
        "(BOUNDED_SURFACE()B_SPLINE_SURFACE({},{},{grid},.UNSPECIFIED.,.F.,.F.,.F.)\
         B_SPLINE_SURFACE_WITH_KNOTS({u_mults},{v_mults},{u_knots},{v_knots},.UNSPECIFIED.)\
         GEOMETRIC_REPRESENTATION_ITEM()RATIONAL_B_SPLINE_SURFACE({weights})\
         REPRESENTATION_ITEM('')SURFACE())",
        surface.degree_u, surface.degree_v,
    )))
}

fn write_length_unit(writer: &mut StepWriter, unit: &str) -> Result<usize, String> {
    let normalized = unit.to_lowercase();
    if normalized == "meter" || normalized == "metre" {
        return Ok(writer.add("(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT($,.METRE.))"));
    }
    if normalized == "centimeter" || normalized == "centimetre" {
        return Ok(writer.add("(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.CENTI.,.METRE.))"));
    }
    if matches!(normalized.as_str(), "micron" | "micrometer" | "micrometre") {
        return Ok(writer.add("(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MICRO.,.METRE.))"));
    }
    if normalized == "inch" || normalized == "foot" {
        let metre = writer.add("(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT($,.METRE.))");
        let (factor, name) = if normalized == "inch" {
            (0.0254, "INCH")
        } else {
            (0.3048, "FOOT")
        };
        let measure = writer.add_fmt(format_args!(
            "LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE({}),#{metre})",
            real(factor)?
        ));
        return Ok(writer.add_fmt(format_args!(
            "(CONVERSION_BASED_UNIT('{name}',#{measure})LENGTH_UNIT()NAMED_UNIT(*))"
        )));
    }
    Ok(writer.add("(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.))"))
}

/// The outward shell (an index into `shells`, one of `outer`) that owns the
/// void `void`: the smallest by volume of those its shell lies inside. The
/// shells of a valid solid do not meet, so one point of the void (the middle
/// of its first proper edge) is inside or outside each of them throughout.
fn void_owner(
    solid: &BrepSolid,
    lookup: &ExportLookup<'_>,
    void: usize,
    outer: &[usize],
    shells: &[(usize, bool, f64)],
) -> Result<usize, String> {
    let probe = solid.shells[void]
        .faces
        .iter()
        .flat_map(|face| &face.loops)
        .flat_map(|lp| &lp.coedges)
        .find_map(|coedge| {
            let edge = lookup.edge(coedge.edge_id).ok()?;
            (!edge.degenerate).then(|| edge.curve.evaluate(0.5 * (edge.t0 + edge.t1)).ok()).flatten()
        })
        .ok_or("export_step: a void shell with no edge to place it by")?;
    let mut best: Option<usize> = None;
    for &candidate in outer {
        let alone = BrepSolid {
            shells: vec![solid.shells[candidate].clone()],
            ..solid.clone()
        };
        let class = crate::classify_point(probe, &alone, 1e-7)?.class;
        if class == crate::PointClass::In && best.is_none_or(|b| shells[candidate].2 < shells[b].2) {
            best = Some(candidate);
        }
    }
    best.ok_or_else(|| "export_step: a void shell lies inside no outward shell".into())
}

/// Whether `shell` of `solid` encloses a negative volume, as
/// `shell_signed_volume(shell) < 0` reads it, decided where it can be by the
/// sign readings (the coarse certificate, then the sign reading against bars
/// just above and below zero, whose verdicts are the exact integral's), and by
/// the integral itself only where they cannot tell.
/// The pieces a solid is written as: each shell, and inside a shell each set
/// of faces joined by edges. The reader refuses a `BREP_WITH_VOIDS` shell
/// whose volume is within its tolerance (`brep_with_voids_volume_tolerance`),
/// and a piece of no volume is never a void or a body. A subtract under 0.35.0
/// left four one-face slit shells beside the nist-ctc-02 tub (one face whose
/// only loop runs one edge out and back, area 1.3e-4 mm² along a 23 mm edge, volume about 1e-8
/// mm³ against a tolerance of 2e-3), the solid validated, and the STEP written
/// from it read back 5570 mm³ large. Refused here, naming the piece, so a
/// wrong model never leaves silently, whether the slits arrive as shells of
/// their own or inside another shell (a CLOSED_SHELL of several pieces is read
/// as one). A solid of one shell in one piece is not read: the reader holds it
/// to its own closure checks.
/// A face whose
/// only loop is two edges on one curve (`zero_area_faces`, within the weld)
/// bounds no region of its surface; a reader that measures faces (the bench's
/// harness/mass) refuses the file. nist-ctc-02's stopped-end fillet caps
/// (2026-12-03) reached the STEP this way through validation and the volume
/// guard. Refused here, naming the face.
fn faces_have_area(solid: &BrepSolid) -> Result<(), String> {
    match brep_topology::zero_area_faces(solid, crate::tolerance::COINCIDENCE_DISTANCE_FLOOR).first() {
        Some(face) => Err(format!(
            "export_step: face {} has no area: its only loop is edges {} and {}, one running along the other",
            face.face_id, face.kept_edge, face.along_edge
        )),
        None => Ok(()),
    }
}

fn shells_enclose_volume(solid: &BrepSolid) -> Result<Vec<Option<bool>>, String> {
    let mut inward: Vec<Option<bool>> = vec![None; solid.shells.len()];
    if !solid.kind.is_solid() {
        return Ok(inward);
    }
    let mut pieces: Vec<(usize, crate::topology::ShellRecord)> = Vec::new();
    for (index, shell) in solid.shells.iter().enumerate() {
        // Faces joined through a shared edge are one piece.
        let mut owner: HashMap<u64, usize> = HashMap::default();
        let mut parent: Vec<usize> = (0..shell.faces.len()).collect();
        fn root(parent: &mut [usize], mut at: usize) -> usize {
            while parent[at] != at {
                parent[at] = parent[parent[at]];
                at = parent[at];
            }
            at
        }
        for (face_index, face) in shell.faces.iter().enumerate() {
            for coedge in face.loops.iter().flat_map(|face_loop| &face_loop.coedges) {
                if let Some(&other) = owner.get(&coedge.edge_id) {
                    let (a, b) = (root(&mut parent, face_index), root(&mut parent, other));
                    parent[a] = b;
                } else {
                    owner.insert(coedge.edge_id, face_index);
                }
            }
        }
        let mut groups: HashMap<usize, Vec<usize>> = HashMap::default();
        for face_index in 0..shell.faces.len() {
            groups.entry(root(&mut parent, face_index)).or_default().push(face_index);
        }
        if groups.len() == 1 {
            pieces.push((index, shell.clone()));
            continue;
        }
        let mut groups: Vec<Vec<usize>> = groups.into_values().collect();
        groups.sort();
        for group in groups {
            let mut piece = shell.clone();
            piece.faces = group.iter().map(|&face_index| shell.faces[face_index].clone()).collect();
            pieces.push((index, piece));
        }
    }
    if pieces.len() < 2 {
        return Ok(inward);
    }
    // A shell that is one piece has its sign settled here, as
    // `shell_is_inward` would read it, and the writer takes it from here.
    let mut piece_count = vec![0usize; solid.shells.len()];
    for (index, _) in &pieces {
        piece_count[*index] += 1;
    }
    let tolerance = crate::step_import::brep_with_voids_volume_tolerance(solid);
    for (index, piece) in &pieces {
        let alone = BrepSolid { shells: vec![piece.clone()], mass_properties_cache: Default::default(), ..solid.clone() };
        // The coarse sign certificate settles most pieces: their volume lies
        // in reading ± bound, clear of the tolerance. A face its exact route
        // would decline is read whole by the coarse route instead, so that a
        // few such faces do not send the whole piece to the full integral
        // (the crossed tumbling tori's 386-face union shell: 12.6 s integrated
        // in full, host, before).
        let certificate =
            crate::mass_properties::solid_sign_coarse_certificate_exact_declined(&alone, crate::mass_properties::COARSE_SIGN_DEPTH)
                .filter(|sign| sign.reading.abs() - sign.bound > tolerance);
        if let Some(sign) = certificate {
            // The interval `reading ± bound` holds the volume and clears zero.
            if piece_count[*index] == 1 {
                inward[*index] = Some(sign.reading < 0.0);
            }
            continue;
        }
        let volume = crate::mass_properties::shell_signed_volume(piece)?;
        if piece_count[*index] == 1 {
            inward[*index] = Some(volume < 0.0);
        }
        if !(volume.abs() > tolerance)
            && !(volume < 0.0 && crate::step_import::cusp_void_volume_floor(solid, piece, None)
                .is_some_and(|floor| volume.abs() > floor))
        {
            return Err(format!(
                "export_step: shell {index} of {} has a piece of {} face(s) that encloses no volume ({volume:.3e}, \
                 tolerance {tolerance:.3e}); written out it would be read back wrong",
                solid.shells.len(),
                piece.faces.len()
            ));
        }
    }
    Ok(inward)
}

fn shell_is_inward(solid: &BrepSolid, shell: &crate::topology::ShellRecord) -> Result<bool, String> {
    let alone = BrepSolid {
        shells: vec![shell.clone()],
        mass_properties_cache: Default::default(),
        ..solid.clone()
    };
    if let Some(certificate) = crate::mass_properties::solid_sign_coarse_certificate(&alone, crate::mass_properties::COARSE_SIGN_DEPTH) {
        if certificate.reading - certificate.bound > 0.0 {
            return Ok(false);
        }
        if certificate.reading + certificate.bound < 0.0 {
            return Ok(true);
        }
    }
    if crate::mass_properties::solid_signed_volume_for_sign(&alone, 0.0)? > 0.0 {
        return Ok(false);
    }
    let below = -f64::MIN_POSITIVE;
    if !(crate::mass_properties::solid_signed_volume_for_sign(&alone, below)? > below) {
        return Ok(true);
    }
    Ok(crate::mass_properties::shell_signed_volume(shell)? < 0.0)
}

fn surface_key(face: &FaceRecord) -> usize {
    face as *const FaceRecord as usize
}

/// One use of an edge by a face's loop.  Curve-on-surface geometry is written
/// per USE — a pcurve names the surface it lives on — so the writer needs the
/// full adjacency of an edge before it can emit that edge.
struct CoedgeUse<'a> {
    surface_key: usize,
    face: &'a FaceRecord,
    coedge: &'a CoedgeRecord,
}

/// The AP242 document plus what the writer measured while producing it.
///
/// The pcurve counters are the honest half of the verify-or-omit contract in
/// `step/pcurve.rs`: a pcurve is written only when the emitted 2D geometry was
/// proved to reproduce the emitted 3D curve, and every one that could not be
/// proved is COUNTED here rather than guessed into the file.  A reader
/// reprojects an omitted pcurve exactly as it must reproject every pcurve in
/// the files this exporter wrote before curve-on-surface geometry existed.
#[derive(Clone, Debug, Default)]
pub struct StepExportReport {
    /// The Part 21 text.
    pub text: String,
    /// `PCURVE` entities written — at most one per coedge use of a
    /// non-degenerate edge.
    pub pcurves_written: usize,
    /// Coedge uses left without a pcurve because no candidate 2D geometry
    /// verified inside the export band.
    pub pcurves_omitted: usize,
    /// Edges written as `SURFACE_CURVE` (their two uses sit on two surfaces).
    pub surface_curves: usize,
    /// Edges written as `SEAM_CURVE` (both uses on ONE surface — a periodic
    /// seam, the case an importer otherwise has to re-detect geometrically).
    pub seam_curves: usize,
    /// Edges that kept a bare 3D curve for `edge_geometry`, because no pcurve
    /// survived (or a seam lost one of the pair it is required to carry).
    pub bare_curves: usize,
    /// Collapsed face boundaries written as `VERTEX_LOOP` — cone apexes and
    /// sphere poles, which this writer used to drop entirely.
    /// Counts too the faces that are all of their spline surface, stated by a
    /// pole instead of their seam ([`whole_surface`]).
    pub vertex_loops: usize,
    /// Largest MEASURED ‖S(c₂d(s)) − c₃d(s)‖ among the pcurves actually
    /// written, in model units. A pcurve written after the sample walk
    /// contributes the maximum over its samples. A pcurve written on a proof
    /// (`pcurves_certified`) contributes only the readings taken for it: its two ends, and
    /// mid-span for a circular rim. What lies between those readings is
    /// covered by `max_certified_bound`, so a reader that wants one number
    /// for the whole file takes the larger of the two fields.
    pub max_pcurve_deviation: f64,
    /// Pcurves written on a proved bound on their deviation instead of the
    /// sample walk.
    pub pcurves_certified: usize,
    /// Largest PROVED bound on ‖S(c₂d(s)) − c₃d(s)‖ among the certified
    /// pcurves, in model units: every point of each lies within its bound,
    /// and each bound is inside the export band. A bound, not a measurement
    /// (it includes an allowance for rounding). Zero when none was certified.
    pub max_certified_bound: f64,
    /// Largest deviation among the BEST candidate for each OMITTED pcurve —
    /// how far the closest miss was, so an omission can be diagnosed as "a
    /// candidate applied and missed the band by this much" rather than only
    /// counted. Zero when nothing was omitted.
    ///
    /// It is infinite when ANY omission had no candidate proposed at all, which
    /// then hides the finite misses behind it — the two omission classes share
    /// one counter. Splitting them is a follow-up; the max is the useful half,
    /// because it is the finite value that says whether widening the band would
    /// have helped.
    pub worst_omitted_deviation: f64,
    /// DISTINCT PMI reference names (`{body}`, `{body}:face`, `{body}@x,y,z`)
    /// that named no entity in the written file, so every annotation on them
    /// was skipped. Zero for a file whose PMI all resolved. The structured
    /// (assembly) lane is what can move a reference: a component's geometry is
    /// written into the PART's product, and a stale reference to a body that no
    /// longer exists is counted here rather than dropped in silence.
    pub pmi_unresolved_references: usize,
    /// PRODUCTs written. `1` for the flat lane; the structured lane writes one
    /// per distinct part plus one for the root document.
    pub products: usize,
    /// `NEXT_ASSEMBLY_USAGE_OCCURRENCE` edges written — the placed component
    /// instances. Zero for the flat lane.
    pub occurrences: usize,
    /// `STYLED_ITEM`s written for GEOMETRY colour — one per coloured body and
    /// per coloured face (`step/styles.rs`). Zero when the caller passed no
    /// colours, or when none of the names it passed named written geometry;
    /// the PMI block's own styled item is not counted here.
    pub styled_items: usize,
}

/// Serialize exact NURBS BREP topology as an AP242 STEP Part 21 document.
///
/// `unit` LABELS the caller's coordinates (`SI_UNIT($,.METRE.)`, `.MILLI.`,
/// inch and foot conversion factors): the writer does not scale them. A
/// kernel body is in millimetres, so a metre-unit file wants the body
/// pre-scaled by 1e-3 (`transform_brep` with a uniform scale) first; a
/// millimetre body written under `"meter"` re-imports at 1e9 × its volume
/// (measured 2026-10-03).
pub fn export_step(
    solids: &[BrepSolid],
    name: &str,
    unit: &str,
    timestamp: &str,
) -> Result<String, String> {
    export_step_report(solids, name, unit, timestamp).map(|report| report.text)
}

/// [`export_step`] plus the pcurve-coverage measurements behind the file.
/// Every body is written under the part name; no PMI.
pub fn export_step_report(
    solids: &[BrepSolid],
    name: &str,
    unit: &str,
    timestamp: &str,
) -> Result<StepExportReport, String> {
    let named: Vec<(String, &BrepSolid)> = solids
        .iter()
        .map(|solid| (name.to_string(), solid))
        .collect();
    export_step_report_named(&named, name, unit, timestamp, None, None)
}

/// The full writer: each body carries its SCENE NAME (`MANIFOLD_SOLID_BREP`
/// name — and the key the PMI references resolve through), and an optional
/// PMI block is written as AP242 semantic representation + polyline
/// presentation + saved views ([`pmi`]).
/// Where an exported geometry entity lives: the product whose shape it helps
/// define, and the representation that carries it. PMI attaches a shape aspect
/// to the OWNING product, which in a structured (assembly) export is the part's
/// own product, not the root document's.
#[derive(Clone, Copy)]
pub(crate) struct StepItemOwner {
    pub product_shape: usize,
    pub representation: usize,
}

/// One product's geometry, written but not yet bound to a product definition.
/// The name lists are flat (not maps) because the same part can be reachable
/// under several occurrence paths, and each path registers its own alias.
#[derive(Default)]
pub(crate) struct ProductGeometry {
    /// Body name -> its STEP solid entity, in emission order. Inward shells
    /// belong to one `BREP_WITH_VOIDS`; independent outward shells each emit a
    /// `MANIFOLD_SOLID_BREP`. A coloured body is styled on this entity
    /// (`step/styles.rs`), and the representation's item list is the ids alone.
    pub solids: Vec<(String, usize)>,
    /// Face name -> its `ADVANCED_FACE`.
    pub faces: Vec<(String, usize)>,
    /// Edge name -> its `EDGE_CURVE`.
    pub edges: Vec<(String, usize)>,
    /// Body name -> that body's `VERTEX_POINT`s (LOCAL point, entity id).
    pub vertices: Vec<(String, Vec<(Vec3, usize)>)>,
}

/// The PMI reference maps, folded from every product's [`ProductGeometry`] once
/// its owner is known. A structured export registers each product's entities
/// under EVERY occurrence path that reaches it (`ACOMP3:`, `ACOMP5:ACOMP1:`),
/// which is exactly how the document names a component's geometry.
#[derive(Default)]
pub(crate) struct StepNameMaps {
    pub faces: HashMap<String, (usize, StepItemOwner)>,
    pub edges: HashMap<String, (usize, StepItemOwner)>,
    /// Body name -> its owner and its `VERTEX_POINT`s in ROOT (document) space,
    /// because that is the frame a `{body}@x,y,z` PMI reference is written in.
    pub vertices: HashMap<String, (StepItemOwner, Vec<(Vec3, usize)>)>,
}

impl StepNameMaps {
    /// Register one product's entities under an occurrence path: `prefix` is the
    /// chained component namespace (`""` at the root), `world` maps the
    /// product's local frame into root space.
    pub(crate) fn register(
        &mut self,
        geometry: &ProductGeometry,
        owner: StepItemOwner,
        prefix: &str,
        world: &Mat4,
    ) {
        for (name, id) in &geometry.faces {
            self.faces
                .entry(format!("{prefix}{name}"))
                .or_insert((*id, owner));
        }
        for (name, id) in &geometry.edges {
            self.edges
                .entry(format!("{prefix}{name}"))
                .or_insert((*id, owner));
        }
        for (name, points) in &geometry.vertices {
            let placed = points
                .iter()
                .map(|(point, id)| (transform_point(world, *point), *id))
                .collect();
            self.vertices
                .entry(format!("{prefix}{name}"))
                .or_insert((owner, placed));
        }
    }
}

/// The file-wide entities every product's geometry is expressed against. One
/// set per FILE, shared by every product a structured export writes.
pub(crate) struct StepFileContexts {
    pub product_context: usize,
    pub definition_context: usize,
    pub geometry_context: usize,
    pub parametric_context: usize,
    pub length_unit: usize,
    pub angle_unit: usize,
    /// The IDENTITY `AXIS2_PLACEMENT_3D` — the first item of every shape
    /// representation, and `item_1` of every assembly placement's
    /// `ITEM_DEFINED_TRANSFORMATION` (the child frame's own origin).
    pub axis: usize,
}

/// Write the header entities every AP242 body in this file shares.
pub(crate) fn write_file_contexts(
    writer: &mut StepWriter,
    unit: &str,
) -> Result<StepFileContexts, String> {
    let application = writer.add("APPLICATION_CONTEXT('managed model based 3d engineering')");
    writer.add_fmt(format_args!(
        "APPLICATION_PROTOCOL_DEFINITION('international standard','ap242_managed_model_based_3d_engineering',2014,#{application})"
    ));
    let product_context = writer.add_fmt(format_args!("PRODUCT_CONTEXT('',#{application},'mechanical')"));
    let definition_context = writer.add_fmt(format_args!(
        "PRODUCT_DEFINITION_CONTEXT('part definition',#{application},'design')"
    ));
    let length_unit = write_length_unit(writer, unit)?;
    let angle_unit = writer.add("(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.))");
    let solid_angle_unit = writer.add("(NAMED_UNIT(*)SI_UNIT($,.STERADIAN.)SOLID_ANGLE_UNIT())");
    let uncertainty = writer.add_fmt(format_args!(
        "UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-6),#{length_unit},'distance_accuracy_value','')"
    ));
    let geometry_context = writer.add_fmt(format_args!(
        "(GEOMETRIC_REPRESENTATION_CONTEXT(3)\
         GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#{uncertainty}))\
         GLOBAL_UNIT_ASSIGNED_CONTEXT((#{length_unit},#{angle_unit},#{solid_angle_unit}))\
         REPRESENTATION_CONTEXT('',''))"
    ));
    // ONE parametric context for every DEFINITIONAL_REPRESENTATION in the file.
    // It carries no unit assignment, so the importer's file-scale search
    // (`derive_length_scale_mm`, which keys on GLOBAL_UNIT_ASSIGNED_CONTEXT /
    // LENGTH_UNIT) cannot mistake it for the geometric context.
    let parametric_context = writer.add(
        "(GEOMETRIC_REPRESENTATION_CONTEXT(2)\
         PARAMETRIC_REPRESENTATION_CONTEXT()\
         REPRESENTATION_CONTEXT('2D SPACE',''))",
    );
    let origin = write_point(writer, Vec3::default())?;
    let direction_z = writer.add("DIRECTION('',(0.,0.,1.))");
    let direction_x = writer.add("DIRECTION('',(1.,0.,0.))");
    let axis = writer.add_fmt(format_args!(
        "AXIS2_PLACEMENT_3D('',#{origin},#{direction_z},#{direction_x})"
    ));
    Ok(StepFileContexts {
        product_context,
        definition_context,
        geometry_context,
        parametric_context,
        length_unit,
        angle_unit,
        axis,
    })
}

/// The product-definition chain of ONE product: what a `NEXT_ASSEMBLY_USAGE_
/// OCCURRENCE` references and what a `SHAPE_DEFINITION_REPRESENTATION` binds to
/// its geometry.
pub(crate) struct ProductIds {
    pub definition: usize,
    pub product_shape: usize,
}

/// PRODUCT -> PRODUCT_DEFINITION -> PRODUCT_DEFINITION_SHAPE for one product.
/// `id` is the vendor part number (`PRODUCT.id`); the name is used when empty.
/// `category` is the `PRODUCT_RELATED_PRODUCT_CATEGORY` name — `'part'` for a
/// leaf, `'assembly'` for a product that places others, which is the
/// distinction a receiving system reads to build its own structure tree.
pub(crate) fn write_product(
    writer: &mut StepWriter,
    contexts: &StepFileContexts,
    name: &str,
    id: &str,
    category: &str,
) -> ProductIds {
    let safe_name = step_string(name);
    let safe_id = step_string(if id.is_empty() { name } else { id });
    let product_context = contexts.product_context;
    let definition_context = contexts.definition_context;
    let product = writer.add_fmt(format_args!(
        "PRODUCT('{safe_id}','{safe_name}','',(#{product_context}))"
    ));
    writer.add_fmt(format_args!(
        "PRODUCT_RELATED_PRODUCT_CATEGORY('{}','',(#{product}))",
        step_string(category)
    ));
    let formation = writer.add_fmt(format_args!("PRODUCT_DEFINITION_FORMATION('','',#{product})"));
    let definition = writer.add_fmt(format_args!(
        "PRODUCT_DEFINITION('design','',#{formation},#{definition_context})"
    ));
    let product_shape = writer.add_fmt(format_args!("PRODUCT_DEFINITION_SHAPE('','',#{definition})"));
    ProductIds {
        definition,
        product_shape,
    }
}

/// Validate every body the way the export gate requires, then write each one's
/// exact topology as a `MANIFOLD_SOLID_BREP` named by its scene name.
///
/// This is the whole geometry writer, factored out of the single-product lane so
/// the structured (assembly) lane can call it once PER PRODUCT into the same
/// file. It appends to `writer` and reads only file-wide entities, so products
/// share surfaces with nothing and cannot collide.
///
/// `references` are the names the file's PMI will look its geometry up by
/// ([`pmi::referenced_names`]): what they name is written.
pub(crate) fn write_product_geometry(
    writer: &mut StepWriter,
    contexts: &StepFileContexts,
    bodies: &[(String, &BrepSolid)],
    references: &[&str],
    report: &mut StepExportReport,
) -> Result<ProductGeometry, String> {
    distinct_vertex_edges::with_export_bodies(bodies, |bodies| {
        write_prepared_product_geometry(writer, contexts, bodies, references, report)
    })
}

fn write_prepared_product_geometry(
    writer: &mut StepWriter,
    contexts: &StepFileContexts,
    bodies: &[(String, &BrepSolid)],
    references: &[&str],
    report: &mut StepExportReport,
) -> Result<ProductGeometry, String> {
    let mut settled_signs: Vec<Vec<Option<bool>>> = Vec::with_capacity(bodies.len());
    for (_, solid) in bodies {
        let policy = KernelTolerances::for_solid(solid, 1e-7);
        let issues = solid.validate_with_tolerances(&KernelTolerances {
            pcurve_consistency: policy.export_knit,
            ..policy
        });
        if !issues.is_empty() {
            return Err(format!("export_step: invalid solid: {issues:?}"));
        }
        settled_signs.push(shells_enclose_volume(solid)?);
        faces_have_area(solid)?;
    }
    let parametric_context = contexts.parametric_context;
    let mut written = ProductGeometry::default();
    for (body_index, (solid_name, solid)) in bodies.iter().enumerate() {
        let solid = *solid;
        let solid_name = solid_name.as_str();
        let lookup = ExportLookup::new(solid);
        let tolerances = KernelTolerances::for_solid(solid, 1e-7);
        let band = tolerances.export_knit;
        // Reader trim repair couples adjacent faces through shared edges. If
        // an extrusion boundary already misses the export band, preserve the
        // solid's bounded extrusion charts together, not just the loose face.
        let retain_extrusion_charts = solid.shells.iter().flat_map(|s|&s.faces)
                .filter(|face|face.surface.analytic().is_none() && face.surface.linear_extrusion().is_some())
                .any(|face|face.loops.iter().flat_map(|l|&l.coedges).any(|coedge| {
                    let Ok(edge) = lookup.edge(coedge.edge_id) else { return true; };
                    crate::measure_edge_against_pcurve_image(&face.surface,&coedge.pcurve,
                        edge,coedge.forward,band).map_or(true,|m|m.deviation()>band)
                }));
        let mut vertex_ids = HashMap::<u64, usize>::default();
        let mut edge_ids = HashMap::<u64, usize>::default();
        let mut surfaces = HashMap::<usize, (usize, bool, EmittedSurface)>::default();
        use brep_geometry::env_read::Mode;
        let partial_mode = partial_cylinder_output_mode();
        let cone_torus_mode = partial_cone_torus_output_mode();
        let spline_revolution_mode = partial_spline_revolution::output_mode();
        let mut spline_revolution_trims = HashMap::<(usize, u64), pcurve::PcurveOutcome>::default();
        let mut partial_checks = HashMap::<usize, (&str, EmittedSurface)>::default();
        let mut emitted_shells = Vec::new();
        for (shell_index, shell) in solid.shells.iter().enumerate() {
            // Pass 1 — SURFACES. A pcurve references the surface entity it
            // parameterizes, so every surface id has to exist before the first
            // edge is written. (Before curve-on-surface geometry the writer
            // could emit surfaces after the loops; it no longer can.)
            for face in &shell.faces {
                let key = surface_key(face);
                if surfaces.contains_key(&key) {
                    continue;
                }
                let retained = retain_extrusion_charts && face.surface.analytic().is_none();
                let partial = (partial_mode != crate::env_read::Mode::Off && !retained)
                    .then(|| recognize_partial_cylinder(&face.surface)).flatten();
                let sector = if cone_torus_mode != Mode::Off && !retained && partial.is_none() {
                    recognize_partial_cone_torus(&face.surface)
                        .and_then(|carrier| Some((partial_cone_torus_chart(&carrier, false)?, carrier)))
                } else {
                    None
                };
                if let Some(cylinder) = &partial {
                    if partial_mode == Mode::Check {
                        eprintln!("partial-cylinder STEP face={} radius={:.9e} sweep={:.9e} reversed={}",
                            face.id, cylinder.radius, cylinder.sweep, cylinder.reversed());
                        partial_checks.insert(key, ("partial-cylinder", cylinder_chart(&cylinder.frame, cylinder.radius)));
                    }
                }
                if let Some((chart, carrier)) = &sector {
                    if cone_torus_mode == Mode::Check {
                        eprintln!("partial-cone-torus STEP face={} carrier={:?} sweep={:.9e} reversed={}",
                            face.id, carrier.kind, carrier.sweep, carrier.reversed());
                        partial_checks.insert(key, ("partial-cone-torus", chart.clone()));
                    }
                }
                let analytic = if retained {
                    None
                } else if let Some(cylinder) = partial.filter(|_| partial_mode == Mode::On) {
                    Some(write_cylinder(writer, &cylinder.frame, cylinder.radius, cylinder.reversed())?)
                } else if let Some((chart, carrier)) = sector.filter(|_| cone_torus_mode == Mode::On) {
                    Some(write_cone_or_torus(writer, chart, carrier.reversed())?)
                } else {
                    write_analytic_surface(writer, &face.surface)?
                };
                if analytic.is_none() && spline_revolution_mode != Mode::Off {
                    if let Some((chart, flipped)) = partial_spline_revolution::chart(&face.surface) {
                        match partial_spline_revolution::preflight(&lookup, face, &chart, tolerances.model) {
                            Ok(trims) if spline_revolution_mode == Mode::On => {
                                let id = write_spline_revolution(writer, &chart)?;
                                spline_revolution_trims.extend(
                                    trims.into_iter().map(|(coedge, trim)| ((key, coedge), trim)),
                                );
                                surfaces.insert(key, (id, flipped, chart));
                                continue;
                            }
                            Ok(trims) => {
                                let worst = trims.iter().map(|(_, trim)| trim.deviation).fold(0.0, f64::max);
                                eprintln!("partial spline revolution STEP face={} accepted trims={} worst={worst:.9e}",
                                    face.id, trims.len());
                            }
                            Err(reason) if spline_revolution_mode == Mode::Check => {
                                eprintln!("partial spline revolution STEP face={} declined: {reason}", face.id);
                            }
                            Err(_) => {}
                        }
                    }
                }
                let entry = match analytic {
                    Some(triple) => triple,
                    None => (
                        write_surface(writer, &face.surface)?,
                        false,
                        EmittedSurface::Spline,
                    ),
                };
                surfaces.insert(key, entry);
            }

            // Pass 2 — ADJACENCY. Which faces use each edge, in first-encounter
            // order so the emitted entity numbering stays deterministic.
            let mut edge_uses = HashMap::<u64, Vec<CoedgeUse>>::default();
            let mut edge_order: Vec<u64> = Vec::new();
            // Faces that are all of their spline surface, stated by a pole.
            let mut whole_surfaces = HashMap::<usize, u64>::default();
            for face in &shell.faces {
                let key = surface_key(face);
                if matches!(surfaces[&key].2, EmittedSurface::Spline)
                    && !whole_surface::is_referred_to(references, solid_name, &lookup, face)?
                {
                    if let Some(pole) = whole_surface::pole_vertex(&lookup, face)? {
                        whole_surfaces.insert(key, pole);
                        continue;
                    }
                }
                for loop_record in &face.loops {
                    for coedge in &loop_record.coedges {
                        let edge = lookup.edge(coedge.edge_id)?;
                        if edge.degenerate {
                            continue;
                        }
                        let uses = edge_uses.entry(edge.id).or_default();
                        if uses.is_empty() {
                            edge_order.push(edge.id);
                        }
                        uses.push(CoedgeUse {
                            surface_key: surface_key(face),
                            face,
                            coedge,
                        });
                    }
                }
            }

            // Pass 3 — EDGES with their curve-on-surface geometry.
            for edge_id in &edge_order {
                if edge_ids.contains_key(edge_id) {
                    continue;
                }
                let edge = lookup.edge(*edge_id)?;
                let (curve, emitted_curve) = write_edge_geometry(writer, edge)?;
                let uses = &edge_uses[edge_id];
                // Two uses on ONE surface is a periodic seam: the two halves of
                // the edge sit on opposite domain boundaries and the reader is
                // told so explicitly instead of having to rediscover it.
                let seam = uses.len() == 2 && uses[0].surface_key == uses[1].surface_key;
                let mut pcurves: Vec<(usize, Pcurve2d)> = Vec::new();
                let mut omitted = 0usize;
                if uses.len() == 2 {
                    // Slot order for a seam: the FORWARD-oriented coedge first,
                    // the reversed one second — the pairing other
                    // writers and readers use.
                    let mut ordered: Vec<&CoedgeUse> = uses.iter().collect();
                    if seam && !ordered[0].coedge.forward {
                        ordered.swap(0, 1);
                    }
                    for coedge_use in ordered {
                        // The stored pcurve runs in LOOP direction; the edge's
                        // geometry runs in EDGE direction. Fraction-synchronised
                        // reversal is exact, so a reversed coedge's pcurve is
                        // simply flipped before it is expressed.
                        let oriented = if coedge_use.coedge.forward {
                            coedge_use.coedge.pcurve.clone()
                        } else {
                            coedge_use.coedge.pcurve.reversed()?
                        };
                        let (surface_id, _, emitted_surface) = &surfaces[&coedge_use.surface_key];
                        let outcome = if let Some(trim) =
                            spline_revolution_trims.remove(&(coedge_use.surface_key, coedge_use.coedge.id))
                        {
                            trim
                        } else {
                            build_pcurve(
                                &coedge_use.face.surface,
                                emitted_surface,
                                &emitted_curve,
                                &oriented,
                                band,
                            )?
                        };
                        if let Some((label, chart)) = partial_checks.get(&coedge_use.surface_key) {
                            match build_pcurve(&coedge_use.face.surface, chart, &emitted_curve, &oriented, band) {
                                Ok(candidate) => eprintln!("{label} STEP coedge={} legacy={} proposed={} deviation={:.9e}",
                                    coedge_use.coedge.id, outcome.curve.is_some(), candidate.curve.is_some(), candidate.deviation),
                                Err(error) => eprintln!("{label} STEP coedge={} proposed error: {error}", coedge_use.coedge.id),
                            }
                        }
                        match outcome.curve {
                            Some(curve_2d) => {
                                report.max_pcurve_deviation =
                                    report.max_pcurve_deviation.max(outcome.deviation);
                                if let Some(bound) = outcome.bound {
                                    report.pcurves_certified += 1;
                                    report.max_certified_bound = report.max_certified_bound.max(bound);
                                }
                                pcurves.push((*surface_id, curve_2d));
                            }
                            None => {
                                omitted += 1;
                                if outcome.deviation.is_finite() {
                                    report.worst_omitted_deviation =
                                        report.worst_omitted_deviation.max(outcome.deviation);
                                } else {
                                    report.worst_omitted_deviation = f64::INFINITY;
                                }
                            }
                        }
                    }
                }
                // A SEAM_CURVE is required to carry BOTH pcurves on the one
                // surface, so a seam that lost one falls all the way back to a
                // bare 3D curve rather than to a half-described seam.
                if seam && pcurves.len() != 2 {
                    omitted += pcurves.len();
                    pcurves.clear();
                }
                report.pcurves_omitted += omitted;
                report.pcurves_written += pcurves.len();
                let geometry = if pcurves.is_empty() {
                    report.bare_curves += 1;
                    curve
                } else {
                    let ids = pcurves
                        .iter()
                        .map(|(surface_id, curve_2d)| {
                            write_pcurve_entity(
                                writer,
                                *surface_id,
                                parametric_context,
                                curve_2d,
                            )
                        })
                        .collect::<Result<Vec<_>, String>>()?;
                    let keyword = if seam {
                        report.seam_curves += 1;
                        "SEAM_CURVE"
                    } else {
                        report.surface_curves += 1;
                        "SURFACE_CURVE"
                    };
                    // master_representation is .CURVE_3D.: our 3D curves are
                    // the exact authority the whole kernel and the export gate
                    // treat them as, and the pcurves above are verified AGAINST
                    // them. Promoting an approximation to master would be the
                    // one claim this writer must not make.
                    writer.add_fmt(format_args!(
                        "{keyword}('',#{curve},{},.CURVE_3D.)",
                        id_list(&ids)
                    ))
                };
                let start = vertex_step_id(writer, &mut vertex_ids, &lookup, edge.start_vertex_id)?;
                let end = vertex_step_id(writer, &mut vertex_ids, &lookup, edge.end_vertex_id)?;
                let step_id =
                    writer.add_fmt(format_args!("EDGE_CURVE('',#{start},#{end},#{geometry},.T.)"));
                edge_ids.insert(edge.id, step_id);
                if let Some(edge_name) = edge.name.as_deref() {
                    written.edges.push((edge_name.to_string(), step_id));
                }
            }

            // Pass 4 — LOOPS and FACES over the ids the passes above fixed.
            let mut face_ids = Vec::new();
            for face in &shell.faces {
                let mut bound_ids = Vec::new();
                let whole_surface = whole_surfaces.get(&surface_key(face));
                if let Some(pole) = whole_surface {
                    let vertex = vertex_step_id(writer, &mut vertex_ids, &lookup, *pole)?;
                    let vertex_loop = writer.add_fmt(format_args!("VERTEX_LOOP('',#{vertex})"));
                    report.vertex_loops += 1;
                    bound_ids.push(writer.add_fmt(format_args!("FACE_BOUND('',#{vertex_loop},.T.)")));
                }
                let edge_loops = if whole_surface.is_some() { &[][..] } else { &face.loops[..] };
                for (loop_index, loop_record) in edge_loops.iter().enumerate() {
                    let mut oriented_edges = Vec::new();
                    for coedge in &loop_record.coedges {
                        let edge = lookup.edge(coedge.edge_id)?;
                        if edge.degenerate {
                            continue;
                        }
                        let edge_id = *edge_ids
                            .get(&edge.id)
                            .ok_or_else(|| format!("export_step: unwritten edge {}", edge.id))?;
                        let orientation = if coedge.forward { ".T." } else { ".F." };
                        oriented_edges.push(
                            writer.add_fmt(format_args!("ORIENTED_EDGE('',*,*,#{edge_id},{orientation})")),
                        );
                    }
                    let kind = if loop_index == 0 {
                        "FACE_OUTER_BOUND"
                    } else {
                        "FACE_BOUND"
                    };
                    if oriented_edges.is_empty() {
                        // A bound left empty by the degenerate-edge skip is a
                        // COLLAPSED boundary — a cone apex, a sphere pole —
                        // and AP242 spells that `VERTEX_LOOP`, not nothing.
                        // Dropping it (what this writer did before) deletes the
                        // apex from the face's parameter domain, so an imported
                        // pointed cone lost its apex bound on re-export and
                        // every reader had to re-synthesise it from the
                        // surface's own degeneracy. A MIXED loop keeps the
                        // skip: that is a common write convention, importers
                        // (ours included) rebuild those, and the
                        // advanced-face conformance class permits vertex loops
                        // but not zero-length edge curves.
                        let Some(coedge) = loop_record.coedges.first() else {
                            continue;
                        };
                        let collapsed = lookup.edge(coedge.edge_id)?;
                        let vertex = vertex_step_id(
                            writer,
                            &mut vertex_ids,
                            &lookup,
                            collapsed.start_vertex_id,
                        )?;
                        let vertex_loop = writer.add_fmt(format_args!("VERTEX_LOOP('',#{vertex})"));
                        report.vertex_loops += 1;
                        bound_ids.push(writer.add_fmt(format_args!("{kind}('',#{vertex_loop},.T.)")));
                        continue;
                    }
                    let edge_loop =
                        writer.add_fmt(format_args!("EDGE_LOOP('',{})", id_list(&oriented_edges)));
                    bound_ids.push(writer.add_fmt(format_args!("{kind}('',#{edge_loop},.T.)")));
                }
                let (surface, flipped, _) = surfaces[&surface_key(face)];
                // `flipped` analytic entities are written with the reverse of
                // the stored NURBS orientation, so invert the flag to keep the
                // face normal identical through the round trip.
                let sense = if face.same_sense != flipped {
                    ".T."
                } else {
                    ".F."
                };
                let face_step_id = writer.add_fmt(format_args!(
                    "ADVANCED_FACE('',{},#{surface},{sense})",
                    id_list(&bound_ids)
                ));
                if let Some(face_name) = face.name.as_deref() {
                    written.faces.push((face_name.to_string(), face_step_id));
                }
                face_ids.push(face_step_id);
            }
            let closed_shell = writer.add_fmt(format_args!("CLOSED_SHELL('',{})", id_list(&face_ids)));
            // A void is a shell of negative volume; its size is read only
            // where a void must choose among outward shells (below).
            // A shell `shells_enclose_volume` read whole already has its sign
            // (the coarse certificate or the integral); only the others are
            // read again.
            let settled = settled_signs[body_index].get(shell_index).copied().flatten();
            let inward = solid.shells.len() > 1
                && match settled {
                    Some(inward) => inward,
                    None => shell_is_inward(solid, shell)?,
                };
            emitted_shells.push((closed_shell, inward, f64::NAN));
        }
        if emitted_shells.iter().any(|&(_, inward, _)| inward) {
            let outer: Vec<usize> = (0..emitted_shells.len()).filter(|&i| !emitted_shells[i].1).collect();
            if outer.is_empty() {
                return Err("export_step: a solid with voids must have an outward shell".into());
            }
            // Each void belongs to the smallest outward shell around it: one
            // body per outward shell, its voids those it owns (several bodies
            // nested in each other's hollows are several solids in STEP).
            let mut owned: Vec<Vec<usize>> = vec![Vec::new(); emitted_shells.len()];
            if outer.len() > 1 {
                for (index, shell) in solid.shells.iter().enumerate() {
                    emitted_shells[index].2 = crate::mass_properties::shell_signed_volume(shell)?.abs();
                }
            }
            for void in (0..emitted_shells.len()).filter(|&i| emitted_shells[i].1) {
                let owner = if outer.len() == 1 {
                    outer[0]
                } else {
                    void_owner(solid, &lookup, void, &outer, &emitted_shells)?
                };
                owned[owner].push(void);
            }
            for &shell in &outer {
                let closed_shell = emitted_shells[shell].0;
                let body_id = if owned[shell].is_empty() {
                    writer.add_fmt(format_args!("MANIFOLD_SOLID_BREP('{}',#{closed_shell})", step_string(solid_name)))
                } else {
                    let voids = owned[shell].iter()
                        .map(|&void| writer.add_fmt(format_args!("ORIENTED_CLOSED_SHELL('',*,#{},.T.)", emitted_shells[void].0)))
                        .collect::<Vec<_>>();
                    writer.add_fmt(format_args!(
                        "BREP_WITH_VOIDS('{}',#{closed_shell},{})", step_string(solid_name), id_list(&voids)
                    ))
                };
                written.solids.push((solid_name.to_string(), body_id));
            }
        } else {
            for (closed_shell, _, _) in emitted_shells {
                let body_id = writer.add_fmt(format_args!(
                    "MANIFOLD_SOLID_BREP('{}',#{closed_shell})", step_string(solid_name)
                ));
                written.solids.push((solid_name.to_string(), body_id));
            }
        }
        // The vertices this solid wrote, for `{solid}@x,y,z` PMI references.
        let mut points: Vec<(Vec3, usize)> = Vec::with_capacity(vertex_ids.len());
        for (vertex_id, step_id) in &vertex_ids {
            points.push((lookup.vertex(*vertex_id)?.point, *step_id));
        }
        written.vertices.push((solid_name.to_string(), points));
    }
    Ok(written)
}

/// Wrap the written entities in the Part 21 envelope and run the emitted-text
/// audits — the last step of every export lane.
pub(crate) fn finish_step_file(
    writer: StepWriter,
    name: &str,
    timestamp: &str,
    report: &mut StepExportReport,
) -> Result<(), String> {
    let safe_name = step_string(name);
    let safe_timestamp = step_string(file_timestamp::for_header(timestamp));
    // the lines below joined by a newline, the last one empty
    let data = writer.data();
    let mut output = String::with_capacity(data.len() + safe_name.len() + safe_timestamp.len() + 320);
    output.push_str("ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION((''),'2;1');\n");
    {
        use std::fmt::Write;
        let _ = write!(
            output,
            "FILE_NAME('{safe_name}.step','{safe_timestamp}',(''),(''),'brep-kernel-rs','brep-kernel-rs','');\n"
        );
    }
    output.push_str("FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF { 1 0 10303 442 1 1 4 }'));\nENDSEC;\nDATA;\n");
    output.push_str(data);
    output.push_str("\nENDSEC;\nEND-ISO-10303-21;\n");
    let manifold_issues = audit_step_manifold(&output);
    if !manifold_issues.is_empty() {
        return Err(format!(
            "export_step: emitted AP242 manifold audit failed: {}",
            manifold_issues.join("; ")
        ));
    }
    let pcurve_issues = audit_step_pcurves(&output);
    if !pcurve_issues.is_empty() {
        return Err(format!(
            "export_step: emitted AP242 pcurve audit failed: {}",
            pcurve_issues.join("; ")
        ));
    }
    report.text = output;
    Ok(())
}

/// The full single-product writer: each body carries its SCENE NAME
/// (`MANIFOLD_SOLID_BREP` name — and the key the PMI references resolve
/// through), and an optional PMI block is written as AP242 semantic
/// representation + polyline presentation + saved views (`pmi`).
///
/// This is the FLAT lane: one `PRODUCT`, every body in it, no assembly
/// structure. A document with components goes through
/// [`assembly::export_step_assembly_report`] instead.
pub fn export_step_report_named(
    solids: &[(String, &BrepSolid)],
    name: &str,
    unit: &str,
    timestamp: &str,
    pmi: Option<&StepPmi<'_>>,
    colors: Option<&StepColors>,
) -> Result<StepExportReport, String> {
    if solids.is_empty() {
        return Err("export_step: at least one solid is required".into());
    }
    let mut report = StepExportReport {
        products: 1,
        ..StepExportReport::default()
    };
    let mut writer = StepWriter::default();
    let contexts = write_file_contexts(&mut writer, unit)?;
    let references = pmi::referenced_names(pmi.map(|pmi| pmi.report));
    let geometry = write_product_geometry(&mut writer, &contexts, solids, &references, &mut report)?;
    let mut items = vec![contexts.axis];
    items.extend(geometry.solids.iter().map(|(_, id)| *id));
    let geometry_context = contexts.geometry_context;
    let representation = writer.add_fmt(format_args!(
        "ADVANCED_BREP_SHAPE_REPRESENTATION('',{},#{geometry_context})",
        id_list(&items)
    ));
    let product = write_product(&mut writer, &contexts, name, "", "part");
    let product_shape = product.product_shape;
    writer.add_fmt(format_args!(
        "SHAPE_DEFINITION_REPRESENTATION(#{product_shape},#{representation})"
    ));
    // Geometry colour, before the PMI block so a file's presentation styles read
    // in geometry order. The flat lane's bodies carry their document names with
    // no component namespace, so the ONE prefix to resolve through is the empty
    // one.
    if let Some(colors) = colors.filter(|colors| !colors.is_empty()) {
        let items = styles::styled_items(&geometry, colors, &[String::new()]);
        report.styled_items = styles::write_geometry_styles(&mut writer, geometry_context, &items)?;
    }
    if let Some(pmi) = pmi {
        let mut names = StepNameMaps::default();
        names.register(
            &geometry,
            StepItemOwner {
                product_shape,
                representation,
            },
            "",
            &MAT4_IDENTITY,
        );
        let context = pmi::StepContext {
            product_shape,
            representation,
            geometry_context,
            length_unit: contexts.length_unit,
            angle_unit: contexts.angle_unit,
            faces: &names.faces,
            edges: &names.edges,
            vertices: &names.vertices,
        };
        report.pmi_unresolved_references = pmi::write_pmi(&mut writer, &context, pmi)?;
    }
    finish_step_file(writer, name, timestamp, &mut report)?;
    Ok(report)
}

/// VERTEX_POINT for a kernel vertex, written once per solid.
fn vertex_step_id(
    writer: &mut StepWriter,
    vertex_ids: &mut HashMap<u64, usize>,
    lookup: &ExportLookup<'_>,
    id: u64,
) -> Result<usize, String> {
    if let Some(step_id) = vertex_ids.get(&id) {
        return Ok(*step_id);
    }
    let point = write_point(writer, lookup.vertex(id)?.point)?;
    let step_id = writer.add_fmt(format_args!("VERTEX_POINT('',#{point})"));
    vertex_ids.insert(id, step_id);
    Ok(step_id)
}

/// Entity id -> body, for the serialized-text audits.  One entity per line is
/// this writer's own invariant, so the "parse" is a split.
fn step_entity_bodies(step: &str) -> EntityBodies<'_> {
    let mut dense: Vec<Option<&str>> = Vec::new();
    let mut sparse: HashMap<u64, &str> = HashMap::default();
    for (id, body) in step.lines().filter_map(entity_line) {
        // A writer's ids run 1, 2, 3, ...: a table by id, the last body of an
        // id kept as a map keeps it; any id far past the lines read so far
        // goes to the map.
        match usize::try_from(id).ok().filter(|&index| index <= dense.len() + 1024) {
            Some(index) if sparse.is_empty() => {
                if index >= dense.len() {
                    dense.resize(index + 1, None);
                }
                dense[index] = Some(body);
            }
            _ => {
                if sparse.is_empty() {
                    sparse.extend(dense.drain(..).enumerate().filter_map(|(index, body)| body.map(|body| (index as u64, body))));
                }
                sparse.insert(id, body);
            }
        }
    }
    EntityBodies { dense, sparse }
}

/// Entity bodies by id ([`step_entity_bodies`]): a table while the ids are
/// dense, a map once they are not; the same answers either way.
struct EntityBodies<'a> {
    dense: Vec<Option<&'a str>>,
    sparse: HashMap<u64, &'a str>,
}

impl<'a> EntityBodies<'a> {
    fn get(&self, id: &u64) -> Option<&&'a str> {
        if !self.sparse.is_empty() {
            return self.sparse.get(id);
        }
        usize::try_from(*id).ok().and_then(|index| self.dense.get(index)).and_then(Option::as_ref)
    }

    fn iter(&self) -> Box<dyn Iterator<Item = (u64, &'a str)> + '_> {
        if self.sparse.is_empty() {
            Box::new(self.dense.iter().enumerate().filter_map(|(index, body)| body.map(|body| (index as u64, body))))
        } else {
            Box::new(self.sparse.iter().map(|(id, body)| (*id, *body)))
        }
    }
}

impl<'a> std::ops::Index<&u64> for EntityBodies<'a> {
    type Output = &'a str;
    fn index(&self, id: &u64) -> &&'a str {
        self.get(id).expect("an entity with that id")
    }
}

/// `#N=body;` read as `(N, body)`, as `strip_prefix('#')`, `split_once('=')`
/// and `parse::<u64>` read it (an optional `+`, then digits up to the first
/// `=`), without a searcher per line.
fn entity_line(line: &str) -> Option<(u64, &str)> {
    let bytes = line.as_bytes();
    if bytes.first() != Some(&b'#') {
        return None;
    }
    let mut index = 1;
    if bytes.get(index) == Some(&b'+') {
        index += 1;
    }
    let start = index;
    let mut id: u64 = 0;
    while let Some(&byte) = bytes.get(index) {
        if !byte.is_ascii_digit() {
            break;
        }
        id = id.checked_mul(10)?.checked_add(u64::from(byte - b'0'))?;
        index += 1;
    }
    if index == start || bytes.get(index) != Some(&b'=') {
        return None;
    }
    Some((id, line[index + 1..].trim_end().trim_end_matches(';')))
}

/// The first position of `needle` in `haystack`, as `str::find` gives it,
/// scanning for its first byte (no searcher to set up per line).
fn find_bytes(haystack: &str, needle: &str) -> Option<usize> {
    let first = needle.chars().next()?;
    let rest = &needle.as_bytes()[first.len_utf8()..];
    let bytes = haystack.as_bytes();
    let mut from = 0;
    while let Some(offset) = haystack.get(from..)?.find(first) {
        let at = from + offset;
        let after = at + first.len_utf8();
        if bytes.get(after..after + rest.len()) == Some(rest) {
            return Some(at);
        }
        from = after;
    }
    None
}

/// Every `#N` reference in an entity body, in order.  For the entities audited
/// below that order IS the attribute order (`SURFACE_CURVE` puts its 3D curve
/// first and its pcurves after; `PCURVE` puts its surface first).
fn step_entity_refs(body: &str) -> Vec<u64> {
    let mut refs = Vec::new();
    let bytes = body.as_bytes();
    let mut index = 0;
    while index < bytes.len() {
        if bytes[index] == b'#' {
            let start = index + 1;
            let mut end = start;
            while end < bytes.len() && bytes[end].is_ascii_digit() {
                end += 1;
            }
            if end > start {
                if let Ok(id) = body[start..end].parse::<u64>() {
                    refs.push(id);
                }
            }
            index = end;
        } else {
            index += 1;
        }
    }
    refs
}

/// Audit the curve-on-surface half of the emitted graph, on the serialized
/// text, for the same reason `audit_step_manifold` exists: valid in-memory
/// intent is not proof of a correctly written file.
///
/// An `EDGE_CURVE` whose geometry is a bare 3D curve is NOT an issue — that is
/// the counted, deliberate outcome of the verify-or-omit gate. What is an
/// issue is a malformed bundle: a `SURFACE_CURVE` with no or more than two
/// associated geometries, a `SEAM_CURVE` that does not carry exactly two, a
/// `SEAM_CURVE` whose two pcurves name DIFFERENT surfaces (it is by definition
/// one surface's seam), a `SURFACE_CURVE` whose two pcurves name the SAME
/// surface (that is a seam, and must say so), or a `PCURVE` that does not
/// point at both a surface and a `DEFINITIONAL_REPRESENTATION`.
pub fn audit_step_pcurves(step: &str) -> Vec<String> {
    let bodies = step_entity_bodies(step);
    let mut issues = Vec::new();
    for (id, body) in bodies.iter() {
        if !body.starts_with("EDGE_CURVE(") {
            continue;
        }
        let refs = step_entity_refs(body);
        let Some(geometry) = refs.get(2) else {
            issues.push(format!("EDGE_CURVE #{id} has no edge_geometry"));
            continue;
        };
        let Some(wrapper) = bodies.get(geometry) else {
            issues.push(format!("EDGE_CURVE #{id} references missing #{geometry}"));
            continue;
        };
        let seam = wrapper.starts_with("SEAM_CURVE(");
        if !seam && !wrapper.starts_with("SURFACE_CURVE(") {
            continue;
        }
        let wrapper_refs = step_entity_refs(wrapper);
        let pcurves = &wrapper_refs[wrapper_refs.len().min(1)..];
        if pcurves.is_empty() || pcurves.len() > 2 || (seam && pcurves.len() != 2) {
            issues.push(format!(
                "#{geometry} carries {} associated geometries",
                pcurves.len()
            ));
            continue;
        }
        let mut surfaces = Vec::new();
        for pcurve in pcurves {
            let Some(pcurve_body) = bodies.get(pcurve) else {
                issues.push(format!("#{geometry} references missing #{pcurve}"));
                continue;
            };
            if !pcurve_body.starts_with("PCURVE(") {
                issues.push(format!("#{geometry} associate #{pcurve} is not a PCURVE"));
                continue;
            }
            let pcurve_refs = step_entity_refs(pcurve_body);
            let representation = pcurve_refs.get(1).and_then(|id| bodies.get(id));
            if !representation.is_some_and(|body| body.starts_with("DEFINITIONAL_REPRESENTATION("))
            {
                issues.push(format!(
                    "PCURVE #{pcurve} has no DEFINITIONAL_REPRESENTATION"
                ));
            }
            if let Some(surface) = pcurve_refs.first() {
                surfaces.push(*surface);
            }
        }
        if surfaces.len() == 2 && (surfaces[0] == surfaces[1]) != seam {
            issues.push(format!(
                "#{geometry} pcurves name {} surface(s) but it is a {}",
                if surfaces[0] == surfaces[1] { 1 } else { 2 },
                if seam { "SEAM_CURVE" } else { "SURFACE_CURVE" }
            ));
        }
    }
    issues.sort();
    issues
}

/// Audit the serialized entity graph rather than assuming that valid
/// in-memory topology was necessarily written correctly.  Every EDGE_CURVE
/// in a closed shell must have exactly two ORIENTED_EDGE users with opposite
/// senses.
pub fn audit_step_manifold(step: &str) -> Vec<String> {
    let marker = "ORIENTED_EDGE('',*,*,#";
    let mut uses = HashMap::<u64, Vec<bool>>::default();
    for line in step.lines() {
        let Some(offset) = find_bytes(line, marker) else {
            continue;
        };
        let rest = &line[offset + marker.len()..];
        let length = rest.bytes().take_while(u8::is_ascii_digit).count();
        let Ok(edge_id) = rest[..length].parse::<u64>() else {
            continue;
        };
        let suffix = &rest[length..];
        let sense = suffix.starts_with(",.T.");
        uses.entry(edge_id).or_default().push(sense);
    }
    let mut issues = uses
        .into_iter()
        .filter_map(|(edge, senses)| {
            (senses.len() != 2 || senses[0] == senses[1]).then(|| {
                format!(
                    "EDGE_CURVE #{edge} has {} uses with senses {:?}",
                    senses.len(),
                    senses
                )
            })
        })
        .collect::<Vec<_>>();
    issues.sort();
    issues
}


