use super::*;

/// An orthonormal placement frame (STEP AXIS2_PLACEMENT_3D): origin plus the
/// local x/y/z axes (z = `axis`, x = `ref_direction` projected orthogonal to z).
#[derive(Clone, Copy, Debug)]
pub(super) struct Frame {
    pub(super) origin: Vec3,
    pub(super) x: Vec3,
    pub(super) y: Vec3,
    pub(super) z: Vec3,
}

// ---------------------------------------------------------------------------
// Part-21 value model
// ---------------------------------------------------------------------------

#[derive(Clone, Debug)]
// A complete Part-21 value model: the round-trip subset does not read every
// variant's payload (string labels, typed unit measures, `$`/`*`), but a
// faithful parser must still recognise and carry them.
#[allow(dead_code)]
pub(super) enum Value {
    Int(i64),
    Real(f64),
    Str(String),
    Enum(String),
    Ref(usize),
    Unset,
    Derived,
    List(Vec<Value>),
    /// A typed parameter such as `LENGTH_MEASURE(1.E-6)`.
    Typed(String, Vec<Value>),
}

impl Value {
    pub(super) fn as_ref_id(&self) -> Result<usize, String> {
        match self {
            Value::Ref(id) => Ok(*id),
            other => Err(format!(
                "step_import: expected an entity reference, got {other:?}"
            )),
        }
    }

    fn as_int(&self) -> Result<i64, String> {
        match self {
            Value::Int(value) => Ok(*value),
            Value::Real(value) if value.fract() == 0.0 => Ok(*value as i64),
            other => Err(format!("step_import: expected an integer, got {other:?}")),
        }
    }

    pub(super) fn as_real(&self) -> Result<f64, String> {
        match self {
            Value::Real(value) => Ok(*value),
            Value::Int(value) => Ok(*value as f64),
            other => Err(format!("step_import: expected a real, got {other:?}")),
        }
    }

    pub(super) fn as_list(&self) -> Result<&[Value], String> {
        match self {
            Value::List(items) => Ok(items),
            other => Err(format!("step_import: expected a list, got {other:?}")),
        }
    }

    pub(super) fn enum_is(&self, name: &str) -> bool {
        matches!(self, Value::Enum(value) if value == name)
    }
}

/// One entity record: either a simple `TYPE(args)` or a complex/subsuper
/// instance `(TYPE(args)TYPE(args)…)` (a list of simple records).
#[derive(Clone, Debug)]
pub(super) struct Entity {
    pub(super) records: Vec<(String, Vec<Value>)>,
}

impl Entity {
    pub(super) fn find(&self, keyword: &str) -> Option<&[Value]> {
        self.records
            .iter()
            .find(|(name, _)| name == keyword)
            .map(|(_, args)| args.as_slice())
    }

    pub(super) fn has(&self, keyword: &str) -> bool {
        self.records.iter().any(|(name, _)| name == keyword)
    }
}

pub(super) fn bspline_curve_declares_closed(entity: &Entity) -> bool {
    entity
        .find("B_SPLINE_CURVE")
        .and_then(|args| args.get(3))
        .is_some_and(|value| value.enum_is("T"))
        || entity
            .find("B_SPLINE_CURVE_WITH_KNOTS")
            .and_then(|args| args.get(4))
            .is_some_and(|value| value.enum_is("T"))
        || matches!(entity.records.as_slice(), [(name, args)]
            if matches!(name.as_str(), "UNIFORM_CURVE" | "QUASI_UNIFORM_CURVE")
                && args.get(4).is_some_and(|value| value.enum_is("T")))
}

// ---------------------------------------------------------------------------
// Tokenizer / recursive-descent parser
// ---------------------------------------------------------------------------

struct Parser<'a> {
    bytes: &'a [u8],
    pos: usize,
}

impl<'a> Parser<'a> {
    fn new(text: &'a str) -> Self {
        Self {
            bytes: text.as_bytes(),
            pos: 0,
        }
    }

    fn skip_trivia(&mut self) {
        loop {
            while self.pos < self.bytes.len() && self.bytes[self.pos].is_ascii_whitespace() {
                self.pos += 1;
            }
            // Part-21 comments: /* ... */
            if self.pos + 1 < self.bytes.len()
                && self.bytes[self.pos] == b'/'
                && self.bytes[self.pos + 1] == b'*'
            {
                self.pos += 2;
                while self.pos + 1 < self.bytes.len()
                    && !(self.bytes[self.pos] == b'*' && self.bytes[self.pos + 1] == b'/')
                {
                    self.pos += 1;
                }
                self.pos = (self.pos + 2).min(self.bytes.len());
                continue;
            }
            break;
        }
    }

    fn peek(&self) -> Option<u8> {
        self.bytes.get(self.pos).copied()
    }

    fn parse_string(&mut self) -> Result<String, String> {
        // Opening quote already confirmed by caller.
        self.pos += 1;
        let mut out = String::new();
        while self.pos < self.bytes.len() {
            let c = self.bytes[self.pos];
            if c == b'\'' {
                if self.bytes.get(self.pos + 1) == Some(&b'\'') {
                    out.push('\'');
                    self.pos += 2;
                    continue;
                }
                self.pos += 1;
                return Ok(out);
            }
            out.push(c as char);
            self.pos += 1;
        }
        Err("step_import: unterminated string".into())
    }

    fn parse_keyword(&mut self) -> String {
        let start = self.pos;
        while self.pos < self.bytes.len() {
            let c = self.bytes[self.pos];
            if c.is_ascii_alphanumeric() || c == b'_' {
                self.pos += 1;
            } else {
                break;
            }
        }
        String::from_utf8_lossy(&self.bytes[start..self.pos]).into_owned()
    }

    fn parse_number(&mut self) -> Result<Value, String> {
        let start = self.pos;
        let mut is_real = false;
        if matches!(self.peek(), Some(b'+') | Some(b'-')) {
            self.pos += 1;
        }
        while self.pos < self.bytes.len() {
            let c = self.bytes[self.pos];
            match c {
                b'0'..=b'9' => self.pos += 1,
                b'.' => {
                    is_real = true;
                    self.pos += 1;
                }
                b'e' | b'E' => {
                    is_real = true;
                    self.pos += 1;
                    if matches!(self.peek(), Some(b'+') | Some(b'-')) {
                        self.pos += 1;
                    }
                }
                _ => break,
            }
        }
        let text = std::str::from_utf8(&self.bytes[start..self.pos])
            .map_err(|_| "step_import: invalid number".to_string())?;
        if is_real {
            text.parse::<f64>()
                .map(Value::Real)
                .map_err(|_| format!("step_import: bad real '{text}'"))
        } else {
            text.parse::<i64>()
                .map(Value::Int)
                .map_err(|_| format!("step_import: bad integer '{text}'"))
        }
    }

    /// Parse one parameter value.
    fn parse_value(&mut self, depth: usize) -> Result<Value, String> {
        self.skip_trivia();
        let c = self.peek().ok_or("step_import: unexpected end of value")?;
        match c {
            b'#' => {
                self.pos += 1;
                match self.parse_number()? {
                    Value::Int(id) if id >= 0 => Ok(Value::Ref(id as usize)),
                    other => Err(format!("step_import: bad entity reference {other:?}")),
                }
            }
            b'\'' => Ok(Value::Str(self.parse_string()?)),
            b'(' => Ok(Value::List(self.parse_arg_list(depth + 1)?)),
            b'$' => {
                self.pos += 1;
                Ok(Value::Unset)
            }
            b'*' => {
                self.pos += 1;
                Ok(Value::Derived)
            }
            b'.' => {
                // Enumeration `.XXX.` unless a real literal like `.5`.
                if self.bytes.get(self.pos + 1).is_some_and(u8::is_ascii_digit) {
                    self.parse_number()
                } else {
                    self.pos += 1;
                    let name = self.parse_keyword();
                    if self.peek() == Some(b'.') {
                        self.pos += 1;
                    }
                    Ok(Value::Enum(name))
                }
            }
            b'+' | b'-' | b'0'..=b'9' => self.parse_number(),
            _ if c.is_ascii_alphabetic() => {
                // Typed value such as LENGTH_MEASURE(...) or a bare keyword.
                let keyword = self.parse_keyword();
                self.skip_trivia();
                if self.peek() == Some(b'(') {
                    Ok(Value::Typed(keyword, self.parse_arg_list(depth + 1)?))
                } else {
                    Ok(Value::Enum(keyword))
                }
            }
            other => Err(format!(
                "step_import: unexpected character '{}'",
                other as char
            )),
        }
    }

    /// Parse `( value, value, … )`. The opening paren is consumed here.
    fn parse_arg_list(&mut self, depth: usize) -> Result<Vec<Value>, String> {
        args::check_depth(depth)?;
        self.skip_trivia();
        if self.peek() != Some(b'(') {
            return Err("step_import: expected '('".into());
        }
        self.pos += 1;
        let mut items = Vec::new();
        loop {
            self.skip_trivia();
            match self.peek() {
                Some(b')') => {
                    self.pos += 1;
                    return Ok(items);
                }
                Some(b',') => {
                    self.pos += 1;
                }
                None => return Err("step_import: unterminated list".into()),
                _ => items.push(self.parse_value(depth)?),
            }
        }
    }

    /// Parse the right-hand side of `#N=` into an Entity (simple or complex).
    fn parse_entity_body(&mut self) -> Result<Entity, String> {
        self.skip_trivia();
        if self.peek() == Some(b'(') {
            // Complex/subsuper instance: (KEYWORD(args)KEYWORD(args)...)
            self.pos += 1;
            let mut records = Vec::new();
            loop {
                self.skip_trivia();
                match self.peek() {
                    Some(b')') => {
                        self.pos += 1;
                        break;
                    }
                    Some(c) if c.is_ascii_alphabetic() => {
                        let keyword = self.parse_keyword();
                        let args = self.parse_arg_list(0)?;
                        records.push((keyword, args));
                    }
                    other => {
                        return Err(format!(
                            "step_import: malformed complex record near '{}'",
                            other.map(|b| b as char).unwrap_or(' ')
                        ))
                    }
                }
            }
            Ok(Entity { records })
        } else {
            let keyword = self.parse_keyword();
            if keyword.is_empty() {
                return Err("step_import: expected an entity keyword".into());
            }
            let args = self.parse_arg_list(0)?;
            Ok(Entity {
                records: vec![(keyword, args)],
            })
        }
    }
}

/// Split the DATA section into `#N = body ;` statements and parse each.
pub(super) fn parse_data_section(text: &str) -> Result<HashMap<usize, Entity>, String> {
    let data_start = text
        .find("DATA;")
        .ok_or("step_import: no DATA section found")?;
    let data_body = &text[data_start + "DATA;".len()..];
    let data_end = data_body.find("ENDSEC").unwrap_or(data_body.len());
    let data_body = &data_body[..data_end];

    let mut entities = HashMap::default();
    let mut parser = Parser::new(data_body);
    loop {
        parser.skip_trivia();
        let Some(c) = parser.peek() else { break };
        if c != b'#' {
            // Skip to the next statement terminator defensively.
            while parser.peek().is_some_and(|b| b != b';') {
                parser.pos += 1;
            }
            if parser.peek() == Some(b';') {
                parser.pos += 1;
            }
            continue;
        }
        parser.pos += 1; // '#'
        let id = match parser.parse_number()? {
            Value::Int(id) if id >= 0 => id as usize,
            other => return Err(format!("step_import: bad entity id {other:?}")),
        };
        parser.skip_trivia();
        if parser.peek() != Some(b'=') {
            return Err(format!("step_import: expected '=' after #{id}"));
        }
        parser.pos += 1;
        let entity = parser.parse_entity_body()?;
        parser.skip_trivia();
        if parser.peek() == Some(b';') {
            parser.pos += 1;
        }
        entities.insert(id, entity);
    }
    Ok(entities)
}

// ---------------------------------------------------------------------------
// Geometry resolution
// ---------------------------------------------------------------------------

pub(super) struct Resolver<'a> {
    pub(super) entities: &'a HashMap<usize, Entity>,
    /// Native length unit → MILLIMETRES. The kernel works in mm at all times;
    /// every length read from the file (coordinates, radii, semi-axes, offset
    /// distances) is multiplied by this. Angles, parameters, knots, and
    /// weights are dimensionless and stay untouched. Derived from the file's
    /// `GLOBAL_UNIT_ASSIGNED_CONTEXT` length unit (`SI_UNIT` prefix or
    /// `CONVERSION_BASED_UNIT` measure); 1.0 (assume mm) when absent.
    pub(super) length_scale: f64,
    /// Radians per one of the file's `PLANE_ANGLE_UNIT`, or `None` when the
    /// file declares none this parser can resolve. Read by supplied pcurves
    /// (whose angular coordinate is in this unit) and by a cone's semi-angle
    /// (`cone_semi_angle`). See `supplied::derive_angle_scale`.
    ///
    /// LAZY, and that is load-bearing rather than tidy. Deriving it sweeps
    /// every entity in the file — twice, when the first sweep finds no
    /// `GLOBAL_UNIT_ASSIGNED_CONTEXT` — and `Resolver::new` is called inside a
    /// loop over assembly edges, so computing it eagerly made importing an
    /// assembly O(edges x entities) for a value the default importer never
    /// reads. `OnceLock` rather than `OnceCell` because `bodies.rs` hands a
    /// `&Resolver` to a rayon `par_iter`, which requires `Sync`. Shared (`Arc`)
    /// between a resolver and the ones derived from it ([`Self::with_length_scale`],
    /// [`Self::without_trim_readings`]): the angle unit is the file's, and a
    /// per-body derived resolver must not sweep the file again for it.
    angle_scale: std::sync::Arc<std::sync::OnceLock<Option<f64>>>,
    /// Whether a body built through this resolver reads its derived trims
    /// for the report (`builder::readings::BoundedTrim`). On by default; off
    /// for builds whose readings are dropped, where the reads only cost time.
    pub(super) trim_readings: bool,
    /// Whether an OPEN_SHELL builds as a sheet body (`BodyKind::Sheet`)
    /// instead of failing as an open solid. Off for STEP files, whose open
    /// surface models stay skipped and counted; the Parasolid lane turns it
    /// on for sheet bodies, which its translation writes as open shells.
    pub(super) sheets: bool,
    /// The ball faces whose trims are held at the poles, and those known wrong.
    pub(super) balls: std::sync::Arc<super::BallHolds>,
    /// The inputs of [`Self::unstated_identity_band`], read from the whole file
    /// on first use and shared with every resolver derived from this one: the
    /// loosest stated precision in mm (`None` when the file states none) and
    /// the diagonal of its `VERTEX_POINT`s' box in the file's own length unit.
    identity_inputs: std::sync::Arc<std::sync::OnceLock<(Option<f64>, f64)>>,
}

impl<'a> Resolver<'a> {
    /// The resolver for one representation context: its length unit in
    /// millimetres. The plane-angle unit is derived on first use.
    pub(super) fn new(entities: &'a HashMap<usize, Entity>, length_scale: f64) -> Self {
        Self {
            entities,
            length_scale,
            angle_scale: std::sync::Arc::default(),
            trim_readings: true,
            sheets: false,
            balls: std::sync::Arc::default(),
            identity_inputs: std::sync::Arc::default(),
        }
    }

    /// The same context with the trim readings off, for builds that drop them.
    pub(super) fn without_trim_readings(&self) -> Self {
        Self {
            entities: self.entities,
            length_scale: self.length_scale,
            angle_scale: self.angle_scale.clone(),
            trim_readings: false,
            sheets: self.sheets,
            balls: self.balls.clone(),
            identity_inputs: self.identity_inputs.clone(),
        }
    }

    /// The same context with the trims of the ball faces `held` held at the poles.
    pub(super) fn holding(&self, held: &[usize]) -> Self {
        Self { balls: std::sync::Arc::new(super::BallHolds::of_faces(held)), ..self.with_length_scale(self.length_scale) }
    }

    /// The same context read at another length unit: a product of a mixed-unit
    /// assembly, whose representation context assigns its own. Every other
    /// setting (sheets, trim readings, the angle unit) carries over.
    pub(super) fn with_length_scale(&self, length_scale: f64) -> Self {
        Self {
            entities: self.entities,
            length_scale,
            angle_scale: self.angle_scale.clone(),
            trim_readings: self.trim_readings,
            sheets: self.sheets,
            balls: self.balls.clone(),
            identity_inputs: self.identity_inputs.clone(),
        }
    }

    /// Radians per one of the file's `PLANE_ANGLE_UNIT`, derived once per
    /// resolver on the first call and never at all when nothing asks.
    pub(super) fn angle_scale(&self) -> Option<f64> {
        *self
            .angle_scale
            .get_or_init(|| derive_angle_scale(self.entities))
    }

    /// The vertex identity band, in mm, for a file that states no usable
    /// precision, or `None` when it states one.
    /// A file that states none, or only figures under
    /// [`UNSTATED_PRECISION_FRACTION`] of its model's size (Onshape writes
    /// `1.E-17` metres: no geometry in doubles meets that), says nothing the
    /// importer can hold it to, so its band comes from the model's size:
    /// [`UNSTATED_BAND_FRACTION`] of the diagonal of its vertices' box, capped
    /// at [`UNSTATED_BAND_CEILING_MM`]. Callers take it only as a widening of
    /// their own band (`max`), and only where that band would refuse. A file
    /// that states a usable precision keeps the importer's own bands.
    ///
    /// The sweep over the file (one pass over its entities) runs once per
    /// file, on the first call: the import report asks for it on every file,
    /// to name the band. The band is computed from every `VERTEX_POINT` of the
    /// file read at this resolver's unit, so a mixed-unit file reads its
    /// diagonal at one unit; the ceiling bounds what that can widen.
    pub(super) fn unstated_identity_band(&self) -> Option<f64> {
        let (loosest, diagonal_raw) = self.identity_inputs();
        let diagonal = diagonal_raw * self.length_scale;
        if !(diagonal.is_finite() && diagonal > 0.0) {
            return None;
        }
        let unstated = loosest.is_none_or(|stated| stated < UNSTATED_PRECISION_FRACTION * diagonal);
        unstated.then(|| (UNSTATED_BAND_FRACTION * diagonal).min(UNSTATED_BAND_CEILING_MM))
    }

    /// The loosest length precision the file states, in millimetres, for
    /// refusal messages that say why a gap is too wide to close.
    pub(super) fn stated_precision_mm(&self) -> Option<f64> {
        self.identity_inputs().0
    }

    /// The file's loosest stated precision (mm) and the raw diagonal of its
    /// vertices' box, swept once per file.
    fn identity_inputs(&self) -> (Option<f64>, f64) {
        *self.identity_inputs.get_or_init(|| {
            let loosest = stated_precisions_mm(self.entities).last().copied();
            let (mut low, mut high) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
            for entity in self.entities.values() {
                let Some(geometry) = entity.find("VERTEX_POINT").and_then(|args| args.get(1)).and_then(|value| value.as_ref_id().ok()) else {
                    continue;
                };
                let Some(point) = self.entities.get(&geometry).and_then(|point| point.find("CARTESIAN_POINT")).and_then(|args| args.get(1)).and_then(|value| value.as_list().ok()) else {
                    continue;
                };
                for (axis, coordinate) in point.iter().take(3).enumerate() {
                    if let Ok(value) = coordinate.as_real() {
                        low[axis] = low[axis].min(value);
                        high[axis] = high[axis].max(value);
                    }
                }
            }
            let diagonal = (0..3).map(|axis| (high[axis] - low[axis]).powi(2)).sum::<f64>().sqrt();
            (loosest, if diagonal.is_finite() { diagonal } else { 0.0 })
        })
    }

    /// A `CONICAL_SURFACE` semi-angle in radians, from the raw attribute.
    ///
    /// The attribute is a plane-angle measure in the file's declared
    /// `PLANE_ANGLE_UNIT` (ISO 10303-42), so a file declaring degrees writes a
    /// 0.5 degree draft cone as `0.5`. Read as radians that cone opens at 28.6
    /// degrees, its radius goes negative a short way along the axis, and the
    /// face is refused as crossing the apex. When the file declares no
    /// resolvable unit, a value that reaches pi/2 cannot be a semi-angle in
    /// radians, so it is taken as degrees (producers that write degrees under
    /// no stated unit); a smaller value stays radians.
    ///
    /// Both cone readers (`analytic_surface` and the supplied-pcurve surface)
    /// go through here so the two constructions agree on the same entity.
    ///
    /// Producers write the degree as a truncated constant (`0.0174532925`,
    /// `0.01745329252`); a factor within 1e-8 of pi/180 is the degree, and
    /// the value is converted exactly as the range fallback converts it.
    pub(super) fn cone_semi_angle(&self, raw: f64) -> f64 {
        if let Some(scale) = self.angle_scale() {
            let degree = std::f64::consts::PI / 180.0;
            if ((scale - degree) / degree).abs() <= 1e-8 {
                return raw.to_radians();
            }
            if (scale - 1.0).abs() > 1e-12 {
                return raw * scale;
            }
        }
        if raw.abs() >= std::f64::consts::FRAC_PI_2 {
            raw.to_radians()
        } else {
            raw
        }
    }
}

/// [`Resolver::unstated_identity_band`]: a stated precision under this
/// fraction of the model's diagonal is no precision doubles can hold.
pub(super) const UNSTATED_PRECISION_FRACTION: f64 = 1e-12;
/// [`Resolver::unstated_identity_band`]: the band as a fraction of the
/// model's diagonal.
pub(super) const UNSTATED_BAND_FRACTION: f64 = 2e-4;
/// [`Resolver::unstated_identity_band`]: the band's ceiling, in mm.
pub(super) const UNSTATED_BAND_CEILING_MM: f64 = 1e-2;

/// Millimetres per one of the given unit entity (an entity carrying
/// `LENGTH_UNIT`): `SI_UNIT(prefix, .METRE.)` → 1000 × prefix;
/// `CONVERSION_BASED_UNIT(name, #measure)` → measure × its base unit's scale.
pub(super) fn unit_length_scale_mm(
    entities: &HashMap<usize, Entity>,
    id: usize,
    depth: usize,
) -> Option<f64> {
    if depth > 4 {
        return None;
    }
    let entity = entities.get(&id)?;
    if !entity.has("LENGTH_UNIT") {
        return None;
    }
    if let Some(args) = entity.find("SI_UNIT") {
        // SI_UNIT(prefix, name) — name .METRE. is the only SI length unit.
        if !args.get(1).is_some_and(|name| name.enum_is("METRE")) {
            return None;
        }
        let prefix = match args.first() {
            Some(Value::Enum(prefix)) => match prefix.as_str() {
                "MILLI" => 1e-3,
                "CENTI" => 1e-2,
                "DECI" => 1e-1,
                "DECA" => 1e1,
                "HECTO" => 1e2,
                "KILO" => 1e3,
                "MICRO" => 1e-6,
                "NANO" => 1e-9,
                _ => return None,
            },
            _ => 1.0,
        };
        return Some(1000.0 * prefix);
    }
    if let Some(args) = entity.find("CONVERSION_BASED_UNIT") {
        // CONVERSION_BASED_UNIT(name, #LENGTH_MEASURE_WITH_UNIT).
        let measure_entity = entities.get(&args.get(1)?.as_ref_id().ok()?)?;
        let measure_args = measure_entity
            .find("LENGTH_MEASURE_WITH_UNIT")
            .or_else(|| measure_entity.find("MEASURE_WITH_UNIT"))?;
        let value = match measure_args.first()? {
            Value::Typed(_, inner) => inner.first()?.as_real().ok()?,
            other => other.as_real().ok()?,
        };
        let base = unit_length_scale_mm(entities, measure_args.get(1)?.as_ref_id().ok()?, depth + 1)?;
        return Some(value * base);
    }
    None
}

/// Every precision the file states — each
/// `UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(x), #unit, name, description)`
/// — in MILLIMETRES, sorted ascending and deduplicated. Empty when the file
/// states none, or none of them resolves to a length.
///
/// The figure is in the unit ITS OWN second argument names, and it is scaled
/// through the same [`unit_length_scale_mm`] the coordinates go through: 31
/// of the 48 corpus fixtures that state a precision declare metres, so a raw
/// `1.E-6` there is 1e-3 mm, and comparing it unscaled against millimetre
/// measurements inverts the answer. The unit is read off the uncertainty
/// entity rather than off a context, so a file that states several figures
/// in several contexts (`BIMExample-Site.step`: five values over four
/// orders) yields them all; the consistency check compares against the
/// LOOSEST (`precision::stated_precision_diagnostics`).
///
/// A file states the figure once per `REPRESENTATION_CONTEXT`; entity ids
/// are visited in ascending order so the result is deterministic whatever
/// the map's iteration order.
pub(super) fn stated_precisions_mm(entities: &HashMap<usize, Entity>) -> Vec<f64> {
    let mut ids: Vec<usize> = entities
        .iter()
        .filter(|(_, entity)| entity.has("UNCERTAINTY_MEASURE_WITH_UNIT"))
        .map(|(&id, _)| id)
        .collect();
    ids.sort_unstable();
    let mut out = Vec::new();
    for id in ids {
        let Some(args) = entities.get(&id).and_then(|e| e.find("UNCERTAINTY_MEASURE_WITH_UNIT")) else {
            continue;
        };
        let value = match args.first() {
            Some(Value::Typed(_, inner)) => inner.first().and_then(|v| v.as_real().ok()),
            Some(other) => other.as_real().ok(),
            None => None,
        };
        let scale = args
            .get(1)
            .and_then(|unit| unit.as_ref_id().ok())
            .and_then(|unit| unit_length_scale_mm(entities, unit, 0));
        if let (Some(value), Some(scale)) = (value, scale) {
            let mm = value * scale;
            if mm.is_finite() && mm > 0.0 {
                out.push(mm);
            }
        }
    }
    out.sort_by(f64::total_cmp);
    out.dedup();
    out
}

/// One REPRESENTATION_CONTEXT's length unit → mm factor: the first
/// `GLOBAL_UNIT_ASSIGNED_CONTEXT` unit of that context that resolves to a
/// LENGTH_UNIT. `None` when the entity is not a unit-assigned context, or
/// carries no resolvable length unit.
///
/// A mixed-unit assembly gives EACH product representation its own context, so
/// this — not the file-global [`derive_length_scale_mm`] — is the correct scale
/// for that product's geometry (`io/step_import/assembly.rs`).
pub(super) fn context_length_scale_mm(
    entities: &HashMap<usize, Entity>,
    context_id: usize,
) -> Option<f64> {
    let args = entities
        .get(&context_id)?
        .find("GLOBAL_UNIT_ASSIGNED_CONTEXT")?;
    let units = args.first()?.as_list().ok()?;
    units
        .iter()
        .filter_map(|unit| unit.as_ref_id().ok())
        .find_map(|unit_id| unit_length_scale_mm(entities, unit_id, 0))
}

/// The file's length unit → mm factor: prefer the length unit referenced from
/// a `GLOBAL_UNIT_ASSIGNED_CONTEXT`, fall back to any `LENGTH_UNIT` entity,
/// default 1.0 (assume the file is already in millimetres).
///
/// ONE scale for the whole file: on a multi-context (mixed-unit) file the
/// surviving context is whichever the `HashMap` iterates to first. It is only
/// the fallback: every lane builds a body at the unit of the representation
/// that lists it, and reads a placement frame at its representation's unit
/// (`bodies::RepresentationUnits`), falling back to the product's, then to this.
pub(super) fn derive_length_scale_mm(entities: &HashMap<usize, Entity>) -> f64 {
    for (&id, entity) in entities {
        if !entity.has("GLOBAL_UNIT_ASSIGNED_CONTEXT") {
            continue;
        }
        if let Some(scale) = context_length_scale_mm(entities, id) {
            return scale;
        }
    }
    for (&id, entity) in entities {
        if entity.has("LENGTH_UNIT") {
            if let Some(scale) = unit_length_scale_mm(entities, id, 0) {
                return scale;
            }
        }
    }
    1.0
}

impl<'a> Resolver<'a> {
    pub(super) fn get(&self, id: usize) -> Result<&Entity, String> {
        self.entities
            .get(&id)
            .ok_or_else(|| format!("step_import: dangling reference #{id}"))
    }

    /// Convert a native-unit length from the file into millimetres.
    pub(super) fn length(&self, value: f64) -> f64 {
        value * self.length_scale
    }

    pub(super) fn point(&self, id: usize) -> Result<Vec3, String> {
        let entity = self.get(id)?;
        let args = entity
            .find("CARTESIAN_POINT")
            .ok_or_else(|| format!("step_import: #{id} is not a CARTESIAN_POINT"))?;
        let coords = args
            .get(1)
            .ok_or("step_import: CARTESIAN_POINT missing coordinates")?
            .as_list()?;
        let x = coords
            .first()
            .map(Value::as_real)
            .transpose()?
            .unwrap_or(0.0);
        let y = coords
            .get(1)
            .map(Value::as_real)
            .transpose()?
            .unwrap_or(0.0);
        let z = coords
            .get(2)
            .map(Value::as_real)
            .transpose()?
            .unwrap_or(0.0);
        Ok(Vec3::new(self.length(x), self.length(y), self.length(z)))
    }

    pub(super) fn step_vertex_point(&self, id: usize) -> Result<Vec3, String> {
        let point_ref = self
            .get(id)?
            .find("VERTEX_POINT")
            .and_then(|args| args.get(1))
            .ok_or("step_import: VERTEX_POINT missing geometry")?
            .as_ref_id()?;
        self.point(point_ref)
    }

    fn control_points(&self, refs: &[Value], weights: &[f64]) -> Result<Vec<Vec4>, String> {
        refs.iter()
            .enumerate()
            .map(|(index, value)| {
                let point = self.point(value.as_ref_id()?)?;
                let weight = weights.get(index).copied().unwrap_or(1.0);
                Ok(Vec4::from_point(point, weight))
            })
            .collect()
    }

    pub(super) fn direction(&self, id: usize) -> Result<Vec3, String> {
        let entity = self.get(id)?;
        let coords = entity
            .find("DIRECTION")
            .and_then(|args| args.get(1))
            .ok_or_else(|| format!("step_import: #{id} is not a DIRECTION"))?
            .as_list()?;
        let x = coords
            .first()
            .map(Value::as_real)
            .transpose()?
            .unwrap_or(0.0);
        let y = coords
            .get(1)
            .map(Value::as_real)
            .transpose()?
            .unwrap_or(0.0);
        let z = coords
            .get(2)
            .map(Value::as_real)
            .transpose()?
            .unwrap_or(0.0);
        Vec3::new(x, y, z).normalized()
    }

    /// Resolve an AXIS2_PLACEMENT_3D into an orthonormal `Frame`. `axis` and
    /// `ref_direction` are optional in STEP; fall back to sensible defaults and
    /// re-orthogonalise `ref_direction` against `axis` (ISO 10303-42 §7.5).
    pub(super) fn placement(&self, id: usize) -> Result<Frame, String> {
        let entity = self.get(id)?;
        let args = entity
            .find("AXIS2_PLACEMENT_3D")
            .ok_or_else(|| format!("step_import: #{id} is not an AXIS2_PLACEMENT_3D"))?;
        let origin = self.point(arg(args, 1, "AXIS2_PLACEMENT_3D")?.as_ref_id()?)?;
        let z = match args.get(2) {
            Some(Value::Ref(axis_ref)) => self.direction(*axis_ref)?,
            _ => Vec3::new(0.0, 0.0, 1.0),
        };
        let ref_dir = match args.get(3) {
            Some(Value::Ref(dir_ref)) => Some(self.direction(*dir_ref)?),
            _ => None,
        };
        let x = match ref_dir {
            Some(dir) => {
                let projected = dir.sub(z.scale(dir.dot(z)));
                projected.normalized().or_else(|_| z.perpendicular())?
            }
            None => z.perpendicular()?,
        };
        let y = z.cross(x).normalized()?;
        Ok(Frame { origin, x, y, z })
    }

    /// Resolve an analytic surface (PLANE / CYLINDRICAL / CONICAL / SPHERICAL /
    /// TOROIDAL) into the kernel's analytic NURBS carrier, sized in the axial /
    /// planar directions to cover the face (`samples` = points on the face's
    /// edges). Periodic directions build the full revolution; face bounds trim.
    fn analytic_surface(
        &self,
        entity: &Entity,
        samples: &[Vec3],
        sphere_seam: Option<Vec3>,
        sphere_axis: Option<Vec3>,
    ) -> Result<Option<NurbsSurface>, String> {
        if let Some(args) = entity.find("PLANE") {
            let frame = self.placement(arg(args, 1, "PLANE")?.as_ref_id()?)?;
            return Ok(Some(build_plane_over(&frame, samples)?));
        }
        if let Some(args) = entity.find("CYLINDRICAL_SURFACE") {
            let frame = reseam(&self.placement(arg(args, 1, "CYLINDRICAL_SURFACE")?.as_ref_id()?)?, samples);
            let radius = self.length(arg(args, 2, "CYLINDRICAL_SURFACE")?.as_real()?);
            let (base, height, _) = axial_extent(&frame, samples);
            return Ok(Some(build_cylinder(&frame, radius, base, height)?));
        }
        if let Some(args) = entity.find("CONICAL_SURFACE") {
            let frame = reseam_cone(&self.placement(arg(args, 1, "CONICAL_SURFACE")?.as_ref_id()?)?, samples);
            let radius = self.length(arg(args, 2, "CONICAL_SURFACE")?.as_real()?);
            let semi_angle = self.cone_semi_angle(arg(args, 3, "CONICAL_SURFACE")?.as_real()?);
            let (base, height, c_start) = axial_extent(&frame, samples);
            let tan = semi_angle.tan();
            let (base, height, c_start) = cone_cap_to_apex(&frame, samples, radius, tan, (base, height, c_start));
            let mut radius_bottom = radius + c_start * tan;
            let mut radius_top = radius + (c_start + height) * tan;
            // The apex band must scale with the geometry, not sit at an absolute
            // millimetre floor: metre-unit files carry healthy sub-millimetre
            // cones (radii ~3e-4 here) that a fixed 1e-3 band swallowed whole —
            // the same absolute-floor bug already corrected inside
            // `make_revolution` (see NEAR_AXIS_RELATIVE_TOLERANCE there).
            //
            // Two effects set the band. `axial_extent` pads the sampled axial
            // range outward by `margin`, so a valid pointed cone (apex exactly
            // at a sampled endpoint) has a padded radius up to `tan * margin`
            // below zero; that overshoot must NOT read as a genuine crossing.
            // On top of that, allow a relative slice of the cone's own radial
            // reach for numeric noise. A radius more negative than this band is
            // a true through-apex crossing (the generatrix crosses the axis and
            // the revolution would self-intersect); a face wholly inside it has
            // no reliable radial extent to build.
            let radial_extent = radius_bottom
                .abs()
                .max(radius_top.abs())
                .max(radius.abs());
            let margin = 1e-4 * height.abs().max(1.0) + 1e-9;
            let radius_tol = tan.abs() * margin + 1e-4 * radial_extent;
            if radius_bottom < -radius_tol
                || radius_top < -radius_tol
                || (radius_bottom <= radius_tol && radius_top <= radius_tol)
            {
                return Err(format!(
                    "step_import: conical surface face crosses or precedes the apex (unsupported; radii {radius_bottom:.9}, {radius_top:.9})"
                ));
            }
            // Axial extents derived from the sampled vertex-loop can put an
            // exact apex a few ulps past zero. Preserve the singular endpoint
            // instead of rejecting a valid pointed cone.
            //
            // The padded range of a pointed cone runs PAST its apex. Clamping
            // the radius there to zero while keeping the padded end moved the
            // generatrix's end up the axis by the pad: a different, steeper
            // cone whose rulings missed the file's by 5.9e-4 mm on an
            // 11.5 × 6.9 mm cone (+1.0e-4 of its volume). The end that crosses
            // is placed on the apex itself, where radius + c·tan = 0.
            let (mut base, mut height) = (base, height);
            if tan != 0.0 {
                let c_apex = -radius / tan;
                if radius_top < 0.0 {
                    height = c_apex - c_start;
                    radius_top = 0.0;
                }
                if radius_bottom < 0.0 {
                    height = (c_start + height) - c_apex;
                    base = frame.origin.add(frame.z.scale(c_apex));
                    radius_bottom = 0.0;
                }
            }
            radius_bottom = radius_bottom.max(0.0);
            radius_top = radius_top.max(0.0);
            return Ok(Some(build_cone(
                &frame,
                base,
                radius_bottom,
                radius_top,
                height,
            )?));
        }
        if let Some(args) = entity.find("SPHERICAL_SURFACE") {
            let placement = self.placement(arg(args, 1, "SPHERICAL_SURFACE")?.as_ref_id()?)?;
            let placement = match sphere_axis {
                Some(axis) => frame_about_axis(&placement, axis)?,
                None => placement,
            };
            let frame = if let Some(x) = sphere_seam {
                let x = x.sub(placement.z.scale(x.dot(placement.z))).normalized()?;
                Frame {
                    origin: placement.origin,
                    x,
                    y: placement.z.cross(x).normalized()?,
                    z: placement.z,
                }
            } else {
                reseam(&placement, samples)
            };
            let radius = self.length(arg(args, 2, "SPHERICAL_SURFACE")?.as_real()?);
            return Ok(Some(build_sphere(&frame, radius)?));
        }
        if let Some(args) = entity.find("TOROIDAL_SURFACE") {
            let frame = reseam(&self.placement(arg(args, 1, "TOROIDAL_SURFACE")?.as_ref_id()?)?, samples);
            let major = self.length(arg(args, 2, "TOROIDAL_SURFACE")?.as_real()?);
            let minor = self.length(arg(args, 3, "TOROIDAL_SURFACE")?.as_real()?);
            return Ok(Some(build_torus(&frame, major, minor)?));
        }
        if let Some(args) = entity.find("SURFACE_OF_LINEAR_EXTRUSION") {
            // SURFACE_OF_LINEAR_EXTRUSION(name, swept_curve, extrusion VECTOR).
            // The carrier is conceptually infinite along the sweep (many files write
            // a UNIT vector), so — like the cylinder/cone axial sizing — the
            // v-extent must come from the face's sampled boundary, not the
            // vector's magnitude.
            let profile_ref = arg(args, 1, "SURFACE_OF_LINEAR_EXTRUSION")?.as_ref_id()?;
            let vector_ref = arg(args, 2, "SURFACE_OF_LINEAR_EXTRUSION")?.as_ref_id()?;
            let vector_entity = self.get(vector_ref)?;
            let vector_args = vector_entity.find("VECTOR").ok_or_else(|| {
                format!("step_import: extrusion axis #{vector_ref} is not a VECTOR")
            })?;
            let direction = self.direction(arg(vector_args, 1, "VECTOR")?.as_ref_id()?)?;
            let profile = match self.open_conic_generatrix(profile_ref, direction, samples) {
                Some(conic) => conic,
                None => self.curve(profile_ref),
            }
            .map_err(|error| format!("step_import: extrusion profile #{profile_ref}: {error}"))?;
            return Ok(Some(build_linear_extrusion(&profile, direction, samples)?));
        }
        if let Some(args) = entity.find("SURFACE_OF_REVOLUTION") {
            // SURFACE_OF_REVOLUTION(name, swept_curve, AXIS1_PLACEMENT). The
            // profile (generatrix) is revolved a full 360° about the axis
            // location/direction; the face's sampled boundary trims the periodic
            // wall, exactly like the cylinder/cone/torus analytic carriers (all
            // of which are themselves revolutions under the hood).
            let profile_ref = args
                .get(1)
                .ok_or("step_import: SURFACE_OF_REVOLUTION missing swept_curve")?
                .as_ref_id()?;
            let axis_ref = args
                .get(2)
                .ok_or("step_import: SURFACE_OF_REVOLUTION missing axis")?
                .as_ref_id()?;
            let (axis_point, axis_dir) = self.axis1_placement(axis_ref)?;
            let profile = self.curve(profile_ref).map_err(|error| {
                format!("step_import: revolution profile #{profile_ref}: {error}")
            })?;
            return Ok(Some(build_revolution(
                &profile, axis_point, axis_dir, samples,
            )?));
        }
        Ok(None)
    }

    /// Resolve an AXIS1_PLACEMENT into (location, axis direction). Unlike an
    /// AXIS2_PLACEMENT_3D there is no ref_direction: only the point and the
    /// (optional) axis, which defaults to +Z per ISO 10303-42.
    fn axis1_placement(&self, id: usize) -> Result<(Vec3, Vec3), String> {
        let entity = self.get(id)?;
        let args = entity
            .find("AXIS1_PLACEMENT")
            .ok_or_else(|| format!("step_import: #{id} is not an AXIS1_PLACEMENT"))?;
        let origin = self.point(
            args.get(1)
                .ok_or("step_import: AXIS1_PLACEMENT missing location")?
                .as_ref_id()?,
        )?;
        let axis = match args.get(2) {
            Some(Value::Ref(axis_ref)) => self.direction(*axis_ref)?,
            _ => Vec3::new(0.0, 0.0, 1.0),
        };
        Ok((origin, axis))
    }

    /// A LINE supplies its own carrier. Vertices choose the finite parameter
    /// interval; their transverse export error must not tilt that carrier.
    fn line_on_written_carrier(&self, args: &[Value], start: Vec3, end: Vec3) -> Result<Option<NurbsCurve>, String> {
        let origin = self.point(args.get(1).ok_or("step_import: LINE missing origin")?.as_ref_id()?)?;
        let vector = self.get(args.get(2).ok_or("step_import: LINE missing vector")?.as_ref_id()?)?;
        let vector = vector.find("VECTOR").ok_or("step_import: LINE direction is not a VECTOR")?;
        let direction = self.direction(vector.get(1).ok_or("step_import: VECTOR missing direction")?.as_ref_id()?)?;
        let project = |point: Vec3| origin.add(direction.scale(point.sub(origin).dot(direction)));
        let a = project(start);
        let b = project(end);
        // Preserve the standing representation when the difference is only
        // arithmetic roundoff, or projection would collapse the finite edge.
        let scale = origin.length().max(start.length()).max(end.length()).max(start.sub(end).length());
        let roundoff = 32.0 * f64::EPSILON * scale;
        if start.sub(a).length().max(end.sub(b).length()) <= roundoff || a.sub(b).length() <= roundoff {
            return Ok(None);
        }
        make_line(a, b).map(Some)
    }

    /// Resolve the geometry of an EDGE_CURVE, oriented so `evaluate(t0)` is
    /// `p_start` and `evaluate(t1)` is `p_end`. `closed` preserves the raw STEP
    /// endpoint identity: coordinate-close but ref-distinct conic endpoints are
    /// a short arc, not a full circle/ellipse. B_SPLINE uses its stored control
    /// net (reversed when the edge disagrees with the curve).
    pub(super) fn resolve_edge_curve(
        &self,
        id: usize,
        p_start: Vec3,
        p_end: Vec3,
        same_sense: bool,
        closed: bool,
    ) -> Result<NurbsCurve, String> {
        self.resolve_edge_curve_at(id, p_start, p_end, same_sense, closed, 0)
    }

    fn resolve_edge_curve_at(
        &self,
        id: usize,
        p_start: Vec3,
        p_end: Vec3,
        same_sense: bool,
        closed: bool,
        depth: usize,
    ) -> Result<NurbsCurve, String> {
        args::check_depth(depth)?;
        let entity = self.get(id)?;
        // Many files write edge geometry as a curve-on-surface bundle:
        // SURFACE_CURVE / SEAM_CURVE / INTERSECTION_CURVE(name, curve_3d,
        // (pcurve refs…), master). The 3D curve carries the geometry; the
        // pcurve associates are rebuilt by our own projection, so unwrap and
        // resolve the underlying curve.
        for wrapper in ["SURFACE_CURVE", "SEAM_CURVE", "INTERSECTION_CURVE"] {
            if let Some(args) = entity.find(wrapper) {
                let inner = args
                    .get(1)
                    .ok_or_else(|| format!("step_import: {wrapper} #{id} missing curve_3d"))?
                    .as_ref_id()?;
                return self.resolve_edge_curve_at(inner, p_start, p_end, same_sense, closed, depth + 1);
            }
        }
        if entity.has("B_SPLINE_CURVE")
            || entity.has("B_SPLINE_CURVE_WITH_KNOTS")
            || IMPLIED_KNOT_CURVES.iter().any(|kind| entity.has(kind) && implied_curve_kind_applies(entity, kind))
        {
            let curve = self.curve(id)?;
            let authored_closed = bspline_curve_declares_closed(entity);
            // Some writers reuse ONE long spline across several EDGE_CURVEs, each
            // trimmed to a sub-range purely by its vertices (a SURFACE_CURVE
            // habit). When the edge's vertices project strictly inside the
            // spline's domain, extract that sub-curve; a full-extent edge
            // keeps the stored net exactly (the overwhelmingly common case).
            if p_start.sub(p_end).length() > 0.0 {
                let [dom0, dom1] = curve.domain()?;
                let t_start = crate::project_point_to_curve(&curve, p_start)?;
                let t_end = crate::project_point_to_curve(&curve, p_end)?;
                // Floor at the split guard's own epsilon: a relative-only
                // tolerance underflows KNOT_IDENTITY_TOL on tiny-domain curves
                // and the caller then requests a split the guard rejects
                // (ABC 8575 at mm scale: span 1.3e-4, request 3.9e-10 from the
                // end).
                let span_tol =
                    (1e-6 * (dom1 - dom0).abs().max(1e-12)).max(crate::curve::KNOT_IDENTITY_TOL);
                let periodic_tol = span_tol.max(crate::curve::KNOT_IDENTITY_TOL);
                let interior = |t: f64| t > dom0 + span_tol && t < dom1 - span_tol;
                // Only trust projections that actually land on the curve —
                // an edge whose vertices are off-curve keeps legacy behavior.
                let scale = 1.0 + p_start.length().max(p_end.length());
                // A vertex a few microns off a spline that runs on well past it
                // (a tolerant Parasolid sheet: 1.2e-3..5.5e-3 mm off, the
                // spline's ends 0.13-1.1 mm beyond) still names the sub-range:
                // it is far nearer the curve than either end, and the endpoint
                // heal then closes the few microns. Without the trim the whole
                // spline was kept and its loop stayed open by the overrun.
                let near_interior = |projection: &crate::CurveProjection, point: Vec3| -> Result<bool, String> {
                    let to_end = point
                        .sub(curve.evaluate(dom0)?)
                        .length()
                        .min(point.sub(curve.evaluate(dom1)?).length());
                    Ok(projection.distance <= super::geometry::VENDOR_ENDPOINT_HEAL_CEILING
                        && 10.0 * projection.distance <= to_end)
                };
                // Taken only when the whole curve cannot serve: its ends, in
                // the edge's stated sense, are not both within the heal ceiling
                // of the vertices (else the heal closes them, as before), and
                // the sub-range runs in that sense (a curve that doubles back
                // past the vertices must not yield a reversed fragment).
                let whole_healable = {
                    let (first, last) = if same_sense { (dom0, dom1) } else { (dom1, dom0) };
                    p_start.sub(curve.evaluate(first)?).length() <= super::geometry::VENDOR_ENDPOINT_HEAL_CEILING
                        && p_end.sub(curve.evaluate(last)?).length() <= super::geometry::VENDOR_ENDPOINT_HEAL_CEILING
                };
                let in_sense = if same_sense { t_start.u < t_end.u } else { t_start.u > t_end.u };
                // A spline that overruns its edge at one end only: one vertex
                // holds the curve's own end, the other sits a little off the
                // curve well inside it (ABC 00009842 Quartz Clock Movement
                // ID_2: a 12-turn helix whose end vertex lies 1.7 mm back
                // along it and 7e-4 mm off it, against the file's 4.4e-3 mm).
                // The end vertex is at distance 0 from that end, so
                // `near_interior` cannot hold for it, and the whole 12 turns
                // were kept.
                let at_own_end = |projection: &crate::CurveProjection| {
                    projection.distance <= super::geometry::VENDOR_ENDPOINT_HEAL_CEILING
                        && (projection.u <= dom0 + span_tol || projection.u >= dom1 - span_tol)
                };
                let vertex_names_range = |projection: &crate::CurveProjection, point: Vec3| -> Result<bool, String> {
                    Ok(near_interior(projection, point)? || at_own_end(projection))
                };
                let on_curve = (t_start.distance <= 1e-5 * scale && t_end.distance <= 1e-5 * scale)
                    || (!whole_healable
                        && in_sense
                        && vertex_names_range(&t_start, p_start)?
                        && vertex_names_range(&t_end, p_end)?
                        && (near_interior(&t_start, p_start)? || near_interior(&t_end, p_end)?));
                if on_curve
                    && (interior(t_start.u) || interior(t_end.u))
                    && (t_start.u - t_end.u).abs() > span_tol
                {
                    if authored_closed
                        && (t_start.u - t_end.u).abs() > periodic_tol
                        && curve_is_geometrically_closed(&curve)?
                    {
                        if let Ok(piece) = directed_periodic_curve_piece(
                            &curve,
                            t_start.u,
                            t_end.u,
                            same_sense,
                            periodic_tol,
                        ) {
                            return Ok(piece);
                        }
                        closed_trim::failed_join("on_curve");
                    }
                    if let Some(piece) = closed_trim::before_plain_split(
                        &curve, authored_closed, t_start.u, t_end.u, same_sense, periodic_tol,
                    )? {
                        return Ok(piece);
                    }
                    let (lo, hi, reversed) = if t_start.u <= t_end.u {
                        (t_start.u, t_end.u, false)
                    } else {
                        (t_end.u, t_start.u, true)
                    };
                    let mut piece = curve.clone();
                    if lo > dom0 + span_tol {
                        piece = piece.split(lo)?.1;
                    }
                    let [_, piece_end] = piece.domain()?;
                    if hi < piece_end - span_tol {
                        piece = piece.split(hi)?.0;
                    }
                    // The vertices are authoritative for direction here; the
                    // stored same_sense flag described the FULL curve.
                    return if reversed { piece.reversed() } else { Ok(piece) };
                }
                // An authored-closed curve under two DISTINCT vertices, one of
                // them further off the curve than the gate above trusts. The
                // whole curve cannot be this edge: it starts and ends at one
                // point, so it would leave both vertices that far from that one
                // point. The arc between the vertices' nearest parameters is the
                // edge whenever it fits them better than the whole curve does.
                // Read as the whole curve, an arc whose vertex sits a little
                // outside the gate (an NX tube face: 0.0185 mm off at 1300 mm
                // from the origin, against a 0.013 mm gate) became a full turn
                // and tore its face's loop open at the curve's seam.
                if !on_curve
                    && authored_closed
                    && (t_start.u - t_end.u).abs() > periodic_tol
                    && curve_is_geometrically_closed(&curve)?
                {
                    let closure = curve.evaluate(dom0)?;
                    let whole_misfit = p_start.sub(closure).length().max(p_end.sub(closure).length());
                    let arc_misfit = t_start.distance.max(t_end.distance);
                    if arc_misfit < whole_misfit {
                        if let Ok(piece) =
                            directed_periodic_curve_piece(&curve, t_start.u, t_end.u, same_sense, periodic_tol)
                        {
                            return Ok(piece);
                        }
                        closed_trim::failed_join("off_curve");
                    }
                }
            }
            return if same_sense {
                Ok(curve)
            } else {
                curve.reversed()
            };
        }
        if let Some(args) = entity.find("LINE") {
            if let Some(curve) = self.line_on_written_carrier(args, p_start, p_end)? {
                return Ok(curve);
            }
            // The straight edge segment is exactly the chord between vertices.
            return make_line(p_start, p_end);
        }
        if let Some(args) = entity.find("POLYLINE") {
            // A POLYLINE is a chain of straight segments through CARTESIAN_POINTs
            // (some faceted exporters carry edges this way). Two points is just a
            // line; more become a degree-1 polyline curve.
            let point_refs = args
                .get(1)
                .ok_or("step_import: POLYLINE missing point list")?
                .as_list()?;
            let points = point_refs
                .iter()
                .map(|value| self.point(value.as_ref_id()?))
                .collect::<Result<Vec<_>, String>>()?;
            let curve = polyline_curve(&points)?;
            return if same_sense {
                Ok(curve)
            } else {
                curve.reversed()
            };
        }
        if let Some(args) = entity.find("CIRCLE") {
            let frame = self.placement(arg(args, 1, "CIRCLE")?.as_ref_id()?)?;
            let radius = self.length(arg(args, 2, "CIRCLE")?.as_real()?);
            return build_conic_edge(&frame, radius, radius, p_start, p_end, same_sense, closed);
        }
        if let Some(args) = entity.find("ELLIPSE") {
            let frame = self.placement(arg(args, 1, "ELLIPSE")?.as_ref_id()?)?;
            let semi_major = self.length(arg(args, 2, "ELLIPSE")?.as_real()?);
            let semi_minor = self.length(arg(args, 3, "ELLIPSE")?.as_real()?);
            return build_conic_edge(
                &frame, semi_major, semi_minor, p_start, p_end, same_sense, closed,
            );
        }
        if let Some(args) = entity.find("HYPERBOLA") {
            let frame = self.placement(arg(args, 1, "HYPERBOLA")?.as_ref_id()?)?;
            return build_hyperbola_edge(
                &frame,
                self.length(arg(args, 2, "HYPERBOLA")?.as_real()?),
                self.length(arg(args, 3, "HYPERBOLA")?.as_real()?),
                p_start,
                p_end,
                same_sense,
                closed,
            );
        }
        if let Some(args) = entity.find("PARABOLA") {
            let frame = self.placement(arg(args, 1, "PARABOLA")?.as_ref_id()?)?;
            return build_parabola_edge(
                &frame,
                self.length(arg(args, 2, "PARABOLA")?.as_real()?),
                p_start,
                p_end,
                same_sense,
                closed,
            );
        }
        Err(format!(
            "step_import: unsupported curve entity #{id} ({})",
            entity_label(entity)
        ))
    }

    /// A PARABOLA or HYPERBOLA swept by a linear extrusion. Both are unbounded and the extrusion
    /// names no bounds, so the curve is the stretch of the conic the face reaches: each boundary
    /// sample is slid along the sweep onto the conic's plane, read as the conic's own parameter
    /// (P(t) = (f·t², 2f·t) for the parabola, (a·cosh t, b·sinh t) for the hyperbola, both in the
    /// placement's x and y), and the range is padded by 5% so every trim lands inside. `None` for
    /// any other curve.
    fn open_conic_generatrix(&self, id: usize, sweep: Vec3, samples: &[Vec3]) -> Option<Result<NurbsCurve, String>> {
        let entity = self.get(id).ok()?;
        let (args, parabola) = match (entity.find("PARABOLA"), entity.find("HYPERBOLA")) {
            (Some(args), _) => (args, true),
            (None, Some(args)) => (args, false),
            (None, None) => return None,
        };
        Some((|| {
            let frame = self.placement(arg(args, 1, "open conic")?.as_ref_id()?)?;
            let across = sweep.dot(frame.z);
            if across.abs() < 1e-9 {
                return Err("an open conic swept within its own plane".to_string());
            }
            let (first, second) = if parabola {
                (self.length(arg(args, 2, "open conic")?.as_real()?), 0.0)
            } else {
                (self.length(arg(args, 2, "open conic")?.as_real()?), self.length(arg(args, 3, "open conic")?.as_real()?))
            };
            let parameter = |point: Vec3| {
                let offset = point.sub(frame.origin);
                let on_plane = offset.sub(sweep.scale(offset.dot(frame.z) / across));
                let y = on_plane.dot(frame.y);
                if parabola { y / (2.0 * first) } else { (y / second).asinh() }
            };
            let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
            for &point in samples {
                let t = parameter(point);
                lo = lo.min(t);
                hi = hi.max(t);
            }
            if !(lo.is_finite() && hi.is_finite()) {
                (lo, hi) = (-1.0, 1.0);
            }
            let pad = 0.05 * (hi - lo) + 1e-3;
            let (lo, hi) = (lo - pad, hi + pad);
            if parabola {
                crate::make_parabola(frame.origin, frame.x, frame.y, first, lo, hi)
            } else {
                crate::make_hyperbola(frame.origin, frame.x, frame.y, first, second, lo, hi)
            }
        })())
    }

    fn curve(&self, id: usize) -> Result<NurbsCurve, String> {
        let entity = self.get(id)?;
        // Rational complex form: (BOUNDED_CURVE()B_SPLINE_CURVE(...)
        //   B_SPLINE_CURVE_WITH_KNOTS(...)...RATIONAL_B_SPLINE_CURVE((weights))...)
        if let (Some(spline), Some(with_knots)) = (
            entity.find("B_SPLINE_CURVE"),
            entity.find("B_SPLINE_CURVE_WITH_KNOTS"),
        ) {
            let degree = arg(spline, 0, "B_SPLINE_CURVE")?.as_int()? as usize;
            let point_refs = arg(spline, 1, "B_SPLINE_CURVE")?.as_list()?;
            let (multiplicities, knot_values) = if with_knots.len() >= 2 {
                (arg(with_knots, 0, "B_SPLINE_CURVE_WITH_KNOTS")?.as_list()?, arg(with_knots, 1, "B_SPLINE_CURVE_WITH_KNOTS")?.as_list()?)
            } else {
                return Err("step_import: B_SPLINE_CURVE_WITH_KNOTS missing knots".into());
            };
            let weights = match entity.find("RATIONAL_B_SPLINE_CURVE") {
                Some(rational) => rational
                    .first()
                    .ok_or("step_import: RATIONAL_B_SPLINE_CURVE missing weights")?
                    .as_list()?
                    .iter()
                    .map(Value::as_real)
                    .collect::<Result<Vec<_>, _>>()?,
                None => vec![1.0; point_refs.len()],
            };
            return self.build_curve(degree, point_refs, multiplicities, knot_values, &weights);
        }
        // Simple non-rational form.
        if let Some(args) = entity.find("B_SPLINE_CURVE_WITH_KNOTS") {
            let degree = arg(args, 1, "B_SPLINE_CURVE_WITH_KNOTS")?.as_int()? as usize;
            let point_refs = arg(args, 2, "B_SPLINE_CURVE_WITH_KNOTS")?.as_list()?;
            let multiplicities = arg(args, 6, "B_SPLINE_CURVE_WITH_KNOTS")?.as_list()?;
            let knot_values = arg(args, 7, "B_SPLINE_CURVE_WITH_KNOTS")?.as_list()?;
            let weights = vec![1.0; point_refs.len()];
            return self.build_curve(degree, point_refs, multiplicities, knot_values, &weights);
        }
        // The kinds whose knots the kind itself implies (uniform, quasi-uniform, Bezier), simple
        // form KIND(name, degree, points, form, closed, self_intersect) or the complex form whose
        // B_SPLINE_CURVE record carries (degree, points, ...) beside the empty kind record.
        for kind in IMPLIED_KNOT_CURVES {
            let Some(own) = entity.find(kind) else { continue };
            if !implied_curve_kind_applies(entity, kind) {
                continue;
            }
            let spline = entity.find("B_SPLINE_CURVE");
            check_standard_implied_knot_record(kind, own, spline, 6)?;
            let (degree, point_refs) = match spline {
                Some(spline) => (arg(spline, 0, "B_SPLINE_CURVE")?.as_int()? as usize, arg(spline, 1, "B_SPLINE_CURVE")?.as_list()?),
                None => (arg(own, 1, kind)?.as_int()? as usize, arg(own, 2, kind)?.as_list()?),
            };
            let rational = entity.find("RATIONAL_B_SPLINE_CURVE");
            check_standard_rational_record(kind, rational)?;
            let weights = match rational {
                Some(rational) => rational
                    .first()
                    .ok_or("step_import: RATIONAL_B_SPLINE_CURVE missing weights")?
                    .as_list()?
                    .iter()
                    .map(Value::as_real)
                    .collect::<Result<Vec<_>, _>>()?,
                None => vec![1.0; point_refs.len()],
            };
            if is_standard_uniform_kind(kind)
                && (weights.len() != point_refs.len() || !weights.iter().all(|&w| positive_weight(w)))
            {
                return Err(format!("step_import: {kind} needs one finite positive weight per control point"));
            }
            let mut knots = implied_knots(kind, degree, point_refs.len())?;
            let mut control_points = self.control_points(point_refs, &weights)?;
            clamp_spline(degree, &mut knots, &mut control_points)?;
            return NurbsCurve::new(degree, knots, control_points);
        }
        // Analytic conic profiles used as SWEPT curves (a SURFACE_OF_LINEAR_
        // EXTRUSION / SURFACE_OF_REVOLUTION generatrix). Unlike an EDGE_CURVE
        // there are no bounding vertices to trim to, so build the FULL closed
        // conic over its whole period — exactly as `make_circle` builds a full
        // circle: the swept surface is periodic in the profile direction and
        // the owning face's boundary loops trim it via projected pcurves. This
        // mirrors the CIRCLE/ELLIPSE handling in `resolve_edge_curve`, sharing
        // the same `build_ellipse_arc` rational-NURBS conic construction (an
        // ellipse is the affine image of a unit circle; a == b degenerates to
        // a plain circle).
        if let Some(args) = entity.find("CIRCLE") {
            let frame = self.placement(arg(args, 1, "B_SPLINE_CURVE")?.as_ref_id()?)?;
            let radius = self.length(arg(args, 2, "B_SPLINE_CURVE")?.as_real()?);
            return build_ellipse_arc(&frame, radius, radius, 0.0, std::f64::consts::TAU);
        }
        if let Some(args) = entity.find("ELLIPSE") {
            let frame = self.placement(arg(args, 1, "B_SPLINE_CURVE")?.as_ref_id()?)?;
            let semi_major = self.length(arg(args, 2, "B_SPLINE_CURVE")?.as_real()?);
            let semi_minor = self.length(arg(args, 3, "B_SPLINE_CURVE")?.as_real()?);
            return build_ellipse_arc(&frame, semi_major, semi_minor, 0.0, std::f64::consts::TAU);
        }
        Err(format!(
            "step_import: unsupported curve entity #{id} ({})",
            entity_label(entity)
        ))
    }

    fn build_curve(
        &self,
        degree: usize,
        point_refs: &[Value],
        multiplicities: &[Value],
        knot_values: &[Value],
        weights: &[f64],
    ) -> Result<NurbsCurve, String> {
        let mut knots = expand_knots(multiplicities, knot_values, point_refs.len())?;
        let mut control_points = self.control_points(point_refs, weights)?;
        reparameterize_collapsed_bezier_domain(degree, &mut knots, &control_points)?;
        clamp_spline(degree, &mut knots, &mut control_points)?;
        NurbsCurve::new(degree, knots, control_points)
    }

    /// Resolve the carrier surface of an ADVANCED_FACE: analytic entities
    /// (PLANE/CYLINDRICAL/CONICAL/SPHERICAL/TOROIDAL) first — sized to cover the
    /// face via `samples` — otherwise the exporter's B_SPLINE forms.
    pub(super) fn surface_for_face(
        &self,
        id: usize,
        samples: &[Vec3],
        sphere_seam: Option<Vec3>,
        sphere_axis: Option<Vec3>,
    ) -> Result<NurbsSurface, String> {
        self.surface_for_face_at(id, samples, sphere_seam, sphere_axis, 0)
    }

    fn surface_for_face_at(
        &self,
        id: usize,
        samples: &[Vec3],
        sphere_seam: Option<Vec3>,
        sphere_axis: Option<Vec3>,
        depth: usize,
    ) -> Result<NurbsSurface, String> {
        args::check_depth(depth)?;
        let entity = self.get(id)?;
        // OFFSET_SURFACE(name, basis_surface, distance, self_intersect): a copy
        // of the basis carrier shifted along its own normal by `distance`.
        // Resolve the basis with the existing surface machinery (recursing so an
        // analytic or B_SPLINE basis both work), then offset via the kernel's
        // offset_surface. The face's boundary `samples` lie on the OFFSET
        // surface; they still size the basis carrier correctly because the shift
        // is along the (locally perpendicular) surface normal, leaving the
        // sweep/axial extent used for sizing unchanged. `distance` is a
        // length — converted to mm like every other length read.
        if let Some(args) = entity.find("OFFSET_SURFACE") {
            let basis_ref = args
                .get(1)
                .ok_or("step_import: OFFSET_SURFACE missing basis surface")?
                .as_ref_id()?;
            let distance = self.length(
                args.get(2)
                    .ok_or("step_import: OFFSET_SURFACE missing distance")?
                    .as_real()?,
            );
            let basis = self.surface_for_face_at(basis_ref, samples, sphere_seam, sphere_axis, depth + 1)?;
            // A temporary carrier face with same_sense = true, so
            // stable_face_normal returns the raw du×dv normal. offset_surface
            // shifts by -distance·N, so negate to follow STEP's convention of
            // offsetting +distance along that normal.
            let carrier = FaceRecord {
                id: 0,
                surface: basis,
                same_sense: true,
                loops: Vec::new(),
                name: None,
            };
            if let Ok(surface) = crate::offset::offset_surface_for_import(&carrier, -distance) {
                return Ok(surface);
            }
            return offset_surface(&carrier, -distance, 0.0).map_err(String::from);
        }
        if let Some(surface) = self.analytic_surface(entity, samples, sphere_seam, sphere_axis)? {
            return Ok(surface);
        }
        self.surface(id)
    }

    fn surface(&self, id: usize) -> Result<NurbsSurface, String> {
        let entity = self.get(id)?;
        // Rational complex form.
        if let (Some(spline), Some(with_knots)) = (
            entity.find("B_SPLINE_SURFACE"),
            entity.find("B_SPLINE_SURFACE_WITH_KNOTS"),
        ) {
            let degree_u = arg(spline, 0, "B_SPLINE_SURFACE")?.as_int()? as usize;
            let degree_v = arg(spline, 1, "B_SPLINE_SURFACE")?.as_int()? as usize;
            let grid = arg(spline, 2, "B_SPLINE_SURFACE")?.as_list()?;
            let u_mult = arg(with_knots, 0, "B_SPLINE_SURFACE_WITH_KNOTS")?.as_list()?;
            let v_mult = arg(with_knots, 1, "B_SPLINE_SURFACE_WITH_KNOTS")?.as_list()?;
            let u_knots = arg(with_knots, 2, "B_SPLINE_SURFACE_WITH_KNOTS")?.as_list()?;
            let v_knots = arg(with_knots, 3, "B_SPLINE_SURFACE_WITH_KNOTS")?.as_list()?;
            let weights = entity.find("RATIONAL_B_SPLINE_SURFACE").map(|rational| {
                rational
                    .first()
                    .ok_or("step_import: RATIONAL_B_SPLINE_SURFACE missing weights".to_string())
            });
            let weight_grid = match weights {
                Some(rows) => Some(rows?.as_list()?),
                None => None,
            };
            return self.build_surface(
                degree_u,
                degree_v,
                grid,
                u_mult,
                v_mult,
                u_knots,
                v_knots,
                weight_grid,
            );
        }
        // Simple non-rational form.
        if let Some(args) = entity.find("B_SPLINE_SURFACE_WITH_KNOTS") {
            let degree_u = arg(args, 1, "B_SPLINE_SURFACE_WITH_KNOTS")?.as_int()? as usize;
            let degree_v = arg(args, 2, "B_SPLINE_SURFACE_WITH_KNOTS")?.as_int()? as usize;
            let grid = arg(args, 3, "B_SPLINE_SURFACE_WITH_KNOTS")?.as_list()?;
            let u_mult = arg(args, 8, "B_SPLINE_SURFACE_WITH_KNOTS")?.as_list()?;
            let v_mult = arg(args, 9, "B_SPLINE_SURFACE_WITH_KNOTS")?.as_list()?;
            let u_knots = arg(args, 10, "B_SPLINE_SURFACE_WITH_KNOTS")?.as_list()?;
            let v_knots = arg(args, 11, "B_SPLINE_SURFACE_WITH_KNOTS")?.as_list()?;
            return self.build_surface(
                degree_u, degree_v, grid, u_mult, v_mult, u_knots, v_knots, None,
            );
        }
        // The kinds whose knots the kind implies, simple form KIND(name, degree_u, degree_v, grid,
        // form, u_closed, v_closed, self_intersect) or the complex form with B_SPLINE_SURFACE.
        for kind in IMPLIED_KNOT_SURFACES {
            let Some(own) = entity.find(kind) else { continue };
            let spline = entity.find("B_SPLINE_SURFACE");
            check_standard_implied_knot_record(kind, own, spline, 8)?;
            let (degree_u, degree_v, grid) = match spline {
                Some(spline) => (arg(spline, 0, "B_SPLINE_SURFACE")?.as_int()? as usize, arg(spline, 1, "B_SPLINE_SURFACE")?.as_int()? as usize, arg(spline, 2, "B_SPLINE_SURFACE")?.as_list()?),
                None => (arg(own, 1, kind)?.as_int()? as usize, arg(own, 2, kind)?.as_int()? as usize, arg(own, 3, kind)?.as_list()?),
            };
            let standard = is_standard_uniform_kind(kind);
            let rows = grid.len();
            let columns = if standard {
                let columns = grid.first().and_then(|row| row.as_list().ok()).map_or(0, <[_]>::len);
                if !has_rectangular_net(grid, rows, columns) {
                    return Err(format!("step_import: {kind} has a ragged or empty control net"));
                }
                columns
            } else {
                args::check_net(grid)?;
                grid.first().ok_or("step_import: empty control net")?.as_list()?.len()
            };
            let knots_u = implied_knots(kind, degree_u, rows)?;
            let knots_v = implied_knots(kind, degree_v, columns)?;
            let rational = entity.find("RATIONAL_B_SPLINE_SURFACE");
            check_standard_rational_record(kind, rational)?;
            let weight_grid = match rational {
                Some(rational) => Some(
                    rational
                        .first()
                        .ok_or("step_import: RATIONAL_B_SPLINE_SURFACE missing weights")?
                        .as_list()?,
                ),
                None => None,
            };
            if standard && weight_grid.is_some_and(|weights| {
                !has_rectangular_net(weights, rows, columns)
                    || weights.iter().any(|row| !row.as_list().is_ok_and(|values| {
                        values.iter().all(|value| value.as_real().is_ok_and(positive_weight))
                    }))
            }) {
                return Err(format!("step_import: {kind} needs one finite positive weight per control point"));
            }
            return self.build_surface_on_knots(degree_u, degree_v, grid, knots_u, knots_v, weight_grid);
        }
        Err(format!(
            "step_import: unsupported surface entity #{id} ({})",
            entity_label(entity)
        ))
    }

    #[allow(clippy::too_many_arguments)]
    fn build_surface(
        &self,
        degree_u: usize,
        degree_v: usize,
        grid: &[Value],
        u_mult: &[Value],
        v_mult: &[Value],
        u_knots: &[Value],
        v_knots: &[Value],
        weight_grid: Option<&[Value]>,
    ) -> Result<NurbsSurface, String> {
        args::check_net(grid)?;
        let knots_u = expand_knots(u_mult, u_knots, grid.len())?;
        let knots_v = expand_knots(v_mult, v_knots, grid.first().and_then(|v| v.as_list().ok()).map_or(0, <[_]>::len))?;
        self.build_surface_on_knots(degree_u, degree_v, grid, knots_u, knots_v, weight_grid)
    }

    /// [`Self::build_surface`] on knot vectors already expanded.
    fn build_surface_on_knots(
        &self,
        degree_u: usize,
        degree_v: usize,
        grid: &[Value],
        mut knots_u: Vec<f64>,
        mut knots_v: Vec<f64>,
        weight_grid: Option<&[Value]>,
    ) -> Result<NurbsSurface, String> {
        let mut control_points = grid
            .iter()
            .enumerate()
            .map(|(row_index, row)| {
                let refs = row.as_list()?;
                let weights = match weight_grid {
                    Some(rows) => rows
                        .get(row_index)
                        .ok_or("step_import: weight grid shape mismatch")?
                        .as_list()?
                        .iter()
                        .map(Value::as_real)
                        .collect::<Result<Vec<_>, _>>()?,
                    None => vec![1.0; refs.len()],
                };
                self.control_points(refs, &weights)
            })
            .collect::<Result<Vec<_>, String>>()?;
        // Unclamped/periodic exporters (e.g. Onshape uniform B-splines):
        // clamp each direction shape-exactly before validation. u operates on
        // whole rows; v on columns via transpose.
        clamp_spline(degree_u, &mut knots_u, &mut control_points)?;
        let mut columns: Vec<Vec<Vec4>> = (0..control_points[0].len())
            .map(|j| control_points.iter().map(|row| row[j]).collect())
            .collect();
        clamp_spline(degree_v, &mut knots_v, &mut columns)?;
        let control_points: Vec<Vec<Vec4>> = (0..columns[0].len())
            .map(|i| columns.iter().map(|column| column[i]).collect())
            .collect();
        NurbsSurface::new(degree_u, degree_v, knots_u, knots_v, control_points)
    }
}

fn entity_label(entity: &Entity) -> String {
    entity
        .records
        .iter()
        .map(|(name, _)| name.as_str())
        .collect::<Vec<_>>()
        .join("|")
}

/// Keep the established spellings first. The ISO 10303-42 uniform and
/// quasi-uniform entities omit `B_SPLINE` in their names.
const IMPLIED_KNOT_CURVES: [&str; 5] = [
    "UNIFORM_B_SPLINE_CURVE", "QUASI_UNIFORM_B_SPLINE_CURVE", "BEZIER_CURVE",
    "UNIFORM_CURVE", "QUASI_UNIFORM_CURVE",
];
const IMPLIED_KNOT_SURFACES: [&str; 5] = [
    "UNIFORM_B_SPLINE_SURFACE", "QUASI_UNIFORM_B_SPLINE_SURFACE", "BEZIER_SURFACE",
    "UNIFORM_SURFACE", "QUASI_UNIFORM_SURFACE",
];

fn is_standard_uniform_kind(kind: &str) -> bool {
    matches!(kind, "UNIFORM_CURVE" | "QUASI_UNIFORM_CURVE" | "UNIFORM_SURFACE" | "QUASI_UNIFORM_SURFACE")
}

fn implied_curve_kind_applies(entity: &Entity, kind: &str) -> bool {
    !is_standard_uniform_kind(kind) || !["LINE", "POLYLINE", "CIRCLE", "ELLIPSE", "HYPERBOLA", "PARABOLA"]
        .iter().any(|legacy| entity.has(legacy))
}

fn has_rectangular_net(grid: &[Value], rows: usize, columns: usize) -> bool {
    rows > 0 && columns > 0 && grid.len() == rows
        && grid.iter().all(|row| row.as_list().is_ok_and(|values| values.len() == columns))
}

fn positive_weight(weight: f64) -> bool {
    weight.is_finite() && weight > 0.0
}

fn check_standard_rational_record(kind: &str, rational: Option<&[Value]>) -> Result<(), String> {
    if is_standard_uniform_kind(kind) && rational.is_some_and(|args| !matches!(args, [Value::List(_)])) {
        return Err(format!("step_import: {kind} rational spline record needs exactly one weight list"));
    }
    Ok(())
}

fn check_standard_implied_knot_record(
    kind: &str,
    args: &[Value],
    base: Option<&[Value]>,
    simple_arity: usize,
) -> Result<(), String> {
    if is_standard_uniform_kind(kind) {
        let valid = match base {
            Some(base) => args.is_empty() && base.len() == simple_arity - 1,
            None => args.len() == simple_arity,
        };
        if !valid {
            return Err(format!(
                "step_import: {kind} has an invalid argument count and carries no explicit knots"
            ));
        }
    }
    Ok(())
}

/// The knot vector a spline of an implied-knot kind has, for `count` control points of `degree`:
/// uniform, every knot single and one apart (the curve runs over the middle `count − degree`
/// spans); quasi-uniform, the same with each end knot `degree + 1` deep, so the spline ends at
/// its end points; Bezier, a piecewise Bezier of `(count − 1)/degree` pieces, each interior knot
/// `degree` deep and each end knot `degree + 1` deep. The standard uniform knot list starts at
/// `-degree`, putting the active domain start at zero. Retain the historical origin for the
/// uniform spellings that the reader already supported.
pub(super) fn implied_knots(kind: &str, degree: usize, count: usize) -> Result<Vec<f64>, String> {
    if is_standard_uniform_kind(kind) && (degree == 0 || degree >= count) {
        return Err(format!("step_import: {kind} has invalid degree {degree} for {count} control points"));
    }
    args::check_degree(degree, count)?;
    if degree == 0 || count < degree + 1 {
        return Err(format!("step_import: {kind} of degree {degree} needs more than {count} control points"));
    }
    let deep = |value: f64, depth: usize| std::iter::repeat(value).take(depth);
    Ok(if kind.starts_with("UNIFORM") {
        let origin = if is_standard_uniform_kind(kind) { -(degree as f64) } else { 0.0 };
        (0..count + degree + 1).map(|index| origin + index as f64).collect()
    } else if kind.starts_with("QUASI_UNIFORM") {
        let spans = count - degree;
        deep(0.0, degree + 1)
            .chain((1..spans).map(|index| index as f64))
            .chain(deep(spans as f64, degree + 1))
            .collect()
    } else {
        if (count - 1) % degree != 0 {
            return Err(format!(
                "step_import: {kind} of degree {degree} cannot hold {count} control points as whole pieces"
            ));
        }
        let pieces = (count - 1) / degree;
        deep(0.0, degree + 1)
            .chain((1..pieces).flat_map(|piece| deep(piece as f64, degree)))
            .chain(deep(pieces as f64, degree + 1))
            .collect()
    })
}

/// Expand a (multiplicities, distinct-knots) pair into a full clamped knot
/// vector, e.g. mults=[3,2,3] knots=[0,0.5,1] → [0,0,0,0.5,0.5,1,1,1].
/// Element of a B-spline control net that Boehm knot insertion can blend:
/// a homogeneous control point (curve) or a full row/column of them
/// (surface direction). Weights are premultiplied, so the plain linear
/// combination is exact for rationals.
pub(super) trait SplineElement: Clone {
    fn lerp(a: &Self, b: &Self, alpha: f64) -> Self;
}

impl SplineElement for Vec4 {
    fn lerp(a: &Self, b: &Self, alpha: f64) -> Self {
        Vec4 {
            x: a.x + (b.x - a.x) * alpha,
            y: a.y + (b.y - a.y) * alpha,
            z: a.z + (b.z - a.z) * alpha,
            w: a.w + (b.w - a.w) * alpha,
        }
    }
}

impl SplineElement for Vec<Vec4> {
    fn lerp(a: &Self, b: &Self, alpha: f64) -> Self {
        a.iter()
            .zip(b.iter())
            .map(|(left, right)| SplineElement::lerp(left, right, alpha))
            .collect()
    }
}

/// Boehm single-knot insertion (Piegl–Tiller A5.1, r=1): shape-exact.
/// `t` must lie inside the knot range with existing multiplicity `s < p`.
fn insert_knot<T: SplineElement>(degree: usize, knots: &mut Vec<f64>, points: &mut Vec<T>, t: f64) {
    let p = degree;
    // Span k: last index with knots[k] <= t (t is never past the last knot here).
    let mut k = 0;
    for (index, knot) in knots.iter().enumerate() {
        if *knot <= t + crate::curve::KNOT_IDENTITY_TOL {
            k = index;
        }
    }
    let s = knots
        .iter()
        .filter(|knot| (**knot - t).abs() <= crate::curve::KNOT_IDENTITY_TOL)
        .count();
    let mut fresh: Vec<T> = Vec::with_capacity(points.len() + 1);
    fresh.extend_from_slice(&points[..=k.saturating_sub(p)]);
    for i in (k - p + 1)..=(k - s) {
        let denom = knots[i + p] - knots[i];
        let alpha = if denom.abs() <= crate::curve::KNOT_IDENTITY_TOL {
            0.0
        } else {
            (t - knots[i]) / denom
        };
        fresh.push(SplineElement::lerp(&points[i - 1], &points[i], alpha));
    }
    fresh.extend_from_slice(&points[k - s..]);
    *points = fresh;
    knots.insert(k + 1, t);
}

/// Clamp the START of a possibly-unclamped B-spline: insert the domain-start
/// knot until its multiplicity reaches `degree`, then trim the knots and
/// control net to the visible domain and write the fully-clamped boundary.
/// No-op when the start is already clamped.
fn clamp_spline_start<T: SplineElement>(
    degree: usize,
    knots: &mut Vec<f64>,
    points: &mut Vec<T>,
) -> Result<(), String> {
    let p = degree;
    if knots.len() < 2 * (p + 1) || points.len() + p + 1 != knots.len() {
        return Ok(()); // let the constructor report the real shape error
    }
    // OVER-CLAMPED START: more than `p + 1` leading knots within the identity
    // tolerance of the first make spans of no width (or of round-off width)
    // whose first control points weigh nothing anywhere else; their basis
    // there divides by below the guard and the point is evaluated with zero
    // weight. The extra knots and as many leading control points are dropped
    // and the remaining `p + 1` set to one value. abc_00000234's face #3509
    // starts its u knots at -5.08e-17 four times and then 0.0 (cubic): every
    // evaluation at the domain start had zero weight and the body was refused.
    // Read with the extra knot dropped the face measures 13.55 mm2 inside its
    // whole surface's 13.62 mm2 (an integration that keeps the zero
    // weight blows up to 2514.87 mm2), and the body otherwise agrees to 1e-5.
    let first = knots[0];
    let leading = knots.iter().take_while(|knot| (**knot - first).abs() <= crate::curve::KNOT_IDENTITY_TOL).count();
    if leading > p + 1 && points.len() > leading - (p + 1) + p {
        let extra = leading - (p + 1);
        knots.drain(..extra);
        points.drain(..extra);
        let start = knots[p];
        for knot in knots.iter_mut().take(p + 1) {
            *knot = start;
        }
    }
    let u0 = knots[p];
    let already = (0..=p).all(|i| (knots[i] - u0).abs() <= crate::curve::KNOT_IDENTITY_TOL);
    if already {
        return Ok(());
    }
    let mut s = knots
        .iter()
        .filter(|knot| (**knot - u0).abs() <= crate::curve::KNOT_IDENTITY_TOL)
        .count()
        .min(p + 1);
    while s < p {
        insert_knot(p, knots, points, u0);
        s += 1;
    }
    let f = knots
        .iter()
        .position(|knot| (*knot - u0).abs() <= crate::curve::KNOT_IDENTITY_TOL)
        .ok_or("step_import: clamp lost its domain knot")?;
    let keep_from = (f + s).checked_sub(p + 1).ok_or("step_import: clamp trim underflow")?;
    let mut fresh_knots = vec![u0; p + 1];
    fresh_knots.extend_from_slice(&knots[f + s..]);
    *knots = fresh_knots;
    *points = points[keep_from..].to_vec();
    Ok(())
}

/// Clamp BOTH ends of a B-spline knot vector (unclamped/periodic exporters:
/// e.g. Onshape emits uniform unclamped surfaces). Shape-exact on the visible
/// domain; already-clamped input is untouched.
pub(super) fn clamp_spline<T: SplineElement>(
    degree: usize,
    knots: &mut Vec<f64>,
    points: &mut Vec<T>,
) -> Result<(), String> {
    args::check_degree(degree, points.len())?;
    clamp_spline_start(degree, knots, points)?;
    // Clamp the end by symmetry: reverse the parameterization and re-clamp.
    knots.reverse();
    for knot in knots.iter_mut() {
        *knot = -*knot;
    }
    points.reverse();
    clamp_spline_start(degree, knots, points)?;
    knots.reverse();
    for knot in knots.iter_mut() {
        *knot = -*knot;
    }
    points.reverse();
    Ok(())
}

/// Join `second` after `first` with a C0 (multiplicity-degree) knot at the
/// junction; `second`'s parameterization is shifted to continue seamlessly.
/// Both inputs must be clamped, same degree, and share the junction point.
pub(super) fn concatenate_curves_c0(first: &NurbsCurve, second: &NurbsCurve) -> Result<NurbsCurve, String> {
    if first.degree != second.degree {
        return Err("concatenate_curves_c0: degree mismatch".into());
    }
    let p = first.degree;
    let [_, first_end] = first.domain()?;
    let [second_start, _] = second.domain()?;
    let junction_a = first.evaluate(first_end)?;
    let junction_b = second.evaluate(second_start)?;
    if junction_a.sub(junction_b).length() > 1e-6 {
        return Err("concatenate_curves_c0: junction points differ".into());
    }
    let shift = first_end - second_start;
    let mut knots = first.knots[..first.knots.len() - 1].to_vec();
    knots.extend(second.knots[p + 1..].iter().map(|knot| knot + shift));
    let mut control_points = first.control_points.clone();
    control_points.extend_from_slice(&second.control_points[1..]);
    NurbsCurve::new(p, knots, control_points)
}

pub(super) fn curve_is_geometrically_closed(curve: &NurbsCurve) -> Result<bool, String> {
    let [domain_start, domain_end] = curve.domain()?;
    let start = curve.evaluate(domain_start)?;
    let end = curve.evaluate(domain_end)?;
    let finite = |point: Vec3| point.x.is_finite() && point.y.is_finite() && point.z.is_finite();
    if !finite(start) || !finite(end) {
        return Ok(false);
    }
    let mut lo = Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
    let mut hi = Vec3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
    for control in &curve.control_points {
        if !control.w.is_finite() || control.w.abs() <= 1e-15 {
            return Ok(false);
        }
        let point = Vec3::new(
            control.x / control.w,
            control.y / control.w,
            control.z / control.w,
        );
        if !finite(point) {
            return Ok(false);
        }
        lo.x = lo.x.min(point.x);
        lo.y = lo.y.min(point.y);
        lo.z = lo.z.min(point.z);
        hi.x = hi.x.max(point.x);
        hi.y = hi.y.max(point.y);
        hi.z = hi.z.max(point.z);
    }
    let extent = hi.sub(lo).length();
    if !extent.is_finite() {
        return Ok(false);
    }
    Ok(start.sub(end).length() <= 1e-9 * extent.max(1.0))
}

fn increasing_periodic_curve_piece(
    curve: &NurbsCurve,
    from: f64,
    to: f64,
    tolerance: f64,
) -> Result<NurbsCurve, String> {
    let [domain_start, domain_end] = curve.domain()?;
    let parameter_tolerance = tolerance.max(crate::curve::KNOT_IDENTITY_TOL);
    let extract = |lo: f64, hi: f64| -> Result<NurbsCurve, String> {
        let mut piece = curve.clone();
        if lo > domain_start + parameter_tolerance {
            piece = piece.split(lo)?.1;
        }
        let [_, piece_end] = piece.domain()?;
        if hi < piece_end - parameter_tolerance {
            piece = piece.split(hi)?.0;
        }
        Ok(piece)
    };
    if from <= to {
        return extract(from, to);
    }
    let tail = (domain_end - from > parameter_tolerance)
        .then(|| extract(from, domain_end))
        .transpose()?;
    let head = (to - domain_start > parameter_tolerance)
        .then(|| extract(domain_start, to))
        .transpose()?;
    match (tail, head) {
        (Some(tail), Some(head)) => concatenate_curves_c0(&tail, &head),
        (Some(piece), None) | (None, Some(piece)) => Ok(piece),
        (None, None) => Err("step_import: periodic curve subrange is empty".into()),
    }
}

pub(super) fn directed_periodic_curve_piece(
    curve: &NurbsCurve,
    start: f64,
    end: f64,
    same_sense: bool,
    tolerance: f64,
) -> Result<NurbsCurve, String> {
    if same_sense {
        increasing_periodic_curve_piece(curve, start, end, tolerance)
    } else {
        increasing_periodic_curve_piece(curve, end, start, tolerance)?.reversed()
    }
}

pub(super) fn expand_knots(multiplicities: &[Value], knot_values: &[Value], poles: usize) -> Result<Vec<f64>, String> {
    if multiplicities.len() != knot_values.len() {
        return Err("step_import: knot multiplicity/value length mismatch".into());
    }
    let mut knots = Vec::new();
    for (mult, value) in multiplicities.iter().zip(knot_values) {
        let count = mult.as_int()?;
        if count < 1 {
            return Err("step_import: non-positive knot multiplicity".into());
        }
        if args::guarded() && count as u64 > (2 * poles).saturating_sub(knots.len()) as u64 {
            return Err("step_import: too many knots for control polygon".into());
        }
        let knot = value.as_real()?;
        for _ in 0..count {
            knots.push(knot);
        }
    }
    Ok(knots)
}

/// Repair a vendor Bezier whose parameter interval was serialized with both
/// endpoint knots equal even though its control polygon has real extent.
///
/// A Bezier's knot magnitudes only parameterize the curve; changing its
/// clamped domain from `[base, base]` to `[base, base + 1]` preserves the exact
/// rational geometry. Restrict this to the unambiguous Bezier layout so a
/// collapsed span inside a general B-spline is never invented or removed.
pub(super) fn reparameterize_collapsed_bezier_domain(
    degree: usize,
    knots: &mut [f64],
    control_points: &[Vec4],
) -> Result<bool, String> {
    args::check_degree(degree, control_points.len())?;
    let order = degree + 1;
    if control_points.len() != order || knots.len() != 2 * order {
        return Ok(false);
    }
    let start = knots[degree];
    let end = knots[knots.len() - 1 - degree];
    if (end - start).abs() > crate::curve::KNOT_IDENTITY_TOL {
        return Ok(false);
    }
    let first = control_points[0].point()?;
    let mut has_extent = false;
    for control in &control_points[1..] {
        if control.point()?.sub(first).length_squared() > 0.0 {
            has_extent = true;
            break;
        }
    }
    if !has_extent {
        return Ok(false);
    }
    for knot in &mut knots[order..] {
        *knot = start + 1.0;
    }
    Ok(true)
}


/// A conical face whose boundary
/// samples all lie on one parallel is the cap between that circle and the
/// apex (the other side is unbounded), so its carrier runs from the circle to
/// the apex. The sampled extent alone is the pad `axial_extent` adds, a band
/// 2e-4 tall around the rim: a blind hole's drill point (NIST ftc_07 and
/// ftc_10, a 59° cone bounded by the hole's bottom circle) came out a
/// nonsingular sliver its one rim winds once around, which validation
/// rejects.
fn cone_cap_to_apex(
    frame: &Frame,
    samples: &[Vec3],
    radius: f64,
    tan: f64,
    sampled: (Vec3, f64, f64),
) -> (Vec3, f64, f64) {
    if samples.is_empty() || tan == 0.0 || !tan.is_finite() {
        return sampled;
    }
    let (mut c_min, mut c_max) = (f64::INFINITY, f64::NEG_INFINITY);
    for point in samples {
        let c = point.sub(frame.origin).dot(frame.z);
        c_min = c_min.min(c);
        c_max = c_max.max(c);
    }
    if !(c_max - c_min <= 1e-7 * (1.0 + radius.abs())) {
        return sampled;
    }
    let c_rim = 0.5 * (c_min + c_max);
    let c_apex = -radius / tan;
    // The rim keeps the pad `axial_extent` gives it; the apex end is the apex.
    let pad = 1e-4 + 1e-9;
    let (low, high) = if c_apex < c_rim { (c_apex, c_rim + pad) } else { (c_rim - pad, c_apex) };
    (frame.origin.add(frame.z.scale(low)), high - low, low)
}

