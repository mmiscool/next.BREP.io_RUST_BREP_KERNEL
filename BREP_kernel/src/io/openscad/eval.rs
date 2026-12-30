//! The evaluator: scopes, definitions, calls, special variables, children,
//! `include`/`use`, and the CSG tree it produces.
//!
//! Scoping follows the manual: within one scope every assignment is made
//! before any instantiation runs, and a name assigned twice keeps the later
//! expression at the earlier place. A bare `{ }` is not a scope. Ordinary
//! names resolve lexically; `$` names resolve along the calls that led here.

use std::cell::RefCell;
use std::collections::{BTreeSet, HashMap};
use std::rc::Rc;

use super::ast::*;
use super::csg::{CsgKind, CsgNode, ModuleCall, Provenance};
use super::functions;
use super::lex::lex;
use super::modules;
use super::parse::parse_program;
use super::print::expr_text;
use super::object::Object;
use super::value::{self, Closure, Range, Value};
use super::{
    Diagnostics, OpenScadError, OpenScadErrorKind, OpenScadEvaluation, OpenScadLimits, OpenScadMessage,
    OpenScadMessageKind, OpenScadOptions, OpenScadResolver, TopVariable,
};

pub type Env = Rc<Frame>;

#[derive(Clone)]
pub struct Binding {
    pub value: Value,
    /// The top-level variable this value is a plain reference to.
    pub reference: Option<Rc<str>>,
}

/// The children of a module instantiation, evaluated where they were written.
pub struct ChildrenCtx {
    pub stmts: Rc<Vec<Stmt>>,
    pub env: Env,
}

pub struct Frame {
    vars: RefCell<Vec<(String, Binding)>>,
    functions: RefCell<HashMap<String, Rc<FunctionDef>>>,
    modules: RefCell<HashMap<String, Rc<ModuleDef>>>,
    /// Lexical parent.
    parent: Option<Env>,
    /// Where this scope was entered from, for `$` names.
    caller: Option<Env>,
    /// Set on a user module's frame.
    children: Option<ChildrenCtx>,
    /// Top frames of `use`d files (main file frame only).
    libraries: RefCell<Vec<Env>>,
    /// Whether this is a file's top frame.
    top: bool,
}

impl Frame {
    fn new(parent: Option<Env>, caller: Option<Env>) -> Env {
        Rc::new(Frame {
            vars: RefCell::new(Vec::new()),
            functions: RefCell::new(HashMap::new()),
            modules: RefCell::new(HashMap::new()),
            parent,
            caller,
            children: None,
            libraries: RefCell::new(Vec::new()),
            top: false,
        })
    }

    pub fn child(env: &Env) -> Env {
        Frame::new(Some(env.clone()), Some(env.clone()))
    }

    pub fn set(&self, name: &str, binding: Binding) {
        let mut vars = self.vars.borrow_mut();
        if let Some(slot) = vars.iter_mut().find(|(n, _)| n == name) {
            slot.1 = binding;
        } else {
            vars.push((name.to_string(), binding));
        }
    }

    fn get_local(&self, name: &str) -> Option<Binding> {
        self.vars.borrow().iter().find(|(n, _)| n == name).map(|(_, b)| b.clone())
    }
}

/// One step of a function body evaluated in tail position.
/// A call yet to be made.
struct Call {
    function: Rc<FunctionLiteral>,
    /// The function's defining environment.
    env: Env,
    /// The object it was read from, for its parameter `this`.
    this: Option<Rc<Object>>,
    args: Vec<(Option<String>, Value)>,
    /// The environment the call was made in.
    site: Env,
    pos: Pos,
}

enum Tail {
    Value(Value),
    Call(Call),
}

pub struct Evaluator<'r> {
    resolver: &'r dyn OpenScadResolver,
    pub limits: OpenScadLimits,
    pub diag: Diagnostics,
    pub files: Vec<String>,
    /// Calls that would read a value from a file the importer does not read
    /// yet (see [`OpenScadEvaluation::unread`]).
    pub unread: Vec<OpenScadMessage>,
    loaded: HashMap<String, Rc<Vec<Stmt>>>,
    /// Data files `import()` read, by origin.
    data: HashMap<String, Rc<[u8]>>,
    library_frames: HashMap<String, Env>,
    /// Address of a local in [`evaluate`]: stack use is measured from it.
    stack_base: usize,
    iterations: u64,
    nodes: usize,
    pub module_stack: Vec<ModuleCall>,
    /// The first subtree marked `!`.
    root_override: Option<CsgNode>,
    /// Top-level variables a computed use has touched.
    computed: RefCell<BTreeSet<Rc<str>>>,
    main: Option<Env>,
    /// Origins of the files being included, outermost first.
    include_chain: Vec<String>,
    /// The generator `rands()` draws from, once a call has seeded it.
    pub random: Option<super::random::MersenneTwister>,
    /// Fonts the program loaded with `use <font.ttf>`: family, style, bytes.
    fonts: Vec<(String, String, Rc<[u8]>)>,
}

pub type EResult<T> = Result<T, OpenScadError>;

/// Calls one tail-recursive chain may make before it counts as runaway
/// recursion.
const TAIL_CALLS: u64 = 1_000_000;

pub fn evaluate(source: &str, origin: &str, resolver: &dyn OpenScadResolver, options: &OpenScadOptions) -> OpenScadEvaluation {
    let mut ev = Evaluator {
        resolver,
        limits: options.limits,
        diag: Diagnostics { messages: Vec::new() },
        files: vec![origin.to_string()],
        unread: Vec::new(),
        random: None,
        loaded: HashMap::new(),
        data: HashMap::new(),
        library_frames: HashMap::new(),
        stack_base: super::stack_address(),
        iterations: 0,
        nodes: 0,
        module_stack: Vec::new(),
        root_override: None,
        computed: RefCell::new(BTreeSet::new()),
        main: None,
        include_chain: Vec::new(),
        fonts: Vec::new(),
    };
    let mut variables = Vec::new();
    let root = ev.run(source, options, &mut variables);
    if let Err(e) = &root {
        ev.diag.messages.push(OpenScadMessage { kind: OpenScadMessageKind::Error, text: e.message.clone(), file: e.file, line: e.line });
    }
    let computed = ev.computed.borrow().clone();
    for v in &mut variables {
        let v: &mut TopVariable = v;
        v.computed_use = computed.contains(v.name.as_str());
    }
    // Function values close over frames that hold them; clear the frames so
    // the cycles are released.
    for env in ev.library_frames.values().chain(ev.main.iter()) {
        env.vars.borrow_mut().clear();
    }
    OpenScadEvaluation { root, messages: ev.diag.messages, files: ev.files, variables, unread: ev.unread }
}

/// A `children()` range of this many indices or more selects nothing, as in
/// the reference program.
const CHILDREN_RANGE_LIMIT: u64 = 10_000;

fn root_frame() -> Env {
    let env = Frame::new(None, None);
    let set = |n: &str, v: Value| env.set(n, Binding { value: v, reference: None });
    set("PI", Value::Num(std::f64::consts::PI));
    set("INF", Value::Num(f64::INFINITY));
    set("NAN", Value::Num(f64::NAN));
    set("$fn", Value::Num(0.0));
    set("$fa", Value::Num(12.0));
    set("$fs", Value::Num(2.0));
    set("$t", Value::Num(0.0));
    set("$preview", Value::Bool(false));
    set("$vpr", Value::vec(vec![Value::Num(55.0), Value::Num(0.0), Value::Num(25.0)]));
    set("$vpt", Value::vec(vec![Value::Num(0.0); 3]));
    set("$vpd", Value::Num(140.0));
    set("$vpf", Value::Num(22.5));
    set("$parent_modules", Value::Num(0.0));
    env
}

impl<'r> Evaluator<'r> {
    pub fn error(&self, kind: OpenScadErrorKind, pos: Pos, message: impl Into<String>) -> OpenScadError {
        OpenScadError { kind, file: pos.file, line: pos.line, message: message.into() }
    }

    pub fn warn(&mut self, pos: Pos, text: impl Into<String>) {
        self.diag.warn(pos.file, pos.line, text);
    }

    /// Warns of a call that OpenSCAD would read and the importer does not
    /// (see [`OpenScadEvaluation::unread`]).
    pub fn unread_value(&mut self, pos: Pos, text: String) {
        self.warn(pos, text.clone());
        self.unread.push(OpenScadMessage { kind: OpenScadMessageKind::Warning, text, file: pos.file, line: pos.line });
    }

    fn parse_file(&mut self, text: &str, file: u32) -> EResult<Vec<Stmt>> {
        let toks = lex(text, file, &mut self.diag)
            .map_err(|m| OpenScadError { kind: OpenScadErrorKind::Syntax, file, line: 0, message: m })?;
        let budget = super::StackBudget { base: self.stack_base, bytes: self.limits.stack_bytes };
        parse_program(&toks, file, self.limits.nesting as usize, budget).map_err(|(line, message, limit)| OpenScadError {
            kind: if limit { OpenScadErrorKind::Limit { name: "nesting".into() } } else { OpenScadErrorKind::Syntax },
            file,
            line,
            message,
        })
    }

    fn run(&mut self, source: &str, options: &OpenScadOptions, variables: &mut Vec<TopVariable>) -> EResult<CsgNode> {
        let mut stmts = self.parse_file(source, 0)?;
        for (name, expr) in &options.defines {
            let defined = self.parse_file(&format!("{name} = {expr};"), 0)?;
            stmts.extend(defined);
        }
        let stmts = Rc::new(stmts);
        let base = root_frame();
        let main = Rc::new(Frame {
            vars: RefCell::new(Vec::new()),
            functions: RefCell::new(HashMap::new()),
            modules: RefCell::new(HashMap::new()),
            parent: Some(base.clone()),
            caller: Some(base),
            children: None,
            libraries: RefCell::new(Vec::new()),
            top: true,
        });
        self.main = Some(main.clone());
        let children = self.eval_scope(&stmts, &main, Some(variables))?;
        let origin = Provenance { call: String::new(), modules: Vec::new(), file: 0, line: 0 };
        // The first `!` subtree, when there is one, is the whole design.
        let children = match self.root_override.take() {
            Some(root) => vec![root],
            None => children,
        };
        Ok(CsgNode { kind: CsgKind::Group, children, origin, highlight: false })
    }

    /// The statements of one scope with bare blocks and includes spliced in.
    fn flatten<'s>(&mut self, stmts: &'s [Stmt], out: &mut Vec<FlatStmt<'s>>) -> EResult<()> {
        for s in stmts {
            match s {
                Stmt::Block(inner) => self.flatten(inner, out)?,
                Stmt::Include(path, pos) => {
                    if let Some((origin, included)) = self.load_include(path, *pos)? {
                        out.push(FlatStmt::Included(origin, included));
                    }
                }
                other => out.push(FlatStmt::Here(other)),
            }
        }
        Ok(())
    }

    /// Loads an `include` file, unless it is already being included (a file
    /// including itself), which is skipped with a warning.
    fn load_include(&mut self, path: &str, pos: Pos) -> EResult<Option<(String, Rc<Vec<Stmt>>)>> {
        let Some((origin, stmts)) = self.load(path, pos)? else { return Ok(None) };
        if self.include_chain.contains(&origin) {
            self.warn(pos, format!("skipping include of '{path}': the file is already being included"));
            return Ok(None);
        }
        if self.include_chain.len() > self.limits.include_depth {
            return Err(self.error(OpenScadErrorKind::Limit { name: "include_depth".into() }, pos, "includes nest too deeply"));
        }
        Ok(Some((origin, stmts)))
    }

    /// The bytes of a data file `import()` names, read once; `None` (with a
    /// warning) when the resolver cannot supply it.
    pub fn load_data(&mut self, path: &str, pos: Pos) -> Option<(String, Rc<[u8]>)> {
        let from = self.files[pos.file as usize].clone();
        match self.resolver.load_data(&from, path) {
            Ok((origin, bytes)) => {
                let data = self.data.entry(origin.clone()).or_insert_with(|| bytes.into()).clone();
                Some((origin, data))
            }
            Err(why) => {
                self.warn(pos, format!("can't open import file '{path}': {why}"));
                None
            }
        }
    }

    /// `use <font.ttf>`: the font is read from beside the program like any
    /// file it names, and `text()` may name it; one that cannot be read is
    /// left out with a warning, as OpenSCAD leaves it.
    fn use_font(&mut self, path: &str, pos: Pos) {
        let from = self.files[pos.file as usize].clone();
        match self.resolver.load_data(&from, path) {
            Ok((origin, bytes)) => match super::text::font_names(&bytes) {
                Some((family, style)) => {
                    if !self.fonts.iter().any(|(f, s, _)| *f == family && *s == style) {
                        self.fonts.push((family, style, bytes.into()));
                    }
                }
                None => self.warn(pos, format!("can't read the font '{origin}'; it is left out")),
            },
            Err(why) => self.warn(pos, format!("can't open library '{path}': {why}")),
        }
    }

    /// The font `text(font = spec)` draws in: OpenSCAD's `"Family:style=Style"`
    /// (Liberation Sans Regular when it names none) among the fonts the
    /// program loaded, then where the import runs, then the host's fallback
    /// font in that style, named in a warning when it stands in for another.
    pub fn font(&mut self, spec: &str, pos: Pos) -> Result<Rc<[u8]>, FontMissing> {
        let Some((family, style)) = font_spec(spec) else {
            self.warn(pos, format!("text(): the font name '{spec}' cannot be read; the text makes nothing"));
            return Err(FontMissing::Unreadable);
        };
        let same = |a: &str, b: &str| a.eq_ignore_ascii_case(b);
        // The style as named first, then a plain face by another of its names.
        if let Some((_, _, bytes)) =
            self.fonts.iter().filter(|(f, s, _)| same(f, &family) && super::text::same_style(s, &style)).min_by_key(|(_, s, _)| !same(s, &style))
        {
            return Ok(bytes.clone());
        }
        if let Some((_, bytes)) = self.resolver.font(&family, &style) {
            return Ok(bytes.into());
        }
        let (origin, bytes) = self.resolver.fallback_font(&style).ok_or(FontMissing::None)?;
        let names = super::text::font_names(&bytes);
        if !names.as_ref().is_some_and(|(f, s)| same(f, &family) && super::text::same_style(s, &style)) {
            let stand_in = names.map_or(origin, |(f, s)| format!("{f} {s}"));
            self.warn(pos, format!("text(): the font '{family}' ({style}) is not here; {stand_in} is used in its place"));
        }
        Ok(bytes.into())
    }

    /// Loads, lexes and parses a file once; `None` (with a warning) when the
    /// resolver cannot supply it.
    fn load(&mut self, path: &str, pos: Pos) -> EResult<Option<(String, Rc<Vec<Stmt>>)>> {
        let from = self.files[pos.file as usize].clone();
        let (origin, text) = match self.resolver.load(&from, path) {
            Ok(x) => x,
            Err(why) => {
                self.warn(pos, format!("can't open file '{path}': {why}"));
                return Ok(None);
            }
        };
        if let Some(stmts) = self.loaded.get(&origin) {
            return Ok(Some((origin, stmts.clone())));
        }
        let file = match self.files.iter().position(|f| *f == origin) {
            Some(i) => i as u32,
            None => {
                self.files.push(origin.clone());
                (self.files.len() - 1) as u32
            }
        };
        let stmts = Rc::new(self.parse_file(&text, file)?);
        self.loaded.insert(origin.clone(), stmts.clone());
        Ok(Some((origin, stmts)))
    }

    /// Evaluates one scope: definitions, then assignments, then
    /// instantiations. `variables` collects the main file's top level.
    pub fn eval_scope(&mut self, stmts: &[Stmt], env: &Env, variables: Option<&mut Vec<TopVariable>>) -> EResult<Vec<CsgNode>> {
        let mut flat = Vec::new();
        self.flatten(stmts, &mut flat)?;
        // Included files: their statements join this scope, in place.
        let mut owned: Vec<Rc<Vec<Stmt>>> = Vec::new();
        let mut order: Vec<(usize, usize)> = Vec::new(); // (source, index): source 0 = here
        let mut here: Vec<&Stmt> = Vec::new();
        self.expand(&flat, &mut owned, &mut here, &mut order)?;
        let all: Vec<&Stmt> = order
            .iter()
            .map(|&(src, i)| if src == 0 { here[i] } else { stmt_at(&owned[src - 1], i) })
            .collect();
        self.eval_flat(&all, env, variables)
    }

    fn expand<'s>(
        &mut self,
        flat: &[FlatStmt<'s>],
        owned: &mut Vec<Rc<Vec<Stmt>>>,
        here: &mut Vec<&'s Stmt>,
        order: &mut Vec<(usize, usize)>,
    ) -> EResult<()> {
        for f in flat {
            match f {
                FlatStmt::Here(s) => {
                    order.push((0, here.len()));
                    here.push(s);
                }
                FlatStmt::Included(origin, stmts) => {
                    self.include_chain.push(origin.clone());
                    owned.push(stmts.clone());
                    let src = owned.len();
                    let mut nested = Vec::new();
                    collect_included(stmts, &mut nested);
                    let mut result = Ok(());
                    for item in nested {
                        match item {
                            IncludedItem::Stmt(i) => order.push((src, i)),
                            IncludedItem::Include(path, pos) => match self.load_include(&path, pos) {
                                Ok(Some((o, inner))) => {
                                    if let Err(e) = self.expand(&[FlatStmt::Included(o, inner)], owned, here, order) {
                                        result = Err(e);
                                        break;
                                    }
                                }
                                Ok(None) => {}
                                Err(e) => {
                                    result = Err(e);
                                    break;
                                }
                            },
                        }
                    }
                    self.include_chain.pop();
                    result?;
                }
            }
        }
        Ok(())
    }

    fn eval_flat(&mut self, all: &[&Stmt], env: &Env, mut variables: Option<&mut Vec<TopVariable>>) -> EResult<Vec<CsgNode>> {
        // Definitions are visible throughout the scope.
        for s in all {
            match s {
                Stmt::Function(f) => {
                    env.functions.borrow_mut().insert(f.name.clone(), f.clone());
                }
                Stmt::Module(m) => {
                    env.modules.borrow_mut().insert(m.name.clone(), m.clone());
                }
                Stmt::Use(path, pos) => self.use_library(path, *pos, env)?,
                _ => {}
            }
        }
        // Assignments: a reassigned name keeps its first place, last value.
        let mut assigns: Vec<&Assign> = Vec::new();
        for s in all {
            if let Stmt::Assign(a) = s {
                if let Some(slot) = assigns.iter_mut().find(|x| x.name == a.name) {
                    let first = slot.pos.line;
                    let main_top = env.top;
                    if !(main_top && a.pos.file != slot.pos.file) {
                        self.warn(a.pos, format!("{} is set again here; the value set here is used from line {first} on", a.name));
                    }
                    *slot = a;
                } else {
                    assigns.push(a);
                }
            }
        }
        let is_main_top = variables.is_some();
        for a in &assigns {
            if env.get_local(&a.name).is_some() && !env.top {
                if matches!(a.value, Expr::Num(_) | Expr::Str(_) | Expr::Bool(_)) {
                    self.warn(a.pos, format!("parameter {} is replaced by a value set in the body", a.name));
                }
            }
            let value = if is_main_top { self.eval_definition(&a.value, env)? } else { self.eval_plain(&a.value, env)? };
            let reference = if is_main_top && matches!(value, Value::Num(_)) && a.pos.file == 0 {
                Some(Rc::from(a.name.as_str()))
            } else {
                self.plain_reference(&a.value, env)
            };
            if let Some(vars) = variables.as_deref_mut() {
                if a.pos.file == 0 {
                    vars.push(TopVariable {
                        name: a.name.clone(),
                        value: value.num(),
                        expression: expr_text(&a.value),
                        computed_use: false,
                    });
                }
            }
            env.set(&a.name, Binding { value, reference });
        }
        let mut nodes = Vec::new();
        for s in all {
            match s {
                Stmt::Instance(inst) => {
                    if let Some(n) = self.instantiate(inst, env)? {
                        nodes.push(n);
                    }
                }
                Stmt::If { cond, then, otherwise, modifiers, pos } => {
                    if modifiers.disable {
                        continue;
                    }
                    let c = self.eval(cond, env)?;
                    let branch = if c.truthy() { Some(then) } else { otherwise.as_ref() };
                    if let Some(branch) = branch {
                        let inner = Frame::child(env);
                        let children = self.eval_scope(branch, &inner, None)?;
                        if let Some(n) = self.finish(self.group(children, "if", *pos), *modifiers)? {
                            nodes.push(n);
                        }
                    }
                }
                _ => {}
            }
        }
        Ok(nodes)
    }

    /// A top-level definition: its references to other top-level variables
    /// are dependencies of a document expression, not computed uses.
    fn eval_definition(&mut self, e: &Expr, env: &Env) -> EResult<Value> {
        let saved = self.computed.borrow().clone();
        let v = self.eval(e, env)?;
        if is_arithmetic(e) {
            *self.computed.borrow_mut() = saved;
        }
        Ok(v)
    }

    fn use_library(&mut self, path: &str, pos: Pos, env: &Env) -> EResult<()> {
        let lower = path.to_ascii_lowercase();
        if [".ttf", ".otf"].iter().any(|e| lower.ends_with(e)) {
            self.use_font(path, pos);
            return Ok(());
        }
        let Some((key, stmts)) = self.load(path, pos)? else { return Ok(()) };
        let frame = match self.library_frames.get(&key) {
            Some(f) => f.clone(),
            None => {
                let base = root_frame();
                let frame = Rc::new(Frame {
                    vars: RefCell::new(Vec::new()),
                    functions: RefCell::new(HashMap::new()),
                    modules: RefCell::new(HashMap::new()),
                    parent: Some(base.clone()),
                    caller: Some(base),
                    children: None,
                    libraries: RefCell::new(Vec::new()),
                    top: true,
                });
                self.library_frames.insert(key, frame.clone());
                // Definitions and assignments only: a used file's own geometry
                // and echoes do not run.
                let mut flat = Vec::new();
                self.flatten(&stmts, &mut flat)?;
                let mut owned = Vec::new();
                let mut here = Vec::new();
                let mut order = Vec::new();
                self.expand(&flat, &mut owned, &mut here, &mut order)?;
                let all: Vec<&Stmt> = order
                    .iter()
                    .map(|&(src, i)| if src == 0 { here[i] } else { stmt_at(&owned[src - 1], i) })
                    .filter(|s| !matches!(s, Stmt::Instance(_) | Stmt::If { .. }))
                    .collect();
                self.eval_flat(&all, &frame, None)?;
                frame
            }
        };
        let top = top_of(env);
        top.libraries.borrow_mut().push(frame);
        Ok(())
    }

    // ---- lookups --------------------------------------------------------

    pub fn lookup(&self, name: &str, env: &Env) -> Option<Binding> {
        // `$children` belongs to the module whose text this is.
        if name.starts_with('$') && name != "$children" {
            let mut f = Some(env.clone());
            while let Some(frame) = f {
                if let Some(b) = frame.get_local(name) {
                    return Some(b);
                }
                f = frame.caller.clone();
            }
            return None;
        }
        let mut f = Some(env.clone());
        while let Some(frame) = f {
            if let Some(b) = frame.get_local(name) {
                return Some(b);
            }
            f = frame.parent.clone();
        }
        None
    }

    fn find_function(&self, name: &str, env: &Env) -> Option<(Rc<FunctionDef>, Env)> {
        let mut f = Some(env.clone());
        while let Some(frame) = f {
            if let Some(d) = frame.functions.borrow().get(name) {
                return Some((d.clone(), frame.clone()));
            }
            // A used file gives its own definitions (its includes' among
            // them), not those of the files it uses in turn.
            for lib in frame.libraries.borrow().iter() {
                if let Some(d) = lib.functions.borrow().get(name) {
                    return Some((d.clone(), lib.clone()));
                }
            }
            f = frame.parent.clone();
        }
        None
    }

    fn find_module(&self, name: &str, env: &Env) -> Option<(Rc<ModuleDef>, Env)> {
        let mut f = Some(env.clone());
        while let Some(frame) = f {
            if let Some(d) = frame.modules.borrow().get(name) {
                return Some((d.clone(), frame.clone()));
            }
            // A used file gives its own definitions (its includes' among
            // them), not those of the files it uses in turn.
            for lib in frame.libraries.borrow().iter() {
                if let Some(d) = lib.modules.borrow().get(name) {
                    return Some((d.clone(), lib.clone()));
                }
            }
            f = frame.parent.clone();
        }
        None
    }

    /// The top-level variable `e` is a plain reference to, if it is one.
    fn plain_reference(&self, e: &Expr, env: &Env) -> Option<Rc<str>> {
        match e {
            Expr::Var(name, _) if !name.starts_with('$') => self.lookup(name, env).and_then(|b| b.reference),
            _ => None,
        }
    }

    /// Notes that the program computes on `variable`, so no feature follows it.
    pub fn note_computed(&self, variable: &Rc<str>) {
        self.computed.borrow_mut().insert(variable.clone());
    }

    /// The references of an argument: one per component for a vector literal
    /// of plain references, one for a plain reference.
    pub fn arg_references(&self, e: &Expr, env: &Env) -> Vec<Option<Rc<str>>> {
        match e {
            Expr::Vector(items) => items
                .iter()
                .map(|i| match i {
                    Element::Expr(x) => self.plain_reference(x, env),
                    _ => None,
                })
                .collect(),
            other => vec![self.plain_reference(other, env)],
        }
    }

    // ---- expressions ----------------------------------------------------

    pub fn eval(&mut self, e: &Expr, env: &Env) -> EResult<Value> {
        if let Expr::Vector(..) | Expr::Call(..) | Expr::Binary(..) | Expr::Unary(..) | Expr::Index(..) = e {
            self.check_stack(Pos { file: 0, line: 0 }, "expression nests too deeply")?;
        }
        Ok(match e {
            Expr::Undef => Value::Undef,
            Expr::Bool(b) => Value::Bool(*b),
            Expr::Num(v) => Value::Num(*v),
            Expr::Str(s) => Value::Str(s.clone()),
            Expr::Var(name, pos) => match self.lookup(name, env) {
                Some(b) => {
                    if let Some(r) = &b.reference {
                        self.computed.borrow_mut().insert(r.clone());
                    }
                    b.value
                }
                None => {
                    if self.find_function(name, env).is_none() {
                        self.warn(*pos, format!("{name} is not defined; it reads as undef"));
                    }
                    Value::Undef
                }
            },
            Expr::Range(b, s, end, pos) => {
                let b = self.eval(b, env)?;
                let s = match s {
                    Some(s) => self.eval(s, env)?,
                    None => Value::Num(1.0),
                };
                let end = self.eval(end, env)?;
                match (b, s, end) {
                    (Value::Num(begin), Value::Num(step), Value::Num(end)) => {
                        let r = Range { begin, step, end };
                        if step > 0.0 && begin > end {
                            self.warn(*pos, "the range runs downward with a positive step, so it is empty");
                        } else if step < 0.0 && begin < end {
                            self.warn(*pos, "the range runs upward with a negative step, so it is empty");
                        }
                        Value::Range(r)
                    }
                    _ => Value::Undef,
                }
            }
            Expr::Vector(items) => {
                let mut out = Vec::new();
                for item in items {
                    self.element(item, env, &mut out)?;
                }
                self.vector(out)?
            }
            Expr::Index(a, i, pos) => {
                let a = self.eval(a, env)?;
                let i = self.eval(i, env)?;
                self.index(&a, &i, *pos)
            }
            Expr::Member(a, m) => {
                let a = self.eval(a, env)?;
                member(&a, m)
            }
            Expr::Call(callee, args, pos) => match self.call_tail(callee, args, env, *pos)? {
                Tail::Value(v) => v,
                Tail::Call(call) => self.run_function(call)?,
            },
            Expr::Unary(op, a, pos) => {
                let a = self.eval(a, env)?;
                match value::unary(*op, &a) {
                    Ok(v) => v,
                    Err(w) => {
                        self.warn(*pos, w);
                        Value::Undef
                    }
                }
            }
            Expr::Binary(op, a, b, pos) => {
                match op {
                    BinOp::Or => {
                        let x = self.eval(a, env)?;
                        if x.truthy() {
                            return Ok(Value::Bool(true));
                        }
                        return Ok(Value::Bool(self.eval(b, env)?.truthy()));
                    }
                    BinOp::And => {
                        let x = self.eval(a, env)?;
                        if !x.truthy() {
                            return Ok(Value::Bool(false));
                        }
                        return Ok(Value::Bool(self.eval(b, env)?.truthy()));
                    }
                    _ => {}
                }
                let x = self.eval(a, env)?;
                let y = self.eval(b, env)?;
                match value::binary(*op, &x, &y) {
                    Ok(v) => v,
                    Err(w) => {
                        self.warn(*pos, w);
                        Value::Undef
                    }
                }
            }
            Expr::Ternary(..) | Expr::Let(..) | Expr::Echo(..) | Expr::Assert(..) => match self.tail(e, env)? {
                Tail::Value(v) => v,
                Tail::Call(call) => self.run_function(call)?,
            },
            Expr::Function(lit) => Value::Function(Rc::new(Closure { literal: lit.clone(), env: env.clone() })),
        })
    }

    /// Evaluates `e` up to a user-function call in tail position, which is
    /// returned instead of made, so tail recursion runs in a loop.
    fn tail(&mut self, e: &Expr, env: &Env) -> EResult<Tail> {
        match e {
            Expr::Ternary(c, a, b) => {
                let c = self.eval(c, env)?;
                self.tail(if c.truthy() { a } else { b }, env)
            }
            Expr::Let(assigns, body, pos) => {
                let inner = Frame::child(env);
                for a in assigns {
                    if inner.get_local(&a.name).is_some() {
                        self.warn(*pos, format!("let sets {} twice; the second value ({}) is not used", a.name, expr_text(&a.value)));
                        continue;
                    }
                    let v = self.eval(&a.value, &inner)?;
                    let reference = self.plain_reference(&a.value, &inner);
                    inner.set(&a.name, Binding { value: v, reference });
                }
                self.tail(body, &inner)
            }
            Expr::Echo(args, body, pos) => {
                let text = self.echo_text(args, env)?;
                self.diag.echo(pos.file, pos.line, text);
                match body {
                    Some(b) => self.tail(b, env),
                    None => Ok(Tail::Value(Value::Undef)),
                }
            }
            Expr::Assert(args, body, pos) => {
                self.assert(args, env, *pos)?;
                match body {
                    Some(b) => self.tail(b, env),
                    None => Ok(Tail::Value(Value::Undef)),
                }
            }
            Expr::Call(callee, args, pos) => self.call_tail(callee, args, env, *pos),
            other => Ok(Tail::Value(self.eval(other, env)?)),
        }
    }

    fn eval_args(&mut self, args: &[Arg], env: &Env) -> EResult<Vec<(Option<String>, Value)>> {
        let mut out = Vec::with_capacity(args.len());
        for a in args {
            out.push((a.name.clone(), self.eval(&a.value, env)?));
        }
        Ok(out)
    }

    /// Module arguments: a plain reference (or a vector literal of them) is
    /// passed on, not computed on, so it does not count as a computed use.
    pub fn eval_module_args(&mut self, args: &[Arg], env: &Env) -> EResult<Vec<(Option<String>, Value)>> {
        let mut out = Vec::with_capacity(args.len());
        for a in args {
            out.push((a.name.clone(), self.eval_plain(&a.value, env)?));
        }
        Ok(out)
    }

    /// Evaluates `e`, without marking a computed use when it is a plain
    /// reference or a vector literal of plain references and numbers.
    pub fn eval_plain(&mut self, e: &Expr, env: &Env) -> EResult<Value> {
        let plain = |x: &Element| matches!(x, Element::Expr(Expr::Var(..)) | Element::Expr(Expr::Num(_)));
        match e {
            Expr::Var(name, _) if !name.starts_with('$') => match self.lookup(name, env) {
                Some(b) => Ok(b.value),
                None => self.eval(e, env),
            },
            Expr::Vector(items) if items.iter().all(plain) => {
                let mut out = Vec::with_capacity(items.len());
                for item in items {
                    let Element::Expr(x) = item else { unreachable!("checked plain") };
                    out.push(self.eval_plain(x, env)?);
                }
                self.vector(out)
            }
            other => self.eval(other, env),
        }
    }

    fn call_tail(&mut self, callee: &Expr, args: &[Arg], env: &Env, pos: Pos) -> EResult<Tail> {
        if let Expr::Var(name, _) = callee {
            // A variable holding a function value, then a named function,
            // then a built-in.
            if let Some((c, this)) = self.lookup(name, env).and_then(|b| callable(b.value)) {
                let args = self.eval_args(args, env)?;
                return Ok(Tail::Call(Call { function: c.literal.clone(), env: c.env.clone(), this, args, site: env.clone(), pos }));
            }
            if let Some((def, def_env)) = self.find_function(name, env) {
                let args = self.eval_args(args, env)?;
                return Ok(Tail::Call(Call { function: def.literal.clone(), env: def_env, this: None, args, site: env.clone(), pos }));
            }
            if name == "parent_module" {
                let values = self.eval_args(args, env)?;
                return Ok(Tail::Value(self.parent_module(&values)));
            }
            let values = self.eval_args(args, env)?;
            if let Some(v) = functions::call(self, name, &values, pos)? {
                return Ok(Tail::Value(v));
            }
            self.warn(pos, format!("no function named {name}; the call reads as undef"));
            return Ok(Tail::Value(Value::Undef));
        }
        let f = self.eval(callee, env)?;
        let values = self.eval_args(args, env)?;
        let kind = f.type_name();
        let Some((c, this)) = callable(f) else {
            self.warn(pos, format!("a {kind} is not a function and cannot be called"));
            return Ok(Tail::Value(Value::Undef));
        };
        Ok(Tail::Call(Call { function: c.literal.clone(), env: c.env.clone(), this, args: values, site: env.clone(), pos }))
    }

    /// Calls a user function, looping over tail calls.
    fn run_function(&mut self, mut call: Call) -> EResult<Value> {
        self.check_stack(call.pos, "function calls nest too deeply")?;
        let mut caller = call.site.clone();
        let mut tail_calls = 0u64;
        let result = loop {
            tail_calls += 1;
            if tail_calls > TAIL_CALLS {
                break Err(self.error(OpenScadErrorKind::Limit { name: "recursion".into() }, call.pos, "a function keeps calling itself without end"));
            }
            if let Err(e) = self.tick(call.pos) {
                break Err(e);
            }
            let frame = Frame::new(Some(call.env.clone()), Some(caller.clone()));
            self.bind_params(&call.function.params, &call.args, &frame, call.pos, false)?;
            // After the defaults, which do not see it, and over any argument.
            if let Some(object) = call.this.take() {
                frame.set("this", Binding { value: Value::Object(object), reference: None });
            }
            match self.tail(&call.function.body, &frame) {
                Ok(Tail::Value(v)) => break Ok(v),
                Ok(Tail::Call(next)) => {
                    call = next;
                    // The next call sees the `$` values in effect where it was
                    // made; when the scopes between there and this frame set
                    // none, it adds nothing to the chain, which keeps a long
                    // tail recursion from building one frame per call.
                    let mut f = Some(call.site.clone());
                    let mut special = false;
                    while let Some(scope) = f {
                        special |= scope.vars.borrow().iter().any(|(n, _)| n.starts_with('$'));
                        if Rc::ptr_eq(&scope, &frame) {
                            break;
                        }
                        f = scope.parent.clone();
                    }
                    if special {
                        caller = call.site.clone();
                    }
                }
                Err(e) => break Err(e),
            }
        };
        result
    }

    /// Binds call arguments to parameters in `frame`. Defaults are evaluated
    /// in the frame, after the given arguments.
    pub fn bind_params(
        &mut self,
        params: &[Param],
        args: &[(Option<String>, Value)],
        frame: &Env,
        pos: Pos,
        module: bool,
    ) -> EResult<()> {
        // Left to right: a name sets its parameter; an unnamed argument
        // takes the next parameter not already named.
        let mut given = vec![false; params.len()];
        let mut named = vec![false; params.len()];
        let mut cursor = 0usize;
        for (name, value) in args {
            match name {
                Some(n) => {
                    if let Some(i) = params.iter().position(|p| &p.name == n) {
                        given[i] = true;
                        named[i] = true;
                    } else if !n.starts_with('$') {
                        self.warn(pos, format!("variable {n} not specified as parameter"));
                    }
                    frame.set(n, Binding { value: value.clone(), reference: None });
                }
                None => {
                    while cursor < params.len() && named[cursor] {
                        cursor += 1;
                    }
                    if cursor < params.len() {
                        given[cursor] = true;
                        frame.set(&params[cursor].name, Binding { value: value.clone(), reference: None });
                    } else if !module {
                        self.warn(pos, "too many unnamed arguments supplied");
                    }
                    cursor += 1;
                }
            }
        }
        for (i, p) in params.iter().enumerate() {
            if !given[i] {
                let v = match &p.default {
                    Some(d) => self.eval(d, frame)?,
                    None => Value::Undef,
                };
                frame.set(&p.name, Binding { value: v, reference: None });
            }
        }
        Ok(())
    }

    /// A vector literal's value, refused by name past the nesting limit.
    fn vector(&self, items: Vec<Value>) -> EResult<Value> {
        self.nested(Value::vec(items))
    }

    /// `v`, refused by name past the nesting limit.
    pub fn nested(&self, v: Value) -> EResult<Value> {
        if v.depth() > self.limits.nesting {
            return Err(self.error(OpenScadErrorKind::Limit { name: "nesting".into() }, Pos { file: 0, line: 0 }, "vectors nest too deeply"));
        }
        Ok(v)
    }

    /// Stops by name before nested calls or expressions exhaust the stack.
    fn check_stack(&self, pos: Pos, what: &str) -> EResult<()> {
        if (super::StackBudget { base: self.stack_base, bytes: self.limits.stack_bytes }).exceeded() {
            return Err(self.error(OpenScadErrorKind::Limit { name: "stack".into() }, pos, what));
        }
        Ok(())
    }

    fn tick(&mut self, pos: Pos) -> EResult<()> {
        self.iterations += 1;
        if self.iterations > self.limits.iterations {
            return Err(self.error(OpenScadErrorKind::Limit { name: "iterations".into() }, pos, "the program runs too long"));
        }
        Ok(())
    }

    fn element(&mut self, item: &Element, env: &Env, out: &mut Vec<Value>) -> EResult<()> {
        if out.len() > self.limits.list_length {
            return Err(self.error(OpenScadErrorKind::Limit { name: "list_length".into() }, element_pos(item), "a list grows too long"));
        }
        match item {
            Element::Expr(e) => out.push(self.eval(e, env)?),
            Element::Each(body, pos) => {
                let mut inner = Vec::new();
                self.element(body, env, &mut inner)?;
                for v in inner {
                    match v {
                        Value::Vec(items) => out.extend(items.iter().cloned()),
                        Value::Range(r) => {
                            let n = r.count().unwrap_or(0);
                            for i in 0..n {
                                self.tick(*pos)?;
                                out.push(Value::Num(r.at(i)));
                            }
                        }
                        Value::Str(s) => out.extend(s.chars().map(|c| Value::Str(c.to_string().into()))),
                        Value::Object(_) => out.push(v),
                        other => {
                            self.warn(*pos, format!("each: argument is not a list (found {})", other.type_name()));
                            out.push(other);
                        }
                    }
                }
            }
            Element::If(c, then, otherwise, _) => {
                if self.eval(c, env)?.truthy() {
                    self.element(then, env, out)?;
                } else if let Some(o) = otherwise {
                    self.element(o, env, out)?;
                }
            }
            Element::Let(assigns, body, _) => {
                let inner = Frame::child(env);
                for a in assigns {
                    let v = self.eval(&a.value, &inner)?;
                    let reference = self.plain_reference(&a.value, &inner);
                    inner.set(&a.name, Binding { value: v, reference });
                }
                self.element(body, &inner, out)?;
            }
            Element::For(assigns, body, pos) => {
                self.for_each(assigns, env, *pos, &mut |ev, frame| ev.element(body, frame, out))?;
            }
            Element::ForC(init, cond, update, body, pos) => {
                let mut frame = Frame::child(env);
                for a in init {
                    let v = self.eval(&a.value, &frame)?;
                    frame.set(&a.name, Binding { value: v, reference: None });
                }
                while self.eval(cond, &frame)?.truthy() {
                    self.tick(*pos)?;
                    self.element(body, &frame, out)?;
                    let next = Frame::child(env);
                    for (n, b) in frame.vars.borrow().iter() {
                        next.set(n, b.clone());
                    }
                    for a in update {
                        let v = self.eval(&a.value, &next)?;
                        next.set(&a.name, Binding { value: v, reference: None });
                    }
                    frame = next;
                }
            }
        }
        Ok(())
    }

    /// Runs `body` once per combination of the loop variables (nested in
    /// order), each in its own frame.
    pub fn for_each(
        &mut self,
        assigns: &[Assign],
        env: &Env,
        pos: Pos,
        body: &mut dyn FnMut(&mut Self, &Env) -> EResult<()>,
    ) -> EResult<()> {
        let Some((first, rest)) = assigns.split_first() else {
            return body(self, env);
        };
        let frame_env = Frame::child(env);
        let seq = self.eval(&first.value, env)?;
        let mut run = |ev: &mut Self, v: Value| -> EResult<()> {
            ev.tick(pos)?;
            let frame = Frame::child(&frame_env);
            frame.set(&first.name, Binding { value: v, reference: None });
            ev.for_each(rest, &frame, pos, body)
        };
        match seq {
            Value::Vec(items) => {
                for v in items.iter() {
                    run(self, v.clone())?;
                }
            }
            Value::Range(r) => match r.count() {
                Ok(n) => {
                    for i in 0..n {
                        run(self, Value::Num(r.at(i)))?;
                    }
                }
                Err(why) => self.warn(first.pos, format!("for skips this range: {why}")),
            },
            Value::Str(s) => {
                for c in s.chars() {
                    run(self, Value::Str(c.to_string().into()))?;
                }
            }
            Value::Object(o) => {
                for k in o.keys() {
                    run(self, Value::Str(k.clone()))?;
                }
            }
            Value::Undef => {}
            other => run(self, other)?,
        }
        Ok(())
    }

    pub fn index(&mut self, a: &Value, i: &Value, pos: Pos) -> Value {
        if let (Value::Object(o), Value::Str(k)) = (a, i) {
            return o.get(k);
        }
        let Value::Num(k) = i else {
            if !matches!(i, Value::Undef) {
                self.warn(pos, format!("a {} cannot be indexed by a {}", a.type_name(), i.type_name()));
            }
            return Value::Undef;
        };
        if k.is_nan() || *k < 0.0 {
            return Value::Undef;
        }
        let k = k.floor() as usize;
        match a {
            Value::Vec(v) => v.get(k).cloned().unwrap_or(Value::Undef),
            Value::Str(s) => s.chars().nth(k).map(|c| Value::Str(c.to_string().into())).unwrap_or(Value::Undef),
            Value::Range(r) => match k {
                0 => Value::Num(r.begin),
                1 => Value::Num(r.step),
                2 => Value::Num(r.end),
                _ => Value::Undef,
            },
            _ => Value::Undef,
        }
    }

    pub fn echo_text(&mut self, args: &[Arg], env: &Env) -> EResult<String> {
        let mut parts = Vec::with_capacity(args.len());
        for a in args {
            let v = self.eval(&a.value, env)?;
            parts.push(match &a.name {
                Some(n) => format!("{n} = {}", v.echo_text()),
                None => v.echo_text(),
            });
        }
        Ok(parts.join(", "))
    }

    pub fn assert(&mut self, args: &[Arg], env: &Env, pos: Pos) -> EResult<()> {
        let cond = args.iter().find(|a| a.name.as_deref() == Some("condition")).or_else(|| args.iter().find(|a| a.name.is_none()));
        let Some(cond) = cond else {
            return Err(self.error(OpenScadErrorKind::Assert, pos, "assert has no condition"));
        };
        if self.eval(&cond.value, env)?.truthy() {
            return Ok(());
        }
        let message = args
            .iter()
            .find(|a| a.name.as_deref() == Some("message"))
            .or_else(|| args.iter().filter(|a| a.name.is_none()).nth(1));
        let text = expr_text(&cond.value);
        let message = match message {
            Some(m) => format!("assert({text}) is false: {}", self.eval(&m.value, env)?.echo_text()),
            None => format!("assert({text}) is false"),
        };
        Err(self.error(OpenScadErrorKind::Assert, pos, format!("{message}; the program is not imported, though OpenSCAD would still export what came before this")))
    }

    fn parent_module(&self, args: &[(Option<String>, Value)]) -> Value {
        let n = args.first().and_then(|(_, v)| v.num()).unwrap_or(1.0);
        if n < 0.0 {
            return Value::Undef;
        }
        let depth = self.module_stack.len();
        let n = n as usize;
        if n >= depth {
            return Value::Undef;
        }
        Value::str(&self.module_stack[depth - 1 - n].name)
    }

    // ---- statements -----------------------------------------------------

    pub fn provenance(&self, call: &str, pos: Pos) -> Provenance {
        Provenance { call: call.to_string(), modules: self.module_stack.clone(), file: pos.file, line: pos.line }
    }

    pub fn group(&self, children: Vec<CsgNode>, call: &str, pos: Pos) -> CsgNode {
        CsgNode { kind: CsgKind::Group, children, origin: self.provenance(call, pos), highlight: false }
    }

    /// Applies the modifiers to a finished node: `%` drops it from the
    /// result, `!` makes it the whole result, `#` marks it.
    pub fn finish(&mut self, mut node: CsgNode, m: Modifiers) -> EResult<Option<CsgNode>> {
        self.nodes += 1;
        if self.nodes > self.limits.nodes {
            return Err(self.error(
                OpenScadErrorKind::Limit { name: "nodes".into() },
                Pos { file: node.origin.file, line: node.origin.line },
                "the CSG tree grows too large",
            ));
        }
        node.highlight |= m.highlight;
        if m.background {
            return Ok(None);
        }
        if m.root && self.root_override.is_none() {
            self.root_override = Some(node.clone());
        }
        Ok(Some(node))
    }

    fn instantiate(&mut self, inst: &Instance, env: &Env) -> EResult<Option<CsgNode>> {
        if inst.modifiers.disable {
            return Ok(None);
        }
        let pos = inst.pos;
        self.check_stack(pos, "instances nest too deeply")?;
        let node = match inst.name.as_str() {
            "for" | "intersection_for" => {
                // A sequence without a name is gone through too, naming nothing.
                let assigns: Vec<Assign> =
                    inst.args.iter().map(|a| Assign { name: a.name.clone().unwrap_or_default(), value: a.value.clone(), pos }).collect();
                let mut children = Vec::new();
                let stmts = inst.children.clone();
                // A `for` with no argument runs its body no times.
                if !assigns.is_empty() {
                    self.for_each(&assigns, env, pos, &mut |ev, frame| {
                        let inner = Frame::child(frame);
                        let nodes = ev.eval_scope(&stmts, &inner, None)?;
                        children.push(ev.group(nodes, "for", pos));
                        Ok(())
                    })?;
                }
                if inst.name == "intersection_for" {
                    CsgNode { kind: CsgKind::Intersection, children, origin: self.provenance("intersection_for", pos), highlight: false }
                } else {
                    let flat = children.into_iter().flat_map(|g| g.children).collect();
                    self.group(flat, "for", pos)
                }
            }
            "let" => {
                let inner = Frame::child(env);
                for a in &inst.args {
                    if let Some(n) = &a.name {
                        let v = self.eval_plain(&a.value, &inner)?;
                        let reference = self.plain_reference(&a.value, &inner);
                        inner.set(n, Binding { value: v, reference });
                    }
                }
                let children = self.eval_scope(&inst.children, &inner, None)?;
                self.group(children, "let", pos)
            }
            "echo" => {
                let text = self.echo_text(&inst.args, env)?;
                self.diag.echo(pos.file, pos.line, text);
                let inner = Frame::child(env);
                let children = self.eval_scope(&inst.children, &inner, None)?;
                // An echo that makes nothing adds no node: it is no operand
                // of a difference or an intersection (OpenSCAD's results).
                if children.is_empty() {
                    return Ok(None);
                }
                self.group(children, "echo", pos)
            }
            "assert" => {
                self.assert(&inst.args, env, pos)?;
                let inner = Frame::child(env);
                let children = self.eval_scope(&inst.children, &inner, None)?;
                // As for echo: an assert that makes nothing adds no node.
                if children.is_empty() {
                    return Ok(None);
                }
                self.group(children, "assert", pos)
            }
            "children" => {
                let values = self.eval_args(&inst.args, env)?;
                self.children(&values, env, pos)?
            }
            name => {
                if let Some((def, def_env)) = self.find_module(name, env) {
                    self.call_module(&def, def_env, inst, env)?
                } else {
                    match modules::instantiate(self, inst, env)? {
                        Some(n) => n,
                        None => {
                            self.warn(pos, format!("no module named {name}; the call adds nothing"));
                            return Ok(None);
                        }
                    }
                }
            }
        };
        self.finish(node, inst.modifiers)
    }

    fn call_module(&mut self, def: &Rc<ModuleDef>, def_env: Env, inst: &Instance, env: &Env) -> EResult<CsgNode> {
        let pos = inst.pos;
        self.check_stack(pos, &format!("module {} nests too deeply", def.name))?;
        let values = self.eval_module_args(&inst.args, env)?;
        let frame = Rc::new(Frame {
            vars: RefCell::new(Vec::new()),
            functions: RefCell::new(HashMap::new()),
            modules: RefCell::new(HashMap::new()),
            parent: Some(def_env),
            caller: Some(env.clone()),
            children: Some(ChildrenCtx { stmts: inst.children.clone(), env: env.clone() }),
            libraries: RefCell::new(Vec::new()),
            top: false,
        });
        self.bind_params(&def.params, &values, &frame, pos, true)?;
        // A parameter given as a plain reference keeps it.
        let mut positional = 0usize;
        for a in &inst.args {
            let target = match &a.name {
                Some(n) => def.params.iter().find(|p| &p.name == n).map(|p| p.name.clone()),
                None => {
                    let t = def.params.get(positional).map(|p| p.name.clone());
                    positional += 1;
                    t
                }
            };
            if let (Some(t), Some(r)) = (target, self.plain_reference(&a.value, env)) {
                if let Some(mut b) = frame.get_local(&t) {
                    b.reference = Some(r);
                    frame.set(&t, b);
                }
            }
        }
        let count = count_instances(&inst.children);
        frame.set("$children", Binding { value: Value::Num(count as f64), reference: None });
        self.module_stack.push(ModuleCall { name: def.name.clone(), file: pos.file, line: pos.line });
        frame.set("$parent_modules", Binding { value: Value::Num(self.module_stack.len() as f64), reference: None });
        let result = self.eval_scope(&def.body, &frame, None);
        let popped = self.module_stack.pop();
        let children = result?;
        debug_assert!(popped.is_some());
        Ok(self.group(children, &def.name, pos))
    }

    fn children(&mut self, values: &[(Option<String>, Value)], env: &Env, pos: Pos) -> EResult<CsgNode> {
        // The nearest enclosing module frame along the lexical chain.
        let mut f = Some(env.clone());
        let mut module_frame = None;
        while let Some(frame) = f {
            if frame.children.is_some() {
                module_frame = Some(frame);
                break;
            }
            f = frame.parent.clone();
        }
        let Some(module_frame) = module_frame else {
            return Ok(self.group(Vec::new(), "children", pos));
        };
        let ctx = module_frame.children.as_ref().expect("checked");
        let stmts = ctx.stmts.clone();
        let site = ctx.env.clone();
        let count = count_instances(&stmts);
        // One argument, `index`; of several named ones the last counts.
        let index = values.iter().rfind(|(n, _)| n.as_deref() == Some("index")).or_else(|| values.iter().find(|(n, _)| n.is_none()));
        let selected: Vec<usize> = match index.map(|(_, v)| v) {
            None => (0..count).collect(),
            Some(Value::Num(k)) => {
                let k = *k;
                if k < 0.0 || k >= count as f64 || k.is_nan() {
                    self.warn(pos, format!("children({}) is past the last of {count} children", value::format_number(k)));
                    Vec::new()
                } else {
                    vec![k as usize]
                }
            }
            Some(Value::Vec(items)) => items
                .iter()
                .filter_map(|v| v.num())
                .filter(|&k| k >= 0.0 && k < count as f64)
                .map(|k| k as usize)
                .collect(),
            Some(Value::Range(r)) => {
                let n = r.count().unwrap_or(0);
                if n >= CHILDREN_RANGE_LIMIT {
                    self.warn(pos, format!("children() selects nothing from a range of {n} indices (the limit is {CHILDREN_RANGE_LIMIT})"));
                    Vec::new()
                } else {
                    (0..n).map(|i| r.at(i)).filter(|&k| k >= 0.0 && k < count as f64).map(|k| k as usize).collect()
                }
            }
            Some(other) => {
                self.warn(pos, format!("children() takes a number, vector or range, not a {}", other.type_name()));
                Vec::new()
            }
        };
        // The children run where they were written, seeing this module's `$` values.
        let frame = Frame::new(Some(site), Some(env.clone()));
        let saved = std::mem::take(&mut self.module_stack);
        self.module_stack = saved[..saved.len().saturating_sub(1)].to_vec();
        let result = self.eval_children(&stmts, &frame, &selected);
        self.module_stack = saved;
        let nodes = result?;
        Ok(self.group(nodes, "children", pos))
    }

    /// Evaluates the scope of a module's children, keeping only the selected
    /// instantiations (in the order asked).
    fn eval_children(&mut self, stmts: &[Stmt], env: &Env, selected: &[usize]) -> EResult<Vec<CsgNode>> {
        let mut flat = Vec::new();
        self.flatten(stmts, &mut flat)?;
        let mut owned = Vec::new();
        let mut here = Vec::new();
        let mut order = Vec::new();
        self.expand(&flat, &mut owned, &mut here, &mut order)?;
        let all: Vec<&Stmt> = order
            .iter()
            .map(|&(src, i)| if src == 0 { here[i] } else { stmt_at(&owned[src - 1], i) })
            .collect();
        let defs: Vec<&Stmt> = all.iter().copied().filter(|s| !is_instance(s)).collect();
        let instances: Vec<&Stmt> = all.iter().copied().filter(|s| is_instance(s)).collect();
        let mut out = self.eval_flat(&defs, env, None)?;
        for &k in selected {
            if let Some(s) = instances.get(k) {
                out.extend(self.eval_flat(&[*s], env, None)?);
            }
        }
        Ok(out)
    }

}

fn is_instance(s: &Stmt) -> bool {
    matches!(s, Stmt::Instance(_) | Stmt::If { .. })
}

fn count_instances(stmts: &[Stmt]) -> usize {
    stmts
        .iter()
        .map(|s| match s {
            Stmt::Block(inner) => count_instances(inner),
            s if is_instance(s) => 1,
            _ => 0,
        })
        .sum()
}

fn top_of(env: &Env) -> Env {
    let mut f = env.clone();
    loop {
        if f.top {
            return f;
        }
        match f.parent.clone() {
            Some(p) => f = p,
            None => return f,
        }
    }
}

/// Whether a definition is plain arithmetic over numbers and variables (what
/// a document expression can hold).
fn is_arithmetic(e: &Expr) -> bool {
    match e {
        Expr::Num(_) | Expr::Var(..) => true,
        Expr::Unary(UnOp::Neg | UnOp::Plus, a, _) => is_arithmetic(a),
        Expr::Binary(BinOp::Add | BinOp::Sub | BinOp::Mul | BinOp::Div | BinOp::Mod, a, b, _) => {
            is_arithmetic(a) && is_arithmetic(b)
        }
        _ => false,
    }
}

/// The function a value holds, and the object it was read from.
fn callable(v: Value) -> Option<(Rc<Closure>, Option<Rc<Object>>)> {
    match v {
        Value::Function(c) => Some((c, None)),
        Value::Method(c, o) => Some((c, Some(o))),
        _ => None,
    }
}

pub fn member(a: &Value, m: &str) -> Value {
    if let Value::Vec(v) = a {
        // Swizzles: up to four of `xyzw`, or of `rgba`, not mixed.
        let set = |c: char| "xyzw".find(c).or_else(|| "rgba".find(c));
        let xyzw = m.chars().all(|c| "xyzw".contains(c));
        let rgba = m.chars().all(|c| "rgba".contains(c));
        if (xyzw || rgba) && (1..=4).contains(&m.len()) {
            let picked: Option<Vec<Value>> = m.chars().map(|c| set(c).and_then(|i| v.get(i).cloned())).collect();
            return match picked {
                Some(p) if p.len() == 1 => p.into_iter().next().unwrap(),
                Some(p) => Value::vec(p),
                None => Value::Undef,
            };
        }
        return Value::Undef;
    }
    match (a, m) {
        (Value::Object(o), key) => o.get(key),
        (Value::Range(r), "begin") => Value::Num(r.begin),
        (Value::Range(r), "step") => Value::Num(r.step),
        (Value::Range(r), "end") => Value::Num(r.end),
        _ => Value::Undef,
    }
}

fn element_pos(e: &Element) -> Pos {
    match e {
        Element::Expr(_) => Pos { file: 0, line: 0 },
        Element::For(_, _, p) | Element::ForC(_, _, _, _, p) | Element::If(_, _, _, p) | Element::Let(_, _, p) | Element::Each(_, p) => *p,
    }
}

enum FlatStmt<'s> {
    Here(&'s Stmt),
    Included(String, Rc<Vec<Stmt>>),
}

enum IncludedItem {
    Stmt(usize),
    Include(String, Pos),
}

/// The top-level items of an included file: its statements (blocks are
/// kept whole, as statements) and its own includes, in order.
fn collect_included(stmts: &[Stmt], out: &mut Vec<IncludedItem>) {
    for (i, s) in stmts.iter().enumerate() {
        match s {
            Stmt::Include(path, pos) => out.push(IncludedItem::Include(path.clone(), *pos)),
            _ => out.push(IncludedItem::Stmt(i)),
        }
    }
}

fn stmt_at(stmts: &Rc<Vec<Stmt>>, i: usize) -> &Stmt {
    &stmts[i]
}

/// Why `text()` has no font.
pub enum FontMissing {
    /// The font name cannot be read (the text makes nothing, as in OpenSCAD).
    Unreadable,
    /// No font is named that is present, and the host has no fallback.
    None,
}

/// OpenSCAD's font name `"Family:style=Style"` as family and style,
/// Liberation Sans Regular for what it leaves out. Other properties after the
/// family are ignored, but a `charset` must be a list of hexadecimal code
/// points or ranges, else the name cannot be read (`None`), as in OpenSCAD.
fn font_spec(spec: &str) -> Option<(String, String)> {
    let mut parts = spec.split(':');
    let family = parts.next().map(str::trim).filter(|f| !f.is_empty()).unwrap_or("Liberation Sans").to_string();
    let mut style = "Regular".to_string();
    for part in parts {
        let part = part.trim();
        if let Some(s) = part.strip_prefix("style=").map(str::trim).filter(|s| !s.is_empty()) {
            style = s.to_string();
        } else if let Some(set) = part.strip_prefix("charset=") {
            let hex = |s: &str| !s.is_empty() && s.chars().all(|c| c.is_ascii_hexdigit());
            if !set.split([',', ' ']).filter(|s| !s.is_empty()).all(|item| item.split('-').all(hex)) {
                return None;
            }
        }
    }
    Some((family, style))
}
