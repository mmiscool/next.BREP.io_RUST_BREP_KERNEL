//! Syntax tree of an OpenSCAD program.

use std::rc::Rc;

/// Where a construct starts: the source file (an index into the evaluator's
/// file table) and its line.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pos {
    pub file: u32,
    pub line: u32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum BinOp {
    Or,
    And,
    Eq,
    Ne,
    Lt,
    Le,
    Gt,
    Ge,
    BitOr,
    BitAnd,
    Shl,
    Shr,
    Add,
    Sub,
    Mul,
    Div,
    Mod,
    Pow,
}

impl BinOp {
    pub fn symbol(self) -> &'static str {
        match self {
            BinOp::Or => "||",
            BinOp::And => "&&",
            BinOp::Eq => "==",
            BinOp::Ne => "!=",
            BinOp::Lt => "<",
            BinOp::Le => "<=",
            BinOp::Gt => ">",
            BinOp::Ge => ">=",
            BinOp::BitOr => "|",
            BinOp::BitAnd => "&",
            BinOp::Shl => "<<",
            BinOp::Shr => ">>",
            BinOp::Add => "+",
            BinOp::Sub => "-",
            BinOp::Mul => "*",
            BinOp::Div => "/",
            BinOp::Mod => "%",
            BinOp::Pow => "^",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum UnOp {
    Neg,
    Plus,
    Not,
    BitNot,
}

#[derive(Clone, Debug)]
pub struct Arg {
    pub name: Option<String>,
    pub value: Expr,
}

#[derive(Clone, Debug)]
pub struct Param {
    pub name: String,
    pub default: Option<Expr>,
}

#[derive(Clone, Debug)]
pub struct Assign {
    pub name: String,
    pub value: Expr,
    pub pos: Pos,
}

#[derive(Clone, Debug)]
pub enum Expr {
    Undef,
    Bool(bool),
    Num(f64),
    Str(Rc<str>),
    Var(String, Pos),
    Range(Box<Expr>, Option<Box<Expr>>, Box<Expr>, Pos),
    Vector(Vec<Element>),
    Index(Box<Expr>, Box<Expr>, Pos),
    Member(Box<Expr>, String),
    Call(Box<Expr>, Vec<Arg>, Pos),
    Unary(UnOp, Box<Expr>, Pos),
    Binary(BinOp, Box<Expr>, Box<Expr>, Pos),
    Ternary(Box<Expr>, Box<Expr>, Box<Expr>),
    Let(Vec<Assign>, Box<Expr>, Pos),
    Echo(Vec<Arg>, Option<Box<Expr>>, Pos),
    Assert(Vec<Arg>, Option<Box<Expr>>, Pos),
    Function(Rc<FunctionLiteral>),
}

/// A function value's code: its parameters and body.
#[derive(Debug)]
pub struct FunctionLiteral {
    pub params: Vec<Param>,
    pub body: Expr,
}

/// One element of a vector literal: a plain expression or a generator.
#[derive(Clone, Debug)]
pub enum Element {
    Expr(Expr),
    For(Vec<Assign>, Box<Element>, Pos),
    /// C-style `for (init; condition; update)`.
    ForC(Vec<Assign>, Expr, Vec<Assign>, Box<Element>, Pos),
    If(Expr, Box<Element>, Option<Box<Element>>, Pos),
    Let(Vec<Assign>, Box<Element>, Pos),
    Each(Box<Element>, Pos),
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Modifiers {
    pub root: bool,
    pub highlight: bool,
    pub background: bool,
    pub disable: bool,
}

#[derive(Debug)]
pub struct ModuleDef {
    pub name: String,
    pub params: Vec<Param>,
    pub body: Vec<Stmt>,
}

#[derive(Debug)]
pub struct FunctionDef {
    pub name: String,
    pub literal: Rc<FunctionLiteral>,
}

#[derive(Debug)]
pub struct Instance {
    pub name: String,
    pub args: Vec<Arg>,
    pub children: Rc<Vec<Stmt>>,
    pub modifiers: Modifiers,
    pub pos: Pos,
}

#[derive(Debug)]
pub enum Stmt {
    Assign(Assign),
    Module(Rc<ModuleDef>),
    Function(Rc<FunctionDef>),
    Instance(Instance),
    If { cond: Expr, then: Rc<Vec<Stmt>>, otherwise: Option<Rc<Vec<Stmt>>>, modifiers: Modifiers, pos: Pos },
    /// A bare `{ ... }`: not a scope of its own.
    Block(Vec<Stmt>),
    /// `include <path>`: the file's statements spliced in here.
    Include(String, Pos),
    /// `use <path>`: the file's modules and functions made visible.
    Use(String, Pos),
}
