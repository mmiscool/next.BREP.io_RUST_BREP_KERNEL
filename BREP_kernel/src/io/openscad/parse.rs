//! Recursive-descent parser: statements, then expressions by precedence
//! (loosest first): `?:`, `||`, `&&`, `== !=`, `< <= > >=`, `|`, `&`,
//! `<< >>`, `+ -`, `* / %`, unary `! - + ~`, `^` (right-associative, its
//! right operand a unary expression), then calls, indexing and members.

use std::rc::Rc;

use super::ast::*;
use super::lex::{Tok, Token};
use super::StackBudget;

pub struct Parser<'a> {
    toks: &'a [Token],
    at: usize,
    file: u32,
    /// How deep the tree being built is here, bounded by `max_depth`.
    depth: usize,
    max_depth: usize,
    stack: StackBudget,
}

/// A parse failure: its line, its message and whether it is the nesting
/// limit rather than a syntax error.
pub type ParseError = (u32, String, bool);
type PResult<T> = Result<T, ParseError>;

pub fn parse_program(toks: &[Token], file: u32, max_depth: usize, stack: StackBudget) -> PResult<Vec<Stmt>> {
    let mut p = Parser { toks, at: 0, file, depth: 0, max_depth, stack };
    let mut out = Vec::new();
    while p.peek() != &Tok::Eof {
        if let Some(stmt) = p.statement()? {
            out.push(stmt);
        }
    }
    Ok(out)
}

impl<'a> Parser<'a> {
    fn peek(&self) -> &Tok {
        &self.toks[self.at].tok
    }

    fn peek_at(&self, k: usize) -> &Tok {
        &self.toks[(self.at + k).min(self.toks.len() - 1)].tok
    }

    fn line(&self) -> u32 {
        self.toks[self.at].line
    }

    fn pos(&self) -> Pos {
        Pos { file: self.file, line: self.line() }
    }

    fn bump(&mut self) -> Tok {
        let t = self.toks[self.at].tok.clone();
        if self.at + 1 < self.toks.len() {
            self.at += 1;
        }
        t
    }

    fn is_sym(&self, s: &str) -> bool {
        matches!(self.peek(), Tok::Sym(x) if *x == s)
    }

    fn eat_sym(&mut self, s: &str) -> bool {
        if self.is_sym(s) {
            self.bump();
            true
        } else {
            false
        }
    }

    fn expect_sym(&mut self, s: &str) -> PResult<()> {
        if self.eat_sym(s) {
            Ok(())
        } else {
            Err(self.error(&format!("expected '{s}'")))
        }
    }

    fn error(&self, what: &str) -> ParseError {
        (self.line(), format!("syntax error: {what}, found {}", describe(self.peek())), false)
    }

    fn ident(&mut self) -> PResult<String> {
        match self.bump() {
            Tok::Ident(s) => Ok(s),
            _ => {
                self.at -= 1;
                Err(self.error("expected a name"))
            }
        }
    }

    /// One level deeper in the tree: refused past the nesting limit, or
    /// sooner when the stack budget runs out first.
    fn deeper(&mut self) -> PResult<()> {
        self.depth += 1;
        if self.depth > self.max_depth || self.stack.exceeded() {
            self.depth -= 1;
            return Err((self.line(), format!("the program nests more than {} levels deep", self.max_depth), true));
        }
        Ok(())
    }

    fn statement(&mut self) -> PResult<Option<Stmt>> {
        self.deeper()?;
        let result = self.statement_here();
        self.depth -= 1;
        result
    }

    fn statement_here(&mut self) -> PResult<Option<Stmt>> {
        let pos = self.pos();
        match self.peek().clone() {
            Tok::Sym(";") => {
                self.bump();
                Ok(None)
            }
            Tok::Sym("{") => {
                self.bump();
                let body = self.block_rest()?;
                Ok(Some(Stmt::Block(body)))
            }
            Tok::Include(path) => {
                self.bump();
                Ok(Some(Stmt::Include(path, pos)))
            }
            Tok::Use(path) => {
                self.bump();
                Ok(Some(Stmt::Use(path, pos)))
            }
            Tok::Module => {
                self.bump();
                let name = self.ident()?;
                self.expect_sym("(")?;
                let params = self.params()?;
                let body = self.child_statements()?;
                Ok(Some(Stmt::Module(Rc::new(ModuleDef { name, params, body }))))
            }
            Tok::Function => {
                self.bump();
                let name = self.ident()?;
                self.expect_sym("(")?;
                let params = self.params()?;
                self.expect_sym("=")?;
                let body = self.expr()?;
                self.expect_sym(";")?;
                let literal = Rc::new(FunctionLiteral { params, body });
                Ok(Some(Stmt::Function(Rc::new(FunctionDef { name, literal }))))
            }
            Tok::Ident(name) if matches!(self.peek_at(1), Tok::Sym("=")) => {
                self.bump();
                self.bump();
                let value = self.expr()?;
                self.expect_sym(";")?;
                Ok(Some(Stmt::Assign(Assign { name, value, pos })))
            }
            _ => self.instance(Modifiers::default()).map(Some),
        }
    }

    /// After `{`: statements up to the matching `}`.
    fn block_rest(&mut self) -> PResult<Vec<Stmt>> {
        let mut body = Vec::new();
        while !self.eat_sym("}") {
            if self.peek() == &Tok::Eof {
                return Err(self.error("expected '}'"));
            }
            if let Some(stmt) = self.statement()? {
                body.push(stmt);
            }
        }
        Ok(body)
    }

    /// A module body or an instantiation's children: `;`, a block, or one statement.
    fn child_statements(&mut self) -> PResult<Vec<Stmt>> {
        if self.eat_sym(";") {
            return Ok(Vec::new());
        }
        if self.eat_sym("{") {
            return self.block_rest();
        }
        Ok(self.statement()?.into_iter().collect())
    }

    /// Children of an instantiation: `;`, a block, or one instantiation.
    fn instance_children(&mut self) -> PResult<Vec<Stmt>> {
        if self.eat_sym(";") {
            return Ok(Vec::new());
        }
        if self.eat_sym("{") {
            return self.block_rest();
        }
        Ok(vec![self.instance(Modifiers::default())?])
    }

    fn instance(&mut self, mut modifiers: Modifiers) -> PResult<Stmt> {
        loop {
            if self.eat_sym("!") {
                modifiers.root = true;
            } else if self.eat_sym("#") {
                modifiers.highlight = true;
            } else if self.eat_sym("%") {
                modifiers.background = true;
            } else if self.eat_sym("*") {
                modifiers.disable = true;
            } else {
                break;
            }
        }
        let pos = self.pos();
        if self.peek() == &Tok::If {
            self.bump();
            self.expect_sym("(")?;
            let cond = self.expr()?;
            self.expect_sym(")")?;
            let then = Rc::new(self.instance_children()?);
            let otherwise = if self.peek() == &Tok::Else {
                self.bump();
                Some(Rc::new(self.instance_children()?))
            } else {
                None
            };
            return Ok(Stmt::If { cond, then, otherwise, modifiers, pos });
        }
        let name = match self.bump() {
            Tok::Ident(s) => s,
            Tok::For => "for".into(),
            Tok::Let => "let".into(),
            Tok::Each => "each".into(),
            _ => {
                self.at -= 1;
                return Err(self.error("expected a statement"));
            }
        };
        self.expect_sym("(")?;
        let args = self.args()?;
        let children = Rc::new(self.instance_children()?);
        Ok(Stmt::Instance(Instance { name, args, children, modifiers, pos }))
    }

    /// After `(`: parameter list up to `)`.
    fn params(&mut self) -> PResult<Vec<Param>> {
        let mut out = Vec::new();
        loop {
            if self.eat_sym(")") {
                return Ok(out);
            }
            let name = self.ident()?;
            let default = if self.eat_sym("=") { Some(self.expr()?) } else { None };
            out.push(Param { name, default });
            if !self.eat_sym(",") {
                self.expect_sym(")")?;
                return Ok(out);
            }
        }
    }

    /// After `(`: argument list up to `)`.
    fn args(&mut self) -> PResult<Vec<Arg>> {
        let mut out = Vec::new();
        loop {
            if self.eat_sym(")") {
                return Ok(out);
            }
            if self.eat_sym(",") {
                continue;
            }
            let name = match (self.peek(), self.peek_at(1)) {
                (Tok::Ident(n), Tok::Sym("=")) => {
                    let n = n.clone();
                    self.bump();
                    self.bump();
                    Some(n)
                }
                _ => None,
            };
            let value = self.expr()?;
            out.push(Arg { name, value });
            if !self.eat_sym(",") {
                self.expect_sym(")")?;
                return Ok(out);
            }
        }
    }

    /// After `(`: `name = value` list up to `)` (let, for).
    fn assignments(&mut self) -> PResult<Vec<Assign>> {
        let mut out = Vec::new();
        loop {
            if self.eat_sym(")") {
                return Ok(out);
            }
            if self.eat_sym(",") {
                continue;
            }
            let pos = self.pos();
            let name = self.ident()?;
            let value = if self.eat_sym("=") { self.expr()? } else { Expr::Undef };
            out.push(Assign { name, value, pos });
            if !self.eat_sym(",") {
                self.expect_sym(")")?;
                return Ok(out);
            }
        }
    }

    /// Assignments of a C-style for clause, ended by `;` or `)`.
    fn clause_assignments(&mut self, end: &str) -> PResult<Vec<Assign>> {
        let mut out = Vec::new();
        loop {
            if self.eat_sym(end) {
                return Ok(out);
            }
            let pos = self.pos();
            let name = self.ident()?;
            self.expect_sym("=")?;
            let value = self.expr()?;
            out.push(Assign { name, value, pos });
            if !self.eat_sym(",") {
                self.expect_sym(end)?;
                return Ok(out);
            }
        }
    }

    pub fn expr(&mut self) -> PResult<Expr> {
        self.deeper()?;
        let result = self.expr_here();
        self.depth -= 1;
        result
    }

    fn expr_here(&mut self) -> PResult<Expr> {
        let pos = self.pos();
        match self.peek() {
            Tok::Function if matches!(self.peek_at(1), Tok::Sym("(")) => {
                self.bump();
                self.bump();
                let params = self.params()?;
                let body = self.expr()?;
                return Ok(Expr::Function(Rc::new(FunctionLiteral { params, body })));
            }
            Tok::Let => {
                self.bump();
                self.expect_sym("(")?;
                let assigns = self.assignments()?;
                let body = self.expr()?;
                return Ok(Expr::Let(assigns, Box::new(body), pos));
            }
            Tok::Ident(n) if (n == "echo" || n == "assert") && matches!(self.peek_at(1), Tok::Sym("(")) => {
                let is_echo = n == "echo";
                self.bump();
                self.bump();
                let args = self.args()?;
                let body = if self.starts_expr() { Some(Box::new(self.expr()?)) } else { None };
                return Ok(if is_echo { Expr::Echo(args, body, pos) } else { Expr::Assert(args, body, pos) });
            }
            _ => {}
        }
        let cond = self.binary(0)?;
        if self.eat_sym("?") {
            let a = self.expr()?;
            self.expect_sym(":")?;
            let b = self.expr()?;
            return Ok(Expr::Ternary(Box::new(cond), Box::new(a), Box::new(b)));
        }
        Ok(cond)
    }

    fn starts_expr(&self) -> bool {
        match self.peek() {
            Tok::Num(_) | Tok::Str(_) | Tok::Ident(_) | Tok::True | Tok::False | Tok::Undef | Tok::Let | Tok::Function => true,
            Tok::Sym(s) => matches!(*s, "(" | "[" | "-" | "+" | "!" | "~"),
            _ => false,
        }
    }

    fn binary(&mut self, level: usize) -> PResult<Expr> {
        const LEVELS: [&[(&str, BinOp)]; 9] = [
            &[("||", BinOp::Or)],
            &[("&&", BinOp::And)],
            &[("==", BinOp::Eq), ("!=", BinOp::Ne)],
            &[("<=", BinOp::Le), (">=", BinOp::Ge), ("<", BinOp::Lt), (">", BinOp::Gt)],
            &[("|", BinOp::BitOr)],
            &[("&", BinOp::BitAnd)],
            &[("<<", BinOp::Shl), (">>", BinOp::Shr)],
            &[("+", BinOp::Add), ("-", BinOp::Sub)],
            &[("*", BinOp::Mul), ("/", BinOp::Div), ("%", BinOp::Mod)],
        ];
        if level == LEVELS.len() {
            return self.unary();
        }
        let mut left = self.binary(level + 1)?;
        // Each operator of a chain puts the chain one level deeper.
        let start = self.depth;
        let result = 'outer: loop {
            for (sym, op) in LEVELS[level] {
                if self.is_sym(sym) {
                    let pos = self.pos();
                    self.bump();
                    if let Err(e) = self.deeper() {
                        break 'outer Err(e);
                    }
                    let right = match self.binary(level + 1) {
                        Ok(r) => r,
                        Err(e) => break 'outer Err(e),
                    };
                    left = Expr::Binary(*op, Box::new(left), Box::new(right), pos);
                    continue 'outer;
                }
            }
            break Ok(left);
        };
        self.depth = start;
        result
    }

    fn unary(&mut self) -> PResult<Expr> {
        let pos = self.pos();
        let op = match self.peek() {
            Tok::Sym("-") => UnOp::Neg,
            Tok::Sym("+") => UnOp::Plus,
            Tok::Sym("!") => UnOp::Not,
            Tok::Sym("~") => UnOp::BitNot,
            _ => return self.power(),
        };
        self.bump();
        self.deeper()?;
        let operand = self.unary();
        self.depth -= 1;
        Ok(Expr::Unary(op, Box::new(operand?), pos))
    }

    fn power(&mut self) -> PResult<Expr> {
        let base = self.postfix()?;
        if self.is_sym("^") {
            let pos = self.pos();
            self.bump();
            let exponent = self.unary()?;
            return Ok(Expr::Binary(BinOp::Pow, Box::new(base), Box::new(exponent), pos));
        }
        Ok(base)
    }

    fn postfix(&mut self) -> PResult<Expr> {
        let start = self.depth;
        let result = self.postfix_chain();
        self.depth = start;
        result
    }

    /// Calls, indexing and members after a primary; each one a level deeper.
    fn postfix_chain(&mut self) -> PResult<Expr> {
        let mut e = self.primary()?;
        loop {
            let pos = self.pos();
            if self.is_sym("(") || self.is_sym("[") || self.is_sym(".") {
                self.deeper()?;
            }
            if self.eat_sym("(") {
                let args = self.args()?;
                e = Expr::Call(Box::new(e), args, pos);
            } else if self.eat_sym("[") {
                let index = self.expr()?;
                self.expect_sym("]")?;
                e = Expr::Index(Box::new(e), Box::new(index), pos);
            } else if self.eat_sym(".") {
                let name = self.ident()?;
                e = Expr::Member(Box::new(e), name);
            } else {
                return Ok(e);
            }
        }
    }

    fn primary(&mut self) -> PResult<Expr> {
        let pos = self.pos();
        match self.bump() {
            Tok::Num(v) => Ok(Expr::Num(v)),
            Tok::Str(s) => Ok(Expr::Str(s.into())),
            Tok::True => Ok(Expr::Bool(true)),
            Tok::False => Ok(Expr::Bool(false)),
            Tok::Undef => Ok(Expr::Undef),
            Tok::Ident(name) => Ok(Expr::Var(name, pos)),
            Tok::Sym("(") => {
                let e = self.expr()?;
                self.expect_sym(")")?;
                Ok(e)
            }
            Tok::Sym("[") => self.vector_rest(pos),
            Tok::Let | Tok::Function => {
                self.at -= 1;
                self.expr()
            }
            _ => {
                self.at -= 1;
                Err(self.error("expected an expression"))
            }
        }
    }

    /// After `[`: a range, or a vector of elements.
    fn vector_rest(&mut self, pos: Pos) -> PResult<Expr> {
        if self.eat_sym("]") {
            return Ok(Expr::Vector(Vec::new()));
        }
        let first = self.element()?;
        if let Element::Expr(begin) = &first {
            if self.eat_sym(":") {
                let second = self.expr()?;
                if self.eat_sym(":") {
                    let end = self.expr()?;
                    self.expect_sym("]")?;
                    return Ok(Expr::Range(Box::new(begin.clone()), Some(Box::new(second)), Box::new(end), pos));
                }
                self.expect_sym("]")?;
                return Ok(Expr::Range(Box::new(begin.clone()), None, Box::new(second), pos));
            }
        }
        let mut items = vec![first];
        loop {
            if self.eat_sym("]") {
                return Ok(Expr::Vector(items));
            }
            self.expect_sym(",")?;
            if self.eat_sym("]") {
                return Ok(Expr::Vector(items));
            }
            items.push(self.element()?);
        }
    }

    fn is_generator_start(&self) -> bool {
        match self.peek() {
            Tok::For | Tok::Each | Tok::If => true,
            Tok::Let => true,
            _ => false,
        }
    }

    fn element(&mut self) -> PResult<Element> {
        let pos = self.pos();
        match self.peek() {
            Tok::For => {
                self.bump();
                self.expect_sym("(")?;
                // C-style: `for (init; condition; update)`.
                let save = self.at;
                if let Ok(init) = self.clause_assignments(";") {
                    let cond = self.expr()?;
                    self.expect_sym(";")?;
                    let update = self.clause_assignments(")")?;
                    let body = self.element()?;
                    return Ok(Element::ForC(init, cond, update, Box::new(body), pos));
                }
                self.at = save;
                let assigns = self.assignments()?;
                let body = self.element()?;
                Ok(Element::For(assigns, Box::new(body), pos))
            }
            Tok::Each => {
                self.bump();
                let body = self.element()?;
                Ok(Element::Each(Box::new(body), pos))
            }
            Tok::If => {
                self.bump();
                self.expect_sym("(")?;
                let cond = self.expr()?;
                self.expect_sym(")")?;
                let then = self.element()?;
                let otherwise = if self.peek() == &Tok::Else {
                    self.bump();
                    Some(Box::new(self.element()?))
                } else {
                    None
                };
                Ok(Element::If(cond, Box::new(then), otherwise, pos))
            }
            Tok::Let => {
                self.bump();
                self.expect_sym("(")?;
                let assigns = self.assignments()?;
                let body = self.element()?;
                Ok(Element::Let(assigns, Box::new(body), pos))
            }
            Tok::Sym("(") => {
                // A parenthesised generator: `( if (...) ... )`.
                let save = self.at;
                self.bump();
                if self.is_generator_start() {
                    let inner = self.element()?;
                    if self.eat_sym(")") {
                        return Ok(inner);
                    }
                }
                self.at = save;
                Ok(Element::Expr(self.expr()?))
            }
            _ => Ok(Element::Expr(self.expr()?)),
        }
    }
}

fn describe(tok: &Tok) -> String {
    match tok {
        Tok::Num(v) => format!("number {v}"),
        Tok::Str(_) => "a string".into(),
        Tok::Ident(s) => format!("'{s}'"),
        Tok::Sym(s) => format!("'{s}'"),
        Tok::Eof => "end of file".into(),
        other => format!("{other:?}").to_lowercase(),
    }
}
