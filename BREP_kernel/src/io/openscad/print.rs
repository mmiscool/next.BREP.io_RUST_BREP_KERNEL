//! Source text of an expression, as a function value prints.

use super::ast::*;
use super::value::{format_number, Value};

pub fn expr_text(e: &Expr) -> String {
    let mut s = String::new();
    write_expr(e, &mut s);
    s
}

fn write_args(args: &[Arg], out: &mut String) {
    for (i, a) in args.iter().enumerate() {
        if i > 0 {
            out.push_str(", ");
        }
        if let Some(n) = &a.name {
            out.push_str(n);
            out.push_str(" = ");
        }
        write_expr(&a.value, out);
    }
}

fn write_assigns(assigns: &[Assign], out: &mut String) {
    for (i, a) in assigns.iter().enumerate() {
        if i > 0 {
            out.push_str(", ");
        }
        out.push_str(&a.name);
        out.push_str(" = ");
        write_expr(&a.value, out);
    }
}

fn write_expr(e: &Expr, out: &mut String) {
    match e {
        Expr::Undef => out.push_str("undef"),
        Expr::Bool(b) => out.push_str(if *b { "true" } else { "false" }),
        Expr::Num(v) => out.push_str(&format_number(*v)),
        Expr::Str(s) => out.push_str(&Value::Str(s.clone()).echo_text()),
        Expr::Var(n, _) => out.push_str(n),
        Expr::Range(b, s, e, _) => {
            out.push('[');
            write_expr(b, out);
            if let Some(s) = s {
                out.push_str(" : ");
                write_expr(s, out);
            }
            out.push_str(" : ");
            write_expr(e, out);
            out.push(']');
        }
        Expr::Vector(items) => {
            out.push('[');
            for (i, item) in items.iter().enumerate() {
                if i > 0 {
                    out.push_str(", ");
                }
                write_element(item, out);
            }
            out.push(']');
        }
        Expr::Index(a, i, _) => {
            write_expr(a, out);
            out.push('[');
            write_expr(i, out);
            out.push(']');
        }
        Expr::Member(a, m) => {
            write_expr(a, out);
            out.push('.');
            out.push_str(m);
        }
        Expr::Call(f, args, _) => {
            write_expr(f, out);
            out.push('(');
            write_args(args, out);
            out.push(')');
        }
        Expr::Unary(op, a, _) => {
            out.push_str(match op {
                UnOp::Neg => "-",
                UnOp::Plus => "+",
                UnOp::Not => "!",
                UnOp::BitNot => "~",
            });
            write_expr(a, out);
        }
        Expr::Binary(op, a, b, _) => {
            out.push('(');
            write_expr(a, out);
            out.push(' ');
            out.push_str(op.symbol());
            out.push(' ');
            write_expr(b, out);
            out.push(')');
        }
        Expr::Ternary(c, a, b) => {
            out.push('(');
            write_expr(c, out);
            out.push_str(" ? ");
            write_expr(a, out);
            out.push_str(" : ");
            write_expr(b, out);
            out.push(')');
        }
        Expr::Let(assigns, body, _) => {
            out.push_str("let(");
            write_assigns(assigns, out);
            out.push_str(") ");
            write_expr(body, out);
        }
        Expr::Echo(args, body, _) | Expr::Assert(args, body, _) => {
            out.push_str(if matches!(e, Expr::Echo(..)) { "echo(" } else { "assert(" });
            write_args(args, out);
            out.push(')');
            if let Some(b) = body {
                out.push(' ');
                write_expr(b, out);
            }
        }
        Expr::Function(f) => {
            out.push_str("function(");
            for (i, p) in f.params.iter().enumerate() {
                if i > 0 {
                    out.push_str(", ");
                }
                out.push_str(&p.name);
                if let Some(d) = &p.default {
                    out.push_str(" = ");
                    write_expr(d, out);
                }
            }
            out.push_str(") ");
            write_expr(&f.body, out);
        }
    }
}

fn write_element(e: &Element, out: &mut String) {
    match e {
        Element::Expr(x) => write_expr(x, out),
        Element::For(assigns, body, _) => {
            out.push_str("for(");
            write_assigns(assigns, out);
            out.push_str(") ");
            write_element(body, out);
        }
        Element::ForC(init, cond, update, body, _) => {
            out.push_str("for(");
            write_assigns(init, out);
            out.push_str("; ");
            write_expr(cond, out);
            out.push_str("; ");
            write_assigns(update, out);
            out.push_str(") ");
            write_element(body, out);
        }
        Element::If(c, a, b, _) => {
            out.push_str("if(");
            write_expr(c, out);
            out.push_str(") ");
            write_element(a, out);
            if let Some(b) = b {
                out.push_str(" else ");
                write_element(b, out);
            }
        }
        Element::Let(assigns, body, _) => {
            out.push_str("let(");
            write_assigns(assigns, out);
            out.push_str(") ");
            write_element(body, out);
        }
        Element::Each(body, _) => {
            out.push_str("each ");
            write_element(body, out);
        }
    }
}
