//! Tokens of an OpenSCAD program. Written from the language manual; every
//! token carries the line it starts on for messages.

use super::Diagnostics;

#[derive(Clone, Debug, PartialEq)]
pub enum Tok {
    Num(f64),
    Str(String),
    Ident(String),
    /// `include <path>` / `use <path>`: the keyword and the bracketed path.
    Include(String),
    Use(String),
    Module,
    Function,
    If,
    Else,
    For,
    Let,
    Each,
    True,
    False,
    Undef,
    Sym(&'static str),
    Eof,
}

#[derive(Clone, Debug)]
pub struct Token {
    pub tok: Tok,
    pub line: u32,
}

const SYMBOLS: [&str; 29] = [
    "<<", ">>", "<=", ">=", "==", "!=", "&&", "||", "(", ")", "[", "]", "{", "}", ";", ",", "=", "?", ":", ".", "+",
    "-", "*", "/", "%", "^", "!", "<", ">",
];
const BIT_SYMBOLS: [&str; 4] = ["&", "|", "~", "#"];

fn is_ident_start(c: char) -> bool {
    c == '_' || c == '$' || c.is_alphabetic()
}

fn is_ident_char(c: char) -> bool {
    // Letters, digits and every other non-ASCII, non-space character (so
    // combining marks stay part of a name).
    c == '_' || c.is_alphanumeric() || (!c.is_ascii() && !c.is_whitespace() && c != '\u{feff}')
}

/// Splits `text` into tokens. A lexical error is reported with its line and
/// ends the token stream.
pub fn lex(text: &str, origin: u32, diag: &mut Diagnostics) -> Result<Vec<Token>, String> {
    let chars: Vec<char> = text.chars().collect();
    let mut out = Vec::new();
    let mut i = 0usize;
    let mut line = 1u32;
    while i < chars.len() {
        let c = chars[i];
        if c == '\n' {
            line += 1;
            i += 1;
            continue;
        }
        // Spaces, including no-break spaces and the zero-width no-break space.
        if c.is_whitespace() || c == '\u{feff}' {
            i += 1;
            continue;
        }
        if c == '/' && chars.get(i + 1) == Some(&'/') {
            while i < chars.len() && chars[i] != '\n' {
                i += 1;
            }
            continue;
        }
        if c == '/' && chars.get(i + 1) == Some(&'*') {
            let start = line;
            i += 2;
            loop {
                if i + 1 >= chars.len() {
                    return Err(format!("unterminated comment starting on line {start}"));
                }
                if chars[i] == '*' && chars[i + 1] == '/' {
                    i += 2;
                    break;
                }
                if chars[i] == '\n' {
                    line += 1;
                }
                i += 1;
            }
            continue;
        }
        let at = line;
        if c == '"' {
            let (s, next, lines) = lex_string(&chars, i + 1, at, origin, diag)?;
            line += lines;
            i = next;
            out.push(Token { tok: Tok::Str(s), line: at });
            continue;
        }
        if c.is_ascii_digit() || (c == '.' && chars.get(i + 1).is_some_and(|d| d.is_ascii_digit())) {
            let (value, next) = lex_number(&chars, i, at, origin, diag)?;
            i = next;
            out.push(Token { tok: Tok::Num(value), line: at });
            continue;
        }
        if is_ident_start(c) {
            let start = i;
            i += 1;
            while i < chars.len() && is_ident_char(chars[i]) {
                i += 1;
            }
            let word: String = chars[start..i].iter().collect();
            if word == "include" || word == "use" {
                let mut j = i;
                while j < chars.len() && chars[j].is_whitespace() {
                    j += 1;
                }
                if chars.get(j) == Some(&'<') {
                    let Some(close) = (j + 1..chars.len()).find(|&k| chars[k] == '>') else {
                        return Err(format!("unterminated {word} path on line {at}"));
                    };
                    // Line ends and tabs part the path. As OpenSCAD reads it,
                    // the last folder and the last name given count.
                    let (mut folder, mut name) = (String::new(), String::new());
                    for part in chars[j + 1..close].split(|c| matches!(c, '\n' | '\r' | '\t')) {
                        let slash = part.iter().rposition(|&c| c == '/').map_or(0, |k| k + 1);
                        if slash > 0 {
                            folder = part[..slash].iter().collect();
                        }
                        if slash < part.len() {
                            name = part[slash..].iter().collect();
                        }
                    }
                    let path = folder + &name;
                    if chars[j + 1..close].contains(&'\n') {
                        diag.warn(origin, at, format!("the {word} path runs over several lines; '{path}' is read"));
                    }
                    line += chars[i..close].iter().filter(|&&c| c == '\n').count() as u32;
                    i = close + 1;
                    let tok = if word == "include" { Tok::Include(path) } else { Tok::Use(path) };
                    out.push(Token { tok, line: at });
                    continue;
                }
            }
            let tok = match word.as_str() {
                "module" => Tok::Module,
                "function" => Tok::Function,
                "if" => Tok::If,
                "else" => Tok::Else,
                "for" => Tok::For,
                "let" => Tok::Let,
                "each" => Tok::Each,
                "true" => Tok::True,
                "false" => Tok::False,
                "undef" => Tok::Undef,
                _ => Tok::Ident(word),
            };
            out.push(Token { tok, line: at });
            continue;
        }
        let rest: String = chars[i..chars.len().min(i + 2)].iter().collect();
        if let Some(sym) = SYMBOLS.iter().chain(BIT_SYMBOLS.iter()).find(|s| rest.starts_with(**s)) {
            i += sym.chars().count();
            out.push(Token { tok: Tok::Sym(sym), line: at });
            continue;
        }
        return Err(format!("unexpected character {c:?} on line {at}"));
    }
    out.push(Token { tok: Tok::Eof, line });
    Ok(out)
}

fn lex_number(chars: &[char], start: usize, line: u32, origin: u32, diag: &mut Diagnostics) -> Result<(f64, usize), String> {
    let mut i = start;
    if chars[i] == '0' && matches!(chars.get(i + 1), Some('x') | Some('X')) {
        i += 2;
        let digits_start = i;
        while i < chars.len() && chars[i].is_ascii_hexdigit() {
            i += 1;
        }
        let digits: String = chars[digits_start..i].iter().collect();
        if digits.is_empty() {
            return Err(format!("hexadecimal constant without digits on line {line}"));
        }
        let text: String = chars[start..i].iter().collect();
        let value = match u64::from_str_radix(&digits, 16) {
            Ok(v) => {
                if v > (1u64 << 53) && (v as f64) as u64 != v {
                    diag.warn(origin, line, format!("integer {text} cannot be represented exactly"));
                }
                v as f64
            }
            Err(_) => {
                diag.warn(origin, line, format!("hexadecimal constant {text} is too large"));
                f64::INFINITY
            }
        };
        return Ok((value, i));
    }
    while i < chars.len() && chars[i].is_ascii_digit() {
        i += 1;
    }
    let mut integral = true;
    if i < chars.len() && chars[i] == '.' {
        integral = false;
        i += 1;
        while i < chars.len() && chars[i].is_ascii_digit() {
            i += 1;
        }
    }
    if i < chars.len() && (chars[i] == 'e' || chars[i] == 'E') {
        let mut j = i + 1;
        if j < chars.len() && (chars[j] == '+' || chars[j] == '-') {
            j += 1;
        }
        if j < chars.len() && chars[j].is_ascii_digit() {
            integral = false;
            i = j;
            while i < chars.len() && chars[i].is_ascii_digit() {
                i += 1;
            }
        }
    }
    let text: String = chars[start..i].iter().collect();
    let value: f64 = text.parse().map_err(|_| format!("bad number {text} on line {line}"))?;
    if integral {
        if let Ok(v) = text.parse::<u128>() {
            if v > (1u128 << 53) && (value as u128) != v {
                diag.warn(origin, line, format!("integer {text} cannot be represented exactly"));
            }
        }
    }
    Ok((value, i))
}

fn lex_string(chars: &[char], start: usize, line: u32, origin: u32, diag: &mut Diagnostics) -> Result<(String, usize, u32), String> {
    let mut s = String::new();
    let mut i = start;
    let mut lines = 0;
    loop {
        let Some(&c) = chars.get(i) else {
            return Err(format!("unterminated string starting on line {line}"));
        };
        i += 1;
        match c {
            '"' => return Ok((s, i, lines)),
            '\n' => {
                lines += 1;
                s.push('\n');
            }
            '\\' => {
                let Some(&e) = chars.get(i) else {
                    return Err(format!("unterminated string starting on line {line}"));
                };
                i += 1;
                match e {
                    '\n' => {
                        // A line continuation: the break and the next line's indent vanish.
                        lines += 1;
                        while matches!(chars.get(i), Some(' ') | Some('\t')) {
                            i += 1;
                        }
                    }
                    'n' => s.push('\n'),
                    't' => s.push('\t'),
                    'r' => s.push('\r'),
                    '\\' => s.push('\\'),
                    '"' => s.push('"'),
                    'x' | 'u' | 'U' => {
                        let max = match e {
                            'x' => 2,
                            'u' => 4,
                            _ => 6,
                        };
                        let digits: String = chars[i..].iter().take(max).take_while(|d| d.is_ascii_hexdigit()).collect();
                        i += digits.chars().count();
                        // The escape needs all its digits: \xNN up to 7f, \uNNNN, \UNNNNNN.
                        let code = u32::from_str_radix(&digits, 16).ok().filter(|_| digits.len() == max);
                        let ch = code.filter(|&v| e != 'x' || (1..=0x7f).contains(&v)).and_then(char::from_u32);
                        match ch {
                            Some(ch) => s.push(ch),
                            _ => {
                                // An escape that names no character keeps its text, less the backslash.
                                diag.warn(origin, line + lines, format!("bad \\{e} escape in string"));
                                s.push(e);
                                s.push_str(&digits);
                            }
                        }
                    }
                    other => {
                        diag.warn(origin, line + lines, format!("unknown escape \\{other} in string"));
                        s.push('\\');
                        s.push(other);
                    }
                }
            }
            other => s.push(other),
        }
    }
}
