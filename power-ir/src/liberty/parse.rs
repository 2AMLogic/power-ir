//! Liberty statement reader: a tokenizer and a recursive group parser.
//!
//! The reader accepts the two statement forms of the Liberty syntax:
//!
//! - `group_name (name) { ... statements ... }`
//! - `attribute_name : attribute_value ;` and `attribute_name (parameters) ;`
//!
//! Quoted strings resolve `\"` and a backslash before a newline continues the
//! statement. Comments are `/* ... */` and `// ...`. Unquoted words are kept
//! verbatim; numbers are interpreted by the caller. A statement whose `;` is
//! missing ends at a line break or at the start of the next statement, as in
//! published examples that omit the terminator.
//!
//! Attribute values are interpreted by the caller. Only power-related group
//! bodies are parsed as statements. Other groups keep their name and arguments
//! for diagnostics; their bodies are skipped while checking balanced delimiters.

use std::collections::HashSet;

use super::Error;

#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) enum Token {
    /// An unquoted run of characters: an identifier, a number or an expression.
    Word(String),
    /// A double-quoted string with escapes and continuations resolved.
    Str(String),
    LParen,
    RParen,
    LBrace,
    RBrace,
    Colon,
    Comma,
    Semi,
    Slash,
    Backslash,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct Value {
    pub token: Token,
    pub line: usize,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct Attribute {
    pub name: String,
    pub line: usize,
    pub values: Vec<Value>,
    form: Form,
}

impl Attribute {
    pub fn list_items(&self) -> impl Iterator<Item = Result<&Value, Error>> {
        self.values.iter().enumerate().filter_map(|(i, value)| {
            if value.token != Token::Comma {
                return Some(Ok(value));
            }
            let empty_entry =
                i == 0 || self.values[i - 1].token == Token::Comma || i + 1 == self.values.len();
            empty_entry.then_some(Err(Error::UnexpectedToken {
                line: value.line,
                expected: "a nonempty numeric list entry",
            }))
        })
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct Group {
    pub name: String,
    pub line: usize,
    pub args: Vec<Value>,
    pub body: Vec<Statement>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) enum Statement {
    Group(Group),
    Attribute(Attribute),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Form {
    Group,
    Simple,
    Complex,
}

pub(super) fn check_declarations(
    parent: Option<&str>,
    statements: &[Statement],
) -> Result<(), Error> {
    let mut attributes = HashSet::new();
    for statement in statements {
        let (name, line, actual) = match statement {
            Statement::Group(group) => (group.name.as_str(), group.line, Form::Group),
            Statement::Attribute(attr) => (attr.name.as_str(), attr.line, attr.form),
        };
        let Some(expected) = expected_form(parent, name) else {
            continue;
        };
        if expected != actual {
            return Err(Error::UnexpectedToken {
                line,
                expected: match expected {
                    Form::Group => "a group with a body",
                    Form::Simple => "a simple attribute with `:`",
                    Form::Complex => "a parenthesized attribute",
                },
            });
        }
        if actual != Form::Group && !attributes.insert(name) {
            return Err(Error::DuplicateAttribute {
                line,
                attribute: name.to_owned(),
            });
        }
    }
    Ok(())
}

pub(crate) fn parse(src: &str) -> Result<Vec<Statement>, Error> {
    Parser {
        tokens: lex(src)?,
        pos: 0,
    }
    .statements(None)
}

fn is_delimiter(byte: u8) -> bool {
    byte.is_ascii_whitespace()
        || matches!(
            byte,
            b'"' | b'(' | b')' | b'{' | b'}' | b':' | b';' | b',' | b'/' | b'\\'
        )
}

fn punctuation(byte: u8) -> Option<Token> {
    match byte {
        b'(' => Some(Token::LParen),
        b')' => Some(Token::RParen),
        b'{' => Some(Token::LBrace),
        b'}' => Some(Token::RBrace),
        b':' => Some(Token::Colon),
        b',' => Some(Token::Comma),
        b';' => Some(Token::Semi),
        _ => None,
    }
}

fn continuation_ahead(bytes: &[u8], i: usize) -> usize {
    match (bytes.get(i + 1), bytes.get(i + 2)) {
        (Some(b'\n'), _) => 2,
        (Some(b'\r'), Some(b'\n')) => 3,
        _ => 0,
    }
}

fn lex(src: &str) -> Result<Vec<Value>, Error> {
    let bytes = src.as_bytes();
    let mut i = if bytes.starts_with(&[0xEF, 0xBB, 0xBF]) {
        3
    } else {
        0
    };
    let mut line = 1;
    let mut tokens = Vec::new();
    while i < bytes.len() {
        let byte = bytes[i];
        let next = bytes.get(i + 1);
        if let Some(token) = punctuation(byte) {
            tokens.push(Value { token, line });
            i += 1;
        } else if matches!(byte, b' ' | b'\t' | b'\r' | 0x0B | 0x0C) {
            i += 1;
        } else if byte == b'\n' {
            line += 1;
            i += 1;
        } else if byte == b'/' && next == Some(&b'*') {
            let start = line;
            i += 2;
            loop {
                if i >= bytes.len() {
                    return Err(Error::UnterminatedComment { line: start });
                }
                if bytes[i] == b'*' && bytes.get(i + 1) == Some(&b'/') {
                    i += 2;
                    break;
                }
                if bytes[i] == b'\n' {
                    line += 1;
                }
                i += 1;
            }
        } else if byte == b'/' && next == Some(&b'/') {
            while bytes.get(i).is_some_and(|b| *b != b'\n') {
                i += 1;
            }
        } else if byte == b'/' {
            tokens.push(Value {
                token: Token::Slash,
                line,
            });
            i += 1;
        } else if byte == b'\\' {
            let skipped = continuation_ahead(bytes, i);
            if skipped == 0 {
                tokens.push(Value {
                    token: Token::Backslash,
                    line,
                });
                i += 1;
            } else {
                line += 1;
                i += skipped;
            }
        } else if byte == b'"' {
            let start = line;
            i += 1;
            let mut text = Vec::new();
            loop {
                let Some(&current) = bytes.get(i) else {
                    return Err(Error::UnterminatedString { line: start });
                };
                if current == b'"' {
                    i += 1;
                    break;
                }
                let skipped = continuation_ahead(bytes, i);
                if current == b'\\' && next_at(bytes, i) == Some(b'"') {
                    text.push(b'"');
                    i += 2;
                } else if current == b'\\' && skipped != 0 {
                    line += 1;
                    i += skipped;
                } else {
                    if current == b'\n' {
                        line += 1;
                    }
                    text.push(current);
                    i += 1;
                }
            }
            tokens.push(Value {
                token: Token::Str(String::from_utf8_lossy(&text).into_owned()),
                line: start,
            });
        } else {
            let start = i;
            while i < bytes.len() && !is_delimiter(bytes[i]) {
                i += 1;
            }
            tokens.push(Value {
                token: Token::Word(String::from_utf8_lossy(&bytes[start..i]).into_owned()),
                line,
            });
        }
    }
    Ok(tokens)
}

fn next_at(bytes: &[u8], i: usize) -> Option<u8> {
    bytes.get(i + 1).copied()
}

struct Parser {
    tokens: Vec<Value>,
    pos: usize,
}

impl Parser {
    fn statements(&mut self, open: Option<(&str, usize)>) -> Result<Vec<Statement>, Error> {
        let mut statements = Vec::new();
        let parent = open.map(|(name, _)| name);
        loop {
            let Some(next) = self.tokens.get(self.pos) else {
                if let Some((_, line)) = open {
                    return Err(Error::UnterminatedGroup { line });
                }
                break;
            };
            match &next.token {
                Token::RBrace if open.is_some() => {
                    self.pos += 1;
                    break;
                }
                Token::Word(name) => {
                    let name = name.clone();
                    statements.push(self.statement(&name, next.line, parent)?);
                }
                _ => {
                    return Err(Error::UnexpectedToken {
                        line: next.line,
                        expected: "a statement name",
                    })
                }
            }
        }
        // A timing template may never be referenced by a power table.
        // Check its axis declarations when the reader resolves it.
        if !matches!(parent, Some("lu_table_template" | "power_lut_template")) {
            check_declarations(parent, &statements)?;
        }
        Ok(statements)
    }

    fn statement(
        &mut self,
        name: &str,
        line: usize,
        parent: Option<&str>,
    ) -> Result<Statement, Error> {
        self.pos += 1;
        match self.tokens.get(self.pos) {
            Some(Value {
                token: Token::Colon,
                ..
            }) => {
                self.pos += 1;
                self.simple_attribute(name, line).map(Statement::Attribute)
            }
            Some(Value {
                token: Token::LParen,
                ..
            }) => {
                self.pos += 1;
                self.parenthesized(name, line, parent)
            }
            Some(Value {
                token: Token::LBrace,
                ..
            }) => {
                self.pos += 1;
                self.group(name, line, Vec::new(), parent)
            }
            _ => Err(Error::UnexpectedToken {
                line,
                expected: "`:` or `(` after the statement name",
            }),
        }
    }

    fn parenthesized(
        &mut self,
        name: &str,
        line: usize,
        parent: Option<&str>,
    ) -> Result<Statement, Error> {
        let mut args = Vec::new();
        let mut depth = 1;
        loop {
            let Some(value) = self.tokens.get(self.pos) else {
                return Err(Error::UnterminatedGroup { line });
            };
            self.pos += 1;
            match value.token {
                Token::LParen => depth += 1,
                Token::RParen => {
                    depth -= 1;
                    if depth == 0 {
                        break;
                    }
                }
                Token::LBrace | Token::RBrace => return Err(Error::UnterminatedGroup { line }),
                _ => {}
            }
            // Preserve nested tokens so typed attributes cannot silently
            // discard malformed nested lists.
            args.push(value.clone());
        }
        let attribute = Attribute {
            name: name.to_owned(),
            line,
            values: args,
            form: Form::Complex,
        };
        match self.tokens.get(self.pos) {
            Some(Value {
                token: Token::LBrace,
                ..
            }) => {
                self.pos += 1;
                self.group(name, line, attribute.values, parent)
            }
            Some(Value {
                token: Token::Semi, ..
            }) => {
                self.pos += 1;
                Ok(Statement::Attribute(attribute))
            }
            _ => Ok(Statement::Attribute(attribute)),
        }
    }

    fn group(
        &mut self,
        name: &str,
        line: usize,
        args: Vec<Value>,
        parent: Option<&str>,
    ) -> Result<Statement, Error> {
        let brace_line = self.tokens.get(self.pos - 1).map_or(line, |v| v.line);
        let body = if expected_form(parent, name) == Some(Form::Group) {
            self.statements(Some((name, brace_line)))?
        } else if parent == Some("cell") && matches!(name, "ff" | "latch") {
            // Preserve the original delimiter checks, including inside opaque
            // vendor attributes. An unreadable optional model must not reject
            // power data the reader previously accepted.
            let start = self.pos;
            self.skip_body(brace_line)?;
            let end = self.pos;
            self.pos = start;
            let body = self
                .statements(Some((name, brace_line)))
                .ok()
                .filter(|_| self.pos == end)
                .unwrap_or_default();
            self.pos = end;
            body
        } else {
            self.skip_body(brace_line)?;
            Vec::new()
        };
        Ok(Statement::Group(Group {
            name: name.to_owned(),
            line,
            args,
            body,
        }))
    }

    fn skip_body(&mut self, line: usize) -> Result<(), Error> {
        let mut delimiters = vec![(Token::RBrace, line)];
        while let Some((closing, opening_line)) = delimiters.last() {
            let Some(next) = self.tokens.get(self.pos) else {
                return Err(Error::UnterminatedGroup {
                    line: *opening_line,
                });
            };
            self.pos += 1;
            match next.token {
                Token::LBrace => delimiters.push((Token::RBrace, next.line)),
                Token::LParen => delimiters.push((Token::RParen, next.line)),
                Token::RBrace | Token::RParen => {
                    if next.token != *closing {
                        return Err(Error::UnterminatedGroup {
                            line: *opening_line,
                        });
                    }
                    delimiters.pop();
                }
                _ => {}
            }
        }
        Ok(())
    }

    fn starts_statement_after(&self, index: usize) -> bool {
        matches!(
            self.tokens.get(index + 1),
            Some(Value {
                token: Token::Colon | Token::LParen | Token::LBrace,
                ..
            })
        )
    }

    fn simple_attribute(&mut self, name: &str, line: usize) -> Result<Attribute, Error> {
        let mut values: Vec<Value> = Vec::new();
        while let Some(next) = self.tokens.get(self.pos) {
            let previous_line = values.last().map_or(0, |value| value.line);
            match &next.token {
                Token::Semi => {
                    self.pos += 1;
                    break;
                }
                Token::RBrace => break,
                Token::Word(_) if !values.is_empty() && self.starts_statement_after(self.pos) => {
                    break
                }
                _ if !values.is_empty() && next.line > previous_line => break,
                _ => {
                    values.push(next.clone());
                    self.pos += 1;
                }
            }
        }
        if matches!(
            self.tokens.get(self.pos),
            Some(Value {
                token: Token::Semi,
                ..
            })
        ) {
            self.pos += 1;
        }
        Ok(Attribute {
            name: name.to_owned(),
            line,
            values,
            form: Form::Simple,
        })
    }
}

// Match the group hierarchy consumed by the typed reader in mod.rs. Names
// nested in skipped groups never enter the power model.
fn expected_form(parent: Option<&str>, name: &str) -> Option<Form> {
    match (parent, name) {
        (None, "library")
        | (Some("library"), "cell" | "lu_table_template" | "power_lut_template")
        | (Some("cell"), "pin" | "pg_pin" | "leakage_power" | "internal_power")
        | (Some("pin"), "internal_power")
        | (Some("internal_power"), "rise_power" | "fall_power") => Some(Form::Group),
        (
            Some("library"),
            "time_unit"
            | "voltage_unit"
            | "leakage_power_unit"
            | "default_cell_leakage_power"
            | "nom_voltage",
        )
        | (Some("cell"), "cell_leakage_power")
        | (Some("pin"), "capacitance" | "rise_capacitance" | "fall_capacitance")
        | (Some("pg_pin"), "pg_type" | "voltage_name" | "std_cell_main_rail")
        | (Some("leakage_power"), "value" | "when" | "related_pg_pin")
        | (Some("internal_power"), "when" | "related_pin" | "related_pg_pin") => Some(Form::Simple),
        (Some("library"), "capacitive_load_unit")
        | (Some("rise_power" | "fall_power"), "values" | "index_1" | "index_2") => {
            Some(Form::Complex)
        }
        (Some("lu_table_template" | "power_lut_template"), axis)
            if axis.starts_with("variable_") =>
        {
            Some(Form::Simple)
        }
        (Some("lu_table_template" | "power_lut_template"), axis) if axis.starts_with("index_") => {
            Some(Form::Complex)
        }
        _ => None,
    }
}
