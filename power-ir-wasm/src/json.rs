//! Minimal RFC 8259 JSON reader and writer using only the Rust standard library.

use std::fmt::Write as _;

/// Parsed RFC 8259 JSON value.
#[derive(Debug, Clone, PartialEq)]
pub enum JsonValue {
    Null,
    Bool(bool),
    Number(f64),
    Str(String),
    Array(Vec<JsonValue>),
    Object(Vec<(String, JsonValue)>),
}

impl JsonValue {
    pub fn parse(src: &str) -> Result<Self, String> {
        let mut parser = Parser {
            bytes: src.as_bytes(),
            pos: 0,
            line: 1,
            col: 1,
        };
        let value = parser.parse_value()?;
        parser.skip_ws();
        if parser.pos != parser.bytes.len() {
            return Err(parser.err("unexpected trailing characters after JSON value"));
        }
        Ok(value)
    }

    pub fn as_object(&self) -> Option<&[(String, JsonValue)]> {
        match self {
            Self::Object(entries) => Some(entries),
            _ => None,
        }
    }

    pub fn as_array(&self) -> Option<&[JsonValue]> {
        match self {
            Self::Array(items) => Some(items),
            _ => None,
        }
    }

    pub fn as_str(&self) -> Option<&str> {
        match self {
            Self::Str(s) => Some(s),
            _ => None,
        }
    }

    pub fn as_f64(&self) -> Option<f64> {
        match self {
            Self::Number(n) => Some(*n),
            _ => None,
        }
    }

    pub fn as_bool(&self) -> Option<bool> {
        match self {
            Self::Bool(b) => Some(*b),
            _ => None,
        }
    }

    pub fn is_null(&self) -> bool {
        matches!(self, Self::Null)
    }

    pub fn get(&self, key: &str) -> Option<&JsonValue> {
        let entries = self.as_object()?;
        entries
            .iter()
            .rev()
            .find_map(|(k, v)| (k == key).then_some(v))
    }

    pub fn req_field<'a>(&'a self, ctx: &str, key: &str) -> Result<&'a JsonValue, String> {
        self.get(key)
            .ok_or_else(|| format!("[json] missing required field `{key}` in {ctx}"))
    }

    pub fn req_str<'a>(&'a self, ctx: &str, key: &str) -> Result<&'a str, String> {
        self.req_field(ctx, key)?
            .as_str()
            .ok_or_else(|| format!("[json] field `{key}` in {ctx} must be a string"))
    }

    pub fn opt_str<'a>(&'a self, ctx: &str, key: &str) -> Result<Option<&'a str>, String> {
        match self.get(key) {
            None | Some(JsonValue::Null) => Ok(None),
            Some(v) => v
                .as_str()
                .map(Some)
                .ok_or_else(|| format!("[json] field `{key}` in {ctx} must be a string")),
        }
    }

    pub fn req_f64(&self, ctx: &str, key: &str) -> Result<f64, String> {
        self.req_field(ctx, key)?
            .as_f64()
            .ok_or_else(|| format!("[json] field `{key}` in {ctx} must be a number"))
    }

    pub fn opt_f64(&self, ctx: &str, key: &str) -> Result<Option<f64>, String> {
        match self.get(key) {
            None | Some(JsonValue::Null) => Ok(None),
            Some(v) => v
                .as_f64()
                .map(Some)
                .ok_or_else(|| format!("[json] field `{key}` in {ctx} must be a number")),
        }
    }

    pub fn opt_usize(&self, ctx: &str, key: &str) -> Result<Option<usize>, String> {
        let Some(num) = self.opt_f64(ctx, key)? else {
            return Ok(None);
        };
        if !num.is_finite() || num < 0.0 || num.fract() != 0.0 || num > (usize::MAX as f64) {
            return Err(format!(
                "[json] field `{key}` in {ctx} must be a non-negative integer"
            ));
        }
        Ok(Some(num as usize))
    }

    pub fn opt_bool(&self, ctx: &str, key: &str) -> Result<Option<bool>, String> {
        match self.get(key) {
            None | Some(JsonValue::Null) => Ok(None),
            Some(v) => v
                .as_bool()
                .map(Some)
                .ok_or_else(|| format!("[json] field `{key}` in {ctx} must be a boolean")),
        }
    }

    pub fn req_array<'a>(&'a self, ctx: &str, key: &str) -> Result<&'a [JsonValue], String> {
        self.req_field(ctx, key)?
            .as_array()
            .ok_or_else(|| format!("[json] field `{key}` in {ctx} must be an array"))
    }
}

struct Parser<'a> {
    bytes: &'a [u8],
    pos: usize,
    line: usize,
    col: usize,
}

impl<'a> Parser<'a> {
    fn err(&self, msg: &str) -> String {
        format!("[json] {msg} at line {}, column {}", self.line, self.col)
    }

    fn peek(&self) -> Option<u8> {
        self.bytes.get(self.pos).copied()
    }

    fn bump(&mut self) -> Option<u8> {
        let b = self.bytes.get(self.pos).copied()?;
        self.pos += 1;
        if b == b'\n' {
            self.line += 1;
            self.col = 1;
        } else {
            self.col += 1;
        }
        Some(b)
    }

    fn skip_ws(&mut self) {
        while matches!(self.peek(), Some(b' ' | b'\t' | b'\r' | b'\n')) {
            self.bump();
        }
    }

    fn parse_value(&mut self) -> Result<JsonValue, String> {
        self.skip_ws();
        match self.peek() {
            Some(b'"') => self.parse_string().map(JsonValue::Str),
            Some(b'{') => self.parse_object(),
            Some(b'[') => self.parse_array(),
            Some(b't') => {
                self.expect_literal(b"true")?;
                Ok(JsonValue::Bool(true))
            }
            Some(b'f') => {
                self.expect_literal(b"false")?;
                Ok(JsonValue::Bool(false))
            }
            Some(b'n') => {
                self.expect_literal(b"null")?;
                Ok(JsonValue::Null)
            }
            Some(b'-' | b'0'..=b'9') => self.parse_number().map(JsonValue::Number),
            Some(c) => Err(self.err(&format!("unexpected character {:?}", char::from(c)))),
            None => Err(self.err("unexpected end of JSON input")),
        }
    }

    fn expect_literal(&mut self, lit: &[u8]) -> Result<(), String> {
        for &expected in lit {
            if self.peek() != Some(expected) {
                return Err(self.err("invalid JSON literal"));
            }
            self.bump();
        }
        Ok(())
    }

    fn parse_hex4(&mut self) -> Result<u16, String> {
        let mut val: u16 = 0;
        for _ in 0..4 {
            let Some(b) = self.bump() else {
                return Err(self.err("unterminated \\uXXXX escape"));
            };
            let digit = match b {
                b'0'..=b'9' => u16::from(b - b'0'),
                b'a'..=b'f' => u16::from(b - b'a' + 10),
                b'A'..=b'F' => u16::from(b - b'A' + 10),
                _ => return Err(self.err("invalid hex digit in \\uXXXX escape")),
            };
            val = (val << 4) | digit;
        }
        Ok(val)
    }

    fn parse_string(&mut self) -> Result<String, String> {
        self.bump(); // opening '"'
        let mut out = String::new();
        loop {
            let Some(b) = self.bump() else {
                return Err(self.err("unterminated string literal"));
            };
            match b {
                b'"' => return Ok(out),
                b'\\' => {
                    let Some(esc) = self.bump() else {
                        return Err(self.err("unterminated escape sequence"));
                    };
                    match esc {
                        b'"' => out.push('"'),
                        b'\\' => out.push('\\'),
                        b'/' => out.push('/'),
                        b'b' => out.push('\u{0008}'),
                        b'f' => out.push('\u{000c}'),
                        b'n' => out.push('\n'),
                        b'r' => out.push('\r'),
                        b't' => out.push('\t'),
                        b'u' => {
                            let hi = self.parse_hex4()?;
                            if (0xD800..=0xDBFF).contains(&hi) {
                                if self.bump() != Some(b'\\') || self.bump() != Some(b'u') {
                                    return Err(
                                        self.err("unpaired UTF-16 high surrogate in \\u escape")
                                    );
                                }
                                let lo = self.parse_hex4()?;
                                if !(0xDC00..=0xDFFF).contains(&lo) {
                                    return Err(
                                        self.err("invalid UTF-16 low surrogate in \\u escape")
                                    );
                                }
                                let code = 0x10000
                                    + ((u32::from(hi - 0xD800)) << 10)
                                    + u32::from(lo - 0xDC00);
                                let ch = char::from_u32(code)
                                    .ok_or_else(|| self.err("invalid Unicode scalar"))?;
                                out.push(ch);
                            } else if (0xDC00..=0xDFFF).contains(&hi) {
                                return Err(self.err("unpaired UTF-16 low surrogate in \\u escape"));
                            } else {
                                let ch = char::from_u32(u32::from(hi))
                                    .ok_or_else(|| self.err("invalid Unicode scalar"))?;
                                out.push(ch);
                            }
                        }
                        _ => return Err(self.err("unsupported string escape sequence")),
                    }
                }
                0x00..=0x1F => {
                    return Err(self.err("unescaped control character in string literal"));
                }
                _ => {
                    // Decode UTF-8 sequence starting at `b`.
                    let start = self.pos - 1;
                    let width = utf8_char_width(b)
                        .ok_or_else(|| self.err("invalid UTF-8 byte in string literal"))?;
                    for _ in 1..width {
                        if self.bump().is_none() {
                            return Err(self.err("truncated UTF-8 sequence in string literal"));
                        }
                    }
                    let slice = &self.bytes[start..start + width];
                    let s = std::str::from_utf8(slice)
                        .map_err(|_| self.err("invalid UTF-8 sequence in string literal"))?;
                    out.push_str(s);
                }
            }
        }
    }

    fn parse_number(&mut self) -> Result<f64, String> {
        let start = self.pos;
        if self.peek() == Some(b'-') {
            self.bump();
        }
        match self.peek() {
            Some(b'0') => {
                self.bump();
                if matches!(self.peek(), Some(b'0'..=b'9')) {
                    return Err(self.err("leading zeros are not allowed in JSON numbers"));
                }
            }
            Some(b'1'..=b'9') => {
                while matches!(self.peek(), Some(b'0'..=b'9')) {
                    self.bump();
                }
            }
            _ => return Err(self.err("expected digit in JSON number")),
        }
        if self.peek() == Some(b'.') {
            self.bump();
            if !matches!(self.peek(), Some(b'0'..=b'9')) {
                return Err(self.err("expected fractional digit after decimal point"));
            }
            while matches!(self.peek(), Some(b'0'..=b'9')) {
                self.bump();
            }
        }
        if matches!(self.peek(), Some(b'e' | b'E')) {
            self.bump();
            if matches!(self.peek(), Some(b'+' | b'-')) {
                self.bump();
            }
            if !matches!(self.peek(), Some(b'0'..=b'9')) {
                return Err(self.err("expected exponent digit"));
            }
            while matches!(self.peek(), Some(b'0'..=b'9')) {
                self.bump();
            }
        }
        let raw = std::str::from_utf8(&self.bytes[start..self.pos])
            .map_err(|_| self.err("invalid number bytes"))?;
        let val: f64 = raw
            .parse()
            .map_err(|_| self.err(&format!("invalid number {raw:?}")))?;
        if !val.is_finite() {
            return Err(self.err(&format!("JSON number {raw:?} overflows finite f64")));
        }
        Ok(val)
    }

    fn parse_array(&mut self) -> Result<JsonValue, String> {
        self.bump(); // '['
        self.skip_ws();
        let mut items = Vec::new();
        if self.peek() == Some(b']') {
            self.bump();
            return Ok(JsonValue::Array(items));
        }
        loop {
            items.push(self.parse_value()?);
            self.skip_ws();
            match self.peek() {
                Some(b',') => {
                    self.bump();
                }
                Some(b']') => {
                    self.bump();
                    return Ok(JsonValue::Array(items));
                }
                _ => return Err(self.err("expected ',' or ']' in array")),
            }
        }
    }

    fn parse_object(&mut self) -> Result<JsonValue, String> {
        self.bump(); // '{'
        self.skip_ws();
        let mut entries = Vec::new();
        if self.peek() == Some(b'}') {
            self.bump();
            return Ok(JsonValue::Object(entries));
        }
        loop {
            self.skip_ws();
            if self.peek() != Some(b'"') {
                return Err(self.err("expected quoted property name in object"));
            }
            let key = self.parse_string()?;
            self.skip_ws();
            if self.peek() != Some(b':') {
                return Err(self.err("expected ':' after property name"));
            }
            self.bump();
            let val = self.parse_value()?;
            entries.push((key, val));
            self.skip_ws();
            match self.peek() {
                Some(b',') => {
                    self.bump();
                }
                Some(b'}') => {
                    self.bump();
                    return Ok(JsonValue::Object(entries));
                }
                _ => return Err(self.err("expected ',' or '}' in object")),
            }
        }
    }
}

fn utf8_char_width(first: u8) -> Option<usize> {
    match first {
        0x00..=0x7F => Some(1),
        0xC2..=0xDF => Some(2),
        0xE0..=0xEF => Some(3),
        0xF0..=0xF4 => Some(4),
        _ => None,
    }
}

/// Deterministic single-line RFC 8259 JSON serializer.
pub struct JsonWriter {
    buf: String,
    need_comma: Vec<bool>,
}

impl JsonWriter {
    pub fn new() -> Self {
        Self {
            buf: String::with_capacity(16_384),
            need_comma: Vec::new(),
        }
    }

    pub fn finish(self) -> String {
        self.buf
    }

    fn before_item(&mut self) {
        if let Some(flag) = self.need_comma.last_mut() {
            if *flag {
                self.buf.push(',');
            } else {
                *flag = true;
            }
        }
    }

    pub fn begin_obj(&mut self) {
        self.before_item();
        self.buf.push('{');
        self.need_comma.push(false);
    }

    pub fn end_obj(&mut self) {
        self.need_comma.pop();
        self.buf.push('}');
    }

    pub fn begin_arr(&mut self) {
        self.before_item();
        self.buf.push('[');
        self.need_comma.push(false);
    }

    pub fn end_arr(&mut self) {
        self.need_comma.pop();
        self.buf.push(']');
    }

    pub fn key(&mut self, name: &str) {
        self.before_item();
        self.write_escaped_str(name);
        self.buf.push(':');
        if let Some(flag) = self.need_comma.last_mut() {
            *flag = false;
        }
    }

    pub fn str_val(&mut self, val: &str) {
        self.before_item();
        self.write_escaped_str(val);
    }

    pub fn f64_val(&mut self, val: f64) {
        self.before_item();
        if val.is_finite() {
            let clean = if val == 0.0 { 0.0 } else { val };
            let _ = write!(self.buf, "{clean}");
        } else {
            self.buf.push_str("null");
        }
    }

    pub fn null_val(&mut self) {
        self.before_item();
        self.buf.push_str("null");
    }

    pub fn field_str(&mut self, name: &str, val: &str) {
        self.key(name);
        self.str_val(val);
    }

    pub fn field_opt_str(&mut self, name: &str, val: Option<&str>) {
        self.key(name);
        match val {
            Some(s) => self.str_val(s),
            None => {
                self.before_item();
                self.buf.push_str("null");
            }
        }
    }

    pub fn field_bool(&mut self, name: &str, val: bool) {
        self.key(name);
        self.before_item();
        self.buf.push_str(if val { "true" } else { "false" });
    }

    pub fn field_usize(&mut self, name: &str, val: usize) {
        self.key(name);
        self.before_item();
        let _ = write!(self.buf, "{val}");
    }

    pub fn field_opt_usize(&mut self, name: &str, val: Option<usize>) {
        self.key(name);
        self.before_item();
        match val {
            Some(v) => {
                let _ = write!(self.buf, "{v}");
            }
            None => self.buf.push_str("null"),
        }
    }

    pub fn field_f64(&mut self, name: &str, val: f64) {
        self.key(name);
        self.f64_val(val);
    }

    pub fn field_opt_f64(&mut self, name: &str, val: Option<f64>) {
        self.key(name);
        match val {
            Some(v) => self.f64_val(v),
            None => {
                self.before_item();
                self.buf.push_str("null");
            }
        }
    }

    /// Splice an already-validated JSON value directly as a field value.
    pub fn field_raw_json(&mut self, name: &str, raw_json: &str) {
        self.key(name);
        self.before_item();
        self.buf.push_str(raw_json);
    }

    fn write_escaped_str(&mut self, s: &str) {
        self.buf.push('"');
        for ch in s.chars() {
            match ch {
                '"' => self.buf.push_str("\\\""),
                '\\' => self.buf.push_str("\\\\"),
                '\n' => self.buf.push_str("\\n"),
                '\r' => self.buf.push_str("\\r"),
                '\t' => self.buf.push_str("\\t"),
                '\u{0008}' => self.buf.push_str("\\b"),
                '\u{000c}' => self.buf.push_str("\\f"),
                c if c.is_control() => {
                    let _ = write!(self.buf, "\\u{:04x}", u32::from(c));
                }
                c => self.buf.push(c),
            }
        }
        self.buf.push('"');
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn round_trips_nested_objects_arrays_and_escapes() {
        let mut w = JsonWriter::new();
        w.begin_obj();
        w.field_str("name", "core/alu/\"u0\"\nline2");
        w.field_bool("ok", true);
        w.field_usize("count", 4);
        w.field_f64("volts", 0.9);
        w.field_opt_f64("non_finite", Some(f64::NAN));
        w.key("items");
        w.begin_arr();
        w.f64_val(1.25);
        w.str_val("M5");
        w.null_val();
        w.end_arr();
        w.end_obj();

        let text = w.finish();
        let parsed = JsonValue::parse(&text).expect("valid JSON");
        assert_eq!(
            parsed.req_str("root", "name").unwrap(),
            "core/alu/\"u0\"\nline2"
        );
        assert_eq!(parsed.opt_bool("root", "ok").unwrap(), Some(true));
        assert_eq!(parsed.opt_usize("root", "count").unwrap(), Some(4));
        assert_eq!(parsed.req_f64("root", "volts").unwrap(), 0.9);
        assert!(parsed.get("non_finite").unwrap().is_null());
        let items = parsed.req_array("root", "items").unwrap();
        assert_eq!(items.len(), 3);
        assert_eq!(items[0].as_f64(), Some(1.25));
        assert_eq!(items[1].as_str(), Some("M5"));
        assert!(items[2].is_null());
    }

    #[test]
    fn decodes_utf16_surrogate_pairs_and_rejects_malformed_numbers() {
        let v = JsonValue::parse("{\"omega\":\"\\u03a9\",\"pair\":\"\\uD83D\\uDD25\"}").unwrap();
        assert_eq!(v.req_str("root", "omega").unwrap(), "Ω");
        assert_eq!(v.req_str("root", "pair").unwrap(), "🔥");

        assert!(JsonValue::parse("{\"bad\":01}").is_err());
        assert!(JsonValue::parse("{\"bad\":1.}").is_err());
        assert!(JsonValue::parse("{\"bad\":1} trailing").is_err());
    }
}
