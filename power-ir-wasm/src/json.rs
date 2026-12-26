//! JSON request reader and deterministic response writer for the workbench
//! runner.
//!
//! Requests are parsed with `serde_json`, whose recursion limit turns deeply
//! nested input into an error instead of a stack overflow. Responses are written
//! by [`JsonWriter`] using only the Rust standard library.

use std::fmt::Write as _;

use serde_json::Value;

/// Parses one RFC 8259 JSON value, reporting failures with a `[json]` prefix.
pub fn parse(src: &str) -> Result<Value, String> {
    serde_json::from_str(src).map_err(|err| format!("[json] {err}"))
}

/// Required and optional field accessors over a parsed JSON object.
pub trait Fields {
    fn req_field<'a>(&'a self, ctx: &str, key: &str) -> Result<&'a Value, String>;
    fn req_str<'a>(&'a self, ctx: &str, key: &str) -> Result<&'a str, String>;
    fn opt_str<'a>(&'a self, ctx: &str, key: &str) -> Result<Option<&'a str>, String>;
    fn req_f64(&self, ctx: &str, key: &str) -> Result<f64, String>;
    fn opt_f64(&self, ctx: &str, key: &str) -> Result<Option<f64>, String>;
    fn opt_usize(&self, ctx: &str, key: &str) -> Result<Option<usize>, String>;
    fn opt_bool(&self, ctx: &str, key: &str) -> Result<Option<bool>, String>;
    fn req_array<'a>(&'a self, ctx: &str, key: &str) -> Result<&'a [Value], String>;
}

impl Fields for Value {
    fn req_field<'a>(&'a self, ctx: &str, key: &str) -> Result<&'a Value, String> {
        self.get(key)
            .ok_or_else(|| format!("[json] missing required field `{key}` in {ctx}"))
    }

    fn req_str<'a>(&'a self, ctx: &str, key: &str) -> Result<&'a str, String> {
        self.req_field(ctx, key)?
            .as_str()
            .ok_or_else(|| format!("[json] field `{key}` in {ctx} must be a string"))
    }

    fn opt_str<'a>(&'a self, ctx: &str, key: &str) -> Result<Option<&'a str>, String> {
        match self.get(key) {
            None | Some(Value::Null) => Ok(None),
            Some(v) => v
                .as_str()
                .map(Some)
                .ok_or_else(|| format!("[json] field `{key}` in {ctx} must be a string")),
        }
    }

    fn req_f64(&self, ctx: &str, key: &str) -> Result<f64, String> {
        self.req_field(ctx, key)?
            .as_f64()
            .ok_or_else(|| format!("[json] field `{key}` in {ctx} must be a number"))
    }

    fn opt_f64(&self, ctx: &str, key: &str) -> Result<Option<f64>, String> {
        match self.get(key) {
            None | Some(Value::Null) => Ok(None),
            Some(v) => v
                .as_f64()
                .map(Some)
                .ok_or_else(|| format!("[json] field `{key}` in {ctx} must be a number")),
        }
    }

    fn opt_usize(&self, ctx: &str, key: &str) -> Result<Option<usize>, String> {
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

    fn opt_bool(&self, ctx: &str, key: &str) -> Result<Option<bool>, String> {
        match self.get(key) {
            None | Some(Value::Null) => Ok(None),
            Some(v) => v
                .as_bool()
                .map(Some)
                .ok_or_else(|| format!("[json] field `{key}` in {ctx} must be a boolean")),
        }
    }

    fn req_array<'a>(&'a self, ctx: &str, key: &str) -> Result<&'a [Value], String> {
        self.req_field(ctx, key)?
            .as_array()
            .map(Vec::as_slice)
            .ok_or_else(|| format!("[json] field `{key}` in {ctx} must be an array"))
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
        let parsed = parse(&text).expect("valid JSON");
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
        let v = parse("{\"omega\":\"\\u03a9\",\"pair\":\"\\uD83D\\uDD25\"}").unwrap();
        assert_eq!(v.req_str("root", "omega").unwrap(), "Ω");
        assert_eq!(v.req_str("root", "pair").unwrap(), "🔥");

        for bad in [
            "{\"bad\":01}",
            "{\"bad\":1.}",
            "{\"bad\":1} trailing",
            "{\"bad\":1e999}",
        ] {
            let err = parse(bad).unwrap_err();
            assert!(err.starts_with("[json] "), "{bad:?} -> {err}");
        }
    }

    #[test]
    fn deeply_nested_input_is_a_json_error_not_a_stack_overflow() {
        for deep in ["[".repeat(200_000), "{\"a\":".repeat(200_000)] {
            let err = parse(&deep).expect_err("recursion limit exceeded");
            assert!(err.starts_with("[json] "), "{err}");
        }
    }
}
