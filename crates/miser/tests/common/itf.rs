//! Zero-dependency Quint Informal Trace Format (ITF) JSON reader and
//! step-scoped `ExpectStep` linear drop-bomb for `miser` conformance tests.

#![forbid(unsafe_code)]

use std::collections::{BTreeMap, BTreeSet};
use std::path::PathBuf;

/// Parsed JSON value supporting the full subset emitted by Quint ITF traces.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum JsonValue {
    Null,
    Bool(bool),
    Int(i64),
    Str(String),
    Array(Vec<JsonValue>),
    Object(BTreeMap<String, JsonValue>),
}

impl JsonValue {
    /// Extract a named field from a JSON object.
    pub fn field(&self, name: &str) -> &JsonValue {
        match self {
            JsonValue::Object(map) => map
                .get(name)
                .unwrap_or_else(|| panic!("missing ITF field `{name}` in {self:?}")),
            other => panic!("expected JSON object for field `{name}`, got {other:?}"),
        }
    }

    /// Extract a boolean value.
    pub fn as_bool(&self) -> bool {
        match self {
            JsonValue::Bool(b) => *b,
            other => panic!("expected JSON bool, got {other:?}"),
        }
    }

    /// Extract an integer from either a JSON integer or an ITF `{"#bigint": "..."}` object.
    pub fn as_i64(&self) -> i64 {
        match self {
            JsonValue::Int(n) => *n,
            JsonValue::Object(map) => {
                let raw = map
                    .get("#bigint")
                    .and_then(|v| match v {
                        JsonValue::Str(s) => Some(s.as_str()),
                        _ => None,
                    })
                    .unwrap_or_else(|| panic!("expected ITF #bigint, got {self:?}"));
                raw.parse::<i64>()
                    .unwrap_or_else(|e| panic!("invalid #bigint `{raw}`: {e}"))
            }
            other => panic!("expected integer or #bigint, got {other:?}"),
        }
    }

    pub fn as_u64(&self) -> u64 {
        u64::try_from(self.as_i64())
            .unwrap_or_else(|_| panic!("expected non-negative u64, got {self:?}"))
    }

    pub fn as_u32(&self) -> u32 {
        u32::try_from(self.as_i64()).unwrap_or_else(|_| panic!("expected u32, got {self:?}"))
    }

    pub fn as_u8(&self) -> u8 {
        u8::try_from(self.as_i64()).unwrap_or_else(|_| panic!("expected u8, got {self:?}"))
    }

    pub fn as_usize(&self) -> usize {
        usize::try_from(self.as_i64()).unwrap_or_else(|_| panic!("expected usize, got {self:?}"))
    }

    pub fn as_str(&self) -> &str {
        match self {
            JsonValue::Str(s) => s.as_str(),
            other => panic!("expected JSON string, got {other:?}"),
        }
    }

    /// Extract the `tag` string from a Quint sum-type union `{"tag": "...", "value": ...}`.
    pub fn as_tag(&self) -> &str {
        self.field("tag").as_str()
    }

    pub fn as_array(&self) -> &[JsonValue] {
        match self {
            JsonValue::Array(arr) => arr.as_slice(),
            other => panic!("expected JSON array, got {other:?}"),
        }
    }
}

/// Parsed Quint ITF trace file.
pub struct ItfTrace {
    pub name: String,
    pub vars: Vec<String>,
    pub states: Vec<JsonValue>,
}

impl ItfTrace {
    /// Load a checked-in trace from `<workspace>/formal/quint/traces/<filename>`.
    pub fn load_checked_in(filename: &str) -> Self {
        let manifest_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
        let path = manifest_dir
            .join("..")
            .join("..")
            .join("formal")
            .join("quint")
            .join("traces")
            .join(filename);
        let raw = std::fs::read_to_string(&path)
            .unwrap_or_else(|e| panic!("failed to read ITF trace {}: {e}", path.display()));
        Self::parse(filename, &raw)
    }

    pub fn parse(name: &str, input: &str) -> Self {
        let mut parser = Parser::new(input);
        let root = parser.parse_value();
        parser.skip_ws();
        assert!(
            parser.pos == parser.bytes.len(),
            "trailing bytes at offset {} in {name}",
            parser.pos
        );
        let vars = root
            .field("vars")
            .as_array()
            .iter()
            .map(|v| v.as_str().to_string())
            .collect::<Vec<_>>();
        let states = root.field("states").as_array().to_vec();
        assert!(!states.is_empty(), "ITF trace {name} has zero states");
        Self {
            name: name.to_string(),
            vars,
            states,
        }
    }

    /// Assert that the trace's `vars` header matches `expected` exactly (order-insensitive).
    pub fn assert_vars(&self, expected: &[&str]) {
        let actual: BTreeSet<&str> = self.vars.iter().map(String::as_str).collect();
        let want: BTreeSet<&str> = expected.iter().copied().collect();
        assert_eq!(
            actual,
            want,
            "ITF vars header drift in `{}`: extra={:?}, missing={:?}",
            self.name,
            actual.difference(&want).collect::<Vec<_>>(),
            want.difference(&actual).collect::<Vec<_>>()
        );
    }
}

/// Step-scoped linear drop-bomb ensuring every replay step explicitly verifies
/// state equivalence and emitted effects before finishing.
#[must_use = "call ExpectStep::verified() after asserting state equivalence"]
pub struct ExpectStep {
    trace: String,
    step: usize,
    action: String,
    verified: bool,
}

impl ExpectStep {
    pub fn new(trace: &str, step: usize, action: &str) -> Self {
        Self {
            trace: trace.to_string(),
            step,
            action: action.to_string(),
            verified: false,
        }
    }

    pub fn verified(mut self) {
        self.verified = true;
    }
}

impl Drop for ExpectStep {
    fn drop(&mut self) {
        if !self.verified && !std::thread::panicking() {
            panic!(
                "ExpectStep drop-bomb: trace `{}` step {} (`{}`) returned without calling .verified()",
                self.trace, self.step, self.action
            );
        }
    }
}

/// Assert that 100% of declared Quint action tags were exercised in the trace.
pub fn assert_all_actions_covered(trace: &str, visited: &BTreeSet<String>, expected: &[&str]) {
    let want: BTreeSet<String> = expected.iter().map(|s| (*s).to_string()).collect();
    let missing: Vec<_> = want.difference(visited).collect();
    let unexpected: Vec<_> = visited.difference(&want).collect();
    assert!(
        missing.is_empty() && unexpected.is_empty(),
        "action coverage mismatch in `{trace}`: missing={missing:?}, unexpected={unexpected:?}"
    );
}

struct Parser<'a> {
    bytes: &'a [u8],
    pos: usize,
}

impl<'a> Parser<'a> {
    fn new(input: &'a str) -> Self {
        Self {
            bytes: input.as_bytes(),
            pos: 0,
        }
    }

    fn skip_ws(&mut self) {
        while self.pos < self.bytes.len() && self.bytes[self.pos].is_ascii_whitespace() {
            self.pos += 1;
        }
    }

    fn peek(&mut self) -> u8 {
        self.skip_ws();
        assert!(self.pos < self.bytes.len(), "unexpected EOF in ITF JSON");
        self.bytes[self.pos]
    }

    fn expect_byte(&mut self, expected: u8) {
        let b = self.peek();
        assert_eq!(
            b, expected,
            "expected `{}` at offset {}, got `{}`",
            expected as char, self.pos, b as char
        );
        self.pos += 1;
    }

    fn parse_value(&mut self) -> JsonValue {
        match self.peek() {
            b'{' => self.parse_object(),
            b'[' => self.parse_array(),
            b'"' => JsonValue::Str(self.parse_string()),
            b't' => {
                self.expect_literal(b"true");
                JsonValue::Bool(true)
            }
            b'f' => {
                self.expect_literal(b"false");
                JsonValue::Bool(false)
            }
            b'n' => {
                self.expect_literal(b"null");
                JsonValue::Null
            }
            b'-' | b'0'..=b'9' => JsonValue::Int(self.parse_int()),
            other => panic!(
                "unexpected JSON byte `{}` at offset {}",
                other as char, self.pos
            ),
        }
    }

    fn expect_literal(&mut self, lit: &[u8]) {
        assert!(
            self.bytes[self.pos..].starts_with(lit),
            "expected `{}` at offset {}",
            String::from_utf8_lossy(lit),
            self.pos
        );
        self.pos += lit.len();
    }

    fn parse_string(&mut self) -> String {
        self.expect_byte(b'"');
        let mut out = String::new();
        while self.pos < self.bytes.len() {
            let b = self.bytes[self.pos];
            self.pos += 1;
            if b == b'"' {
                return out;
            }
            if b == b'\\' {
                assert!(
                    self.pos < self.bytes.len(),
                    "unterminated escape in JSON string"
                );
                let esc = self.bytes[self.pos];
                self.pos += 1;
                match esc {
                    b'"' => out.push('"'),
                    b'\\' => out.push('\\'),
                    b'/' => out.push('/'),
                    b'n' => out.push('\n'),
                    b'r' => out.push('\r'),
                    b't' => out.push('\t'),
                    b'b' => out.push('\u{0008}'),
                    b'f' => out.push('\u{000C}'),
                    b'u' => {
                        let hex = std::str::from_utf8(&self.bytes[self.pos..self.pos + 4])
                            .expect("valid UTF-8 unicode escape");
                        self.pos += 4;
                        let code = u32::from_str_radix(hex, 16).expect("valid hex escape");
                        out.push(char::from_u32(code).expect("valid unicode scalar"));
                    }
                    other => panic!("unsupported JSON escape `\\{}`", other as char),
                }
            } else {
                out.push(b as char);
            }
        }
        panic!("unterminated JSON string");
    }

    fn parse_int(&mut self) -> i64 {
        let start = self.pos;
        if self.bytes[self.pos] == b'-' {
            self.pos += 1;
        }
        while self.pos < self.bytes.len() && self.bytes[self.pos].is_ascii_digit() {
            self.pos += 1;
        }
        let s = std::str::from_utf8(&self.bytes[start..self.pos]).expect("ascii int");
        s.parse::<i64>()
            .unwrap_or_else(|e| panic!("invalid JSON int `{s}`: {e}"))
    }

    fn parse_array(&mut self) -> JsonValue {
        self.expect_byte(b'[');
        let mut items = Vec::new();
        if self.peek() == b']' {
            self.pos += 1;
            return JsonValue::Array(items);
        }
        loop {
            items.push(self.parse_value());
            match self.peek() {
                b',' => self.pos += 1,
                b']' => {
                    self.pos += 1;
                    return JsonValue::Array(items);
                }
                other => panic!(
                    "expected `,` or `]` at offset {}, got `{}`",
                    self.pos, other as char
                ),
            }
        }
    }

    fn parse_object(&mut self) -> JsonValue {
        self.expect_byte(b'{');
        let mut map = BTreeMap::new();
        if self.peek() == b'}' {
            self.pos += 1;
            return JsonValue::Object(map);
        }
        loop {
            let key = self.parse_string();
            self.expect_byte(b':');
            let val = self.parse_value();
            map.insert(key, val);
            match self.peek() {
                b',' => self.pos += 1,
                b'}' => {
                    self.pos += 1;
                    return JsonValue::Object(map);
                }
                other => panic!(
                    "expected `,` or `}}` at offset {}, got `{}`",
                    self.pos, other as char
                ),
            }
        }
    }
}
