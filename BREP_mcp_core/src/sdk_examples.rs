//! Short, reviewed `sdk` programs the `sdk` tool shows (MCP-047): as search
//! hits of kind `example`, under `sdk({topic: "example.<name>"})`, and beside
//! each action they call. Each one starts in its own new document and returns
//! what it read, so an agent sees the arguments and the reply fields in one
//! piece. The set is `sdk_examples.json`, compiled in; a surface shows only
//! the examples whose every call it has.
use serde::Deserialize;
use std::sync::OnceLock;

/// One example program.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Example {
    /// Its name: `sdk({topic: "example.<name>"})`.
    pub name: String,
    pub title: String,
    /// The actions it calls, `<namespace>.<action>`, sorted.
    pub paths: Vec<String>,
    /// A `run` program: a script body with top-level `await` and `return`.
    pub code: String,
}

/// Every shipped example.
pub fn all() -> &'static [Example] {
    static ALL: OnceLock<Vec<Example>> = OnceLock::new();
    ALL.get_or_init(|| serde_json::from_str(include_str!("sdk_examples.json")).expect("sdk_examples.json is a list of examples"))
}
