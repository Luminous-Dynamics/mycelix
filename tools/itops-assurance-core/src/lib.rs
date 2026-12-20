//! Rust-authoritative semantics for operational assurance benchmarks.
//!
//! Candidate/model output is untrusted input. This crate validates the exact
//! benchmark denominator, trace/event bindings, prefix visibility and safety gates.
//! It does not authorize or execute production effects.

pub mod agentops;
pub mod campaign;
pub mod fence;
pub mod harness;
pub mod prefix;

use flate2::read::GzDecoder;
use serde::de::DeserializeOwned;
use std::{fs, io::Read, path::Path};

pub fn read_json<T: DeserializeOwned>(path: impl AsRef<Path>) -> Result<T, String> {
    let path = path.as_ref();
    let bytes = fs::read(path).map_err(|e| format!("read {}: {e}", path.display()))?;
    let parsed = if path.extension().is_some_and(|extension| extension == "gz") {
        let mut decoder = GzDecoder::new(bytes.as_slice());
        let mut decoded = Vec::new();
        decoder.read_to_end(&mut decoded).map_err(|e| format!("decompress {}: {e}", path.display()))?;
        serde_json::from_slice(&decoded)
    } else {
        serde_json::from_slice(&bytes)
    };
    parsed.map_err(|e| format!("parse {}: {e}", path.display()))
}

pub fn write_json<T: serde::Serialize>(path: impl AsRef<Path>, value: &T) -> Result<(), String> {
    let path = path.as_ref();
    let bytes = serde_json::to_vec_pretty(value).map_err(|e| format!("serialize: {e}"))?;
    fs::write(path, [bytes.as_slice(), b"\n"].concat())
        .map_err(|e| format!("write {}: {e}", path.display()))
}
