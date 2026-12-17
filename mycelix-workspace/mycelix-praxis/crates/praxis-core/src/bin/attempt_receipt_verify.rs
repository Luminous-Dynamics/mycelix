// Copyright (C) 2024-2026 Tristan Stoltz / Luminous Dynamics
// SPDX-License-Identifier: AGPL-3.0-or-later
// Commercial licensing: see COMMERCIAL_LICENSE.md at repository root

//! Independent command-line verification for sealed Praxis attempt receipts.
//!
//! The caller supplies the trusted supervisor key and explicit artifact paths.
//! This tool verifies receipt structure, signature and artifact bytes. It does
//! not establish key authority, supervisor independence, candidate identity,
//! guest truth, assessor accreditation or credential eligibility.

use ed25519_dalek::VerifyingKey;
use praxis_core::attempt_receipt::PraxisAttemptReceiptV1;
use std::collections::HashMap;
use std::env;
use std::fs;
use std::path::PathBuf;
use std::process;

const USAGE: &str = "Usage:
  praxis-attempt-receipt-verify \
    --receipt FILE \
    --key-id TRUSTED_KEY_ID \
    --public-key-hex 64_LOWERCASE_HEX_CHARS \
    --artifact ARTIFACT_ID=FILE [--artifact ARTIFACT_ID=FILE ...]

Each declared artifact must be mapped exactly once. The key ID and public key
must come from verifier policy, not from the untrusted receipt.";

#[derive(Debug)]
struct Options {
    receipt_path: PathBuf,
    key_id: String,
    public_key_hex: String,
    artifact_paths: HashMap<String, PathBuf>,
}

fn next_value(args: &mut impl Iterator<Item = String>, option: &str) -> Result<String, String> {
    args.next()
        .filter(|value| !value.trim().is_empty())
        .ok_or_else(|| format!("{option} requires a non-empty value"))
}

fn parse_arguments(args: impl IntoIterator<Item = String>) -> Result<Options, String> {
    let mut args = args.into_iter();
    let mut receipt_path = None;
    let mut key_id = None;
    let mut public_key_hex = None;
    let mut artifact_paths = HashMap::new();

    while let Some(option) = args.next() {
        match option.as_str() {
            "--receipt" => {
                if receipt_path.is_some() {
                    return Err("--receipt may be specified only once".into());
                }
                receipt_path = Some(PathBuf::from(next_value(&mut args, "--receipt")?));
            }
            "--key-id" => {
                if key_id.is_some() {
                    return Err("--key-id may be specified only once".into());
                }
                key_id = Some(next_value(&mut args, "--key-id")?);
            }
            "--public-key-hex" => {
                if public_key_hex.is_some() {
                    return Err("--public-key-hex may be specified only once".into());
                }
                public_key_hex = Some(next_value(&mut args, "--public-key-hex")?);
            }
            "--artifact" => {
                let mapping = next_value(&mut args, "--artifact")?;
                let (artifact_id, path) = mapping
                    .split_once('=')
                    .ok_or_else(|| "--artifact must use ARTIFACT_ID=FILE".to_string())?;
                if artifact_id.trim().is_empty() || path.trim().is_empty() {
                    return Err("--artifact requires a non-empty ID and file path".into());
                }
                if artifact_paths
                    .insert(artifact_id.to_string(), PathBuf::from(path))
                    .is_some()
                {
                    return Err(format!("artifact {artifact_id} was mapped more than once"));
                }
            }
            _ => return Err(format!("unknown argument: {option}")),
        }
    }

    let receipt_path = receipt_path.ok_or_else(|| "missing required --receipt".to_string())?;
    let key_id = key_id.ok_or_else(|| "missing required --key-id".to_string())?;
    let public_key_hex =
        public_key_hex.ok_or_else(|| "missing required --public-key-hex".to_string())?;
    if artifact_paths.is_empty() {
        return Err("at least one --artifact mapping is required".into());
    }

    Ok(Options {
        receipt_path,
        key_id,
        public_key_hex,
        artifact_paths,
    })
}

fn decode_public_key(value: &str) -> Result<[u8; 32], String> {
    if value.len() != 64
        || !value
            .bytes()
            .all(|byte| byte.is_ascii_digit() || (b'a'..=b'f').contains(&byte))
    {
        return Err("public key must be exactly 32 bytes of lowercase hexadecimal".into());
    }

    let mut decoded = [0u8; 32];
    for (index, pair) in value.as_bytes().chunks_exact(2).enumerate() {
        let high =
            hex_nibble(pair[0]).ok_or_else(|| "invalid public-key hexadecimal".to_string())?;
        let low =
            hex_nibble(pair[1]).ok_or_else(|| "invalid public-key hexadecimal".to_string())?;
        decoded[index] = (high << 4) | low;
    }
    Ok(decoded)
}

fn hex_nibble(value: u8) -> Option<u8> {
    match value {
        b'0'..=b'9' => Some(value - b'0'),
        b'a'..=b'f' => Some(value - b'a' + 10),
        _ => None,
    }
}

fn run() -> Result<(), String> {
    let arguments: Vec<String> = env::args().skip(1).collect();
    if (arguments.len() == 1 && arguments[0] == "--help") || arguments.is_empty() {
        println!("{USAGE}");
        return Ok(());
    }

    let options = parse_arguments(arguments)?;
    let public_key_bytes = decode_public_key(&options.public_key_hex)?;
    let verifying_key = VerifyingKey::from_bytes(&public_key_bytes)
        .map_err(|_| "public key is not a valid Ed25519 verifying key".to_string())?;

    let receipt_bytes = fs::read(&options.receipt_path)
        .map_err(|error| format!("could not read receipt file: {error}"))?;
    let receipt: PraxisAttemptReceiptV1 = serde_json::from_slice(&receipt_bytes)
        .map_err(|error| format!("receipt JSON is invalid: {error}"))?;

    let mut artifact_bytes = HashMap::new();
    for (artifact_id, path) in options.artifact_paths {
        let bytes = fs::read(&path)
            .map_err(|error| format!("could not read artifact {artifact_id}: {error}"))?;
        artifact_bytes.insert(artifact_id, bytes);
    }

    receipt
        .verify_integrity(&options.key_id, &verifying_key, &artifact_bytes)
        .map_err(|error| format!("receipt verification failed: {error}"))?;

    println!(
        "VERIFIED: attempt={} status={:?} artifacts={} key_id={}",
        receipt.attempt_id,
        receipt.receipt_status,
        receipt.artifacts.len(),
        options.key_id
    );
    println!(
        "LIMIT: this verifies payload integrity under the supplied key; it does not establish key authority, supervisor independence, guest truth, candidate identity or assessor authority."
    );
    Ok(())
}

fn main() {
    if let Err(error) = run() {
        eprintln!("ERROR: {error}");
        eprintln!("{USAGE}");
        process::exit(1);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn valid_args() -> Vec<String> {
        vec![
            "--receipt".into(),
            "attempt.json".into(),
            "--key-id".into(),
            "trusted-supervisor-v1".into(),
            "--public-key-hex".into(),
            "00".repeat(32),
            "--artifact".into(),
            "host-launch=host.json".into(),
        ]
    }

    #[test]
    fn parser_accepts_explicit_key_and_artifact_mapping() {
        let options = parse_arguments(valid_args()).expect("valid CLI arguments");
        assert_eq!(options.receipt_path, PathBuf::from("attempt.json"));
        assert_eq!(options.key_id, "trusted-supervisor-v1");
        assert_eq!(options.artifact_paths.len(), 1);
    }

    #[test]
    fn parser_rejects_duplicate_artifact_mapping() {
        let mut args = valid_args();
        args.extend(["--artifact".into(), "host-launch=other.json".into()]);
        assert!(
            parse_arguments(args)
                .unwrap_err()
                .contains("mapped more than once")
        );
    }

    #[test]
    fn parser_rejects_missing_artifact_mapping() {
        let args = valid_args()
            .into_iter()
            .filter(|argument| argument != "--artifact" && argument != "host-launch=host.json")
            .collect::<Vec<_>>();
        assert!(
            parse_arguments(args)
                .unwrap_err()
                .contains("at least one --artifact")
        );
    }

    #[test]
    fn public_key_hex_requires_32_lowercase_hex_bytes() {
        assert!(decode_public_key(&"a".repeat(64)).is_ok());
        assert!(decode_public_key(&"A".repeat(64)).is_err());
        assert!(decode_public_key(&"a".repeat(62)).is_err());
    }
}
