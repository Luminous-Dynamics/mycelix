// Copyright (C) 2024-2026 Tristan Stoltz / Luminous Dynamics
// SPDX-License-Identifier: AGPL-3.0-or-later
// Commercial licensing: see COMMERCIAL_LICENSE.md at repository root
//! Fail-closed proof submission boundary for federated learning.
//!
//! A proof record's existence, a caller-supplied `verified` flag, or an unkeyed
//! digest is not cryptographic verification. This endpoint remains disabled until
//! a real receipt verifier is linked and checks the pinned program identity and
//! exact public inputs for the submitted update.

use hdk::prelude::*;

use crate::matl::{GradientWithPoGQInput, PoGQResult};

/// Submit a gradient with cryptographic proof.
///
/// Disabled until this zome verifies a real proof receipt against a pinned
/// verifier identity and checks that the receipt binds the exact model/update,
/// participant, round, and training configuration.
#[hdk_extern]
pub fn submit_gradient_with_proof(_input: GradientWithPoGQInput) -> ExternResult<PoGQResult> {
    Err(wasm_error!(WasmErrorInner::Guest(
        "Proof-backed gradient submission is disabled: this zome does not perform cryptographic receipt verification. A proof record's existence is not proof validity.".to_string()
    )))
}
