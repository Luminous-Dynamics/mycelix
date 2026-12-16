// Copyright (C) 2024-2026 Tristan Stoltz / Luminous Dynamics
// SPDX-License-Identifier: AGPL-3.0-or-later
// Commercial licensing: see COMMERCIAL_LICENSE.md at repository root
//! Mandatory gradient proof enforcement for trustless FL.
//!
//! Gradients must include a valid zkSTARK proof before acceptance.

use hdk::prelude::*;
use federated_learning_integrity::*;

use crate::matl::{GradientWithPoGQInput, PoGQResult};

/// Submit gradient with mandatory proof (trustless path)
///
/// This is the REQUIRED submission path for trustless FL. The gradient
/// must include a valid zkSTARK proof. The proof is verified and linked
/// before the gradient is accepted.
/// Submit gradient with proof (disabled until real receipt verification is integrated).
///
/// SECURITY: The former implementation accepted the existence of a GradientProof
/// DHT record as evidence of verification. Entry existence and caller-supplied
/// `verified` fields are not cryptographic proof verification.
#[hdk_extern]
pub fn submit_gradient_with_proof(_input: GradientWithPoGQInput) -> ExternResult<PoGQResult> {
    Err(wasm_error!(WasmErrorInner::Guest(
        "Proof-backed gradient submission is disabled: no cryptographic receipt verification is performed by this zome. A proof record's existence is not proof validity.".to_string()
    )))
}
