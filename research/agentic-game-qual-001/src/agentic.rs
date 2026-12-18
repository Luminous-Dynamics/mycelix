//! Production agentic modules compiled directly by the isolated qualification harness.
//!
//! These path declarations deliberately point to the repository's SDK sources;
//! no source file is copied into this harness.

#[allow(clippy::all)]
#[path = "../../../mycelix-workspace/sdk/src/agentic/game_theory.rs"]
pub mod game_theory;

#[path = "../../../mycelix-workspace/sdk/src/agentic/game_theory_validation.rs"]
pub mod game_theory_validation;

#[path = "../../../mycelix-workspace/sdk/src/agentic/game_theory_verified.rs"]
pub mod game_theory_verified;
