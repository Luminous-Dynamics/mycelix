//! Isolated harness for the production finite-game analysis modules.
//!
//! The source modules are compiled as path modules directly from the SDK tree.
//! This preserves their module-level documentation and tests the exact source
//! without copying implementation into the harness.

pub mod agentic;
