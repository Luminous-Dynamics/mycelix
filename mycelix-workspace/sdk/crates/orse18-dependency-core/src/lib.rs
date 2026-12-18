//! Host-independent ORSE-18 typed evidence dependency assessment.
//!
//! The crate deliberately contains only deterministic graph/policy logic and
//! serde/error support. It does not verify signatures, resolve issuers, fetch
//! source material, or establish that evidence is true. Verification status
//! is supplied by an adapter and must be treated as an input assertion.

pub mod independence;
pub mod dependency_graph;

pub use dependency_graph::*;
pub use independence::*;
