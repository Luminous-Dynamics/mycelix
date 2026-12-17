# DAB evidence isolated Rust harness

This package includes the production DAB module by path and supplies test-only stand-ins for the narrow public DeSci type interface it consumes: ArtifactAvailability, ArtifactId, ClaimId, ContentHash, EvidenceArtifact::validate, and crate Error/Result.

It compiles and runs the actual DAB module and its unit tests. It does **not** compile the entire DeSci workspace or validate every canonical type implementation. The existing workspace has unrelated missing module files, which made the previous workspace-wide formatter fail before it inspected DAB.

Commands:
```bash
cargo fmt --manifest-path mycelix-desci/validation/dab-evidence-harness/Cargo.toml -- --check
cargo test --manifest-path mycelix-desci/validation/dab-evidence-harness/Cargo.toml
cargo clippy --manifest-path mycelix-desci/validation/dab-evidence-harness/Cargo.toml --all-targets -- -D warnings
```
