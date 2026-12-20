# FSRE programme resources

- [Service trajectory floor binding v0.1](TRAJECTORY_FLOOR_BINDING_V0_1.md)
- [Trajectory-floor JSON Schema](trajectory-floor-binding.schema-v0.1.json)
- [Public fixture](trajectory-floor-binding-fixtures-v0.1.json.gz.b64)
- [Python reference](validate_trajectory_floor_binding.py)
- [Independent Go oracle](go-oracle/)
- [Issue #6941: trajectory-floor binding](https://github.com/Luminous-Dynamics/mycelix/issues/6941)
- [PR #6940: dependency-aware substitutability](https://github.com/Luminous-Dynamics/mycelix/pull/6940)

This focused branch contains the v0.1 trajectory-floor binding profile and public synthetic conformance suite. It consumes the existing trajectory report format and upstream substitutability disposition; it does not vendor or reimplement their engines. The broader FSRE programme remains in draft PR #6104 pending reconciliation with current `main`.
