# MGA-010 — Independent Transition Finality Model

This is a small executable reference model for two-phase committee rotation: old-committee authorization plus new-committee acceptance, exact epoch progression, digest binding, signer-set membership, idempotent votes, and per-witness anti-equivocation locks.

## Run

```sh
python3 -m unittest discover -s tests -v
```

## Evidence boundary

This model treats signer identities as already authenticated inputs. It does **not** implement Ed25519, COSE, DKG, threshold ECDSA, ML-DSA, Holochain validation, durable witness storage, a remote monotonic anchor, network consensus, or production recovery. It is a state-machine reference model, not a cryptographic verifier.

## Core property

A transition finalizes only if both the old configuration's authorization quorum and the new configuration's acceptance quorum independently sign the same transition digest, with the new epoch exactly old epoch + 1. A witness cannot lock two digests for the same configuration epoch.
