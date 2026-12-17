# Local Results — Care Eligibility + Bitstring Status v0.1

**Run date:** 2026-12-17  
**Runtime:** Python 3.13.5; policy logic uses the standard library. `jsonschema` was used only for JSON Schema meta-validation.

## Observed results

| Check | Observed | Meaning |
|---|---:|---|
| Combined unit tests | 54 / 54 passed | Pure reference-oracle behavior only |
| JSON Schema meta-validation | 3 / 3 passed | Draft 2020-12 structural validity; not production schema integration |
| Credential/consent adversarial sweep | 10,000 cases / 19 mutation families | Zero negative admissions; positive control ELIGIBLE |
| Bitstring status adversarial sweep | 10,000 cases / 14 mutation families | Zero negative admissions; positive control ELIGIBLE |
| Integer-equivalent index collision | Detected | `83241` and `00083241` are the same slot within one list and purpose |
| Optional BitstringStatusListCredential `id` | Accepted | The trusted adapter binds the response to the dereference URL instead |
| Custom status-purpose value | Held as INDETERMINATE | W3C allows ecosystem-defined strings; this care profile does not interpret unknown semantics |

The credential/consent sweep returned 5,790 INDETERMINATE and 4,210 INELIGIBLE dispositions. The Bitstring sweep returned 6,154 INDETERMINATE and 3,846 INELIGIBLE dispositions. These are deterministic mutation denominators, not statistical deployment observations.

## What this does not establish

No cryptographic signature verification, status-list HTTP fetch, GZIP decompression, bitstring expansion/decoding, Holochain conductor/DHT execution, source-roster completeness, currentness/finality guarantee, multi-agent propagation, effect-boundary enforcement, alternate-route exclusion, or independent replication occurred. The oracle consumes adapter assertions such as proof-verification result and decoded status bit; it does not authenticate them.

The tests prove the reference code respects its declared synthetic semantics. They do not prove that Mycelix's current issuer/consumer implementation satisfies the contract.

## Reproduction

```bash
python3 -m unittest discover -s tests -v
python3 benchmarks/bench_v0.py
python3 benchmarks/bench_status_list_v0.py
```
