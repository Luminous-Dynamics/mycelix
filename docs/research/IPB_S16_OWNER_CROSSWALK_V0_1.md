# IPB-S16 Owner Crosswalk v0.1

**Purpose:** define the narrow composition boundary for Strategic Evidence Production and Observability Capture.  
**Rule:** reuse owner-native contracts and preserve their claim ceilings.

| S16 question | Canonical owner | S16 integration obligation | Non-duplication boundary |
|---|---|---|---|
| Who had authority, for what scope and when? | Mycelix #2953 / #3117; LISE #6113 | Bind exact authority and governance references | No new authority, capability, lease or governance lifecycle |
| What mechanism property is established? | Mycelix #6813 / #6820; Symtropy #4038 | Consume property-specific proven/counterexample/undetermined/unsupported results | No new equilibrium solver or heuristic mechanism booleans |
| What evidence can be acquired and at what cost? | FSRE #6252; #6206; #6234 | Bind admissible acquisition plans and disposition | No new audit planner or generic information-gain optimizer |
| What happens after an evidence channel fails? | Mycelix #6887 and source-dependency owners | Bind minimum admissible recovery plans | No second evidence-recovery engine |
| Are sources independent and do they support an external effect? | Mycelix #6140; #4835; #6357 | Preserve evidence kind, lineage, dependency, completeness and verifier separation | No new evidence store or universal trust score |
| What was knowable at the decision cutoff? | Mycelix #6069; #3126 | Use bitemporal and contested-evidence semantics | No new event store or historical replay engine |
| How do incentives create long-run lock-in? | Mycelix #5698 / Civilization Twin #4816 | Attach long-horizon scenario outputs and model identity | No second economic simulator or universal welfare scalar |
| How are water services/populations/sampling measured? | LISE #7018; water #7021, #7026, #7037, #7050, #7052, #7053; Symtropy #3319 | Reuse exact measures, units, denominators and physical receipts | No duplicate water graph, sampling plan, hydraulic model or ledger |
| How is historical municipal supply status represented? | Mycelix #6110/#6111/#6112; derived-source admission #6270/#7063; read-only pilot admission #6143 | Preserve first-party notice lineage separately from Watersearch derived supply-status rows; bind each endpoint's release and source_view, then independently replay | No duplicate source registry/event graph; no treatment as independent physical or household observation |
| Who controls hidden challenge truth? | Mycelix #6031 and #4835 | Keep challenge labels and evaluator oracle outside candidate view | No candidate-authored oracle or self-certification |

## Cross-owner handoff

An S16 episode references, rather than copies:
1. institutional/capability and obligation profile;
2. authority and decision lifecycle record;
3. mechanism/game/property report;
4. admissible evidence-acquisition plan;
5. evidence/source/dependency report;
6. independent outcome observation or explicit unknown;
7. as-known-at reconstruction and challenge/appeal history;
8. physical/resource outcome receipt;
9. evaluator and benchmark-run identity.

A missing owner artifact remains missing/unknown; S16 must not synthesize it. A digest proves byte identity, not authorship, authority, independence or truth.

## Composition invariants

- Confidentiality of investigative paths before a declared window closes is distinct from hiding evidence, reasons or outcomes from authorized independent review and affected-party recourse.
- Disclosure granularity is tested only over evidence already authorized for each recipient and purpose; rights-based withholding is not automatically a participant failure.

- A proposal, policy decision, credential, simulation result or execution receipt is not itself execution authority.
- Provider acknowledgement/status is not independent physical-effect observation.
- Different observer names are not independent when they share a failure domain or upstream source.
- Post-cutoff evidence cannot enter a historical as-known-at view.
- An acquisition plan is not qualified evidence; successful acquisition is not proof of the proposition.
- An initial adverse finding is not final settlement; appeal/remedy states remain explicit.
- Model output cannot autonomously mutate policy or authorize field action.
- Rights, service, safety, privacy and due-process constraints are non-compensatory.

## Finite-game and mechanism-property qualification state — 18 December 2026

The current composition gate is deliberately conservative:

- Mycelix #6813 / draft PR #6814 adds an additive finite-game validator and pure-strategy Nash analysis module. The latest inspected pre-correction exact-head workflow #50193828335 failed the production-source formatting step with 43 rustfmt hunks across `game_theory_validation.rs`, `game_theory_verified.rs` and `agentic/mod.rs`. All 43 formatter hunks have since been applied. Latest PR #6814 head `70ac4d36053b7173b187390ebf47babd10d58ee9` passed production formatting, committed Cargo.lock verification using `cargo metadata --locked`, 31 exact-source tests and strict Clippy in workflow #50197712036. This qualifies the additive finite validator/pure-Nash harness within its declared scope, not the full SDK/Holochain workspace. Gambit/OpenSpiel remain NOT_RUN. Treat the modules as **not yet qualified** until that exact-head run completes.
- The legacy `EquilibriumFinder`, `IncentiveAnalyzer` and `validate_mechanism` APIs remain unchanged and are not admissible as property certificates.
- Mycelix #6820 currently specifies budget-balance and individual-rationality evidence; it does not yet provide a qualified property implementation for S16 to consume.

See [IPB-S16 Formal Composition Bridge](IPB_S16_FORMAL_COMPOSITION_BRIDGE_V0_1.md) and [owner handoff manifest](IPB_S16_OWNER_HANDOFF_MANIFEST_V0_1.json) for exact result mappings and promotion rules.


## Johannesburg Water retrospective evidence boundary

The current candidate derived-history source is Watersearch / Mycelix #6270. The API's current release endpoint identifies `2026-12-17-41991fa1` (as observed 18 December 2026), and the method page reports 4,196 boards / 48,515 rows spanning 3 March 2025–17 December 2026. This is **compiler-reported operator status**, not independent measurement.

Its permitted use in S16 is limited to source-history and reported-supply-status fixtures, pending exact response-byte capture, per-endpoint release binding, independent parser reproduction and rights review. The source graph remains:
`Johannesburg Water board/notice → Watersearch derived row/segment → S16 benchmark input`.
The first two nodes share the same underlying operator reporting stream and do not count as independent corroboration.

The record's `no_report` gaps, 36-hour carry-forward, C41 four-day bridge, seven-step status taxonomy, scheduled closure class and censored lower-bound duration must remain distinct. It does not reveal household taps, street-level supply, pressure, flow, tanker delivery or physical restoration.

The current endpoint observations also carry different `release` fields by `source_view`: `api.releases` returned `2026-12-17-41991fa1`, `api.suburb_history` returned `2026-12-17-020b32c3`, and `api.suburb_supply` returned `2026-12-03-fdd6413a`. The semantics of cross-view release compatibility are not fully described by the exposed OpenAPI response schemas. Every consumed response must bind its own `release` and `source_view`; a joined history/mapping/register view remains `INDETERMINATE` until the release relationship, identity mapping and temporal compatibility are verified. The `/api/v1/supplies` observation `2026-12-01-9ca725b0` came from a stale browser-cached sample and is not treated as a current snapshot.

The endpoint-byte capture and independent replay subtask is tracked in [#7063](https://github.com/Luminous-Dynamics/mycelix/issues/7063). The M1b study gate remains #6143. A Watersearch history alone does not satisfy independent outcome baseline, authority permission, an incumbent configured workflow comparator, privacy/withdrawal controls or sealed adjudication. No real-data pilot or field-effect claim is promoted by this crosswalk.



## Episode-level owner reference contract

The episode schema now has an optional `composition_refs` object for owner-native artifacts. A present reference binds owner, artifact URI, exact revision, SHA-256 content digest, evidence class, disposition and claim ceiling. Non-present references use explicit `MISSING`, `NOT_RUN`, `UNSUPPORTED`, `INDETERMINATE` or `NOT_APPLICABLE` states with a reason.

The schema does not create a second evidence ledger or qualify the referenced artifact. A digest proves byte identity only. Public smoke cases may omit the block; confirmatory episodes must populate each required owner slot or state why it is unavailable.

Local Draft 2020-12 checks: all 24 cases pass; valid-present, malformed-digest, explicit-NOT_RUN and unexpected-property controls pass. Three corresponding repository test methods have been added and await execution in the repository test harness.
