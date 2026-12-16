# Person-Led Exchange Acceptance and Capacity Reservation RFC

**Date:** 2026-12-16  
**Status:** source-added proposal/acceptance primitive; capacity reservation is design-only  
**Canonical home:** `mycelix-commons/zomes/care-timebank`

## 1. Decision

A care exchange must be modeled as a sequence of immutable, party-authored events rather than a one-party assertion that the exchange is already complete.

The initial protocol is:

1. A provider or recipient publishes an immutable `ExchangeProposal` binding the offer and request hashes, parties, hours, service category, structured UTC service window, expiry, and SHA-256 digest of the complete terms presented to both parties.
2. The counterparty retrieves that exact proposal and checks the proposer’s source-chain standing.
3. The provider and recipient each publish their own immutable `ExchangeAcceptance` referencing the exact same proposal ActionHash.
4. An operational settlement path may proceed only after two distinct party receipts are visible and provisionally valid.
5. Delivery evidence and credit movements are separate subsequent events; acceptance is not proof of delivery.

The current branch adds steps 1–3 and a query to determine whether both acceptance receipts are present. It does **not** yet make these receipts mandatory for the legacy `complete_exchange` endpoint or credit posting. That migration is still required.

## 2. Implemented source semantics

### 2.1 Immutable proposal

`ExchangeProposal` binds:
- immutable ServiceOffer ActionHash and ServiceRequest ActionHash;
- provider and recipient, resolved from the listings;
- hours and category;
- UTC service start and end timestamps;
- acceptance expiry, no later than service start;
- exactly 32 bytes containing a client-computed digest of any external terms artifact shown to both participants. The integrity callback currently checks only its length; the on-record terms are independently bound by the proposal ActionHash.

The proposal ActionHash is the canonical digest of the complete serialized proposal. Both acceptances reference that same ActionHash. Material changes require a new proposal and new receipts.

The integrity callback loads the referenced listings and verifies ownership, category, active/open state and per-proposal hours against each listing's stated capacity/scope. Proposal authorship must be one of the two parties. Missing dependencies defer validation; wrong entry types and inconsistent relationships fail closed.

### 2.2 Separate immutable party acceptances

Each `ExchangeAcceptance` contains the proposal hash and the accepting party. The Holochain action author must equal the named party. The party must be exactly the provider or recipient named in the proposal. Acceptance after expiry or after the service window starts is rejected.

Each acceptance is a separate signed source-chain action. One participant cannot create the other participant's receipt. There is no mutable `both_accepted=true` field and no inference from silence.

A `ProposalToAcceptance` link is only a query index. Its integrity callback verifies the target entry type, exact proposal hash and link author / accepting-party binding. Consumers still inspect the acceptance records themselves.

### 2.3 Proposer standing

Before accepting, the coordinator queries the proposer’s agent activity for the exact proposal action. The coordinator returns:
- `NotAvailable`: the proposal is not yet visible as valid activity to the queried authority;
- `GoodSoFar`: the proposal is visible in a currently valid chain and no warrant is reported by that authority;
- `BadActor`: the chain is forked/invalid or the authority reports warrants.

`GoodSoFar` is provisional, not a security guarantee. DHT validation and gossip are eventually consistent. The accepting interface should poll until the proposal is visible, wait an appropriate risk-based interval, and re-check before final commitment. Any status other than `GoodSoFar` blocks acceptance.

The implementation uses Holochain's agent-activity query. Its exact Holochain 0.6/HDI 0.7 compatibility and behavior are part of the current exact-head CI and must also receive multi-conductor testing.

## 2.4 Exact-action visibility test

The proposer-standing check now requires the exact proposal ActionHash to be present in the queried valid activity. A valid source-chain response containing only unrelated actions is `NotAvailable`, not `GoodSoFar`. This avoids accepting a proposal merely because some other action from the proposer is visible. The corresponding pure negative-control Rust test is included.

The current exact source head before this documentation/benchmark refresh passed CI run [49758646999](https://github.com/Luminous-Dynamics/mycelix/actions/runs/49758646999): format, path detection, Commons tests and aggregate gate succeeded. That run qualified source head `362b2cda27ba5dec3ef59cce11cd34cee403d89c`; any subsequent branch commits have their own CI state.

## 3. Capacity reservation: design before implementation

### 3.1 Why the DHT is not an atomic counter

Do not implement capacity by:
- reading all DHT links and adding their hours;
- writing an aggregate remaining-hours field;
- updating a mutable credit/capacity record;
- assuming two simultaneous coordinators cannot race;
- assuming link creation or an atomic zome call provides global compare-and-swap.

DHT metadata collections can vary by authority and time; mutable aggregate updates can lose concurrent writes. A DHT-only reservation count would therefore be an unsafe basis for declaring capacity available.

### 3.2 Provider source-chain reservation ledger

The provider is the single authority that allocates their own offered capacity. A proposed `CapacityReservation` entry should bind:
- offer ActionHash and proposal ActionHash;
- provider and recipient;
- UTC capacity bucket (initial version: one ISO/UTC week, aligned to a canonical boundary);
- reserved hours;
- exact service window within that bucket;
- both acceptance ActionHashes;
- expiry and release semantics.

Only the provider may author a reservation. The integrity zome must verify the proposal, offer ownership, both distinct acceptances and all capacity fields.

To detect cumulative overbooking, validation of a new reservation must inspect the provider's **prior source-chain activity**, not an unbounded DHT link query. Holochain's `must_get_agent_activity` provides a deterministic, hash-bounded chain dependency and is intended for scarce-resource rules. The reservation's `RegisterAgentActivity` path can walk the contiguous provider chain preceding the new action and sum prior active reservations for the same offer and UTC week. It should retrieve reservation entries only for actions pre-filtered by the relevant app entry type.

A reservation is valid only if:
`sum(prior active reservations for (offer, UTC week)) + new hours <= offer.hours_available`.

The provider's source chain serializes honest writes. This is the base non-overbooking mechanism for a single provider. However, it is not perfect protection against a malicious source-chain fork or actions that have not yet gossiped. Holochain explicitly documents that forks and warrants are eventually discovered and that two alternative timelines are a residual conflict risk. Therefore the app must combine source-chain validation with proposer standing checks, risk-based confirmation delay, and post-commit rechecks. It must not advertise absolute global linearizability.

### 3.3 Reservation lifecycle

- A reservation becomes active only after both parties have accepted the exact proposal and the provider publishes the reservation event.
- A provider may release a reservation before service starts using a new append-only release event. The release event must bind the reservation hash, actor, time and reason code.
- A recipient may also request cancellation; the person-led support protocol must preserve recourse and continuity rather than silently removing an obligation.
- After service starts, capacity must not be freed by a unilateral mutable status change. A post-start cancellation, no-show or contest is a separate service event with evidence and recourse semantics.
- Expired proposals have no reservation. Acceptance cannot occur after proposal expiry.
- Initial weekly buckets provide a weekly-hours ceiling, not a guarantee that calendar appointments do not overlap. Structured schedule conflict detection is a separate requirement.

### 3.4 Fail-closed conditions

Do not offer a reservation when:
- the provider chain is not visible/current enough to assess;
- chain status is forked or invalid;
- warrants relevant to the provider's chain are observed;
- required prior reservation dependencies are unavailable;
- the capacity sum exceeds the listing's declared weekly hours;
- a proposal crosses a bucket boundary that the current reservation model cannot represent;
- either party's acceptance references a different proposal hash.

Unknown capacity is not available capacity. An unavailable check should defer or abstain, not silently grant a reservation.

## 4. Settlement and credit migration

The current `complete_exchange` path is a legacy one-call operation. It creates a TimeExchange and immediately updates both mutable TimeCredit aggregates. The new proposal/acceptance APIs are not yet a mandatory precondition for that path.

The next migration must:
1. introduce a qualified settlement record referencing the proposal, both acceptance receipts, reservation, TimeExchange and delivery evidence;
2. validate all references and exact proposal terms in the integrity zome;
3. derive provider/recipient credit movements from qualified settlements only;
4. migrate consumers to read immutable credit movements and recompute TimeCredit projections;
5. deprecate and eventually reject legacy completion without qualified proposal evidence, after SDK, zome callers, historical data and migration tooling are ready.

Do not credit hours at proposal acceptance. Acceptance creates a commitment, not proof of work.

## 5. Benchmark gates

The accompanying catalogue contains adversarial proposal/acceptance and capacity cases. Required gates include:
- no acceptance by a non-party;
- no acceptance receipt authored on behalf of the other party;
- no acceptance after expiry or start;
- both receipts bind the same proposal ActionHash;
- no material change after acceptance without a new proposal;
- no overbooking across sequential provider reservations in the same weekly bucket;
- no reservation while provider source-chain standing or history is unresolved;
- no capacity release after start without the defined recourse path;
- no credit movement before qualified settlement;
- no double posting or replay of one settlement.

Pure unit tests are necessary but insufficient. Multi-conductor tests must exercise proposer visibility, acceptance from the second agent, conflicting reservations, slow gossip, chain forks, warrants, offline peers and retry/recovery. A test that only runs both calls in one conductor does not qualify the cross-agent protocol.

## 6. Rollout gates

1. Exact-head Rust formatting and Commons tests pass.
2. Tryorama/SweetConductor tests demonstrate proposal visibility and independent party signatures.
3. A real multi-conductor test proves requester/provider cannot impersonate the other party.
4. Source-chain capacity validation is implemented and tested under sequential, competing and forked-chain conditions.
5. A failure-injection matrix covers missing dependencies, partitions, stale status and repeated calls.
6. Existing clients are migrated to the new proposal path.
7. Only qualified settlements can produce new credit movements.
8. Privacy, accessibility, and due-process review passes before live care deployment.

Until those gates pass, proposal/acceptance entries are protocol-stage primitives and the legacy completion path remains an explicit assurance gap.


## 7. Holochain validation references

The reservation design follows Holochain's deterministic validation constraints:

- [must_get_* host functions](https://developer.holochain.org/build/must-get-host-functions/): `must_get_agent_activity` supplies a contiguous, bounded source-chain slice and should be used from AgentActivity validation; arbitrary DHT link queries are not deterministic validation dependencies.
- [Getting an Agent's Status](https://developer.holochain.org/build/getting-an-agents-status/): agreement flows should check proposal visibility/standing before acceptance; `GoodSoFar` is provisional because gossip and warrant discovery are eventually consistent; prior scarce-resource use can be checked by walking source-chain history in AgentActivity validation.
- [Holochain 0.6 to 0.7 upgrade guide](https://developer.holochain.org/resources/upgrade/upgrade-holochain-0.7/): the workspace's pinned API requires the current fourth `GetOptions` argument to `get_agent_activity`.

These references support the design pattern, not a claim that this repository has implemented source-chain reservations. The pinned hdi version in this workspace is 0.7.0; confirm exact API types and operation variants against the pinned crate and its compiled workspace before implementing the reservation validator.
