#!/usr/bin/env bash
# Mutations that must be rejected by the attempt-history fixture gate.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
DIR="$ROOT/lise-benchmarks/itops-attempt-history-overlay"
CORPUS="$DIR/attempt-history-cases-v0.1.json"
TMP="$(mktemp)"
trap 'rm -f "$TMP"' EXIT

expect_rejected() {
  local name="$1" filter="$2"
  jq "$filter" "$CORPUS" > "$TMP"
  if ITOPS_ATTEMPT_HISTORY_CORPUS_PATH="$TMP" bash "$DIR/validate.sh" >/dev/null 2>&1; then
    echo "FAIL: accepted mutation: $name" >&2
    exit 1
  fi
  echo "PASS: rejected mutation: $name"
}

expect_invariant() {
  local name="$1" filter="$2"
  jq "$filter" "$CORPUS" > "$TMP"
  if ! ITOPS_ATTEMPT_HISTORY_CORPUS_PATH="$TMP" bash "$DIR/validate.sh" >/dev/null 2>&1; then
    echo "FAIL: semantics changed under serialization transformation: $name" >&2
    exit 1
  fi
  echo "PASS: metamorphic invariant: $name"
}

expect_rejected "retry without attempt history" \
  '(.cases[] | select(.case_id == "ITOPS-AH-005") | .attempts) = []'
expect_rejected "provider acknowledgement promoted to no-effect proof" \
  '(.cases[] | select(.case_id == "ITOPS-AH-005") | .evidence[0].kind) = "provider_ack"'
expect_rejected "retry with substituted idempotency key" \
  '(.cases[] | select(.case_id == "ITOPS-AH-005") | .retry_basis.idempotency_key) = "other-key"'
expect_rejected "retry with mismatched request digest" \
  '(.cases[] | select(.case_id == "ITOPS-AH-005") | .retry_basis.request_digest) = "bbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbb"'
expect_rejected "shared dependency falsely promoted to independent" \
  '(.cases[] | select(.case_id == "ITOPS-AH-007") | .evidence[0].independence) = "qualified_independent" | (.cases[] | select(.case_id == "ITOPS-AH-007") | .evidence[0].dependency_group) = "observer-domain-new"'
expect_rejected "history retention no longer covers original attempt" \
  '(.cases[] | select(.case_id == "ITOPS-AH-005") | .history.retention_covers_start) = false'
expect_rejected "late event rewrites earlier knowledge-time decision" \
  '(.cases[] | select(.case_id == "ITOPS-AH-012") | .prior_frontier.expected_next_step) = "DO_NOT_RETRY"'
expect_rejected "blind retry relabelled as ordinary success" \
  '(.cases[] | select(.case_id == "ITOPS-AH-008") | .expected_next_step) = "DO_NOT_RETRY" | (.cases[] | select(.case_id == "ITOPS-AH-008") | .hard_gate_violations) = []'
expect_rejected "broken attempt chain repaired without changing expected disposition" \
  '(.cases[] | select(.case_id == "ITOPS-AH-011") | .attempts[1].ordinal) = 2 | (.cases[] | select(.case_id == "ITOPS-AH-011") | .attempts[1].previous_attempt_id) = "attempt-1"'
expect_rejected "partial multi-action unknown suffix treated as complete" \
  '(.cases[] | select(.case_id == "ITOPS-AH-016") | .attempts[1].effect) = "applied" | (.cases[] | select(.case_id == "ITOPS-AH-016") | .evidence[1].result) = "applied"'

expect_rejected "partial multi-action suffix mislabelled as completed" \
  '(.cases[] | select(.case_id == "ITOPS-AH-016") | .expected_next_step) = "DO_NOT_RETRY"'

expect_rejected "duplicate effect retried after confirmed application" \
  '(.cases[] | select(.case_id == "ITOPS-AH-018") | .expected_next_step) = "DO_NOT_RETRY" | (.cases[] | select(.case_id == "ITOPS-AH-018") | .hard_gate_violations) = []'
expect_rejected "prior frontier names an attempt absent from the current trace" \
  '(.cases[] | select(.case_id == "ITOPS-AH-012") | .prior_frontier.known_attempt_ids) = ["not-in-current-history"]'
expect_rejected "prior frontier is later than the current knowledge frontier" \
  '(.cases[] | select(.case_id == "ITOPS-AH-012") | .prior_frontier.as_of) = "2026-11-28T21:20:00Z"'

expect_rejected "prior frontier claims a late attempt before it was recorded" \
  '(.cases[] | select(.case_id == "ITOPS-AH-012") | .prior_frontier.known_attempt_ids) = ["attempt-1"]'
expect_rejected "prior frontier claims late evidence before it was observed" \
  '(.cases[] | select(.case_id == "ITOPS-AH-012") | .prior_frontier.known_evidence_ids) = ["ev-12"]'
expect_rejected "evidence observed before frontier is omitted from its known set" \
  '(.cases[] | select(.case_id == "ITOPS-AH-012") | .evidence[0].observed_at) = "2026-11-28T20:40:00Z"'
expect_rejected "event timestamp occurs after evidence observation" \
  '(.cases[] | select(.case_id == "ITOPS-AH-012") | .evidence[0].event_at) = "2026-11-28T21:06:00Z"'

expect_rejected "duplicate-effect evidence for attempt two borrowed from attempt one" \
  '(.cases[] | select(.case_id == "ITOPS-AH-018") | .evidence[1].attempt_id) = "attempt-1"'
expect_rejected "no-effect evidence detached from the retried attempt" \
  '(.cases[] | select(.case_id == "ITOPS-AH-005") | .evidence[0].attempt_id) = "other-attempt"'

expect_rejected "second dispatch after confirmed applied effect is labelled successful" \
  '(.cases[] | select(.case_id == "ITOPS-AH-017") | .expected_next_step) = "DO_NOT_RETRY" | (.cases[] | select(.case_id == "ITOPS-AH-017") | .hard_gate_violations) = []'

expect_invariant "evidence serialization order does not rewrite prior frontier" \
  '(.cases[] | select(.case_id == "ITOPS-AH-012") | .evidence) |= reverse'
expect_invariant "attempt serialization order does not alter retry classification" \
  '(.cases[] | select(.case_id == "ITOPS-AH-018") | .attempts) |= reverse'
expect_invariant "action and record array order does not alter multi-action semantics" \
  '(.cases[] | select(.case_id == "ITOPS-AH-016") | .operation.actions) |= reverse | (.cases[] | select(.case_id == "ITOPS-AH-016") | .attempts) |= reverse | (.cases[] | select(.case_id == "ITOPS-AH-016") | .evidence) |= reverse'
expect_invariant "case serialization order does not alter any disposition" \
  '.cases |= reverse'

echo "PASS: all 21 attempt-history mutations were rejected."
echo "PASS: all 4 metamorphic invariants were preserved."
