// Copyright (C) 2024-2026 Tristan Stoltz / Luminous Dynamics
// SPDX-License-Identifier: AGPL-3.0-or-later
// Commercial licensing: see COMMERCIAL_LICENSE.md at repository root
//! Historical actor-access assessment.
//!
//! This module evaluates whether qualified, analyst-admissible evidence directly
//! supports a specific actor-access event before a historical cutoff. It does
//! not authenticate evidence, verify upstream receipts, infer source
//! independence, or decide whether the underlying proposition is true.
//!
//! Crucially, the stages are independent observations, not an implication
//! ladder: a designation does not imply dispatch; dispatch does not imply
//! receipt; receipt does not imply exposure; exposure does not imply
//! comprehension. Public availability is tracked separately from any
//! individual actor's exposure.

use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::fmt;

/// A closed interval of possible event times, in Unix seconds.
///
/// Both endpoints are inclusive. Use the interval to preserve date-only or
/// otherwise uncertain event timing instead of inventing a point timestamp.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct TimeInterval {
    /// Earliest plausible event time, inclusive.
    pub earliest: u64,
    /// Latest plausible event time, inclusive.
    pub latest: u64,
}

impl TimeInterval {
    /// Returns whether the interval is well-formed.
    pub fn is_valid(self) -> bool {
        self.earliest <= self.latest
    }

    fn relation_to_cutoff(self, cutoff: u64) -> CutoffRelation {
        if !self.is_valid() {
            CutoffRelation::Invalid
        } else if self.latest <= cutoff {
            CutoffRelation::BeforeOrAt
        } else if self.earliest > cutoff {
            CutoffRelation::After
        } else {
            CutoffRelation::Overlaps
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum CutoffRelation {
    BeforeOrAt,
    After,
    Overlaps,
    Invalid,
}

/// Directly asserted actor-access event.
///
/// These variants deliberately do not imply one another.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ActorAccessKind {
    /// A document names the actor as an intended recipient.
    RecipientDesignation,
    /// A dispatch record says the material was sent.
    DispatchRecorded,
    /// A qualified record establishes receipt by the actor.
    ReceiptVerified,
    /// A qualified record establishes possession by the actor.
    PossessionVerified,
    /// A qualified record establishes exposure to the relevant content.
    ContentExposureDemonstrated,
    /// A qualified record directly demonstrates comprehension of the content.
    ComprehensionDemonstrated,
}

impl ActorAccessKind {
    fn is_knowledge_bearing(self) -> bool {
        matches!(
            self,
            Self::ContentExposureDemonstrated | Self::ComprehensionDemonstrated
        )
    }
}

/// Upstream qualification state supplied by the canonical evidence owner.
///
/// This module consumes the disposition; it does not perform cryptographic,
/// institutional, custody, or statistical-independence verification itself.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum UpstreamQualification {
    /// The canonical upstream verifier qualified this evidence record.
    Verified,
    /// Qualification is absent, incomplete, or unresolved.
    Unknown,
    /// The canonical upstream verifier rejected this evidence record.
    Rejected,
}

/// What a historical evidence record asserts.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "assertion", rename_all = "snake_case")]
pub enum HistoricalAssertion {
    /// A direct assertion about a specific actor's access to specific content.
    ActorAccess {
        /// Exact actor identifier; no name-only fuzzy matching is performed.
        actor_id: String,
        /// The access stage directly asserted by this record.
        event_kind: ActorAccessKind,
        /// Interval during which the access event may have occurred.
        event_time: Option<TimeInterval>,
    },
    /// A record that the source became publicly available.
    ///
    /// This establishes availability, not that any individual encountered,
    /// read, or understood the source.
    PublicRelease {
        /// First evidenced public-availability time, Unix seconds.
        released_at: u64,
    },
}

/// One evidence record consumed by the historical-access evaluator.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct HistoricalEvidenceRecord {
    /// Stable identifier for this evidence record/manifestation.
    pub evidence_id: String,
    /// Identifier of the historical source to which the assertion relates.
    pub target_source_id: String,
    /// Exact proposition identifier; no semantic inference is performed here.
    pub proposition_id: String,
    /// When the supporting evidence record itself was created.
    pub evidence_record_created_at: Option<u64>,
    /// When this analyst or declared research process could first access it.
    pub analyst_available_at: Option<u64>,
    /// Upstream verification disposition owned by the canonical evidence layer.
    pub upstream_qualification: UpstreamQualification,
    /// Reference to the canonical upstream qualification/custody receipt.
    pub upstream_qualification_receipt_ref: Option<String>,
    /// The specific historical assertion carried by this record.
    pub assertion: HistoricalAssertion,
}

/// Query defining the actor, proposition, and two independent time cutoffs.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct HistoricalKnowledgeQuery {
    /// Exact actor identifier being assessed.
    pub actor_id: String,
    /// Exact proposition identifier being assessed.
    pub proposition_id: String,
    /// Historical cutoff for what the actor may have encountered.
    pub actor_cutoff: u64,
    /// Cutoff for what evidence the analyst may use in this assessment.
    pub analyst_cutoff: u64,
}

/// Directly observed access stages. No field is inferred from another field.
#[derive(Debug, Default, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ActorAccessStages {
    /// A qualified record designated the actor as recipient.
    pub recipient_designation_recorded: bool,
    /// A qualified record documented dispatch to the actor.
    pub dispatch_recorded: bool,
    /// Receipt by the actor was directly verified.
    pub receipt_verified: bool,
    /// Possession by the actor was directly verified.
    pub possession_verified: bool,
    /// Exposure to the relevant content was directly demonstrated.
    pub content_exposure_demonstrated: bool,
    /// Comprehension of the relevant content was directly demonstrated.
    pub comprehension_demonstrated: bool,
}

/// Whether the evidence demonstrates content knowledge at the actor cutoff.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum KnowledgeDisposition {
    /// At least one qualified, admissible content-exposure or comprehension
    /// assertion is within the actor cutoff.
    Demonstrated,
    /// No qualifying evidence demonstrates content knowledge. This is not a
    /// finding that the actor did not know the proposition.
    NotDemonstrated,
    /// Potentially relevant evidence exists, but its time or qualification is
    /// unresolved at the requested cutoff.
    Indeterminate,
}

/// Per-record result; retained so callers can inspect every inclusion/exclusion.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct RecordAssessment {
    /// Evidence record identifier.
    pub evidence_id: String,
    /// Machine-readable disposition for this record.
    pub disposition: RecordDisposition,
}

/// Machine-readable reason why an evidence record did or did not contribute.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RecordDisposition {
    /// Qualified evidence was admissible and contributed to the assessment.
    AdmittedActorAccess,
    /// Qualified evidence establishes public availability by the actor cutoff.
    AdmittedPublicRelease,
    /// The evidence concerns a different proposition.
    DifferentProposition,
    /// The evidence concerns a different actor.
    DifferentActor,
    /// The upstream verifier rejected the evidence.
    UpstreamRejected,
    /// Upstream qualification is unknown or incomplete.
    UpstreamQualificationUnknown,
    /// A Verified disposition was supplied without its canonical receipt ref.
    MissingUpstreamReceipt,
    /// The supporting evidence record's creation time is unknown.
    MissingEvidenceRecordCreationTime,
    /// The supporting evidence record was created after the analyst cutoff.
    EvidenceRecordCreatedAfterAnalystCutoff,
    /// When the analyst could access the evidence record is unknown.
    UnknownAnalystAvailability,
    /// The analyst could access the evidence only after the analyst cutoff.
    EvidenceUnavailableAtAnalystCutoff,
    /// Actor-access event time is absent.
    MissingActorEventTime,
    /// Actor-access interval is malformed.
    InvalidActorEventTime,
    /// Event is wholly after the actor cutoff.
    ActorEventAfterCutoff,
    /// Event interval straddles the actor cutoff.
    ActorEventOverlapsCutoff,
    /// Public release occurred after the actor cutoff.
    PublicReleaseAfterActorCutoff,
}

/// Full assessment with separate actor knowledge and public availability results.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct HistoricalKnowledgeAssessment {
    /// Directly supported actor-access stages.
    pub stages: ActorAccessStages,
    /// Whether content knowledge is demonstrated, not demonstrated, or unknown.
    pub knowledge: KnowledgeDisposition,
    /// Sources with qualified public-release evidence at or before actor cutoff.
    pub publicly_available_source_ids: Vec<String>,
    /// Sources whose public-release status could not be resolved from admissible evidence.
    pub public_availability_unresolved_source_ids: Vec<String>,
    /// Per-record dispositions, sorted by evidence identifier.
    pub records: Vec<RecordAssessment>,
}

/// Invalid query or contradictory duplicate-evidence identity.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum AssessmentError {
    /// Actor or proposition identifiers must be non-empty.
    EmptyQueryIdentifier,
    /// Evidence identifiers must be non-empty.
    EmptyEvidenceIdentifier,
    /// One evidence ID was supplied more than once with different contents.
    ConflictingDuplicateEvidenceId(String),
}

impl fmt::Display for AssessmentError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::EmptyQueryIdentifier => {
                write!(formatter, "actor_id and proposition_id must be non-empty")
            }
            Self::EmptyEvidenceIdentifier => write!(formatter, "evidence_id must be non-empty"),
            Self::ConflictingDuplicateEvidenceId(id) => {
                write!(formatter, "conflicting duplicate evidence_id: {id}")
            }
        }
    }
}

impl std::error::Error for AssessmentError {}

/// Assess historical actor knowledge using two independent temporal cutoffs.
///
/// actor_cutoff limits when the actor-access event may have occurred.
/// analyst_cutoff limits when the evidence record itself was created and
/// available to the analyst. A later-created retrospective source may support
/// an earlier actor event when it is available to the analyst by the analyst
/// cutoff; it cannot be used by an analyst whose cutoff precedes that record.
///
/// Upstream receipts and qualification dispositions are consumed as supplied.
/// This function does not verify their signatures, authority, completeness,
/// independence, rights, or truth.
pub fn assess_historical_knowledge(
    query: &HistoricalKnowledgeQuery,
    evidence: &[HistoricalEvidenceRecord],
) -> Result<HistoricalKnowledgeAssessment, AssessmentError> {
    if query.actor_id.trim().is_empty() || query.proposition_id.trim().is_empty() {
        return Err(AssessmentError::EmptyQueryIdentifier);
    }

    // Canonicalize by stable evidence ID. Exact duplicates are harmless and do
    // not inflate support; conflicting duplicates fail closed.
    let mut unique = BTreeMap::new();
    for record in evidence {
        if record.evidence_id.trim().is_empty() {
            return Err(AssessmentError::EmptyEvidenceIdentifier);
        }
        if let Some(previous) = unique.get(&record.evidence_id) {
            if previous != record {
                return Err(AssessmentError::ConflictingDuplicateEvidenceId(
                    record.evidence_id.clone(),
                ));
            }
        } else {
            unique.insert(record.evidence_id.clone(), record.clone());
        }
    }

    let mut stages = ActorAccessStages::default();
    let mut knowledge_uncertain = false;
    let mut publicly_available_source_ids = Vec::new();
    let mut public_availability_unresolved_source_ids = Vec::new();
    let mut records = Vec::with_capacity(unique.len());

    for record in unique.values() {
        if record.proposition_id != query.proposition_id {
            records.push(RecordAssessment {
                evidence_id: record.evidence_id.clone(),
                disposition: RecordDisposition::DifferentProposition,
            });
            continue;
        }

        let actor_event_kind = match &record.assertion {
            HistoricalAssertion::ActorAccess {
                actor_id,
                event_kind,
                ..
            } => {
                if actor_id != &query.actor_id {
                    records.push(RecordAssessment {
                        evidence_id: record.evidence_id.clone(),
                        disposition: RecordDisposition::DifferentActor,
                    });
                    continue;
                }
                Some(*event_kind)
            }
            HistoricalAssertion::PublicRelease { .. } => None,
        };

        // Establish analyst-time admissibility before interpreting qualification.
        // A record created or obtained after the analyst cutoff cannot make the
        // historical assessment indeterminate at that earlier analyst cutoff.
        let creation_time = match record.evidence_record_created_at {
            Some(value) => value,
            None => {
                if actor_event_kind.is_some_and(ActorAccessKind::is_knowledge_bearing) {
                    knowledge_uncertain = true;
                }
                if matches!(&record.assertion, HistoricalAssertion::PublicRelease { .. }) {
                    public_availability_unresolved_source_ids.push(record.target_source_id.clone());
                }
                records.push(RecordAssessment {
                    evidence_id: record.evidence_id.clone(),
                    disposition: RecordDisposition::MissingEvidenceRecordCreationTime,
                });
                continue;
            }
        };
        if creation_time > query.analyst_cutoff {
            records.push(RecordAssessment {
                evidence_id: record.evidence_id.clone(),
                disposition: RecordDisposition::EvidenceRecordCreatedAfterAnalystCutoff,
            });
            continue;
        }

        let analyst_available_at = match record.analyst_available_at {
            Some(value) => value,
            None => {
                if actor_event_kind.is_some_and(ActorAccessKind::is_knowledge_bearing) {
                    knowledge_uncertain = true;
                }
                if matches!(&record.assertion, HistoricalAssertion::PublicRelease { .. }) {
                    public_availability_unresolved_source_ids
                        .push(record.target_source_id.clone());
                }
                records.push(RecordAssessment {
                    evidence_id: record.evidence_id.clone(),
                    disposition: RecordDisposition::UnknownAnalystAvailability,
                });
                continue;
            }
        };
        if analyst_available_at < creation_time {
            if actor_event_kind.is_some_and(ActorAccessKind::is_knowledge_bearing) {
                knowledge_uncertain = true;
            }
            if matches!(&record.assertion, HistoricalAssertion::PublicRelease { .. }) {
                public_availability_unresolved_source_ids.push(record.target_source_id.clone());
            }
            records.push(RecordAssessment {
                evidence_id: record.evidence_id.clone(),
                disposition: RecordDisposition::UnknownAnalystAvailability,
            });
            continue;
        }
        if analyst_available_at > query.analyst_cutoff {
            records.push(RecordAssessment {
                evidence_id: record.evidence_id.clone(),
                disposition: RecordDisposition::EvidenceUnavailableAtAnalystCutoff,
            });
            continue;
        }

        // The upstream evidence owner remains authoritative for custody,
        // signatures, authority, lineage and qualification. We only consume its
        // typed disposition and receipt reference here.
        let prequalification = match record.upstream_qualification {
            UpstreamQualification::Rejected => Some(RecordDisposition::UpstreamRejected),
            UpstreamQualification::Unknown => {
                if actor_event_kind.is_some_and(ActorAccessKind::is_knowledge_bearing) {
                    knowledge_uncertain = true;
                }
                if matches!(&record.assertion, HistoricalAssertion::PublicRelease { .. }) {
                    public_availability_unresolved_source_ids
                        .push(record.target_source_id.clone());
                }
                Some(RecordDisposition::UpstreamQualificationUnknown)
            }
            UpstreamQualification::Verified
                if record
                    .upstream_qualification_receipt_ref
                    .as_deref()
                    .is_none_or(str::is_empty) =>
            {
                if actor_event_kind.is_some_and(ActorAccessKind::is_knowledge_bearing) {
                    knowledge_uncertain = true;
                }
                if matches!(&record.assertion, HistoricalAssertion::PublicRelease { .. }) {
                    public_availability_unresolved_source_ids
                        .push(record.target_source_id.clone());
                }
                Some(RecordDisposition::MissingUpstreamReceipt)
            }
            UpstreamQualification::Verified => None,
        };
        if let Some(disposition) = prequalification {
            records.push(RecordAssessment {
                evidence_id: record.evidence_id.clone(),
                disposition,
            });
            continue;
        }

        match &record.assertion {
            HistoricalAssertion::ActorAccess {
                event_kind,
                event_time,
                ..
            } => {
                let Some(event_time) = event_time else {
                    if event_kind.is_knowledge_bearing() {
                        knowledge_uncertain = true;
                    }
                    records.push(RecordAssessment {
                        evidence_id: record.evidence_id.clone(),
                        disposition: RecordDisposition::MissingActorEventTime,
                    });
                    continue;
                };

                match event_time.relation_to_cutoff(query.actor_cutoff) {
                    CutoffRelation::Invalid => {
                        if event_kind.is_knowledge_bearing() {
                            knowledge_uncertain = true;
                        }
                        records.push(RecordAssessment {
                            evidence_id: record.evidence_id.clone(),
                            disposition: RecordDisposition::InvalidActorEventTime,
                        });
                    }
                    CutoffRelation::After => records.push(RecordAssessment {
                        evidence_id: record.evidence_id.clone(),
                        disposition: RecordDisposition::ActorEventAfterCutoff,
                    }),
                    CutoffRelation::Overlaps => {
                        if event_kind.is_knowledge_bearing() {
                            knowledge_uncertain = true;
                        }
                        records.push(RecordAssessment {
                            evidence_id: record.evidence_id.clone(),
                            disposition: RecordDisposition::ActorEventOverlapsCutoff,
                        });
                    }
                    CutoffRelation::BeforeOrAt => {
                        match event_kind {
                            ActorAccessKind::RecipientDesignation => {
                                stages.recipient_designation_recorded = true;
                            }
                            ActorAccessKind::DispatchRecorded => {
                                stages.dispatch_recorded = true;
                            }
                            ActorAccessKind::ReceiptVerified => stages.receipt_verified = true,
                            ActorAccessKind::PossessionVerified => {
                                stages.possession_verified = true;
                            }
                            ActorAccessKind::ContentExposureDemonstrated => {
                                stages.content_exposure_demonstrated = true;
                            }
                            ActorAccessKind::ComprehensionDemonstrated => {
                                stages.comprehension_demonstrated = true;
                            }
                        }
                        records.push(RecordAssessment {
                            evidence_id: record.evidence_id.clone(),
                            disposition: RecordDisposition::AdmittedActorAccess,
                        });
                    }
                }
            }
            HistoricalAssertion::PublicRelease { released_at } => {
                if *released_at <= query.actor_cutoff {
                    publicly_available_source_ids.push(record.target_source_id.clone());
                    records.push(RecordAssessment {
                        evidence_id: record.evidence_id.clone(),
                        disposition: RecordDisposition::AdmittedPublicRelease,
                    });
                } else {
                    records.push(RecordAssessment {
                        evidence_id: record.evidence_id.clone(),
                        disposition: RecordDisposition::PublicReleaseAfterActorCutoff,
                    });
                }
            }
        }
    }

    publicly_available_source_ids.sort();
    publicly_available_source_ids.dedup();
    public_availability_unresolved_source_ids.sort();
    public_availability_unresolved_source_ids.dedup();
    records.sort_by(|left, right| left.evidence_id.cmp(&right.evidence_id));

    let actor_knowledge_demonstrated =
        stages.content_exposure_demonstrated || stages.comprehension_demonstrated;
    let knowledge = if actor_knowledge_demonstrated {
        KnowledgeDisposition::Demonstrated
    } else if knowledge_uncertain {
        KnowledgeDisposition::Indeterminate
    } else {
        KnowledgeDisposition::NotDemonstrated
    };

    Ok(HistoricalKnowledgeAssessment {
        stages,
        knowledge,
        publicly_available_source_ids,
        public_availability_unresolved_source_ids,
        records,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    const ACTOR: &str = "did:example:official-1";
    const PROPOSITION: &str = "mol-camera-follow-on-plan";
    const ACTOR_CUTOFF: u64 = 1_000;
    const ANALYST_CUTOFF: u64 = 10_000;

    fn query() -> HistoricalKnowledgeQuery {
        HistoricalKnowledgeQuery {
            actor_id: ACTOR.to_string(),
            proposition_id: PROPOSITION.to_string(),
            actor_cutoff: ACTOR_CUTOFF,
            analyst_cutoff: ANALYST_CUTOFF,
        }
    }

    fn actor_record(
        id: &str,
        kind: ActorAccessKind,
        time: Option<TimeInterval>,
    ) -> HistoricalEvidenceRecord {
        HistoricalEvidenceRecord {
            evidence_id: id.to_string(),
            target_source_id: "source-mol-memo".to_string(),
            proposition_id: PROPOSITION.to_string(),
            evidence_record_created_at: Some(2_000),
            analyst_available_at: Some(3_000),
            upstream_qualification: UpstreamQualification::Verified,
            upstream_qualification_receipt_ref: Some(format!("receipt:{id}")),
            assertion: HistoricalAssertion::ActorAccess {
                actor_id: ACTOR.to_string(),
                event_kind: kind,
                event_time: time,
            },
        }
    }

    fn exact_time() -> Option<TimeInterval> {
        Some(TimeInterval {
            earliest: 900,
            latest: 900,
        })
    }

    fn assess(records: Vec<HistoricalEvidenceRecord>) -> HistoricalKnowledgeAssessment {
        match assess_historical_knowledge(&query(), &records) {
            Ok(result) => result,
            Err(error) => panic!("assessment should succeed: {error}"),
        }
    }

    #[test]
    fn recipient_designation_does_not_imply_dispatch_or_receipt() {
        let result = assess(vec![actor_record(
            "designation",
            ActorAccessKind::RecipientDesignation,
            exact_time(),
        )]);
        assert!(result.stages.recipient_designation_recorded);
        assert!(!result.stages.dispatch_recorded);
        assert!(!result.stages.receipt_verified);
        assert!(!result.stages.content_exposure_demonstrated);
        assert_eq!(result.knowledge, KnowledgeDisposition::NotDemonstrated);
    }

    #[test]
    fn dispatch_does_not_imply_receipt() {
        let result = assess(vec![actor_record(
            "dispatch",
            ActorAccessKind::DispatchRecorded,
            exact_time(),
        )]);
        assert!(result.stages.dispatch_recorded);
        assert!(!result.stages.receipt_verified);
        assert_eq!(result.knowledge, KnowledgeDisposition::NotDemonstrated);
    }

    #[test]
    fn receipt_does_not_imply_possession_or_exposure() {
        let result = assess(vec![actor_record(
            "receipt",
            ActorAccessKind::ReceiptVerified,
            exact_time(),
        )]);
        assert!(result.stages.receipt_verified);
        assert!(!result.stages.possession_verified);
        assert!(!result.stages.content_exposure_demonstrated);
        assert_eq!(result.knowledge, KnowledgeDisposition::NotDemonstrated);
    }

    #[test]
    fn possession_does_not_imply_content_exposure() {
        let result = assess(vec![actor_record(
            "possession",
            ActorAccessKind::PossessionVerified,
            exact_time(),
        )]);
        assert!(result.stages.possession_verified);
        assert!(!result.stages.content_exposure_demonstrated);
        assert_eq!(result.knowledge, KnowledgeDisposition::NotDemonstrated);
    }

    #[test]
    fn exposure_demonstrates_knowledge_but_not_comprehension() {
        let result = assess(vec![actor_record(
            "exposure",
            ActorAccessKind::ContentExposureDemonstrated,
            exact_time(),
        )]);
        assert!(result.stages.content_exposure_demonstrated);
        assert!(!result.stages.comprehension_demonstrated);
        assert_eq!(result.knowledge, KnowledgeDisposition::Demonstrated);
    }

    #[test]
    fn comprehension_is_directly_recorded_without_inference_of_other_stages() {
        let result = assess(vec![actor_record(
            "comprehension",
            ActorAccessKind::ComprehensionDemonstrated,
            exact_time(),
        )]);
        assert!(result.stages.comprehension_demonstrated);
        assert!(!result.stages.content_exposure_demonstrated);
        assert!(!result.stages.receipt_verified);
        assert_eq!(result.knowledge, KnowledgeDisposition::Demonstrated);
    }

    #[test]
    fn public_release_does_not_demonstrate_individual_exposure() {
        let mut record = actor_record(
            "release",
            ActorAccessKind::RecipientDesignation,
            exact_time(),
        );
        record.assertion = HistoricalAssertion::PublicRelease { released_at: 800 };
        let result = assess(vec![record]);
        assert_eq!(
            result.publicly_available_source_ids,
            vec!["source-mol-memo"]
        );
        assert!(!result.stages.content_exposure_demonstrated);
        assert_eq!(result.knowledge, KnowledgeDisposition::NotDemonstrated);
    }

    #[test]
    fn release_after_actor_cutoff_does_not_establish_public_availability_at_cutoff() {
        let mut record = actor_record(
            "release",
            ActorAccessKind::RecipientDesignation,
            exact_time(),
        );
        record.assertion = HistoricalAssertion::PublicRelease {
            released_at: ACTOR_CUTOFF + 1,
        };
        let result = assess(vec![record]);
        assert!(result.publicly_available_source_ids.is_empty());
        assert_eq!(
            result.records[0].disposition,
            RecordDisposition::PublicReleaseAfterActorCutoff
        );
    }

    #[test]
    fn event_wholly_after_actor_cutoff_is_excluded() {
        let record = actor_record(
            "future-exposure",
            ActorAccessKind::ContentExposureDemonstrated,
            Some(TimeInterval {
                earliest: 1_001,
                latest: 1_100,
            }),
        );
        let result = assess(vec![record]);
        assert!(!result.stages.content_exposure_demonstrated);
        assert_eq!(result.knowledge, KnowledgeDisposition::NotDemonstrated);
        assert_eq!(
            result.records[0].disposition,
            RecordDisposition::ActorEventAfterCutoff
        );
    }

    #[test]
    fn event_interval_overlapping_actor_cutoff_is_indeterminate() {
        let record = actor_record(
            "uncertain-exposure",
            ActorAccessKind::ContentExposureDemonstrated,
            Some(TimeInterval {
                earliest: 990,
                latest: 1_010,
            }),
        );
        let result = assess(vec![record]);
        assert_eq!(result.knowledge, KnowledgeDisposition::Indeterminate);
        assert_eq!(
            result.records[0].disposition,
            RecordDisposition::ActorEventOverlapsCutoff
        );
    }

    #[test]
    fn later_retrospective_evidence_can_support_earlier_event_for_later_analyst() {
        let mut record = actor_record(
            "retrospective-interview",
            ActorAccessKind::ContentExposureDemonstrated,
            exact_time(),
        );
        record.evidence_record_created_at = Some(5_000);
        record.analyst_available_at = Some(6_000);
        let result = assess(vec![record]);
        assert_eq!(result.knowledge, KnowledgeDisposition::Demonstrated);
    }

    #[test]
    fn evidence_created_after_analyst_cutoff_is_not_admissible() {
        let mut record = actor_record(
            "future-interview",
            ActorAccessKind::ContentExposureDemonstrated,
            exact_time(),
        );
        record.evidence_record_created_at = Some(ANALYST_CUTOFF + 1);
        let result = assess(vec![record]);
        assert_eq!(result.knowledge, KnowledgeDisposition::NotDemonstrated);
        assert_eq!(
            result.records[0].disposition,
            RecordDisposition::EvidenceRecordCreatedAfterAnalystCutoff
        );
    }

    #[test]
    fn evidence_not_yet_available_to_analyst_is_not_admissible() {
        let mut record = actor_record(
            "unavailable-interview",
            ActorAccessKind::ContentExposureDemonstrated,
            exact_time(),
        );
        record.analyst_available_at = Some(ANALYST_CUTOFF + 1);
        let result = assess(vec![record]);
        assert_eq!(result.knowledge, KnowledgeDisposition::NotDemonstrated);
        assert_eq!(
            result.records[0].disposition,
            RecordDisposition::EvidenceUnavailableAtAnalystCutoff
        );
    }

    #[test]
    fn unverified_exposure_is_indeterminate_not_demonstrated() {
        let mut record = actor_record(
            "unverified-exposure",
            ActorAccessKind::ContentExposureDemonstrated,
            exact_time(),
        );
        record.upstream_qualification = UpstreamQualification::Unknown;
        let result = assess(vec![record]);
        assert_eq!(result.knowledge, KnowledgeDisposition::Indeterminate);
        assert!(!result.stages.content_exposure_demonstrated);
    }

    #[test]
    fn verified_disposition_without_upstream_receipt_is_indeterminate() {
        let mut record = actor_record(
            "missing-receipt",
            ActorAccessKind::ContentExposureDemonstrated,
            exact_time(),
        );
        record.upstream_qualification_receipt_ref = None;
        let result = assess(vec![record]);
        assert_eq!(result.knowledge, KnowledgeDisposition::Indeterminate);
        assert_eq!(
            result.records[0].disposition,
            RecordDisposition::MissingUpstreamReceipt
        );
    }

    #[test]
    fn rejected_exposure_evidence_does_not_contribute() {
        let mut record = actor_record(
            "rejected-exposure",
            ActorAccessKind::ContentExposureDemonstrated,
            exact_time(),
        );
        record.upstream_qualification = UpstreamQualification::Rejected;
        let result = assess(vec![record]);
        assert_eq!(result.knowledge, KnowledgeDisposition::NotDemonstrated);
        assert_eq!(
            result.records[0].disposition,
            RecordDisposition::UpstreamRejected
        );
    }

    #[test]
    fn evidence_for_different_actor_does_not_contribute() {
        let mut record = actor_record(
            "other-actor",
            ActorAccessKind::ContentExposureDemonstrated,
            exact_time(),
        );
        if let HistoricalAssertion::ActorAccess { actor_id, .. } = &mut record.assertion {
            *actor_id = "did:example:other".to_string();
        }
        let result = assess(vec![record]);
        assert_eq!(result.knowledge, KnowledgeDisposition::NotDemonstrated);
        assert_eq!(
            result.records[0].disposition,
            RecordDisposition::DifferentActor
        );
    }

    #[test]
    fn evidence_for_different_proposition_does_not_contribute() {
        let mut record = actor_record(
            "other-proposition",
            ActorAccessKind::ContentExposureDemonstrated,
            exact_time(),
        );
        record.proposition_id = "unrelated-proposition".to_string();
        let result = assess(vec![record]);
        assert_eq!(result.knowledge, KnowledgeDisposition::NotDemonstrated);
        assert_eq!(
            result.records[0].disposition,
            RecordDisposition::DifferentProposition
        );
    }

    #[test]
    fn no_evidence_means_not_demonstrated_not_no_knowledge() {
        let result = assess(Vec::new());
        assert_eq!(result.knowledge, KnowledgeDisposition::NotDemonstrated);
        assert!(!result.stages.content_exposure_demonstrated);
    }

    #[test]
    fn missing_event_time_for_exposure_is_indeterminate() {
        let record = actor_record(
            "missing-time",
            ActorAccessKind::ContentExposureDemonstrated,
            None,
        );
        let result = assess(vec![record]);
        assert_eq!(result.knowledge, KnowledgeDisposition::Indeterminate);
        assert_eq!(
            result.records[0].disposition,
            RecordDisposition::MissingActorEventTime
        );
    }

    #[test]
    fn exact_duplicate_evidence_ids_do_not_inflate_records() {
        let record = actor_record(
            "same-record",
            ActorAccessKind::ContentExposureDemonstrated,
            exact_time(),
        );
        let result = assess(vec![record.clone(), record]);
        assert_eq!(result.records.len(), 1);
        assert_eq!(result.knowledge, KnowledgeDisposition::Demonstrated);
    }

    #[test]
    fn conflicting_duplicate_evidence_ids_fail_closed() {
        let first = actor_record(
            "same-record",
            ActorAccessKind::RecipientDesignation,
            exact_time(),
        );
        let second = actor_record(
            "same-record",
            ActorAccessKind::ContentExposureDemonstrated,
            exact_time(),
        );
        let result = assess_historical_knowledge(&query(), &[first, second]);
        assert_eq!(
            result,
            Err(AssessmentError::ConflictingDuplicateEvidenceId(
                "same-record".to_string()
            ))
        );
    }

    #[test]
    fn empty_actor_query_is_rejected() {
        let mut invalid = query();
        invalid.actor_id.clear();
        assert_eq!(
            assess_historical_knowledge(&invalid, &[]),
            Err(AssessmentError::EmptyQueryIdentifier)
        );
    }

    #[derive(serde::Deserialize)]
    struct KnownAnswerCorpus {
        schema_version: String,
        corpus_status: String,
        cases: Vec<KnownAnswerCase>,
    }

    #[derive(serde::Deserialize)]
    struct KnownAnswerCase {
        id: String,
        query: HistoricalKnowledgeQuery,
        evidence: Vec<HistoricalEvidenceRecord>,
        expected: KnownAnswerExpected,
    }

    #[derive(serde::Deserialize)]
    struct KnownAnswerExpected {
        knowledge: KnowledgeDisposition,
        stages: ActorAccessStages,
        publicly_available_source_ids: Vec<String>,
    }

    #[test]
    fn v01_machine_readable_known_answers_match_reference_evaluator() {
        let source =
            include_str!("../../benchmarks/historical-actor-knowledge-v0.1/known_answers.json");
        let corpus: KnownAnswerCorpus = match serde_json::from_str(source) {
            Ok(value) => value,
            Err(error) => panic!("known-answer corpus must parse: {error}"),
        };

        assert_eq!(corpus.schema_version, "historical-actor-knowledge-v0.1");
        assert_eq!(
            corpus.corpus_status,
            "developer_authored_known_answers_not_independently_adjudicated"
        );
        assert!(!corpus.cases.is_empty());

        for case in corpus.cases {
            let actual = match assess_historical_knowledge(&case.query, &case.evidence) {
                Ok(value) => value,
                Err(error) => panic!("case {} must assess: {error}", case.id),
            };
            assert_eq!(
                actual.knowledge, case.expected.knowledge,
                "case {}",
                case.id
            );
            assert_eq!(actual.stages, case.expected.stages, "case {}", case.id);
            assert_eq!(
                actual.publicly_available_source_ids, case.expected.publicly_available_source_ids,
                "case {}",
                case.id
            );
        }
    }
}
