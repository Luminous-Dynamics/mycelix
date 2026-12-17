//! Isolated compilation harness for the DAB module.
//! Test-only stand-ins mirror the narrow public DeSci event-kernel interface
//! consumed by dab_evidence.rs. This does not compile the entire DeSci app.

use uuid::Uuid;

#[derive(Debug, Clone)]
pub enum Error { Validation(String), Serialization(String) }
impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self { Self::Validation(s) | Self::Serialization(s) => f.write_str(s) }
    }
}
impl std::error::Error for Error {}
impl From<serde_json::Error> for Error {
    fn from(value: serde_json::Error) -> Self { Self::Serialization(value.to_string()) }
}
pub type Result<T> = std::result::Result<T, Error>;

pub mod scientific_events {
    use super::{Error, Result};
    use serde::{Deserialize, Serialize};
    use uuid::Uuid;
    macro_rules! uuid_id {
        ($name:ident) => {
            #[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
            #[serde(transparent)]
            pub struct $name(pub Uuid);
            impl $name { pub fn new() -> Self { Self(Uuid::new_v4()) } }
            impl Default for $name { fn default() -> Self { Self::new() } }
        };
    }
    uuid_id!(ArtifactId);
    uuid_id!(ClaimId);

    #[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
    #[serde(transparent)]
    pub struct ContentHash(pub [u8; 32]);
    impl ContentHash {
        pub fn digest(bytes: &[u8]) -> Self { Self(*blake3::hash(bytes).as_bytes()) }
    }

    #[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
    #[serde(rename_all = "snake_case")]
    pub enum ArtifactAvailability { Public, Controlled, Embargoed, Unavailable }

    #[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
    pub struct EvidenceArtifact {
        pub id: ArtifactId, pub content_hash: ContentHash, pub media_type: String,
        pub locator: String, pub license: Option<String>, pub availability: ArtifactAvailability,
    }
    impl EvidenceArtifact {
        pub fn validate(&self) -> Result<()> {
            if self.media_type.trim().is_empty() || self.locator.trim().is_empty() {
                return Err(Error::Validation("artifact media type and locator are required".into()));
            }
            Ok(())
        }
    }
}

pub mod dab_evidence {
    #[path = "../../../src/core/src/dab_evidence.rs"]
    mod implementation;
    pub use implementation::*;
}

#[cfg(test)]
mod interface_tests {
    use super::scientific_events::{ArtifactAvailability, ContentHash, EvidenceArtifact, ArtifactId};

    #[test]
    fn content_hash_uses_canonical_blake3_bytes() {
        assert_eq!(ContentHash::digest(b"abc").0, *blake3::hash(b"abc").as_bytes());
    }

    #[test]
    fn evidence_artifact_interface_accepts_required_fields() {
        let artifact = EvidenceArtifact {
            id: ArtifactId::new(),
            content_hash: ContentHash::digest(b"payload"),
            media_type: "application/json".into(),
            locator: "urn:test:payload".into(),
            license: None,
            availability: ArtifactAvailability::Public,
        };
        assert!(artifact.validate().is_ok());
    }
}
