/// Return an alphanumeric IPFS CID path token without URL path/query/fragment syntax.
///
/// This is a narrow presentation safety check, not a CID parser, multihash
/// verifier, content-integrity check, rights check, or proof that a block exists.
/// Browser image rendering must still verify retrieved bytes against the CID.
pub fn safe_ipfs_cid_path_segment(value: &str) -> Option<&str> {
    if (20..=128).contains(&value.len())
        && value.as_bytes().iter().all(u8::is_ascii_alphanumeric)
    {
        Some(value)
    } else {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::safe_ipfs_cid_path_segment;

    #[test]
    fn accepts_alphanumeric_cid_reference_tokens() {
        assert_eq!(
            safe_ipfs_cid_path_segment("QmYwAPJzv5CZsnAzt8auVTL6L5N8V9Qk2z4m5x7a3b8c9d"),
            Some("QmYwAPJzv5CZsnAzt8auVTL6L5N8V9Qk2z4m5x7a3b8c9d")
        );
    }

    #[test]
    fn rejects_url_syntax_in_reference_field() {
        assert_eq!(safe_ipfs_cid_path_segment("https://example.invalid/cid"), None);
        assert_eq!(safe_ipfs_cid_path_segment("bafybeigdyrzt/path?x=1"), None);
        assert_eq!(safe_ipfs_cid_path_segment("bafybeigdyrzt#fragment"), None);
    }

    #[test]
    fn rejects_empty_or_unbounded_tokens() {
        assert_eq!(safe_ipfs_cid_path_segment(""), None);
        assert_eq!(safe_ipfs_cid_path_segment(&"a".repeat(129)), None);
    }
}
