//! Env parsing shared by the QA binary and its level maps.
//!
//! QA is driven entirely by env vars (`SCRIPT`, `PLATFORMS`, the tuning knobs),
//! so the parse helpers live in one place instead of being copied per module.

/// Optional env override of an f32 (empty/invalid ⇒ `None`).
pub(crate) fn env_f32(key: &str) -> Option<f32> {
    std::env::var(key)
        .ok()
        .filter(|v| !v.trim().is_empty())
        .and_then(|v| v.trim().parse::<f32>().ok())
}

/// A boolean env switch: set and not `0`/empty ⇒ true.
pub(crate) fn env_flag(key: &str) -> bool {
    std::env::var(key)
        .map(|v| !v.trim().is_empty() && v.trim() != "0")
        .unwrap_or(false)
}
