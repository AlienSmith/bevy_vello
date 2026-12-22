//! The HUD's state and its **pure** fold.
//!
//! This file has no Bevy UI types on purpose: it is the part of the HUD that
//! turns a stream of update events into what the widget should show. Keeping the
//! fold pure means it unit-tests without a window, a renderer or an `App`.
//!
//! The widget (see [`super`]) only *renders* a [`HudState`]; it never computes.

use bevy::prelude::Resource;

/// The one thing the HUD displays right now: the snowball counter.
///
/// The hand *is* the inventory in this game (a ball in hand means `have > 0`),
/// so this is the only readout the scene needs for v1.
///
/// It is a [`Resource`] so the plugin can hold it as global state, but its fields
/// and the [`HudState::apply`] fold stay plain data (no Bevy UI types) so the
/// logic still unit-tests headless.
#[derive(Resource, Debug, Clone, Copy, PartialEq, Eq)]
pub struct HudState {
    /// Snowballs carried.
    pub have: u32,
    /// Capacity (`GAME_MAX_BALLS`).
    pub max: u32,
}

impl Default for HudState {
    fn default() -> Self {
        Self { have: 0, max: 0 }
    }
}

impl HudState {
    /// `have / max` in `0..=1`, or `0` when nothing can be carried.
    ///
    /// Not used by the v1 counter (the label alone), but kept as the obvious
    /// hook for a future filled/empty gauge; exercised by the unit tests.
    #[allow(dead_code)]
    pub fn ratio(&self) -> f32 {
        if self.max == 0 {
            0.0
        } else {
            self.have.min(self.max) as f32 / self.max as f32
        }
    }

    /// The string the HUD shows, e.g. `Snowballs 2/3`.
    pub fn label(&self) -> String {
        format!("Snowballs {}/{}", self.have, self.max)
    }
}

/// Fold one update event into the state.
///
/// This is the HUD's whole update model: the game sends [`SnowballCount`] when
/// the carried count (or capacity) changes, and this applies it. A pure function
/// so it can be tested and reused; the Bevy system is a thin wrapper.
///
/// [`SnowballCount`]: super::SnowballCount
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HudUpdate {
    /// The carried / capacity counts changed.
    Snowballs { have: u32, max: u32 },
}

impl HudState {
    /// Apply one update, returning `true` if anything actually changed (so the
    /// renderer can skip work on a no-op).
    pub fn apply(&mut self, update: HudUpdate) -> bool {
        match update {
            HudUpdate::Snowballs { have, max } => {
                let next = HudState { have, max };
                if next == *self {
                    false
                } else {
                    *self = next;
                    true
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_is_empty() {
        let s = HudState::default();
        assert_eq!((s.have, s.max), (0, 0));
        assert_eq!(s.ratio(), 0.0);
        assert_eq!(s.label(), "Snowballs 0/0");
    }

    #[test]
    fn apply_sets_the_count_and_reports_a_change() {
        let mut s = HudState::default();
        assert!(s.apply(HudUpdate::Snowballs { have: 2, max: 3 }));
        assert_eq!((s.have, s.max), (2, 3));
        assert_eq!(s.label(), "Snowballs 2/3");
        assert!((s.ratio() - 2.0 / 3.0).abs() < 1e-6);
    }

    #[test]
    fn applying_the_same_value_is_not_a_change() {
        let mut s = HudState::default();
        assert!(s.apply(HudUpdate::Snowballs { have: 1, max: 3 }));
        assert!(!s.apply(HudUpdate::Snowballs { have: 1, max: 3 }));
    }

    #[test]
    fn ratio_is_zero_when_capacity_is_zero() {
        let s = HudState { have: 5, max: 0 };
        assert_eq!(s.ratio(), 0.0);
    }

    #[test]
    fn ratio_clamps_to_capacity() {
        let s = HudState { have: 9, max: 3 };
        assert_eq!(s.ratio(), 1.0);
        assert_eq!(s.label(), "Snowballs 9/3");
    }
}
