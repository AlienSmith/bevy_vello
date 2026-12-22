//! A tiny, **standalone** bevy_ui HUD: the snowball counter.
//!
//! The shape (see [`plans/bevy-ui-hud-plugin.md`](../../../plans/bevy-ui-hud-plugin.md)):
//! the HUD is a plugin that only *renders*. Game code pushes values in as
//! **events** — [`SnowballCount`] — and a pure fold ([`state::HudUpdate`]) turns
//! them into [`state::HudState`]. This module never imports `Game` or
//! `walker_control`; it can be dropped into any scene.
//!
//! v1 shows one thing: `Snowballs n/max`. Interactive or scene-based UI (a
//! package/inventory screen) is deferred to a dedicated scene; this file stays a
//! counter until then.

mod state;

pub use state::{HudState, HudUpdate};

use bevy::prelude::*;

/// Sent by game code when the carried snowball count (or capacity) changes.
///
/// This is the HUD's public API: the game owns the truth, the HUD owns the
/// display. `have` is the count in hand; `max` is the carry capacity.
#[derive(Event, Debug, Clone, Copy)]
pub struct SnowballCount {
    pub have: u32,
    pub max: u32,
}

/// Where the counter sits, and how it looks. Sensible defaults for a top-left
/// pill; override the whole struct if a scene wants it elsewhere.
#[derive(Resource, Debug, Clone)]
pub struct HudStyle {
    pub left: Val,
    pub top: Val,
    pub padding: Val,
    pub font_size: f32,
    pub text: Color,
    pub background: Color,
}

impl Default for HudStyle {
    fn default() -> Self {
        Self {
            left: Val::Px(16.0),
            top: Val::Px(12.0),
            padding: Val::Px(8.0),
            font_size: 22.0,
            text: Color::WHITE,
            // A dark translucent plate so white text reads over any scene.
            background: Color::srgba(0.0, 0.0, 0.0, 0.55),
        }
    }
}

/// Marks the [`Text`] entity the counter writes into.
#[derive(Component)]
struct SnowballHudText;

/// The HUD plugin. Add once; it spawns the counter and keeps it in sync with
/// the [`SnowballCount`] events the game sends.
pub struct HudPlugin;

impl Plugin for HudPlugin {
    fn build(&self, app: &mut App) {
        if !app.is_plugin_added::<bevy::ui::UiPlugin>() {
            // Text needs the UI pipeline; DefaultPlugins brings it, but a bare
            // App (tests) may not. Be explicit so the plugin is self-contained.
            debug!("hud: UiPlugin is not registered; add DefaultPlugins for the counter to draw");
        }
        app.init_resource::<HudState>()
            .init_resource::<HudStyle>()
            .add_event::<SnowballCount>()
            .add_systems(Startup, spawn_counter)
            .add_systems(Update, (fold_updates, render_counter).chain());
    }
}

/// Build the top-left text node. One entity carries both the layout `Node` and
/// the `Text`; Bevy's `Text` component requires a `Node`.
fn spawn_counter(mut commands: Commands, state: Res<HudState>, style: Res<HudStyle>) {
    commands.spawn((
        Node {
            position_type: PositionType::Absolute,
            left: style.left,
            top: style.top,
            padding: UiRect::all(style.padding),
            ..default()
        },
        BackgroundColor(style.background),
        // A square-ish plate; the text sizes the box otherwise.
        BorderRadius::all(Val::Px(6.0)),
        Text::new(state.label()),
        TextFont {
            font_size: style.font_size,
            ..default()
        },
        TextColor(style.text),
        SnowballHudText,
    ));
}

/// Drain the game's events into [`HudState`] via the pure fold. A `Local` dirty
/// flag lets the renderer skip layout work on ticks where nothing changed.
fn fold_updates(
    mut events: EventReader<SnowballCount>,
    mut state: ResMut<HudState>,
    mut dirty: Local<bool>,
) {
    for ev in events.read() {
        if state.apply(HudUpdate::Snowballs {
            have: ev.have,
            max: ev.max,
        }) {
            *dirty = true;
        }
    }
}

/// Write the current state into the text entity, only when it changed.
fn render_counter(
    state: Res<HudState>,
    mut dirty: Local<bool>,
    mut text: Query<&mut Text, With<SnowballHudText>>,
) {
    if !*dirty {
        return;
    }
    *dirty = false;
    for mut text in &mut text {
        // `Text` derefs to `String`; rewrite it in place.
        **text = state.label();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_fold_drives_the_label() {
        let mut s = HudState::default();
        assert!(s.apply(HudUpdate::Snowballs { have: 1, max: 3 }));
        assert_eq!(s.label(), "Snowballs 1/3");
        assert!(!s.apply(HudUpdate::Snowballs { have: 1, max: 3 }));
    }
}
