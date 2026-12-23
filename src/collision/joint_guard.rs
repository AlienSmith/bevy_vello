//! Collision-resolve **submission** for the feet CCD path.
//!
//! Detection lives in [`super::foot_ccd`]: it emits the line traces and writes
//! resolved contact hits into [`FootCcdState::hits`] every tick, independent of
//! any release state. This module is the separate decision and submission step:
//! it consumes the previous tick's hits and, unless the foot is released, queues
//! the engine's one-frame joint contact constraint for this tick's solver.
//!
//! The game-side release flag (`VelloParticle::release_collision`) only gates
//! this submission. When it is on, detection still runs and the resolved hit is
//! still available, but no constraint is submitted for that foot, so it takes no
//! collision response that tick. There is no collider fallback: the engine
//! already skips `contact_guarded` particles in `apply_collision_correction`,
//! and the engine resets joint contacts at the end of every step.

use std::sync::OnceLock;

use bevy::prelude::*;

use crate::integrations::physics::{VelloConstraintWorld, VelloParticle};

use super::foot_ccd::{flip, FootCcdState, CCD_MARGIN};

/// The armed wall sits this many px ABOVE the traced surface (`GUARD_STANDOFF`).
/// Keeps the contact plane out of the raytrace's own tie zone.
const DEFAULT_STANDOFF: f32 = 0.5;

fn env_f32(key: &str, default: f32) -> f32 {
    std::env::var(key)
        .ok()
        .and_then(|v| v.trim().parse::<f32>().ok())
        .unwrap_or(default)
}

/// `JOINT_GUARD=1` enables the foot CCD path (detection + submission). Default
/// off: no rays, no submission, no behavior change.
pub fn joint_guard_enabled() -> bool {
    static ON: OnceLock<bool> = OnceLock::new();
    *ON.get_or_init(|| {
        std::env::var("JOINT_GUARD")
            .map(|v| v.trim() == "1")
            .unwrap_or(false)
    })
}

/// Coulomb friction coefficient passed to the engine guard when the particle
/// does not set its own `contact_friction`.
fn guard_friction() -> f32 {
    static FR: OnceLock<f32> = OnceLock::new();
    *FR.get_or_init(|| env_f32("GUARD_FRICTION", 4.0))
}

/// Restitution of the inward normal velocity on contact, `0..=1`.
fn guard_restitution() -> f32 {
    static RS: OnceLock<f32> = OnceLock::new();
    *RS.get_or_init(|| env_f32("GUARD_RESTITUTION", 0.0))
}

/// Load passed to the engine guard (`GUARD_PRESSURE`). Default 0.0: the engine's
/// `weld` branch requires `pressure > 0`, so contact is purely the CCD hit
/// response (normal push + friction from that push), not a fictional stance pin.
fn guard_pressure() -> f32 {
    static P: OnceLock<f32> = OnceLock::new();
    *P.get_or_init(|| env_f32("GUARD_PRESSURE", 0.0))
}

/// Guard contact-plane margin, px (`GUARD_MARGIN`).
fn guard_margin() -> f32 {
    static M: OnceLock<f32> = OnceLock::new();
    *M.get_or_init(|| env_f32("GUARD_MARGIN", 0.0))
}

/// Wall standoff above the traced surface, px (`GUARD_STANDOFF`).
fn guard_standoff() -> f32 {
    static S: OnceLock<f32> = OnceLock::new();
    *S.get_or_init(|| env_f32("GUARD_STANDOFF", DEFAULT_STANDOFF))
}

/// How far above the plane a submitted contact is still accepted, px
/// (`GUARD_PIN_BAND`). Default 0.0: contact only near the surface (with the
/// [`CCD_MARGIN`] slack), no mid-air pin band.
fn guard_pin_band() -> f32 {
    static B: OnceLock<f32> = OnceLock::new();
    *B.get_or_init(|| env_f32("GUARD_PIN_BAND", 0.0))
}

/// Consume the last CCD detection hits and submit the joint contact constraints
/// for this tick's solver. A particle with `release_collision` set is skipped
/// here (detection still ran); particles without a hit are skipped.
pub fn submit_guard_contacts(
    mut particles: Query<&mut VelloParticle>,
    ccd: Res<FootCcdState>,
    mut constraint_world: ResMut<VelloConstraintWorld>,
) {
    for mut vp in particles.iter_mut() {
        if vp.particle.contact_guarded {
            vp.contact_submitted = false;
        }
    }
    if !joint_guard_enabled() {
        return;
    }

    for hit in &ccd.hits {
        let Ok(mut vp) = particles.get_mut(hit.src) else {
            continue;
        };
        if !vp.particle.contact_guarded || vp.release_collision {
            continue;
        }
        let cur_bevy = flip(vp.particle.pos);
        let plane_point = hit.point + hit.normal * guard_standoff();
        let height = (cur_bevy - plane_point).dot(hit.normal);
        if height > guard_pin_band() + CCD_MARGIN {
            continue;
        }
        let point_engine = flip(plane_point);
        let normal_engine = flip(hit.normal);
        let _ = constraint_world.arm_joint_contact(
            vp.root_entity,
            hit.src,
            point_engine,
            normal_engine,
            guard_friction(),
            guard_restitution(),
            guard_pressure(),
            guard_margin(),
            guard_pin_band(),
        );
        vp.contact_submitted = true;
    }
}

/// The map-side table of which collider entity currently implements each
/// ground-block id. Filled by the host (`walker_qa`) as it spawns and rebuilds
/// block bands. A rebuilt block keeps its index, so entries stay valid across a
/// respawn.
#[derive(Resource, Default)]
pub struct GroundRegistry {
    block_entities: std::collections::HashMap<usize, Entity>,
    entity_blocks: std::collections::HashMap<Entity, usize>,
}

impl GroundRegistry {
    /// Point block `block` at `entity`, replacing any previous mapping.
    pub fn set(&mut self, block: usize, entity: Entity) {
        if let Some(prev) = self.block_entities.insert(block, entity) {
            self.entity_blocks.remove(&prev);
        }
        self.entity_blocks.insert(entity, block);
    }

    /// Forget a block (its collider was despawned).
    pub fn remove(&mut self, block: usize) {
        if let Some(prev) = self.block_entities.remove(&block) {
            self.entity_blocks.remove(&prev);
        }
    }

    pub fn entity_of(&self, block: usize) -> Option<Entity> {
        self.block_entities.get(&block).copied()
    }

    pub fn block_of(&self, entity: Entity) -> Option<usize> {
        self.entity_blocks.get(&entity).copied()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ground_registry_maps_both_ways_and_replaces_cleanly() {
        let mut reg = GroundRegistry::default();
        let a = Entity::from_raw(7);
        let b = Entity::from_raw(8);
        reg.set(3, a);
        reg.set(4, Entity::from_raw(11));
        assert_eq!(reg.block_of(a), Some(3));
        assert_eq!(reg.entity_of(3), Some(a));
        // A rebuild: the same block id now points at a fresher entity.
        reg.set(3, b);
        assert_eq!(reg.entity_of(3), Some(b));
        assert_eq!(reg.block_of(a), None, "the stale entity is unmapped");
        assert_eq!(reg.block_of(b), Some(3));
        reg.remove(3);
        assert_eq!(reg.block_of(b), None);
        assert_eq!(
            reg.entity_of(4),
            Some(Entity::from_raw(11)),
            "others untouched"
        );
    }
}
