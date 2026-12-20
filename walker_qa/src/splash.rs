//! The snow that does not become a collider: dust, crumbs and the paint the burst leaves on a
//! wall. It is a particle effect (engine `particles`: instanced, one template drawn many
//! times), with the surfaces it can meet in its config, because a particle has no world access.
//!
//! A bit flies under gravity and drag. If it reaches the floor or the wall face it sticks,
//! flattened against the surface, and dies. With snow enabled the dying bit is queued as a
//! deposit and applied by the snow layer's one apply point; otherwise it is copied into the
//! group's persistent buffer, which keeps the splat on the wall (or the pile on the floor) drawn after the
//! particle itself is gone. Capacity bounds how many splats are kept: the oldest are
//! overwritten.
//!
//! Positions are in Bevy space (y up) like the other particle effects; the instance affine
//! flips y for vello. The deposit queue and the per-spawn areas use physics space (y down).

use std::collections::VecDeque;
use std::sync::{Arc, Mutex};

use bevy::prelude::*;
use bevy_vello::{
    integrations::particles::{Emitter, Particle, ParticleGroup, ParticleSystemState, SpawnParams},
    prelude::*,
    vello::{kurbo, peniko},
};
use rand::Rng;

use crate::snow::{deposit_op, GroundOps, GroundSource};

/// Where a bit can stick (Bevy y-up).
#[derive(Clone, Copy, Debug)]
pub struct Surfaces {
    pub floor_y: f32,
    /// `(x of the wall's left face, y of its top, y of its bottom)`.
    pub wall: Option<(f32, f32, f32)>,
}

#[derive(Clone)]
pub struct SnowConfig {
    pub gravity: Vec2,
    pub drag: f32,
    pub surfaces: Surfaces,
    /// When present, a stuck bit becomes a deposit in the layer instead of
    /// permanent paint.
    pub ops: Option<GroundOps>,
    /// Snow area each spawn carries, consumed in emission order (one `emit`
    /// then one `spawn` per bit, so the queues stay aligned).
    pub areas: Option<Arc<Mutex<VecDeque<f32>>>>,
}

#[derive(Clone)]
pub struct SnowBit {
    pos: Vec2,
    vel: Vec2,
    age: f32,
    lifetime: f32,
    size: f32,
    rot: f32,
    /// Visible snow area this bit adds to the layer when it sticks.
    snow_area: f32,
    /// `Some(surface normal)` once stuck.
    stuck: Option<Vec2>,
}

fn hash01(a: f32, b: f32) -> f32 {
    let h = (a * 12.9898 + b * 78.233).sin() * 43758.547;
    h - h.floor()
}

impl Particle for SnowBit {
    type Config = SnowConfig;

    fn spawn(p: SpawnParams, c: &SnowConfig) -> Self {
        let snow_area = c
            .areas
            .as_ref()
            .and_then(|areas| areas.lock().ok()?.pop_front())
            .unwrap_or(0.0);
        Self {
            pos: p.position,
            vel: p.velocity,
            age: 0.0,
            lifetime: p.lifetime,
            // Size and spin come from the spawn values: a spawn has no other free field.
            size: 0.6 + 1.2 * hash01(p.position.x, p.velocity.y),
            rot: std::f32::consts::TAU * hash01(p.velocity.x, p.position.y),
            snow_area,
            stuck: None,
        }
    }

    fn tick(&mut self, dt: f32, c: &SnowConfig) {
        if self.stuck.is_some() {
            return;
        }
        self.age += dt;
        self.vel += c.gravity * dt;
        self.vel *= 1.0 - c.drag * dt;
        let prev = self.pos;
        self.pos += self.vel * dt;
        let r = 1.5 * self.size;
        if let Some((wx, top, bottom)) = c.surfaces.wall {
            // Reached the wall's left face (or is already inside the 40 px body, e.g. spawned on
            // the contact) while moving into it, between the top and the floor: stick on the face.
            if self.vel.x > 0.0 && self.pos.x + r >= wx && prev.x < wx + 40.0 && self.pos.y <= top && self.pos.y >= bottom {
                self.pos.x = wx - r * 0.5;
                self.stick(Vec2::NEG_X, c);
                return;
            }
        }
        if self.pos.y - r <= c.surfaces.floor_y && self.vel.y <= 0.0 {
            self.pos.y = c.surfaces.floor_y + r * 0.5;
            self.stick(Vec2::Y, c);
        }
    }

    fn is_alive(&self, _c: &SnowConfig) -> bool {
        self.stuck.is_none() && self.age < self.lifetime
    }

    fn is_persistent(&self, c: &SnowConfig) -> bool {
        // A bit that ran out of time in the air just disappears; one that stuck
        // stays. With a snow layer it becomes a deposit instead (unless it
        // carries no area, in which case it is still a splat).
        self.stuck.is_some() && (c.ops.is_none() || self.snow_area <= 0.0)
    }

    fn as_instance(&self) -> kurbo::Affine {
        let s = self.size as f64;
        let place = kurbo::Affine::translate((self.pos.x as f64, -self.pos.y as f64));
        match self.stuck {
            // Smeared along the wall / floor, thin across it.
            Some(n) if n.x.abs() > 0.5 => place * kurbo::Affine::scale_non_uniform(0.35 * s, 1.7 * s),
            Some(_) => place * kurbo::Affine::scale_non_uniform(1.7 * s, 0.4 * s),
            None => place * kurbo::Affine::rotate(-self.rot as f64) * kurbo::Affine::scale(s),
        }
    }
}

impl SnowBit {
    /// Stick on the surface with Bevy normal `n`; queue the snow it carries for
    /// the layer, which works in physics space (y down).
    fn stick(&mut self, n: Vec2, c: &SnowConfig) {
        self.stuck = Some(n);
        if self.snow_area <= 0.0 {
            return;
        }
        if let Some(ops) = &c.ops {
            ops.push(
                GroundSource::Bit,
                deposit_op(
                    Vec2::new(self.pos.x, -self.pos.y),
                    Vec2::new(n.x, -n.y),
                    self.snow_area,
                ),
            );
        }
    }
}

/// One prepared spawn list, emitted all at once on the first update.
#[derive(Clone, Default)]
pub struct SplashEmitter {
    next: usize,
}

#[derive(Clone)]
pub struct SplashEmitterConfig {
    pub spawns: Vec<SpawnParams>,
}

impl Emitter<SnowBit> for SplashEmitter {
    type Config = SplashEmitterConfig;

    fn emit(&mut self, c: &Self::Config, _rng: &mut impl Rng) -> Option<SpawnParams> {
        let s = c.spawns.get(self.next).copied()?;
        self.next += 1;
        Some(s)
    }

    fn is_active(&self, c: &Self::Config) -> bool {
        self.next < c.spawns.len()
    }

    fn from_config(_c: &Self::Config) -> Self {
        Self::default()
    }
}

bevy_vello::define_particle_effect!(pub SnowSplash, SnowBit, SplashEmitter);

/// The template every bit is drawn from: a small soft-looking, slightly irregular blob.
pub fn bit_scene() -> VelloScene {
    let mut scene = VelloScene::default();
    scene.push_instance_with_transforms(&[]);
    let mut blob = kurbo::BezPath::new();
    let pts = [(3.0, 0.0), (2.2, 2.4), (0.2, 3.1), (-2.4, 2.0), (-3.0, -0.4), (-1.8, -2.6), (0.9, -3.0), (2.5, -1.8)];
    blob.move_to(pts[0]);
    for i in 0..pts.len() {
        let a = pts[(i + 1) % pts.len()];
        let m = pts[i];
        blob.quad_to(m, ((m.0 + a.0) * 0.5, (m.1 + a.1) * 0.5));
    }
    blob.close_path();
    scene.fill(peniko::Fill::NonZero, kurbo::Affine::IDENTITY, peniko::Color::rgba(0.93, 0.96, 1.0, 0.95), None, &blob);
    scene.pop_instance();
    scene
}

/// Spawn the splash. `areas` runs parallel to `spawns`: the snow area each bit
/// carries into the layer when it sticks. With `deposits` set, stuck bits become
/// snow instead of permanent paint.
pub fn spawn_splash(
    commands: &mut Commands,
    spawns: Vec<SpawnParams>,
    areas: Vec<f32>,
    surfaces: Surfaces,
    persistent: usize,
    ops: Option<GroundOps>,
) {
    debug_assert_eq!(spawns.len(), areas.len(), "one area per splash bit");
    let areas = if areas.is_empty() {
        None
    } else {
        Some(Arc::new(Mutex::new(areas.into_iter().collect())))
    };
    commands.spawn((
        VelloSceneBundle { scene: bit_scene(), transform: Transform::from_xyz(0.0, 0.0, 60.0), ..default() },
        SnowSplash::new(
            SnowConfig { gravity: Vec2::new(0.0, -980.0), drag: 1.2, surfaces, ops, areas },
            SplashEmitterConfig { spawns },
            persistent,
        ),
    ));
}

pub struct SplashPlugin;

impl Plugin for SplashPlugin {
    fn build(&self, app: &mut App) {
        if !app.is_plugin_added::<bevy_vello::integrations::particles::VelloPartclePlugin>() {
            app.add_plugins(bevy_vello::integrations::particles::VelloPartclePlugin);
        }
        SnowSplash::register(app);
        app.add_systems(Update, record_bits.after(ParticleSystemState::UpdateParticleInstances));
    }
}

pub const BITS_CSV_PATH: &str = "tmp/walker_qa/burst_bits.csv";

/// 20 times a second while a splash exists: every bit's instance matrix (alive and stuck),
/// `t,i,a,b,c,d,e,f` (the vello affine coefficients, y down), for `tools/splash/rings.py`.
pub fn record_bits(
    q: Query<&SnowSplash>,
    walker_buf: Res<walker_control::plugin::WalkerTelemetryBuffer>,
    fixed: Res<Time<Fixed>>,
    mut last: Local<i64>,
    mut started: Local<bool>,
) {
    use std::io::Write;
    if q.is_empty() {
        return;
    }
    let t = walker_buf.rows.len() as f32 * fixed.delta_secs();
    let slot = (t * 20.0) as i64;
    if slot == *last {
        return;
    }
    *last = slot;
    let mut out = String::new();
    for group in &q {
        for (i, a) in group.0.collect_instances().iter().enumerate() {
            let c = a.as_coeffs();
            out.push_str(&format!("{t:.3},{i},{:.3},{:.3},{:.3},{:.3},{:.2},{:.2}\n", c[0], c[1], c[2], c[3], c[4], c[5]));
        }
    }
    let file = if *started {
        std::fs::OpenOptions::new().append(true).open(BITS_CSV_PATH)
    } else {
        std::fs::File::create(BITS_CSV_PATH).and_then(|mut f| f.write_all(b"t,i,a,b,c,d,e,f\n").map(|_| f))
    };
    *started = true;
    if let Ok(mut f) = file {
        let _ = f.write_all(out.as_bytes());
    }
}
