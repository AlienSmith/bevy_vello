use glam::Vec2;

/// Stance-foot press (`STANCE_DEPTH`): extend a STANCE leg's commanded
/// hip→foot offset by `depth · sin(π · age / T_stance)` px **along the chord**,
/// i.e. away from the hip in the same direction the strut already pushes.
/// Mild at the stance boundaries (`age → 0` and `age → T_stance`, where the
/// envelope vanishes), strongest mid-stance. Returns `off` untouched when the
/// leg is in swing, when `depth == 0` (keeps the pose bit-identical), or for a
/// degenerate zero-length chord. Pure and side-effect free so it can be tested
/// directly. Two callers: `WalkingCtrl::step` (both feet, each gated by its own
/// stance flag) and `BoostStartCtrl::step` (the right/support foot only, with
/// its timer pinned at the envelope peak so the launch holds full depth).
pub(super) fn stance_press(depth: f32, t_stance: f32, stance: bool, timer: f32, off: Vec2) -> Vec2 {
    if !stance || depth == 0.0 {
        return off;
    }
    // `timer` counts DOWN from `t_stance` after the solver tick; age is the
    // fraction of stance already spent, clamped so a stretched/early state can
    // never push the envelope outside [0, 1] cycles.
    let age = (t_stance - timer).clamp(0.0, t_stance);
    let env = ((age / t_stance) * std::f32::consts::PI).sin();
    chord_extend(off, depth * env)
}

/// Extend `off` along its own direction by `delta` px (`delta < 0` shortens),
/// i.e. push the foot away from the hip down the chord the strut already lies
/// on. The single definition of "push along the hip→foot chord" for both the
/// stance press and the boost push-off; returns `off` untouched for a
/// degenerate chord or a zero delta.
pub(super) fn chord_extend(off: Vec2, delta: f32) -> Vec2 {
    let len = off.length();
    if delta == 0.0 || len <= f32::EPSILON {
        return off;
    }
    off * (1.0 + delta / len)
}

/// Scale `off` down to at most `max` px (direction preserved). The pose may
/// never command a chord longer than the leg — the solver would only fold it.
pub(super) fn clamp_len(off: Vec2, max: f32) -> Vec2 {
    let l = off.length();
    if l > max && l > f32::EPSILON {
        off * (max / l)
    } else {
        off
    }
}

/// Smooth 0→1 with zero slope at both ends. Every planted-chord length change
/// goes through this: a step is a velocity kick through the whole body.
pub(super) fn smoothstep01(x: f32) -> f32 {
    let x = x.clamp(0.0, 1.0);
    x * x * (3.0 - 2.0 * x)
}

/// Quintic ease 0→1 with zero first AND second derivative at both ends. Used
/// for the swing foot's horizontal travel: `smoothstep01` still steps on the
/// acceleration at lift-off/plant, which reads as a sideways flick.
pub(super) fn smootherstep01(x: f32) -> f32 {
    let x = x.clamp(0.0, 1.0);
    x * x * x * (x * (x * 6.0 - 15.0) + 10.0)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn stance_press_is_chord_aligned_envelope_shaped_and_stance_only() {
        // Geometry: hip at solver origin, foot 100 px directly BELOW it in the
        // solver's y-UP frame (a perfectly vertical leg). The press must lengthen
        // the hip→foot chord — never tilt it — so the x component stays 0.
        let off = Vec2::new(0.0, -100.0);
        let t = 0.28;
        let depth = 6.0;

        // Swing foot: untouched, bit-identical.
        assert_eq!(
            stance_press(depth, t, false, t * 0.5, off),
            off,
            "swing leg not pressed"
        );

        // depth == 0: inert even in stance (bit-identical pose when off).
        assert_eq!(
            stance_press(0.0, t, true, t * 0.5, off),
            off,
            "zero depth is inert"
        );

        // Mid-stance (age = t/2): envelope peaks at sin(π/2) = 1 ⇒ +depth px,
        // purely along the chord (direction unchanged, length +depth).
        let mid = stance_press(depth, t, true, t - t * 0.5, off);
        assert_eq!(mid.x, 0.0, "press stays on the vertical chord");
        assert!(
            (mid.length() - (100.0 + depth)).abs() < 1e-3,
            "mid-stance press = depth along chord: {}",
            mid.length()
        );
        // Direction preserved (still straight down in solver frame).
        assert!(
            mid.y < 0.0 && mid.y < off.y,
            "foot pushed FURTHER from hip, not lifted"
        );

        // Boundaries: touchdown (age 0) and liftoff (age t) envelope → 0.
        let td = stance_press(depth, t, true, t, off);
        assert!(
            (td - off).length() < 1e-4,
            "touchdown is mild (envelope→0): {td:?}"
        );
        let lo = stance_press(depth, t, true, 0.0, off);
        assert!(
            (lo - off).length() < 1e-4,
            "liftoff is mild (envelope→0): {lo:?}"
        );

        // Monotone ramp-up on the first half, ramp-down on the second.
        let quarter = stance_press(depth, t, true, t - t * 0.25, off).length();
        let three_quarter = stance_press(depth, t, true, t - t * 0.75, off).length();
        assert!(
            quarter > td.length() && quarter < mid.length(),
            "quarter-stance rises toward the peak: {quarter}"
        );
        assert!(
            (three_quarter - quarter).abs() < 1e-2,
            "envelope is symmetric about mid-stance: {quarter} vs {three_quarter}"
        );

        // Degenerate zero-length chord must not divide by zero.
        assert_eq!(
            stance_press(depth, t, true, t * 0.5, Vec2::ZERO),
            Vec2::ZERO
        );

        // Fractional depth is exact: `STANCE_DEPTH` is an f32 the whole way
        // (env → `ControlConfig` → here), so 2.5 px means 2.5 px, not 2.
        let frac = stance_press(2.5, t, true, t - t * 0.5, off);
        assert!(
            (frac.length() - 102.5).abs() < 1e-4,
            "fractional depth is preserved: {}",
            frac.length()
        );
    }
}
