//! Pure `#![no_std]` Dynamic Driving Camera physics engine.
//!
//! Computes smooth, critically damped camera offsets for first-person driving:
//! - Drift / yaw look-ahead (velocity slip angle + steering/yaw-rate lead)
//! - Speed & acceleration FOV scaling
//! - Braking, acceleration, cornering, and gear-shift pitch / head inertia impulses
//! - Speed- and suspension-bump-scaled road micro-shake (strictly zero when parked)
//!
//! All state resets cleanly on vehicle exit, preset disable, death, cutscene, or unload.

use viper::Vec3;
use viper_rt::math::{forward as heading_forward, heading_of, wrap_angle};

pub const MIN_LOOK_AHEAD_PCT: u32 = 0;
pub const MAX_LOOK_AHEAD_PCT: u32 = 200;
pub const MIN_SPEED_FOV_DEG: f32 = 0.0;
pub const MAX_SPEED_FOV_DEG: f32 = 18.0;
pub const MIN_IMPULSE_PCT: u32 = 0;
pub const MAX_IMPULSE_PCT: u32 = 200;
pub const MIN_SHAKE_PCT: u32 = 0;
pub const MAX_SHAKE_PCT: u32 = 200;

const DEG_TO_RAD: f32 = core::f32::consts::PI / 180.0;
const MAX_YAW_OFFSET_RAD: f32 = 30.0 * DEG_TO_RAD;
const MAX_SLIP_RAD: f32 = 27.5 * DEG_TO_RAD;
const MAX_PITCH_OFFSET_RAD: f32 = 7.0 * DEG_TO_RAD;
const MAX_ROLL_OFFSET_RAD: f32 = 4.5 * DEG_TO_RAD;
const MAX_LOCAL_DELTA_M: f32 = 0.055;
const PARKED_SPEED_MPS: f32 = 1.5;

/// Quick presets for the Dynamic Driving Camera.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DrivingPreset {
    Subtle,
    Dynamic,
    Motorsport,
    Off,
}

impl DrivingPreset {
    pub fn key(self) -> &'static str {
        match self {
            DrivingPreset::Subtle => "subtle",
            DrivingPreset::Dynamic => "dynamic",
            DrivingPreset::Motorsport => "motorsport",
            DrivingPreset::Off => "off",
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            DrivingPreset::Subtle => "Subtle",
            DrivingPreset::Dynamic => "Dynamic",
            DrivingPreset::Motorsport => "Motorsport",
            DrivingPreset::Off => "Off",
        }
    }

    pub fn parse(raw: &str) -> Option<Self> {
        let s = raw.trim();
        if s.eq_ignore_ascii_case("subtle") {
            Some(DrivingPreset::Subtle)
        } else if s.eq_ignore_ascii_case("dynamic") {
            Some(DrivingPreset::Dynamic)
        } else if s.eq_ignore_ascii_case("motorsport") {
            Some(DrivingPreset::Motorsport)
        } else if s.eq_ignore_ascii_case("off") || s.eq_ignore_ascii_case("none") {
            Some(DrivingPreset::Off)
        } else {
            None
        }
    }

    pub fn next(self) -> Self {
        match self {
            DrivingPreset::Subtle => DrivingPreset::Dynamic,
            DrivingPreset::Dynamic => DrivingPreset::Motorsport,
            DrivingPreset::Motorsport => DrivingPreset::Off,
            DrivingPreset::Off => DrivingPreset::Subtle,
        }
    }

    /// Default slider values for this preset.
    pub fn defaults(self) -> DrivingConfig {
        match self {
            DrivingPreset::Subtle => DrivingConfig {
                preset: DrivingPreset::Subtle,
                look_ahead_pct: 60,
                speed_fov_deg: 6.0,
                impulse_pct: 55,
                shake_pct: 45,
            },
            DrivingPreset::Dynamic => DrivingConfig {
                preset: DrivingPreset::Dynamic,
                look_ahead_pct: 100,
                speed_fov_deg: 10.0,
                impulse_pct: 100,
                shake_pct: 100,
            },
            DrivingPreset::Motorsport => DrivingConfig {
                preset: DrivingPreset::Motorsport,
                look_ahead_pct: 145,
                speed_fov_deg: 15.0,
                impulse_pct: 155,
                shake_pct: 140,
            },
            DrivingPreset::Off => DrivingConfig {
                preset: DrivingPreset::Off,
                look_ahead_pct: 0,
                speed_fov_deg: 0.0,
                impulse_pct: 0,
                shake_pct: 0,
            },
        }
    }
}

/// User-configurable parameters for Dynamic Driving Camera.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DrivingConfig {
    pub preset: DrivingPreset,
    pub look_ahead_pct: u32,
    pub speed_fov_deg: f32,
    pub impulse_pct: u32,
    pub shake_pct: u32,
}

impl Default for DrivingConfig {
    fn default() -> Self {
        DrivingPreset::Dynamic.defaults()
    }
}

impl DrivingConfig {
    pub fn is_enabled(&self) -> bool {
        self.preset != DrivingPreset::Off
    }

    pub fn clamped(mut self) -> Self {
        self.look_ahead_pct = self.look_ahead_pct.clamp(MIN_LOOK_AHEAD_PCT, MAX_LOOK_AHEAD_PCT);
        self.speed_fov_deg = if self.speed_fov_deg.is_finite() {
            self.speed_fov_deg.clamp(MIN_SPEED_FOV_DEG, MAX_SPEED_FOV_DEG)
        } else {
            10.0
        };
        self.impulse_pct = self.impulse_pct.clamp(MIN_IMPULSE_PCT, MAX_IMPULSE_PCT);
        self.shake_pct = self.shake_pct.clamp(MIN_SHAKE_PCT, MAX_SHAKE_PCT);
        self
    }

    /// Switch preset and populate its recommended slider profile.
    /// Switching away from `Off` restores non-zero defaults for the chosen preset.
    pub fn apply_preset(&mut self, preset: DrivingPreset) {
        *self = preset.defaults();
    }
}

/// One frame of sampled vehicle & input telemetry.
#[derive(Clone, Copy, Debug)]
pub struct DrivingSample {
    /// Elapsed time since last sample in seconds (clamped internally to `[0.001, 0.05]`).
    pub dt: f32,
    /// Vehicle orthonormal basis `[right, forward, up]`.
    pub basis: [Vec3; 3],
    /// Vehicle world-space velocity (m/s).
    pub velocity: Vec3,
    /// Vehicle world-space heading (radians, CCW from +Y north).
    pub heading: f32,
    /// Steering input (`-1.0` full left .. `+1.0` full right).
    pub steer_input: f32,
    /// Throttle input (`0.0` .. `1.0`).
    pub throttle_input: f32,
    /// Brake/reverse input (`0.0` .. `1.0`).
    pub brake_input: f32,
    /// Manual camera look X (`LOOK_LR`).
    pub look_lr: f32,
    /// Manual camera look Y (`LOOK_UD`).
    pub look_ud: f32,
    /// Whether player is currently aiming from the vehicle.
    pub is_aiming: bool,
}

/// Dynamic camera offsets to layer on top of the base first-person camera.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct DrivingOutput {
    /// Additive yaw offset in radians (`+` left, `-` right).
    pub yaw_offset_rad: f32,
    /// Additive pitch offset in radians (`+` nose up, `-` nose down).
    pub pitch_offset_rad: f32,
    /// Additive roll offset in radians (`+` right side down).
    pub roll_offset_rad: f32,
    /// Additive FOV delta in degrees.
    pub fov_delta_deg: f32,
    /// Additive ped-local attachment offset `(right, forward, up)` in metres.
    pub local_offset_delta: Vec3,
    /// True on the exact tick a transmission upshift impulse triggered.
    pub shift_detected: bool,
}

/// Second-order spring-damper for smooth, physically grounded camera motion.
#[derive(Clone, Copy, Debug, Default)]
struct Spring1D {
    value: f32,
    velocity: f32,
}

impl Spring1D {
    fn reset(&mut self) {
        self.value = 0.0;
        self.velocity = 0.0;
    }

    fn impulse(&mut self, dv: f32) {
        if dv.is_finite() {
            self.velocity += dv;
        }
    }

    fn step(&mut self, target: f32, omega: f32, zeta: f32, dt: f32) -> f32 {
        let target = if target.is_finite() { target } else { 0.0 };
        let steps = if dt > 0.02 { 2 } else { 1 };
        let h = dt / (steps as f32);
        let k = omega * omega;
        let c = 2.0 * zeta * omega;
        for _ in 0..steps {
            let accel = k * (target - self.value) - c * self.velocity;
            self.velocity += accel * h;
            self.value += self.velocity * h;
        }
        if !self.value.is_finite() || !self.velocity.is_finite() {
            self.reset();
        }
        self.value
    }
}

/// Stateful dynamic driving camera integrator.
#[derive(Clone, Debug, Default)]
pub struct DrivingDynamics {
    initialized: bool,
    prev_vel: Vec3,
    prev_v_fwd: f32,
    prev_v_up: f32,
    prev_heading: f32,
    smooth_yaw_rate: f32,
    smooth_a_fwd: f32,
    shift_cooldown: f32,
    manual_hold_timer: f32,
    look_authority: f32,
    aim_authority: f32,
    road_phase: f32,

    yaw_spring: Spring1D,
    fov_spring: Spring1D,
    pitch_spring: Spring1D,
    roll_spring: Spring1D,
    fore_aft_spring: Spring1D,
    lateral_spring: Spring1D,
    bump_spring: Spring1D,

    last_output: DrivingOutput,
}

impl DrivingDynamics {
    pub fn new() -> Self {
        let mut s = Self::default();
        s.look_authority = 1.0;
        s.aim_authority = 1.0;
        s
    }

    /// Resets all springs, filters, and timers back to neutral zero.
    pub fn reset(&mut self) {
        self.initialized = false;
        self.prev_vel = Vec3::ZERO;
        self.prev_v_fwd = 0.0;
        self.prev_v_up = 0.0;
        self.prev_heading = 0.0;
        self.smooth_yaw_rate = 0.0;
        self.smooth_a_fwd = 0.0;
        self.shift_cooldown = 0.0;
        self.manual_hold_timer = 0.0;
        self.look_authority = 1.0;
        self.aim_authority = 1.0;
        self.road_phase = 0.0;
        self.yaw_spring.reset();
        self.fov_spring.reset();
        self.pitch_spring.reset();
        self.roll_spring.reset();
        self.fore_aft_spring.reset();
        self.lateral_spring.reset();
        self.bump_spring.reset();
        self.last_output = DrivingOutput::default();
    }

    pub fn last_output(&self) -> DrivingOutput {
        self.last_output
    }

    pub fn look_authority(&self) -> f32 {
        self.look_authority
    }

    /// Advances the dynamic driving camera by one frame.
    pub fn step(&mut self, sample: DrivingSample, cfg: &DrivingConfig) -> DrivingOutput {
        if !cfg.is_enabled() {
            self.reset();
            return DrivingOutput::default();
        }

        let dt = if sample.dt.is_finite() {
            sample.dt.clamp(0.001, 0.05)
        } else {
            0.016
        };

        let vel = if sample.velocity.is_finite() {
            sample.velocity
        } else {
            Vec3::ZERO
        };
        let [right, forward, up] = sample.basis;
        let heading = if sample.heading.is_finite() {
            wrap_angle(sample.heading)
        } else {
            0.0
        };

        let v_fwd = vel.dot(forward);
        let v_lat = vel.dot(right);
        let v_up = vel.dot(up);
        let speed = vel.length();

        // Guard first frame or teleport/warp velocity discontinuity so springs never spike.
        if !self.initialized || (vel - self.prev_vel).length() > 35.0 {
            self.initialized = true;
            self.prev_vel = vel;
            self.prev_v_fwd = v_fwd;
            self.prev_v_up = v_up;
            self.prev_heading = heading;
            self.smooth_yaw_rate = 0.0;
            self.smooth_a_fwd = 0.0;
            self.shift_cooldown = 0.25;
            if self.look_authority == 0.0 && self.manual_hold_timer == 0.0 {
                self.look_authority = 1.0;
            }
            if self.aim_authority == 0.0 {
                self.aim_authority = 1.0;
            }
        }

        // --- Manual-look and aiming fade ---
        let manual_active = sample.is_aiming
            || sanitize_unit(sample.look_lr).abs() > 0.08
            || sanitize_unit(sample.look_ud).abs() > 0.08;
        if manual_active {
            self.manual_hold_timer = 0.65;
        } else {
            self.manual_hold_timer = (self.manual_hold_timer - dt).max(0.0);
        }

        if self.manual_hold_timer > 0.0 {
            self.look_authority = (self.look_authority - dt * 10.0).max(0.0);
        } else {
            self.look_authority = (self.look_authority + dt * 1.25).min(1.0);
        }

        let target_aim_auth = if sample.is_aiming { 0.15 } else { 1.0 };
        let aim_alpha = (dt * 12.0).min(1.0);
        self.aim_authority += (target_aim_auth - self.aim_authority) * aim_alpha;

        // --- Kinematics: yaw rate, longitudinal & vertical acceleration ---
        let raw_yaw_rate = (wrap_angle(heading - self.prev_heading) / dt).clamp(-3.5, 3.5);
        let yaw_rate_alpha = (dt / (0.06 + dt)).clamp(0.0, 1.0);
        self.smooth_yaw_rate += (raw_yaw_rate - self.smooth_yaw_rate) * yaw_rate_alpha;

        let raw_a_fwd = ((v_fwd - self.prev_v_fwd) / dt).clamp(-25.0, 25.0);
        let prev_smooth_a = self.smooth_a_fwd;
        let a_fwd_alpha = (dt / (0.08 + dt)).clamp(0.0, 1.0);
        self.smooth_a_fwd += (raw_a_fwd - self.smooth_a_fwd) * a_fwd_alpha;

        let raw_a_up = ((v_up - self.prev_v_up) / dt).clamp(-30.0, 30.0);

        self.prev_vel = vel;
        self.prev_v_fwd = v_fwd;
        self.prev_v_up = v_up;
        self.prev_heading = heading;

        let steer = sanitize_unit(sample.steer_input);
        let throttle = sanitize_unit(sample.throttle_input).max(0.0);
        let brake = sanitize_unit(sample.brake_input).max(0.0);

        // --- 1. Drift / Yaw Look-Ahead ---
        let look_scale = (cfg.look_ahead_pct as f32) * 0.01;
        let fwd_speed_gate = smoothstep(2.5, 9.0, v_fwd);
        let slip_rad = if v_fwd > 2.5 {
            (-atan2f_rt(v_lat, v_fwd.max(3.0))).clamp(-MAX_SLIP_RAD, MAX_SLIP_RAD)
        } else {
            0.0
        };
        // Turning left -> yaw_rate > 0 and steer < 0 -> positive yaw offset (look left into corner).
        let corner_lead = self.smooth_yaw_rate * 0.14 - steer * 0.10;
        let yaw_target = ((slip_rad * 0.72 + corner_lead)
            * fwd_speed_gate
            * look_scale
            * self.look_authority)
            .clamp(-MAX_YAW_OFFSET_RAD, MAX_YAW_OFFSET_RAD);
        let yaw_offset_rad = self
            .yaw_spring
            .step(yaw_target, 7.5, 0.95, dt)
            .clamp(-MAX_YAW_OFFSET_RAD, MAX_YAW_OFFSET_RAD);

        // --- 2. Speed & Acceleration FOV ---
        let max_speed_fov = cfg.speed_fov_deg.clamp(MIN_SPEED_FOV_DEG, MAX_SPEED_FOV_DEG);
        let speed_fov = smoothstep(8.0, 62.0, speed) * max_speed_fov;
        let fov_surge_scale = (max_speed_fov / 10.0).clamp(0.0, 1.5);
        let accel_fov = if self.smooth_a_fwd > 1.5 {
            ((self.smooth_a_fwd - 1.5) * 0.30).min(2.8) * fov_surge_scale
        } else if self.smooth_a_fwd < -2.0 {
            ((self.smooth_a_fwd + 2.0) * 0.22).max(-2.4) * fov_surge_scale
        } else {
            0.0
        };
        let fov_target = (speed_fov + accel_fov) * self.aim_authority;
        let fov_delta_deg = self
            .fov_spring
            .step(fov_target, 5.5, 1.0, dt)
            .clamp(-4.0, MAX_SPEED_FOV_DEG + 4.0);

        // --- 3. Braking, Acceleration & Gear-Shift Pitch / Head Impulse ---
        let impulse_scale = (cfg.impulse_pct as f32) * 0.01 * self.aim_authority;
        self.shift_cooldown = (self.shift_cooldown - dt).max(0.0);
        let mut shift_detected = false;
        if impulse_scale > 0.01
            && self.shift_cooldown <= 0.0
            && throttle > 0.55
            && brake < 0.15
            && v_fwd > 7.0
            && prev_smooth_a > 2.2
            && (raw_a_fwd - prev_smooth_a) < -2.4
        {
            // Upshift torque-cut: brief crisp forward nod + fore-aft head kick.
            self.pitch_spring.impulse(-0.15 * impulse_scale);
            self.fore_aft_spring.impulse(0.11 * impulse_scale);
            self.shift_cooldown = 0.55;
            shift_detected = true;
        }

        // Acceleration tilts nose/head slightly back (+pitch, -y); braking dives forward (-pitch, +y).
        let pitch_from_accel = if self.smooth_a_fwd >= 0.0 {
            (self.smooth_a_fwd * 0.0036).min(2.4 * DEG_TO_RAD)
        } else {
            (self.smooth_a_fwd * 0.0046).max(-3.6 * DEG_TO_RAD)
        };
        let fore_aft_target = ((-self.smooth_a_fwd * 0.0024).clamp(-0.026, 0.032)) * impulse_scale;

        // Lateral centripetal load (positive when turning left -> pushes head slightly right).
        let a_lat_centripetal = (v_fwd * self.smooth_yaw_rate).clamp(-20.0, 20.0);
        let lat_offset_target = (a_lat_centripetal * 0.0012).clamp(-0.020, 0.020) * impulse_scale;
        let corner_roll_target = (a_lat_centripetal * 0.0020).clamp(-2.2 * DEG_TO_RAD, 2.2 * DEG_TO_RAD) * impulse_scale;

        // --- 4. Road / Suspension Micro-Shake (strictly zero while parked) ---
        let shake_scale = (cfg.shake_pct as f32) * 0.01 * self.aim_authority;
        let (shake_z, shake_pitch, shake_roll) = if speed < PARKED_SPEED_MPS || shake_scale <= 0.001 {
            // Drain bump spring cleanly to zero while parked.
            let z = self.bump_spring.step(0.0, 16.0, 0.9, dt);
            let z_clamped = if z.abs() < 1e-4 && speed < PARKED_SPEED_MPS {
                self.bump_spring.reset();
                0.0
            } else {
                z * 0.0
            };
            (z_clamped, 0.0, 0.0)
        } else {
            let shake_env = smoothstep(PARKED_SPEED_MPS, 42.0, speed);
            // Distance-coupled phase ensures smooth, natural texture rumble proportional to road speed.
            self.road_phase = wrap_angle(self.road_phase + speed * dt * 2.15);
            let wave_a = sinf_rt(self.road_phase * 2.0);
            let wave_b = sinf_rt(self.road_phase * 5.0 + 1.37);
            let texture_z = (wave_a * 0.65 + wave_b * 0.35) * 0.0026 * shake_env * shake_scale;
            let texture_roll = wave_b * (0.16 * DEG_TO_RAD) * shake_env * shake_scale;

            // Real suspension vertical bump acceleration response.
            let bump_target = (-raw_a_up * 0.00085).clamp(-0.016, 0.016) * shake_scale;
            let bump_z = self.bump_spring.step(bump_target, 16.0, 0.72, dt);
            let bump_pitch = (bump_z * 0.70).clamp(-1.0 * DEG_TO_RAD, 1.0 * DEG_TO_RAD);
            let bump_roll = (bump_z * 0.45 * wave_a).clamp(-0.9 * DEG_TO_RAD, 0.9 * DEG_TO_RAD);

            (texture_z + bump_z, bump_pitch, texture_roll + bump_roll)
        };

        let pitch_target = (pitch_from_accel * impulse_scale + shake_pitch)
            .clamp(-MAX_PITCH_OFFSET_RAD, MAX_PITCH_OFFSET_RAD);
        let pitch_offset_rad = self
            .pitch_spring
            .step(pitch_target, 9.5, 0.85, dt)
            .clamp(-MAX_PITCH_OFFSET_RAD, MAX_PITCH_OFFSET_RAD);

        let roll_target = (corner_roll_target + shake_roll)
            .clamp(-MAX_ROLL_OFFSET_RAD, MAX_ROLL_OFFSET_RAD);
        let roll_offset_rad = self
            .roll_spring
            .step(roll_target, 9.0, 0.88, dt)
            .clamp(-MAX_ROLL_OFFSET_RAD, MAX_ROLL_OFFSET_RAD);

        let delta_y = self
            .fore_aft_spring
            .step(fore_aft_target, 9.5, 0.86, dt)
            .clamp(-MAX_LOCAL_DELTA_M, MAX_LOCAL_DELTA_M);
        let delta_x = self
            .lateral_spring
            .step(lat_offset_target, 8.5, 0.90, dt)
            .clamp(-MAX_LOCAL_DELTA_M, MAX_LOCAL_DELTA_M);
        let delta_z = shake_z.clamp(-MAX_LOCAL_DELTA_M, MAX_LOCAL_DELTA_M);

        let out = DrivingOutput {
            yaw_offset_rad,
            pitch_offset_rad,
            roll_offset_rad,
            fov_delta_deg,
            local_offset_delta: Vec3::new(delta_x, delta_y, delta_z),
            shift_detected,
        };
        self.last_output = out;
        out
    }
}

fn sanitize_unit(v: f32) -> f32 {
    if v.is_finite() {
        v.clamp(-1.0, 1.0)
    } else {
        0.0
    }
}

fn smoothstep(edge0: f32, edge1: f32, x: f32) -> f32 {
    if !x.is_finite() || edge1 <= edge0 {
        return 0.0;
    }
    let t = ((x - edge0) / (edge1 - edge0)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

fn sinf_rt(rad: f32) -> f32 {
    -heading_forward(rad).x
}

fn atan2f_rt(y: f32, x: f32) -> f32 {
    heading_of(Vec3::new(-y, x, 0.0))
}

#[cfg(test)]
mod tests {
    use super::*;
    use viper_rt::math::basis as heading_basis;

    fn sample_straight(speed: f32) -> DrivingSample {
        DrivingSample {
            dt: 0.016,
            basis: heading_basis(0.0),
            velocity: Vec3::new(0.0, speed, 0.0),
            heading: 0.0,
            steer_input: 0.0,
            throttle_input: 0.0,
            brake_input: 0.0,
            look_lr: 0.0,
            look_ud: 0.0,
            is_aiming: false,
        }
    }

    #[test]
    fn drift_look_ahead_points_toward_velocity_and_corners() {
        let cfg = DrivingConfig::default();

        // Drifting with nose north (heading=0) while sliding northeast (v_lat=+8, v_fwd=+16).
        // Travel direction is RIGHT of nose -> yaw offset must be NEGATIVE (looks right).
        let mut dyn_right = DrivingDynamics::new();
        let mut out_right = DrivingOutput::default();
        for _ in 0..45 {
            let mut s = sample_straight(16.0);
            s.velocity = Vec3::new(8.0, 16.0, 0.0);
            out_right = dyn_right.step(s, &cfg);
        }
        assert!(
            out_right.yaw_offset_rad < -0.15,
            "sliding right must look right (negative yaw), got {}",
            out_right.yaw_offset_rad
        );

        // Drifting left (v_lat=-8, v_fwd=+16) + steering left (-0.8) -> yaw offset POSITIVE (looks left).
        let mut dyn_left = DrivingDynamics::new();
        let mut out_left = DrivingOutput::default();
        for _ in 0..45 {
            let mut s = sample_straight(16.0);
            s.velocity = Vec3::new(-8.0, 16.0, 0.0);
            s.steer_input = -0.8;
            out_left = dyn_left.step(s, &cfg);
        }
        assert!(
            out_left.yaw_offset_rad > 0.20,
            "sliding/steering left must look left (positive yaw), got {}",
            out_left.yaw_offset_rad
        );
    }

    #[test]
    fn manual_look_and_aiming_smoothly_override_look_ahead() {
        let cfg = DrivingConfig::default();
        let mut d = DrivingDynamics::new();

        // Build up a strong drift look-ahead first.
        let mut base = DrivingOutput::default();
        for _ in 0..50 {
            let mut s = sample_straight(20.0);
            s.velocity = Vec3::new(9.0, 20.0, 0.0);
            base = d.step(s, &cfg);
        }
        assert!(base.yaw_offset_rad.abs() > 0.15);

        // Player moves right stick/mouse -> look-ahead authority must fade quickly toward zero.
        let mut during_manual = base;
        for _ in 0..35 {
            let mut s = sample_straight(20.0);
            s.velocity = Vec3::new(9.0, 20.0, 0.0);
            s.look_lr = 0.65;
            during_manual = d.step(s, &cfg);
        }
        assert!(
            d.look_authority() < 0.05 && during_manual.yaw_offset_rad.abs() < 0.04,
            "manual look should fade look-ahead out: auth={}, yaw={}",
            d.look_authority(),
            during_manual.yaw_offset_rad
        );

        // Release manual look -> recovers smoothly after hold window.
        let mut after_release = during_manual;
        for _ in 0..110 {
            let mut s = sample_straight(20.0);
            s.velocity = Vec3::new(9.0, 20.0, 0.0);
            after_release = d.step(s, &cfg);
        }
        assert!(
            d.look_authority() > 0.9 && after_release.yaw_offset_rad.abs() > 0.15,
            "look-ahead should recover smoothly after releasing look: auth={}, yaw={}",
            d.look_authority(),
            after_release.yaw_offset_rad
        );
    }

    #[test]
    fn speed_and_acceleration_fov_curve() {
        let cfg = DrivingConfig::default(); // speed_fov_deg = 10.0
        let mut d = DrivingDynamics::new();

        // Parked -> 0 FOV delta.
        let parked = d.step(sample_straight(0.0), &cfg);
        assert!(parked.fov_delta_deg.abs() < 1e-4);

        // Steady highway cruise (55 m/s) -> near +9.5..10.0 deg.
        let mut cruise = DrivingOutput::default();
        for _ in 0..120 {
            cruise = d.step(sample_straight(55.0), &cfg);
        }
        assert!(
            cruise.fov_delta_deg > 8.5 && cruise.fov_delta_deg <= 10.2,
            "expected ~9.5 deg speed FOV at 55 m/s, got {}",
            cruise.fov_delta_deg
        );

        // Hard acceleration from 15 m/s -> adds positive surge above steady speed FOV.
        let mut d_accel = DrivingDynamics::new();
        let mut speed = 15.0f32;
        d_accel.step(sample_straight(speed), &cfg);
        let mut peak_fov = 0.0f32;
        for _ in 0..35 {
            speed += 0.16; // +10 m/s^2
            let mut s = sample_straight(speed);
            s.throttle_input = 1.0;
            let o = d_accel.step(s, &cfg);
            peak_fov = peak_fov.max(o.fov_delta_deg);
        }
        assert!(peak_fov > 2.0, "hard acceleration should boost FOV, got {}", peak_fov);
    }

    #[test]
    fn braking_pitch_and_gear_shift_impulse_are_stable() {
        let cfg = DrivingConfig::default();
        let mut d = DrivingDynamics::new();

        // Accelerate briskly under full throttle, then simulate a crisp transmission upshift torque cut.
        let mut speed = 12.0f32;
        d.step(sample_straight(speed), &cfg);
        let mut saw_shift = false;
        let mut max_pitch_accel = 0.0f32;
        for i in 0..40 {
            let accel_mps2 = if i == 25 { -0.5 } else { 7.5 };
            speed += accel_mps2 * 0.016;
            let mut s = sample_straight(speed);
            s.throttle_input = 1.0;
            let out = d.step(s, &cfg);
            if out.shift_detected {
                saw_shift = true;
            }
            max_pitch_accel = max_pitch_accel.max(out.pitch_offset_rad);
            assert!(out.pitch_offset_rad.is_finite() && out.pitch_offset_rad.abs() <= MAX_PITCH_OFFSET_RAD);
        }
        assert!(saw_shift, "expected upshift impulse detection on torque cut");
        assert!(max_pitch_accel > 0.01, "expected nose-up acceleration pitch, got {}", max_pitch_accel);

        // Heavy braking -> pitch dives negative and head leans slightly forward (+y).
        let mut min_pitch_brake = 0.0f32;
        let mut max_fore_brake = 0.0f32;
        for _ in 0..40 {
            speed = (speed - 14.0 * 0.016).max(0.0);
            let mut s = sample_straight(speed);
            s.brake_input = 1.0;
            let out = d.step(s, &cfg);
            min_pitch_brake = min_pitch_brake.min(out.pitch_offset_rad);
            max_fore_brake = max_fore_brake.max(out.local_offset_delta.y);
        }
        assert!(min_pitch_brake < -0.02, "expected braking dive pitch < -0.02 rad, got {}", min_pitch_brake);
        assert!(max_fore_brake > 0.008, "expected forward head lean under braking, got {}", max_fore_brake);
    }

    #[test]
    fn parked_has_zero_shake_and_moving_bumps_produce_micro_shake() {
        let cfg = DrivingConfig::default();
        let mut d = DrivingDynamics::new();

        // Parked -> strictly zero vertical/roll micro-shake across many frames.
        for _ in 0..50 {
            let out = d.step(sample_straight(0.0), &cfg);
            assert_eq!(out.local_offset_delta.z, 0.0, "parked Z shake must be exactly 0");
            assert_eq!(out.roll_offset_rad, 0.0, "parked roll must be exactly 0");
        }

        // Moving at 30 m/s over a vertical suspension bump -> measurable micro-shake within safe bounds.
        let mut max_abs_z = 0.0f32;
        for i in 0..45 {
            let mut s = sample_straight(30.0);
            s.velocity.z = if i == 15 { 1.4 } else if i == 16 { -0.8 } else { 0.0 };
            let out = d.step(s, &cfg);
            max_abs_z = max_abs_z.max(out.local_offset_delta.z.abs());
            assert!(out.local_offset_delta.z.abs() <= MAX_LOCAL_DELTA_M);
        }
        assert!(max_abs_z > 0.002, "moving over bump should produce micro-shake, got {}", max_abs_z);
    }

    #[test]
    fn off_preset_and_reset_restore_exact_zero() {
        let cfg = DrivingConfig::default();
        let mut d = DrivingDynamics::new();
        for _ in 0..30 {
            let mut s = sample_straight(40.0);
            s.velocity = Vec3::new(6.0, 40.0, 0.5);
            d.step(s, &cfg);
        }
        assert!(d.last_output().fov_delta_deg > 1.0);

        let off_cfg = DrivingPreset::Off.defaults();
        let off_out = d.step(sample_straight(40.0), &off_cfg);
        assert_eq!(off_out, DrivingOutput::default());

        d.reset();
        assert_eq!(d.last_output(), DrivingOutput::default());
        assert_eq!(d.look_authority(), 1.0);
    }

    #[test]
    fn presets_parse_and_cycle_cleanly() {
        assert_eq!(DrivingPreset::parse("Subtle"), Some(DrivingPreset::Subtle));
        assert_eq!(DrivingPreset::parse("dynamic"), Some(DrivingPreset::Dynamic));
        assert_eq!(DrivingPreset::parse("MOTORSPORT"), Some(DrivingPreset::Motorsport));
        assert_eq!(DrivingPreset::parse("off"), Some(DrivingPreset::Off));
        assert_eq!(DrivingPreset::parse("unknown"), None);

        let mut p = DrivingPreset::Subtle;
        for expected in [
            DrivingPreset::Dynamic,
            DrivingPreset::Motorsport,
            DrivingPreset::Off,
            DrivingPreset::Subtle,
        ] {
            p = p.next();
            assert_eq!(p, expected);
        }
    }
}
