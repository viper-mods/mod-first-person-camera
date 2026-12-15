//! First Person Camera: seamless first-person view on foot and in vehicles,
//! enhanced with a configurable Dynamic Driving Camera physics system.
//!
//! | Action   | Default       | What it does                                               |
//! |----------|---------------|------------------------------------------------------------|
//! | `toggle` | Ctrl+Shift+V  | Toggle first-person view on/off (on foot and in vehicles)  |
//! | `menu`   | Key Bindings  | Open the in-game First Person Camera menu                  |
//!
//! All hotkeys are rebindable under `[keys]` and parameters under `[mod]` in
//! `viper.toml`, via the VIper Launcher settings UI (`viper_first_person_camera.ui.html`),
//! or in-game (`Save Settings` writes `mods\viper-first-person-camera\settings.toml`).

#![cfg_attr(not(test), no_std)]
#![cfg_attr(test, allow(dead_code))]

extern crate alloc;

mod dynamics;

use alloc::format;
use alloc::rc::Rc;
use alloc::string::String;
use alloc::vec;
use alloc::vec::Vec;
use core::cell::RefCell;

use dynamics::{
    DrivingConfig, DrivingDynamics, DrivingOutput, DrivingPreset, DrivingSample,
    MAX_IMPULSE_PCT, MAX_LOOK_AHEAD_PCT, MAX_SHAKE_PCT, MAX_SPEED_FOV_DEG,
};
use viper::controls::{self, Control};
use viper::events::{Args, GameEvent};
use viper::menu::{Event as MenuEvent, Menu, MenuHandler, Page, Row};
use viper::{Camera, Chord, Error, Flow, Game, Key, Mod, Result, Rotation, TaskId, Vec3};
use viper_rt::math::wrap_angle;

#[cfg(not(test))]
viper::register!(register);

// --- Defaults & limits -----------------------------------------------------------------------------

const TICK_MS: u64 = 16;

const DEFAULT_FOV: f32 = 80.0;
const MIN_FOV: f32 = 65.0;
const MAX_FOV: f32 = 105.0;
const MIN_EFFECTIVE_FOV: f32 = 60.0;
const MAX_EFFECTIVE_FOV: f32 = 120.0;

const DEFAULT_FOOT_HEIGHT: f32 = 0.66;
const DEFAULT_FOOT_FORWARD: f32 = 0.18;
const MIN_FOOT_HEIGHT: f32 = 0.30;
const MAX_FOOT_HEIGHT: f32 = 0.95;
const MIN_FOOT_FORWARD: f32 = 0.00;
const MAX_FOOT_FORWARD: f32 = 0.45;

const DEFAULT_VEH_HEIGHT: f32 = 0.58;
const DEFAULT_VEH_FORWARD: f32 = 0.22;
const MIN_VEH_HEIGHT: f32 = 0.25;
const MAX_VEH_HEIGHT: f32 = 0.95;
const MIN_VEH_FORWARD: f32 = 0.00;
const MAX_VEH_FORWARD: f32 = 0.50;

const DEFAULT_NEAR_CLIP: f32 = 0.28;
const MIN_NEAR_CLIP: f32 = 0.05;
const MAX_NEAR_CLIP: f32 = 0.60;
const MIN_FAR_CLIP: f32 = 1000.0;

const DEFAULT_BLEND_MS: u32 = 180;
const MAX_BLEND_MS: u32 = 500;
const BLEND_PRESETS: &[u32] = &[0, 120, 180, 300, 450];

const FOV_PRESETS: &[f32] = &[65.0, 70.0, 75.0, 80.0, 85.0, 90.0, 95.0, 100.0, 105.0];
const NEAR_CLIP_PRESETS: &[(&str, f32)] = &[
    ("Close (0.12 m)", 0.12),
    ("Tight (0.20 m)", 0.20),
    ("Balanced (0.28 m)", 0.28),
    ("Wide (0.38 m)", 0.38),
];

const MAX_PITCH_RAD: f32 = 1.48; // ~85 degrees up/down
const MAX_ROLL_RAD: f32 = 0.10; // ~5.7 degrees safety cap
const RAD_TO_DEG: f32 = 180.0 / core::f32::consts::PI;

const CONTROL_VEH_BRAKE: Control = Control::named("INPUT_VEH_BRAKE");
const CONTROL_VEH_MOVE_LR: Control = Control::named("INPUT_VEH_MOVE_LR");

// Menu page IDs
const PAGE_MAIN: u32 = 1;
const PAGE_DRIVING: u32 = 2;
const PAGE_FOV: u32 = 3;
const PAGE_FOOT: u32 = 4;
const PAGE_VEH: u32 = 5;
const PAGE_CLIP: u32 = 6;

// --- Configuration ---------------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, PartialEq)]
struct Config {
    fov: f32,
    foot_height: f32,
    foot_forward: f32,
    veh_height: f32,
    veh_forward: f32,
    near_clip: f32,
    blend_ms: u32,
    driving: DrivingConfig,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            fov: DEFAULT_FOV,
            foot_height: DEFAULT_FOOT_HEIGHT,
            foot_forward: DEFAULT_FOOT_FORWARD,
            veh_height: DEFAULT_VEH_HEIGHT,
            veh_forward: DEFAULT_VEH_FORWARD,
            near_clip: DEFAULT_NEAR_CLIP,
            blend_ms: DEFAULT_BLEND_MS,
            driving: DrivingConfig::default(),
        }
    }
}

impl Config {
    fn from_lookup<'a>(mut get: impl FnMut(&str) -> Option<&'a str>) -> Self {
        let mut cfg = Self::default();
        if let Some(v) = parse_f32_setting(get("fov")) {
            cfg.fov = v;
        }
        if let Some(v) = parse_f32_setting(get("foot_height")) {
            cfg.foot_height = v;
        }
        if let Some(v) = parse_f32_setting(get("foot_forward")) {
            cfg.foot_forward = v;
        }
        if let Some(v) = parse_f32_setting(get("veh_height")) {
            cfg.veh_height = v;
        }
        if let Some(v) = parse_f32_setting(get("veh_forward")) {
            cfg.veh_forward = v;
        }
        if let Some(v) = parse_f32_setting(get("near_clip")) {
            cfg.near_clip = v;
        }
        if let Some(v) = parse_u32_setting(get("blend_ms")) {
            cfg.blend_ms = v;
        }

        // Apply preset defaults first, then allow explicit per-slider overrides on top.
        if let Some(raw_preset) = get("driving_preset") {
            if let Some(preset) = DrivingPreset::parse(raw_preset) {
                cfg.driving = preset.defaults();
            }
        }
        if let Some(v) = parse_u32_setting(get("look_ahead_pct")) {
            cfg.driving.look_ahead_pct = v;
        }
        if let Some(v) = parse_f32_setting(get("speed_fov_deg")) {
            cfg.driving.speed_fov_deg = v;
        }
        if let Some(v) = parse_u32_setting(get("impulse_pct")) {
            cfg.driving.impulse_pct = v;
        }
        if let Some(v) = parse_u32_setting(get("shake_pct")) {
            cfg.driving.shake_pct = v;
        }

        cfg.clamped()
    }

    fn from_mod(m: &Mod) -> Self {
        Self::from_lookup(|k| m.setting(k))
    }

    fn clamped(mut self) -> Self {
        self.fov = clamp_finite(self.fov, MIN_FOV, MAX_FOV, DEFAULT_FOV);
        self.foot_height =
            clamp_finite(self.foot_height, MIN_FOOT_HEIGHT, MAX_FOOT_HEIGHT, DEFAULT_FOOT_HEIGHT);
        self.foot_forward = clamp_finite(
            self.foot_forward,
            MIN_FOOT_FORWARD,
            MAX_FOOT_FORWARD,
            DEFAULT_FOOT_FORWARD,
        );
        self.veh_height =
            clamp_finite(self.veh_height, MIN_VEH_HEIGHT, MAX_VEH_HEIGHT, DEFAULT_VEH_HEIGHT);
        self.veh_forward =
            clamp_finite(self.veh_forward, MIN_VEH_FORWARD, MAX_VEH_FORWARD, DEFAULT_VEH_FORWARD);
        self.near_clip =
            clamp_finite(self.near_clip, MIN_NEAR_CLIP, MAX_NEAR_CLIP, DEFAULT_NEAR_CLIP);
        self.blend_ms = self.blend_ms.min(MAX_BLEND_MS);
        self.driving = self.driving.clamped();
        self
    }

    fn offset_for(&self, in_vehicle: bool) -> Vec3 {
        if in_vehicle {
            Vec3::new(0.0, self.veh_forward, self.veh_height)
        } else {
            Vec3::new(0.0, self.foot_forward, self.foot_height)
        }
    }

    fn next_blend_ms(&self) -> u32 {
        for &preset in BLEND_PRESETS {
            if preset > self.blend_ms {
                return preset;
            }
        }
        BLEND_PRESETS[0]
    }

    fn save_to_settings(&self, g: &Game<'_>) -> Result<()> {
        let s = g.settings();
        s.set("fov", format!("{:.1}", self.fov))?;
        s.set("foot_height", format!("{:.2}", self.foot_height))?;
        s.set("foot_forward", format!("{:.2}", self.foot_forward))?;
        s.set("veh_height", format!("{:.2}", self.veh_height))?;
        s.set("veh_forward", format!("{:.2}", self.veh_forward))?;
        s.set("near_clip", format!("{:.2}", self.near_clip))?;
        s.set("blend_ms", self.blend_ms)?;
        s.set("driving_preset", self.driving.preset.key())?;
        s.set("look_ahead_pct", self.driving.look_ahead_pct)?;
        s.set("speed_fov_deg", format!("{:.1}", self.driving.speed_fov_deg))?;
        s.set("impulse_pct", self.driving.impulse_pct)?;
        s.set("shake_pct", self.driving.shake_pct)?;
        s.save()
    }
}

fn parse_f32_setting(raw: Option<&str>) -> Option<f32> {
    raw?.trim().parse::<f32>().ok().filter(|v| v.is_finite())
}

fn parse_u32_setting(raw: Option<&str>) -> Option<u32> {
    raw?.trim().parse::<u32>().ok()
}

fn clamp_finite(v: f32, min: f32, max: f32, fallback: f32) -> f32 {
    if v.is_finite() {
        v.clamp(min, max)
    } else {
        fallback
    }
}

fn compose_rotation(base: Rotation, out: DrivingOutput) -> Rotation {
    let base_pitch = if base.pitch.is_finite() { base.pitch } else { 0.0 };
    let base_yaw = if base.yaw.is_finite() { base.yaw } else { 0.0 };
    let pitch = (base_pitch + out.pitch_offset_rad).clamp(-MAX_PITCH_RAD, MAX_PITCH_RAD);
    let yaw = wrap_angle(base_yaw + out.yaw_offset_rad);
    let roll = if out.roll_offset_rad.is_finite() {
        out.roll_offset_rad.clamp(-MAX_ROLL_RAD, MAX_ROLL_RAD)
    } else {
        0.0
    };
    Rotation { pitch, roll, yaw }
}

fn compose_fov(base_fov: f32, fov_delta_deg: f32) -> f32 {
    let delta = if fov_delta_deg.is_finite() {
        fov_delta_deg
    } else {
        0.0
    };
    clamp_finite(base_fov + delta, MIN_EFFECTIVE_FOV, MAX_EFFECTIVE_FOV, DEFAULT_FOV)
}

fn approx_eq(a: f32, b: f32) -> bool {
    (a - b).abs() < 1e-4
}

fn vec3_approx_eq(a: Vec3, b: Vec3) -> bool {
    approx_eq(a.x, b.x) && approx_eq(a.y, b.y) && approx_eq(a.z, b.z)
}

// --- Runtime state ---------------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, PartialEq)]
struct Attachment {
    ped_addr: usize,
    ped_slot: u32,
    in_vehicle: bool,
    offset: Vec3,
}

struct State {
    config: Config,
    /// User wants first-person mode enabled.
    enabled: bool,
    /// Temporarily yielded to an active cutscene; resumes once the cutscene finishes.
    paused_for_cutscene: bool,
    cam: Option<Camera>,
    tick: Option<TaskId>,
    attachment: Option<Attachment>,
    applied_fov: f32,
    applied_near_clip: f32,
    far_clip: f32,
    last_tick_ms: u64,
    dynamics: DrivingDynamics,
    logged_dynamic_active: bool,
}

impl Default for State {
    fn default() -> Self {
        Self {
            config: Config::default(),
            enabled: false,
            paused_for_cutscene: false,
            cam: None,
            tick: None,
            attachment: None,
            applied_fov: 0.0,
            applied_near_clip: 0.0,
            far_clip: 0.0,
            last_tick_ms: 0,
            dynamics: DrivingDynamics::new(),
            logged_dynamic_active: false,
        }
    }
}

type Shared = Rc<RefCell<State>>;

// --- Registration ----------------------------------------------------------------------------------

#[cfg_attr(test, allow(dead_code))]
fn register(m: &mut Mod) {
    m.author("VIper").description(
        "First-person camera on foot and in vehicles with Dynamic Driving Camera physics",
    );

    let config = Config::from_mod(m);
    let toggle_label = String::from(m.key_setting("toggle").unwrap_or("Ctrl+Shift+V"));
    let menu_label = String::from(m.key_setting("menu").unwrap_or("Key Bindings"));

    let shared: Shared = Rc::new(RefCell::new(State {
        config,
        ..State::default()
    }));

    // Startup log banner
    let s = shared.clone();
    m.on_start(move |_g| {
        let cfg = s.borrow().config;
        viper::log!(
            "First Person Camera v{} ready (toggle={}, menu={}, fov={:.0}°, driving={})",
            env!("CARGO_PKG_VERSION"),
            toggle_label,
            menu_label,
            cfg.fov,
            cfg.driving.preset.label(),
        );
        Ok(())
    });

    // Clean teardown on hot-reload / unload: always restores gameplay camera and FOV.
    let s = shared.clone();
    m.on_unload(move |g| {
        deactivate(g, &s, 0, false);
        viper::log!("First Person Camera unloaded (gameplay camera restored)");
        Ok(())
    });

    // Toggle hotkey: Ctrl+Shift+V by default (zero conflicts with base game or other mods).
    let s = shared.clone();
    m.action("toggle", Chord::new(Key::V).ctrl().shift(), move |g| {
        toggle_first_person(g, &s)
    });

    // Standardized mod menu (automatically assigned a free F5-F12 slot in Launcher Key Bindings).
    m.mod_menu(ConfigMenu {
        state: shared.clone(),
    });

    // React cleanly to player death and vehicle enter/exit transitions.
    let s = shared.clone();
    m.on_game_event(move |g, ev| {
        match ev {
            GameEvent::PlayerDied => {
                if s.borrow().enabled {
                    deactivate(g, &s, 0, false);
                    viper::log!("player died -> restored gameplay camera");
                }
            }
            GameEvent::EnteredVehicle { .. } => {
                let mut st = s.borrow_mut();
                st.dynamics.reset();
                st.logged_dynamic_active = false;
                if st.enabled {
                    viper::log!(
                        "entered vehicle (dynamic driving preset={})",
                        st.config.driving.preset.label()
                    );
                }
            }
            GameEvent::LeftVehicle { .. } => {
                let (was_enabled, had_veh_attach) = {
                    let mut st = s.borrow_mut();
                    st.dynamics.reset();
                    st.logged_dynamic_active = false;
                    let had = st.attachment.map(|a| a.in_vehicle).unwrap_or(false);
                    (st.enabled, had)
                };
                if was_enabled && had_veh_attach {
                    let _ = apply_config_if_active(g, &s);
                    let base_fov = s.borrow().config.fov;
                    viper::log!(
                        "exited vehicle -> restored base FOV={:.1}° and on-foot offset",
                        base_fov
                    );
                }
            }
            _ => {}
        }
        Ok(())
    });

    // Bus exports for inter-mod / Phone OS / automated verification.
    let s = shared.clone();
    m.export("toggle", "Toggle First Person Camera on/off", move |g, _| {
        toggle_first_person(g, &s)?;
        Ok(Args::new().with(s.borrow().enabled))
    });

    let s = shared.clone();
    m.export(
        "set_preset",
        "Set Dynamic Driving Camera preset (subtle|dynamic|motorsport|off)",
        move |g, args: &Args| {
            let name = args
                .get(0)
                .and_then(|v| v.as_str())
                .ok_or(Error::InvalidArgument("preset name required"))?;
            let preset = DrivingPreset::parse(name)
                .ok_or(Error::InvalidArgument("expected subtle, dynamic, motorsport, or off"))?;
            {
                let mut st = s.borrow_mut();
                st.config.driving.apply_preset(preset);
                if preset == DrivingPreset::Off {
                    st.dynamics.reset();
                }
                st.logged_dynamic_active = false;
            }
            apply_config_if_active(g, &s)?;
            viper::log!("dynamic driving preset -> {}", preset.label());
            Ok(Args::new().with(preset.key()))
        },
    );

    let s = shared.clone();
    m.export(
        "status",
        "Return current First Person Camera & Dynamic Driving telemetry",
        move |_g, _| {
            let st = s.borrow();
            let out = st.dynamics.last_output();
            let in_veh = st.attachment.map(|a| a.in_vehicle).unwrap_or(false);
            let msg = format!(
                "enabled={} in_vehicle={} preset={} fov={:.2} base_fov={:.1} yaw_deg={:.2} pitch_deg={:.2} roll_deg={:.2} shake_mm={:.2} look_auth={:.2}",
                st.enabled,
                in_veh,
                st.config.driving.preset.key(),
                if st.enabled { st.applied_fov } else { st.config.fov },
                st.config.fov,
                out.yaw_offset_rad * RAD_TO_DEG,
                out.pitch_offset_rad * RAD_TO_DEG,
                out.roll_offset_rad * RAD_TO_DEG,
                out.local_offset_delta.z * 1000.0,
                st.dynamics.look_authority(),
            );
            Ok(Args::new().with(msg))
        },
    );
}

// --- Core camera lifecycle -------------------------------------------------------------------------

fn toggle_first_person(g: &Game<'_>, shared: &Shared) -> Result<()> {
    let currently_enabled = shared.borrow().enabled;
    if currently_enabled {
        let blend = shared.borrow().config.blend_ms;
        deactivate(g, shared, blend, true);
        Ok(())
    } else {
        activate(g, shared, true)
    }
}

fn activate(g: &Game<'_>, shared: &Shared, announce: bool) -> Result<()> {
    if g.cutscene_active() {
        if announce {
            let _ = g.notify("First Person Camera: unavailable during cutscenes");
        }
        return Ok(());
    }

    let me = g.player()?;
    if me.death_state()?.is_dead() {
        if announce {
            let _ = g.notify("First Person Camera: unavailable while dead");
        }
        return Ok(());
    }

    let in_vehicle = me.vehicle()?.is_some();
    let cfg = shared.borrow().config;
    let offset = cfg.offset_for(in_vehicle);

    let gp_view = g.gameplay_camera();
    let rot = compose_rotation(gp_view.rotation, DrivingOutput::default());
    let far_clip = g.rendered_clip().1.max(MIN_FAR_CLIP);
    let start_pos = me.position()? + Vec3::new(0.0, 0.0, offset.z);

    let cam = g.create_camera(start_pos, rot, cfg.fov)?;
    if let Err(e) = cam.attach_to(&me.entity(), offset) {
        cam.destroy();
        return Err(e);
    }
    let _ = cam.set_clip(cfg.near_clip, far_clip);

    if let Err(e) = g.render_cameras(&cam, cfg.blend_ms) {
        cam.destroy();
        return Err(e);
    }

    let prev_tick = shared.borrow_mut().tick.take();
    if let Some(id) = prev_tick {
        g.cancel(id);
    }

    let s_tick = shared.clone();
    let tick_id = g.every(TICK_MS, move |g| tick(g, &s_tick));

    let entity = me.entity();
    let now_ms = g.now_ms();
    {
        let mut st = shared.borrow_mut();
        st.enabled = true;
        st.paused_for_cutscene = false;
        st.cam = Some(cam);
        st.tick = Some(tick_id);
        st.attachment = Some(Attachment {
            ped_addr: entity.address(),
            ped_slot: entity.slot(),
            in_vehicle,
            offset,
        });
        st.applied_fov = cfg.fov;
        st.applied_near_clip = cfg.near_clip;
        st.far_clip = far_clip;
        st.last_tick_ms = now_ms;
        st.dynamics.reset();
        st.logged_dynamic_active = false;
    }

    viper::log!(
        "enabled (in_vehicle={}, base_fov={:.1}°, driving={})",
        in_vehicle,
        cfg.fov,
        cfg.driving.preset.label()
    );
    if announce {
        let suffix = if in_vehicle && cfg.driving.is_enabled() {
            format!(" — Driving: {}", cfg.driving.preset.label())
        } else {
            String::new()
        };
        let _ = g.notify(&format!("First Person Camera: ON ({:.0}° FOV{})", cfg.fov, suffix));
    }
    Ok(())
}

fn release_camera(g: &Game<'_>, cam: Camera, blend_ms: u32) {
    let _ = g.stop_rendering_cameras(blend_ms);
    if blend_ms == 0 {
        cam.destroy();
    } else {
        g.after(u64::from(blend_ms) + 120, move |_| {
            cam.destroy();
            Ok(())
        });
    }
}

fn deactivate(g: &Game<'_>, shared: &Shared, blend_ms: u32, announce: bool) {
    let (cam, tick_id, was_enabled) = {
        let mut st = shared.borrow_mut();
        let was = st.enabled;
        st.enabled = false;
        st.paused_for_cutscene = false;
        st.attachment = None;
        st.applied_fov = 0.0;
        st.applied_near_clip = 0.0;
        st.far_clip = 0.0;
        st.last_tick_ms = 0;
        st.dynamics.reset();
        st.logged_dynamic_active = false;
        (st.cam.take(), st.tick.take(), was)
    };

    if let Some(id) = tick_id {
        g.cancel(id);
    }

    if let Some(cam) = cam {
        release_camera(g, cam, blend_ms);
    }

    if was_enabled {
        viper::log!("disabled (restored gameplay camera & base FOV)");
    }
    if announce && was_enabled {
        let _ = g.notify("First Person Camera: OFF");
    }
}

fn pause_camera_for_cutscene(g: &Game<'_>, shared: &Shared) {
    let cam = {
        let mut st = shared.borrow_mut();
        st.paused_for_cutscene = true;
        st.attachment = None;
        st.dynamics.reset();
        st.logged_dynamic_active = false;
        st.cam.take()
    };
    if let Some(cam) = cam {
        release_camera(g, cam, 0);
    }
}

fn resume_camera_after_cutscene(g: &Game<'_>, shared: &Shared) -> Result<()> {
    let me = g.player()?;
    if me.death_state()?.is_dead() {
        return Ok(());
    }
    let in_vehicle = me.vehicle()?.is_some();
    let cfg = shared.borrow().config;
    let offset = cfg.offset_for(in_vehicle);
    let gp_view = g.gameplay_camera();
    let rot = compose_rotation(gp_view.rotation, DrivingOutput::default());
    let far_clip = g.rendered_clip().1.max(MIN_FAR_CLIP);
    let start_pos = me.position()? + Vec3::new(0.0, 0.0, offset.z);

    let cam = g.create_camera(start_pos, rot, cfg.fov)?;
    if let Err(e) = cam.attach_to(&me.entity(), offset) {
        cam.destroy();
        return Err(e);
    }
    let _ = cam.set_clip(cfg.near_clip, far_clip);
    if let Err(e) = g.render_cameras(&cam, cfg.blend_ms) {
        cam.destroy();
        return Err(e);
    }

    let entity = me.entity();
    let now_ms = g.now_ms();
    let mut st = shared.borrow_mut();
    st.paused_for_cutscene = false;
    st.cam = Some(cam);
    st.attachment = Some(Attachment {
        ped_addr: entity.address(),
        ped_slot: entity.slot(),
        in_vehicle,
        offset,
    });
    st.applied_fov = cfg.fov;
    st.applied_near_clip = cfg.near_clip;
    st.far_clip = far_clip;
    st.last_tick_ms = now_ms;
    st.dynamics.reset();
    Ok(())
}

/// Per-frame update (~60 Hz while active): syncs rotation, dynamic driving physics,
/// FOV, near clip, and vehicle/ped attachment changes.
fn tick(g: &Game<'_>, shared: &Shared) -> Result<Flow> {
    let (enabled, paused) = {
        let st = shared.borrow();
        (st.enabled, st.paused_for_cutscene)
    };
    if !enabled {
        return Ok(Flow::Stop);
    }

    if g.cutscene_active() {
        if !paused {
            pause_camera_for_cutscene(g, shared);
        }
        return Ok(Flow::Continue);
    } else if paused {
        let _ = resume_camera_after_cutscene(g, shared);
        return Ok(Flow::Continue);
    }

    let me = match g.player() {
        Ok(p) => p,
        Err(_) => return Ok(Flow::Continue),
    };
    if me.death_state().map(|d| d.is_dead()).unwrap_or(false) {
        deactivate(g, shared, 0, false);
        return Ok(Flow::Stop);
    }

    let cam_handle = match shared.borrow().cam {
        Some(c) if c.exists() => {
            if !c.is_rendering() && !g.cameras_rendering() {
                let _ = g.render_cameras(&c, 0);
            }
            c
        }
        _ => {
            if !g.cameras_rendering() {
                let _ = resume_camera_after_cutscene(g, shared);
            }
            return Ok(Flow::Continue);
        }
    };

    let now_ms = g.now_ms();
    let dt = {
        let mut st = shared.borrow_mut();
        let elapsed_ms = if st.last_tick_ms == 0 {
            TICK_MS
        } else {
            now_ms.saturating_sub(st.last_tick_ms).clamp(1, 50)
        };
        st.last_tick_ms = now_ms;
        (elapsed_ms as f32) * 0.001
    };

    let veh_opt = me.vehicle().unwrap_or(None);
    let in_vehicle = veh_opt.is_some();
    let cfg = shared.borrow().config;
    let prev_in_vehicle = shared
        .borrow()
        .attachment
        .map(|a| a.in_vehicle)
        .unwrap_or(in_vehicle);

    // Guarantee clean reset on any in_vehicle state transition (even if an event was missed).
    if in_vehicle != prev_in_vehicle {
        let mut st = shared.borrow_mut();
        st.dynamics.reset();
        st.logged_dynamic_active = false;
        if !in_vehicle {
            viper::log!(
                "exited vehicle -> restored base FOV={:.1}° and on-foot offset",
                cfg.fov
            );
        }
    }

    // Step Dynamic Driving Camera when inside a vehicle and preset != Off.
    let dyn_out = if let Some(veh) = veh_opt {
        if cfg.driving.is_enabled() {
            let veh_ent = veh.entity();
            match (veh_ent.basis(), veh_ent.velocity(), veh_ent.heading()) {
                (Ok(basis), Ok(velocity), Ok(heading)) => {
                    let sample = DrivingSample {
                        dt,
                        basis,
                        velocity,
                        heading,
                        steer_input: controls::value(g, CONTROL_VEH_MOVE_LR),
                        throttle_input: controls::value(g, controls::VEH_ACCELERATE),
                        brake_input: controls::value(g, CONTROL_VEH_BRAKE),
                        look_lr: controls::value(g, controls::LOOK_LR),
                        look_ud: controls::value(g, controls::LOOK_UD),
                        is_aiming: g.is_aiming(),
                    };
                    let mut st = shared.borrow_mut();
                    let out = st.dynamics.step(sample, &cfg.driving);
                    if !st.logged_dynamic_active
                        && (out.fov_delta_deg.abs() > 0.25
                            || out.yaw_offset_rad.abs() > 0.015
                            || out.pitch_offset_rad.abs() > 0.008)
                    {
                        st.logged_dynamic_active = true;
                        viper::log!(
                            "dynamic driving active: speed={:.1}m/s fov={:.2}° (+{:.2}°) yaw={:.2}° pitch={:.2}° roll={:.2}° shake_z={:.2}mm",
                            velocity.length(),
                            compose_fov(cfg.fov, out.fov_delta_deg),
                            out.fov_delta_deg,
                            out.yaw_offset_rad * RAD_TO_DEG,
                            out.pitch_offset_rad * RAD_TO_DEG,
                            out.roll_offset_rad * RAD_TO_DEG,
                            out.local_offset_delta.z * 1000.0,
                        );
                    }
                    out
                }
                _ => DrivingOutput::default(),
            }
        } else {
            shared.borrow_mut().dynamics.reset();
            DrivingOutput::default()
        }
    } else {
        DrivingOutput::default()
    };

    // Update attachment offset if ped, vehicle state, or dynamic head offset changed.
    let entity = me.entity();
    let desired_offset = cfg.offset_for(in_vehicle) + dyn_out.local_offset_delta;
    let desired_attach = Attachment {
        ped_addr: entity.address(),
        ped_slot: entity.slot(),
        in_vehicle,
        offset: desired_offset,
    };

    let needs_reattach = match shared.borrow().attachment {
        Some(prev) => {
            prev.ped_addr != desired_attach.ped_addr
                || prev.ped_slot != desired_attach.ped_slot
                || prev.in_vehicle != desired_attach.in_vehicle
                || !vec3_approx_eq(prev.offset, desired_attach.offset)
        }
        None => true,
    };
    if needs_reattach && cam_handle.attach_to(&entity, desired_attach.offset).is_ok() {
        shared.borrow_mut().attachment = Some(desired_attach);
    }

    // Apply live effective FOV & near-clip updates cleanly.
    let target_fov = compose_fov(cfg.fov, dyn_out.fov_delta_deg);
    let (applied_fov, applied_near_clip, far_clip) = {
        let st = shared.borrow();
        (st.applied_fov, st.applied_near_clip, st.far_clip)
    };
    if !approx_eq(applied_fov, target_fov) && cam_handle.set_fov(target_fov).is_ok() {
        shared.borrow_mut().applied_fov = target_fov;
    }
    if !approx_eq(applied_near_clip, cfg.near_clip)
        && cam_handle
            .set_clip(cfg.near_clip, far_clip.max(MIN_FAR_CLIP))
            .is_ok()
    {
        shared.borrow_mut().applied_near_clip = cfg.near_clip;
    }

    // Mirror gameplay camera rotation + dynamic driving offsets.
    let gp_view = g.gameplay_camera();
    let final_rot = compose_rotation(gp_view.rotation, dyn_out);
    let _ = cam_handle.set_rotation(final_rot);

    Ok(Flow::Continue)
}

/// Immediately applies current config to the active camera if enabled.
fn apply_config_if_active(g: &Game<'_>, shared: &Shared) -> Result<()> {
    let (enabled, cam_opt, cfg, far_clip, dyn_out) = {
        let st = shared.borrow();
        (
            st.enabled,
            st.cam,
            st.config,
            st.far_clip,
            st.dynamics.last_output(),
        )
    };
    if !enabled {
        return Ok(());
    }
    let Some(cam) = cam_opt else {
        return Ok(());
    };
    let me = g.player()?;
    let in_vehicle = me.vehicle()?.is_some();
    let active_out = if in_vehicle && cfg.driving.is_enabled() {
        dyn_out
    } else {
        DrivingOutput::default()
    };
    let offset = cfg.offset_for(in_vehicle) + active_out.local_offset_delta;
    let entity = me.entity();
    let _ = cam.attach_to(&entity, offset);
    let target_fov = compose_fov(cfg.fov, active_out.fov_delta_deg);
    let _ = cam.set_fov(target_fov);
    let _ = cam.set_clip(cfg.near_clip, far_clip.max(MIN_FAR_CLIP));

    let mut st = shared.borrow_mut();
    st.attachment = Some(Attachment {
        ped_addr: entity.address(),
        ped_slot: entity.slot(),
        in_vehicle,
        offset,
    });
    st.applied_fov = target_fov;
    st.applied_near_clip = cfg.near_clip;
    Ok(())
}

// --- In-game Config Menu ---------------------------------------------------------------------------

struct ConfigMenu {
    state: Shared,
}

impl ConfigMenu {
    fn main_rows(&self) -> Vec<Row> {
        let st = self.state.borrow();
        let cfg = st.config;
        let blend_detail = if cfg.blend_ms == 0 {
            String::from("Instant")
        } else {
            format!("{} ms", cfg.blend_ms)
        };
        vec![
            Row::toggle("First-Person View", st.enabled)
                .description("Switch between first-person and third-person view."),
            Row::submenu("Dynamic Driving Camera")
                .detail(cfg.driving.preset.label())
                .description("Presets & sliders for drift look-ahead, speed FOV, pitch impulse, and road shake."),
            Row::submenu("Field of View")
                .detail(format!("{:.0}°", cfg.fov))
                .description("Adjust base first-person FOV (65° to 105°)."),
            Row::submenu("On-Foot Eye Offsets")
                .detail(format!("{:+.2}m / {:+.2}m", cfg.foot_height, cfg.foot_forward))
                .description("Fine-tune eye height and forward position on foot."),
            Row::submenu("Vehicle Eye Offsets")
                .detail(format!("{:+.2}m / {:+.2}m", cfg.veh_height, cfg.veh_forward))
                .description("Fine-tune seated eye height and forward position in vehicles."),
            Row::submenu("Near Clip Plane")
                .detail(format!("{:.2} m", cfg.near_clip))
                .description("Distance before geometry clips near the lens."),
            Row::action("Transition Blend")
                .detail(blend_detail)
                .description("Cycle smooth blend duration when toggling view."),
            Row::action("Save Settings")
                .description("Persist all camera and Dynamic Driving settings to settings.toml."),
            Row::action("Reset Defaults")
                .description("Restore default FOV, eye offsets, and Dynamic Driving preset."),
        ]
    }

    fn driving_rows(&self) -> Vec<Row> {
        let d = self.state.borrow().config.driving;
        vec![
            Row::action("Preset (Cycle)")
                .detail(d.preset.label())
                .description("Cycle quick profile: Subtle, Dynamic (default), Motorsport, or Off."),
            Row::action("Drift / Yaw Look-Ahead +10%")
                .detail(format!("{}%", d.look_ahead_pct))
                .description("Increase corner & drift yaw lead (max 200%)."),
            Row::action("Drift / Yaw Look-Ahead -10%")
                .detail(format!("{}%", d.look_ahead_pct))
                .description("Decrease corner & drift yaw lead (min 0%)."),
            Row::action("Speed & Accel FOV +2°")
                .detail(format!("+{:.1}°", d.speed_fov_deg))
                .description("Increase maximum high-speed FOV boost (max +18°)."),
            Row::action("Speed & Accel FOV -2°")
                .detail(format!("+{:.1}°", d.speed_fov_deg))
                .description("Decrease maximum high-speed FOV boost (min 0°)."),
            Row::action("Accel / Brake / Shift Impulse +10%")
                .detail(format!("{}%", d.impulse_pct))
                .description("Increase spring-damped pitch, head inertia, and shift feel (max 200%)."),
            Row::action("Accel / Brake / Shift Impulse -10%")
                .detail(format!("{}%", d.impulse_pct))
                .description("Decrease spring-damped pitch, head inertia, and shift feel (min 0%)."),
            Row::action("Road / Suspension Shake +10%")
                .detail(format!("{}%", d.shake_pct))
                .description("Increase speed & bump micro-rumble (zero while parked, max 200%)."),
            Row::action("Road / Suspension Shake -10%")
                .detail(format!("{}%", d.shake_pct))
                .description("Decrease speed & bump micro-rumble (min 0%)."),
        ]
    }

    fn fov_rows(&self) -> Vec<Row> {
        let current = self.state.borrow().config.fov;
        FOV_PRESETS
            .iter()
            .map(|&preset| {
                let mark = if (current - preset).abs() < 0.5 { "*" } else { "" };
                Row::action(format!("{:.0}°", preset))
                    .detail(mark)
                    .description("Set base first-person vertical field of view.")
            })
            .collect()
    }

    fn foot_rows(&self) -> Vec<Row> {
        let cfg = self.state.borrow().config;
        vec![
            Row::action("Eye Height +0.02 m")
                .detail(format!("{:+.2} m", cfg.foot_height))
                .description("Raise on-foot eye height."),
            Row::action("Eye Height -0.02 m")
                .detail(format!("{:+.2} m", cfg.foot_height))
                .description("Lower on-foot eye height."),
            Row::action("Eye Forward +0.02 m")
                .detail(format!("{:+.2} m", cfg.foot_forward))
                .description("Move on-foot eye position forward."),
            Row::action("Eye Forward -0.02 m")
                .detail(format!("{:+.2} m", cfg.foot_forward))
                .description("Move on-foot eye position back."),
            Row::action("Reset On-Foot Offsets")
                .detail(format!("{:+.2} / {:+.2}", DEFAULT_FOOT_HEIGHT, DEFAULT_FOOT_FORWARD))
                .description("Restore default on-foot eye offsets."),
        ]
    }

    fn veh_rows(&self) -> Vec<Row> {
        let cfg = self.state.borrow().config;
        vec![
            Row::action("Seated Height +0.02 m")
                .detail(format!("{:+.2} m", cfg.veh_height))
                .description("Raise seated eye height inside vehicles."),
            Row::action("Seated Height -0.02 m")
                .detail(format!("{:+.2} m", cfg.veh_height))
                .description("Lower seated eye height inside vehicles."),
            Row::action("Seated Forward +0.02 m")
                .detail(format!("{:+.2} m", cfg.veh_forward))
                .description("Move seated camera closer to the steering wheel."),
            Row::action("Seated Forward -0.02 m")
                .detail(format!("{:+.2} m", cfg.veh_forward))
                .description("Move seated camera back toward the headrest."),
            Row::action("Reset Vehicle Offsets")
                .detail(format!("{:+.2} / {:+.2}", DEFAULT_VEH_HEIGHT, DEFAULT_VEH_FORWARD))
                .description("Restore default seated vehicle offsets."),
        ]
    }

    fn clip_rows(&self) -> Vec<Row> {
        let current = self.state.borrow().config.near_clip;
        NEAR_CLIP_PRESETS
            .iter()
            .map(|&(label, value)| {
                let mark = if (current - value).abs() < 0.015 { "*" } else { "" };
                Row::action(label)
                    .detail(mark)
                    .description("Adjust camera near clip plane distance.")
            })
            .collect()
    }

    fn refresh_current_page(&self, menu: &mut Menu) {
        let Some(page_id) = menu.page().map(|p| p.id) else {
            return;
        };
        let rows = match page_id {
            PAGE_MAIN => self.main_rows(),
            PAGE_DRIVING => self.driving_rows(),
            PAGE_FOV => self.fov_rows(),
            PAGE_FOOT => self.foot_rows(),
            PAGE_VEH => self.veh_rows(),
            PAGE_CLIP => self.clip_rows(),
            _ => return,
        };
        if let Some(p) = menu.page_mut() {
            p.set_rows(rows);
        }
    }
}

impl MenuHandler for ConfigMenu {
    fn open(&mut self, _g: &Game<'_>) -> Result<Page> {
        Ok(Page::new(PAGE_MAIN, "First Person Camera", self.main_rows()))
    }

    fn event(&mut self, g: &Game<'_>, menu: &mut Menu, event: MenuEvent) -> Result<()> {
        match event {
            MenuEvent::Toggled {
                page: PAGE_MAIN,
                row: 0,
                on,
            } => {
                if on != self.state.borrow().enabled {
                    toggle_first_person(g, &self.state)?;
                }
                self.refresh_current_page(menu);
            }
            MenuEvent::Selected {
                page: PAGE_MAIN,
                row,
            } => match row {
                1 => menu.push(Page::new(
                    PAGE_DRIVING,
                    "Dynamic Driving Camera",
                    self.driving_rows(),
                )),
                2 => menu.push(Page::new(PAGE_FOV, "Field of View", self.fov_rows())),
                3 => menu.push(Page::new(
                    PAGE_FOOT,
                    "On-Foot Eye Offsets",
                    self.foot_rows(),
                )),
                4 => menu.push(Page::new(
                    PAGE_VEH,
                    "Vehicle Eye Offsets",
                    self.veh_rows(),
                )),
                5 => menu.push(Page::new(PAGE_CLIP, "Near Clip Plane", self.clip_rows())),
                6 => {
                    let next = self.state.borrow().config.next_blend_ms();
                    self.state.borrow_mut().config.blend_ms = next;
                    self.refresh_current_page(menu);
                }
                7 => {
                    let cfg = self.state.borrow().config;
                    cfg.save_to_settings(g)?;
                    let _ = g.notify("First Person Camera: settings saved");
                }
                8 => {
                    {
                        let mut st = self.state.borrow_mut();
                        st.config = Config::default();
                        st.dynamics.reset();
                    }
                    apply_config_if_active(g, &self.state)?;
                    self.refresh_current_page(menu);
                    let _ = g.notify("First Person Camera: defaults restored");
                }
                _ => {}
            },
            MenuEvent::Selected {
                page: PAGE_DRIVING,
                row,
            } => {
                {
                    let mut st = self.state.borrow_mut();
                    match row {
                        0 => {
                            let next = st.config.driving.preset.next();
                            st.config.driving.apply_preset(next);
                            if next == DrivingPreset::Off {
                                st.dynamics.reset();
                            }
                            st.logged_dynamic_active = false;
                        }
                        1 => {
                            st.config.driving.look_ahead_pct =
                                (st.config.driving.look_ahead_pct + 10).min(MAX_LOOK_AHEAD_PCT);
                        }
                        2 => {
                            st.config.driving.look_ahead_pct =
                                st.config.driving.look_ahead_pct.saturating_sub(10);
                        }
                        3 => {
                            st.config.driving.speed_fov_deg =
                                (st.config.driving.speed_fov_deg + 2.0).min(MAX_SPEED_FOV_DEG);
                        }
                        4 => {
                            st.config.driving.speed_fov_deg =
                                (st.config.driving.speed_fov_deg - 2.0).max(0.0);
                        }
                        5 => {
                            st.config.driving.impulse_pct =
                                (st.config.driving.impulse_pct + 10).min(MAX_IMPULSE_PCT);
                        }
                        6 => {
                            st.config.driving.impulse_pct =
                                st.config.driving.impulse_pct.saturating_sub(10);
                        }
                        7 => {
                            st.config.driving.shake_pct =
                                (st.config.driving.shake_pct + 10).min(MAX_SHAKE_PCT);
                        }
                        8 => {
                            st.config.driving.shake_pct =
                                st.config.driving.shake_pct.saturating_sub(10);
                        }
                        _ => {}
                    }
                    st.config = st.config.clamped();
                }
                apply_config_if_active(g, &self.state)?;
                self.refresh_current_page(menu);
            }
            MenuEvent::Selected {
                page: PAGE_FOV,
                row,
            } => {
                if let Some(&fov) = FOV_PRESETS.get(row) {
                    self.state.borrow_mut().config.fov = fov;
                    apply_config_if_active(g, &self.state)?;
                    self.refresh_current_page(menu);
                }
            }
            MenuEvent::Selected {
                page: PAGE_FOOT,
                row,
            } => {
                {
                    let mut st = self.state.borrow_mut();
                    match row {
                        0 => st.config.foot_height += 0.02,
                        1 => st.config.foot_height -= 0.02,
                        2 => st.config.foot_forward += 0.02,
                        3 => st.config.foot_forward -= 0.02,
                        4 => {
                            st.config.foot_height = DEFAULT_FOOT_HEIGHT;
                            st.config.foot_forward = DEFAULT_FOOT_FORWARD;
                        }
                        _ => {}
                    }
                    st.config = st.config.clamped();
                }
                apply_config_if_active(g, &self.state)?;
                self.refresh_current_page(menu);
            }
            MenuEvent::Selected {
                page: PAGE_VEH,
                row,
            } => {
                {
                    let mut st = self.state.borrow_mut();
                    match row {
                        0 => st.config.veh_height += 0.02,
                        1 => st.config.veh_height -= 0.02,
                        2 => st.config.veh_forward += 0.02,
                        3 => st.config.veh_forward -= 0.02,
                        4 => {
                            st.config.veh_height = DEFAULT_VEH_HEIGHT;
                            st.config.veh_forward = DEFAULT_VEH_FORWARD;
                        }
                        _ => {}
                    }
                    st.config = st.config.clamped();
                }
                apply_config_if_active(g, &self.state)?;
                self.refresh_current_page(menu);
            }
            MenuEvent::Selected {
                page: PAGE_CLIP,
                row,
            } => {
                if let Some(&(_, value)) = NEAR_CLIP_PRESETS.get(row) {
                    self.state.borrow_mut().config.near_clip = value;
                    apply_config_if_active(g, &self.state)?;
                    self.refresh_current_page(menu);
                }
            }
            _ => {}
        }
        Ok(())
    }

    fn tick(&mut self, _g: &Game<'_>, menu: &mut Menu) {
        if menu.page().map(|p| p.id) == Some(PAGE_MAIN) {
            self.refresh_current_page(menu);
        }
    }
}

// --- Unit tests ------------------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_config_uses_dynamic_preset() {
        let cfg = Config::default();
        assert_eq!(cfg.fov, DEFAULT_FOV);
        assert_eq!(cfg.driving.preset, DrivingPreset::Dynamic);
        assert_eq!(cfg.driving.look_ahead_pct, 100);
        assert_eq!(cfg.driving.speed_fov_deg, 10.0);
        assert_eq!(cfg.driving.impulse_pct, 100);
        assert_eq!(cfg.driving.shake_pct, 100);
    }

    #[test]
    fn config_lookup_applies_preset_then_overrides() {
        let subtle = Config::from_lookup(|k| match k {
            "driving_preset" => Some("subtle"),
            _ => None,
        });
        assert_eq!(subtle.driving, DrivingPreset::Subtle.defaults());

        let custom = Config::from_lookup(|k| match k {
            "fov" => Some("90"),
            "driving_preset" => Some("motorsport"),
            "shake_pct" => Some("40"),
            "speed_fov_deg" => Some("14"),
            _ => None,
        });
        assert_eq!(custom.fov, 90.0);
        assert_eq!(custom.driving.preset, DrivingPreset::Motorsport);
        assert_eq!(custom.driving.look_ahead_pct, 145);
        assert_eq!(custom.driving.shake_pct, 40);
        assert_eq!(custom.driving.speed_fov_deg, 14.0);
    }

    #[test]
    fn config_clamps_extreme_and_nan_values() {
        let cfg = Config {
            fov: f32::NAN,
            foot_height: 99.0,
            foot_forward: -5.0,
            veh_height: -1.0,
            veh_forward: 4.0,
            near_clip: 0.001,
            blend_ms: 9999,
            driving: DrivingConfig {
                preset: DrivingPreset::Dynamic,
                look_ahead_pct: 999,
                speed_fov_deg: 80.0,
                impulse_pct: 500,
                shake_pct: 500,
            },
        }
        .clamped();

        assert_eq!(cfg.fov, DEFAULT_FOV);
        assert_eq!(cfg.foot_height, MAX_FOOT_HEIGHT);
        assert_eq!(cfg.foot_forward, MIN_FOOT_FORWARD);
        assert_eq!(cfg.veh_height, MIN_VEH_HEIGHT);
        assert_eq!(cfg.veh_forward, MAX_VEH_FORWARD);
        assert_eq!(cfg.near_clip, MIN_NEAR_CLIP);
        assert_eq!(cfg.blend_ms, MAX_BLEND_MS);
        assert_eq!(cfg.driving.look_ahead_pct, MAX_LOOK_AHEAD_PCT);
        assert_eq!(cfg.driving.speed_fov_deg, MAX_SPEED_FOV_DEG);
        assert_eq!(cfg.driving.impulse_pct, MAX_IMPULSE_PCT);
        assert_eq!(cfg.driving.shake_pct, MAX_SHAKE_PCT);
    }

    #[test]
    fn compose_rotation_and_fov_clamp_safely() {
        let base = Rotation {
            pitch: 1.45,
            roll: 0.5,
            yaw: 3.10,
        };
        let out = DrivingOutput {
            yaw_offset_rad: 0.25,
            pitch_offset_rad: 0.20,
            roll_offset_rad: 0.50,
            fov_delta_deg: 25.0,
            local_offset_delta: Vec3::ZERO,
            shift_detected: false,
        };
        let rot = compose_rotation(base, out);
        assert_eq!(rot.pitch, MAX_PITCH_RAD);
        assert_eq!(rot.roll, MAX_ROLL_RAD);
        assert!(rot.yaw >= -core::f32::consts::PI && rot.yaw <= core::f32::consts::PI);

        assert_eq!(compose_fov(105.0, 25.0), MAX_EFFECTIVE_FOV);
        assert_eq!(compose_fov(65.0, -20.0), MIN_EFFECTIVE_FOV);
        assert_eq!(compose_fov(80.0, f32::NAN), 80.0);
    }
}
