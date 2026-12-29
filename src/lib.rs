//! First Person Camera: native Camera View 4 integration on foot and in vehicles,
//! enhanced with a configurable Dynamic Driving Camera physics system.
//!
//! | Control / Action                                   | Default      | What it does                                                        |
//! |----------------------------------------------------|--------------|---------------------------------------------------------------------|
//! | **Hold D-Pad Down + X** / **Hold Z** / **↓+Space** | Native View 4 | Cycle GTA VI's built-in camera views: 1 -> 2 -> 3 -> **4 (FP)** -> 1 |
//! | `toggle`                                           | Unbound      | Optional direct first-person toggle (rebindable in Key Bindings)    |
//! | `menu`                                             | Key Bindings | Open the in-game First Person Camera menu                           |
//!
//! First Person stays active while aiming, shooting, and getting in/out of vehicles, and
//! chains cleanly onto `bbc_mods.dll`'s First Person hooks when BBC First Person is turned OFF
//! in Pause Menu > Mod Settings > First Person (or set `yield_to_bbc_mods = true` to yield).
//!
//! All settings are configurable via the VIper Launcher settings UI
//! (`viper_first_person_camera.ui.html`), `[mod]` in `mods/viper_first_person_camera.toml`,
//! or in-game (`Save Settings` writes `mods\viper-first-person-camera\settings.toml`).

#![cfg_attr(not(test), no_std)]
#![cfg_attr(test, allow(dead_code))]

extern crate alloc;

mod dynamics;
mod native_hooks;
mod view4;

use alloc::format;
use alloc::rc::Rc;
use alloc::string::String;
use alloc::vec;
use alloc::vec::Vec;
use core::cell::RefCell;

use dynamics::{
    DrivingConfig, DrivingDynamics, DrivingPreset, DrivingSample,
    MAX_IMPULSE_PCT, MAX_LOOK_AHEAD_PCT, MAX_SHAKE_PCT, MAX_SPEED_FOV_DEG,
};
use native_hooks::{InstallOutcome, NativeCameraConfig, NativeDrivingFrame};
use viper::controls::{self, Control};
use viper::events::{Args, GameEvent};
use viper::menu::{Event as MenuEvent, Menu, MenuHandler, Page, Row};
use viper::{Error, Flow, Game, Mod, Result, TaskId};

#[cfg(not(test))]
viper::register!(register);

// --- Defaults & limits -----------------------------------------------------------------------------

const TICK_MS: u64 = 16;

/// `0.0` = Game Default (preserves GTA VI's native FOV & ADS zoom; custom 16:9 horizontal FOV `65°..110°`).
const DEFAULT_FOV: f32 = 0.0;
const MIN_CUSTOM_FOV: f32 = 65.0;
const MAX_CUSTOM_FOV: f32 = 110.0;

/// Eye offsets relative to the player ped's `skel_head` bone (metres).
const DEFAULT_HEAD_FOOT_UP: f32 = 0.06;
const DEFAULT_HEAD_FOOT_FORWARD: f32 = 0.11;
const DEFAULT_HEAD_VEH_UP: f32 = 0.06;
const DEFAULT_HEAD_VEH_FORWARD: f32 = 0.11;
const MIN_HEAD_UP: f32 = -0.25;
const MAX_HEAD_UP: f32 = 0.40;
const MIN_HEAD_FORWARD: f32 = -0.25;
const MAX_HEAD_FORWARD: f32 = 0.50;

const DEFAULT_NEAR_CLIP: f32 = 0.06;
const MIN_NEAR_CLIP: f32 = 0.02;
const MAX_NEAR_CLIP: f32 = 0.50;

const FOV_PRESETS: &[f32] = &[
    0.0, 65.0, 70.0, 75.0, 80.0, 85.0, 90.0, 95.0, 100.0, 105.0, 110.0,
];
const NEAR_CLIP_PRESETS: &[(&str, f32)] = &[
    ("Ultra Close (0.04 m)", 0.04),
    ("Default (0.06 m)", 0.06),
    ("Close (0.10 m)", 0.10),
    ("Balanced (0.18 m)", 0.18),
    ("Wide (0.28 m)", 0.28),
];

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
    /// Integrate First Person as Camera View 4 in GTA VI's built-in camera selector (default ON).
    native_view4: bool,
    /// Use GTA VI's own Native First-Person camera (`mode = 2` / `+0xD4 = 1`) with automatic
    /// `skel_head` fallback (default ON). Disable to force pure head-bone camera mode.
    native_game_fp: bool,
    /// When `true`, yield cleanly if `bbc_mods.dll` has placed its First Person hooks.
    /// Defaults to `false` so chaining works seamlessly when BBC First Person is turned OFF.
    yield_to_bbc_mods: bool,
    /// Base 16:9 horizontal FOV in degrees (`0.0` = Game Default, or `65.0..=110.0`), converted
    /// cleanly to RAGE vertical FOV so there is zero fisheye distortion.
    fov: f32,
    /// On-foot vertical offset from `skel_head` (metres).
    head_foot_up: f32,
    /// On-foot forward offset from `skel_head` (metres).
    head_foot_forward: f32,
    /// In-vehicle vertical offset from `skel_head` (metres).
    head_veh_up: f32,
    /// In-vehicle forward offset from `skel_head` (metres).
    head_veh_forward: f32,
    /// Near clip plane distance (metres).
    near_clip: f32,
    /// Dynamic Driving Camera configuration.
    driving: DrivingConfig,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            native_view4: true,
            native_game_fp: true,
            yield_to_bbc_mods: false,
            fov: DEFAULT_FOV,
            head_foot_up: DEFAULT_HEAD_FOOT_UP,
            head_foot_forward: DEFAULT_HEAD_FOOT_FORWARD,
            head_veh_up: DEFAULT_HEAD_VEH_UP,
            head_veh_forward: DEFAULT_HEAD_VEH_FORWARD,
            near_clip: DEFAULT_NEAR_CLIP,
            driving: DrivingConfig::default(),
        }
    }
}

impl Config {
    fn apply_lookup<'a>(&mut self, mut get: impl FnMut(&str) -> Option<&'a str>) {
        if let Some(v) = parse_bool_setting(get("native_view4")) {
            self.native_view4 = v;
        }
        if let Some(raw_mode) = get("camera_mode") {
            let m = raw_mode.trim();
            if m.eq_ignore_ascii_case("native") || m.eq_ignore_ascii_case("game") {
                self.native_game_fp = true;
            } else if m.eq_ignore_ascii_case("head_bone") || m.eq_ignore_ascii_case("headbone") {
                self.native_game_fp = false;
            }
        }
        if let Some(v) = parse_bool_setting(get("native_game_fp")) {
            self.native_game_fp = v;
        }
        if let Some(v) = parse_bool_setting(get("yield_to_bbc_mods")) {
            self.yield_to_bbc_mods = v;
        }
        if let Some(v) = parse_f32_setting(get("fov")) {
            self.fov = v;
        }
        if let Some(v) = parse_f32_setting(get("head_foot_up")) {
            self.head_foot_up = v;
        }
        if let Some(v) = parse_f32_setting(get("head_foot_forward")) {
            self.head_foot_forward = v;
        }
        if let Some(v) = parse_f32_setting(get("head_veh_up")) {
            self.head_veh_up = v;
        }
        if let Some(v) = parse_f32_setting(get("head_veh_forward")) {
            self.head_veh_forward = v;
        }
        if let Some(v) = parse_f32_setting(get("near_clip")) {
            self.near_clip = v;
        }

        // Apply preset defaults first, then allow explicit per-slider overrides on top.
        if let Some(raw_preset) = get("driving_preset") {
            if let Some(preset) = DrivingPreset::parse(raw_preset) {
                self.driving = preset.defaults();
            }
        }
        if let Some(v) = parse_u32_setting(get("look_ahead_pct")) {
            self.driving.look_ahead_pct = v;
        }
        if let Some(v) = parse_f32_setting(get("speed_fov_deg")) {
            self.driving.speed_fov_deg = v;
        }
        if let Some(v) = parse_u32_setting(get("impulse_pct")) {
            self.driving.impulse_pct = v;
        }
        if let Some(v) = parse_u32_setting(get("shake_pct")) {
            self.driving.shake_pct = v;
        }

        *self = self.clamped();
    }

    fn from_lookup<'a>(get: impl FnMut(&str) -> Option<&'a str>) -> Self {
        let mut cfg = Self::default();
        cfg.apply_lookup(get);
        cfg
    }

    fn from_mod(m: &Mod) -> Self {
        Self::from_lookup(|k| m.setting(k))
    }

    fn merge_saved_settings(&mut self, g: &Game<'_>) {
        let s = g.settings();
        let keys = [
            "native_view4",
            "camera_mode",
            "native_game_fp",
            "yield_to_bbc_mods",
            "fov",
            "head_foot_up",
            "head_foot_forward",
            "head_veh_up",
            "head_veh_forward",
            "near_clip",
            "driving_preset",
            "look_ahead_pct",
            "speed_fov_deg",
            "impulse_pct",
            "shake_pct",
        ];
        let vals: Vec<(&str, Option<String>)> = keys.iter().map(|&k| (k, s.get(k))).collect();
        self.apply_lookup(|k| {
            vals.iter()
                .find(|(name, _)| *name == k)
                .and_then(|(_, v)| v.as_deref())
        });
    }

    fn clamped(mut self) -> Self {
        self.fov = clamp_fov(self.fov);
        self.head_foot_up =
            clamp_finite(self.head_foot_up, MIN_HEAD_UP, MAX_HEAD_UP, DEFAULT_HEAD_FOOT_UP);
        self.head_foot_forward = clamp_finite(
            self.head_foot_forward,
            MIN_HEAD_FORWARD,
            MAX_HEAD_FORWARD,
            DEFAULT_HEAD_FOOT_FORWARD,
        );
        self.head_veh_up =
            clamp_finite(self.head_veh_up, MIN_HEAD_UP, MAX_HEAD_UP, DEFAULT_HEAD_VEH_UP);
        self.head_veh_forward = clamp_finite(
            self.head_veh_forward,
            MIN_HEAD_FORWARD,
            MAX_HEAD_FORWARD,
            DEFAULT_HEAD_VEH_FORWARD,
        );
        self.near_clip =
            clamp_finite(self.near_clip, MIN_NEAR_CLIP, MAX_NEAR_CLIP, DEFAULT_NEAR_CLIP);
        self.driving = self.driving.clamped();
        self
    }

    fn to_native_config(&self) -> NativeCameraConfig {
        NativeCameraConfig {
            native_view4: self.native_view4,
            native_game_fp: self.native_game_fp,
            yield_to_bbc_mods: self.yield_to_bbc_mods,
            fov: self.fov,
            foot_up: self.head_foot_up,
            foot_forward: self.head_foot_forward,
            veh_up: self.head_veh_up,
            veh_forward: self.head_veh_forward,
            near_clip: self.near_clip,
        }
    }

    fn fov_label(&self) -> String {
        if self.fov <= 0.0 {
            String::from("Game Default")
        } else {
            format!("{:.0}°", self.fov)
        }
    }

    fn save_to_settings(&self, g: &Game<'_>) -> Result<()> {
        let s = g.settings();
        s.set("native_view4", self.native_view4)?;
        s.set("native_game_fp", self.native_game_fp)?;
        s.set("yield_to_bbc_mods", self.yield_to_bbc_mods)?;
        s.set("fov", format!("{:.1}", self.fov))?;
        s.set("head_foot_up", format!("{:.2}", self.head_foot_up))?;
        s.set("head_foot_forward", format!("{:.2}", self.head_foot_forward))?;
        s.set("head_veh_up", format!("{:.2}", self.head_veh_up))?;
        s.set("head_veh_forward", format!("{:.2}", self.head_veh_forward))?;
        s.set("near_clip", format!("{:.2}", self.near_clip))?;
        s.set("driving_preset", self.driving.preset.key())?;
        s.set("look_ahead_pct", self.driving.look_ahead_pct)?;
        s.set("speed_fov_deg", format!("{:.1}", self.driving.speed_fov_deg))?;
        s.set("impulse_pct", self.driving.impulse_pct)?;
        s.set("shake_pct", self.driving.shake_pct)?;
        s.save()
    }
}

fn parse_bool_setting(raw: Option<&str>) -> Option<bool> {
    let s = raw?.trim();
    if s.eq_ignore_ascii_case("true") || s == "1" || s.eq_ignore_ascii_case("yes") || s.eq_ignore_ascii_case("on") {
        Some(true)
    } else if s.eq_ignore_ascii_case("false") || s == "0" || s.eq_ignore_ascii_case("no") || s.eq_ignore_ascii_case("off") {
        Some(false)
    } else {
        None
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

fn clamp_fov(v: f32) -> f32 {
    if !v.is_finite() || v <= 0.0 {
        DEFAULT_FOV
    } else {
        v.clamp(MIN_CUSTOM_FOV, MAX_CUSTOM_FOV)
    }
}

// --- Runtime state ---------------------------------------------------------------------------------

struct State {
    config: Config,
    tick: Option<TaskId>,
    last_tick_ms: u64,
    prev_in_vehicle: bool,
    dynamics: DrivingDynamics,
    logged_dynamic_active: bool,
}

impl Default for State {
    fn default() -> Self {
        Self {
            config: Config::default(),
            tick: None,
            last_tick_ms: 0,
            prev_in_vehicle: false,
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
        "Native Camera View 4 first-person on foot and in vehicles with Dynamic Driving Camera physics",
    );

    let config = Config::from_mod(m);
    let toggle_label = String::from(m.key_setting("toggle").unwrap_or("Unbound"));
    let menu_label = String::from(m.key_setting("menu").unwrap_or("Key Bindings"));

    let shared: Shared = Rc::new(RefCell::new(State {
        config,
        ..State::default()
    }));

    // Startup: merge persisted settings, install native Camera View 4 hooks, and start driving tick.
    let s = shared.clone();
    m.on_start(move |g| {
        let cfg = {
            let mut st = s.borrow_mut();
            st.config.merge_saved_settings(g);
            st.config
        };

        match native_hooks::install(cfg.to_native_config()) {
            Ok(InstallOutcome::Installed { hooks_placed, chained }) => {
                viper::log!(
                    "First Person Camera v{} ready ({}/4 native View 4 hooks installed, chained={}, view4={}, toggle={}, menu={}, fov={}, driving={})",
                    env!("CARGO_PKG_VERSION"),
                    hooks_placed,
                    chained,
                    cfg.native_view4,
                    toggle_label,
                    menu_label,
                    cfg.fov_label(),
                    cfg.driving.preset.label(),
                );
                let prev = s.borrow_mut().tick.take();
                if let Some(id) = prev {
                    g.cancel(id);
                }
                let s_tick = s.clone();
                let tick_id = g.every(TICK_MS, move |g| driving_tick(g, &s_tick));
                s.borrow_mut().tick = Some(tick_id);
            }
            Ok(InstallOutcome::YieldedToBbc) => {
                viper::log!(
                    "First Person Camera v{}: yielded to bbc_mods.dll (yield_to_bbc_mods=true)",
                    env!("CARGO_PKG_VERSION"),
                );
            }
            Ok(InstallOutcome::Unavailable) => {
                viper::log!(
                    "First Person Camera v{}: native hooks unavailable in this environment",
                    env!("CARGO_PKG_VERSION"),
                );
            }
            Err(e) => {
                viper::log!(
                    "First Person Camera v{}: native View 4 hooks not installed ({e}); game runs untouched",
                    env!("CARGO_PKG_VERSION"),
                );
            }
        }
        Ok(())
    });

    // Clean teardown on hot-reload / unload: restores View 1, aim frames, and original code bytes.
    let s = shared.clone();
    m.on_unload(move |g| {
        if let Some(id) = s.borrow_mut().tick.take() {
            g.cancel(id);
        }
        s.borrow_mut().dynamics.reset();
        native_hooks::uninstall();
        viper::log!("First Person Camera unloaded (native camera & hooks restored)");
        Ok(())
    });

    // Optional direct toggle hotkey: unbound by default (native View 4 requires zero extra binding;
    // players who want a shortcut can bind `toggle` in Launcher Key Bindings or the mod UI).
    let s = shared.clone();
    m.unbound_action("toggle", move |g| toggle_first_person(g, &s));

    // Standardized mod menu (automatically assigned a free F5-F12 slot in Launcher Key Bindings).
    m.mod_menu(ConfigMenu {
        state: shared.clone(),
    });

    // React cleanly to vehicle enter/exit and player death without kicking the player out of FP.
    let s = shared.clone();
    m.on_game_event(move |_g, ev| {
        match ev {
            GameEvent::PlayerDied | GameEvent::EnteredVehicle { .. } | GameEvent::LeftVehicle { .. } => {
                let mut st = s.borrow_mut();
                st.dynamics.reset();
                st.logged_dynamic_active = false;
                st.prev_in_vehicle = matches!(ev, GameEvent::EnteredVehicle { .. });
                native_hooks::clear_driving_frame(false);
            }
            _ => {}
        }
        Ok(())
    });

    // Bus exports for inter-mod / Phone OS / automated verification.
    let s = shared.clone();
    m.export("toggle", "Toggle First Person Camera on/off", move |g, _| {
        toggle_first_person(g, &s)?;
        Ok(Args::new().with(native_hooks::is_first_person_on()))
    });

    let s = shared.clone();
    m.export(
        "set_preset",
        "Set Dynamic Driving Camera preset (subtle|dynamic|motorsport|off)",
        move |_g, args: &Args| {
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
                    native_hooks::clear_driving_frame(false);
                }
                st.logged_dynamic_active = false;
            }
            viper::log!("dynamic driving preset -> {}", preset.label());
            Ok(Args::new().with(preset.key()))
        },
    );

    let s = shared.clone();
    m.export(
        "status",
        "Return current First Person Camera, View 4, & Dynamic Driving telemetry",
        move |_g, _| {
            let st = s.borrow();
            let out = st.dynamics.last_output();
            let fp_on = native_hooks::is_first_person_on();
            let in_veh = native_hooks::is_in_vehicle();
            let eff_fov = native_hooks::applied_fov();
            let msg = format!(
                "enabled={} native_view4={} native_game_fp={} hooks={} chained={} yielded_to_bbc={} yield_to_bbc_mods={} bbc_hooks_detected={} in_vehicle={} preset={} vfov={:.2} base_hfov={:.1} yaw_deg={:.2} pitch_deg={:.2} roll_deg={:.2} shake_mm={:.2} look_auth={:.2}",
                fp_on,
                st.config.native_view4,
                st.config.native_game_fp,
                native_hooks::hooks_placed(),
                native_hooks::is_chained(),
                native_hooks::is_yielded_to_bbc(),
                st.config.yield_to_bbc_mods,
                native_hooks::is_bbc_hooks_detected(),
                in_veh,
                st.config.driving.preset.key(),
                if fp_on && eff_fov > 0.0 { eff_fov } else { st.config.fov },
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

// --- Core toggle & Dynamic Driving tick ------------------------------------------------------------

fn toggle_first_person(g: &Game<'_>, shared: &Shared) -> Result<()> {
    if native_hooks::is_yielded_to_bbc() {
        let _ = g.notify("First Person Camera: yielded to BBC First Person (use Camera View 4)");
        return Ok(());
    }
    if !native_hooks::is_installed() {
        let _ = g.notify("First Person Camera: native hooks unavailable on this build");
        return Ok(());
    }
    let next = !native_hooks::is_first_person_on();
    native_hooks::request_manual_toggle(next);
    if !next {
        let mut st = shared.borrow_mut();
        st.dynamics.reset();
        st.logged_dynamic_active = false;
        let _ = g.notify("First Person Camera: OFF");
    } else {
        let cfg = shared.borrow().config;
        let suffix = if cfg.driving.is_enabled() {
            format!(" — Driving: {}", cfg.driving.preset.label())
        } else {
            String::new()
        };
        let _ = g.notify(&format!("First Person Camera: ON ({}{})", cfg.fov_label(), suffix));
    }
    Ok(())
}

fn push_config(shared: &Shared) {
    let cfg = shared.borrow().config;
    native_hooks::update_config(cfg.to_native_config());
}

/// Lightweight 60 Hz tick that steps Dynamic Driving Camera physics whenever First Person is
/// active inside a vehicle (whether entered via native Camera View 4 or the optional hotkey).
fn driving_tick(g: &Game<'_>, shared: &Shared) -> Result<Flow> {
    if !native_hooks::is_installed() {
        return Ok(Flow::Stop);
    }

    if !native_hooks::is_first_person_on() || g.cutscene_active() {
        let mut st = shared.borrow_mut();
        if st.prev_in_vehicle || st.logged_dynamic_active {
            st.dynamics.reset();
            st.prev_in_vehicle = false;
            st.logged_dynamic_active = false;
            native_hooks::clear_driving_frame(false);
        }
        st.last_tick_ms = 0;
        return Ok(Flow::Continue);
    }

    let is_aiming = g.is_aiming();
    let me = match g.player() {
        Ok(p) => p,
        Err(_) => {
            native_hooks::clear_driving_frame(is_aiming);
            return Ok(Flow::Continue);
        }
    };

    let veh_opt = me.vehicle().unwrap_or(None);
    let in_vehicle = veh_opt.is_some();
    let cfg = shared.borrow().config;

    let now_ms = g.now_ms();
    let dt = {
        let mut st = shared.borrow_mut();
        if in_vehicle != st.prev_in_vehicle {
            st.dynamics.reset();
            st.logged_dynamic_active = false;
            st.prev_in_vehicle = in_vehicle;
        }
        let elapsed_ms = if st.last_tick_ms == 0 {
            TICK_MS
        } else {
            now_ms.saturating_sub(st.last_tick_ms).clamp(1, 50)
        };
        st.last_tick_ms = now_ms;
        (elapsed_ms as f32) * 0.001
    };

    if let Some(veh) = veh_opt {
        if cfg.driving.is_enabled() {
            let veh_ent = veh.entity();
            if let (Ok(basis), Ok(velocity), Ok(heading)) =
                (veh_ent.basis(), veh_ent.velocity(), veh_ent.heading())
            {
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
                    is_aiming,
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
                        "dynamic driving active: speed={:.1}m/s fov_delta=+{:.2}° yaw={:.2}° pitch={:.2}° roll={:.2}° shake_z={:.2}mm",
                        velocity.length(),
                        out.fov_delta_deg,
                        out.yaw_offset_rad * RAD_TO_DEG,
                        out.pitch_offset_rad * RAD_TO_DEG,
                        out.roll_offset_rad * RAD_TO_DEG,
                        out.local_offset_delta.z * 1000.0,
                    );
                }
                native_hooks::publish_driving_frame(NativeDrivingFrame {
                    active: true,
                    is_aiming,
                    output: out,
                });
                return Ok(Flow::Continue);
            }
        }
    }

    {
        let mut st = shared.borrow_mut();
        st.dynamics.reset();
        st.logged_dynamic_active = false;
    }
    native_hooks::clear_driving_frame(is_aiming);
    Ok(Flow::Continue)
}

// --- In-game Config Menu ---------------------------------------------------------------------------

struct ConfigMenu {
    state: Shared,
}

impl ConfigMenu {
    fn main_rows(&self) -> Vec<Row> {
        let st = self.state.borrow();
        let cfg = st.config;
        let fp_on = native_hooks::is_first_person_on();
        let view4_desc = if native_hooks::is_yielded_to_bbc() {
            "Yielded to bbc_mods.dll (turn OFF 'Yield to BBC Mods' below to chain cleanly)."
        } else {
            "Adds First Person as View 4 in GTA VI's camera selector (Hold D-Pad Down + X / Z)."
        };
        vec![
            Row::toggle("First-Person View", fp_on)
                .description("Switch between first-person and third-person immediately."),
            Row::toggle("Native Camera View 4", cfg.native_view4 && !native_hooks::is_yielded_to_bbc())
                .description(view4_desc),
            Row::toggle("Native GTA VI FP Mode", cfg.native_game_fp)
                .description("ON (default): GTA VI's native first-person camera (zero distortion, native hands/cockpit) with head-bone fallback. OFF: head-bone camera."),
            Row::toggle("Yield to BBC Mods", cfg.yield_to_bbc_mods)
                .description("OFF (default): chains cleanly with bbc_mods.dll when BBC First Person is OFF. ON: yields to BBC."),
            Row::submenu("Dynamic Driving Camera")
                .detail(cfg.driving.preset.label())
                .description("Presets & sliders for drift look-ahead, speed FOV, pitch impulse, and road shake."),
            Row::submenu("Field of View")
                .detail(cfg.fov_label())
                .description("Game Default (0°) or distortion-free 16:9 horizontal FOV (65° to 110°); scopes & ADS always zoom natively."),
            Row::submenu("On-Foot Eye Offsets")
                .detail(format!("{:+.2}m / {:+.2}m", cfg.head_foot_up, cfg.head_foot_forward))
                .description("Fine-tune eye up and forward position relative to head bone (skel_head)."),
            Row::submenu("Vehicle Eye Offsets")
                .detail(format!("{:+.2}m / {:+.2}m", cfg.head_veh_up, cfg.head_veh_forward))
                .description("Fine-tune seated eye up and forward position relative to head bone."),
            Row::submenu("Near Clip Plane")
                .detail(format!("{:.2} m", cfg.near_clip))
                .description("Distance before geometry clips near the lens (default 0.06 m)."),
            Row::action("Save Settings")
                .description("Persist all camera, View 4, and Dynamic Driving settings to settings.toml."),
            Row::action("Reset Defaults")
                .description("Restore default View 4, optics, eye offsets, and Dynamic Driving preset."),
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
                let label = if preset <= 0.0 {
                    String::from("Game Default (0°)")
                } else {
                    format!("{:.0}°", preset)
                };
                Row::action(label)
                    .detail(mark)
                    .description("Set base first-person vertical field of view.")
            })
            .collect()
    }

    fn foot_rows(&self) -> Vec<Row> {
        let cfg = self.state.borrow().config;
        vec![
            Row::action("Eye Up +0.01 m")
                .detail(format!("{:+.2} m", cfg.head_foot_up))
                .description("Raise on-foot eye height relative to skel_head."),
            Row::action("Eye Up -0.01 m")
                .detail(format!("{:+.2} m", cfg.head_foot_up))
                .description("Lower on-foot eye height relative to skel_head."),
            Row::action("Eye Forward +0.01 m")
                .detail(format!("{:+.2} m", cfg.head_foot_forward))
                .description("Move on-foot eye position forward."),
            Row::action("Eye Forward -0.01 m")
                .detail(format!("{:+.2} m", cfg.head_foot_forward))
                .description("Move on-foot eye position back."),
            Row::action("Reset On-Foot Offsets")
                .detail(format!("{:+.2} / {:+.2}", DEFAULT_HEAD_FOOT_UP, DEFAULT_HEAD_FOOT_FORWARD))
                .description("Restore default on-foot head-bone offsets."),
        ]
    }

    fn veh_rows(&self) -> Vec<Row> {
        let cfg = self.state.borrow().config;
        vec![
            Row::action("Seated Up +0.01 m")
                .detail(format!("{:+.2} m", cfg.head_veh_up))
                .description("Raise seated eye height relative to skel_head."),
            Row::action("Seated Up -0.01 m")
                .detail(format!("{:+.2} m", cfg.head_veh_up))
                .description("Lower seated eye height relative to skel_head."),
            Row::action("Seated Forward +0.01 m")
                .detail(format!("{:+.2} m", cfg.head_veh_forward))
                .description("Move seated camera forward toward windshield."),
            Row::action("Seated Forward -0.01 m")
                .detail(format!("{:+.2} m", cfg.head_veh_forward))
                .description("Move seated camera back toward headrest."),
            Row::action("Reset Vehicle Offsets")
                .detail(format!("{:+.2} / {:+.2}", DEFAULT_HEAD_VEH_UP, DEFAULT_HEAD_VEH_FORWARD))
                .description("Restore default seated vehicle head-bone offsets."),
        ]
    }

    fn clip_rows(&self) -> Vec<Row> {
        let current = self.state.borrow().config.near_clip;
        NEAR_CLIP_PRESETS
            .iter()
            .map(|&(label, value)| {
                let mark = if (current - value).abs() < 0.01 { "*" } else { "" };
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
                if on != native_hooks::is_first_person_on() {
                    toggle_first_person(g, &self.state)?;
                }
                self.refresh_current_page(menu);
            }
            MenuEvent::Toggled {
                page: PAGE_MAIN,
                row: 1,
                on,
            } => {
                if native_hooks::is_yielded_to_bbc() {
                    let _ = g.notify("First Person Camera: yielded to BBC First Person");
                } else {
                    self.state.borrow_mut().config.native_view4 = on;
                    push_config(&self.state);
                    let _ = g.notify(if on {
                        "Native Camera View 4: ON (Hold D-Pad Down + X / Z)"
                    } else {
                        "Native Camera View 4: OFF"
                    });
                }
                self.refresh_current_page(menu);
            }
            MenuEvent::Toggled {
                page: PAGE_MAIN,
                row: 2,
                on,
            } => {
                self.state.borrow_mut().config.native_game_fp = on;
                push_config(&self.state);
                let _ = g.notify(if on {
                    "Camera Mode: Native GTA VI First-Person (distortion-free)"
                } else {
                    "Camera Mode: Head Bone (skel_head)"
                });
                self.refresh_current_page(menu);
            }
            MenuEvent::Toggled {
                page: PAGE_MAIN,
                row: 3,
                on,
            } => {
                self.state.borrow_mut().config.yield_to_bbc_mods = on;
                let cfg = self.state.borrow().config;
                if on && native_hooks::is_bbc_hooks_detected() {
                    if let Some(id) = self.state.borrow_mut().tick.take() {
                        g.cancel(id);
                    }
                    self.state.borrow_mut().dynamics.reset();
                    native_hooks::yield_to_bbc();
                    let _ = g.notify("First Person Camera: yielded to BBC Mods");
                } else if !on && native_hooks::is_yielded_to_bbc() {
                    match native_hooks::install(cfg.to_native_config()) {
                        Ok(InstallOutcome::Installed { hooks_placed, chained }) => {
                            let prev = self.state.borrow_mut().tick.take();
                            if let Some(id) = prev {
                                g.cancel(id);
                            }
                            let s_tick = self.state.clone();
                            let tick_id = g.every(TICK_MS, move |g| driving_tick(g, &s_tick));
                            self.state.borrow_mut().tick = Some(tick_id);
                            viper::log!(
                                "First Person Camera: re-enabled live ({hooks_placed}/4 hooks, chained={chained})"
                            );
                            let _ = g.notify("First Person Camera: active (chained with BBC Mods)");
                        }
                        Ok(_) => {
                            let _ = g.notify("First Person Camera: hooks unavailable");
                        }
                        Err(e) => {
                            viper::log!("First Person Camera: live re-enable failed ({e})");
                            let _ = g.notify("First Person Camera: failed to chain hooks (see log)");
                        }
                    }
                } else {
                    push_config(&self.state);
                    let _ = g.notify(if on {
                        "Yield to BBC Mods: ON"
                    } else {
                        "Yield to BBC Mods: OFF (chain cleanly)"
                    });
                }
                self.refresh_current_page(menu);
            }
            MenuEvent::Selected {
                page: PAGE_MAIN,
                row,
            } => match row {
                4 => menu.push(Page::new(
                    PAGE_DRIVING,
                    "Dynamic Driving Camera",
                    self.driving_rows(),
                )),
                5 => menu.push(Page::new(PAGE_FOV, "Field of View", self.fov_rows())),
                6 => menu.push(Page::new(
                    PAGE_FOOT,
                    "On-Foot Eye Offsets",
                    self.foot_rows(),
                )),
                7 => menu.push(Page::new(
                    PAGE_VEH,
                    "Vehicle Eye Offsets",
                    self.veh_rows(),
                )),
                8 => menu.push(Page::new(PAGE_CLIP, "Near Clip Plane", self.clip_rows())),
                9 => {
                    let cfg = self.state.borrow().config;
                    cfg.save_to_settings(g)?;
                    let _ = g.notify("First Person Camera: settings saved");
                }
                10 => {
                    {
                        let mut st = self.state.borrow_mut();
                        st.config = Config::default();
                        st.dynamics.reset();
                    }
                    push_config(&self.state);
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
                                native_hooks::clear_driving_frame(false);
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
                self.refresh_current_page(menu);
            }
            MenuEvent::Selected {
                page: PAGE_FOV,
                row,
            } => {
                if let Some(&fov) = FOV_PRESETS.get(row) {
                    self.state.borrow_mut().config.fov = fov;
                    push_config(&self.state);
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
                        0 => st.config.head_foot_up += 0.01,
                        1 => st.config.head_foot_up -= 0.01,
                        2 => st.config.head_foot_forward += 0.01,
                        3 => st.config.head_foot_forward -= 0.01,
                        4 => {
                            st.config.head_foot_up = DEFAULT_HEAD_FOOT_UP;
                            st.config.head_foot_forward = DEFAULT_HEAD_FOOT_FORWARD;
                        }
                        _ => {}
                    }
                    st.config = st.config.clamped();
                }
                push_config(&self.state);
                self.refresh_current_page(menu);
            }
            MenuEvent::Selected {
                page: PAGE_VEH,
                row,
            } => {
                {
                    let mut st = self.state.borrow_mut();
                    match row {
                        0 => st.config.head_veh_up += 0.01,
                        1 => st.config.head_veh_up -= 0.01,
                        2 => st.config.head_veh_forward += 0.01,
                        3 => st.config.head_veh_forward -= 0.01,
                        4 => {
                            st.config.head_veh_up = DEFAULT_HEAD_VEH_UP;
                            st.config.head_veh_forward = DEFAULT_HEAD_VEH_FORWARD;
                        }
                        _ => {}
                    }
                    st.config = st.config.clamped();
                }
                push_config(&self.state);
                self.refresh_current_page(menu);
            }
            MenuEvent::Selected {
                page: PAGE_CLIP,
                row,
            } => {
                if let Some(&(_, value)) = NEAR_CLIP_PRESETS.get(row) {
                    self.state.borrow_mut().config.near_clip = value;
                    push_config(&self.state);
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
    fn default_config_enables_native_view4_and_dynamic_preset() {
        let cfg = Config::default();
        assert!(cfg.native_view4);
        assert!(cfg.native_game_fp);
        assert!(!cfg.yield_to_bbc_mods);
        assert_eq!(cfg.fov, 0.0);
        assert_eq!(cfg.head_foot_up, DEFAULT_HEAD_FOOT_UP);
        assert_eq!(cfg.head_foot_forward, DEFAULT_HEAD_FOOT_FORWARD);
        assert_eq!(cfg.head_veh_up, DEFAULT_HEAD_VEH_UP);
        assert_eq!(cfg.head_veh_forward, DEFAULT_HEAD_VEH_FORWARD);
        assert_eq!(cfg.near_clip, DEFAULT_NEAR_CLIP);
        assert_eq!(cfg.driving.preset, DrivingPreset::Dynamic);
        assert_eq!(cfg.driving.look_ahead_pct, 100);
        assert_eq!(cfg.driving.speed_fov_deg, 10.0);
        assert_eq!(cfg.driving.impulse_pct, 100);
        assert_eq!(cfg.driving.shake_pct, 100);
    }

    #[test]
    fn config_lookup_applies_view4_and_preset_overrides() {
        let subtle = Config::from_lookup(|k| match k {
            "native_view4" => Some("false"),
            "native_game_fp" => Some("false"),
            "yield_to_bbc_mods" => Some("true"),
            "driving_preset" => Some("subtle"),
            _ => None,
        });
        assert!(!subtle.native_view4);
        assert!(!subtle.native_game_fp);
        assert!(subtle.yield_to_bbc_mods);
        assert_eq!(subtle.driving, DrivingPreset::Subtle.defaults());

        let custom = Config::from_lookup(|k| match k {
            "fov" => Some("90"),
            "head_foot_up" => Some("0.08"),
            "driving_preset" => Some("motorsport"),
            "shake_pct" => Some("40"),
            "speed_fov_deg" => Some("14"),
            _ => None,
        });
        assert!(custom.native_view4);
        assert_eq!(custom.fov, 90.0);
        assert_eq!(custom.head_foot_up, 0.08);
        assert_eq!(custom.driving.preset, DrivingPreset::Motorsport);
        assert_eq!(custom.driving.look_ahead_pct, 145);
        assert_eq!(custom.driving.shake_pct, 40);
        assert_eq!(custom.driving.speed_fov_deg, 14.0);
    }

    #[test]
    fn config_clamps_extreme_and_nan_values() {
        let cfg = Config {
            native_view4: true,
            native_game_fp: true,
            yield_to_bbc_mods: false,
            fov: f32::NAN,
            head_foot_up: 99.0,
            head_foot_forward: -5.0,
            head_veh_up: -1.0,
            head_veh_forward: 4.0,
            near_clip: 0.001,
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
        assert_eq!(cfg.head_foot_up, MAX_HEAD_UP);
        assert_eq!(cfg.head_foot_forward, MIN_HEAD_FORWARD);
        assert_eq!(cfg.head_veh_up, MIN_HEAD_UP);
        assert_eq!(cfg.head_veh_forward, MAX_HEAD_FORWARD);
        assert_eq!(cfg.near_clip, MIN_NEAR_CLIP);
        assert_eq!(cfg.driving.look_ahead_pct, MAX_LOOK_AHEAD_PCT);
        assert_eq!(cfg.driving.speed_fov_deg, MAX_SPEED_FOV_DEG);
        assert_eq!(cfg.driving.impulse_pct, MAX_IMPULSE_PCT);
        assert_eq!(cfg.driving.shake_pct, MAX_SHAKE_PCT);

        // Positive custom FOV below MIN_CUSTOM_FOV clamps up to MIN_CUSTOM_FOV; 0 stays Game Default.
        assert_eq!(clamp_fov(0.0), 0.0);
        assert_eq!(clamp_fov(-10.0), 0.0);
        assert_eq!(clamp_fov(45.0), MIN_CUSTOM_FOV);
        assert_eq!(clamp_fov(140.0), MAX_CUSTOM_FOV);
    }
}
