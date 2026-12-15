//! Pure `#![no_std]` state machine and frame math for GTA VI Native Camera View 4 integration.
//!
//! Integrates First Person directly into GTA VI's built-in camera view selector
//! (`Hold D-Pad Down + X` on controller, or `Hold Z` / `Down Arrow + Space` on keyboard)
//! as View 4 (`near -> medium -> far -> FIRST PERSON -> near`), on foot and in vehicles:
//! - Debounces double-stamped `CTL_PRESS_TIME` signals within 500 ms of entering View 4.
//! - Keeps First Person active when aiming, shooting, or entering/exiting vehicles (when the
//!   game temporarily leaves slot 4 without a camera-button press), re-asserting View 4 cleanly.
//! - Falls back to View 1's underlying gameplay camera if a special vehicle's View 4 camera is
//!   not a gameplay director view, while keeping First Person active and View 4 highlighted.
//! - Reorders the HUD selector list so First Person always appears last as **View 4**.

use crate::dynamics::DrivingOutput;
use viper::{Rotation, Vec3};
use viper_rt::math::{basis_of, rotation_of, wrap_angle};

/// Entry hash for the 4th view slot in GTA VI's `camViewModeDirector` HUD selector list.
pub const SLOT4_ENTRY: u32 = 0x869D_A2D7;

/// GTA VI camera mode constants (`[ctl + 0x98]`).
pub const MODE_THIRD: u32 = 0;
#[cfg(test)]
pub const MODE_CINEMATIC: u32 = 1;
#[cfg(test)]
pub const MODE_FIRST: u32 = 2;

/// GTA VI world-sector tile stride encoded in `camFrame.position.w` (two signed i16 sectors).
pub const SECTOR_METRES: f32 = 32.0;

/// Minimum dwell time (ms) after entering View 4 before a camera-change press can leave it.
/// Prevents a single `Hold D-Pad Down + X` press that stamps `CTL_PRESS_TIME` twice (~330 ms)
/// from bouncing immediately back out of First Person.
pub const VIEW4_SETTLE_MS: u64 = 500;

/// Throttle interval (frames) for re-asserting View 4 when the game drops slot 4 without a
/// camera-button press (aiming, vehicle entry/exit, saved per-situation camera).
pub const RESELECT_INTERVAL_FRAMES: u32 = 30;

/// Consecutive frames where First Person is active while the gameplay director's camera is not
/// the rendered view before falling back to View 1's gameplay camera underneath.
pub const NON_GAMEPLAY_FALLBACK_FRAMES: u32 = 8;

/// Game FOV values strictly below this (degrees) belong to sniper scopes / binoculars / camera
/// zoom and are always passed through untouched.
pub const SCOPE_FOV_PASSTHROUGH_BELOW: f32 = 30.0;

pub const MAX_PITCH_RAD: f32 = 1.48; // ~85 degrees up/down
pub const MAX_ROLL_RAD: f32 = 0.10; // ~5.7 degrees safety cap
pub const MIN_EFFECTIVE_FOV: f32 = 30.0;
pub const MAX_EFFECTIVE_FOV: f32 = 120.0;

/// One frame's readings from GTA VI's `camViewModeDirector`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SelectorSnapshot {
    pub press_time: u32,
    pub view: u32,
    pub mode: u32,
    pub slot4: bool,
    pub now_ms: u64,
}

/// Action requested by [`View4StateMachine::step_selector`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SelectorAction {
    /// No selector mutation needed this frame.
    None,
    /// Player cycled into View 4 from `from_view` (0-based) -> First Person is now ON.
    EnteredView4 { from_view: u32 },
    /// Player pressed camera change while settled in View 4 -> leave First Person to View 1.
    LeaveToView1,
    /// Write `CTL_VIEW = 3, CTL_SLOT4 = 1` to keep View 4 selected.
    /// `reselect == true` when the game dropped slot 4 without a press (aiming/vehicle);
    /// `reselect == false` when a double-stamped press occurred inside the 500 ms settle window.
    KeepSlot4 { reselect: bool },
    /// A camera press occurred while selector stayed on slot 4 or within settle window (no write).
    IgnoredPress,
}

/// Pure state machine tracking GTA VI's native Camera View 4 selector integration.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct View4StateMachine {
    on: bool,
    entered_via_view4: bool,
    seen: bool,
    prev_press: u32,
    prev_view: u32,
    prev_mode: u32,
    entered_ms: u64,
    fallback: bool,
    not_shown: u32,
    frame_no: u32,
    last_reselect: u32,
}

impl View4StateMachine {
    pub const fn new() -> Self {
        Self {
            on: false,
            entered_via_view4: false,
            seen: false,
            prev_press: 0,
            prev_view: 0,
            prev_mode: 0,
            entered_ms: 0,
            fallback: false,
            not_shown: 0,
            frame_no: 0,
            last_reselect: 0,
        }
    }

    pub const fn is_on(&self) -> bool {
        self.on
    }

    #[cfg(test)]
    pub const fn is_fallback(&self) -> bool {
        self.fallback
    }

    #[cfg(test)]
    pub const fn entered_via_view4(&self) -> bool {
        self.entered_via_view4
    }

    /// Clears the baseline snapshot (e.g. when `TryGetViewModeController()` returns null).
    pub fn reset_seen(&mut self) {
        self.seen = false;
    }

    /// Advances the Camera View 4 selector state machine by one camera frame.
    pub fn step_selector(
        &mut self,
        snap: SelectorSnapshot,
        native_view4_enabled: bool,
    ) -> SelectorAction {
        self.frame_no = self.frame_no.wrapping_add(1);

        if !native_view4_enabled {
            self.seen = false;
            return SelectorAction::None;
        }

        let had = self.seen;
        self.seen = true;
        let prev_press = self.prev_press;
        let prev_view = self.prev_view;
        self.prev_press = snap.press_time;
        self.prev_view = snap.view;
        self.prev_mode = snap.mode;

        if !had {
            return SelectorAction::None;
        }

        let pressed = snap.press_time != prev_press;

        // 1. Player cycled into View 4 via the game's normal camera selector (mode 0 = third-person).
        if !self.on && snap.slot4 && snap.mode == MODE_THIRD {
            self.on = true;
            self.entered_via_view4 = true;
            self.entered_ms = snap.now_ms;
            self.not_shown = 0;
            self.fallback = false;
            return SelectorAction::EnteredView4 {
                from_view: prev_view,
            };
        }

        // 2. Camera button pressed while in First Person.
        if self.on && pressed {
            let settled = snap.now_ms.saturating_sub(self.entered_ms) >= VIEW4_SETTLE_MS;
            if snap.slot4 || !settled {
                if !snap.slot4 {
                    return SelectorAction::KeepSlot4 { reselect: false };
                }
                return SelectorAction::IgnoredPress;
            }
            // Genuine press to cycle View 4 -> View 1.
            self.on = false;
            self.entered_via_view4 = false;
            self.fallback = false;
            self.not_shown = 0;
            return SelectorAction::LeaveToView1;
        }

        // 3. Game dropped slot 4 without a camera press (aiming, shooting, entering/exiting
        //    vehicles, per-situation camera restore): STAY in First Person and re-assert slot 4
        //    at most twice a second.
        if self.on && !snap.slot4 && !self.fallback {
            if self.frame_no.wrapping_sub(self.last_reselect) >= RESELECT_INTERVAL_FRAMES {
                self.last_reselect = self.frame_no;
                return SelectorAction::KeepSlot4 { reselect: true };
            }
            return SelectorAction::None;
        }

        if !self.on {
            self.fallback = false;
        }

        SelectorAction::None
    }

    /// Call on frames where `camGameplayDirector`'s output matches the rendered frame.
    pub fn on_gameplay_view_shown(&mut self) {
        self.not_shown = 0;
    }

    /// Call on frames where First Person is active but `camGameplayDirector`'s view is NOT on
    /// screen. Returns `true` on the exact frame the fallback to View 1's underlying camera
    /// should trigger (`CTL_SLOT4 = 0, CTL_VIEW = 0` while keeping `on == true`).
    pub fn on_gameplay_view_hidden(
        &mut self,
        slot4_currently_set: bool,
        native_view4_enabled: bool,
    ) -> bool {
        if !self.on || !native_view4_enabled || self.fallback {
            return false;
        }
        self.not_shown = self.not_shown.saturating_add(1);
        if self.not_shown == NON_GAMEPLAY_FALLBACK_FRAMES && slot4_currently_set {
            self.fallback = true;
            return true;
        }
        false
    }

    /// Applies an explicit toggle from an optional hotkey, in-game menu, or bus export.
    pub fn set_manual_toggle(&mut self, enable: bool, now_ms: u64) {
        self.on = enable;
        self.entered_via_view4 = false;
        self.fallback = false;
        self.not_shown = 0;
        if enable {
            self.entered_ms = now_ms;
        }
    }

    /// Called when the user disables Native View 4 integration in settings or unloads the mod.
    /// Returns `true` if First Person was active and the selector should be reset to View 1.
    pub fn disable_native_view4(&mut self) -> bool {
        self.seen = false;
        self.fallback = false;
        self.not_shown = 0;
        if self.on {
            self.on = false;
            self.entered_via_view4 = false;
            return true;
        }
        false
    }
}

/// Reorders GTA VI's HUD camera selector list so `SLOT4_ENTRY` (`0x869da2d7`) is always last
/// (View 4), keeping Views 1/2/3 in natural near -> medium -> far order on foot and in vehicles.
///
/// Returns `Some((new_entries, new_count, new_selected))` when the list should be updated, or
/// `None` if `entries` is empty, over-capacity, or already holds 4 distinct non-slot4 entries.
pub fn reorder_selector_list(
    entries: &[u32],
    selected: usize,
    slot4: bool,
    fp_on: bool,
) -> Option<([u32; 4], usize, usize)> {
    if entries.is_empty() || entries.len() > 4 {
        return None;
    }
    let selected_entry = entries.get(selected).copied();

    let mut out = [0u32; 4];
    let mut len = 0usize;
    for &e in entries {
        if e != SLOT4_ENTRY {
            if len >= 4 {
                return None;
            }
            out[len] = e;
            len += 1;
        }
    }
    if len >= 4 {
        return None;
    }
    out[len] = SLOT4_ENTRY;
    len += 1;

    let new_selected = if slot4 || fp_on {
        len - 1
    } else {
        selected_entry
            .and_then(|sel| out[..len].iter().position(|&x| x == sel))
            .unwrap_or(0)
    };
    Some((out, len, new_selected))
}

/// Decodes a GTA VI sector-packed `camFrame` position (`w = (sy << 16) | sx`, 32 m sectors)
/// into world metres `[x, y, z]`.
#[inline]
pub fn decode_sector_pos(p: [f32; 4]) -> [f32; 3] {
    let w = p[3].to_bits();
    let sx = (w & 0xFFFF) as u16 as i16 as f32;
    let sy = (w >> 16) as u16 as i16 as f32;
    [p[0] + SECTOR_METRES * sx, p[1] + SECTOR_METRES * sy, p[2]]
}

/// Moves a sector-packed `camFrame` position to world point `to`, preserving its sector word `w`.
#[inline]
pub fn encode_moved_pos(p: [f32; 4], to: [f32; 3]) -> [f32; 4] {
    let now = decode_sector_pos(p);
    [
        p[0] + (to[0] - now[0]),
        p[1] + (to[1] - now[1]),
        p[2] + (to[2] - now[2]),
        p[3],
    ]
}

#[inline]
pub fn finite3(a: [f32; 3]) -> bool {
    a[0].is_finite() && a[1].is_finite() && a[2].is_finite()
}

#[inline]
pub fn dist2(a: [f32; 3], b: [f32; 3]) -> f32 {
    let dx = a[0] - b[0];
    let dy = a[1] - b[1];
    let dz = a[2] - b[2];
    dx * dx + dy * dy + dz * dz
}

/// Computes the world-space first-person eye coordinate from the `skel_head` bone position,
/// camera frame axes (`right`, `forward`, `up`), head-relative offsets, and optional Dynamic
/// Driving Camera local inertia/shake delta `(right, forward, up)`.
pub fn compute_eye_position(
    head: [f32; 3],
    right: [f32; 4],
    forward: [f32; 4],
    up: [f32; 4],
    fwd_m: f32,
    up_m: f32,
    dyn_delta: Vec3,
) -> Option<[f32; 3]> {
    let dx = if dyn_delta.x.is_finite() { dyn_delta.x } else { 0.0 };
    let dy = if dyn_delta.y.is_finite() { dyn_delta.y } else { 0.0 };
    let dz = if dyn_delta.z.is_finite() { dyn_delta.z } else { 0.0 };
    let total_fwd = fwd_m + dy;
    let total_up = up_m + dz;
    let eye = [
        head[0] + right[0] * dx + forward[0] * total_fwd + up[0] * total_up,
        head[1] + right[1] * dx + forward[1] * total_fwd + up[1] * total_up,
        head[2] + right[2] * dx + forward[2] * total_fwd + up[2] * total_up,
    ];
    finite3(eye).then_some(eye)
}

/// Applies Dynamic Driving Camera angular offsets (yaw look-ahead, braking/shift pitch, corner
/// roll) to a `camFrame` orthonormal basis `[right, forward, up]`, preserving `.w` lanes.
pub fn apply_driving_basis(
    right: [f32; 4],
    forward: [f32; 4],
    up: [f32; 4],
    dyn_out: DrivingOutput,
) -> ([f32; 4], [f32; 4], [f32; 4]) {
    let dyaw = if dyn_out.yaw_offset_rad.is_finite() {
        dyn_out.yaw_offset_rad
    } else {
        0.0
    };
    let dpitch = if dyn_out.pitch_offset_rad.is_finite() {
        dyn_out.pitch_offset_rad
    } else {
        0.0
    };
    let droll = if dyn_out.roll_offset_rad.is_finite() {
        dyn_out.roll_offset_rad
    } else {
        0.0
    };
    if dyaw.abs() < 1e-6 && dpitch.abs() < 1e-6 && droll.abs() < 1e-6 {
        return (right, forward, up);
    }

    let r_v = Vec3::new(right[0], right[1], right[2]);
    let f_v = Vec3::new(forward[0], forward[1], forward[2]);
    let u_v = Vec3::new(up[0], up[1], up[2]);
    if !r_v.is_finite() || !f_v.is_finite() || !u_v.is_finite() {
        return (right, forward, up);
    }

    let base = rotation_of([r_v, f_v, u_v]);
    let target = Rotation {
        pitch: (base.pitch + dpitch).clamp(-MAX_PITCH_RAD, MAX_PITCH_RAD),
        roll: (base.roll + droll).clamp(-MAX_ROLL_RAD, MAX_ROLL_RAD),
        yaw: wrap_angle(base.yaw + dyaw),
    };
    let [nr, nf, nu] = basis_of(target);
    if !nr.is_finite() || !nf.is_finite() || !nu.is_finite() {
        return (right, forward, up);
    }
    (
        [nr.x, nr.y, nr.z, right[3]],
        [nf.x, nf.y, nf.z, forward[3]],
        [nu.x, nu.y, nu.z, up[3]],
    )
}

/// Computes the vertical FOV (degrees) to write into `camFrame + F_FOV`, or `None` to leave the
/// game's own FOV untouched.
///
/// - Sniper scopes / zoom (`game_fov < 30°`) always pass through untouched.
/// - ADS aiming (`is_aiming == true`) preserves the game's zoomed FOV when narrower than custom FOV.
/// - `custom_fov == 0.0` ("Game Default") preserves GTA VI's native FOV while still applying
///   Dynamic Driving Camera speed/acceleration FOV deltas in vehicles.
pub fn compute_target_fov(
    game_fov: f32,
    custom_fov: f32,
    driving_fov_delta: f32,
    is_aiming: bool,
) -> Option<f32> {
    if !game_fov.is_finite() || game_fov < SCOPE_FOV_PASSTHROUGH_BELOW {
        return None;
    }
    let delta = if driving_fov_delta.is_finite() {
        driving_fov_delta
    } else {
        0.0
    };
    if !custom_fov.is_finite() || custom_fov <= 0.0 {
        if delta.abs() < 1e-4 {
            return None;
        }
        return Some((game_fov + delta).clamp(MIN_EFFECTIVE_FOV, MAX_EFFECTIVE_FOV));
    }
    if is_aiming && game_fov < custom_fov {
        // Respect native ADS zoom when aiming down sights.
        if delta.abs() < 1e-4 {
            return None;
        }
        return Some((game_fov + delta).clamp(MIN_EFFECTIVE_FOV, MAX_EFFECTIVE_FOV));
    }
    Some((custom_fov + delta).clamp(MIN_EFFECTIVE_FOV, MAX_EFFECTIVE_FOV))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn snap(press_time: u32, view: u32, mode: u32, slot4: bool, now_ms: u64) -> SelectorSnapshot {
        SelectorSnapshot {
            press_time,
            view,
            mode,
            slot4,
            now_ms,
        }
    }

    #[test]
    fn view4_cycles_in_and_out_cleanly() {
        let mut sm = View4StateMachine::new();

        // Baseline frame on View 3 (far = index 2).
        assert_eq!(sm.step_selector(snap(100, 2, MODE_THIRD, false, 1000), true), SelectorAction::None);
        assert!(!sm.is_on());

        // Player holds D-Pad Down + X -> game cycles View 3 -> View 4 (slot4 = true).
        assert_eq!(
            sm.step_selector(snap(200, 3, MODE_THIRD, true, 1016), true),
            SelectorAction::EnteredView4 { from_view: 2 }
        );
        assert!(sm.is_on());
        assert!(sm.entered_via_view4());

        // Double-stamp press 200 ms later (within 500 ms settle window) MUST NOT kick player out!
        assert_eq!(
            sm.step_selector(snap(220, 0, MODE_THIRD, false, 1216), true),
            SelectorAction::KeepSlot4 { reselect: false }
        );
        assert!(sm.is_on());

        // After 500 ms settle window, a genuine camera-button press leaves View 4 -> View 1.
        assert_eq!(
            sm.step_selector(snap(300, 0, MODE_THIRD, false, 1600), true),
            SelectorAction::LeaveToView1
        );
        assert!(!sm.is_on());
    }

    #[test]
    fn aiming_and_vehicle_transitions_keep_first_person_active() {
        let mut sm = View4StateMachine::new();
        sm.step_selector(snap(100, 2, MODE_THIRD, false, 1000), true);
        assert_eq!(
            sm.step_selector(snap(200, 3, MODE_THIRD, true, 1016), true),
            SelectorAction::EnteredView4 { from_view: 2 }
        );

        // Player aims a weapon or enters a vehicle: game drops slot4 WITHOUT changing press_time!
        let mut reselects = 0;
        for i in 0..70u64 {
            let act = sm.step_selector(snap(200, 0, MODE_THIRD, false, 1600 + i * 16), true);
            if act == (SelectorAction::KeepSlot4 { reselect: true }) {
                reselects += 1;
            }
            assert!(sm.is_on(), "FP must stay ON while aiming or getting in/out of vehicles");
        }
        assert!(
            (2..=3).contains(&reselects),
            "reselect should be throttled to ~every 30 frames, got {reselects}"
        );

        // Once settled, pressing the camera change button still leaves cleanly to View 1.
        assert_eq!(
            sm.step_selector(snap(350, 0, MODE_THIRD, false, 3000), true),
            SelectorAction::LeaveToView1
        );
        assert!(!sm.is_on());
    }

    #[test]
    fn non_gameplay_view4_camera_falls_back_to_view1_underneath() {
        let mut sm = View4StateMachine::new();
        sm.step_selector(snap(100, 2, MODE_THIRD, false, 1000), true);
        sm.step_selector(snap(200, 3, MODE_THIRD, true, 1016), true);
        assert!(sm.is_on());
        assert!(!sm.is_fallback());

        // 7 frames hidden: not yet fallback.
        for _ in 0..7 {
            assert!(!sm.on_gameplay_view_hidden(true, true));
            assert!(!sm.is_fallback());
        }
        // 8th consecutive hidden frame triggers fallback while keeping FP active!
        assert!(sm.on_gameplay_view_hidden(true, true));
        assert!(sm.is_fallback());
        assert!(sm.is_on());

        // While in fallback, slot4 == false without a press must NOT re-select slot4.
        for i in 0..40u64 {
            assert_eq!(
                sm.step_selector(snap(200, 0, MODE_THIRD, false, 1600 + i * 16), true),
                SelectorAction::None
            );
        }
        assert!(sm.is_on());

        // Camera press still leaves First Person and clears fallback.
        assert_eq!(
            sm.step_selector(snap(300, 0, MODE_THIRD, false, 2500), true),
            SelectorAction::LeaveToView1
        );
        assert!(!sm.is_on());
        assert!(!sm.is_fallback());
    }

    #[test]
    fn selector_list_moves_slot4_to_end_on_foot_and_appends_in_vehicles() {
        const NEAR: u32 = 0x1111;
        const MED: u32 = 0x2222;
        const FAR: u32 = 0x3333;

        // On foot: GTA VI puts SLOT4_ENTRY first; selected=1 (NEAR) must become index 0 ("View 1").
        let (list, len, sel) =
            reorder_selector_list(&[SLOT4_ENTRY, NEAR, MED, FAR], 1, false, false).unwrap();
        assert_eq!((&list[..len], sel), (&[NEAR, MED, FAR, SLOT4_ENTRY][..], 0));

        // On foot with slot4 active: highlight moves to index 3 ("View 4").
        let (list, len, sel) =
            reorder_selector_list(&[SLOT4_ENTRY, NEAR, MED, FAR], 0, true, true).unwrap();
        assert_eq!((&list[..len], sel), (&[NEAR, MED, FAR, SLOT4_ENTRY][..], 3));

        // In vehicle: GTA VI omits SLOT4_ENTRY (3 entries); mod appends it as View 4.
        let (list, len, sel) =
            reorder_selector_list(&[NEAR, MED, FAR], 2, false, false).unwrap();
        assert_eq!((&list[..len], sel), (&[NEAR, MED, FAR, SLOT4_ENTRY][..], 2));

        // In vehicle with FP fallback active (slot4=false, fp_on=true): still highlights View 4!
        let (list, len, sel) =
            reorder_selector_list(&[NEAR, MED, FAR], 0, false, true).unwrap();
        assert_eq!((&list[..len], sel), (&[NEAR, MED, FAR, SLOT4_ENTRY][..], 3));

        // Already 4 non-slot4 entries: safely untouched without overflowing.
        assert_eq!(
            reorder_selector_list(&[NEAR, MED, FAR, 0x4444], 0, false, false),
            None
        );
    }

    #[test]
    fn sector_position_round_trip_preserves_sector_word() {
        let sx: i16 = -12;
        let sy: i16 = 37;
        let w_bits = ((sy as u16 as u32) << 16) | (sx as u16 as u32);
        let packed = [3.5, -2.0, 14.25, f32::from_bits(w_bits)];
        let world = decode_sector_pos(packed);
        assert!((world[0] - (3.5 - 12.0 * 32.0)).abs() < 1e-4);
        assert!((world[1] - (-2.0 + 37.0 * 32.0)).abs() < 1e-4);
        assert!((world[2] - 14.25).abs() < 1e-4);

        let moved = encode_moved_pos(packed, [world[0] + 1.25, world[1] - 0.75, world[2] + 0.5]);
        assert_eq!(moved[3].to_bits(), w_bits);
        let decoded = decode_sector_pos(moved);
        assert!((decoded[0] - (world[0] + 1.25)).abs() < 1e-4);
        assert!((decoded[1] - (world[1] - 0.75)).abs() < 1e-4);
        assert!((decoded[2] - (world[2] + 0.5)).abs() < 1e-4);
    }

    #[test]
    fn fov_passes_through_scopes_and_ads_while_supporting_speed_fov() {
        // Sniper scope (<30°) always untouched.
        assert_eq!(compute_target_fov(18.0, 85.0, 5.0, true), None);
        // Game default (0°) on foot -> untouched.
        assert_eq!(compute_target_fov(52.0, 0.0, 0.0, false), None);
        // Game default (0°) while driving fast -> game FOV + speed FOV delta.
        assert_eq!(compute_target_fov(52.0, 0.0, 8.5, false), Some(60.5));
        // Custom FOV (80°) normal -> custom + delta.
        assert_eq!(compute_target_fov(52.0, 80.0, 6.0, false), Some(86.0));
        // Custom FOV (80°) while aiming (game ADS FOV 40°) -> respects ADS zoom!
        assert_eq!(compute_target_fov(40.0, 80.0, 0.0, true), None);
    }

    #[test]
    fn driving_basis_rotates_and_preserves_w_lanes() {
        let right = [1.0, 0.0, 0.0, 0.25];
        let forward = [0.0, 1.0, 0.0, 0.50];
        let up = [0.0, 0.0, 1.0, 0.75];

        // Zero offsets -> bit-identical passthrough.
        let (r0, f0, u0) = apply_driving_basis(right, forward, up, DrivingOutput::default());
        assert_eq!((r0, f0, u0), (right, forward, up));

        // Positive yaw offset (look left) rotates forward toward -X.
        let out = DrivingOutput {
            yaw_offset_rad: 0.20,
            pitch_offset_rad: 0.05,
            roll_offset_rad: 0.04,
            ..DrivingOutput::default()
        };
        let (r1, f1, u1) = apply_driving_basis(right, forward, up, out);
        assert!(f1[0] < -0.15 && f1[2] > 0.04);
        assert_eq!((r1[3], f1[3], u1[3]), (0.25, 0.50, 0.75));
    }

    #[test]
    fn manual_toggle_and_disable_native_view4_reset_cleanly() {
        let mut sm = View4StateMachine::new();
        sm.set_manual_toggle(true, 5000);
        assert!(sm.is_on());
        assert!(!sm.entered_via_view4());

        // Disabling native View 4 while active requests View 1 restore and clears state.
        assert!(sm.disable_native_view4());
        assert!(!sm.is_on());

        // Subsequent step with native_view4=false does nothing.
        assert_eq!(
            sm.step_selector(snap(999, 3, MODE_THIRD, true, 6000), false),
            SelectorAction::None
        );
        assert!(!sm.is_on());
    }

    #[test]
    fn cinematic_and_game_fp_modes_do_not_falsely_trigger_view4() {
        let mut sm = View4StateMachine::new();
        sm.step_selector(snap(100, 2, MODE_THIRD, false, 1000), true);
        // Cinematic camera mode (1) or game's internal mode 2 must not hijack View 4.
        assert_eq!(
            sm.step_selector(snap(200, 3, MODE_CINEMATIC, true, 1200), true),
            SelectorAction::None
        );
        assert!(!sm.is_on());
        assert_eq!(
            sm.step_selector(snap(300, 3, MODE_FIRST, true, 1400), true),
            SelectorAction::None
        );
        assert!(!sm.is_on());
    }
}
