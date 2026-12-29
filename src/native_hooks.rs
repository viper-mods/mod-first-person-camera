//! Native GTA VI (`game_scarlett_master.exe` 1.0.2.1) Camera View 4 & `skel_head` frame hooks.
//!
//! Installs up to 4 verified, 8-byte-aligned atomic runtime hooks:
//! 1. `UPDATE_RVA` (`0x00C6_C630`, `camManager::Update` entry): restores `director` & active
//!    `camera` frames saved on the previous pass before GTA VI updates camera physics/collision.
//! 2. `CALL_RVA` (`0x00C6_CB20`, `call PropagateFrame` `0x00F5_1CB0`): register-preserving
//!    pre-call thunk that steps the native View 4 selector state machine and moves the rendered
//!    gameplay frame (plus aim-reader frames) to the player's `skel_head` bone, layering
//!    Dynamic Driving Camera offsets directly onto the frame when in a vehicle.
//! 3. `SLOT_GATE_RVA` (`0x00AE_2840`, "is 4th camera view slot offered?"): answers `1` while
//!    Native Camera View 4 is enabled so GTA VI's own camera selector cycles
//!    `View 1 (near) -> View 2 (medium) -> View 3 (far) -> View 4 (First Person) -> View 1`
//!    both on foot and in vehicles.
//! 4. `LIST_RVA` (`0x00AE_2580`, selector list builder): moves `SLOT4_ENTRY` (`0x869da2d7`)
//!    to the end of the HUD selector list so First Person always displays as **View 4**.
//!
//! Safety & interoperability:
//! - Safely chains onto any pre-existing `E8`/`E9`/`FF 25` hook (`prepare_detour_or_chain_rva` /
//!   `prepare_call_site_or_chain_rva`), including VODKA v0.7.0+'s `first_person_fov` call-site hook
//!   and `bbc_mods.dll`'s pass-through First Person hooks when BBC First Person is turned OFF in
//!   Pause Menu > Mod Settings > First Person.
//! - Optional `yield_to_bbc_mods` setting (default `false`) allows players who prefer BBC's own
//!   First Person to yield cleanly with zero patched bytes.
//! - Uses single 8-byte aligned atomic stores (`AtomicU64`) on all four 16-byte-aligned sites
//!   so live threads never observe a torn instruction, and cleanly restores previous bytes on
//!   `on_unload` / hot reload when no subsequent mod chained on top.

use alloc::string::String;
use alloc::vec::Vec;
use core::sync::atomic::{AtomicBool, AtomicU32, AtomicU8, AtomicUsize, Ordering};

use crate::dynamics::DrivingOutput;
use crate::view4::View4StateMachine;
#[cfg(all(target_os = "windows", target_arch = "x86_64"))]
use crate::view4::{
    MODE_FIRST, MODE_THIRD, SelectorAction, SelectorSnapshot, apply_driving_basis,
    compute_eye_position, compute_target_fov, decode_sector_pos, dist2, encode_moved_pos, finite3,
    reorder_selector_list,
};
use viper::host::Mutex;

// --- Verified GTA VI 1.0.2.1 RVAs & Signatures (preferred base 0x140000000) ------------------------

/// `camManager::Update(bool pre_pass)` entry.
const UPDATE_RVA: usize = 0x00C6_C630;
/// `push r15; push r14; push r13; push r12; push rsi; push rdi; push rbp; push rbx; sub rsp,0x2c8`
const UPDATE_BYTES: [u8; 16] = [
    0x41, 0x57, 0x41, 0x56, 0x41, 0x55, 0x41, 0x54, 0x56, 0x57, 0x55, 0x53, 0x48, 0x81, 0xEC, 0xC8,
];
/// First 3 whole instructions (`push r15; push r14; push r13`, 6 bytes, position-independent).
const UPDATE_MOVED: usize = 6;

/// `call PropagateFrame` (`0x00F5_1CB0`) inside `camManager::Update` (`rcx = &running_frame`).
const CALL_RVA: usize = 0x00C6_CB20;
/// `lea rcx, [rsp+0x1d0]` immediately preceding `CALL_RVA`.
const CALL_LEA_BYTES: [u8; 8] = [0x48, 0x8D, 0x8C, 0x24, 0xD0, 0x01, 0x00, 0x00];
/// `PropagateFrame(camFrame*)` entry.
const PROPAGATE_RVA: usize = 0x00F5_1CB0;
const PROPAGATE_BYTES: [u8; 9] = [0x56, 0x57, 0x48, 0x81, 0xEC, 0xF8, 0x00, 0x00, 0x00];

/// `GetEntityBoneWorldPos(entity*, u32 bone_hash, float4* out) -> u8` (1 = found).
const BONE_POS_RVA: usize = 0x00AA_A700;
const BONE_POS_BYTES: [u8; 14] = [
    0x41, 0x56, 0x56, 0x57, 0x53, 0x48, 0x83, 0xEC, 0x58, 0x4C, 0x89, 0xC6, 0x89, 0xD3,
];
/// `GetVehiclePedIsIn(u32 ped_id) -> vehicle* or 0`.
const PED_VEHICLE_RVA: usize = 0x04DD_7510;
const PED_VEHICLE_BYTES: [u8; 9] = [0x48, 0x83, 0xEC, 0x28, 0xE8, 0x27, 0x00, 0x00, 0x00];
/// `FindPlayerPed(idx)` -> verifies `PLAYER_PED_RVA`.
const PLAYER_PED_FN_RVA: usize = 0x004B_0330;
const PLAYER_PED_FN_BYTES: [u8; 11] = [
    0x84, 0xC9, 0x75, 0x08, 0x48, 0x8B, 0x05, 0xFD, 0x6A, 0x6A, 0x0A,
];
const PLAYER_PED_RVA: usize = 0x0AB5_6E38;

/// `camGameplayDirector*` global & getter verification.
const GAMEPLAY_DIRECTOR_RVA: usize = 0x099F_ECE8;
const GAMEPLAY_DIRECTOR_GETTER_RVA: usize = 0x0507_3C10;
const GAMEPLAY_DIRECTOR_GETTER_BYTES: [u8; 8] =
    [0x48, 0x8B, 0x05, 0xD1, 0xB0, 0x98, 0x04, 0xC3];

/// `TryGetViewModeController() -> ctl or 0` (checked lookup; never spins on missing key).
const TRY_CTL_RVA: usize = 0x0507_3C20;
const TRY_CTL_BYTES: [u8; 29] = [
    0x48, 0x83, 0xEC, 0x28, 0xE8, 0xA7, 0x00, 0x00, 0x00, 0x84, 0xC0, 0x74, 0x09, 0x48, 0x83, 0xC4,
    0x28, 0xE9, 0x0A, 0x00, 0x00, 0x00, 0x31, 0xC0, 0x48, 0x83, 0xC4, 0x28, 0xC3,
];
const PRESS_STORE_RVA: usize = 0x0422_433C;
const PRESS_STORE_BYTES: [u8; 13] = [
    0xC6, 0x86, 0xDF, 0x00, 0x00, 0x00, 0x01, 0x89, 0xBE, 0xF4, 0x00, 0x00, 0x00,
];
const CYCLE_RVA: usize = 0x0422_45C6;
const CYCLE_BYTES: [u8; 20] = [
    0x8B, 0x91, 0xAC, 0x00, 0x00, 0x00, 0x48, 0x89, 0xCE, 0xE8, 0x9C, 0x02, 0x00, 0x00, 0x89, 0x86,
    0xAC, 0x00, 0x00, 0x00,
];

/// "Is the 4th camera view slot offered?" `fn(ctl) -> u8`.
const SLOT_GATE_RVA: usize = 0x00AE_2840;
const SLOT_GATE_BYTES: [u8; 8] = [0x56, 0x48, 0x83, 0xEC, 0x20, 0x48, 0x89, 0xCE];
/// `push rsi; sub rsp, 0x20` (5 bytes, position-independent).
const SLOT_GATE_MOVED: usize = 5;

/// Selector list builder `fn(ctl, ...) -> usize`.
const LIST_RVA: usize = 0x00AE_2580;
const LIST_BYTES: [u8; 12] = [
    0x41, 0x57, 0x41, 0x56, 0x56, 0x57, 0x55, 0x53, 0x48, 0x83, 0xEC, 0x28,
];
/// `push r15; push r14; push rsi` (5 bytes, position-independent).
const LIST_MOVED: usize = 5;

// `camViewModeDirector` field offsets.
const CTL_LIST_COUNT: usize = 0x84;
const CTL_LIST: usize = 0x88;
const CTL_MODE: usize = 0x98;
const CTL_PREV_MODE: usize = 0x9C;
const CTL_TARGET_MODE: usize = 0xA0;
const CTL_VIEW: usize = 0xAC;
const CTL_FP_TOGGLE: usize = 0xD4;
const CTL_SLOT4: usize = 0xD9;
const CTL_LIST_SELECTED: usize = 0xF0;
const CTL_PRESS_TIME: usize = 0xF4;

/// `finalRenderedCamFrame.m_Fov` (`0x0A02_CF40 + 0x50`), read by `GET_FINAL_RENDERED_CAM_FOV`.
const FINAL_RENDERED_CAM_FOV_RVA: usize = 0x0A02_CF90;

// Ped, director, camera, and `camFrame` offsets.
const PED_ID: usize = 0x9C;
const DIRECTOR_FRAME: usize = 0x180;
const DIRECTOR_CAMERA: usize = 0x238;
const CAMERA_FRAME: usize = 0x20;
const F_RIGHT: usize = 0x00;
const F_FORWARD: usize = 0x10;
const F_UP: usize = 0x20;
const F_POS: usize = 0x30;
const F_FOV: usize = 0x50;
const F_NEAR: usize = 0x54;

/// `joaat("skel_head")`
const SKEL_HEAD: u32 = 0x34C5_3E77;

// --- Shared Thread-Safe State ----------------------------------------------------------------------

/// Live camera configuration snapshot read on the camera thread.
#[derive(Clone, Copy, Debug)]
pub struct NativeCameraConfig {
    pub native_view4: bool,
    /// When `true` (default), switches GTA VI into its own Native First-Person mode (`mode = 2`
    /// / `camViewModeDirector + 0xD4 = 1`) for distortion-free native hands/cockpit/ADS, with
    /// automatic `skel_head` fallback if a context does not place the native FP camera at the head.
    pub native_game_fp: bool,
    /// When `true` and `bbc_mods.dll` has placed its First Person hooks, yield cleanly instead of
    /// chaining. Defaults to `false` so chaining works seamlessly when BBC First Person is OFF.
    pub yield_to_bbc_mods: bool,
    /// User-facing 16:9 horizontal FOV in degrees (`0.0` = Game Default, or `65.0..=110.0`).
    pub fov: f32,
    pub foot_up: f32,
    pub foot_forward: f32,
    pub veh_up: f32,
    pub veh_forward: f32,
    pub near_clip: f32,
}

impl Default for NativeCameraConfig {
    fn default() -> Self {
        Self {
            native_view4: true,
            native_game_fp: true,
            yield_to_bbc_mods: false,
            fov: 0.0,
            foot_up: 0.06,
            foot_forward: 0.11,
            veh_up: 0.06,
            veh_forward: 0.11,
            near_clip: 0.06,
        }
    }
}

/// Decision for how to handle detected `bbc_mods.dll` First Person hooks at install time.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BbcHookAction {
    /// No `bbc_mods.dll` First Person hooks detected — install normally.
    Install,
    /// `bbc_mods.dll` hooks detected and `yield_to_bbc_mods == false` — chain cleanly on top.
    Chain(&'static str),
    /// `bbc_mods.dll` hooks detected and `yield_to_bbc_mods == true` — yield cleanly.
    Yield(&'static str),
}

/// Pure, host-testable policy for handling `bbc_mods.dll` First Person hooks.
pub fn decide_bbc_hook_action(
    bbc_hook_reason: Option<&'static str>,
    yield_to_bbc_mods: bool,
) -> BbcHookAction {
    match bbc_hook_reason {
        None => BbcHookAction::Install,
        Some(reason) if yield_to_bbc_mods => BbcHookAction::Yield(reason),
        Some(reason) => BbcHookAction::Chain(reason),
    }
}

/// Live Dynamic Driving Camera + aiming snapshot published from VIper's tick thread.
#[derive(Clone, Copy, Debug, Default)]
pub struct NativeDrivingFrame {
    pub active: bool,
    pub is_aiming: bool,
    pub output: DrivingOutput,
}

/// Outcome of installing native Camera View 4 hooks.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum InstallOutcome {
    /// Hooks installed cleanly (`hooks_placed` in `2..=4`, `chained` = true if any site chained).
    Installed { hooks_placed: u32, chained: bool },
    /// Active `bbc_mods.dll` First Person hook detected -> auto-yielded cleanly with zero conflict.
    YieldedToBbc,
    /// Non-Windows host or hooks could not be placed (mod stays safe and inactive).
    Unavailable,
}

static GAME_BASE: AtomicUsize = AtomicUsize::new(0);
static ACTIVE: AtomicBool = AtomicBool::new(false);
static NATIVE_VIEW4_ENABLED: AtomicBool = AtomicBool::new(true);
static NATIVE_GAME_FP_ENABLED: AtomicBool = AtomicBool::new(true);
static WE_SET_NATIVE_FP: AtomicBool = AtomicBool::new(false);
static FP_ON: AtomicBool = AtomicBool::new(false);
static IN_VEHICLE: AtomicBool = AtomicBool::new(false);
static APPLIED_FOV_BITS: AtomicU32 = AtomicU32::new(0);
static YIELDED_TO_BBC: AtomicBool = AtomicBool::new(false);
static BBC_HOOKS_DETECTED: AtomicBool = AtomicBool::new(false);
static INSTALLED_HOOKS: AtomicU32 = AtomicU32::new(0);
static CHAINED_ANY: AtomicBool = AtomicBool::new(false);
/// 0 = none, 1 = manual ON, 2 = manual OFF, 3 = disable native_view4, 4 = sync native_game_fp mode.
static PENDING_TOGGLE: AtomicU8 = AtomicU8::new(0);

static UPDATE_ORIGINAL: AtomicUsize = AtomicUsize::new(0);
static SLOT_GATE_ORIGINAL: AtomicUsize = AtomicUsize::new(0);
static LIST_ORIGINAL: AtomicUsize = AtomicUsize::new(0);

static FRAMES_MOVED: AtomicU32 = AtomicU32::new(0);
static IGNORED_LOGS: AtomicU32 = AtomicU32::new(0);
static KEPT_LOGS: AtomicU32 = AtomicU32::new(0);

static CONFIG: Mutex<NativeCameraConfig> = Mutex::new(NativeCameraConfig {
    native_view4: true,
    native_game_fp: true,
    yield_to_bbc_mods: false,
    fov: 0.0,
    foot_up: 0.06,
    foot_forward: 0.11,
    veh_up: 0.06,
    veh_forward: 0.11,
    near_clip: 0.06,
});

static DRIVING_FRAME: Mutex<NativeDrivingFrame> = Mutex::new(NativeDrivingFrame {
    active: false,
    is_aiming: false,
    output: DrivingOutput {
        yaw_offset_rad: 0.0,
        pitch_offset_rad: 0.0,
        roll_offset_rad: 0.0,
        fov_delta_deg: 0.0,
        local_offset_delta: viper::Vec3::ZERO,
        shift_detected: false,
    },
});

static VIEW4_SM: Mutex<View4StateMachine> = Mutex::new(View4StateMachine::new());

/// Original `director` & active `camera` frame positions moved for aim readers, restored on the
/// next `camManager::Update` entry.
#[derive(Clone, Copy)]
struct SavedFrames {
    director: usize,
    director_pos: [f32; 4],
    camera: usize,
    camera_pos: [f32; 4],
}

static SAVED: Mutex<Option<SavedFrames>> = Mutex::new(None);

/// Public state queries (lock-free).
pub fn is_installed() -> bool {
    ACTIVE.load(Ordering::Acquire) && INSTALLED_HOOKS.load(Ordering::Relaxed) >= 2
}

pub fn is_yielded_to_bbc() -> bool {
    YIELDED_TO_BBC.load(Ordering::Acquire)
}

pub fn is_bbc_hooks_detected() -> bool {
    BBC_HOOKS_DETECTED.load(Ordering::Acquire)
}

/// Cleanly yields to `bbc_mods.dll` at runtime (reverts our chained hooks while leaving
/// `bbc_mods.dll`'s hooks intact).
pub fn yield_to_bbc() {
    uninstall();
    YIELDED_TO_BBC.store(true, Ordering::Release);
}

pub fn is_chained() -> bool {
    CHAINED_ANY.load(Ordering::Acquire)
}

pub fn hooks_placed() -> u32 {
    INSTALLED_HOOKS.load(Ordering::Relaxed)
}

pub fn is_first_person_on() -> bool {
    FP_ON.load(Ordering::Acquire)
}

pub fn is_in_vehicle() -> bool {
    IN_VEHICLE.load(Ordering::Relaxed)
}

pub fn applied_fov() -> f32 {
    f32::from_bits(APPLIED_FOV_BITS.load(Ordering::Relaxed))
}

/// Publishes updated configuration to the native camera hooks.
pub fn update_config(cfg: NativeCameraConfig) {
    let prev_v4 = NATIVE_VIEW4_ENABLED.swap(cfg.native_view4, Ordering::AcqRel);
    let prev_native_fp = NATIVE_GAME_FP_ENABLED.swap(cfg.native_game_fp, Ordering::AcqRel);
    *CONFIG.lock() = cfg;
    if prev_v4 && !cfg.native_view4 {
        PENDING_TOGGLE.store(3, Ordering::Release);
    } else if prev_native_fp != cfg.native_game_fp && FP_ON.load(Ordering::Acquire) {
        PENDING_TOGGLE.store(4, Ordering::Release);
    }
}

/// Publishes the latest Dynamic Driving Camera offsets and aiming flag from VIper's tick thread.
pub fn publish_driving_frame(frame: NativeDrivingFrame) {
    *DRIVING_FRAME.lock() = frame;
}

/// Clears Dynamic Driving Camera offsets back to neutral zero (e.g. on foot, off, or vehicle exit).
pub fn clear_driving_frame(is_aiming: bool) {
    *DRIVING_FRAME.lock() = NativeDrivingFrame {
        active: false,
        is_aiming,
        output: DrivingOutput::default(),
    };
}

/// Requests toggling First Person ON or OFF from an optional hotkey, in-game menu, or bus export.
/// Synchronizes GTA VI's native Camera View 4 selector on the next camera frame.
pub fn request_manual_toggle(enable: bool) {
    PENDING_TOGGLE.store(if enable { 1 } else { 2 }, Ordering::Release);
    // Update optimistic state immediately so menu/bus reflect the change right away.
    FP_ON.store(enable, Ordering::Release);
    if !enable {
        clear_driving_frame(false);
    }
}

// --- Pure Machine-Code Builders (Host-Testable!) ---------------------------------------------------

const ABS_JMP_PREFIX: [u8; 6] = [0xFF, 0x25, 0x00, 0x00, 0x00, 0x00];
const ABS_JMP_LEN: usize = 14;

/// Encodes a 5-byte `E8` (`call rel32`) or `E9` (`jmp rel32`) instruction from `from` to `to`.
pub fn encode_rel32_branch(opcode: u8, from: usize, to: usize) -> Option<[u8; 5]> {
    let next = from.checked_add(5)?;
    let disp = i32::try_from(to as i128 - next as i128).ok()?;
    let mut out = [opcode; 5];
    out[1..5].copy_from_slice(&disp.to_le_bytes());
    Some(out)
}

/// Encodes a 14-byte `jmp qword ptr [rip + 0]; dq target` absolute indirect relay.
pub fn encode_abs_jmp_relay(target: usize) -> [u8; ABS_JMP_LEN] {
    let mut out = [0u8; ABS_JMP_LEN];
    out[..6].copy_from_slice(&ABS_JMP_PREFIX);
    out[6..14].copy_from_slice(&(target as u64).to_le_bytes());
    out
}

/// Result of checking a supporting GTA VI 1.0.2.1 function entry point before hooking.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SigMatch {
    /// Exact stock GTA VI 1.0.2.1 prologue bytes.
    Stock,
    /// Function entry already detoured by another mod (e.g. `intimacy` / `vi_body` on `PropagateFrame`).
    Detoured { kind: &'static str, target: usize },
    /// Neither stock bytes nor a recognized detour opcode.
    Mismatch,
}

/// Classifies a function entry's live bytes at `site_addr` against its expected `stock` prologue.
/// Recognizes standard x86-64 detours (`E9 rel32`, `FF 25 00 00 00 00 <u64>`, `48 B8 <u64> FF E0`)
/// and decodes their target address so callers can validate it is committed executable memory.
pub fn classify_function_prologue(site_addr: usize, live: &[u8], stock: &[u8]) -> SigMatch {
    if live.len() >= stock.len() && &live[..stock.len()] == stock {
        return SigMatch::Stock;
    }
    if live.len() >= 5 && live[0] == 0xE9 {
        let rel = i32::from_le_bytes([live[1], live[2], live[3], live[4]]);
        let target = site_addr.wrapping_add(5).wrapping_add_signed(rel as isize);
        return SigMatch::Detoured {
            kind: "E9 rel32",
            target,
        };
    }
    if live.len() >= ABS_JMP_LEN && live[..6] == ABS_JMP_PREFIX {
        let target = u64::from_le_bytes([
            live[6], live[7], live[8], live[9], live[10], live[11], live[12], live[13],
        ]) as usize;
        return SigMatch::Detoured {
            kind: "FF 25 abs jmp",
            target,
        };
    }
    if live.len() >= 12 && live[0] == 0x48 && live[1] == 0xB8 && live[10] == 0xFF && live[11] == 0xE0
    {
        let target = u64::from_le_bytes([
            live[2], live[3], live[4], live[5], live[6], live[7], live[8], live[9],
        ]) as usize;
        return SigMatch::Detoured {
            kind: "mov rax; jmp rax",
            target,
        };
    }
    SigMatch::Mismatch
}

/// Builds a position-independent 136-byte x86-64 pre-call thunk:
/// - Saves `RFLAGS`, all Win64 volatile GPRs (`rax, rcx, rdx, r8..r11`), and `xmm0..xmm5`.
/// - Calls `before(rcx)` on a 16-byte-aligned stack with 32-byte Win64 shadow space.
/// - Restores every register and flag, and **tail-jumps** to `next_target`.
///
/// Because it tail-jumps without pushing an extra return address, `[rsp]` stays at the caller's
/// exact return address (`CALL_RVA + 5`), keeping chained call-site hooks such as VODKA v0.7.0+'s
/// `first_person_fov::before_publish` 100% intact.
pub fn build_before_call_thunk(before: usize, next_target: usize) -> Vec<u8> {
    let mut c = Vec::with_capacity(144);
    // pushfq; push rax; push rcx; push rdx; push r8; push r9; push r10; push r11 (8 * 8 = 0x40)
    c.extend_from_slice(&[0x9C, 0x50, 0x51, 0x52, 0x41, 0x50, 0x41, 0x51, 0x41, 0x52, 0x41, 0x53]);
    // sub rsp, 0x88 (0x20 shadow + 6*0x10 xmm0..xmm5 + 0x08 alignment -> rsp % 16 == 0)
    c.extend_from_slice(&[0x48, 0x81, 0xEC, 0x88, 0x00, 0x00, 0x00]);
    for x in 0..6u8 {
        // movdqu [rsp + 0x20 + 0x10*x], xmm{x}
        c.extend_from_slice(&[0xF3, 0x0F, 0x7F, 0x44 | (x << 3), 0x24, 0x20 + 0x10 * x]);
    }
    // rcx still holds `frame: *mut u8`.
    // mov rax, before; call rax
    c.extend_from_slice(&[0x48, 0xB8]);
    c.extend_from_slice(&(before as u64).to_le_bytes());
    c.extend_from_slice(&[0xFF, 0xD0]);
    for x in 0..6u8 {
        // movdqu xmm{x}, [rsp + 0x20 + 0x10*x]
        c.extend_from_slice(&[0xF3, 0x0F, 0x6F, 0x44 | (x << 3), 0x24, 0x20 + 0x10 * x]);
    }
    // add rsp, 0x88
    c.extend_from_slice(&[0x48, 0x81, 0xC4, 0x88, 0x00, 0x00, 0x00]);
    // pop r11; pop r10; pop r9; pop r8; pop rdx; pop rcx; pop rax; popfq
    c.extend_from_slice(&[0x41, 0x5B, 0x41, 0x5A, 0x41, 0x59, 0x41, 0x58, 0x5A, 0x59, 0x58, 0x9D]);
    // jmp qword ptr [rip + 0]; dq next_target
    c.extend_from_slice(&encode_abs_jmp_relay(next_target));
    c
}

// --- Windows x64 Runtime Hooks & Safe Chaining Installer -------------------------------------------

#[cfg(all(target_os = "windows", target_arch = "x86_64"))]
mod imp {
    use super::*;
    use alloc::format;
    use core::ffi::c_void;
    use core::sync::atomic::AtomicU64;
    use viper::host::{
        self, MEM_COMMIT, MEM_RELEASE, MEM_RESERVE, PAGE_EXECUTE_READ, PAGE_EXECUTE_READWRITE,
        PAGE_READWRITE,
    };

    const PAGE_LEN: usize = 4096;
    const MEM_COMMIT_STATE: u32 = 0x1000;
    const EXEC_PROTECT_MASK: u32 = 0x10 | 0x20 | 0x40 | 0x80; // EXECUTE | RX | RWX | WCX

    #[repr(C)]
    #[derive(Clone, Copy)]
    struct MemoryBasicInformation {
        base_address: *mut c_void,
        allocation_base: *mut c_void,
        allocation_protect: u32,
        partition_id: u16,
        _pad0: u16,
        region_size: usize,
        state: u32,
        protect: u32,
        mem_type: u32,
        _pad1: u32,
    }

    type VirtualQueryFn =
        unsafe extern "system" fn(*const c_void, *mut MemoryBasicInformation, usize) -> usize;

    static VIRTUAL_QUERY_FN: AtomicUsize = AtomicUsize::new(0);
    static VIRTUAL_QUERY_INIT: AtomicU8 = AtomicU8::new(0);

    fn virtual_query_fn() -> Option<VirtualQueryFn> {
        match VIRTUAL_QUERY_INIT.load(Ordering::Acquire) {
            2 => {
                let p = VIRTUAL_QUERY_FN.load(Ordering::Relaxed);
                return (p != 0).then(|| unsafe { core::mem::transmute(p) });
            }
            3 => return None,
            _ => {}
        }
        let proc_ptr = unsafe {
            host::resolve_proc("kernelbase.dll", "VirtualQuery")
                .or_else(|| host::resolve_proc("kernel32.dll", "VirtualQuery"))
        };
        match proc_ptr {
            Some(p) => {
                VIRTUAL_QUERY_FN.store(p as usize, Ordering::Relaxed);
                VIRTUAL_QUERY_INIT.store(2, Ordering::Release);
                Some(unsafe { core::mem::transmute(p) })
            }
            None => {
                VIRTUAL_QUERY_INIT.store(3, Ordering::Release);
                None
            }
        }
    }

    fn is_committed_exec(addr: usize, len: usize) -> bool {
        if addr < 0x1_0000 {
            return false;
        }
        let Some(end) = addr.checked_add(len) else {
            return false;
        };
        let Some(vq) = virtual_query_fn() else {
            return false;
        };
        let mut mbi = core::mem::MaybeUninit::<MemoryBasicInformation>::zeroed();
        let got = unsafe {
            vq(
                addr as *const c_void,
                mbi.as_mut_ptr(),
                core::mem::size_of::<MemoryBasicInformation>(),
            )
        };
        if got == 0 {
            return false;
        }
        let mbi = unsafe { mbi.assume_init() };
        let region_end = (mbi.base_address as usize).saturating_add(mbi.region_size);
        mbi.state == MEM_COMMIT_STATE
            && (mbi.protect & EXEC_PROTECT_MASK) != 0
            && region_end >= end
    }

    /// Reads `SizeOfImage` from a mapped PE32+ module header so we can identify addresses inside it.
    unsafe fn pe_image_range(module_base: *const u8) -> Option<(usize, usize)> {
        if module_base.is_null() {
            return None;
        }
        if *(module_base as *const u16) != 0x5A4D {
            return None;
        }
        let lfanew = *(module_base.add(0x3C) as *const u32) as usize;
        let nt = module_base.add(lfanew);
        if *(nt as *const u32) != 0x0000_4550 {
            return None;
        }
        if *(nt.add(0x18) as *const u16) != 0x020B {
            return None;
        }
        let size_of_image = *(nt.add(0x18 + 0x38) as *const u32) as usize;
        if size_of_image == 0 {
            return None;
        }
        let start = module_base as usize;
        Some((start, start.saturating_add(size_of_image)))
    }

    fn in_range(addr: usize, range: Option<(usize, usize)>) -> bool {
        range.is_some_and(|(lo, hi)| addr >= lo && addr < hi)
    }

    /// Checks whether `bbc_mods.dll` is loaded AND its First Person hook is actively installed.
    ///
    /// If `bbc_mods.dll` is loaded with `BBC_MOD_FIRST_PERSON=0`, none of the four camera sites
    /// are patched by BBC, so this returns `None` and our mod installs normally.
    unsafe fn detect_bbc_fp_active(base: usize, image_size: usize) -> Option<&'static str> {
        let bbc_mod = host::find_module("bbc_mods.dll")?;
        let bbc_range = pe_image_range(bbc_mod);

        // 1. SLOT_GATE_RVA and LIST_RVA are uniquely hooked by BBC First Person.
        if SLOT_GATE_RVA + SLOT_GATE_BYTES.len() <= image_size {
            let cur = core::slice::from_raw_parts((base + SLOT_GATE_RVA) as *const u8, 8);
            if cur != SLOT_GATE_BYTES && (cur[0] == 0xE9 || cur[0] == 0xFF) {
                return Some("SLOT_GATE_RVA already hooked while bbc_mods.dll is loaded");
            }
        }
        if LIST_RVA + LIST_BYTES.len() <= image_size {
            let cur = core::slice::from_raw_parts((base + LIST_RVA) as *const u8, 8);
            if cur != &LIST_BYTES[..8] && (cur[0] == 0xE9 || cur[0] == 0xFF) {
                return Some("LIST_RVA already hooked while bbc_mods.dll is loaded");
            }
        }

        // 2. Check if UPDATE_RVA's E9 relay jumps directly into `bbc_mods.dll`.
        if UPDATE_RVA + 5 <= image_size {
            let site = base + UPDATE_RVA;
            let cur = core::slice::from_raw_parts(site as *const u8, 5);
            if cur[0] == 0xE9 {
                let rel = i32::from_le_bytes([cur[1], cur[2], cur[3], cur[4]]);
                let relay = (site + 5).wrapping_add_signed(rel as isize);
                if is_committed_exec(relay, ABS_JMP_LEN) {
                    let hdr = core::slice::from_raw_parts(relay as *const u8, ABS_JMP_LEN);
                    if hdr[..6] == ABS_JMP_PREFIX {
                        let dest = u64::from_le_bytes([
                            hdr[6], hdr[7], hdr[8], hdr[9], hdr[10], hdr[11], hdr[12], hdr[13],
                        ]) as usize;
                        if in_range(dest, bbc_range) {
                            return Some("UPDATE_RVA relay targets bbc_mods.dll");
                        }
                    }
                }
            }
        }

        // 3. Check if CALL_RVA's E8 pre-call thunk invokes a callback inside `bbc_mods.dll`.
        if CALL_RVA + 5 <= image_size {
            let site = base + CALL_RVA;
            let cur = core::slice::from_raw_parts(site as *const u8, 5);
            if cur[0] == 0xE8 {
                let rel = i32::from_le_bytes([cur[1], cur[2], cur[3], cur[4]]);
                let thunk = (site + 5).wrapping_add_signed(rel as isize);
                if thunk != base + PROPAGATE_RVA && is_committed_exec(thunk, 96) {
                    let code = core::slice::from_raw_parts(thunk as *const u8, 96);
                    // Look for `48 B8 <u64> FF D0` (`mov rax, callback; call rax`).
                    for i in 0..code.len().saturating_sub(12) {
                        if code[i] == 0x48
                            && code[i + 1] == 0xB8
                            && code[i + 10] == 0xFF
                            && code[i + 11] == 0xD0
                        {
                            let cb = u64::from_le_bytes([
                                code[i + 2],
                                code[i + 3],
                                code[i + 4],
                                code[i + 5],
                                code[i + 6],
                                code[i + 7],
                                code[i + 8],
                                code[i + 9],
                            ]) as usize;
                            if in_range(cb, bbc_range) {
                                return Some("CALL_RVA pre-call thunk targets bbc_mods.dll");
                            }
                        }
                    }
                }
            }
        }

        None
    }

    // --- Single Near Executable Page & Patched-Site Record (for clean hot-reload restore) ----------

    struct NearCodePool {
        base: *mut u8,
        used: usize,
    }

    impl NearCodePool {
        fn alloc(image_base: usize, image_size: usize) -> Result<Self, String> {
            let api = host::api().ok_or_else(|| String::from("host Win32 APIs unavailable"))?;
            const STEP: usize = 64 * 1024;
            const MAX_DIST: usize = 0x7000_0000;
            let start_hi = (image_base.saturating_add(image_size) + STEP - 1) & !(STEP - 1);
            for step in 0..(MAX_DIST / STEP) {
                let hi = start_hi.saturating_add(step * STEP);
                let p = unsafe {
                    (api.virtual_alloc)(
                        hi as *const c_void,
                        PAGE_LEN,
                        MEM_RESERVE | MEM_COMMIT,
                        PAGE_READWRITE,
                    )
                };
                if !p.is_null() {
                    return Ok(Self {
                        base: p.cast(),
                        used: 0,
                    });
                }
                if let Some(lo) = image_base.checked_sub((step + 1) * STEP) {
                    if lo >= 0x1_0000 {
                        let p = unsafe {
                            (api.virtual_alloc)(
                                lo as *const c_void,
                                PAGE_LEN,
                                MEM_RESERVE | MEM_COMMIT,
                                PAGE_READWRITE,
                            )
                        };
                        if !p.is_null() {
                            return Ok(Self {
                                base: p.cast(),
                                used: 0,
                            });
                        }
                    }
                }
            }
            Err(String::from(
                "could not allocate near executable page within 2 GiB of game image",
            ))
        }

        fn emit(&mut self, bytes: &[u8]) -> Result<usize, String> {
            let aligned = (self.used + 15) & !15;
            if aligned + bytes.len() > PAGE_LEN {
                return Err(String::from("near executable code pool exhausted"));
            }
            let dst = unsafe { self.base.add(aligned) };
            unsafe { core::ptr::copy_nonoverlapping(bytes.as_ptr(), dst, bytes.len()) };
            self.used = aligned + bytes.len();
            Ok(dst as usize)
        }

        fn finalize_rx(self) -> Result<(), String> {
            let api = host::api().ok_or_else(|| String::from("host Win32 APIs unavailable"))?;
            let mut old = 0u32;
            let ok = unsafe {
                (api.virtual_protect)(
                    self.base.cast(),
                    PAGE_LEN,
                    PAGE_EXECUTE_READ,
                    &mut old,
                )
            };
            if ok == 0 {
                unsafe { (api.virtual_free)(self.base.cast(), 0, MEM_RELEASE) };
                return Err(String::from("VirtualProtect(RX) on hook page failed"));
            }
            unsafe {
                (api.flush_instruction_cache)(
                    (api.get_current_process)(),
                    self.base.cast(),
                    PAGE_LEN,
                );
            }
            Ok(())
        }
    }

    #[derive(Clone, Copy)]
    struct PatchedSite {
        addr: usize,
        len: usize,
        orig: [u8; 8],
        patched: [u8; 8],
        aligned_atomic: bool,
    }

    static PATCHED_SITES: Mutex<Vec<PatchedSite>> = Mutex::new(Vec::new());

    /// Atomically replaces `len` bytes (`1..=8`) at an 8-byte-aligned code address using a single
    /// `AtomicU64::compare_exchange`, ensuring concurrent game threads never see torn opcodes.
    unsafe fn atomic_patch_aligned(
        addr: usize,
        expected: &[u8],
        replacement: &[u8],
    ) -> Result<PatchedSite, String> {
        let api = host::api().ok_or_else(|| String::from("host Win32 APIs unavailable"))?;
        let len = expected.len();
        if len == 0 || len > 8 || len != replacement.len() || (addr & 7) != 0 {
            return Err(String::from("atomic_patch_aligned: invalid address or length"));
        }
        let slot = AtomicU64::from_ptr(addr as *mut u64);
        let cur_u64 = slot.load(Ordering::Acquire);
        let cur_bytes = cur_u64.to_le_bytes();
        if &cur_bytes[..len] != expected {
            return Err(format!(
                "code bytes at {addr:#x} changed before patch (got {:02x?})",
                &cur_bytes[..len]
            ));
        }
        let mut next_bytes = cur_bytes;
        next_bytes[..len].copy_from_slice(replacement);
        let next_u64 = u64::from_le_bytes(next_bytes);

        let mut old = 0u32;
        if (api.virtual_protect)(addr as *const c_void, 8, PAGE_EXECUTE_READWRITE, &mut old) == 0 {
            return Err(format!("VirtualProtect(RWX) failed at {addr:#x}"));
        }
        let cas = slot.compare_exchange(cur_u64, next_u64, Ordering::AcqRel, Ordering::Acquire);
        let mut unused = 0u32;
        (api.virtual_protect)(addr as *const c_void, 8, old, &mut unused);
        (api.flush_instruction_cache)((api.get_current_process)(), addr as *const c_void, 8);

        if cas.is_err() {
            return Err(format!("concurrent modification while patching {addr:#x}"));
        }
        let mut orig = [0u8; 8];
        orig[..len].copy_from_slice(expected);
        let mut patched = [0u8; 8];
        patched[..len].copy_from_slice(replacement);
        Ok(PatchedSite {
            addr,
            len,
            orig,
            patched,
            aligned_atomic: true,
        })
    }

    struct PreparedPatch {
        addr: usize,
        len: usize,
        expected: [u8; 8],
        replacement: [u8; 8],
        aligned_atomic: bool,
        orig_slot: Option<(&'static AtomicUsize, usize)>,
        chained: bool,
    }

    /// Prepares a 5-byte `E9 rel32` inline detour or chains cleanly onto an existing `E9` or
    /// `FF 25 00 00 00 00 <u64>` detour at `rva` without mutating game code until finalized.
    unsafe fn prepare_detour_or_chain_rva(
        base: usize,
        image_size: usize,
        rva: usize,
        expected_prologue: &[u8],
        displaced_len: usize,
        hook_fn: usize,
        orig_slot: &'static AtomicUsize,
        pool: &mut NearCodePool,
    ) -> Result<PreparedPatch, String> {
        if rva + expected_prologue.len().max(14) > image_size || (rva & 7) != 0 {
            return Err(format!("detour RVA {rva:#x} out of range or unaligned"));
        }
        if !(5..=8).contains(&displaced_len) || displaced_len > expected_prologue.len() {
            return Err(String::from("invalid displaced_len"));
        }
        let target = base + rva;
        let live = core::slice::from_raw_parts(target as *const u8, expected_prologue.len().max(14));

        // Path 1: Stock prologue bytes -> build relay + trampoline.
        if &live[..expected_prologue.len()] == expected_prologue {
            let relay_addr = pool.emit(&encode_abs_jmp_relay(hook_fn))?;
            let mut tramp = Vec::with_capacity(displaced_len + ABS_JMP_LEN);
            tramp.extend_from_slice(&expected_prologue[..displaced_len]);
            tramp.extend_from_slice(&encode_abs_jmp_relay(target + displaced_len));
            let tramp_addr = pool.emit(&tramp)?;

            let e9 = encode_rel32_branch(0xE9, target, relay_addr)
                .ok_or_else(|| format!("relay {relay_addr:#x} out of rel32 range from {target:#x}"))?;
            let mut expected = [0u8; 8];
            expected[..displaced_len].copy_from_slice(&expected_prologue[..displaced_len]);
            let mut replacement = [0x90u8; 8];
            replacement[..5].copy_from_slice(&e9);

            return Ok(PreparedPatch {
                addr: target,
                len: displaced_len,
                expected,
                replacement,
                aligned_atomic: true,
                orig_slot: Some((orig_slot, tramp_addr)),
                chained: false,
            });
        }

        // Path 2: Existing 5-byte `E9 rel32` detour -> chain our relay ahead of `prev_relay`.
        if live[0] == 0xE9 {
            let rel = i32::from_le_bytes([live[1], live[2], live[3], live[4]]);
            let prev_relay = (target + 5).wrapping_add_signed(rel as isize);
            if !is_committed_exec(prev_relay, 1) {
                return Err(format!(
                    "existing E9 detour at {rva:#x} targets non-executable {prev_relay:#x}"
                ));
            }
            let relay_addr = pool.emit(&encode_abs_jmp_relay(hook_fn))?;
            let e9 = encode_rel32_branch(0xE9, target, relay_addr)
                .ok_or_else(|| format!("chained relay {relay_addr:#x} out of rel32 range"))?;
            let mut expected = [0u8; 8];
            expected[..5].copy_from_slice(&live[..5]);
            let mut replacement = [0u8; 8];
            replacement[..5].copy_from_slice(&e9);

            return Ok(PreparedPatch {
                addr: target,
                len: 5,
                expected,
                replacement,
                aligned_atomic: true,
                orig_slot: Some((orig_slot, prev_relay)),
                chained: true,
            });
        }

        // Path 3: Existing 14-byte `FF 25 00 00 00 00 <u64>` detour -> chain target pointer.
        if live[..6] == ABS_JMP_PREFIX {
            let prev_hook = u64::from_le_bytes([
                live[6], live[7], live[8], live[9], live[10], live[11], live[12], live[13],
            ]) as usize;
            if !is_committed_exec(prev_hook, 1) {
                return Err(format!(
                    "existing FF25 detour at {rva:#x} targets non-executable {prev_hook:#x}"
                ));
            }
            let mut expected = [0u8; 8];
            expected.copy_from_slice(&live[6..14]);
            let replacement = (hook_fn as u64).to_le_bytes();

            return Ok(PreparedPatch {
                addr: target + 6,
                len: 8,
                expected,
                replacement,
                aligned_atomic: false,
                orig_slot: Some((orig_slot, prev_hook)),
                chained: true,
            });
        }

        Err(format!(
            "prologue mismatch at {rva:#x}: found {:02x?}",
            &live[..8]
        ))
    }

    /// Prepares a 5-byte `E8 rel32` pre-call hook at `call_rva`, chaining cleanly ahead of any
    /// pre-existing call-site redirect (e.g. VODKA v0.7.0+'s `first_person_fov`).
    unsafe fn prepare_call_site_or_chain_rva(
        base: usize,
        image_size: usize,
        call_rva: usize,
        stock_target_rva: usize,
        before_fn: usize,
        pool: &mut NearCodePool,
    ) -> Result<PreparedPatch, String> {
        if call_rva + 5 > image_size || (call_rva & 7) != 0 {
            return Err(format!("call site RVA {call_rva:#x} out of range or unaligned"));
        }
        let target = base + call_rva;
        let live = core::slice::from_raw_parts(target as *const u8, 5);
        if live[0] != 0xE8 {
            return Err(format!(
                "call site at {call_rva:#x} is not E8 rel32 (got {:02x?})",
                live
            ));
        }
        let disp = i32::from_le_bytes([live[1], live[2], live[3], live[4]]);
        let prev_target = (target + 5).wrapping_add_signed(disp as isize);
        let stock_target = base + stock_target_rva;
        let chained = prev_target != stock_target;
        if chained && !is_committed_exec(prev_target, 1) {
            return Err(format!(
                "call site at {call_rva:#x} targets non-executable {prev_target:#x}"
            ));
        }

        let thunk = build_before_call_thunk(before_fn, prev_target);
        let thunk_addr = pool.emit(&thunk)?;
        let e8 = encode_rel32_branch(0xE8, target, thunk_addr)
            .ok_or_else(|| format!("pre-call thunk {thunk_addr:#x} out of rel32 range"))?;
        let mut expected = [0u8; 8];
        expected[..5].copy_from_slice(live);
        let mut replacement = [0u8; 8];
        replacement[..5].copy_from_slice(&e8);

        Ok(PreparedPatch {
            addr: target,
            len: 5,
            expected,
            replacement,
            aligned_atomic: true,
            orig_slot: None,
            chained,
        })
    }

    unsafe fn apply_prepared(p: &PreparedPatch) -> Result<PatchedSite, String> {
        // Publish original/trampoline slot BEFORE patching code bytes so live callers never see 0.
        if let Some((slot, val)) = p.orig_slot {
            slot.store(val, Ordering::Release);
        }
        if p.aligned_atomic {
            atomic_patch_aligned(p.addr, &p.expected[..p.len], &p.replacement[..p.len])
        } else {
            let api = host::api().ok_or_else(|| String::from("host Win32 APIs unavailable"))?;
            let live = core::slice::from_raw_parts(p.addr as *const u8, p.len);
            if live != &p.expected[..p.len] {
                return Err(format!("bytes at {:#x} changed before patch", p.addr));
            }
            let mut old = 0u32;
            if (api.virtual_protect)(p.addr as *const c_void, p.len, PAGE_EXECUTE_READWRITE, &mut old)
                == 0
            {
                return Err(format!("VirtualProtect(RWX) failed at {:#x}", p.addr));
            }
            core::ptr::copy_nonoverlapping(p.replacement.as_ptr(), p.addr as *mut u8, p.len);
            let mut unused = 0u32;
            (api.virtual_protect)(p.addr as *const c_void, p.len, old, &mut unused);
            (api.flush_instruction_cache)((api.get_current_process)(), p.addr as *const c_void, p.len);
            Ok(PatchedSite {
                addr: p.addr,
                len: p.len,
                orig: p.expected,
                patched: p.replacement,
                aligned_atomic: false,
            })
        }
    }

    // --- Game Camera Thread Helpers & Hook Callbacks -----------------------------------------------

    #[repr(C, align(16))]
    #[derive(Clone, Copy, Default)]
    struct F4([f32; 4]);

    #[inline]
    unsafe fn rd4(at: usize) -> [f32; 4] {
        (at as *const [f32; 4]).read_volatile()
    }

    #[inline]
    unsafe fn wr4(at: usize, v: [f32; 4]) {
        (at as *mut [f32; 4]).write_volatile(v);
    }

    #[inline]
    unsafe fn move_pos(at: usize, to: [f32; 3]) {
        let p = rd4(at);
        wr4(at, encode_moved_pos(p, to));
    }

    #[inline]
    unsafe fn try_get_ctl(base: usize) -> usize {
        let f: unsafe extern "system" fn() -> usize = core::mem::transmute(base + TRY_CTL_RVA);
        f()
    }

    #[inline]
    unsafe fn write_selector_slot4(ctl: usize, select_slot4: bool) {
        if ctl == 0 {
            return;
        }
        if select_slot4 {
            ((ctl + CTL_VIEW) as *mut u32).write_volatile(3);
            ((ctl + CTL_SLOT4) as *mut u8).write_volatile(1);
        } else {
            ((ctl + CTL_SLOT4) as *mut u8).write_volatile(0);
            ((ctl + CTL_VIEW) as *mut u32).write_volatile(0);
        }
    }

    #[inline]
    unsafe fn write_native_fp_mode(ctl: usize, enable: bool) {
        if ctl == 0 {
            return;
        }
        if enable {
            ((ctl + CTL_FP_TOGGLE) as *mut u8).write_volatile(1);
            let cur = ((ctl + CTL_MODE) as *const u32).read_volatile();
            if cur != MODE_FIRST {
                ((ctl + CTL_PREV_MODE) as *mut u32).write_volatile(cur);
                ((ctl + CTL_TARGET_MODE) as *mut u32).write_volatile(MODE_FIRST);
                ((ctl + CTL_MODE) as *mut u32).write_volatile(MODE_FIRST);
            }
            WE_SET_NATIVE_FP.store(true, Ordering::Release);
        } else if WE_SET_NATIVE_FP.swap(false, Ordering::AcqRel)
            || ((ctl + CTL_MODE) as *const u32).read_volatile() == MODE_FIRST
        {
            ((ctl + CTL_FP_TOGGLE) as *mut u8).write_volatile(0);
            ((ctl + CTL_TARGET_MODE) as *mut u32).write_volatile(MODE_THIRD);
            ((ctl + CTL_MODE) as *mut u32).write_volatile(MODE_THIRD);
            ((ctl + CTL_PREV_MODE) as *mut u32).write_volatile(MODE_FIRST);
        }
    }

    unsafe fn restore_saved_frames() {
        let Some(s) = SAVED.lock().take() else {
            return;
        };
        let base = GAME_BASE.load(Ordering::Relaxed);
        if base == 0 {
            return;
        }
        let director = ((base + GAMEPLAY_DIRECTOR_RVA) as *const usize).read_volatile();
        if director != s.director {
            return;
        }
        wr4(director + DIRECTOR_FRAME + F_POS, s.director_pos);
        let camera = ((director + DIRECTOR_CAMERA) as *const usize).read_volatile();
        if camera != 0 && camera == s.camera {
            wr4(camera + CAMERA_FRAME + F_POS, s.camera_pos);
        }
    }

    unsafe fn handle_pending_toggle(
        base: usize,
        pending: u8,
        cfg: &NativeCameraConfig,
        now_ms: u64,
    ) {
        let ctl = try_get_ctl(base);
        match pending {
            1 => {
                VIEW4_SM.lock().set_manual_toggle(true, now_ms);
                FP_ON.store(true, Ordering::Release);
                if cfg.native_view4 {
                    write_selector_slot4(ctl, true);
                }
                if cfg.native_game_fp {
                    write_native_fp_mode(ctl, true);
                }
            }
            2 => {
                VIEW4_SM.lock().set_manual_toggle(false, now_ms);
                FP_ON.store(false, Ordering::Release);
                if WE_SET_NATIVE_FP.load(Ordering::Acquire) {
                    write_native_fp_mode(ctl, false);
                }
                if cfg.native_view4 {
                    write_selector_slot4(ctl, false);
                }
            }
            3 => {
                let reset_sel = VIEW4_SM.lock().disable_native_view4();
                FP_ON.store(false, Ordering::Release);
                if WE_SET_NATIVE_FP.load(Ordering::Acquire) {
                    write_native_fp_mode(ctl, false);
                }
                if reset_sel {
                    write_selector_slot4(ctl, false);
                }
            }
            4 => {
                // Live switch between Native GTA VI FP mode and Head-Bone mode while FP is ON.
                if FP_ON.load(Ordering::Acquire) {
                    write_native_fp_mode(ctl, cfg.native_game_fp);
                    if !cfg.native_game_fp && cfg.native_view4 {
                        write_selector_slot4(ctl, true);
                    }
                }
            }
            _ => {}
        }
    }

    unsafe fn camera_selector_step(base: usize, cfg: &NativeCameraConfig, now_ms: u64) {
        let ctl = try_get_ctl(base);
        if ctl == 0 {
            VIEW4_SM.lock().reset_seen();
            return;
        }
        let snap = SelectorSnapshot {
            press_time: ((ctl + CTL_PRESS_TIME) as *const u32).read_volatile(),
            view: ((ctl + CTL_VIEW) as *const u32).read_volatile(),
            mode: ((ctl + CTL_MODE) as *const u32).read_volatile(),
            slot4: ((ctl + CTL_SLOT4) as *const u8).read_volatile() == 1,
            now_ms,
        };
        let (action, now_on) = {
            let mut sm = VIEW4_SM.lock();
            let a = sm.step_selector(snap, cfg.native_view4, cfg.native_game_fp);
            (a, sm.is_on())
        };
        FP_ON.store(now_on, Ordering::Release);

        match action {
            SelectorAction::EnteredView4 { from_view } => {
                if cfg.native_game_fp {
                    write_native_fp_mode(ctl, true);
                }
                viper::log!(
                    "camera selector: View 4 = FIRST PERSON (from View {}, native_game_fp={})",
                    from_view + 1,
                    cfg.native_game_fp
                );
            }
            SelectorAction::LeaveToView1 => {
                if cfg.native_game_fp || WE_SET_NATIVE_FP.load(Ordering::Acquire) {
                    write_native_fp_mode(ctl, false);
                }
                write_selector_slot4(ctl, false);
                viper::log!("camera selector: FIRST PERSON -> View 1");
            }
            SelectorAction::ReassertNativeFp => {
                write_native_fp_mode(ctl, true);
                if KEPT_LOGS.fetch_add(1, Ordering::Relaxed) < 16 {
                    viper::log!(
                        "game dropped Native FP without camera press: re-asserted Native FP (mode=2)"
                    );
                }
            }
            SelectorAction::KeepSlot4 { reselect } => {
                write_selector_slot4(ctl, true);
                if reselect {
                    if KEPT_LOGS.fetch_add(1, Ordering::Relaxed) < 16 {
                        viper::log!(
                            "game left View 4 without camera press (aim/vehicle): first person kept, View 4 restored"
                        );
                    }
                } else if IGNORED_LOGS.fetch_add(1, Ordering::Relaxed) < 16 {
                    viper::log!("camera press inside 500ms settle window ignored (View 4 kept)");
                }
            }
            SelectorAction::IgnoredPress => {
                if IGNORED_LOGS.fetch_add(1, Ordering::Relaxed) < 16 {
                    viper::log!("camera press while selector still on View 4 ignored");
                }
            }
            SelectorAction::None => {}
        }
    }

    unsafe fn apply_first_person(base: usize, frame: usize, cfg: &NativeCameraConfig) {
        let ped = ((base + PLAYER_PED_RVA) as *const usize).read_volatile();
        let director = ((base + GAMEPLAY_DIRECTOR_RVA) as *const usize).read_volatile();
        if ped == 0 || director == 0 {
            return;
        }

        // Only move the frame when the rendered frame IS the gameplay director's view
        // (automatically yields for cutscenes, scripted cameras, cinematics, and switches).
        let shown = decode_sector_pos(rd4(frame + F_POS));
        let gameplay = decode_sector_pos(rd4(director + DIRECTOR_FRAME + F_POS));
        if !finite3(shown) || dist2(shown, gameplay) > 0.01 * 0.01 {
            let ctl = try_get_ctl(base);
            let slot4_now = ctl != 0 && ((ctl + CTL_SLOT4) as *const u8).read_volatile() == 1;
            let trigger_fallback = VIEW4_SM
                .lock()
                .on_gameplay_view_hidden(slot4_now, cfg.native_view4);
            if trigger_fallback {
                write_selector_slot4(ctl, false);
                viper::log!(
                    "View 4 underlying camera is non-gameplay: staying in First Person on View 1 underneath"
                );
            }
            return;
        }
        VIEW4_SM.lock().on_gameplay_view_shown();

        // Query exact `skel_head` world position from the player ped.
        let bone_pos: unsafe extern "system" fn(usize, u32, *mut F4) -> u8 =
            core::mem::transmute(base + BONE_POS_RVA);
        let mut head_f4 = F4::default();
        if bone_pos(ped, SKEL_HEAD, &mut head_f4) != 1 {
            return;
        }
        let head = [head_f4.0[0], head_f4.0[1], head_f4.0[2]];
        if !finite3(head) || dist2(head, shown) > 30.0 * 30.0 {
            return;
        }

        let ped_id = ((ped + PED_ID) as *const u32).read_volatile();
        let vehicle_of: unsafe extern "system" fn(u32) -> usize =
            core::mem::transmute(base + PED_VEHICLE_RVA);
        let in_vehicle = vehicle_of(ped_id) != 0;
        IN_VEHICLE.store(in_vehicle, Ordering::Relaxed);

        let (fwd_m, up_m) = if in_vehicle {
            (cfg.veh_forward, cfg.veh_up)
        } else {
            (cfg.foot_forward, cfg.foot_up)
        };

        let drv = *DRIVING_FRAME.lock();
        let active_dyn = if in_vehicle && drv.active {
            drv.output
        } else {
            DrivingOutput::default()
        };

        let r = rd4(frame + F_RIGHT);
        let f = rd4(frame + F_FORWARD);
        let u = rd4(frame + F_UP);

        // Apply Dynamic Driving Camera angular feel directly to the rendered frame basis.
        let (nr, nf, nu) = apply_driving_basis(r, f, u, active_dyn);

        // When Native GTA VI First-Person mode is ON and the game's own native first-person
        // camera is already positioned at the player's eyes, preserve GTA VI's native eye
        // placement, near clip, hands/weapons, cockpit, and aim-reader frames completely!
        let native_fp_drawing = cfg.native_game_fp && dist2(head, shown) < 0.45 * 0.45;

        if native_fp_drawing {
            if in_vehicle && drv.active {
                wr4(frame + F_RIGHT, nr);
                wr4(frame + F_FORWARD, nf);
                wr4(frame + F_UP, nu);
                if let Some(shifted) = compute_eye_position(
                    shown,
                    nr,
                    nf,
                    nu,
                    0.0,
                    0.0,
                    active_dyn.local_offset_delta,
                ) {
                    move_pos(frame + F_POS, shifted);
                }
            }
        } else {
            let Some(eye) = compute_eye_position(
                head,
                nr,
                nf,
                nu,
                fwd_m,
                up_m,
                active_dyn.local_offset_delta,
            ) else {
                return;
            };

            if in_vehicle && drv.active {
                wr4(frame + F_RIGHT, nr);
                wr4(frame + F_FORWARD, nf);
                wr4(frame + F_UP, nu);
            }
            move_pos(frame + F_POS, eye);
            ((frame + F_NEAR) as *mut f32).write_volatile(cfg.near_clip);

            // Move the two aim-reader frames (`director + 0x180`, `active_camera + 0x20`) to the
            // eyes so weapon aiming/shooting originates from first person; `on_update` puts both
            // back on the next `camManager::Update` entry before camera physics runs.
            let camera = ((director + DIRECTOR_CAMERA) as *const usize).read_volatile();
            let mut saved = SAVED.lock();
            if saved.is_none() {
                let director_pos = rd4(director + DIRECTOR_FRAME + F_POS);
                let camera_pos = if camera != 0 {
                    rd4(camera + CAMERA_FRAME + F_POS)
                } else {
                    [0.0; 4]
                };
                *saved = Some(SavedFrames {
                    director,
                    director_pos,
                    camera,
                    camera_pos,
                });
            }
            move_pos(director + DIRECTOR_FRAME + F_POS, eye);
            if camera != 0 {
                move_pos(camera + CAMERA_FRAME + F_POS, eye);
            }
            drop(saved);
        }

        // Apply distortion-free vertical FOV (converted from user-facing 16:9 horizontal FOV)
        // and keep `finalRenderedCamFrame.m_Fov` in sync.
        let game_fov = ((frame + F_FOV) as *const f32).read_volatile();
        let effective_fov =
            match compute_target_fov(game_fov, cfg.fov, active_dyn.fov_delta_deg, drv.is_aiming) {
                Some(target_fov) => {
                    ((frame + F_FOV) as *mut f32).write_volatile(target_fov);
                    ((base + FINAL_RENDERED_CAM_FOV_RVA) as *mut f32).write_volatile(target_fov);
                    target_fov
                }
                None => game_fov,
            };
        APPLIED_FOV_BITS.store(effective_fov.to_bits(), Ordering::Relaxed);

        if FRAMES_MOVED.fetch_add(1, Ordering::Relaxed) == 0 {
            viper::log!(
                "native View 4 first frame active (native_fp_drawing={}, in_vehicle={}, vfov={:.1}°, near={:.2}m)",
                native_fp_drawing,
                in_vehicle,
                effective_fov,
                cfg.near_clip
            );
        }
    }

    unsafe extern "system" fn on_update(pre_pass: usize, a2: usize, a3: usize, a4: usize) {
        restore_saved_frames();
        let tramp = UPDATE_ORIGINAL.load(Ordering::Acquire);
        if tramp != 0 {
            let update: unsafe extern "system" fn(usize, usize, usize, usize) =
                core::mem::transmute(tramp);
            update(pre_pass, a2, a3, a4);
        }
    }

    unsafe extern "system" fn on_before_propagate(frame: *mut u8) {
        if !ACTIVE.load(Ordering::Acquire) || frame.is_null() {
            return;
        }
        let base = GAME_BASE.load(Ordering::Relaxed);
        if base == 0 {
            return;
        }
        let cfg = *CONFIG.lock();
        let pending = PENDING_TOGGLE.swap(0, Ordering::AcqRel);
        let now_ms = viper_rt::sys::now_ms();
        if pending != 0 {
            handle_pending_toggle(base, pending, &cfg, now_ms);
        }
        camera_selector_step(base, &cfg, now_ms);
        if FP_ON.load(Ordering::Relaxed) {
            apply_first_person(base, frame as usize, &cfg);
        }
    }

    unsafe extern "system" fn on_slot_gate(ctl: usize, a2: usize, a3: usize, a4: usize) -> u8 {
        let tramp = SLOT_GATE_ORIGINAL.load(Ordering::Acquire);
        let own = if tramp != 0 {
            let gate: unsafe extern "system" fn(usize, usize, usize, usize) -> u8 =
                core::mem::transmute(tramp);
            gate(ctl, a2, a3, a4)
        } else {
            0
        };
        if own != 0
            || ctl == 0
            || !ACTIVE.load(Ordering::Acquire)
            || !NATIVE_VIEW4_ENABLED.load(Ordering::Relaxed)
        {
            return own;
        }
        1
    }

    unsafe extern "system" fn on_list(ctl: usize, a2: usize, a3: usize, a4: usize) -> usize {
        let tramp = LIST_ORIGINAL.load(Ordering::Acquire);
        let r = if tramp != 0 {
            let build: unsafe extern "system" fn(usize, usize, usize, usize) -> usize =
                core::mem::transmute(tramp);
            build(ctl, a2, a3, a4)
        } else {
            0
        };
        if ctl == 0
            || !ACTIVE.load(Ordering::Acquire)
            || !NATIVE_VIEW4_ENABLED.load(Ordering::Relaxed)
        {
            return r;
        }
        let count = ((ctl + CTL_LIST_COUNT) as *const u32).read_volatile() as usize;
        if !(1..=4).contains(&count) {
            return r;
        }
        let list_ptr = (ctl + CTL_LIST) as *mut u32;
        let mut raw = [0u32; 4];
        for i in 0..count {
            raw[i] = list_ptr.add(i).read_volatile();
        }
        let sel_ptr = (ctl + CTL_LIST_SELECTED) as *mut u32;
        let sel = sel_ptr.read_volatile() as usize;
        let slot4 = ((ctl + CTL_SLOT4) as *const u8).read_volatile() == 1;
        let fp_on = FP_ON.load(Ordering::Relaxed);

        if let Some((reordered, new_len, new_sel)) =
            reorder_selector_list(&raw[..count], sel, slot4, fp_on)
        {
            for i in 0..new_len {
                list_ptr.add(i).write_volatile(reordered[i]);
            }
            ((ctl + CTL_LIST_COUNT) as *mut u32).write_volatile(new_len as u32);
            sel_ptr.write_volatile(new_sel as u32);
        }
        r
    }

    /// Verifies GTA VI 1.0.2.1 signatures, checks for `bbc_mods.dll` First Person hooks,
    /// and installs (or safely chains) all 4 native Camera View 4 hooks.
    pub fn install(cfg: NativeCameraConfig) -> Result<InstallOutcome, String> {
        update_config(cfg);
        if is_installed() {
            return Ok(InstallOutcome::Installed {
                hooks_placed: hooks_placed(),
                chained: is_chained(),
            });
        }
        let base = viper::hooks::game_base();
        let image_size = viper::hooks::game_size();
        if base == 0 || image_size == 0 {
            return Ok(InstallOutcome::Unavailable);
        }

        // 1. Check whether `bbc_mods.dll` has placed its First Person hooks.
        //    `bbc_mods.dll` always places all 4 hooks at startup even when its First Person
        //    setting is OFF (pass-through). Chain cleanly by default; only yield if explicitly
        //    requested via `yield_to_bbc_mods = true`.
        let bbc_reason = unsafe { detect_bbc_fp_active(base, image_size) };
        BBC_HOOKS_DETECTED.store(bbc_reason.is_some(), Ordering::Release);
        match decide_bbc_hook_action(bbc_reason, cfg.yield_to_bbc_mods) {
            BbcHookAction::Yield(reason) => {
                YIELDED_TO_BBC.store(true, Ordering::Release);
                ACTIVE.store(false, Ordering::Release);
                viper::log!(
                    "First Person Camera: bbc_mods.dll First Person hooks detected ({reason}) and yield_to_bbc_mods=true — yielding cleanly"
                );
                return Ok(InstallOutcome::YieldedToBbc);
            }
            BbcHookAction::Chain(reason) => {
                YIELDED_TO_BBC.store(false, Ordering::Release);
                viper::log!(
                    "First Person Camera: bbc_mods.dll First Person hooks detected ({reason}) — chaining cleanly (keep BBC Mod Settings > First Person OFF, or set yield_to_bbc_mods=true to yield)"
                );
            }
            BbcHookAction::Install => {
                YIELDED_TO_BBC.store(false, Ordering::Release);
            }
        }

        // 2. Verify GTA VI 1.0.2.1 build signatures before touching memory.
        //    Mid-function sites are never detoured and must match exact stock bytes.
        let strict_mid_checks: [(&str, usize, &[u8]); 3] = [
            ("camera press stamp", PRESS_STORE_RVA, &PRESS_STORE_BYTES),
            ("view cycle", CYCLE_RVA, &CYCLE_BYTES),
            ("lea PropagateFrame", CALL_RVA - 8, &CALL_LEA_BYTES),
        ];
        for (name, rva, want) in strict_mid_checks {
            if rva + want.len() > image_size {
                return Err(format!("{name} RVA {rva:#x} outside image"));
            }
            let got = unsafe { core::slice::from_raw_parts((base + rva) as *const u8, want.len()) };
            if got != want {
                return Err(format!(
                    "{name} signature mismatch at {rva:#x} (unsupported GTA VI build?)"
                ));
            }
        }

        //    Supporting function entry points may already be detoured by other mods
        //    (e.g. `bbc_mods.dll` / `vi_body.dll` detouring `PropagateFrame` at 0x00F5_1CB0).
        //    Accept either exact stock bytes or a valid executable detour.
        let entry_checks: [(&str, usize, &[u8]); 6] = [
            ("TryGetViewModeController", TRY_CTL_RVA, &TRY_CTL_BYTES),
            ("PropagateFrame", PROPAGATE_RVA, &PROPAGATE_BYTES),
            ("GetEntityBoneWorldPos", BONE_POS_RVA, &BONE_POS_BYTES),
            ("GetVehiclePedIsIn", PED_VEHICLE_RVA, &PED_VEHICLE_BYTES),
            ("FindPlayerPed", PLAYER_PED_FN_RVA, &PLAYER_PED_FN_BYTES),
            (
                "camGameplayDirector getter",
                GAMEPLAY_DIRECTOR_GETTER_RVA,
                &GAMEPLAY_DIRECTOR_GETTER_BYTES,
            ),
        ];
        for (name, rva, want) in entry_checks {
            let probe_len = want.len().max(ABS_JMP_LEN);
            if rva + probe_len > image_size {
                return Err(format!("{name} RVA {rva:#x} outside image"));
            }
            let site = base + rva;
            let got = unsafe { core::slice::from_raw_parts(site as *const u8, probe_len) };
            match classify_function_prologue(site, got, want) {
                SigMatch::Stock => {}
                SigMatch::Detoured { kind, target } => {
                    if !is_committed_exec(target, 1) {
                        return Err(format!(
                            "{name} at {rva:#x} detoured ({kind}) to non-executable {target:#x}"
                        ));
                    }
                    viper::log!(
                        "First Person Camera: {name} at {rva:#x} already detoured ({kind} -> {target:#x}) — accepting"
                    );
                }
                SigMatch::Mismatch => {
                    return Err(format!(
                        "{name} signature mismatch at {rva:#x} (got {:02x?}; unsupported GTA VI build?)",
                        &got[..8]
                    ));
                }
            }
        }
        let player_global = base + PLAYER_PED_FN_RVA + 11 + 0x0A6A_6AFD;
        let director_global = base + GAMEPLAY_DIRECTOR_GETTER_RVA + 7 + 0x0498_B0D1;
        if player_global != base + PLAYER_PED_RVA || director_global != base + GAMEPLAY_DIRECTOR_RVA
        {
            return Err(String::from("verified global RVA sanity check failed"));
        }

        // 3. Allocate a single near page, emit all relays/trampolines/thunk, and flip it to RX.
        let mut pool = NearCodePool::alloc(base, image_size)?;
        let p_update = unsafe {
            prepare_detour_or_chain_rva(
                base,
                image_size,
                UPDATE_RVA,
                &UPDATE_BYTES,
                UPDATE_MOVED,
                on_update as *const () as usize,
                &UPDATE_ORIGINAL,
                &mut pool,
            )?
        };
        let p_call = unsafe {
            prepare_call_site_or_chain_rva(
                base,
                image_size,
                CALL_RVA,
                PROPAGATE_RVA,
                on_before_propagate as *const () as usize,
                &mut pool,
            )?
        };
        let p_slot = unsafe {
            prepare_detour_or_chain_rva(
                base,
                image_size,
                SLOT_GATE_RVA,
                &SLOT_GATE_BYTES,
                SLOT_GATE_MOVED,
                on_slot_gate as *const () as usize,
                &SLOT_GATE_ORIGINAL,
                &mut pool,
            )
            .ok()
        };
        let p_list = unsafe {
            prepare_detour_or_chain_rva(
                base,
                image_size,
                LIST_RVA,
                &LIST_BYTES,
                LIST_MOVED,
                on_list as *const () as usize,
                &LIST_ORIGINAL,
                &mut pool,
            )
            .ok()
        };
        pool.finalize_rx()?;

        // 4. Publish base & active state, then atomically patch sites in strict safety order
        //    (UPDATE restore hook MUST be live before CALL_RVA moves any frames!).
        GAME_BASE.store(base, Ordering::Release);
        ACTIVE.store(true, Ordering::Release);

        let mut sites = PATCHED_SITES.lock();
        sites.clear();
        let mut placed = 0u32;
        let mut chained = false;

        let s_update = unsafe { apply_prepared(&p_update)? };
        sites.push(s_update);
        placed += 1;
        chained |= p_update.chained;

        let s_call = unsafe { apply_prepared(&p_call)? };
        sites.push(s_call);
        placed += 1;
        chained |= p_call.chained;

        if let Some(ref ps) = p_slot {
            if let Ok(s) = unsafe { apply_prepared(ps) } {
                sites.push(s);
                placed += 1;
                chained |= ps.chained;
            }
        }
        if let Some(ref pl) = p_list {
            if let Ok(s) = unsafe { apply_prepared(pl) } {
                sites.push(s);
                placed += 1;
                chained |= pl.chained;
            }
        }
        drop(sites);

        INSTALLED_HOOKS.store(placed, Ordering::Release);
        CHAINED_ANY.store(chained, Ordering::Release);

        Ok(InstallOutcome::Installed {
            hooks_placed: placed,
            chained,
        })
    }

    /// Cleanly disables First Person, restores any moved aim frames & selector View 1, and
    /// reverts patched game bytes if no subsequent mod chained on top (for hot reload).
    pub fn uninstall() {
        let was_on = FP_ON.swap(false, Ordering::AcqRel);
        let was_active = ACTIVE.swap(false, Ordering::AcqRel);
        NATIVE_VIEW4_ENABLED.store(false, Ordering::Release);
        PENDING_TOGGLE.store(0, Ordering::Release);
        clear_driving_frame(false);

        let base = GAME_BASE.load(Ordering::Acquire);
        if was_active && base != 0 {
            unsafe {
                restore_saved_frames();
                let ctl = try_get_ctl(base);
                if WE_SET_NATIVE_FP.load(Ordering::Acquire) {
                    write_native_fp_mode(ctl, false);
                }
                if was_on {
                    write_selector_slot4(ctl, false);
                }
            }
        }
        VIEW4_SM.lock().disable_native_view4();

        // Revert patched sites in reverse order (LIST -> SLOT_GATE -> CALL -> UPDATE) ONLY when
        // the live bytes still match our exact patch (leaving any downstream chain intact).
        let sites: Vec<PatchedSite> = {
            let mut guard = PATCHED_SITES.lock();
            core::mem::take(&mut *guard)
        };
        if let Some(api) = host::api() {
            for site in sites.into_iter().rev() {
                unsafe {
                    if site.aligned_atomic {
                        let _ = atomic_patch_aligned(
                            site.addr,
                            &site.patched[..site.len],
                            &site.orig[..site.len],
                        );
                    } else {
                        let live = core::slice::from_raw_parts(site.addr as *const u8, site.len);
                        if live == &site.patched[..site.len] {
                            let mut old = 0u32;
                            if (api.virtual_protect)(
                                site.addr as *const c_void,
                                site.len,
                                PAGE_EXECUTE_READWRITE,
                                &mut old,
                            ) != 0
                            {
                                core::ptr::copy_nonoverlapping(
                                    site.orig.as_ptr(),
                                    site.addr as *mut u8,
                                    site.len,
                                );
                                let mut unused = 0u32;
                                (api.virtual_protect)(
                                    site.addr as *const c_void,
                                    site.len,
                                    old,
                                    &mut unused,
                                );
                                (api.flush_instruction_cache)(
                                    (api.get_current_process)(),
                                    site.addr as *const c_void,
                                    site.len,
                                );
                            }
                        }
                    }
                }
            }
        }
        INSTALLED_HOOKS.store(0, Ordering::Release);
    }
}

// --- Non-Windows Host Stubs (for `cargo test` on macOS/Linux) --------------------------------------

#[cfg(not(all(target_os = "windows", target_arch = "x86_64")))]
mod imp {
    use super::*;

    pub fn install(cfg: NativeCameraConfig) -> Result<InstallOutcome, String> {
        update_config(cfg);
        Ok(InstallOutcome::Unavailable)
    }

    pub fn uninstall() {
        ACTIVE.store(false, Ordering::Release);
        FP_ON.store(false, Ordering::Release);
        VIEW4_SM.lock().disable_native_view4();
    }
}

pub use imp::{install, uninstall};

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rel32_branch_encodes_positive_and_negative_offsets() {
        let fwd = encode_rel32_branch(0xE8, 0x1400_0000, 0x1400_0105).unwrap();
        assert_eq!(fwd[0], 0xE8);
        assert_eq!(i32::from_le_bytes([fwd[1], fwd[2], fwd[3], fwd[4]]), 0x100);

        let back = encode_rel32_branch(0xE9, 0x1400_0100, 0x1400_0005).unwrap();
        assert_eq!(back[0], 0xE9);
        assert_eq!(i32::from_le_bytes([back[1], back[2], back[3], back[4]]), -0x100);

        // Out of +/-2 GiB range returns None.
        assert!(encode_rel32_branch(0xE9, 0x1_4000_0000, 0x3_0000_0000).is_none());
    }

    #[test]
    fn before_call_thunk_preserves_abi_and_tail_jumps_to_next_target() {
        let before = 0x0000_7FF6_1234_5678usize;
        let next = 0x0000_0001_40F5_1CB0usize;
        let thunk = build_before_call_thunk(before, next);
        assert_eq!(thunk.len(), 136);
        // Starts with pushfq; push rax..r11; sub rsp, 0x88
        assert_eq!(&thunk[..12], &[0x9C, 0x50, 0x51, 0x52, 0x41, 0x50, 0x41, 0x51, 0x41, 0x52, 0x41, 0x53]);
        assert_eq!(&thunk[12..19], &[0x48, 0x81, 0xEC, 0x88, 0x00, 0x00, 0x00]);
        // Contains `mov rax, before; call rax` right after 6 xmm saves (19 + 36 = 55)
        assert_eq!(&thunk[55..57], &[0x48, 0xB8]);
        assert_eq!(
            u64::from_le_bytes(thunk[57..65].try_into().unwrap()) as usize,
            before
        );
        assert_eq!(&thunk[65..67], &[0xFF, 0xD0]);
        // Ends with `jmp qword ptr [rip+0]; dq next`
        assert_eq!(&thunk[122..128], &ABS_JMP_PREFIX);
        assert_eq!(
            u64::from_le_bytes(thunk[128..136].try_into().unwrap()) as usize,
            next
        );
    }

    #[test]
    fn all_four_hook_rvas_are_eight_byte_aligned() {
        assert_eq!(UPDATE_RVA & 7, 0);
        assert_eq!(CALL_RVA & 7, 0);
        assert_eq!(SLOT_GATE_RVA & 7, 0);
        assert_eq!(LIST_RVA & 7, 0);
    }

    #[test]
    fn bbc_hook_policy_chains_by_default_and_yields_when_requested() {
        let reason = "SLOT_GATE_RVA already hooked while bbc_mods.dll is loaded";
        assert_eq!(decide_bbc_hook_action(None, false), BbcHookAction::Install);
        assert_eq!(decide_bbc_hook_action(None, true), BbcHookAction::Install);
        assert_eq!(
            decide_bbc_hook_action(Some(reason), false),
            BbcHookAction::Chain(reason)
        );
        assert_eq!(
            decide_bbc_hook_action(Some(reason), true),
            BbcHookAction::Yield(reason)
        );
        assert!(!NativeCameraConfig::default().yield_to_bbc_mods);
    }

    #[test]
    fn classify_prologue_accepts_stock_and_bbc_or_vibody_detours() {
        let site = 0x7FFC_762E_1CB0usize; // base 0x7FFC_7539_0000 + PROPAGATE_RVA

        // 1. Exact stock PropagateFrame bytes.
        let mut stock_buf = [0x90u8; 16];
        stock_buf[..PROPAGATE_BYTES.len()].copy_from_slice(&PROPAGATE_BYTES);
        assert_eq!(
            classify_function_prologue(site, &stock_buf, &PROPAGATE_BYTES),
            SigMatch::Stock
        );

        // 2. `bbc_mods.dll` / `vi_body.dll` 5-byte E9 rel32 detour + 4 NOPs (exact displaced len = 9).
        let relay = 0x7FFC_752A_0040usize;
        let e9 = encode_rel32_branch(0xE9, site, relay).unwrap();
        let mut detoured_e9 = [0x90u8; 16];
        detoured_e9[..5].copy_from_slice(&e9);
        assert_eq!(
            classify_function_prologue(site, &detoured_e9, &PROPAGATE_BYTES),
            SigMatch::Detoured {
                kind: "E9 rel32",
                target: relay
            }
        );

        // 3. 14-byte FF 25 absolute indirect jump detour.
        let abs_target = 0x0000_7FFD_1234_5678usize;
        let detoured_ff25 = encode_abs_jmp_relay(abs_target);
        assert_eq!(
            classify_function_prologue(site, &detoured_ff25, &PROPAGATE_BYTES),
            SigMatch::Detoured {
                kind: "FF 25 abs jmp",
                target: abs_target
            }
        );

        // 4. 12-byte `mov rax, target; jmp rax` detour.
        let mut detoured_rax = [0u8; 14];
        detoured_rax[0] = 0x48;
        detoured_rax[1] = 0xB8;
        detoured_rax[2..10].copy_from_slice(&(abs_target as u64).to_le_bytes());
        detoured_rax[10] = 0xFF;
        detoured_rax[11] = 0xE0;
        assert_eq!(
            classify_function_prologue(site, &detoured_rax, &PROPAGATE_BYTES),
            SigMatch::Detoured {
                kind: "mov rax; jmp rax",
                target: abs_target
            }
        );

        // 5. Unrecognized / wrong build bytes must still reject as Mismatch.
        let bogus = [0xCCu8; 16];
        assert_eq!(
            classify_function_prologue(site, &bogus, &PROPAGATE_BYTES),
            SigMatch::Mismatch
        );
    }
}
