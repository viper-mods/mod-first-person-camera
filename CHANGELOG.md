# Changelog

## v0.2.2-beta.1

- **Native GTA VI First-Person Mode (Default ON, Toggleable)**: Added true GTA VI Native First-Person mode (`camViewModeDirector` mode 2 / `+0xD4`) integrated directly into Camera View 4 (`View 1 -> View 2 -> View 3 -> View 4 (Native FP) -> View 1`) with automatic `skel_head` fallback in contexts where GTA VI doesn't place its native FP camera at the head. Preserves GTA VI's native weapon viewmodels, hands, vehicle cockpits, ADS aiming, and zero head-clipping! Switchable live between **Native GTA VI FP Mode** and **Head Bone** mode in the in-game menu, `settings.toml` (`native_game_fp`), or Launcher UI.
- **Fixed Fisheye FOV Distortion**: GTA VI's `camFrame.m_Fov` (`+0x50`) is **vertical** FOV (stock `~45°–55°` vertical = `~73°–85°` horizontal on 16:9). Previously, setting `80°–105°` wrote vertical FOV directly (producing `112°–133°` extreme fisheye warp). Custom FOV (`65°–110°`) and Dynamic Driving speed FOV are now converted cleanly from 16:9 horizontal FOV to RAGE vertical FOV (e.g. `90°` HFOV → `58.7°` VFOV, zero fisheye), and `finalRenderedCamFrame.m_Fov` (`0x0A02_CF90`) is kept in sync.

## v0.2.1

- **Clean Chaining with `bbc_mods.dll` (Fixes View 4 Not Working When BBC First Person Is OFF)**: `bbc_mods.dll` always places its 4 First Person hooks at startup even when its own First Person module is toggled OFF in Pause Menu → Mod Settings → First Person. `First Person Camera` now **chains cleanly** onto `bbc_mods.dll`'s existing `E9`/`E8` hooks by default so Camera View 4 and Dynamic Driving Camera work seamlessly when BBC First Person is turned OFF, with zero conflict and clean hot-reload restore.
- **Accept Detoured `PropagateFrame` & Supporting Entry Points**: `bbc_mods.dll` (`intimacy` / VISF) and `vi_body.dll` place `E9 rel32` detours on `PropagateFrame` (`0x00F5_1CB0`) before VIper mods start. `install()` now accepts valid executable detours (`E9 rel32`, `FF 25`, or `mov rax; jmp rax`) on verified supporting function entry points while keeping strict byte-for-byte build verification on mid-function signatures and globals, fixing `"native hooks unavailable on this build"` when running alongside BBC Mods / VISF / VI Body Studio.
- **New `yield_to_bbc_mods` Option (Default `false`)**: Added an explicit `Yield to BBC Mods` toggle in the in-game menu, `settings.toml` / `[mod]` config, and Launcher UI (`viper_first_person_camera.ui.html`) for players who prefer to keep BBC's First Person enabled and have this mod yield cleanly.

## v0.2.0

- **Native Camera View 4 Integration (Default ON)**: First Person is now built directly into GTA VI's own regular camera selector as **View 4** (`View 1 -> View 2 -> View 3 -> View 4 (First Person) -> View 1`) both on foot and in vehicles — cycle seamlessly using the game's normal camera change control (**Hold D-Pad Down + X** on controller, **Hold Z** or **Down Arrow + Space** on keyboard) with **zero extra hotkey mapping required**.
- **Seamless Aiming, Shooting & Vehicle Transitions**: Hooks `camManager::Update` and `PropagateFrame` directly using the player's `skel_head` bone position and restores aim-reader frames cleanly each tick, so First Person stays active while aiming down sights, firing weapons, and getting in or out of vehicles, while automatically passing through sniper scopes and cutscenes.
- **Dynamic Driving Camera on Native Frame**: All four presets (`Subtle`, `Dynamic`, `Motorsport`, `Off`) and sliders (Drift/Yaw Look-Ahead, Speed & Acceleration FOV, Braking/Accel/Shift Impulse, and Road/Suspension Micro-Shake) now drive the native First Person frame directly in vehicles.
- **Zero-Conflict Interoperability**: Safely chains shared call-site and prologue hooks (`detour_or_chain_rva` / pre-call thunk compatible with VODKA's FOV hook) and automatically yields cleanly if `bbc_mods.dll`'s First Person hook is already active.
- **Optional Hotkey & Updated Launcher UI**: Direct `toggle` hotkey is now optional (unbound by default, rebindable anytime in Launcher Key Bindings or the mod UI), and the Launcher settings UI (`viper_first_person_camera.ui.html`) now uses `window.viperMod.getParsed()` / `saveParsed()` with a dedicated Native Camera View 4 switch and `skel_head` offset controls.

## v0.1.0

- First-person camera toggle (`Ctrl+Shift+V`, rebindable) on foot and inside vehicles with customizable FOV, eye height/forward offsets, near-clip plane, and transition blend.
- **Dynamic Driving Camera** mode for vehicles with four built-in presets (`Subtle`, `Dynamic`, `Motorsport`, `Off`) and per-effect sliders:
  - **Drift / Yaw Look-Ahead**: critically damped yaw lead toward velocity slip angle and steering rate, smoothly yielding whenever you look around manually or aim.
  - **Speed & Acceleration FOV**: progressive speed-based FOV boost with subtle acceleration surge and braking compression.
  - **Braking, Acceleration & Gear-Shift Impulse**: spring-damped pitch, fore-aft head inertia, lateral lean, and upshift torque-cut impulse.
  - **Road / Suspension Micro-Shake**: speed- and bump-scaled micro-rumble that settles to zero while parked.
- Full in-game VIper configuration menu (assigned automatically via Launcher Key Bindings) with persistent `settings.toml` saves and a dedicated VIper Launcher HTML settings UI (`viper_first_person_camera.ui.html`).
- Clean automatic camera and FOV restoration on vehicle exit, cutscene start, player death, toggle off, and hot-reload unload.
