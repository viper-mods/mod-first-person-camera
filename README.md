# First Person Camera

Native **Camera View 4** first-person mod for GTA VI powered by [VIper](https://github.com/viper-community/viper), enhanced with a configurable **Dynamic Driving Camera** for vehicles.

## Features

- **Native Camera View 4 Integration (Default ON)**: First Person integrates directly into GTA VI's built-in camera view selector on foot and in vehicles — cycle naturally (`View 1 -> View 2 -> View 3 -> View 4 (First Person) -> View 1`) using the game's regular camera change button (**Hold D-Pad Down + X** on controller, or **Hold Z** / **Down Arrow + Space** on keyboard) with **zero separate button mapping needed**.
- **Stays Active While Aiming, Shooting & Entering/Exiting Vehicles**: Uses GTA VI's `skel_head` bone and native gameplay director frame with per-frame aim-frame restoration so guns aim and shoot straight from your eyes, sniper scopes and ADS zoom pass through naturally, and getting in/out of cars stays in First Person.
- **Dynamic Driving Camera** (`Subtle`, `Dynamic`, `Motorsport`, and `Off` presets + individual sliders):
  - **Drift / Yaw Look-Ahead**: Smoothly anticipates corners and drifts by leading camera yaw into the vehicle's slip angle and turn rate, fading cleanly back to manual control whenever you move the mouse/right stick or aim.
  - **Speed & Acceleration FOV**: Gently widens your field of view with speed (`+0°` to `+18°`) with subtle surge under hard throttle and compression under heavy braking.
  - **Braking, Acceleration & Gear-Shift Impulse**: Spring-damped head pitch, fore-aft inertia, subtle cornering roll, and crisp upshift torque-cut feedback (`0%–200%`).
  - **Road / Suspension Micro-Shake**: Speed- and suspension-bump-driven micro-rumble that drops cleanly to zero when parked (`0%–200%`).
- **In-Game Menu & Launcher UI**: Configure Native Camera View 4, FOV (`Game Default` or `60°–105°`), `skel_head` eye offsets, near clip, presets, and driving physics sliders in-game via the VIper menu or in the VIper Launcher settings panel (`viper_first_person_camera.ui.html`).
- **Safe Hook Chaining & BBC Interoperability**: Safely chains shared camera hooks (compatible with VODKA's FOV hook) and automatically yields cleanly if `bbc_mods.dll`'s First Person hook is already active, with clean atomic restore on unload/hot reload.

## Controls & Hotkeys

| Control / Action | Default Binding | Description |
|------------------|-----------------|-------------|
| Game Camera Change | **Hold D-Pad Down + X** / **Hold Z** / **Down Arrow + Space** | Cycle Views 1 -> 2 -> 3 -> **4 (First Person)** -> 1 |
| `toggle` | Unbound (optional) | Optional direct First Person toggle (bindable in Launcher Key Bindings) |
| `menu` | Assigned in Launcher Key Bindings | Open the in-game First Person Camera menu |

## Building

```bash
cargo test --lib --target aarch64-apple-darwin
cargo build --release --locked --target x86_64-pc-windows-msvc
```

## License

GPL-3.0-or-later — see [LICENSE](LICENSE).
