# First Person Camera

First-person camera mod for GTA VI powered by [VIper](https://github.com/viper-community/viper), featuring a configurable **Dynamic Driving Camera** for vehicles.

## Features

- **Seamless First-Person Toggle**: Switch smoothly between third-person and first-person on foot or inside any vehicle with `Ctrl+Shift+V` (rebindable in VIper Launcher Key Bindings).
- **Dynamic Driving Camera** (`Subtle`, `Dynamic`, `Motorsport`, and `Off` presets + individual sliders):
  - **Drift / Yaw Look-Ahead**: Smoothly anticipates corners and drifts by leading camera yaw into the vehicle's slip angle and turn rate, fading cleanly back to manual control whenever you move the mouse/right stick or aim.
  - **Speed & Acceleration FOV**: Gently widens your field of view with speed (`+0°` to `+18°`) with subtle surge under hard throttle and compression under heavy braking.
  - **Braking, Acceleration & Gear-Shift Impulse**: Spring-damped head pitch, fore-aft inertia, subtle cornering roll, and crisp upshift torque-cut feedback (`0%–200%`).
  - **Road / Suspension Micro-Shake**: Speed- and suspension-bump-driven micro-rumble that drops cleanly to zero when parked (`0%–200%`).
- **In-Game Menu & Launcher UI**: Configure every camera offset, FOV, blend speed, preset, and driving physics slider either in-game via the VIper menu or in the VIper Launcher settings panel (`viper_first_person_camera.ui.html`).
- **Clean State Restoration**: Automatically yields during cutscenes and restores the native gameplay camera, FOV, and offsets on vehicle exit, death, disable, or mod unload.

## Default Hotkeys

| Action | Default Binding | Description |
|--------|-----------------|-------------|
| `toggle` | `Ctrl+Shift+V` | Toggle First Person Camera on / off |
| `menu` | Assigned in Launcher Key Bindings | Open the in-game First Person Camera menu |

## Building

```bash
cargo test --lib --target aarch64-apple-darwin
cargo build --release --locked --target x86_64-pc-windows-msvc
```

## License

GPL-3.0-or-later — see [LICENSE](LICENSE).
