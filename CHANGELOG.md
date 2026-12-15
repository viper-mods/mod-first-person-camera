# Changelog

## v0.1.0

- First-person camera toggle (`Ctrl+Shift+V`, rebindable) on foot and inside vehicles with customizable FOV, eye height/forward offsets, near-clip plane, and transition blend.
- **Dynamic Driving Camera** mode for vehicles with four built-in presets (`Subtle`, `Dynamic`, `Motorsport`, `Off`) and per-effect sliders:
  - **Drift / Yaw Look-Ahead**: critically damped yaw lead toward velocity slip angle and steering rate, smoothly yielding whenever you look around manually or aim.
  - **Speed & Acceleration FOV**: progressive speed-based FOV boost with subtle acceleration surge and braking compression.
  - **Braking, Acceleration & Gear-Shift Impulse**: spring-damped pitch, fore-aft head inertia, lateral lean, and upshift torque-cut impulse.
  - **Road / Suspension Micro-Shake**: speed- and bump-scaled micro-rumble that settles to zero while parked.
- Full in-game VIper configuration menu (assigned automatically via Launcher Key Bindings) with persistent `settings.toml` saves and a dedicated VIper Launcher HTML settings UI (`viper_first_person_camera.ui.html`).
- Clean automatic camera and FOV restoration on vehicle exit, cutscene start, player death, toggle off, and hot-reload unload.
