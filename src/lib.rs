//! VIper mod template: Endless Stamina.
//!
//! Press Ctrl+Shift+T (or whatever the player bound `toggle` to) to switch endless stamina on or
//! off. The mod shows a notification naming the key, and remembers the choice in
//! `mods\viper-mod-template\settings.toml`, so it is back the next time the game starts.
//!
//! Start your own mod from here: rename it (see README.md), then replace `toggle` and `apply`.

// There is no Rust standard library inside the game: `core` and `alloc` only.
#![no_std]

extern crate alloc;

use alloc::format;
use alloc::string::{String, ToString};

use viper::{Chord, Game, Key, Mod, Result};

// Generates the entry point VIper calls; `register` runs once when the mod loads.
viper::register!(register);

/// The action's name: what the log, `[keys]` in the mod's config and the launcher's Key Bindings
/// tab call it.
const ACTION: &str = "toggle";
/// The default key, as `[keys]` writes it. Check the store's key table before picking one.
const DEFAULT_KEY: &str = "Ctrl+Shift+T";
/// The setting that remembers the choice (`[mod] endless_stamina = true`).
const SETTING: &str = "endless_stamina";

fn register(m: &mut Mod) {
    m.description("Endless stamina on a hotkey: the VIper mod template.");

    // The key the player actually uses: their `[keys] toggle = "..."` binding, else the default.
    // Read it once here so every message names the right key.
    let key: String = m.key_setting(ACTION).unwrap_or(DEFAULT_KEY).to_string();

    // When the player is in the game: put back what was saved last time.
    m.on_start(|g| {
        if enabled(g) {
            apply(g, true)?;
        }
        Ok(())
    });

    // The hotkey. Its default is Ctrl+Shift+T; `[keys] toggle = "none"` unbinds it.
    m.action(ACTION, Chord::new(Key::T).ctrl().shift(), move |g| {
        let on = !enabled(g);
        apply(g, on)?;

        // Remember the choice: written to the mod's settings.toml, read again on the next start.
        let settings = g.settings();
        settings.set(SETTING, on)?;
        settings.save()?;

        // NPC speech (uncomment to try): the nearest ped answers in a bubble over their head (or on
        // the subtitle line when out of sight). VIper draws, times and clears it; see "NPC speech"
        // in docs/writing-a-mod.md.
        // if let Ok(ped) = g.closest_ped(10.0) {
        //     let _ = viper::speech::say(g, &ped, "Show-off.", viper::speech::SayOpts::new().name("Stranger"));
        // }

        let state = if on { "on" } else { "off" };
        g.notify(&format!("Endless stamina {state}. Press {key} to switch it."))
    });

    // Leave the game as we found it when a rebuilt copy replaces this one (hot reload).
    m.on_unload(|g| apply(g, false));
}

/// Whether the feature is switched on (off until the player turns it on).
fn enabled(g: &Game<'_>) -> bool {
    g.settings().get_bool(SETTING).unwrap_or(false)
}

/// The feature itself. VIper keeps it applied (across deaths and character switches) until it is
/// switched off.
fn apply(g: &Game<'_>, on: bool) -> Result<()> {
    g.player()?.set_infinite_stamina(on)
}
