# VIper mod template

The starting point for a [VIper](https://github.com/viper-community/viper) mod for GTA VI that
ships through the VIper mod store. Click **Use this template** to make your own repository from it.

As it is, the mod gives the player endless stamina, switched on and off with **Ctrl+Shift+T**. It
shows the main pieces every mod uses, in one short file (`src/lib.rs`):

* a hotkey action with a default key, rebindable by players (`[keys] toggle = "..."` or the
  launcher's Key Bindings tab), and `Mod::key_setting` to name the player's actual key;
* an in-game notification (`Game::notify`);
* a setting saved in the mod's own `settings.toml` and read back on the next start
  (`Game::settings`);
* `on_start` to restore state when the player is in the game, and `on_unload` to clean up on hot
  reload.

The API reference is [docs/writing-a-mod.md](https://github.com/viper-community/viper/blob/main/docs/writing-a-mod.md).

## Before you start

Check the [store](https://viper-mods.com) for a mod that already covers the same game system
(the same menu area, hotkeys or entities). If one does, add your feature to it instead: open a
pull request on its repository in the `viper-mods` organization. One mod per topic is easier for
players than several that fight over the same game state.

## Make it yours

1. `Cargo.toml`: `name` (the package: also the mod's folder `mods\<name>\` and its log),
   `description`, and `[lib] name` (the DLL is `<lib name>.dll`). Keep `version = "0.1.0"`.
2. `viper-mod.toml`: `id` (lower-case letters, digits and `-`; the store repository will be
   `viper-mods/mod-<id>`), `dll` (must match the DLL cargo builds), `name`, `description`
   (list every feature), `license`.
3. `src/lib.rs`: your code. Pick a default key no other store mod uses, or none at all
   (`m.unbound_action`, or `m.mod_menu` for a menu: the launcher gives it a free F5 to F12 key).
   F1 and F4/M are reserved.
4. `CHANGELOG.md`: describe what v0.1.0 does. `README.md`: replace this text.
5. `LICENSE`: GPL-3.0-or-later here. Another license is fine for your own code, but a fork of a
   GPL mod stays GPL.
6. Run `cargo update -p viper` after a rename so `Cargo.lock` matches, and commit `Cargo.lock`.

Don't edit `.github/` or `CODEOWNERS`. They come from the VIper template, and the marketplace
publishes only releases whose copies match it.

## Building

```sh
rustup target add x86_64-pc-windows-msvc
cargo build --release --locked
```

The DLL is `target/x86_64-pc-windows-msvc/release/viper_mod_template.dll`. It builds on Windows,
macOS and Linux: it links with `rust-lld` (see `.cargo/config.toml`), no Visual Studio needed.
To try it, copy it into the game's `mods` folder and start the game through VIper, or use VIper's
hot reload.

## Publishing

On [viper-mods.com/upload](https://viper-mods.com/upload), give your repository (`owner/name`)
and the store id, and sign in with GitHub to prove you can push to it. After the intake checks,
the repository is forked into the `viper-mods` organization as `mod-<id>` and you get Maintain
access to that fork. Work there from then on.

Nobody uploads a DLL: GitHub Actions builds the mod from source on every push and pull request,
and the store publishes only what it built.

## Releasing

1. Bump `version` in `Cargo.toml` (it must be higher than the store's), add a `## v<version>`
   section to `CHANGELOG.md`, and update `Cargo.lock` (`cargo build` does it).
2. Open a pull request to `main` and merge it when the build is green.
3. The build on `main` attests the DLL. Within a few minutes the marketplace checks the
   attestation, that `.github/` and `CODEOWNERS` are unchanged, the DLL itself (x64, no entry
   point, no imports, no TLS, no writable and executable section, under 8 MB), the version and
   changelog, and scans the source (dependencies, build scripts, network/process/file/memory API
   use, large byte arrays, binaries, obfuscation, copies of other mods, license changes).
   A clean release is live at once; anything the scan flags waits for a VIper maintainer to
   review it.

Details: [docs/mod-repos.md](https://github.com/viper-community/viper/blob/main/docs/mod-repos.md).

## License

GPL-3.0-or-later. See `LICENSE`.
