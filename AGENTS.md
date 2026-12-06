# AGENTS.md

Instructions for AI coding agents that work on OxideGroundControl.

The text follows ASD-STE100 (Simplified Technical English).

## Before you change the code

1. Read [README.md](README.md) and [TODO.md](TODO.md).
2. Before UI work, read all of [DESIGN.md](DESIGN.md). Use its values by their token name in `src/ui/theme.rs`.
   Add a missing value to DESIGN.md and to `theme.rs` in the same change.

## Rules

- Write all documentation in ASD-STE100 style.
- Format with `cargo fmt` (120 columns). Keep `cargo clippy --all-targets` free of warnings, also with
  `--no-default-features --features openh264`.
- Add a test for each protocol or parser change. Use [OxideSim](https://github.com/Reutertu3/oxidesim)
  (`../OxideSim`) to examine UI changes.
- Write comments only for intent that the code cannot show.
- Do not use `unwrap` on data from a vehicle or a file.

## Build and test

```sh
cargo test && cargo clippy --all-targets
cargo test --no-default-features --features openh264    # the video path of the Windows package
cargo run                                            # the ground station
```

Release packages: refer to [packaging/README.md](packaging/README.md).

## Examine the UI with screenshots (Linux, KDE Wayland)

An agent cannot click in the app: KWin does not let `xdotool` move the pointer. A capture of the active
window (`spectacle -a`) can show other windows of the user. Do these steps:

1. Make a temporary change that opens the screen to examine at start. For example, in `App::new` in
   `src/ui/mod.rs`, set `view: View::Settings` and `settings_tab: settings::Tab::Gps`, or `show_links: true` and
   `links_tab: links::LinksTab::Ntrip`.
2. Build with `cargo build`, then remove the temporary change at once. Make sure that `git diff` does not show it.
3. Start the app on XWayland, so that it has an X11 window ID:
   `env -u WAYLAND_DISPLAY WINIT_UNIX_BACKEND=x11 setsid nohup ./target/debug/oxide-gcs >app.log 2>&1 </dev/null &`
4. Get the window and set its size:
   `W=$(xdotool search --name "^OxideGroundControl$" | head -1); xdotool windowsize $W 1440 900`
5. Wait some seconds for map tiles and data. Then capture only this window:
   `ffmpeg -loglevel error -y -f x11grab -window_id $W -i :0 -frames:v 1 shot.png`
6. Stop the app: `pkill -f "^./target/debug/oxide-gcs"`. Do not stop an instance that the user started.
7. Keep the screenshots in a temporary folder, and delete them after the check.

## Commits

Use Conventional Commits: `feat`, `fix`, `perf`, `refactor`, `docs`, `style`, `test`, `build`, `ci`, `chore`.
Example: `fix(comms): reopen the serial port after a USB reset`.
