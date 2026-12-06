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

## Testing, audits and checks

Read [testing/README.md](testing/README.md) before you examine the UI or a real vehicle. It has the safety rules,
the screenshot procedure for KDE Wayland (`testing/screenshot.sh`) and the read-only vehicle report
(`testing/vehicle_report.py`). Run `testing/check.sh` before each commit.
