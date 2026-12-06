#!/usr/bin/env bash
# The checks before a commit: format, tests and clippy in the two build configurations.
set -euo pipefail
cd "$(dirname "$0")/.."
cargo fmt --check
cargo test --quiet
cargo test --quiet --no-default-features --features openh264
cargo clippy --quiet --all-targets -- -D warnings
cargo clippy --quiet --all-targets --no-default-features --features openh264 -- -D warnings
echo "all checks: ok"
