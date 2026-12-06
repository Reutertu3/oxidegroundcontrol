#!/usr/bin/env bash
# Starts Oxide on a given screen, captures its window and stops it. Refer to testing/README.md.
#
# usage: testing/screenshot.sh OUT.png [FIELD=VALUE ...] [--link LINK] [--wait SECONDS]
#   FIELD=VALUE  a start value in App::new (src/ui/mod.rs), for example
#                view=View::Settings settings_tab=settings::Tab::Gps show_links=true links_tab=links::LinksTab::Ntrip
#   --link       a link address for Oxide, for example serial:/dev/ttyACM0:115200
#
# The script changes src/ui/mod.rs only for the build and puts it back at once. It also puts back the settings file
# (~/.local/share/oxide-gcs/app.ron), because Oxide saves a --link in its settings.
set -euo pipefail

out=$1
shift
edits=()
args=()
wait=6
while (($#)); do
    case $1 in
    --link) args+=("$2"); shift 2 ;;
    --wait) wait=$2; shift 2 ;;
    *=*) edits+=("$1"); shift ;;
    *) echo "unknown argument: $1" >&2; exit 2 ;;
    esac
done

root=$(cd "$(dirname "$0")/.." && pwd)
cd "$root"
tmp=$(mktemp -d)
settings=~/.local/share/oxide-gcs/app.ron
cp src/ui/mod.rs "$tmp/mod.rs"
[[ -f $settings ]] && cp "$settings" "$tmp/app.ron"
pid=
restore() {
    [[ -n $pid ]] && kill "$pid" 2>/dev/null && sleep 1
    cp "$tmp/mod.rs" src/ui/mod.rs
    [[ -f $tmp/app.ron ]] && cp "$tmp/app.ron" "$settings"
    rm -rf "$tmp"
}
trap restore EXIT

if pgrep -f "target/(debug|release)/oxide-gcs" >/dev/null; then
    echo "Oxide runs already; close it first (a serial port has one user)" >&2
    exit 1
fi

for e in "${edits[@]}"; do
    field=${e%%=*}
    value=${e#*=}
    n=$(grep -c "^            $field: " src/ui/mod.rs || true)
    if [[ $n != 1 ]]; then
        echo "$field: $n start values in src/ui/mod.rs, not 1" >&2
        exit 2
    fi
    sed -i "s|^            $field: .*,\$|            $field: $value,|" src/ui/mod.rs
done
cargo build --quiet
cp "$tmp/mod.rs" src/ui/mod.rs

# XWayland: an X11 window that ffmpeg can capture by its ID, without other windows of the user.
env -u WAYLAND_DISPLAY WINIT_UNIX_BACKEND=x11 setsid ./target/debug/oxide-gcs "${args[@]}" \
    >"$tmp/app.log" 2>&1 </dev/null &
pid=$!
win=
for _ in $(seq 40); do
    win=$(xdotool search --pid "$pid" --name "^OxideGroundControl$" 2>/dev/null | head -1) && [[ -n $win ]] && break
    sleep 0.5
done
[[ -n $win ]] || { echo "no Oxide window" >&2; cat "$tmp/app.log" >&2; exit 1; }
xdotool windowsize "$win" 1440 900
sleep "$wait"
ffmpeg -loglevel error -y -f x11grab -window_id "$win" -i :0 -frames:v 1 "$out"
echo "$out"
