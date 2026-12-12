#!/bin/sh
# Builds the release packages in containers. Usage: packaging/build.sh appimage|windows|all
# The results go to dist/.
set -eu

root=$(cd "$(dirname "$0")/.." && pwd)
version=$(sed -n 's/^version = "\(.*\)"/\1/p' "$root/Cargo.toml" | head -n 1)
mkdir -p "$root/dist"

run() {
    image=$1
    shift
    docker build -q -t "$image" -f "$root/packaging/Dockerfile.${image#oxide-}" "$root/packaging" >/dev/null
    docker run --rm -v "$root:/src" -w /src -u "$(id -u):$(id -g)" -e HOME=/tmp \
        -e CARGO_TARGET_DIR="/src/target/${image#oxide-}" "$image" sh -euc "$*"
}

GST_PLUGINS="coreelements app playback typefindfunctions videoconvert videoscale autodetect udp rtp rtpmanager rtsp tcp \
    video4linux2 videoparsersbad libav jpeg"
# winit loads these with dlopen, so linuxdeploy does not find them. libwayland-client and -egl must come from the
# system: the graphics driver needs its own version.
WINIT_LIBS="libxkbcommon.so.0 libxkbcommon-x11.so.0 libwayland-cursor.so.0 libXcursor.so.1 libXi.so.6 libXrandr.so.2"

appimage() {
    run oxide-appimage "
        cargo build --release --locked
        rm -rf target/appimage/AppDir
        cd target/appimage
        # Only the plugins for common video sources: UDP, RTP, RTSP, TCP, USB cameras; H.264, H.265, MJPEG.
        rm -rf gst && mkdir gst
        for p in $GST_PLUGINS; do ln -s /usr/lib/x86_64-linux-gnu/gstreamer-1.0/libgst\$p.so gst/; done
        libs=; for l in $WINIT_LIBS; do libs=\"\$libs --library /usr/lib/x86_64-linux-gnu/\$l\"; done
        GSTREAMER_PLUGINS_DIR=\$PWD/gst OUTPUT=OxideGroundControl-$version-x86_64.AppImage linuxdeploy --appdir AppDir \
            --executable release/oxide-gcs \
            --desktop-file /src/packaging/oxide-gcs.desktop \
            --icon-file /src/assets/icon.png --icon-filename oxide-gcs \
            \$libs --plugin gstreamer --output appimage
        mv OxideGroundControl-$version-x86_64.AppImage /src/dist/"
}

windows() {
    # Static C runtime, video by openh264: GStreamer is a set of DLLs that a single portable file cannot carry.
    run oxide-windows "
        CXXSTDLIB= RUSTFLAGS='-C target-feature=+crt-static -C link-args=-Wl,-Bstatic,--start-group,-lstdc++,-lmingw32,-lgcc,-lgcc_eh,-lmingwex,-lmsvcrt,-lkernel32,--end-group,-Bdynamic' cargo build --release --locked \
            --target x86_64-pc-windows-gnu --no-default-features --features openh264
        cp target/windows/x86_64-pc-windows-gnu/release/oxide-gcs.exe \
            dist/OxideGroundControl-$version-x86_64-portable.exe"
}

case "${1:-all}" in
    appimage) appimage ;;
    windows) windows ;;
    all) appimage && windows ;;
    *) echo "usage: $0 appimage|windows|all" >&2; exit 2 ;;
esac
ls -l "$root/dist"
