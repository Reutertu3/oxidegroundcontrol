# Release packages

This folder makes the release packages. The text follows ASD-STE100 (Simplified Technical English).

| Package | File | Video | Runs on |
| --- | --- | --- | --- |
| AppImage | `OxideGroundControl-<version>-x86_64.AppImage` | Yes. GStreamer and the H.264 decoder are in the file. | x86-64 Linux with glibc 2.35 or newer: Ubuntu 22.04, Debian 12, Fedora 36, Linux Mint 21, Arch and newer |
| Portable Windows program | `OxideGroundControl-<version>-x86_64-portable.exe` | RTP/H.264 on UDP and OpenIPC H.264 (RTL8812AU with WinUSB). The openh264 decoder and the adapter firmware are in the file. | Windows 10 and 11, x86-64 |

## Make the packages

You must have Docker. You do not need Rust or other tools on the computer.

```sh
packaging/build.sh appimage      # or: windows, all
```

The packages go to `dist/`. The first build downloads the container images and the Rust toolchain. Later
builds use the cache in `target/appimage` and `target/windows`.

The workflow `.github/workflows/release.yml` does the same build. It runs only when you push a tag that starts
with `v` (for example `v0.2.0`). It runs the tests, builds the packages and attaches them to a GitHub release.

## How the packages are made

### AppImage

- `Dockerfile.appimage` uses Ubuntu 22.04. This is the oldest base that still gets security updates. Its glibc
  version sets the oldest distribution that can run the AppImage. An older base gives more reach, but the
  bundled video decoders then do not get security fixes.
- `linuxdeploy` copies the program and its libraries into the AppImage. Its GStreamer plugin adds the
  GStreamer plugins. `build.sh` selects only the plugins for usual video sources (UDP, RTP, RTSP, TCP and USB
  cameras with H.264, H.265 and MJPEG). To use a different source, add its plugin to `GST_PLUGINS`.
- The AppImage does not include the graphics drivers (OpenGL, Vulkan), X11, Wayland and udev. These come from the
  distribution, as for all AppImages.

To start the AppImage:

```sh
chmod +x OxideGroundControl-*-x86_64.AppImage
./OxideGroundControl-*-x86_64.AppImage
```

If the distribution has no FUSE 2, start it with `--appimage-extract-and-run`.

For USB flight controllers, the user must be in the `dialout` group (`uucp` on Arch).

### Portable Windows program

- `Dockerfile.windows` cross-compiles with MinGW-w64 for `x86_64-pc-windows-gnu`.
- The C runtime is linked statically (`+crt-static`). The file needs only the DLLs that are part of Windows.
  You can copy it to a USB stick and start it from there.
- The portable program does not use GStreamer, because GStreamer is a set of DLLs and plugins that one file
  cannot carry. It receives RTP/H.264 on UDP and OpenIPC H.264 and decodes them with openh264 (refer to the main
  README).
- Settings go to `%APPDATA%\oxide-gcs\data`. Map tiles go to `%LOCALAPPDATA%\oxide-gcs`.
