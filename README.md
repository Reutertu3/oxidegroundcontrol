<p align="center">
  <img src="assets/icon.png" width="96" alt="OxideGroundControl icon">
</p>

<h1 align="center">OxideGroundControl</h1>

<p align="center">
  A native ground control station for PX4 and ArduPilot, written in Rust. No Qt.
</p>

<p align="center">
  <a href="https://github.com/Reutertu3/oxidegroundcontrol/releases"><img src="https://img.shields.io/github/v/release/Reutertu3/oxidegroundcontrol?color=B34C2A&label=release" alt="Release"></a>
  <img src="https://img.shields.io/badge/platform-Linux%20%7C%20Windows-6B7A4F" alt="Linux and Windows">
  <img src="https://img.shields.io/badge/rust-2024-F0B24A" alt="Rust 2024">
  <a href="COPYING.md"><img src="https://img.shields.io/badge/licence-Apache%202.0%20%2F%20GPL%20v3-2A2A23" alt="Licence"></a>
</p>

<p align="center">
  <img src="docs/screenshots/fly.jpg" alt="Fly view: an ArduCopter SITL quadcopter armed in Guided mode at 20 m, with attitude, compass, telemetry, flight commands and messages">
</p>

<p align="center"><sub>Three Holybro X500 in ArduCopter SITL from <a href="https://github.com/Reutertu3/oxidesim">OxideSim</a>. Vehicle 1 hovers at 20 m.</sub></p>

> [!NOTE]
> Most functions are tested in SITL. The tests on real hardware that are still open are in [TODO.md](TODO.md).

## Features

|  |  |
| --- | --- |
| **Fly** | Satellite or street map, attitude with roll scale and compass (right-click to change), telemetry, flight modes, video, camera and gimbal. Vehicle messages with coloured warnings and errors. Each vehicle command needs a confirm click. |
| **Plan** | Click to add mission items, geofence shapes and rally points. Drag them to move them. Smooth paths with spline waypoints. Formation flight of three vehicles (experimental). Survey areas. Opens and saves QGC `.plan` and Mission Planner `.waypoints` files. |
| **Setup** | Sensor and radio calibration, flight modes, frame, power and safety. Motor test, output assignment and tuning with live rate graphs. Gamepad, logs, and firmware download and flashing. |
| **OSD** | ArduPilot OSD layout editor as in Mission Planner: a preview of each screen on its character grid (analogue PAL or NTSC 30 × 16, digital SD 30 × 16 or HD 50 × 18 and 60 × 22), drag and drop, and the item list. |
| **ESC** <sup>experimental</sup> | AM32 ESC settings through the ArduPilot pass-through, by USB. Laid out as the AM32 configurator. Oxide saves a backup before each write and reads each ESC back. Startup tune presets with one voice for each ESC (`assets/tunes.txt`) and a preview on the speakers. |
| **Parameters** | Complete download with retry, groups by function or the full list, and search. Units, descriptions, value lists and bitmasks: for ArduPilot from the ArduPilot documentation, for PX4 from the vehicle. Changes wait until you write them. Load from and save to `.param` files. |
| **Connections** | USB and SiK/RFD radios connect automatically and reconnect after a fault. Serial, UDP and TCP links. Many vehicles at a time: a vehicle that loses its link stays marked on the map, and the vehicle list shows how long ago. |
| **RTK** | NTRIP client with a mountpoint list and GGA for VRS casters, a u-blox base station with survey-in or a fixed position, satellite signal bars of the base station, and the data rate and total data of the corrections. |
| **Tools** | MAVLink inspector, ADS-B traffic, offline satellite maps. |
| **Settings** | Bright and dark theme, units, video source, map imagery, autoconnect and flight defaults. Spoken announcements (speech-dispatcher or eSpeak NG on Linux, the Windows speech engine, `say` on macOS). |

## Screenshots

<table>
  <tr>
    <td><img src="docs/screenshots/sensors.jpg" alt="Setup: sensor calibration"></td>
    <td><img src="docs/screenshots/params.jpg" alt="Parameters in groups by function"></td>
  </tr>
  <tr>
    <td><img src="docs/screenshots/links.jpg" alt="Connections: links, NTRIP and RTK base station"></td>
    <td><img src="docs/screenshots/inspector.jpg" alt="MAVLink inspector"></td>
  </tr>
</table>

## Download

Get the packages from the [releases](https://github.com/Reutertu3/oxidegroundcontrol/releases).

| Platform | Package | Video |
| --- | --- | --- |
| Linux (glibc 2.35 or newer) | `OxideGroundControl-<version>-x86_64.AppImage` | All GStreamer sources |
| Windows 10 and 11 | `OxideGroundControl-<version>-x86_64-portable.exe`, one file, no installation | RTP/H.264 on UDP |

On Linux, add your user to the `dialout` group (`uucp` on Arch) for USB devices.

## Build from source

```sh
cargo run --release                                 # USB and UDP 14550 connect automatically
cargo run --release -- tcpout:127.0.0.1:5760        # more links, for example serial:/dev/ttyACM0:57600
```

For operation without hardware, use [OxideSim](https://github.com/Reutertu3/oxidesim). It sends simulated
vehicles (ArduCopter SITL or protocol-level vehicles) to UDP port 14550.

The default build uses GStreamer for video. Install its development packages first, or build with
`--no-default-features --features openh264` for the openh264 decoder (RTP/H.264 on UDP port 5600 only).
To make the release packages, refer to [packaging/README.md](packaging/README.md).

## Documentation

- [CHANGELOG.md](CHANGELOG.md): changes in each release
- [TODO.md](TODO.md): tests on real hardware and work that is not done
- [DESIGN.md](DESIGN.md): fonts, colours and spacing of the interface
- [AGENTS.md](AGENTS.md): rules for contributors and coding agents

## Licence

Apache 2.0 or GPL v3, the same as QGroundControl. Refer to [COPYING.md](COPYING.md).
