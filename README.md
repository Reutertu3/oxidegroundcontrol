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
  <a href="#features">Features</a> ·
  <a href="#screenshots">Screenshots</a> ·
  <a href="#tests-on-real-hardware">Hardware tests</a> ·
  <a href="#download">Download</a> ·
  <a href="#build-from-source">Build</a>
</p>

<p align="center">
  <img src="docs/screenshots/fly.jpg" alt="Fly view: an ArduCopter SITL quadcopter armed in Guided mode at 20 m, with attitude, telemetry, flight commands and messages">
</p>

<p align="center"><sub>Three Holybro X500 in ArduCopter SITL from <a href="https://github.com/Reutertu3/oxidesim">OxideSim</a>. Vehicle 1 hovers at 20 m.</sub></p>

> [!NOTE]
> Oxide is in active development. The main ground functions operate on two real ArduPilot flight controllers:
> connection, parameters, sensor calibration, arm, disarm, flight modes and firmware flash, on Linux and on Windows. Refer to
> [Tests on real hardware](#tests-on-real-hardware). Firmware flash also operates on real hardware. Flight and missions were tested in SITL only.
> The tests that are still open are in [TODO.md](TODO.md).

## Features

|  |  |
| --- | --- |
| **Fly** | Satellite or street map, attitude with roll scale and compass, telemetry, flight modes, video, camera and gimbal. Vehicle messages with coloured warnings and errors, and the local time of each message if you select it. Each vehicle command needs a confirm click. |
| **GPS and battery** | Click the GPS or Battery readout in the top bar. The GPS window shows all values of `GPS_RAW_INT`, the receiver model from the ArduPilot boot messages, and a graph of the fix type and the satellite count. The battery window shows a discharge graph. |
| **Plan** | Click to add mission items, geofence shapes and rally points. Drag them to move them. Spline waypoints, survey areas and formation flight of three vehicles (experimental). Opens and saves QGC `.plan` and Mission Planner `.waypoints` files. |
| **Setup** | Sensor and radio calibration, flight modes, frame, power and safety. The ArduPilot compass calibration saves the offsets only after you accept the result. Motor test, output assignment and tuning with live rate graphs. Gamepad and logs. |
| **Firmware** | The installed firmware and the Stable and Beta versions on the release server for the board of the vehicle. Download and flash PX4 and ArduPilot over USB. |
| **OSD** | ArduPilot OSD layout editor as in Mission Planner: a preview of each screen on its character grid (analogue PAL or NTSC 30 × 16, digital SD 30 × 16 or HD 50 × 18 and 60 × 22), drag and drop, and the item list. |
| **ESC** <sup>experimental</sup> | AM32, BLHeli_S and Bluejay ESC settings through the ArduPilot pass-through, by USB, laid out as their configurators. Oxide saves a backup before each write and reads each ESC back. AM32 and Bluejay startup tune presets with one voice for each ESC and a preview on the speakers. |
| **Parameters** | Complete download with retry, groups by function or the full list, and search. Units, descriptions, value lists and bitmasks: for ArduPilot from the ArduPilot documentation, for PX4 from the vehicle or its web address. Changes wait until you write them. A loaded `.param` file shows its differences from the vehicle first. |
| **Connections** | USB and SiK/RFD radios connect automatically and reconnect after a fault. Serial, UDP and TCP links. Many vehicles at a time: a vehicle that loses its link stays marked on the map. The settings of DroneBridge for ESP32 units (ground and air) through MAVLink. Link and radio statistics: packets, loss, signal, noise and SNR, with graphs and a top-bar readout. |
| **RTK** | NTRIP client with a mountpoint list and GGA for VRS casters, and a u-blox base station with survey-in or a fixed position. Data rate and total data of the corrections. A note tells when the corrections cannot give an RTK fix, for example with a receiver without RTK. |
| **Tools** | MAVLink inspector, ADS-B traffic, offline satellite maps. |
| **Settings** | Bright and dark theme, units, video source, map imagery, autoconnect and flight defaults. Spoken announcements (speech-dispatcher or eSpeak NG on Linux, the Windows speech engine, `say` on macOS). |

## Screenshots

<table>
  <tr>
    <td width="50%"><img src="docs/screenshots/gps.jpg" alt="Vehicle GPS window with the fix and satellite graph"><br><sub><b>Vehicle GPS</b>: all GPS values and the fix and satellite graph</sub></td>
    <td width="50%"><img src="docs/screenshots/osd.jpg" alt="Setup, OSD: layout editor with an HD OSD"><br><sub><b>OSD editor</b>: an HD MSP DisplayPort layout of a real vehicle</sub></td>
  </tr>
  <tr>
    <td><img src="docs/screenshots/firmware.jpg" alt="Setup, Firmware: installed and available versions"><br><sub><b>Firmware</b>: installed and available versions for the board</sub></td>
    <td><img src="docs/screenshots/sensors.jpg" alt="Setup, Sensors: calibration and compasses"><br><sub><b>Sensors</b>: calibration and the compass list</sub></td>
  </tr>
  <tr>
    <td><img src="docs/screenshots/params.jpg" alt="Parameters in groups by function"><br><sub><b>Parameters</b>: groups by function, with descriptions</sub></td>
    <td><img src="docs/screenshots/links.jpg" alt="Connections"><br><sub><b>Connections</b>: links, NTRIP and the RTK base station</sub></td>
  </tr>
  <tr>
    <td><img src="docs/screenshots/inspector.jpg" alt="MAVLink inspector"><br><sub><b>MAVLink inspector</b>: all messages with their rates</sub></td>
    <td></td>
  </tr>
</table>

## Tests on real hardware

### Hardware

| Part | Model | Firmware |
| --- | --- | --- |
| Flight controller | JHEMCU H743HD (STM32H743), on USB | ArduCopter 4.6.2, then 4.7.3 |
| Flight controller | MicoAir743 v2 (STM32H743), on USB | ArduPilot 4.7 |
| ESC | Sequre Blueson A2 4-in-1 (AT32F421), on the MicoAir743 | AM32 2.20 |
| ESC | Four C_H_15 ESCs (EFM8BB21), on the JHEMCU H743HD | BLHeli_S 16.7 |
| Telemetry radio | Two ESP32 units with DroneBridge for ESP32, ESP-NOW long range (ground unit on USB, air unit on the JHEMCU H743HD) | DroneBridge 2.2.0 |
| GNSS | u-blox receiver without RTK | |
| Video | Digital system with an HD MSP DisplayPort OSD (OpenIPC) | |
| Corrections | Public CORS caster (SAPOS NRW) | |
| Ground station | Linux (AppImage and `cargo run`), Windows (portable exe) | |

The vehicles did not fly in these tests. Test a function with motors only with the propellers removed.

### Results

| Area | Tested on hardware | Result |
| --- | --- | --- |
| USB link | Autoconnect, heartbeat, telemetry, `AUTOPILOT_VERSION` | ✅ |
| Parameters | Complete download, groups, descriptions of ArduPilot 4.6 and 4.7. 1253 parameters in about 2 s on USB | ✅ |
| Sensor calibration | ArduPilot sensor calibration | ✅ |
| Arm and disarm | Arm and disarm with the confirm click | ✅ |
| Flight modes | Change of the flight mode from the mode selector | ✅ |
| Windows package | The portable exe on Windows | ✅ |
| Vehicle GPS | Fix, satellites, DOP and accuracy from `GPS_RAW_INT`; DGPS from SBAS | ✅ |
| Firmware | Board name, installed version, versions on the release server | ✅ |
| Firmware flash | "Reboot vehicle and flash" of ArduCopter Stable on the JHEMCU H743HD: 4.6.2 to 4.7.3 in 25 s, checksum correct, parameters kept | ✅ |
| ESC (AM32) | Read of four ESCs; write of one setting with read-back; the ESCs use the new settings after a power cycle | ✅ |
| ESC (BLHeli_S) | Read of four ESCs in the ESC tab; write of the beep strength to all four (page erase, read-back) | ✅ |
| ESC startup tunes | Decode of the tunes on the ESCs | ✅ |
| DroneBridge | Telemetry over ESP-NOW; read and write of the settings of the ground unit on USB and of the air unit over the radio; signal, SNR and loss from RADIO_STATUS | ✅ |
| OSD | Read of an HD MSP DisplayPort layout (50 × 18) into the editor | ✅ |
| NTRIP | Mountpoint list of a public caster; RTCM messages of a real network as test data | ✅ |
| RTK fix with an RTK receiver | | ⏳ Not tested |
| Flight, missions, video | | ⏳ Not tested |

> [!IMPORTANT]
> Test a new function on the ground first, with the propellers removed. The procedures for the open tests are in
> [TODO.md](TODO.md), and the safety rules for tests with a real vehicle are in
> [testing/README.md](testing/README.md).

## Download

Get the packages from the [releases](https://github.com/Reutertu3/oxidegroundcontrol/releases).

| Platform | Package | Video |
| --- | --- | --- |
| Linux (glibc 2.35 or newer) | `OxideGroundControl-<version>-x86_64.AppImage` | All GStreamer sources |
| Windows 10 and 11 | `OxideGroundControl-<version>-x86_64-portable.exe`, one file, no installation | RTP/H.264 on UDP |

> [!TIP]
> On Linux, add your user to the `dialout` group (`uucp` on Arch) for USB devices.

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

| File | Content |
| --- | --- |
| [CHANGELOG.md](CHANGELOG.md) | The changes in each release |
| [TODO.md](TODO.md) | Tests on real hardware and work that is not done |
| [DESIGN.md](DESIGN.md) | Fonts, colours and spacing of the interface |
| [testing/README.md](testing/README.md) | Automatic checks, UI screenshots and the safety rules for real vehicles |
| [AGENTS.md](AGENTS.md) | Rules for contributors and coding agents |

## Licence

Apache 2.0 or GPL v3, the same as QGroundControl. Refer to [COPYING.md](COPYING.md).
