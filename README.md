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
  <a href="#reel">Reel</a> ·
  <a href="#features">Features</a> ·
  <a href="#screenshots">Screenshots</a> ·
  <a href="#tests-on-real-hardware">Hardware tests</a> ·
  <a href="#roadmap">Roadmap</a> ·
  <a href="#download">Download</a> ·
  <a href="#build-from-source">Build</a>
</p>

<p align="center">
  <img src="docs/screenshots/fly.jpg" alt="Fly view: an ArduCopter SITL quadcopter armed in Guided mode at 20 m, with attitude, telemetry, flight commands and messages">
</p>

<p align="center"><sub>Three Holybro X500 in ArduCopter SITL from <a href="https://github.com/Reutertu3/oxidesim">OxideSim</a>. Vehicle 1 hovers at 20 m.</sub></p>

> [!NOTE]
> Oxide is in active development. The main ground functions operate on two real ArduPilot flight controllers:
> connection, parameters, sensor calibration, arm, disarm, flight modes, firmware flash, ESC settings and a
> DroneBridge telemetry link, on Linux and on Windows. Refer to [Tests on real hardware](#tests-on-real-hardware).
> Flight and missions were tested in SITL only.
> The tests that are still open are in [TODO.md](TODO.md).

## Reel

https://github.com/user-attachments/assets/96f17246-87e3-48d8-95e2-150498486848

## Features

|  |  |
| --- | --- |
| **Fly** | Map, attitude, compass, telemetry, video, camera and gimbal. The instruments move smoothly also on a 2 Hz link. Each vehicle command needs a confirm click. |
| **GPS, battery and radio** | Windows with values and graphs, from a click on the top-bar readouts. |
| **Plan** | Missions, geofences, rally points, survey areas and formation flight <sup>experimental</sup>. QGC `.plan` and Mission Planner `.waypoints` files. |
| **Setup** | Calibration, flight modes, frame, power, safety, rangefinder, airspeed and optical flow, motor test, outputs, tuning, gamepad and logs. |
| **Firmware** | Flash PX4 and ArduPilot Stable or Beta over USB. |
| **OSD** | ArduPilot OSD editor for analogue, SD and HD screens. |
| **ESC** <sup>experimental</sup> | AM32, BLHeli_S and Bluejay settings and startup tunes, by USB. A backup before each write. |
| **Parameters** | Groups, search and descriptions. Compare a `.param` file before you load it. |
| **Connections** | USB, serial, UDP and TCP. Many vehicles. Link statistics and DroneBridge for ESP32 settings. |
| **RTK** | NTRIP client and u-blox base station. |
| **Flight review** | ArduPilot and PX4 logs as a report in the web browser: charts, GPS track, filter review with notch suggestions and MagFit. Prints to PDF. |
| **Tools** | MAVLink inspector, ADS-B traffic, offline maps, spoken announcements, diagnostic log and bug reports. |
| **Settings** | Dark, bright and glass theme, units, video link (RTP on UDP, OpenIPC, GStreamer) and flight defaults. |

## Screenshots

Push a heading to open or close its section.

<details open>
<summary><b>Fly view and vehicle windows</b></summary>
<br>

<table>
  <tr>
    <td width="50%"><img src="docs/screenshots/gps.jpg" alt="Vehicle GPS window with the fix and satellite graph"><br><sub><b>Vehicle GPS</b>: all GPS values, and a graph of the fix type and the satellites</sub></td>
    <td width="50%"><img src="docs/screenshots/radio.jpg" alt="Telemetry radio window with signal, noise, SNR, packets and loss, and their graphs"><br><sub><b>Telemetry radio</b>: signal, SNR, packets and loss of a DroneBridge ESP-NOW link</sub></td>
  </tr>
</table>

Click the GPS, Battery, Telemetry or RC link readout in the top bar to open its window.

</details>

<details>
<summary><b>Connections</b></summary>
<br>

<table>
  <tr>
    <td width="50%"><img src="docs/screenshots/links.jpg" alt="Connections: a table of the vehicle links with packets, loss and data rate"><br><sub><b>Vehicle links</b>: state, packets, loss and data rate of each link, each second</sub></td>
    <td width="50%"><img src="docs/screenshots/dronebridge.jpg" alt="Connections, Telemetry radios: the settings of a DroneBridge air unit"><br><sub><b>Telemetry radios</b>: the settings of a DroneBridge air unit, through the radio link</sub></td>
  </tr>
</table>

```mermaid
flowchart LR
    oxide["Oxide"]
    fc1["Flight controller"]
    gnd["DroneBridge ground unit"]
    air["DroneBridge air unit"]
    fc2["Flight controller"]
    sik["SiK radio pair"]
    fc3["Flight controller"]
    sim["SITL or OxideSim"]
    caster["NTRIP caster"]
    base["u-blox base station"]

    oxide <-->|USB| fc1
    oxide <-->|USB| gnd
    gnd <-.->|ESP-NOW| air
    air <-->|UART| fc2
    oxide <-->|USB| sik
    sik <-.->|radio| fc3
    oxide <-->|UDP or TCP| sim
    caster -->|RTCM| oxide
    base -->|RTCM| oxide

    classDef ground fill:#B34C2A,stroke:#B34C2A,color:#F7EDDC
    class oxide ground
```

Oxide sends the RTCM corrections to all vehicles. A telemetry radio adds its signal values (RADIO_STATUS) to the
link. Oxide shows them in the top bar and in the Telemetry radio window.

</details>

<details>
<summary><b>Setup</b></summary>
<br>

<table>
  <tr>
    <td width="50%"><img src="docs/screenshots/sensors.jpg" alt="Setup, Sensors: calibration and compasses"><br><sub><b>Sensors</b>: calibration and the compass list</sub></td>
    <td width="50%"><img src="docs/screenshots/firmware.jpg" alt="Setup, Firmware: installed and available versions"><br><sub><b>Firmware</b>: installed version, and the versions for the board</sub></td>
  </tr>
  <tr>
    <td><img src="docs/screenshots/osd.jpg" alt="Setup, OSD: layout editor with an HD OSD"><br><sub><b>OSD editor</b>: an HD MSP DisplayPort layout of a real vehicle</sub></td>
    <td><img src="docs/screenshots/esc.jpg" alt="Setup, ESC: the settings of four BLHeli_S ESCs"><br><sub><b>ESC</b>: four BLHeli_S 16.7 ESCs of a real vehicle, read through the pass-through</sub></td>
  </tr>
</table>

The ESC settings use the ArduPilot pass-through. Oxide does these steps:

```mermaid
flowchart TD
    check{"USB link to the flight controller?<br>Vehicle disarmed?<br>SERVO_BLH pass-through set?<br>Propellers removed?"}
    check -->|No| stop["Connect stays disabled"]
    check -->|Yes| connect["Connect: the telemetry pauses"]
    connect --> read["Read the settings of each ESC"]
    read --> edit["Edit"]
    edit --> backup["Save a backup of each ESC"]
    backup --> write["Write"]
    write --> verify["Read back and compare"]
    verify --> disconnect["Disconnect: the telemetry continues"]
```

</details>

<details>
<summary><b>Parameters and tools</b></summary>
<br>

<table>
  <tr>
    <td width="50%"><img src="docs/screenshots/params.jpg" alt="Parameters in groups by function"><br><sub><b>Parameters</b>: groups by function, with descriptions</sub></td>
    <td width="50%"><img src="docs/screenshots/inspector.jpg" alt="MAVLink inspector"><br><sub><b>MAVLink inspector</b>: all messages, with their rates</sub></td>
  </tr>
</table>

</details>

## Tests on real hardware

### Hardware

<details>
<summary>The test hardware</summary>
<br>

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

</details>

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

## Roadmap

The roadmap shows the features in the order of the work. [TODO.md](TODO.md) has the details of each item. The
order can change: tell us what you need in the [issues](https://github.com/Reutertu3/oxidegroundcontrol/issues).

```mermaid
flowchart LR
    ap["<b>Next</b><br>ArduPilot mode<br>and PX4 mode"]
    bf["<b>Next</b><br>Betaflight"]
    later["<b>Later</b><br>Tools, Plan<br>and macOS"]
    ap --> later
    bf --> later

    classDef next fill:#B34C2A,stroke:#B34C2A,color:#F7EDDC
    class ap,bf next
```

### Next: ArduPilot mode and PX4 mode

Oxide must replace Mission Planner for ArduPilot users. A mode for each autopilot selects the setup pages, the
parameter groups, the flight modes and the mission items of that autopilot.

- [ ] ArduPilot mission items: DO_JUMP, the conditional commands and splines
- [ ] MAVLink signing in Setup
- [ ] A log browser in the application: a chart of each field of a log
- [ ] ExpressLRS as a MAVLink link: a 460800 baud preset, and "DTR low" for TX modules on Windows
- [ ] Firmware for SiK radios
- [ ] AM32 ESCs with 128 KB flash (STM32G431)
- [ ] H.265 and RTSP video in the Windows package

### Next: Betaflight

Betaflight uses MSP for all of its configuration. Oxide already sends MSP to the flight controller for the ESC
pass-through, and many parts of Oxide apply to a Betaflight quad without large changes:

| Part | Oxide has | Betaflight needs |
| --- | --- | --- |
| Link | MSP v1 frames | MSP v2, and the status, attitude and battery messages |
| ESC | BLHeli 4-way pass-through (MSP 245): AM32, BLHeli_S and Bluejay | The same pass-through, without MAVLink before it |
| OSD | Layout editor for analogue, SD and HD MSP DisplayPort | The Betaflight OSD items and profiles |
| Logs | Flight review with the gyro spectrum and a notch suggestion | A decoder for Blackbox `.bbl` logs |
| Firmware | PX4 serial bootloader | STM32 DFU and the Betaflight cloud build |

The steps:

1. **Connect:** find Betaflight on USB. Show the status, the attitude, the battery and the arming flags, in words:
   why the quad does not arm.
2. **Backup:** a CLI window. Oxide saves a `diff all` before each write, and restores it with one click.
3. **ESC:** the ESC tab of Oxide through Betaflight.
4. **Setup:** ports, receiver, modes, PID and rates, filters, motor order and direction, VTX.
5. **Blackbox:** Blackbox logs in the flight review, with the filter review and the notch suggestion.
6. **Firmware:** flash a Betaflight cloud build through DFU.

INAV also uses MSP. It can follow when Betaflight operates.

### Later

- [ ] A macOS package
- [ ] A flight logbook from the downloaded logs: flight time and battery cycles for each vehicle
- [ ] Preflight checklists for each vehicle
- [ ] Remote ID: the status and the settings of OpenDroneID
- [ ] ArduPilot Lua scripts: edit, upload and start them through MAVLink FTP
- [ ] Corridor and structure scans in the Plan view
- [ ] Camera settings from the camera definition file, and more than one camera
- [ ] Formation flight without the ground station: a timetable in an ArduPilot Lua script
- [ ] OpenIPC: MAVLink to the vehicle (WFB-ng transmit path), a channel scan, and RTL8812EU adapters
- [ ] RTK base stations from Septentrio, Trimble and Quectel

## Download

Get the packages from the [releases](https://github.com/Reutertu3/oxidegroundcontrol/releases).

| Platform | Package | Video |
| --- | --- | --- |
| Linux (glibc 2.35 or newer) | `OxideGroundControl-<version>-x86_64.AppImage` | RTP/H.264 and H.265 on UDP, OpenIPC, all GStreamer sources |
| Windows 10 and 11 | `OxideGroundControl-<version>-x86_64-portable.exe`, one file, no installation | RTP/H.264 on UDP, OpenIPC H.264 with an RTL8812AU (WinUSB) |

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
`--no-default-features --features openh264` for the openh264 decoder (H.264 only, from RTP on UDP or OpenIPC).

### OpenIPC video

Oxide receives an OpenIPC camera with a Wi-Fi adapter in monitor mode. It does the work of `wfb_rx` (session key,
decryption, FEC) and decodes H.264 or H.265. There are two types of adapter in the list:

- **RTL8812AU on USB (built-in driver):** Oxide operates the adapter itself, on Linux and Windows. It needs no
  administrator rights after one preparation step:
  - Linux: select the adapter in Settings, Video, and push "Allow USB access…". After one administrator password
    prompt, Oxide writes `/etc/udev/rules.d/70-oxide-rtl8812au.rules`. The rule gives the user of the local session
    access to the adapter (`TAG+="uaccess"`, with systemd-logind or elogind). On a system without logind, change
    `TAG+="uaccess"` to `MODE="0666"` in that file: then all users get access.
    While Oxide receives, the kernel driver releases the adapter. It gets the adapter back when the video stops.
  - Windows: install the WinUSB driver for the adapter with [Zadig](https://zadig.akeo.ie/).
- **A network interface (Linux):** any adapter with a kernel driver that has monitor mode. Oxide asks for the
  administrator password and starts itself as root with `pkexec` only to set the adapter to monitor mode and to read
  its frames. NetworkManager stops to manage the adapter.

1. In Settings, Video, select "OpenIPC (WFB-ng)", the adapter, the channel and the bandwidth of the camera.
2. Keep the key field empty for the default OpenIPC key, or select the `gs.key` that pairs with the camera.
3. Push Apply, then Play (▶) in the video panel. Play asks for the administrator password only for a network interface.

Below the video, Oxide shows the codec, the picture size, the frame rate, the bit rate and, for OpenIPC, the signal
in dBm, the loss after FEC and the fragments that FEC put back. Settings, Video, Information turns this line off.

The MAVLink telemetry of the camera (WFB-ng radio port 16) goes to UDP port 14550 on this computer, where the
"UDP port 14550" link of Connections receives it. The link is receive only: Oxide shows the vehicle, but it cannot
send commands or read parameters through it. The camera sends MAVLink only with this setup:
- On the camera, in `/etc/wfb.yaml`: `router: mavfwd` and `serial:` the UART to the flight controller (for example
  `ttyS2`). Without `router`, OpenIPC uses msposd, which sends MSP for the OSD. Oxide does not forward MSP.
- On the flight controller: that serial port in MAVLink 2 at the baud rate of the camera (ArduPilot:
  `SERIALn_PROTOCOL` 2, `SERIALn_BAUD` 115).

[OPENIPC.md](OPENIPC.md) tells how the receive path operates and lists the errors and their causes.

The built-in driver is a port of the `rtw88` driver of Linux (BSD-3-Clause, [src/rtl8812au/](src/rtl8812au/)). It
includes the `rtw8812a_fw.bin` firmware of linux-firmware ([licence](assets/LICENCE.rtlwifi_firmware.txt)).
To make the release packages, refer to [packaging/README.md](packaging/README.md).

## Report a bug

1. In Settings, General, set "Record to a file" in the Diagnostic log row. Oxide then writes its log to the
   `logs` folder of its data folder (`~/.local/share/oxide-gcs` or `%APPDATA%\oxide-gcs`), also up to a crash.
2. Do the steps that cause the problem again.
3. Push "Save bug report…". The report has the version, the system, the links, the vehicles, the video state and the
   log. It has no passwords, and the user name is removed from the paths. Read it, then attach it to the issue.

"Show…" opens the log in a window, with a level filter and a text filter.

## Flight review

Open a log in Settings, General, Flight review, or in Setup, Logs, "Review a log file…". You can also drop a `.bin`
or `.ulg` file on the window. Oxide writes the report to the `reviews` folder of its data folder and opens it in
the web browser. The report has these parts:

| Part | Content |
| --- | --- |
| Summary | Firmware, hardware, duration, armed time, altitude, speed, distance, battery, vibration, GPS, messages |
| Flight modes | Each mode change; the modes are also coloured bands in the charts |
| GPS track | The path in metres from the first fix, north up. The report has no coordinates and no map tiles |
| Flight | Attitude, rates, altitude, climb rate, speed, throttle, battery, vibration, satellites, RC input, outputs. Setpoints are dashed. Move the pointer over a chart for the values |
| Filter review | The gyro noise spectrum while armed, the peaks, the filter parameters and a notch suggestion |
| MagFit | Compass 1 against the EKF earth field: the bias, the current interference, the error before and after, and new `COMPASS_*` values (ArduPilot) |
| Messages, parameters | All text messages and all parameters of the log |

For a good filter review, log the gyro before the filters at a high rate: on ArduPilot `INS_LOG_BAT_MASK = 1`
(batch sampler); on PX4 `SDLOG_PROFILE` with "high rate" or "raw FIFO". "Print or save as PDF" in the report makes
a PDF.

## Documentation

| File | Content |
| --- | --- |
| [CHANGELOG.md](CHANGELOG.md) | The changes in each release |
| [TODO.md](TODO.md) | Tests on real hardware and work that is not done |
| [DESIGN.md](DESIGN.md) | Fonts, colours and spacing of the interface |
| [OPENIPC.md](OPENIPC.md) | How Oxide receives OpenIPC: adapter paths, WFB-ng format, FEC, telemetry, diagrams |
| [testing/README.md](testing/README.md) | Automatic checks, UI screenshots and the safety rules for real vehicles |
| [AGENTS.md](AGENTS.md) | Rules for contributors and coding agents |

## Licence

Apache 2.0 or GPL v3, the same as QGroundControl. Refer to [COPYING.md](COPYING.md).
