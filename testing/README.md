# Testing, audits and checks

This file tells how to examine OxideGroundControl: the automatic checks, the UI and a real vehicle. The text follows
ASD-STE100 (Simplified Technical English).

| Script | What it does | Changes the vehicle |
| --- | --- | --- |
| [check.sh](check.sh) | Format, tests and clippy in the two build configurations | No |
| [setup.sh](setup.sh) | Installs pymavlink and pyserial in `.tools/venv` | No |
| [screenshot.sh](screenshot.sh) | Starts Oxide on a given screen and captures its window | No |
| [vehicle_report.py](vehicle_report.py) | Read-only report of a connected vehicle | No |
| [debug.sh](debug.sh) | Sends a command to a running debug build (`cargo run`) and prints the answer | No |
| `cargo test hardware::read_escs -- --ignored` | Reads the ESCs through the flight controller | No |
| `cargo test hardware::write_beep_volume -- --ignored` | Changes the beep volume of one ESC | Yes: one byte |
| `cargo test betaflight::hardware -- --ignored` | Identifies a Betaflight board, polls it, reads its ESCs | No |
| `OXIDE_ESC=2 cargo test hardware::dump_flash -- --ignored` | Reads the whole flash of one ESC into `esc-backups` | No |
| `OXIDE_CYCLES=5 cargo test hardware::msp_after_esc_sessions -- --ignored --nocapture` | Opens ESC sessions on a Betaflight board one after the other and shows how soon MSP and the pass-through operate again. Needs ESCs with power: without them the test does not end, and a stopped test leaves the board in the 4-way mode until it restarts | No |
| `OXIDE_DFU=read cargo test betaflight::hardware::dfu_read_only -- --ignored --nocapture` | Saves the Betaflight settings, restarts the board into DFU, reads the flash, then starts the firmware again | No: two restarts |
| `OXIDE_DFU=flash cargo test betaflight::hardware::flash_stable -- --ignored --nocapture` | Flashes the newest Betaflight Stable with the options of the board, as the Firmware tab does (settings backup first) | **Yes: the firmware** |
| `cargo test betaflight::hardware::read_all_settings -- --ignored --nocapture` | Reads all settings with the CLI and measures when MSP answers again | No: Betaflight before 4.5.4 restarts |
| `OXIDE_WRITE=settings cargo test betaflight::hardware::write_setting_and_mode_and_back -- --ignored --nocapture` | Changes gyro_calib_duration by 5 and back, and adds a BEEPER range on AUX 4 and removes it; each step read back | **Yes, then back:** restarts |
| `OXIDE_CAL=acc cargo test betaflight::hardware::calibrate_level -- --ignored --nocapture` | Calibrates the accelerometer of a Betaflight board that is level and still | **Yes: the calibration** |
| `OXIDE_WRITE=restore-tags OXIDE_HEX=<file> OXIDE_ESC=1 cargo test hardware::restore_tags -- --ignored` | Saves the whole flash, then puts the tags of a BLHeli_S release file back into one ESC | **Yes** |
| `OXIDE_WRITE=flash OXIDE_HEX=<file> OXIDE_ESC=1 cargo test hardware::flash_firmware -- --ignored` | Saves the whole flash, then flashes a BLHeli_S or Bluejay file into one ESC | **Yes: the firmware** |
| `OXIDE_WFB=usb:3-2.4.1:161 cargo test wfb::tests::receive_on_hardware -- --ignored --nocapture` | Receives an OpenIPC camera for 30 s with the built-in RTL8812AU driver (the USB port as in Settings; needs the udev rule of the README) | No |
| `APPIMAGE=$PWD/target/debug/oxide-gcs OXIDE_WFB=wlan1:161 cargo test wfb::tests::receive_on_hardware -- --ignored --nocapture` | Receives an OpenIPC camera for 30 s through the kernel driver (polkit password, adapter to monitor mode). Run `cargo build` first. | No |
| `cargo test video::tests::gpu_scale_on_hardware -- --ignored` | Decodes a VA-API test stream through the video pipeline and checks the GPU scale to the drawn width and no copy for a hidden video (needs VA-API) | No |
| `OXIDE_RADIO_PORT=/dev/ttyACM0 cargo test dronebridge_write_on_hardware -- --ignored` | Changes RADIO_RSSI_DBM of each DroneBridge unit and writes the old value back | Yes, then back |

## Debug socket

A debug build (`cargo run`, not `--release`) opens the Unix socket `$XDG_RUNTIME_DIR/oxide-gcs-debug.sock`. The
UI thread does each command in its next frame. Use it to examine an instance that runs, also one that the user
started:

| Command | What it does |
| --- | --- |
| `testing/debug.sh video` | The video link, its status and error, the RTP, picture and WFB-ng counters, the adapter receive counter |
| `testing/debug.sh apply` | Starts the video again with the saved settings (OpenIPC with a kernel driver: waits for Start) |
| `testing/debug.sh start`, `stop` | Pushes Start or Stop of the video panel (OpenIPC with a kernel driver: polkit password) |
| `testing/debug.sh maximize`, `restore`, `detach`, `attach` | Changes the video panel as the buttons do; `detach messages` and `attach messages` change the messages panel |
| `testing/debug.sh log` | Opens or closes the diagnostic log window |
| `testing/debug.sh view NAME` | Shows the view `fly`, `plan`, `setup`, `parameters` or `settings`; `hardware` shows Setup, Optional hardware, `osd` shows Setup, OSD, `radio`, `modes`, `tuning`, `ports`, `configuration`, `power`, `safety`, `motors`, `vtx`, `logs` and `firmware` the Setup tab of that name |
| `testing/debug.sh refresh` | Reads all parameters of the active vehicle again, as Refresh does. A Betaflight board before 4.5.4 restarts after it |
| `testing/debug.sh review PATH` | Makes the flight review of the log at PATH and opens it, as a dropped file does. Set `BROWSER=true` before `cargo run` to not open a browser |
| `testing/debug.sh screenshot [PATH]` | Saves the window as PNG (default: `$XDG_RUNTIME_DIR/oxide-gcs-screenshot.png`) |

A second instance takes the socket from the first. Release builds have no socket.

## Safety rules

- Do not write parameters, ESC settings or firmware to a vehicle without a clear request of the owner for that
  write.
- Do not arm a vehicle. Remove the propellers before a test with motors.
- Do not show passwords. The NTRIP password is in `~/.local/share/oxide-gcs/app.ron`. If you must show the settings,
  replace the password with stars.
- Do not put a real home position, user name or password into a test fixture or into a commit.
- A serial port has one user. Close Oxide before you use `vehicle_report.py`, and stop the report before you start
  Oxide.
- Do not stop an Oxide instance that the user started.

## 1. Automatic checks

Do these checks before each commit:

```sh
testing/check.sh
```

Add a test for each protocol or parser change. The parsers of vehicle data use real data as fixtures:

| Fixture | Source | Test |
| --- | --- | --- |
| `src/testdata/sapos_*.rtcm` | SAPOS NRW, VRS_3_4G_NW and MAC_3_2G_NW, GGA at 51.2 N 7.0 E | `rtcm::tests` |
| `REAL_ESC` in `src/esc.rs` | AM32 settings of the test drone | `esc::tests` |

To capture a new RTCM fixture, connect to the caster with a GGA position that is not the home of a person. Keep
one frame for each message type.

## 2. The UI

[OxideSim](https://github.com/Reutertu3/oxidesim) (`../OxideSim`) gives a simulated vehicle for UI changes.

An agent cannot click in the app on KDE Wayland: KWin does not let `xdotool` move the pointer. A capture of the
active window (`spectacle -a`) can show other windows of the user. Thus `screenshot.sh` does these steps:

1. It sets start values in `App::new` (`src/ui/mod.rs`), builds Oxide, and puts the file back at once.
2. It starts Oxide on XWayland, so that the window has an X11 window ID.
3. It sets the window size to 1440 × 900, waits, and captures only this window with `ffmpeg -f x11grab -window_id`.
4. It stops Oxide, and puts back the settings file. Oxide saves a `--link` in its settings.

Examples:

```sh
testing/screenshot.sh /tmp/fly.png --link serial:/dev/ttyACM0:115200 --wait 10
testing/screenshot.sh /tmp/gps.png view=View::Settings settings_tab=settings::Tab::Gps
testing/screenshot.sh /tmp/ntrip.png show_links=true links_tab=links::LinksTab::Ntrip
testing/screenshot.sh /tmp/params.png view=View::Params --link serial:/dev/ttyACM0:115200 --wait 25
```

Keep the screenshots in a temporary folder, and delete them after the check.

Examine each screen for these faults:

- The width of a panel or a window changes with the tab.
- A window goes over the edge of the screen and does not scroll.
- Text goes over its frame, or two labels are on top of each other.
- A value that the vehicle does not know shows as a number (for example HDOP 99.99 or an accuracy of 4294967 m).
- A text tells about a chart that is not there.

## 3. A real vehicle

Install the tools one time:

```sh
testing/setup.sh
```

Get a read-only report of the vehicle on USB:

```sh
.tools/venv/bin/python testing/vehicle_report.py              # the first /dev/serial/by-id/*ArduPilot*
.tools/venv/bin/python testing/vehicle_report.py /dev/ttyACM0 --seconds 15 --params GPS1_TYPE,GPS_INJECT_TO
```

The report gives the message rates, the firmware version, GPS_RAW_INT, the GPS messages that the autopilot sends,
the sensors that are enabled but not healthy, and some parameters. Compare the report with what Oxide shows
(`screenshot.sh --link serial:...`).

Known behaviour of ArduPilot 4.7 that Oxide must accept:

- Without a fix, GPS_RAW_INT has `eph` 9999, `h_acc` and `v_acc` 4294967295 (unknown), and a position that is not
  correct. GLOBAL_POSITION_INT has latitude and longitude 0. Oxide uses only GLOBAL_POSITION_INT for the position.
- ArduPilot does not send GPS_STATUS. Thus Oxide cannot show the signal of the vehicle satellites.
- Since 4.6, the GPS parameters are `GPS1_*` and `GPS2_*`. Before, they were `GPS_TYPE`, `GPS_TYPE2` and others.
  Oxide must know the two names.
- On USB without a battery, the voltage is 0 V, and the pre-arm check "Battery 1 below minimum arming voltage" is
  correct.
- ArduPilot sends the parameter list (PARAM_REQUEST_LIST) at the rate of `SRn_PARAMS` of the port (4.7 and later:
  `MAVn_PARAMS`, numbered from 1). Each second it sends only one TX buffer of parameters (about 50 on USB). With
  `SR0_PARAMS` = 1 (JHEMCU H743HD, ArduCopter 4.6.2), 1253 parameters
  took 62 s. The baud rate and `REQUEST_DATA_STREAM` (MAV_DATA_STREAM_ALL does not set the parameter stream) have
  no effect. Thus, before the list, Oxide sends `MAV_CMD_SET_MESSAGE_INTERVAL` for PARAM_VALUE (ID 22) at
  10 000 µs (100 Hz): the download then takes 1.5 s. The vehicle does not store this interval; a reboot sets it
  back to `SRn_PARAMS` or `MAVn_PARAMS`. Do not remove this request (`ParamStore::request_all` in `src/params.rs`).

### ESC checks (BLHeli pass-through)

The ESCs must have power from the battery. Close Oxide: the tests open the serial port. `OXIDE_PORT` selects the
port; the default is the first ArduPilot or PX4 board in `/dev/serial/by-id`.

Read all ESCs two times, and make sure that the values are valid and that MAVLink comes back after the session:

```sh
cargo test hardware::read_escs -- --ignored --nocapture
```

Change only the beep volume of one ESC (AM32 0 to 11, BLHeli_S 1 to 255, Bluejay 0 to 255). The test saves a configuration file of all ESCs and a backup of
the ESC in `~/.local/share/oxide-gcs/esc-backups` before the write. After the write, it reads all ESCs again and
makes sure that only this byte changed. Write the old value back after the check:

```sh
OXIDE_ESC=4 OXIDE_ESC_VOLUME=6 cargo test hardware::write_beep_volume -- --ignored --nocapture
OXIDE_ESC=4 OXIDE_ESC_VOLUME=4 cargo test hardware::write_beep_volume -- --ignored --nocapture
```

Run one hardware test at a time. If ESC 1 refuses (code 15), run the test again: refer to TODO.md, section 1.6.1.

A Betaflight board: identify it, poll it for 2 s and read the ESCs. The test only reads, and it sends no MAVLink:

```sh
cargo test betaflight::hardware -- --ignored --nocapture
```
Do the other hardware steps in [TODO.md](../TODO.md), section 1.6.1.

### NTRIP checks

1. Connect to the caster in Connections, NTRIP tab.
2. A virtual reference station (VRS) sends data only after a GGA position. Without a vehicle position, set the
   fallback position.
3. Make sure that the station lines and the satellite chart show, and that the map shows the symbols R, P, G (and C
   after "List mountpoints").
4. With a vehicle on the link, the RTCM data goes to the vehicle as GPS_RTCM_DATA. The `GPS_INJECT_TO` parameter
   (127: all GPS) tells which GPS gets it.
