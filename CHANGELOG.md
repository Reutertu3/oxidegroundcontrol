# Changelog

All important changes to OxideGroundControl are in this file. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/). The version numbers follow
[Semantic Versioning](https://semver.org/). The text follows ASD-STE100 (Simplified Technical English).

## [Unreleased]

## [0.5.1] - 2026-12-12

### Changed
- **Betaflight:** Oxide reads the settings only when a view needs them (Parameters, or a Setup tab with settings),
  not at the connection. After the CLI, Betaflight does not arm until it restarts ("CLI open").

### Fixed
- **Betaflight:** The settings read lost a part of the PID and rate profile settings: a comment line of `dump all`
  at the end of a USB packet looked like the prompt of the CLI.
- **Betaflight:** A link with a `/dev/serial/by-id` name did not find the Betaflight board: Oxide sent MAVLink to it
  and did not ask for MSP.
- **Betaflight 2026.6 and later:** The Ports tab and the features showed nothing, because the CLI now names the
  ports (`serial UART1 ...`) and gives the features in one list. The PID table shows D max (`d_max_*`) of
  2025.12 and later, and no empty D min column.
- **Betaflight firmware:** The flash stopped with "No access to the DFU bootloader" when udev was slow to give the
  access to the new bootloader device. Oxide now tries again until the search time ends.

## [0.5.0] - 2026-12-12

**Untested:** The Betaflight support and the ESC firmware flash are untested. Use them at your own risk, with the
propellers removed.

### Added
- **Betaflight (experimental):** A Betaflight flight controller on USB shows as a vehicle,
  with the attitude, the battery and the armed state from MSP. Setup shows the Summary and the ESC tab: the ESC
  settings use the pass-through of Betaflight (MSP SET_PASSTHROUGH and the 4-way interface).
- **ESC firmware (highly experimental, dangerous):** A new tab in Setup flashes BLHeli_S and Bluejay release files
  (.hex) into SiLabs ESCs (EFM8) through ArduPilot or Betaflight. Oxide saves the whole flash first, and flashes only
  a file whose layout and MCU tags agree with the ESC. The flash follows the order of the ESC configurator, which
  keeps the bootloader reachable after an interrupted flash, except in two short windows. The settings go back to
  the defaults of the firmware.

- **Betaflight firmware (experimental):** The Firmware tab flashes Betaflight over the STM32 DFU bootloader. For a
  connected board, Oxide reads the target and the build options of its firmware, shows the Stable and Beta releases
  of the Betaflight build server for that target, and has the server build the release with the same options.
  Before the flash, Oxide saves the settings (CLI `diff all`) in `betaflight-backups`, then restarts the board into
  DFU. The flash erases only the pages of the firmware, so the settings stay, and reads all data back. A local .hex
  file is also possible; Oxide refuses a file without the name of the connected board.

- **Betaflight settings:** The Parameters view shows the settings of a Betaflight board (CLI `get`): numbers with
  their range, selection lists, the default when a value is not the default, and the PID and rate profile in use.
  A write sends the changed settings with CLI `set`, shows each value that the board did not accept, then saves
  them; the board restarts. Save to file writes CLI `set` lines; Load from file reads them, also from a `diff all`
  backup, and compares them with the board. Betaflight 4.5.4 and 2025.12 or later read the settings at connection;
  an older Betaflight reads them only with Refresh, because it restarts after the CLI.

- **Betaflight setup:** New Setup tabs for a Betaflight board, all on its CLI settings: Tuning (PIDs of the active
  profile, simplified tuning sliders, rates with a preview of the curves of all rate types, filters), Ports (the
  functions and baud rates of each serial port), Configuration (features, motor protocol, board alignment), Power
  (battery meters, with the live values for calibration) and Safety (failsafe and GPS Rescue). A change of a
  simplified tuning slider applies the sliders to the PIDs and filters before the save. Before the save, Oxide
  reads all settings again: each change shows as written only when the board has the new value. The ports and
  features are parameters too (`serial_<port>_<field>`, `feature_<name>`), so files and `diff all` backups load
  them.

- **Betaflight OSD:** The OSD tab of a Betaflight board shows the elements (`osd_*_pos`) on a preview of the screen
  (HD 53 × 20, PAL 30 × 16 or NTSC 30 × 13 cells). Drag an element to move it; a check box shows or hides it in
  the active OSD profile. The tab also has the OSD profile, the video system, the DisplayPort device, the units
  and the warnings (`osd_warn_bitmask`, with the bit order of the firmware version).

- **Betaflight VTX:** The VTX tab sets the band, the channel and the power of the video transmitter, with the
  names, frequencies and power labels of the VTX table of the board (CLI `vtxtable`), the frequency without a band,
  the pit mode frequency and the low power while disarmed.

- **Betaflight profiles, arrays and texts:** The Parameters view has the PID and rate profiles that are not in use
  (`name@N`, from CLI `dump all`) and the selection of the profiles in use (`pid_profile`, `rate_profile`, also in
  Setup, Tuning). An array setting gives one parameter for each element (`acc_calibration[0]` to `[3]`). Setup,
  Configuration writes the text settings, such as the craft name and the pilot name. Files and `diff all` backups
  load all of these.
- **Betaflight mode logic and adjustments:** Setup, Flight modes sets the logic of a mode with more than one range
  (OR or AND), links a mode to another mode, and edits the adjustment ranges: while a channel is in a range, a
  second channel changes a setting in flight, such as the rate profile.
- **Betaflight mixer and arming:** Setup, Motors sets the frame (CLI `mixer`), the mixer type and the motor order
  (`motor_output_reordering`). Setup, Summary and the Fly view show why a disarmed Betaflight board does not arm
  (the arming flags of MSP_STATUS), or that it is ready to arm.
- **Betaflight firmware versions and options:** The Firmware tab can build each version that the build server has
  for the board, also older ones, and shows the build options of that version, preselected from the firmware on
  the board.
- **Betaflight backup restore:** Load from file of a `diff all` backup also offers the lines that are not settings
  (`aux`, `adjrange`, `map`, `led`, `color`, `vtxtable`, `rxrange`, `beeper`, `mmix` and others): Oxide writes
  them and saves.
- **Betaflight Blackbox:** The Logs tab of a Betaflight board shows the flash and the SD card. It downloads the logs
  in the flash into a `.bbl` file (MSP_DATAFLASH_READ), erases the flash, and restarts the board as a USB drive for
  the logs on an SD card. It also has the Blackbox settings (device, sample rate, logging, debug values).
- **Flight review of Blackbox logs:** The flight review reads Betaflight Blackbox logs (`.bbl`, `.bfl`, data
  version 2): the gyro rates with their setpoints, battery, RC commands, motors, GPS track, the armed time and the
  modes, events, and the filter review of the gyro with the filter settings of the log header.
- **Betaflight motor test:** Setup, Motors turns one motor or all while its button is held, up to 20 % throttle,
  after the check box "The propellers are off". The board thread stops the motors 0.3 s after the last request.

- **Betaflight radio and modes:** Setup, Radio shows the channels of a Betaflight board live with their names
  (roll, pitch, yaw, throttle, AUX) and sets the channel map (AETR1234 or TAER1234). Setup, Flight modes shows each
  mode with its ranges on the AUX channels: a bar with the range and the live channel value, and the mode name in
  green while the mode is on. The ranges can be added, changed and removed; Save writes them with MSP and saves
  them without a restart. The board must be disarmed.

- **Betaflight sensors:** Setup, Sensors shows the sensors that a Betaflight board found (gyro, accelerometer,
  compass, barometer, GPS, rangefinder) with live values, and calibrates the accelerometer and the compass. The
  barometer altitude, the GPS position and satellites, the rangefinder, the RC channels and the CPU load go to the
  same places as for ArduPilot: with a GPS fix, the vehicle shows on the map.

### Changed
- **Betaflight:** Oxide sends no MAVLink to the port of a Betaflight board.
- **Betaflight:** The board name shows as "Betaflight target". It is the board configuration in the firmware: a copy
  of a board often uses the target of the original (for example an F4 V3S Plus with OMNIBUSF4SD).
- **Betaflight:** The version of Betaflight 2025.12 and later shows as the release name (2026.6.2). Over MSP the
  firmware sends 26.6.2.
- **ESC settings:** Oxide changes no ESC settings until all ESCs are read and have the same firmware, version and
  settings layout. A setting can have the same position and name in two firmwares, but another meaning. The ESC tab
  tells which ESC has which firmware, and the ESC firmware tab tells which ESCs still need the file.

### Fixed
- **Betaflight:** The pitch showed reversed. Betaflight sends positive pitch for nose down, MAVLink for nose up.
- **ESC settings:** On a Betaflight board, a new ESC session just after the previous one sometimes failed at once
  with "Operation timed out". For up to 1 s after a session the board does not read USB. Oxide now tries again for
  up to 10 s, and when the board does not read USB, the message tells you to wait and try again.
- **ESC settings:** Before the end of a session, Oxide resets each ESC that it connected to, as the ESC configurators
  do. Before, the ESCs stayed in their bootloader and got the motor signal as bootloader input. On a Betaflight
  board this probably erased the layout tags of four BLHeli_S ESCs.
- **ESC settings:** The session waits 4 s with idle signal lines before it connects to the first ESC. Before, the
  first ESC often refused: the connect tries kept its firmware from going to the bootloader.
- **ESC settings:** A BLHeli_S or Bluejay settings write failed with "no answer" on a Betaflight board. Betaflight
  answers a page erase with the page address, and Oxide ignored that answer.
- **Autoconnect:** A flight controller port that autoconnect opens gets no MAVLink before MAVLink comes in from it.
  Betaflight takes some bytes of a MAVLink frame as commands: `#` opens its CLI and `R` restarts it in its
  bootloader. A port without MAVLink for 3 s gets one MSP request; a port that is not Betaflight then gets MAVLink,
  for example PX4 with `SYS_USB_AUTO` = 1, which starts MAVLink only when MAVLink comes in.

## [0.4.2] - 2026-12-12

### Fixed
- **AppImage:** The AppImage did not start on a system without libxkbcommon-x11 ("Library libxkbcommon-x11.so could
  not be loaded"). It now contains the libraries that the window code loads at run time: libxkbcommon,
  libxkbcommon-x11, libwayland-cursor, libXcursor, libXi and libXrandr.

## [0.4.1] - 2026-12-08

### Added
- **Fly:** The Messages panel can go into its own window of the system, as the video can. It stays open in all
  views; Attach or closing the window puts it back.

- **Diagnostic log:** Oxide logs the link changes, the vehicle messages, the video events and the warnings of its
  libraries. Settings, General, Diagnostic log: "Show…" opens the log with level and text filters, "Record to a
  file" writes it to the `logs` folder (also the last lines before a crash), "Save bug report…" writes one text
  file with the version, the system, the links, the vehicles, the video state and the log, without passwords.
- **Flight review:** Oxide reads ArduPilot DataFlash (`.bin`) and PX4 ULog (`.ulg`) logs and writes a report as one
  HTML file that opens in the web browser. The report has a summary, the flight modes, the GPS track, charts of
  attitude, rates, altitude, speed, throttle, battery, vibration, RC input and outputs with their setpoints, all
  messages and all parameters. "Print or save as PDF" makes a PDF. The report loads nothing from the network.
  Open it from Settings, General, Flight review, from Setup, Logs, "Review a log file…", or drop a log on the
  window.
- **Filter review:** The report has the gyro noise spectrum while armed (Welch's method), from the best source in
  the log (ArduPilot batch sampler or raw IMU log; PX4 `sensor_gyro_fifo`), the strongest peaks, the filter
  parameters and a suggestion for the harmonic notch (ArduPilot) or the static or dynamic notch (PX4).
- **MagFit:** The report compares compass 1 with the earth field of the EKF in the body frame and finds the bias
  and the part from the battery current. For ArduPilot it gives new `COMPASS_OFS_*` and `COMPASS_MOT_*` values.
- **Setup, Optional hardware:** Rangefinder, airspeed and optical flow settings for ArduPilot and PX4, with the
  live distance, airspeed and flow quality.
- **Setup:** A parameter row without its own list shows the value names of the parameter documentation in a
  selection list (for example the sensor types). A parameter with a range keeps the number field.
- **Glass theme:** Settings, General, Theme, Glass: translucent panels over the map with a cool tint, light edges,
  soft shadows and round corners, and a blue accent. All text keeps a contrast of 4.5:1 or more, also over a white
  map tile. No blur: a blur would render the page a second time in each frame.

### Changed
- **Fly:** The Messages and Camera panels use the icon buttons of the Video panel for Hide, Show, Expand and
  Shrink.
- **Fly:** The command panel is smaller: Takeoff alt on top, then Arm and Takeoff, Land and Return in two
  columns. A click on the Camera title shows or hides the camera controls.
- **Vehicle commands:** The confirm step shows "Confirm?". The tooltip names the command.

- **Video:** The decoder scales the picture to the size on the screen (on the GPU with VA-API) and does not copy
  a picture while the video is not visible (panel minimized, other view). 1080p60 H.265 in the video panel: 22 %
  of one CPU core in place of 36 % (release build, VA-API).
- **Video:** The info line shows only when there is a stream or a signal.
- **Windows (openh264):** No conversion of a picture while the video is not visible.

### Fixed
- **OSD editor:** With an OpenIPC video link, the preview shows the 53 × 20 cells of the video, with the 50 × 18
  ArduPilot grid at the top left. Before, the grid filled the frame, and items on the right showed past the edge while
  the video showed them with 2 free columns. The preview also packs decimal points as ArduPilot does with
  OSD_OPTIONS bit 0.
- **Video:** The detached video window stays open in all views. Before, it closed when you opened a view other than Fly.

- **Video:** After some changes of the stream (seen for 4:2:0 to 4:4:4), the VA-API decoder failed on each picture
  and the video stayed frozen. Oxide now makes the decoder again when it gives no picture for 2 s.

## [0.4.0] - 2026-12-08

### Added

- **Video, OpenIPC:** Oxide receives an OpenIPC camera directly, without wfb-ng or Aviateur. Select "OpenIPC
  (WFB-ng)" in Settings, Video, then the Wi-Fi adapter (RTL8812AU or equivalent), the channel and the bandwidth.
  The default key of the OpenIPC firmware is included; a different `gs.key` can be selected. An RTL8812AU on USB
  operates through a driver in Oxide, on Linux and on Windows (with WinUSB), without administrator rights. On
  Linux, "Allow USB access…" installs the necessary udev rule once. On Linux, an adapter with a kernel driver also operates: Oxide asks for the administrator
  password (polkit) to set it to monitor mode. This link does not start with the app: push Play in the video
  panel.
- **Video:** RTP on UDP also decodes H.265. Oxide finds the codec in the stream.
- **Debug builds:** A Unix socket to examine and drive a running instance (`testing/debug.sh`, refer to
  testing/README.md).
- **Video:** "Maximize" in the video panel shows the video over the whole window. Restore or Esc go back.
- **Video:** "Detach" shows the video in its own window. Attach, or closing that window, puts it back into the panel.
- **Video, OpenIPC:** The MAVLink telemetry of the camera goes to UDP port 14550 (Settings, Video, Telemetry), so
  the vehicle shows in Oxide. Receive only.
- **Video:** A line below the video shows the codec, the picture size, the frame rate and the bit rate. For OpenIPC
  it also shows the signal in dBm and the loss after FEC, in the colour of their quality. Settings, Video,
  Information turns it off.
- **Video, OpenIPC:** The built-in RTL8812AU driver sets its receiver gain from the false alarms, as rtw88 does
  (dynamic initial gain).
- **Video:** Play and Stop in the video panel. GStreamer uses a hardware decoder (VA-API, NVIDIA, Direct3D,
  VideoToolbox) before the software decoder when its plugin is installed, for example `gst-plugin-va` on Arch.

### Changed

- **Settings, Video:** No Default button. Apply is available only when a setting is changed. The help texts are
  tooltips. Settings, Video shows if the camera sends no telemetry or telemetry that is not MAVLink.
- **Video, OpenIPC:** Only MAVLink goes to the telemetry port. msposd (the default router of OpenIPC) sends MSP on the
  same radio port.
- **Settings, Video:** The video link is a selection: RTP on UDP (with the port), OpenIPC or a GStreamer pipeline.
  A video source that was set in an earlier version is not kept.

### Fixed

- **Video:** At high bit rates, the receiver lost packets while a picture was converted for the screen; H.265 then
  showed grey areas. The conversion now runs without a lock and in its own thread.
- **Video:** With a VA-API decoder, the conversion to RGBA ran on the CPU and read each picture back from video
  memory (1.8 cores for 1080p60 H.265). The GPU now converts the picture (`vapostproc`). Oxide then uses about half
  of one core for 1080p60.
- **Video:** A 1080p video showed only about 17 of 60 pictures per second in a debug build. The copy of each
  picture went pixel by pixel (50 ms); it now copies each row (less than 1 ms).
- **Video:** After an error (for example, a cancelled password prompt or no USB access), the video panel showed Stop
  and the first click did not start the link again. An error now stops the video, and Play starts it again.

## [0.3.4] - 2026-12-07

### Added

- **Telemetry radio:** The signal, remote signal, SNR and remote SNR values have the colour of their quality: green
  for good, yellow for weak, red for bad. A ribbon next to each value shows the three ranges and a mark at the value.
  The tooltip of the ribbon gives the limits. The limits are different for DroneBridge, SiK and ExpressLRS.
- **RC link:** A new readout in the top bar and a window, from the RC_CHANNELS RSSI and the RC receiver state of
  SYS_STATUS. The readout shows Failsafe when the autopilot is in RC failsafe. The window shows the RSSI or the
  link quality with its quality ribbon, the channel count, the RSSI source, a graph of the last 5 minutes and, for
  CRSF and ExpressLRS, the packet and telemetry rates from the ArduPilot message after an RF mode change.

### Changed

- **Top bar:** The telemetry radio readout has the caption Telemetry, not Radio. It has the colour of the signal.

### Fixed

- **Setup, Motors:** A second slider or Test button could start another motor while one turned. ArduCopter then
  changed the motor of the running test, but kept the last output of the first motor: it continued to turn while
  its slider showed zero. Now only the turning motor has enabled controls. Stop, a slider at zero and the
  propeller check box send zero throttle, so the motor stops at once and not when its test times out.

## [0.3.3] - 2026-12-07

### Added

- **Telemetry radio:** The version of a DroneBridge unit (2.2.0 and later) from AUTOPILOT_VERSION, in the unit names
  and the window title. The build number is in the tooltip.
- **Telemetry radio:** The RADIO_STATUS of an ExpressLRS receiver in MAVLink mode: link quality, uplink RSSI and SNR.
  A radio without HEARTBEAT is a SiK radio when its system ID is 51, else an ExpressLRS receiver.

### Changed

- **Connections, Telemetry radios:** Signal and Settings buttons beside the unit dropdown show the signal or the
  settings of the unit, so that each fits in the window. A unit without RADIO_STATUS shows no empty signal graph.
  A SiK radio or an ExpressLRS receiver shows that it has no settings, without a Read again button.

### Fixed

- **Telemetry radio:** The messages of a telemetry radio (component 68) went also to the command, calibration, log
  and transfer handlers of the vehicle with the same system ID, for example a DroneBridge air unit.

## [0.3.2] - 2026-12-07

### Added

- **Setup, ESC:** Each ESC setting has a tooltip on its name, on its "(?)" mark and on its control. The tooltip
  tells what the setting does and when to change it.
- **Setup, ESC:** A note tells when the selected ESCs have no settings in common (different firmware).
- **Connections, Telemetry radios:** Read and write the settings of DroneBridge for ESP32 units through MAVLink
  (component 68): mode, Wi-Fi channel, antenna, serial port, packet size and others, with a tooltip for each setting.
  A dropdown selects the unit: the ground unit and the air unit over the radio. A setting that can stop the link
  needs a second push of Write. Tested: the read and write of a ground and an air unit with DroneBridge 2.2.0.
- **Telemetry radio:** Signal, remote signal, noise, SNR and receive errors from RADIO_STATUS (DroneBridge in dBm or
  percent, SiK radios), and the packet rate, loss and data rate of the link. Graphs show the signal, the packets
  and the loss of the last 5 minutes. The Radio and Link loss readouts in the top bar open the Telemetry radio
  window. The same values are in Connections, Telemetry radios. A SiK radio shows from its RADIO_STATUS alone.

### Changed

- **Connections:** The window has the title "Connections", as its button. Vehicle links is a table with the packets,
  the loss of the last 10 s and the data rate of each link each second. The totals are in the tooltips.

### Fixed

- **Connections:** The link loss counted the old data that a device sends first when its port opens (for example a
  DroneBridge ground unit): the jump from that data to the live data looked like lost messages, up to 30 % in the
  first second. Gaps in the first 2 s after the port opens are not counted.
- **Setup, ESC:** Connect is possible only when the vehicle link is the USB port of the flight controller. Before,
  any serial link was accepted, also a telemetry radio such as a DroneBridge ground unit on USB.
- **Parameters:** A PARAM_VALUE from another component of the vehicle system, for example a DroneBridge air unit,
  went into the parameter list of the autopilot. Oxide now uses only the parameters of the autopilot component.

## [0.3.1] - 2026-12-07

### Added

- **Setup, ESC:** Bluejay ESCs (settings layouts 204 to 209, Bluejay 0.15 to 0.22): read, edit and write the
  settings of the ESC configurator, with the direction and the LED colour of each ESC, the PWM frequency of
  Bluejay 0.22 (24, 48, 96 kHz or dynamic, with its two thresholds), and the startup melody in the tune editor. An
  empty melody makes Bluejay play no melody. The settings address comes from the chip (EFM8BB51: 0x3000). Not
  tested on hardware.

## [0.3.0] - 2026-12-07

### Added

- **Setup, ESC:** BLHeli_S ESCs (SiLabs EFM8, settings layout 33): read, edit and write the settings of the
  BLHeli_S configurators, with the direction of each ESC. A write erases only the settings page, and only when the
  rest of the page is empty. Tested on four C_H_15 ESCs with BLHeli_S 16.7. Bluejay ESCs show
  with their name and are read-only.

### Fixed

- **Setup, ESC:** When Oxide closed while the ESCs were connected, the flight controller stayed in the
  pass-through and sent no MAVLink until a power cycle. Oxide now ends the ESC session before it closes the link,
  also when you disconnect the link or start a firmware flash.
- **Setup, ESC:** An edit of more than one ESC with AM32 and BLHeli_S at the same time could write a value to a
  different setting, because the two firmwares use the same offsets for different settings. Oxide now shows only
  the settings that have the same offset and name on all selected ESCs.

## [0.2.7] - 2026-12-07

### Added

- **Fly, Messages:** The "Time" toggle shows the local time of each message.

### Fixed

- **Connections:** A USB interface that takes no data (for example the second USB port of an ArduPilot board
  without a protocol) made the connection manager slow: Ignore and Disconnect did nothing for a long time, and
  Oxide needed 30 s to close. A serial write now waits at most 5 ms, and the close discards the unsent data.
- **Connections:** A manual serial link opens again when its device comes back with another port name, for
  example ttyACM1 after a firmware flash. The link finds the device by its USB serial number and interface.
- **Connections:** A USB device that stopped taking data blocked the link manager. Connect and Ignore then did
  nothing. Oxide no longer waits for a serial port to send its data.
- **Parameters:** ArduPilot sends the parameter list at the `SRn_PARAMS` rate (`MAVn_PARAMS` since 4.7), often 1 Hz. Oxide now asks for the
  list at 100 Hz: 1253 parameters in 1.5 s instead of 62 s on USB. The rate is not stored on the vehicle.

## [0.2.6] - 2026-12-06

### Added

- **Vehicle GPS:** A graph of the fix type and the satellite count over the last 2 h.
- **Setup, Firmware:** The tab shows the flight controller, the installed firmware and the Stable and Beta versions on the release
  server, for the board of the connected vehicle, with a mark when a version is newer than the installed one.
  ArduPilot versions come from the ArduPilot firmware list, PX4 versions from the PX4 releases on GitHub.
- **RTK:** A note in the NTRIP tab and in the GPS window when the corrections cannot give an RTK fix: at once
  when the receiver has no RTK (for example the u-blox M10), else after 3 min of correction data without RTK float
  or RTK fixed.
- **Parameters:** "Load from file…" first compares the file with the vehicle. A list shows each value that is
  different, with the value of the vehicle and of the file. Only the selected values become changes. The list also
  gives the parameters that the vehicle does not have and the values that do not fit their type.
- **Parameters, PX4:** The parameter documentation also comes from a web server (`https`), when the vehicle gives
  that address or when the read of the file on the vehicle fails.

### Changed

- **Setup, Sensors:** The ArduPilot compass calibration does not save the offsets automatically. When all compasses
  have a result, Accept saves the offsets and Cancel keeps the old ones, as in QGroundControl.
- **Setup, Flight modes:** On PX4, the active switch position comes from the PX4 slot calculation with the
  RCn_MIN, RCn_TRIM, RCn_MAX, RCn_DZ and RCn_REV of the channel. Before, it used the PWM limits of ArduPilot.
- **Windows:** The Links, MAVLink inspector and Offline maps windows are above the Messages and Video panels of the
  Fly view. Before, these panels covered a part of the windows. The inspector starts below the top bar and gets
  lower on a low screen.
- **README:** New screenshots (GPS window, OSD editor, Firmware tab) and a list of the functions that were tested
  on real hardware.
- **Setup, Firmware:** "Reboot vehicle and flash" is available only for a flight controller on USB. On another
  link (UDP, TCP, a telemetry radio), the bootloader cannot be reached after the reboot.

- **Vehicle GPS:** The fix DGPS shows as "DGPS (SBAS or RTCM)": SBAS satellites also give a DGPS fix, and MAVLink
  does not tell the source. The values are in two pairs of columns, and the graph gets lower on a low screen.

## [0.2.5] - 2026-12-06

### Added

- **Setup, OSD:** An OSD layout editor for ArduPilot, as in Mission Planner. It shows each screen (OSD1 to OSD4)
  on its character grid: analogue (MAX7456, PAL 30 × 16 or NTSC 30 × 13) or digital (MSP DisplayPort, SD 30 × 16,
  HD 50 × 18 or 60 × 22 from `OSDn_TXT_RES`). Drag an item or move it with the arrow keys; show, hide and place
  items in the list. The items come from the parameters of the vehicle; the sample text of each item has the cell
  width of ArduPilot 4.7. Cells past the edge of the grid and items that only the MSP OSD draws are marked. The
  changes go to the vehicle with Write, as all Setup changes. "Move items onto the screen" moves items that are
  past the edge (for example after a change from HD to SD) back onto the grid.
- **Vehicle GPS:** The GPS window shows the receiver, its hardware generation and its firmware from the boot
  messages of ArduPilot (for example "u-blox M10"). Oxide must be connected when the vehicle starts.

### Changed

- **Top bar:** The GPS and Battery readouts show a button highlight when the pointer is on them, and a frame while
  their window is open.

## [0.2.4] - 2026-12-06

### Added

- **ESC:** The Startup tune tab has 15 presets with one voice for each ESC. The presets are in
  `assets/tunes.txt`. "Play all" and the Play button of each ESC play the tunes on the speakers of the computer,
  as the ESCs play them. On Linux, the sound goes to PulseAudio (also pipewire-pulse) or to ALSA.
- **ESC:** Save… and Load… in the Startup tune tab save the tunes of all ESCs in a text file and load them again.
  The file has the format of `assets/tunes.txt`.
- **RTK:** NTRIP and the base station show the data rate (mean of the last 5 s) and the total data.

### Changed

- **Top bar:** The links button shows "Connections (n)", with n the number of connected vehicles.
- **Vehicle GPS:** The window shows all values of GPS_RAW_INT: fix, satellites, HDOP, VDOP, the horizontal,
  vertical, speed and heading accuracy, and the heading of a GPS with two antennas. The signal bars of the vehicle
  are removed: ArduPilot and PX4 do not send signal levels (GPS_STATUS). Oxide does not request GPS_STATUS any more.

### Fixed

- **ESC:** After a connect that failed (for example, without battery power) or a lost connection, Connect said
  "The ESCs are connected already". Now Connect starts a new session.

## [0.2.3] - 2026-12-06

### Added

- **Battery:** A click on Battery or Voltage in the top bar opens the Battery window: voltage, voltage per cell,
  current, charge left and charge used, and a discharge graph of the voltage and the current (up to 2 h, one sample
  each second). The top bar and the graph show the pack voltage or the voltage of one cell. The cell count comes
  from the autopilot, from the setting, or from the highest voltage of the session.

### Changed

- **GPS:** A click on GPS or Satellites in the top bar opens the Vehicle GPS window, which closes with its X. Before,
  the click opened the GPS tab of Settings. The click area is the full readout, with a frame on hover; before, the
  text took most clicks.
- **Radio:** The channel bars in Setup glide between the RC_CHANNELS messages, as the attitude instrument does.
  "Smooth movement" of the instruments also turns this off. The numbers show the received values.
- **Flight modes:** The position that the switch selects has its label and its mode box in the engaged colour, in
  addition to the "Selected by the switch" chip.

### Fixed

- **GPS:** Oxide does not ask ArduPilot for GPS_STATUS now. ArduPilot does not send it, and each request gave the
  warning "SET_MESSAGE_INTERVAL DENIED".

## [0.2.2] - 2026-12-06

### Fixed

- **GPS:** Without a fix, ArduPilot sends HDOP 99.99 and an accuracy of 4294967 m (unknown). The GPS tab does not
  show these values now.
- **GPS:** The text about frequency bands shows only with the satellite chart.
- **ESC:** When an ESC refuses the connect to its bootloader, Oxide tries again for 3 s, and after the other ESCs
  once more. On the test drone, ESC 1 refused in some sessions.
- **Release:** The release notes on GitHub are the CHANGELOG section of the released version. The notes of 0.2.0
  and 0.2.1 were empty.

### Added

- `testing/`: the procedures of the checks and audits (README.md), the checks before a commit (`check.sh`), UI
  screenshots on KDE Wayland (`screenshot.sh`) and a read-only report of a real vehicle (`vehicle_report.py`).
- Hardware tests of the ESCs (ignored by default): `hardware::read_escs` and `hardware::write_beep_volume`.

## [0.2.1] - 2026-12-06

### Added

- **NTRIP:** The map shows the caster positions with symbols: C for the mountpoint in the source table, R for the
  reference station or the virtual reference station, P for the physical station near a virtual one, G for the GGA
  position. The NTRIP section shows these positions with their distance from the GGA position.
- **NTRIP:** A bar chart of the satellites of the reference station with their signal (C/N0), from the RTCM
  observations (MSM4 to MSM7, 1004, 1012).
- **GPS:** A click on GPS or Satellites in the top bar opens the GPS tab. The tab shows the satellites in view and
  in use for each GNSS, if the autopilot sends GPS_STATUS.

### Changed

- The Settings, Setup and Parameters panels have one width (1040) for all tabs. Wide content scrolls.
- The Links and RTK corrections window has one width (860) for all tabs. A tab that is longer than the screen
  scrolls in the window.
- Symbols on the map that are less than 50 m apart show as one symbol with all names.

## [0.2.0] - 2026-12-06

### Added

- **NTRIP:** Saved casters. Save keeps the caster, the mountpoint, the user name, the password and the options under
  a name. A selection in the Saved casters list fills in the form. The passwords are in the settings file as plain
  text, as the password of the last caster was before.
- **NTRIP:** Fallback position. Oxide sends it as GGA while no vehicle has a GPS position, for example indoors.
  Mountpoints of virtual reference stations send corrections only for a position. "Map centre" copies the centre
  of the map.
- **NTRIP:** "Choose…" next to Message types: a checkbox for each RTCM type, with what it carries and if the GPS
  of the vehicle uses it for RTK. "Recommended" selects only the types for RTK, which gives less data on the
  telemetry link. The list also shows the types that the caster sent. A hover on a message count tells what the
  type carries.

### Changed

- **NTRIP:** When no data comes, the NTRIP tab tells why: no position for a mountpoint that needs GGA, or GGA
  is off.

## [0.1.12] - 2026-12-05

### Added

- **ESC:** Save configuration saves the settings of all ESCs in one file. Restore configuration writes such a
  file to all ESCs, and the Restore button of an ESC card also takes the block of that ESC from it.
- **ESC:** Startup tune page. It shows the tune of each ESC as RTTTL text and writes a changed tune in the
  Bluejay melody format of AM32, with the same conversion as the AM32 configurator. Same tune on all ESCs is an
  option. A tune write changes only the tune bytes: the other settings stay as read (see esc-configurator issue
  551). Each note pair plays at most 500 ms, so that the watchdog of the ESC does not reset it during the tune.

### Changed

- **ESC:** Connect and Disconnect replace the single sessions. Connect needs the safety confirmation each time,
  opens the pass-through and reads the ESCs. The session stays open for reads and writes until Disconnect, with a
  keep-alive frame each second. The vehicle stays in the list while it is connected.
- **ESC:** The buttons are in two rows: the session, then the changes.

## [0.1.11] - 2026-12-05

### Added

- **ESC (experimental):** Setup, ESC reads and writes the settings of AM32 ESCs through the ArduPilot BLHeli
  pass-through (SERVO_BLH_AUTO), by USB only. The layout follows the AM32 configurator: a card for each ESC
  (select, reversed, 3D mode) and setting groups whose edits apply to all selected ESCs. Settings that the
  firmware ignores because of other settings are disabled, as in the configurator. Writes need AM32 2.19 or
  later. Before a write, Oxide saves the old settings of each ESC to a backup file. Each card can restore a backup.
  Oxide writes one ESC at a time, reads the settings back and stops at the first difference. The startup tune
  does not change. During a session, the motors stop and the telemetry pauses. A check box must confirm this.

### Fixed

- **Links:** A serial link that you add replaces the autoconnect link of the same port. Before, the autoconnect
  link kept the port and its baud (115200 for a flight controller, 57600 for a radio), and the new link could not
  open the port.
- **Linux:** The window has the app icon on Wayland. At start, the app writes its desktop entry and its icon to
  `~/.local/share` when they are missing or out of date. A Wayland compositor takes the icon from this entry. The
  entry starts the AppImage, or the program file when there is no AppImage.

## [0.1.10] - 2026-12-04

### Added

- **Compass priority (ArduPilot):** The Compasses table shows the compasses in priority order. "⬆" moves a compass
  up. Its Use setting moves with it. The new order takes effect after you write it and reboot the vehicle. The
  table tells you this.
- **Reboot:** When the vehicle restarts, the app reads the parameters again. A reboot can change parameters, for
  example the compass order. The app finds the restart from the boot time of the vehicle.

### Fixed

- **Setup:** After a write that needs a reboot, "Reboot vehicle" made the navigation column wider and moved the
  content to the right. The button now has the width of the column, and "Confirm Reboot vehicle" wraps.
- **Setup:** A parameter edit that you did not finish stayed open when you went to another view, and Escape then
  did not close Setup.
- **Motors:** The motor diagram was cut at the right edge. The labels of the rear motors overlapped the motor
  rings. All text is now inside the motor circles.
- **Summary:** Logging shows IDLE while the vehicle is disarmed and does not log. Before, it showed DISABLED.

### Changed

- **Logs:** The tab lists the logs of a vehicle when you open it for the first time. You do not have to press
  Refresh list.
- **Logs:** "Erase all logs…" opens a dialog that asks again. It tells that the erase can take a minute or more and
  that you cannot stop it. ArduPilot erases the logs in the background and does not tell when it is done, so the
  tab tells you to press Refresh list after the erase.

## [0.1.9] - 2026-12-04

### Added

- **Sensors:** The tab has three sections: Calibration, Compasses and Compass settings. For each compass you can
  see the chip, the bus, internal or external and the offsets. You can set Use, internal or external, and the
  orientation. Compass settings has the calibration fitness (for example Relaxed), automatic orientation,
  offset learning, declination and the board orientation. The lists come from the parameter documentation.
- **Compass calibration:** Progress and fitness for each compass.
- **Compass position:** The app finds an internal or external compass from the bus in its device ID. SPI is
  internal. DroneCAN, MSP and serial are external. On ArduPilot, I2C bus 0 is internal and the other I2C buses are
  external. The Summary shows "Internal" or "External". The Sensors tab shows a warning when the internal or
  external setting does not agree with the bus.

### Fixed

- The Setup panel kept a different width on each tab and moved during a motor test. Now its width is fixed.
- Escape on an open list also closed Setup, Parameters or Settings. Now it only closes the list.

## [0.1.8] - 2026-12-04

### Added

- **Logs:** Select more than one log with the check boxes and download them in one step to a folder. "Erase all
  logs" erases the logs on the vehicle (second click confirms). The log protocol cannot erase one log.
- **Motors:** Each motor has a slider. The motor turns while its slider is above zero and the tab is open. It stops
  0.5 s after the last command.
- **Motors:** A diagram shows the motor order and the spin direction of the frame. ArduPilot frames come from the
  ArduPilot motor tables, PX4 frames from the CA_ROTOR parameters.
- **Fly:** The attitude instrument and the compass move smoothly between the ATTITUDE messages, also on a slow link.
  They continue with the last rates and follow the vehicle with a short lag. "Smooth movement" in the right-click
  menu turns this off.
- **Parameters:** Each written parameter shows "Written", "Rejected" with the value of the vehicle, or "No
  response". The write bar shows the outcome of the last write, and "Reboot vehicle" when a written parameter needs
  a reboot.
- **Parameters:** A saved parameter file has the date and time (UTC) in its file name and in its header comment.

- **Setup:** The summary shows the flight controller (firmware release type and git hash, operating system, board,
  board ID, USB ID, processor UID, processor load, time since boot), the sensors with their chip and bus (from the
  device IDs), the health of each sensor (SYS_STATUS) and, for ArduPilot, the peripherals and serial ports.
- **Setup:** For ArduPilot, the summary shows the RAM (total and free) and the processor family. The app reads
  them from the file `@SYS/memory.txt` (MAVLink FTP) when the summary opens. ArduPilot does not send the processor
  type, so the family comes from the memory map.
- **Setup:** "Reboot vehicle" is at the top of the summary. As "Arm", it needs a second click to confirm. The
  reboot after a parameter write also needs it.

### Changed

- **Setup:** The summary has sections one below the other. Short values are in two columns.
- **Links:** The link window has the title "Links and RTK corrections" and three tabs: vehicle links, NTRIP
  corrections and RTK base station. A running service shows "(on)" on its tab. The window is opaque and stays at
  the top when the tab changes.
- **Setup:** A change in a Setup tab no longer goes to the vehicle at once. As in the parameter view, it waits for
  "Write" (below the tabs). "Not written" shows beside the value until then.
- **Parameters:** A typed value is a change as soon as it fits the type of the parameter. Enter is not necessary.
  Escape cancels the edit. A whole-number parameter does not accept a fraction, and each type accepts only its
  range. The reason shows below the value.

### Fixed

- **Parameters:** A typed value was lost when you clicked outside the field without Enter.
- **Parameters:** Escape in a value field closed the parameter view and kept the typed value as a change.
- **Motors:** On ArduPilot, the buttons turned the wrong motor. ArduCopter uses the test order (A, B, C, D:
  clockwise from the front right) and ignores the board order. The rows now show the test letter and the motor
  number.
- **Motors:** A motor test no longer moves the tab. ArduPilot reports armed during the test, and the warning
  "Disarm the vehicle" pushed the rows down.
- **Parameters:** After you left the parameter view during an edit, Escape did not go back to the map.

## [0.1.7] - 2026-12-03

### Added

- **Parameters:** For PX4 vehicles, the parameter view shows the descriptions, units, ranges, value lists and bitmasks
  from the vehicle (component metadata, read with MAVLink FTP). The groups come from the same file.
- **Parameters:** After a write of a value that needs a reboot, "Reboot vehicle" shows.
- **NTRIP:** The client sends an NTRIP 2.0 request (HTTP/1.1, with chunked transfer encoding). When the caster does
  not accept it, the client sends an NTRIP 1.0 request on a new connection.

## [0.1.6] - 2026-12-03

### Added

- **Parameters:** For ArduPilot vehicles, each parameter shows its name, description, units and range from the
  ArduPilot documentation. Parameters with named values have a list. Bitmasks have check boxes. The app downloads
  the documentation of the vehicle's firmware version once and keeps it in its cache.
- **Parameters:** "Load from file…" reads Mission Planner `.param` files and QGroundControl `.params` files. "Save
  to file…" writes the format of the vehicle's autopilot.
- **Parameters:** The vehicle's firmware version is read (AUTOPILOT_VERSION).

### Changed

- **Parameters:** Changes wait until "Write N changes". "Discard" and "Undo" remove them. A note tells when the
  vehicle must reboot.
- **Parameters:** The groups are in two columns. The search also finds names and descriptions of the documentation.
- **Views:** Escape goes back to the Fly view, when no text field or list is open.

## [0.1.5] - 2026-12-03

### Added

- **Vehicles:** The vehicle list shows the vehicles with link first. A vehicle without link shows "link lost" and the
  time since its last heartbeat. "Remove" next to the "LINK LOST" chip removes the vehicle and all that the app keeps
  of it.

### Changed

- **Vehicles:** A vehicle that loses its link while disarmed is removed after 60 s. A vehicle that was armed stays
  until the operator removes it.
- **Vehicles:** When the selected vehicle loses its link while disarmed, the app selects a vehicle with link. A
  vehicle that was armed stays selected. A lost vehicle that the operator selects stays selected.
- **Map:** Tiles fade in softly over 0.3 s when they are loaded, and when the zoom level changes. While a tile
  loads after a zoom in, the blurred tile of the lower zoom level stays. After a zoom out, the sharp tiles of up to
  three zoom levels above stay until the new tile is loaded. When the map moves, tiles that are in memory show at
  once.
- **Performance:** The app draws at most 60 frames per second for telemetry, video and animations. Before, each
  MAVLink message caused a frame, so the app drew at the refresh rate of the screen. Without telemetry and input,
  the app draws 2 frames per second.
- **Map:** The map loads the tiles two zoom levels below the view first, and one row of tiles around the view. Thus,
  a blurred tile shows in place of a black area until the sharp tile is loaded.

### Fixed

- **Connections:** When the app closes, it closes all links and waits until their serial ports and sockets are
  closed (at most 2 s). Thus, another program can open the USB port of the vehicle at once.
- **Vehicles:** A new vehicle with the system ID of a lost vehicle (another firmware, vehicle type or link) got the
  parameters, mission and messages of the lost vehicle, and the app did not download its parameters. Now it gets a
  new entry, and the app forgets the plan, formation and speech state of the lost vehicle.

## [0.1.4] - 2026-12-03

### Removed

- **Simulation:** The Simulation tab of Settings, the simulated vehicles (`src/sim.rs`) and
  `examples/sim_vehicle.rs` are removed. Use [OxideSim](https://github.com/Reutertu3/oxidesim): it runs the real
  ArduCopter SITL or the same protocol-level vehicles as a separate program.

### Added

- **Parameters:** The parameters are in groups by function, as in QGroundControl: arming, attitude control,
  battery, radio, motors and outputs and others. "All parameters" shows the full list, as in Mission Planner. A
  search looks in all parameters.

- **Speech:** Spoken announcements of arming, mode changes, link loss and return, low battery (20 % and 10 %)
  and vehicle messages at warning level or higher. With more than one vehicle, each phrase starts with the
  vehicle. The app uses the speech tool of the system: speech-dispatcher or eSpeak NG on Linux, the Windows
  speech engine, `say` on macOS. Without a tool, the announcements are silent. Settings, General has the switch
  and a Test button.

- **Fly:** The message card has "Expand" (the list becomes 60 % of the window height) and always shows its
  scroll bar. Warnings and errors have a tinted row and their level word; debug messages are muted. The list keeps 500
  messages, not 100.

### Fixed

- **Connections:** Messages that come on a link after it closes are ignored.

- **Top bar:** In a narrow window, the items of the top bar overlapped. Now the vehicle state goes to a second
  row, and in a very narrow window the map controls too. The panels start below the bar.

## [0.1.3] - 2026-12-03

### Added

- **Plan:** "Smooth path" turns the waypoints of the mission into spline waypoints. The map shows the curve.
  ArduCopter and ArduSub fly spline waypoints themselves. For PX4, ArduPlane and Rover, the upload sends the
  curve as waypoints 10 m apart.

- **Plan:** Formation tab (experimental). Three vehicles fly the mission route together in a line abreast or a V,
  with a set spacing and a height offset (+ or −) for each follower. The tab has its own curve settings: a smooth
  path and a curve factor from sharp corners (0) to wide curves (1). A click on the map in this tab always adds a
  route waypoint, and the formation shows from the first point. All vehicles reach each route sample at the same
  time, so the outer vehicle in a curve flies faster and the inner vehicle slower. A maximum speed slows the
  formation in tight curves. Each vehicle gets its own mission with speed changes (works on PX4 and ArduPilot). The method follows Rosewick (2024),
  "Optimierte Bewegungsplanung und Formationskontrolle für ein Multi-UAV-System".

- **Plan:** Formation speed control. "Start the formation" also starts a speed control in the ground station.
  Two times each second, it compares the position of each follower with the timetable of the leader and sends a
  new speed (50 % to 150 % of the planned speed, at most the maximum speed). The "FORMATION" chip in the top bar
  shows the largest lag. "Stop" on the chip stops the corrections. The speed control stops at the end of the route.

- **Settings:** Simulation tab. It starts 1 to 5 simulated vehicles in the app (PX4, ArduPilot or both in turn)
  with a first system ID. They connect on UDP port 14580. This link is not kept in the settings.

- **Simulator:** `--speed-error E` makes vehicle i fly (1 − i × E) of the commanded speed. The simulated vehicles
  obey speed changes, waypoint hold times and MISSION_CURRENT.

### Changed

- **Plan:** The plan panel is on the left, below the Plan button.

- **Simulator:** The simulated vehicles are Holybro X500 quadcopters with the default parameters of PX4 (airframe
  4019) or ArduCopter, with the correct type of each parameter. They stand 5 m apart in a row on a field at
  51.49335° N, 7.42453° E, facing north, and each vehicle returns to its own start point. The simulator code is
  in `src/sim.rs`; `examples/sim_vehicle.rs` still starts it alone.

### Fixed

- **Plan:** A formation mission compared not equal to the mission on the vehicle after the upload, because the
  upload rounds positions to 1e-7°. The formation tab then lost its route.

- **Simulator:** A repeated mission item is not stored twice.

- **Plan:** After a formation flight, a new upload of the same route used the start points of the last upload.
  The uploaded formation now stays only while the vehicles fly it or stand at its start points.

- **Plan:** The formation speed control sends no speed to a vehicle that is not in its mission (for example in
  RTL or Land), and it stops when the leader lands.

- **Plan:** A curve or a smooth path does not go through items that are not navigation items, such as a region
  of interest.

- **Plan:** After a PX4 upload of a smooth path, the plan keeps its spline waypoints. Before, the plan showed the
  row of waypoints that went to the vehicle.

- **Plan:** A drag on a waypoint, a fence vertex or a rally point moves it. Before, the map moved.

## [0.1.2] - 2026-12-03

### Added

- **RTK:** "List mountpoints" gets the source table of the NTRIP caster. Each mountpoint shows a short
  explanation (VRS, MAC, FKP, single station, RTCM version and satellite systems). A click selects it.
- **Fly:** The attitude instrument has a roll scale and pitch numbers. Its right-click menu sets the size
  (normal or large), a compass below or beside it, and turns the roll scale and the pitch numbers on or off.
  The application keeps these settings.
- **Settings:** GPS tab. It shows the fix, HDOP and accuracy of the vehicle GPS, and one signal bar for each
  satellite of the vehicle (GPS_STATUS) and of the u-blox base station (UBX-NAV-SAT).

### Changed

- **Settings:** Application settings have tabs: General, Map, Video, Connections, Fly and Plan, NTRIP,
  RTK base station and GPS.
- **Map:** Without a vehicle position, the map shows 51.4937° N, 7.4201° E at street zoom, not the full world.

## [0.1.1] - 2026-12-03

### Added

- **Setup:** Outputs tab. It sets the function (motor, servo, gimbal, camera trigger and more) and the minimum,
  maximum and disarmed or trim values of each output: PWM_MAIN, PWM_AUX and UAVCAN_EC on PX4, SERVOn on
  ArduPilot.
- **Plan:** Survey tab. Drag the corners of an area on the map, set the line spacing, the line direction, the
  altitude and the photo distance, and add the survey lines to the mission. The survey and corridor items of a
  QGroundControl `.plan` file now load as their waypoints.
- **Fly:** Camera discovery. The Camera panel shows the camera name, the recording time, the photo count, the
  free storage and the actual gimbal angles. Photo and video commands go to the component of the camera.
- **Setup:** The Tuning tab shows a live graph of the target and measured roll, pitch and yaw rates for the
  last 10 s (PX4: ATTITUDE and ATTITUDE_TARGET; ArduPilot: PID_TUNING). While the tab is open, the vehicle
  sends these messages at 20 Hz.
- **RTK:** "Keep as fixed position" stores the survey-in result of the base station. The next start then
  sends RTCM at once, without a new survey.
- **Plan:** The Geofence tab shows the fence settings of the vehicle (enable, breach action, maximum altitude
  and distance). They moved there from Setup, Safety.
- **Setup:** Gamepad buttons. Each button can arm, disarm, land, return, start the mission, take a photo,
  start or stop the video, or set a flight mode. The buttons also go to the vehicle in MANUAL_CONTROL.
- **RTK:** NTRIP client in the Connections window. It forwards RTCM3 from a caster to every vehicle as
  GPS_RTCM_DATA, sends the vehicle position as GGA, filters message types and shows the received types. The
  RTCM annunciator in the top bar shows when the corrections stop. The client connects again after a fault and
  stops with the list of mountpoints when the mountpoint is not known.
- **Fly:** The video and the messages panels have a Hide button. A hidden messages panel still shows the newest
  message for 20 s. The messages panel keeps all messages of the vehicle in a scroll list.
- **Settings:** Application settings view: bright and dark theme, units for distance and speed, map imagery and
  offline maps, video source, autoconnect, takeoff and mission altitudes, and RTK corrections. The settings stay
  after a restart. A `--video` source on the command line is used for that run only. Altitude and radius fields
  show and accept the selected distance unit.
- **Fly:** Camera panel: take a photo, start and stop video recording, and aim the gimbal (pitch and yaw, centre,
  point down). The panel is hidden until you open it.
- **Setup:** Current sensor calibration in the Power page. It corrects the amps-per-volt parameter from a
  measurement, the same as the voltage calibration.
- **Plan:** Geofence and rally point editors. Add inclusion and exclusion polygons and circles, drag their points on
  the map, and click the map to add rally points. Upload, download and clear each list on its own (MAVLink mission
  protocol with the fence and rally mission types). The Fly view shows the fence and the rally points of the
  vehicle. `.plan` files keep the fence and the rally points in the QGroundControl format.
- **Setup:** Firmware page: flash PX4 or ArduPilot (Copter, Helicopter, Plane, Rover, Sub), stable or beta,
  directly from the release servers. The software reads the board ID from the bootloader and downloads the
  firmware for that board. When more than one ArduPilot platform fits the board, you select one.
- **Setup:** ESC calibration in the Power page: the PX4 calibration command with its messages, or the ArduPilot
  ESC_CALIBRATION parameter with the power-up steps.
- **RTK:** Base station on a serial port: a u-blox receiver (M8P or F9P) does a survey-in or uses a fixed position,
  then its RTCM3 goes to every vehicle. The status shows the survey time and accuracy, and the RTCM annunciator
  shows SURVEY-IN until the corrections start. The settings are in Settings and in the Connections window.
- **RTK:** The NTRIP client can connect with TLS, for casters that need an encrypted connection.
- **Simulation:** `sim_vehicle --count N` simulates N vehicles (PX4 and ArduPilot in turn) to test vehicle
  switching. Each simulated vehicle answers only the messages for its system ID.

## [0.1.0] - 2026-12-03

The first release. The functions are not yet tested on real hardware. Refer to [TODO.md](https://github.com/Reutertu3/oxidegroundcontrol/blob/master/TODO.md).

### Added

- **Fly:** Map with the vehicle, its track, the home position and the mission. Attitude indicator and telemetry.
  Arm, disarm, take off, land, return and start the mission, each with a confirm step. Flight mode selection.
  Vehicle messages and video.
- **Plan:** Mission editor on the map. Upload, download and clear the mission. Open and save QGroundControl
  `.plan` files and Mission Planner `.waypoints` files.
- **Setup:** Calibration of the accelerometer, compass, gyroscope, level horizon, barometer and radio. Flight
  modes, frame, safety, power (voltage divider), motor test, tuning, gamepad flight, log download and firmware
  flashing over the PX4 bootloader.
- **Parameters:** Complete download with retry, search and confirmed changes.
- **Connections:** USB flight controllers and SiK/RFD radios connect automatically and connect again after a
  fault. Serial, UDP and TCP links. Many vehicles at the same time. Data rate and packet loss per link.
- **Tools:** MAVLink inspector, ADS-B traffic on the map, offline satellite maps.
- **Autopilots:** PX4 and ArduPilot (Copter, Plane, Rover, Sub).
- **Packages:** AppImage for Linux (glibc 2.35 or newer) with GStreamer video. Portable exe for Windows 10 and 11
  with RTP/H.264 video from openh264. The packages are built for each `v*` tag.

### Known limits

- The Windows exe receives video only as RTP/H.264 on UDP. RTSP and H.265 are not supported.
- Under Wine, the Windows exe starts only with `WGPU_BACKEND=vulkan`.
- More limits are in [TODO.md](https://github.com/Reutertu3/oxidegroundcontrol/blob/master/TODO.md), section 2.2.

[0.5.1]: https://github.com/Reutertu3/oxidegroundcontrol/releases/tag/v0.5.1
[0.5.0]: https://github.com/Reutertu3/oxidegroundcontrol/releases/tag/v0.5.0
[0.4.2]: https://github.com/Reutertu3/oxidegroundcontrol/releases/tag/v0.4.2
[0.4.1]: https://github.com/Reutertu3/oxidegroundcontrol/releases/tag/v0.4.1
[0.4.0]: https://github.com/Reutertu3/oxidegroundcontrol/releases/tag/v0.4.0
[0.3.4]: https://github.com/Reutertu3/oxidegroundcontrol/releases/tag/v0.3.4
[0.3.3]: https://github.com/Reutertu3/oxidegroundcontrol/releases/tag/v0.3.3
[0.3.2]: https://github.com/Reutertu3/oxidegroundcontrol/releases/tag/v0.3.2
[0.3.1]: https://github.com/Reutertu3/oxidegroundcontrol/releases/tag/v0.3.1
[0.3.0]: https://github.com/Reutertu3/oxidegroundcontrol/releases/tag/v0.3.0
[0.2.7]: https://github.com/Reutertu3/oxidegroundcontrol/releases/tag/v0.2.7
[0.2.6]: https://github.com/Reutertu3/oxidegroundcontrol/releases/tag/v0.2.6
[0.2.5]: https://github.com/Reutertu3/oxidegroundcontrol/releases/tag/v0.2.5
[0.2.4]: https://github.com/Reutertu3/oxidegroundcontrol/releases/tag/v0.2.4
[0.2.3]: https://github.com/Reutertu3/oxidegroundcontrol/releases/tag/v0.2.3
[0.2.2]: https://github.com/Reutertu3/oxidegroundcontrol/releases/tag/v0.2.2
[0.2.1]: https://github.com/Reutertu3/oxidegroundcontrol/releases/tag/v0.2.1
[0.2.0]: https://github.com/Reutertu3/oxidegroundcontrol/releases/tag/v0.2.0
[0.1.12]: https://github.com/Reutertu3/oxidegroundcontrol/releases/tag/v0.1.12
[0.1.11]: https://github.com/Reutertu3/oxidegroundcontrol/releases/tag/v0.1.11
[0.1.10]: https://github.com/Reutertu3/oxidegroundcontrol/releases/tag/v0.1.10
[0.1.9]: https://github.com/Reutertu3/oxidegroundcontrol/releases/tag/v0.1.9
[0.1.8]: https://github.com/Reutertu3/oxidegroundcontrol/releases/tag/v0.1.8
[0.1.7]: https://github.com/Reutertu3/oxidegroundcontrol/releases/tag/v0.1.7
[0.1.6]: https://github.com/Reutertu3/oxidegroundcontrol/releases/tag/v0.1.6
[0.1.5]: https://github.com/Reutertu3/oxidegroundcontrol/releases/tag/v0.1.5
[0.1.4]: https://github.com/Reutertu3/oxidegroundcontrol/releases/tag/v0.1.4
[0.1.3]: https://github.com/Reutertu3/oxidegroundcontrol/releases/tag/v0.1.3
[0.1.2]: https://github.com/Reutertu3/oxidegroundcontrol/releases/tag/v0.1.2
[0.1.1]: https://github.com/Reutertu3/oxidegroundcontrol/releases/tag/v0.1.1
[0.1.0]: https://github.com/Reutertu3/oxidegroundcontrol/releases/tag/v0.1.0
