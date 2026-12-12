# TODO

This file gives the tests that are necessary on real hardware. It also gives the work that is not done.

The text follows ASD-STE100 (Simplified Technical English).

## 0. Open first

- **Betaflight: the remaining work (branch `dev-betaflight`), in this order.**
  1. Hardware checks: done on 2026-12-09 on an OMNIBUSF4SD with Betaflight 4.5.2, without a receiver and
     without ESCs. `OXIDE_WRITE=settings cargo test betaflight::hardware::write_setting_and_mode_and_back --
     --ignored --nocapture` passed (a setting and a mode range, each changed and put back), and the tabs showed
     the values of the board (`testing/debug.sh view NAME`). Still open: with a receiver, the live channels and a
     mode switch; with ESCs and motors, propellers off, the motor test and the motor order.
  2. OSD: done on 2026-12-09 (Setup, OSD). Still open: the OSD statistics (`osd_stat_*`), the timers and the
     element variants (the bits above the profile bits).
  3. VTX: done on 2026-12-09 (Setup, VTX), with the labels of the VTX table. The test board has an empty VTX table,
     thus the band, channel and power lists were examined only with a unit test. Still open: an editor for the VTX
     table (CLI `vtxtable`), and the LED strip (CLI `led` and `color`), lower priority.
  4. Blackbox: done on 2026-12-09 (Setup, Logs, and the flight review). The test board has no flash and no SD
     card: the download and the erase were examined only with the fake board, and the decoder with three public
     logs of Betaflight 4.2 (not in the repository). Still open: a download and an erase on a board with a flash,
     the USB drive mode with an SD card, a log of Betaflight 4.5 or 2025.12 (new encodings and fields), the
     selection of one log of a file with more than one, and Huffman-compressed downloads.
  5. Settings: done on 2026-12-09. Arrays are one parameter for each element (`acc_calibration[0]`), the profiles
     that are not in use are `name@N` (from CLI `dump all`), the selection is `pid_profile` and `rate_profile`,
     and the text settings are in Setup, Configuration. Not examined on hardware: a write of each of these.
  6. Modes: done on 2026-12-09 (AND and OR, linked modes, adjustment ranges in Setup, Flight modes). The write of a
     mode range with the logic and the link (7 bytes) operated on the test board (4.5.2). Not examined on hardware:
     an adjustment write and a linked mode in flight.
  7. Motors: done on 2026-12-09 (Setup, Motors: the frame, CLI `mixer`; the mixer type; the motor order,
     `motor_output_reordering`). Not examined on hardware: a write of the order with motors.
  8. Arming: done on 2026-12-09 (Setup, Summary and a card in Fly, from the MSP_STATUS flags). The test board
     showed "No receiver signal", which is correct.
  9. The other open items. Done on 2026-12-09: the version to build and the build options in the Firmware tab
     (not flashed: the build and the flash of a chosen version were not examined), and the restore of the lines of
     a `diff all` that are not settings (`aux`, `map`, `led`, `vtxtable` and others: Parameters, Load from file,
     then a dialog). Still open: the pass-through case (below), read protection of the flash in the DFU flash
     (it needs a board with read protection), and the WinUSB driver on Windows (it needs Windows).

- **Betaflight pass-through right after a session.** Partly done on 2026-12-09: after an ESC session the board
  sometimes does not read USB for up to 1 s, and a write times out after 5 ms. `Session::open` now tries again in
  that case, and the message tells the user to wait. `betaflight::hardware::msp_after_esc_sessions` opened all 10
  sessions. Still open: the case of 2026-12-08 with no answer to the 40 MSP SET_PASSTHROUGH tries (10 s) and no
  write error. It did not occur again. If it occurs, examine it and give a correct message (not "Disarm the
  vehicle").

## 1. Tests on real hardware

The tests that follow were not done. The software was examined only with simulated vehicles (now in OxideSim), unit
tests and a simulated bootloader.

### 1.1 Links

1. Connect a USB flight controller (Pixhawk, Cube, Matek or equivalent). Make sure that the link opens
   automatically.
2. Disconnect the USB cable during flight data reception. Connect it again. Make sure that the link opens again.
3. Connect a SiK or RFD radio. Make sure that the link opens at 57600 baud.
4. Do the steps 1 to 3 on Windows. Make sure that the COM port names and the error messages are correct.
5. On Linux, start ModemManager or brltty. Make sure that the warning shows in the Connections window.
6. Remove the user from the `dialout` group. Make sure that the error message tells the user to add it.
7. Connect two vehicles at the same time. Make sure that each vehicle has its own parameters and mission.
8. DroneBridge for ESP32 (Connections, Telemetry radios): the read of the ground unit on USB and of the air unit over
   ESP-NOW operated on 2026-12-07 with DroneBridge 2.2.0. The write of RADIO_RSSI_DBM to the two units operated
   (`manager::tests::dronebridge_write_on_hardware`): confirmed, read back, and the air unit changed the RADIO_STATUS
   format at once. DroneBridge 2.2.0 answers a parameter read by index without the name, thus Oxide asks for the
   whole list again when values are missing. The signal values (RADIO_STATUS in dBm), the link loss and the graphs
   operated with the same units on 2026-12-07, and so did the version from AUTOPILOT_VERSION ("DroneBridge 2.2.0")
   of the two units. Still to do:
   - Power-cycle a unit after a write and read it again.
   - Move the air unit away until the link is weak. Make sure that SNR and loss change to caution, then warning.
   - Do a test with a SiK radio: it must show from its RADIO_STATUS alone, in the SiK scale.
9. Setup, ESC: connect the flight controller through a telemetry radio. Make sure that Connect stays disabled
   (operated on 2026-12-07 with a DroneBridge ground unit on USB).
10. ExpressLRS in MAVLink mode (TX and RX 3.5.0 or later, ESP-based hardware only). Refer to 2.1 for the open work.
    - TX module on USB: add a serial link at 460800 baud. The TX module goes to MAVLink mode when MAVLink comes in on
      USB, so the heartbeat of Oxide starts the link. Make sure that telemetry, parameters and a mission upload
      operate. Use packet rate F1000 (or K1000) for the parameter download.
    - TX Backpack (1.5.0 or later): set Backpack, Telemetry to WiFi in the ELRS Lua script. The Backpack sends to
      UDP port 14550 (Listen on UDP 14550). Make sure that the vehicle connects.
    - On Windows: make sure that the TX module does not reboot or lock up when Oxide opens the port (DTR).
    - Link loss and packets must show for the link. A RADIO_STATUS of the ExpressLRS receiver (system 255 by default)
      shows only when the flight controller sends it on to Oxide, in the ExpressLRS scale.

### 1.2 Flight control (PX4 SITL, ArduPilot SITL and a real vehicle)

1. Do a test of arm, disarm, takeoff, land, return and mission start.
2. Do a test of each flight mode in the mode selector.
3. Upload a mission. Download it again. Make sure that the two missions are equal.
4. Do a test of the parameter download on a slow radio link. Make sure that the software gets all the missing
   parameters. On PX4, make sure that the parameter descriptions then come from the vehicle (MAVLink FTP). The FTP
   reader was examined only with ArduPilot SITL; the PX4 metadata files only with unit tests.
5. Turn on "Smooth path" in Plan. Fly the mission in ArduCopter SITL: make sure that the vehicle flies the curve
   on the map. Fly it in PX4 SITL: make sure that the upload has one waypoint each 10 m and that the vehicle
   flies the curve without a stop at each waypoint.
6. Formation (Plan, Formation) with three PX4 SITL vehicles and with three ArduCopter SITL vehicles. Upload, arm
   and start the formation. Make sure that the vehicles start the route together, that the outer vehicle flies
   faster in a curve, and measure how far the formation drifts from its shape. While the formation flies, the
   ground station corrects the speed of the followers 2 times each second (the "FORMATION" chip in the top bar).
   Make sure that the chip shows less than 1 s of lag, also with a strong wind. Click "Stop" on the chip and make
   sure that the vehicles fly on with their missions.

### 1.3 Sensor calibration

Do each calibration on PX4 and on ArduPilot. The ArduPilot calibration operates on the JHEMCU H743HD and the
MicoAir743 v2 (refer to README.md). Record the result of each ArduPilot sensor in the table.

| Sensor | PX4 | ArduPilot | Special risk |
| --- | --- | --- | --- |
| Accelerometer | Not tested | Not tested | ArduPilot needs the Next button for each position. |
| Compass | Not tested | Not tested | The simulator does not send MAG_CAL messages. The ArduPilot flow (Accept after the result) is not examined. |
| Gyroscope | Not tested | Not tested | |
| Level horizon | Not tested | Not tested | |
| Barometer | Not tested | Not tested | |

For each calibration, make sure that:

- The progress bar and the instruction text change correctly.
- The orientation chips change to green when a side is complete.
- Cancel stops the calibration on the vehicle.
- The vehicle keeps the new values after a reboot.
- ArduPilot compass: the offsets do not change before Accept. Cancel in the review keeps the old offsets.

### 1.4 Radio, flight modes, frame and safety

1. Calibrate a real transmitter. Make sure that the RCn_MIN, RCn_MAX and RCn_TRIM values are correct.
2. Make sure that the software does not change the channels that you did not move.
3. On PX4, move the mode switch to each position. Make sure that the correct position shows as ACTIVE. The software
   uses the PX4 slot calculation with the calibration of the channel (unit test only).
4. Make sure that the PX4 airframe IDs 8001, 13000 and 50000 are correct for the current PX4 release.
5. Change the ArduPilot frame class and frame type. Reboot. Make sure that the vehicle uses the new frame.
6. Change each safety parameter. Make sure that the vehicle accepts the value.
7. Connect an ExpressLRS receiver (CRSF) to ArduPilot. Set `RSSI_TYPE` to 3. Make sure that the RC link readout
   shows the RSSI in percent, and that its colour agrees with the ribbon in the RC link window.
8. Set bit 11 of `RC_OPTIONS`. Make sure that the RC link window shows "Link quality".
9. Change the packet rate on the transmitter. Make sure that the RC link window shows the new packet and telemetry
   rates.
10. Switch off the transmitter. Make sure that the RC link readout shows Failsafe in red.

### 1.5 Firmware flashing

WARNING: A failed flash can make the board unserviceable until you flash it again. Do these tests on a board that
you can recover.

On 2026-12-07, "Reboot vehicle and flash" put ArduCopter 4.7.3 Stable on the JHEMCU H743HD (4.6.2 before), on Linux.
The vehicle went into its bootloader, the checksum was correct, and ArduPilot kept and converted the parameters.
After the flash the board came back as ttyACM1 and ttyACM2, because ttyACM0 was still open when it restarted. The
manual link to ttyACM0 did not open again. In a second flash, ttyACM1 came back as the other USB interface of the
board, which does not send MAVLink. A manual serial link now keeps the USB device (serial number and interface)
that it opened first, and follows it to its new port name. In a third flash, the link moved from ttyACM0 to
ttyACM1 and the vehicle came back. Steps 2, 4, 5 and 7 (ArduPilot, a board with one platform) are done on Linux.

1. Do a flash with the procedure "unplug, push Flash, connect". Make sure that the software finds the bootloader.
2. Do a flash with "Reboot vehicle and flash" on a vehicle that is connected by USB. Make sure that the button is
   not available on UDP or on a telemetry radio.
3. Use a file for a different board. Make sure that the software stops before it erases the flash.
4. Make sure that the CRC check passes on a correct flash.
5. Make sure that the links open again after the flash.
6. Do the steps 1 to 5 on Windows.
7. Flash PX4 Stable and ArduPilot Copter Stable from the release servers. On a board with more than one
   ArduPilot platform (for example CubeOrange), make sure that the list shows and that Cancel starts the old
   firmware.

### 1.6 Motors, power, joystick and logs

WARNING: Remove all propellers before the motor test.

1. Do a test of each motor on ArduPilot and on PX4. Make sure that the correct motor turns.
   On ArduPilot, move the slider of one motor, then try the slider of a second motor. Make sure that only the first
   motor has enabled controls, and that it stops at once when its slider goes to zero.
2. Measure the battery voltage with a meter. Use "Set" in the Power tab. Make sure that the reported voltage
   then agrees with the meter.
3. Connect a gamepad. Enable "Fly with this gamepad". Make sure that the vehicle follows the sticks on ArduPilot.
   On PX4, set "Stick input" to a value that accepts the gamepad first.
4. Set "A / Cross" to Arm and "B / Circle" to Disarm. Push the buttons while "Fly with this gamepad" is on.
   Make sure that the vehicle arms and disarms.
5. Download a large log (more than 10 MB) over a USB link and over a radio link. Make sure that the file opens in
   a log viewer.
6. Connect a vehicle with an ADS-B receiver. Make sure that the traffic shows on the map.
7. Power page: measure the battery current with a clamp meter under load. Type the value and set the
   amps-per-volt parameter. Make sure that the reported current then agrees with the meter.
8. Fly view, Camera panel: take a photo, record a video and aim the gimbal on PX4 and on ArduPilot (4.3 or newer).
   Make sure that the camera and the gimbal obey. Make sure that the panel shows the camera name, the recording
   time and the gimbal angles. Do the test again with a MAVLink camera on its own component (for example
   MAVLink Camera Manager).
9. Plan view, Geofence and Rally points: upload a fence with an inclusion polygon, an exclusion circle and two
   rally points to PX4 and to ArduPilot (4.0 or newer). Download them again and make sure that they did not
   change. Enable the fence and make sure that the vehicle obeys it. Open the saved `.plan` file in
   QGroundControl and make sure that the fence and the rally points show.
10. Power page, ESC calibration, with the propellers removed: on PX4, disconnect the battery, push Calibrate and
   connect the battery when the message tells you. On ArduPilot, push Calibrate and do the four steps. Make sure
   that all motors start at the same throttle after the calibration.
11. Setup, Tuning, in a hover: on PX4, and on ArduPilot with GCS_PID_MASK = 7, move the roll stick quickly.
    Make sure that the target and the measured lines move together. Leave the tab and make sure that the
    telemetry rate on a radio link goes back to normal.
12. Setup, Outputs, with the propellers removed: on PX4 and on ArduPilot, change the function of one output,
    reboot, and make sure that the Motors tab then drives that output.

### 1.6.1 ESC (experimental, AM32, BLHeli_S and Bluejay)

BLHeli_S: on 2026-12-07 the read operated on the JHEMCU H743HD with four C_H_15 ESCs (EFM8BB21, BLHeli_S 16.7,
settings layout 33), also in the ESC tab. The beep strength of all four ESCs changed from 40 to 1 with a test
script that does the same steps as `Session::write_esc` (page erase, write, read-back). Still to do for BLHeli_S:
write from the user interface, power-cycle and listen; the throttle range (PPM minimum, centre and maximum) is not
in the editor. If Oxide closes while the ESCs are connected,
Oxide ends the ESC session before it closes the link (tested: MAVLink comes back after 4.4 s). If Oxide is killed,
ArduPilot stays in the pass-through: a power cycle or a new session (`hardware::read_escs`) gives MAVLink back.

Bluejay: not tested on hardware. The settings (layouts 204 to 209, Bluejay 0.15 to 0.22) and the 0xFF-byte block
come from the ESC configurator (stylesuxx/esc-configurator, `src/sources/Bluejay`). The test block `bluejay_block` in
`src/esc.rs` holds the configurator defaults, not data from an ESC. Hardware steps:

1. `cargo test hardware::read_escs -- --ignored --nocapture`: make sure that the version, the layout name and the
   values agree with the ESC configurator. Replace `bluejay_block` with the block that the test reads.
2. Change the beep strength of one ESC with `hardware::write_beep_volume`, then write the old value back.
3. Write a startup tune from the user interface, power-cycle the ESC and listen.
4. On an EFM8BB51 ESC: the settings are at 0x3000 with a 2048-byte page. The 4-way erase counts 512-byte units
   (ArduPilot: address = page << 9), thus Oxide sends 24. Make sure that the read works before a write.
5. Layout 209 (Bluejay 0.22): set the PWM frequency to dynamic, change the two thresholds, and make sure that the
   ESC configurator shows the same values. On an ESC with an LED (layout names E, J, M, Q, U), set a colour.

AM32:

The read operates on a MicoAir743 v2 with a Sequre Blueson A2 (AT32F421, SEQURE_4IN1_F421, AM32 2.20, settings
version 3): four ESCs in about 2 s, and the telemetry comes back. Two ArduPilot behaviours that `src/esc.rs`
must keep:

- ArduPilot gives the port to the ESC protocols only after 4 s without MAVLink from the ground station.
- On USB, ArduPilot sends an answer only when the next frame arrives. The session sends a keep-alive frame
  100 ms after each request.

Still to do:

1. Compare the values with the AM32 configurator.
2. Pull the USB cable during a read.
3. Write: power-cycle the ESCs after a write and make sure that the firmware uses the new setting. ArduPilot does
   not reset the ESCs when the session ends, so the firmware loads the new settings only when it starts again.
   On 2026-12-05 the beep volume of ESC 1 changed from 3 to 8: the read-back and a new read showed 8, and the other
   ESCs did not change. Since 2026-12-08 the session resets each ESC before the exit, so the firmware can start
   with the new settings without a power cycle: make sure of this on hardware. A backup of all ESCs before the test is `4x_SEQURE_4IN1_F421_before_beep_test.bin`.
   Then all four ESCs to 0 and to 4 in one write each: after a power cycle the ESCs were silent, so the firmware
   uses the written settings. Done for the protocol layer; still to do in the user interface.
   After the disconnect, MAVLink comes back after about 4.5 s.
   ESC 1 refuses the bootloader connect (4-way code 15) in some sessions. On 2026-12-06, with the battery connected
   and Oxide not running, ESC 1 refused in about half of the reads, also for 10 s. ESC 2 to 4 refused only in the
   first second after the start of the pass-through. Oxide now tries a refused connect for 3 s, and reads a refused
   ESC again after the other ESCs. This makes the read correct more often, but not always. Find the cause: examine
   the signal line of ESC 1, and compare with a read in the AM32 configurator. Test: `hardware::read_escs`
   (testing/README.md).
   On 2026-12-06 the beep volume of ESC 4 changed from 4 to 6 and back to 4 with `hardware::write_beep_volume`:
   each time only this byte changed.
4. Write: edit two ESCs that are selected together, and make sure that the other ESCs do not change.
5. Restore a backup file from `~/.local/share/oxide-gcs/esc-backups` (Windows: `%APPDATA%\oxide-gcs\esc-backups`).
6. Save the configuration, change one ESC, restore the configuration: only that ESC is written. Then restore one
   ESC from the configuration file with the Restore button of its card.
7. Connect and wait 2 minutes: the session stays open and the vehicle stays in the list. Pull the USB cable while
   connected: the page shows that the connection is lost. Disconnect: the telemetry comes back.
8. Startup tune: write a short tune to one ESC and power-cycle. Then write "Same tune on all ESCs", and an empty
   text (default beeps). The tunes as read on 2026-12-05 decode correctly.

### 1.6.2 OSD

1. On the test drone (MSP DisplayPort, OpenIPC, HD 50 × 18), move one item in Setup, OSD, write, and make sure that
   the item moves in the video. Move it back.
2. Done on 2026-12-08: OpenIPC shows the HD 50 × 18 grid at the top left of 53 × 20 cells of the video, and
   ArduPilot packs decimal points (OSD_OPTIONS bit 0). The preview shows both. Still to do: the frame of HD 60 × 22
   on OpenIPC, and the frames of other video systems (Walksnail, HDZero, DJI).
3. HOMEDIST, HOMEDIR, POWER, BATTBAR and ARMING are on, but only the MSP OSD (OSD_TYPE 3) draws them. Make sure
   that they are not in the video.
4. Analogue: examine the editor with a MAX7456 flight controller (PAL and NTSC).

### 1.7 Video and maps

1. OpenIPC: on 2026-12-08 an RTL8812AU (`rtw88_8812au`, behind a USB hub) went to monitor mode through `pkexec` and
   received the test drone on channel 161 (20 MHz) with the default key: 1244 H.265 access units in 21 s
   (`wfb::tests::receive_on_hardware`). In one of three runs, the adapter disconnected from USB 1 s after the
   start of the camera frames; Oxide then shows the error and stops the video. Still to do:
   - Make sure that the video shows in the app (H.265, then H.264). The decode was not examined: the GStreamer of the
     test computer had no H.265 decoder (gst-libav).
   - If the adapter disconnects again: connect it without the hub, and start the receiver again when the adapter
     comes back.
   - Use a camera with its own key. Make sure that the error tells to select the `gs.key`.
   - Restart the camera: a new session key must start the video again without Apply.
   - Do the steps with the `rtl88xxau` driver of wfb-ng and in the AppImage (`pkexec` starts the AppImage).
2. Send H.264 RTP video to UDP port 5600. Make sure that the video shows in the AppImage. The plugins in the
   AppImage decoded a test stream, but the video in the application window was not examined.
3. Send H.265 RTP video to UDP port 5600. Make sure that the codec is found and the video shows.
4. Push Maximize in the video panel. Make sure that the video fills the window and that Restore and Esc go back.
5. Download the offline tiles for a large area. Disconnect the network. Make sure that the map shows the tiles.

### 1.8 Windows

The portable exe operates on Windows. Do the tests 1.1 to 1.6 on Windows 10 and Windows 11. Make sure that the exe
shows its icon and that no console window opens. Under Wine, the exe started only with `WGPU_BACKEND=vulkan`, because
the Direct3D 12 shader compiler of Wine is not complete.

Send RTP/H.264 video from the camera of a real vehicle to UDP port 5600. Make sure that the video shows. On
Linux, the openh264 build decoded test streams from x264 (Baseline, Main and High profile, up to 1080p), but the
video in the application window was not examined. Also make sure that the Windows firewall lets the video in.

### 1.9 AppImage

Start the AppImage on several distributions: for example Ubuntu 22.04, Fedora, Arch and Debian 12, on X11 and
on Wayland. On a computer without FUSE, start it with `--appimage-extract-and-run`. Make sure that the serial
ports and the video operate.

Window icon on Wayland (KDE and GNOME): the compositor takes the icon from the desktop entry of the app ID
`oxide-gcs`, not from the window. At start, the app writes `~/.local/share/applications/oxide-gcs.desktop` and
`~/.local/share/icons/hicolor/256x256/apps/oxide-gcs.png` (`src/desktop.rs`). Make sure that:

- The window and the task bar show the app icon, at the latest after the second start.
- The menu entry starts the AppImage that wrote it, also when its path has spaces.
- A start from `cargo run` changes the Exec line to the build. Decide if that is acceptable.

### 1.10 RTK corrections (NTRIP and base station)

The NTRIP client was tested against a local test caster and the simulated vehicle only. "List mountpoints" was
tested against the SAPOS NRW caster. The base station was tested
against a simulated u-blox receiver on a pseudo-terminal only.

1. Connect to a real caster (for example a national CORS network or RTK2go) with a vehicle that has an RTK GPS.
   Make sure that the GPS readout changes to "RTK float" and then to "RTK fixed".
2. Use a caster with virtual reference stations. Make sure that it accepts the GGA position and sends data.
3. Type a wrong mountpoint. Make sure that the software shows the mountpoints of the caster.
4. Type a wrong password. Make sure that the software stops and shows the error.
5. Disconnect the network for 1 minute. Make sure that the RTCM annunciator shows RTCM LOST and that the client
   connects again.
6. Do the steps 1 and 5 with PX4 and with ArduPilot.
7. Connect a u-blox F9P base to USB. Start the base station with survey-in (180 s, 2 m). Make sure that the survey
   time and accuracy show, that the RTCM output starts when the survey is complete, and that the vehicle gets
   "RTK fixed".
8. Do step 7 with a u-blox M8P (legacy configuration messages).
9. Start the F9P base with a fixed position. Make sure that the RTCM output starts at once.
10. Connect to a caster that needs TLS, with "Use TLS". Make sure that the corrections arrive.
11. Open Application settings, GPS, with a real vehicle. Make sure that the fix, HDOP and accuracy show. If the
    autopilot sends GPS_STATUS, make sure that the signal bars show.
12. Start the F9P and the M8P base. Make sure that the GPS tab shows the satellites of the receiver (UBX-NAV-SAT).

### 1.11 Betaflight

The read-only check is `betaflight::hardware` (testing/README.md). On 2026-12-08 it operated on a DAKEFPVF722 with
Betaflight 4.5.2 and a 4-in-1 ESC with four EFM8BB51 chips (BLHeli_S 16.7, layout B_X_20, settings at 0x3000):
identification, attitude, armed state, battery, the pass-through, and MSP after the session. Two findings:

- After the pass-through, Betaflight can take up to 3 s before it reads its USB port again. A board is now lost
  only after 6 s without an answer.
- The first ESC that a session connected to refused (4-way code 15), and the others then connected. Cause: an ESC
  firmware jumps to its bootloader only after its signal line was idle for some time (about 3 s here), and each
  connect try puts pulses on the line. The session now waits 4 s with idle lines before the first connect: then
  all four ESCs connected at the first try. The refusals of ESC 1 on the MicoAir743 (1.6.1, AM32 step 3) have
  probably the same cause.
- In the earlier sessions, ESC 1 refused in most reads. After about ten read-only sessions, the
  settings page of all four ESCs had changed: 0x3000 to 0x303F held BLHeli_S settings (some look like the
  defaults), and 0x3040 to 0x307F, where the layout and MCU tags were, was empty (0xFF). Nothing else was connected
  to the board. Probable cause: Oxide did not send the 4-way device reset before the exit, so the ESCs stayed in
  their bootloader while Betaflight sent DShot again. The configurators reset each ESC. Oxide now does the same
  (ArduPilot too), and the fake flight controller of `esc::tests` fails when an ESC stays in its bootloader.
  Still to do: confirm on hardware that the page does not change after many sessions (two dumps of ESC 2 with
  the reset were the same). Restore the tags of the four ESCs (3.2, step 3).
- Flash dumps of the four ESCs (`esc::hardware::dump_flash`, in `esc-backups`): all four are the same. Firmware
  code at 0x0000 to 0x155F, a jump to it at 0x2FFD, the settings page at 0x3000. The bootloader refuses reads
  from 0x3800. The bootloader itself is at 0xF000 (ESC configurator, Hardware/Silabs.js; the release files have it
  there too).

1. Connect a Betaflight 4.4 or 4.5 board by USB. Make sure that the vehicle shows after about 3 s, with the board
   name, the firmware version, the attitude and the battery voltage. Make sure that the board does not go to its
   bootloader or to the CLI.
2. Arm the board with the propellers removed (for example with a switch and `set small_angle = 180`). Make sure that
   the vehicle shows as armed. Betaflight puts ARM as bit 0 of the flight mode flags of MSP_STATUS.
3. Setup, ESC, with the battery connected and the propellers removed: connect and read BLHeli_S, Bluejay and AM32
   ESCs. Read the settings page before and after ten sessions and compare it (refer to the finding above). Make sure that the values agree with the ESC configurator. Disconnect: the attitude must continue.
4. Write one setting, power-cycle and read again.
5. Connect an ArduPilot board and a PX4 board by USB. Make sure that they connect as before. If one of them sends no
   MAVLink for 3 s, the probe asks it for MSP: ArduPilot answers with the variant ARDU. Make sure that Oxide then
   shows no Betaflight vehicle and connects with MAVLink.
6. PX4 with `SYS_USB_AUTO` = 1: make sure that the vehicle connects after the probe (about 4 s).
7. INAV: the probe gets the variant INAV. Oxide shows nothing. Decide if INAV is in scope.
8. Firmware tab, Betaflight: done on 2026-12-09 for the build path (`betaflight::hardware::flash_stable`, the code of
   the tab without the UI): the DAKEFPVF722 went from 4.5.2 to 2026.6.2 Stable in 112 s (35 s build, 52 s erase,
   write and read-back). The build had the 11 options of the old firmware. The settings stayed: the `diff all`
   after the flash differs only by the new empty `battery_profile` lines. Still to do: the same flash with the button
   in the tab, and a local .hex file with the procedure "unplug, push Flash, hold the boot button, connect".
9. Setup, Sensors on a Betaflight board: done read-only on 2026-12-09 (OMNIBUSF4SD, 4.5.2): gyro, accelerometer
   and barometer found with live values, no compass, GPS or rangefinder. Accelerometer calibration
   (`betaflight::hardware::calibrate_level`), board level: the accelerometer went from -0.010, -0.007, 1.016 g to
   0, 0, 1.000 g. The attitude showed -0.1° roll and +1.2° pitch (Oxide sign) after it, probably because of a gyro offset of
   12 deg/s (the board started while it moved). Still to do: the attitude after a start at rest, a board with a
   compass (30 s calibration) and a board with GPS (position on the map, satellites).
10. Parameters view on a Betaflight board: read done on 2026-12-09 (OMNIBUSF4SD, 4.5.2,
   `betaflight::hardware::read_all_settings` and `testing/debug.sh refresh`): 573 settings in 0.66 s, 162
   selection lists, 133 profile settings. The board restarted after `exit noreboot` (4.5.2 does not know it) and
   answered MSP again after 5 s on the same link. Still to do: a write on hardware (one setting, then back), and a
   read without a restart on Betaflight 4.5.4 or 2025.12.
11. Setup, Radio and Flight modes on a Betaflight board: read done on 2026-12-09 (OMNIBUSF4SD, 4.5.2, no receiver):
   the channel map AETR1234, 16 channels, the mode names and IDs (MSP version 2: the names of 32 modes are longer
   than 255 bytes) and 20 empty range slots. Still to do: with a receiver, the live bars and a mode that goes on with
   its switch; a save of a range and of the channel map on hardware.
12. Setup, Tuning, Ports, Configuration, Power, Safety and Motors on a Betaflight board: tested only with the
   fake board. Still to do: the look of each tab on hardware (`testing/debug.sh view tuning|ports|configuration`),
   a write of the hardware test `betaflight::hardware::write_setting_and_mode_and_back`, a simplified tuning
   slider on hardware, and the motor test with ESCs and motors without propellers. Known limit: Betaflight has no
   timeout for MSP_SET_MOTOR, so a motor keeps its speed when Oxide stops during a test.

## 2. Work that is not done

### 2.1 Missing functions

- SiK radio firmware. At this time, only flight controllers with the PX4 bootloader can be flashed.
- ExpressLRS MAVLink link:
  - Windows: the serialport crate sets DTR on open. The ELRS documentation tells QGroundControl users on Windows to
    set "Force DTR Low", because DTR can reboot or lock the TX module. An ELRS TX module has no USB identity of its
    own (CP210x, CH340 or ESP32 USB), so Oxide cannot select it automatically. Possible method: a "DTR low" option
    for each serial link. Linux sets DTR for a short time on each open; the ELRS documentation tells that Linux
    operates without a change.
  - A preset "ExpressLRS TX (460800)" in Add a link.
- RTSP and H.265 video in the Windows package. At this time, it receives only RTP/H.264 on UDP.
- OpenIPC:
  - The built-in RTL8812AU driver: the dynamic gain (DIG) uses the limits of rtw88 in monitor mode (IGI 0x1C to
    0x2A). Examine the range against the kernel driver.
  - The MAVLink uplink (WFB-ng radio port 144). It needs the transmit path: frame injection for a kernel driver,
    the TX side of the built-in driver. At this time, Oxide receives the video (radio port 0) and the telemetry
    (radio port 16) of the default link ID 7669206.
  - Examine the telemetry with a camera that sends MAVLink (`router: mavfwd` in `/etc/wfb.yaml`). On 2026-12-08 the
    test camera sent no frames on radio port 16. The frames of the other channel were the tunnel (radio port 0x20).
  - Examine the signal in dBm against the kernel driver (radiotap) and against wfb-ng. The SNR is not shown.
  - A channel scan to find the camera.
- Formation speed control: the leader is never slowed. If a follower is at its maximum speed and still falls
  behind, the formation stretches. Slow the leader as well.

### 2.2 Known limits

- The bootloader protocol revision 2 is not supported. Revisions 3 to 5 are supported.
- The map overlays (vehicle, route, traffic labels) use the dark palette in both themes. They have black outlines
  for contrast on the map imagery.
- egui cannot blur the background. The Glass theme uses transparency (84 %), a light edge and a soft shadow. The
  egui_glass crate blurs only a backdrop that is rendered again in each frame; not used because of the load on a
  laptop battery.

## 3. Future work

### 3.1 ArduPilot and PX4

Oxide has no separate mode for each autopilot. Each page shows the setup, the parameters, the flight modes and the
mission items of the connected autopilot. For ArduPilot, Oxide must do the work of Mission Planner. For PX4, it must
do the work of QGroundControl. Still to do:

- ArduPilot mission items: DO_JUMP and the conditional commands (CONDITION_DELAY, CONDITION_DISTANCE,
  CONDITION_YAW). At this time, the Plan view adds waypoint, spline, takeoff, loiter, land and return only.
- MAVLink signing (SETUP_SIGNING), for ArduPilot and for PX4.
- A log browser: charts of each field of a DataFlash or ULog file. The flight review shows a fixed set of charts.

### 3.2 ESC firmware

Flash ESC firmware through the pass-through of ArduPilot and Betaflight: Bluejay and AM32, and BLHeli_S 16.7 only
to go back from Bluejay or to repair an ESC. Not BLHeli_32 (closed, not distributable) and not BLHeli (Atmel,
obsolete). The firmware with the wrong target can switch the two transistors of a motor phase on together and
burn the ESC. Thus:

- The flash has its own tab in Setup ("ESC firmware"), apart from the ESC settings. It shows "HIGHLY EXPERIMENTAL"
  and "DANGEROUS" in the warning colour, and tells the risk before each step: a wrong or interrupted flash can make
  an ESC unserviceable or burn it. Each flash needs its own confirmation, with the propellers removed.
- Flash only when the layout tag in the ESC agrees with the target of the file. An ESC without a tag needs a
  separate recovery procedure with a manual target and a confirmation.
- Before each change, read the whole flash into a backup (`Session::read_flash`, done).
- Never erase or write the bootloader area. An interrupted flash then leaves an ESC that can be flashed again,
  except in two short windows of the order of the ESC configurator (`silabs_flash_plan`, tested step by step).
- Read back each page after the write. Still to do: keep the settings that have the same meaning in the two
  firmwares (the motor direction first). Now the settings go back to the defaults of the firmware.
- Release files: Bluejay and AM32 from their GitHub releases, BLHeli_S 16.7 from its repository. Still to do: a
  download in the tab, and a copy in the data folder for operation without network. Now the user picks a file.

Steps, each one with a test against the fake flight controller (`esc::tests`) before hardware:

1. Read-only dump of the flash: done (`esc::hardware::dump_flash`), on the four EFM8BB51 ESCs of 1.11.
2. Intel HEX reader, target from the file name and from the tags in the file: done (`ihex`, `esc::silabs_hex`).
   The official `B_X_20_REV16_7.HEX` agrees with the dumps of 1.11, except for the erased tags and the byte at
   0x300c.
3. Restore the settings page of an ESC from a release file of its target (the test ESCs of 1.11 lost their tags).
   Done on the fake (`Job::restore_tags`, `esc::hardware::restore_tags`): the code of the ESC must be the code of
   the file, the tags must be erased, and the settings of the ESC stay. Done on the four test ESCs (2026-12-08):
   only the 48 tag bytes changed. The first try found that Oxide ignored the erase answer of a real flight
   controller (each BLHeli_S settings write failed). In that try the ESC did not erase its page.
4. Flash Bluejay on one test ESC, then BLHeli_S 16.7 again: done (2026-12-08, `esc::hardware::flash_firmware`,
   Betaflight). ESC 1 got Bluejay 0.21.0 (B_X_20, 48 kHz), then BLHeli_S 16.7; after each flash, the dump was
   the same as the file. A flash takes 15 s after the 14 s backup. The audit found that the jump of the
   configurator goes to the bootloader at 0xF000 on the EFM8BB51, not to 0x3800. Still to do: a flash from the
   tab on hardware: done (2026-12-08, Betaflight): all four ESCs to Bluejay 0.21.0, then all four back to
   BLHeli_S 16.7, one at a time; after each run, the dump of each ESC was the same as the file. Still to do: on
   ArduPilot.
5. AM32 on the AM32 ESC of the MicoAir743 (the ARM order of the configurator: "FLASH FAIL" in the settings,
   pages from 0x1000, then the settings).

### 3.3 Other planned features

The README roadmap gives these features. They have no design yet.

- Betaflight over MSP (branch `dev-betaflight`). Done: the board detection, the attitude, battery and armed state,
  the ESC pass-through, the sensors (IMU, barometer, GPS, rangefinder, RC channels) and the accelerometer and
  compass calibration (`src/msp.rs`, `src/betaflight.rs`), the settings in the Parameters view (CLI), the radio
  channels with the channel map and the mode ranges. With a GPS
  fix, the vehicle shows on the map. Still to
  do: the hardware tests in 1.11, the text and array settings (`name`, `acc_calibration`), the settings of the PID
  and rate profiles that are not in use, the mode logic (AND, OR) and linked modes, the adjustment ranges, the PID and rate
  profile selection, the motor order and the mixer,
  the OSD, Blackbox logs in the flight review, the sensor chip names (CLI `sensor_hardware`, only outside the
  polls) and the accelerometer trim (MSP_ACC_TRIM).
- Betaflight firmware flash: done in the Firmware tab (2026-12-09), flashed on hardware (refer to 1.11, step 8). Still to do: restore the whole saved `diff all` through the CLI after a flash (now Load from file in Parameters
  restores only its `set` lines of the profiles in use; `feature`, `serial`, `aux` and the other lines need the
  Betaflight CLI), read protection (now the erase fails with a message), and the WinUSB driver on Windows.
- A flight logbook, preflight checklists, Remote ID and ArduPilot Lua scripts (upload with MAVLink FTP).
- A macOS package.
