# DESIGN.md — OxideGroundControl

This file is the source of the interface values. Read all of it before you change the UI. Use the values by their
token name in `src/ui/theme.rs`. When a value is missing, add it here and in `theme.rs` in the same change.

The text follows ASD-STE100 (Simplified Technical English).

Updated: 2026-12-08

## Direction

- **Concept:** The multifunction display of a glass cockpit. The map is the main display. Hairline-framed panels
  float above it. The panels use the B612 cockpit typeface and the aviation colour rules.
- **Qualities:** Legible at a glance, precise, calm.
- **Avoid:** Rounded SaaS cards and pill shapes, neon or cyan-on-black accents, tracked capital labels.
- **Motion:** Short and mechanical, like a backlit cockpit push-button. Colour changes take 80 ms. No idle
  movement. The only continuous movement is real data (attitude, map, progress).
- **Palette:** `assets/palette.png`. Rust (#B34C2A, the oxide of the name), amber, cream, olive and charcoal.
  The surfaces are warm charcoal and the text is cream.
- **Signature details:** Rust shows what the pilot commands: the mission route, the selected view, the selected
  mode and the primary action. State annunciators (ARMED, DISARMED, LINK LOST) use capitals, as in a cockpit.
- **Pool effects:** none.

## Code tokens

| Platform | File | Naming |
| --- | --- | --- |
| egui (Linux, Windows) | `src/ui/theme.rs` | `command()`, `SPACE_4`, `RADIUS_PANEL`, `TYPE_BODY` |

Units are egui points. One point is one pixel at 100 % scale.

## Fonts

| Role | Family | Fallback | Weights | Loading | Notes |
| --- | --- | --- | --- | --- | --- |
| UI text and numbers | B612 | egui default fonts | Regular, Bold | Bundled in `assets/fonts` (OFL) | Airbus cockpit typeface. Its figures are tabular (equal advance), so values keep their width. Latin only. |
| Identifiers | B612 Mono | egui default monospace | Regular | Bundled | Parameter names, port names, file paths. The mono face puts too much space around the decimal point for telemetry. |

The egui default fonts stay in the fallback chain. They supply symbols (▲ ▼ ✕ ⚠) that B612 does not have.

## Type scale

| Role | Token | Size | Family | Usage |
| --- | --- | --- | --- | --- |
| title | `TYPE_TITLE` | 18 | B612 Bold | Panel and window titles |
| readout | `TYPE_READOUT` | 22 | B612 | Primary telemetry values |
| body | `TYPE_BODY` | 14 | B612 | Text, buttons, fields |
| data | `TYPE_DATA` | 14 | B612 | Values in the top bar, tables and lists |
| identifier | `TextStyle::Monospace` | 14 | B612 Mono | Parameter names, port names, file paths |
| caption | `TYPE_CAPTION` | 12 | B612 | Value captions, secondary text |

Captions use sentence case. Only state annunciators use capitals.

## Colour

There are three themes: dark (the default), bright and glass. The user selects the theme in Settings. The code reads the
roles from `theme::palette()`, or with the accessor of the role (`theme::text()`). The light values come from the
same palette: cream surfaces, charcoal text, and dark tints of rust, olive and amber.

| Role | Accessor | Dark | Bright | Usage |
| --- | --- | --- | --- | --- |
| surface | `surface()` | #2A2A23 (charcoal) at 92 % | #F7EDDC (cream) at 92 % | Panels, top bar, windows |
| raised | `raised` | #36352D | #EDE1CA | Controls at rest |
| hover | `hover` | #424137 | #E4D6BC | Controls under the pointer |
| pressed | `pressed` | #4E4C41 | #D9C9AC | Controls while pressed |
| hairline | `hairline()` | #3D3C33 | #DCCFB7 | Panel frames and separators (decorative) |
| control stroke | `control_stroke` | #8C8778 | #7A7465 | Outline that identifies a control |
| text | `text()` | #F7EDDC (cream) | #2A2A23 (charcoal) | Main text and current values |
| muted | `muted()` | #B8AE9C | #5C574B | Captions, secondary text |
| command | `command()` | #F29C72 (rust, light tint) | #9A3B1C (rust, dark tint) | Route, selection outline, pilot-commanded values |
| command fill | `command_fill()` | #B34C2A (rust) | #B34C2A (rust) | Selected view, selected item, primary button |
| on command | `on_command()` | #F7EDDC | #F7EDDC | Text on the command fill |
| engaged | `engaged()` | #ABBD86 (olive, light tint) | #4E5B33 (olive, dark tint) | Normal or engaged state |
| caution | `caution()` | #F0B24A (amber) | #8A5700 (amber, dark tint) | Caution |
| warning | `warning()` | #FF7370 | #B0241D | Warning, failure. Not from the palette: red must stay different from rust. |
| field | `field` | #0B0F13 | #FFFAF1 | Text fields, empty video |
| spin CW | `spin_cw()` | #7FC97F | #2F6B2F | Clockwise propeller arrow in the motor diagram. Green, as in the ArduPilot diagrams. |
| spin CCW | `spin_ccw()` | #7FB2E5 | #24578F | Counter-clockwise propeller arrow in the motor diagram. Blue, as in the ArduPilot diagrams. |

Glass (`GLASS`) is a translucent look over the map, without blur:

| Role | Glass | Note |
| --- | --- | --- |
| surface | #121922 at 84 % | Cool tint. 84 % is the lowest value at which all pairs below pass over a white map tile |
| raised, hover, pressed | white at 8 %, 14 %, 22 % | Overlays on the surface |
| hairline | white at 20 % | The light edge of the glass |
| control stroke | white at 55 % | |
| text, muted | #F2F6FA, #C9D3DE | |
| command, command fill, on command | #A8D1FF, #2F6FD6, #FFFFFF | Blue in place of rust |
| engaged, caution, warning | #A8E09A, #F7CD66, #FF9A9A | Lighter tints for the lighter composite surface |
| field | black at 30 % | |
| spin CW, spin CCW | #9ADB9A, #A3CBF2 | |

Glass contrast, worst case (surface over white, composite #4C5259): text 7.3, all other text roles 5.3 or more,
muted / raised 5.6, on command / command fill 4.8, control stroke / surface 4.5, control stroke / raised 3.6.
Over black or a mid grey the values are higher. A real backdrop blur (for example the egui_glass crate) needs the
map as a live backdrop: one more render of the page each frame. Oxide does not do this because of the CPU and
GPU load on a laptop battery.

The confirm step of a vehicle command uses the dark caution value (#F0B24A) with black text in both themes. The
map overlays use the dark palette in both themes (refer to TODO.md, section 2.2).

Measured contrast pairs (on the opaque surface value):

| Pair | Dark | Bright | Requirement |
| --- | --- | --- | --- |
| text / surface | 12.5 | 12.5 | 4.5 |
| muted / surface | 6.6 | 6.2 | 4.5 |
| muted / raised | 5.6 | 5.6 | 4.5 |
| muted / field | 8.8 | 6.9 | 4.5 |
| on command / command fill | 4.54 | 4.54 | 4.5 |
| command / surface | 6.7 | 6.0 | 4.5 |
| engaged / surface | 7.1 | 6.3 | 4.5 |
| caution / surface | 7.7 | 5.3 | 4.5 |
| warning / surface | 5.5 | 5.8 | 4.5 |
| spin CW / surface | 7.3 | 5.5 | 4.5 |
| spin CCW / surface | 6.5 | 6.4 | 4.5 |
| black / confirm amber | 11.2 | 11.2 | 4.5 |
| control stroke / surface | 4.0 | 4.0 | 3 (non-text) |
| control stroke / raised | 3.4 | 3.6 | 3 (non-text) |
| chip text / chip fill (lowest) | 4.7 (warning) | 4.6 (caution) | 4.5 |

The palette olive (#6B7A4F) and rust (#B34C2A) are too dark for text or thin lines on charcoal, and too light on
cream. Thus, text and lines use tints. Rust is used as a fill only.

A state never uses colour alone. Annunciators have words. Messages at warning level or higher start with ⚠ and
their level word (WARNING, ERROR, CRITICAL) on a row tinted in their colour at 15 %: caution for warnings, warning
for errors. Debug messages use muted.

The message card is 460 wide with a list 180 high (`MESSAGES_WIDTH`, `MESSAGES_HEIGHT`). "Expand" makes the list
60 % of the window height (`MESSAGES_EXPANDED`); the width stays. The list keeps 500
messages and always shows its scroll bar. The "Time" toggle in the card title puts the local time (HH:MM:SS, in
`muted`) before each message. A long message wraps below its text, not below the time.

## Spacing

Scale: 4, 8, 12, 16, 24. Tokens: `SPACE_1` = 4, `SPACE_2` = 8, `SPACE_3` = 12, `SPACE_4` = 16, `SPACE_6` = 24.

- In a control (icon to label), caption to value: 4.
- Between items of a group (buttons, rows): 8.
- Between groups in a panel: 16.
- Panel padding: 16. It is never smaller than the gaps in the panel.
- Screen edge and space between floating panels: 12 (`EDGE`).
- The top bar goes across the full width. Each row is 48 high (`BAR_HEIGHT`). When its groups do not fit in one
  row, the vehicle state goes to a second row; in a narrow window the map controls too, and the second row wraps
  between its groups. Panels start 12 below the bar (`content_top()`), 60 for one row.

## Alignment

- Settings lists use a two-column grid: labels on one keyline, controls on a second keyline.
- A column of buttons uses one width (the panel width) and one height.
- Numbers that you compare are right-aligned. B612 figures are tabular.
- Panels on the left align to `EDGE`. Panels on the right align to the right `EDGE`.

## Radii

| Role | Token | Value |
| --- | --- | --- |
| control (button, field, chip, bar) | `RADIUS_CONTROL` | 2 |
| panel, window, menu | `RADIUS_PANEL` | 4 |
| control, Glass | `GLASS_RADIUS_CONTROL` | 8 |
| panel, window, menu, Glass | `GLASS_RADIUS_PANEL` | 14 |

Code reads the radius of the current theme with `radius_control()` and `radius_panel()`. Painted instruments
(gauges, bars) keep `RADIUS_CONTROL` in all themes.

No pill shapes. Inner radius is never larger than the outer radius.

## Borders and depth

- Panels: 1 pt hairline frame and one shadow (offset 0, 6; blur 20; black at 40 %). Glass: offset 0, 10; blur 32;
  black at 35 %.
- Controls: 1 pt control stroke frame. There is no shadow on a control.
- No glow and no highlight lines.

## Components

| Component | Height | Padding | Notes |
| --- | --- | --- | --- |
| Button | 28 | 12 × 4 | Raised fill. Primary: command fill. |
| Vehicle command button | 32 | 12 × 4 | Fly: two columns in the 240 wide command panel (Arm and Takeoff, Land and Return), Start mission at full width. Second click inside 4 s confirms: the button shows "Confirm?" on the confirm amber fill, and its tooltip names the command. |
| Field, combo box | 28 | 8 × 4 | |
| Icon button (`ICON_BUTTON`, `theme::icon_button`) | 24 × 24 | — | Raised fill. A 12 × 12 symbol in 1.5 pt lines in the text colour: Play, Stop, Minimize, Maximize, Restore, Expand, Shrink, Detach (a diagonal arrow that points out at both ends), Attach (two diagonal arrows that point in). The tooltip gives the name. `SPACE_1` between icon buttons. |
| Chip / annunciator (`CHIP_HEIGHT`) | 22 | 8 × 0, text centred | Colour at 10 % fill, 1 pt frame in the same colour |
| Progress bar | 8 | — | `RADIUS_CONTROL` |
| Section heading (`theme::section`) | — | 16 above, 4 below | Strong body text. Splits a Setup tab into sections. |
| Motor diagram (`MOTOR_DIAGRAM`) | 240 × 240 | — | Front at the top. Each motor circle holds its test name and, below it, its motor number with CW or CCW in `spin_cw` or `spin_ccw`. A spin arrow in the same colour goes around the circle. No text is outside the circle. The motor that turns has a `command` outline. |
| Motor slider (`MOTOR_SLIDER`) | 180 wide | — | The sliders and the motor diagram fit in the Setup content column. |
| ESC card (`ESC_CARD`) | 150 wide | 8 | Setup, ESC: one card for each ESC, in a row that wraps. 1 pt hairline frame, `command` frame when the ESC is selected. `RADIUS_CONTROL`. |
| Setting slider (`SETTING_SLIDER`) | 180 wide | — | Setup, ESC: a number setting. The value with its unit is at the right of the slider. |
| Mode range bar (`MODE_RANGE_BAR`) | 240 × 12 | — | Setup, Modes of Betaflight: the channel scale from 900 to 2100 µs on `hairline`, the activation range on `engaged` (`muted` when the mode is off), and the live channel value as a 2 pt `text` line. `RADIUS_CONTROL`. |
| Text field (`TEXT_FIELD`) | 160 wide | — | Setup, Configuration of Betaflight: one line of a text setting (craft name, pilot name), with a Write button. |
| OSD preview (`OSD_PREVIEW`) | 720 wide maximum, 16:9 (HD) or 4:3 (SD, analogue) | — | Setup, OSD: the character grid of the screen on `OSD_VIDEO` (#1C2228) with `OSD_GRID` lines (white at 6 %). With OpenIPC, the frame has 53 × 20 cells and an `OSD_REACH` line (white at 18 %) marks the 50 × 18 cells that X and Y reach, and a margin of 4 columns and 1 row for cells past the edge (`warning` at 35 %). Item text is white with a black edge, as the OSD shows it, in both themes. Each cell holds one character; a font symbol such as km/h is smaller to fit its cell. The selected item has a `command` frame, an item under the pointer a white frame at 35 %. An item that the OSD type does not draw is at 35 % opacity. |

## Layout

- The map fills the window. The top bar is docked at the top edge.
- Fly: instruments on the left, vehicle commands on the right, messages at the bottom left, video at the bottom
  right.
- Attitude instrument: 232 × 150, or 320 × 220 when large. The compass is a circle with the height of the
  attitude (beside it) or its width, maximum 220 (below it). The sky, the ground and the white symbols with a black
  edge are the same in both themes. The compass uses `command` for the heading arrow.
- Plan: mission panel on the left (380 wide), below its top-bar button.
- Formation: the leader route is the mission line (`command`). Follower routes are 1.5 wide in `text` with a dark
  edge, and an "F1" or "F2" marker at their start.
- Setup, Parameters and Settings: one centred panel, maximum `PANEL_WIDTH` (1040) wide. The map behind it is
  dimmed. The width does not change with the tab: content that is wider scrolls in the panel.
- Connections: a window of `LINKS_WIDTH` (860) for all tabs. Vehicle links is a table: link, state, packets,
  loss, received and sent. The numbers are right-aligned and are values for each second; the loss is for the last
  10 s, with the total in the tooltip. Telemetry radios: the unit dropdown and the Signal and Settings buttons in
  one row, then the signal or the settings of the unit. The Settings button of the Telemetry radio window opens the
  settings of its unit.
- Telemetry radio: a window of `RADIO_WIDTH` (640), from a click on the Telemetry and Link loss readouts in the top bar.
  The readouts show only when there is a telemetry radio. The readouts are in two pairs of columns, as in the GPS
  window. Below them are three strip graphs of the last 5 minutes, `RADIO_GRAPH_HEIGHT` (240) high together, each
  with its own scale on the right and its legend on the left: signal (`text`), remote signal (`command`) and noise
  (`muted`), only for a unit that sends RADIO_STATUS; packets (`text`); loss (`caution`). A line has a gap where samples are missing. Loss: 2 % or less is `text`, 10 % or less
  `caution`, more `warning`. The signal view of the Telemetry radios tab is the same.
  In the window, the signal, remote signal, SNR and loss values have the colour of their band: `engaged` (good),
  `caution` (weak) or `warning` (bad). In the top bar, the Telemetry readout has the colour of the signal band, also
  `engaged` when good. A good Link loss stays `text`, as the GPS and battery readouts.
  A quality ribbon (`RADIO_RIBBON`, 64 × 4) is beside each signal and SNR value: the bad, weak and good bands in
  `warning`, `caution` and `engaged`, with no radius, and a 2 × 12 marker in `text` (with a 1 pt `surface` edge) at
  the value. Without a value the bands are at 35 % opacity and there is no marker. The tooltip of the ribbon gives
  the limits in words, so that the state does not use colour alone. The limits come from the scale of the radio
  (DroneBridge dBm or percent, SiK, ExpressLRS).
- RC link: a window of `RADIO_WIDTH` (640), from a click on the RC link readout in the top bar. The readout shows when
  the autopilot reports an RC receiver (SYS_STATUS) or an RSSI (RC_CHANNELS). Its value is Failsafe (`warning`), the
  signal in percent in the colour of its band, OK (`text`) without an RSSI, or a dash (`muted`). The window has the
  receiver state, the signal with a ribbon, the channel count, the CRSF packet and telemetry rates and the RSSI
  source in one pair of columns, then one strip graph of the signal of the last 5 minutes, a third of
  `RADIO_GRAPH_HEIGHT` high. The band is the link quality band (as ExpressLRS) when RSSI_TYPE is 3 and bit 11 of
  RC_OPTIONS is set, else the percent band.
- Video panel: `VIDEO_WIDTH` (320) wide, or 60 % of the window width after Expand. The title row has icon buttons
  only: Play (Stop) after the title, and at the right Detach, Expand (Shrink), Minimize and Maximize. Minimize keeps
  only the title row, with Restore at the right. Maximize puts the video over the whole window in the `Foreground`
  order, on `field`, with its aspect ratio, and Play (Stop) and Restore at the top right (`EDGE` from the corner).
  Esc also restores. Detach shows the video in its own system window (960 × 540, 320 × 180 minimum), on `field`,
  with Play (Stop) and Attach at the top right; the panel is not shown then. Attach, or closing that window, puts
  the video back into the panel. Without a picture, the video area shows the error or what the link waits for, in a
  caption in `muted`.
- Video info line: when there is a stream or an OpenIPC signal, below the picture in the panel, and at the bottom left over the picture
  (maximized, detached) on `surface` at 80 % with `RADIUS_CONTROL`. Separate captions with `SPACE_3` between them:
  codec and size, fps, Mbit/s, signal in dBm, loss in percent, FEC fragments per second. The signal has the colour
  of its band (`Scale::Dbm`), the loss the colour of `Quality::of_loss`; the other values are `muted`. Each value
  has a tooltip. Settings, Video, Information turns the line off.
- Settings, Video: Apply is available only when the settings differ from the running video. No reset button.
- Diagnostic log: a window 900 wide. Filters in one row, then one line for each entry in Monospace: time and module
  in `muted`, the level (WARN in `caution`, ERROR in `warning`), the text in `text`. A long line is cut; its
  tooltip has the full text. The list stays at the bottom while new entries come.
- Flight review report (HTML, outside egui): white or `#191919` surface after the system theme, system font 14 px.
  Line charts 220 px high with recessive grid and axes; lines 1.5 px; setpoints dashed in their own colour. Series
  colours in a fixed order (blue, orange, aqua, yellow, magenta, green, violet, red), at most eight in a chart, no
  generated colours. Flight modes are bands at 10 % opacity behind the lines. A legend above each chart with two
  lines or more. A crosshair with a tooltip on hover. Print: A4, 12 mm margins, no chart cut between pages.
- Windows (Links, Vehicle GPS, Battery, MAVLink inspector, Diagnostic log, Offline maps) use the `Foreground` order: the Messages
  and Video panels of the Fly view must not cover them. A window with a fixed height starts below the top bar
  (`content_top` + `SPACE_6`) and gets lower on a low screen.
- Vehicle GPS and Battery: windows of `GPS_WIDTH` and `BATTERY_WIDTH` (640), from a click on their readouts in the
  top bar (`theme::clickable_readouts`). On hover the readouts look like a button: `hover` fill (`pressed` while pressed) and a `control_stroke` frame, with the 80 ms colour change. While the window is open they have a `command` frame.
  The discharge graph is `BATTERY_GRAPH_HEIGHT` (220) high: voltage in `text`, current in `command`. The GPS graph
  is `GPS_GRAPH_HEIGHT` (160) high: the fix type as steps in `text` on `hairline` levels (names on the left), the
  satellites in `command` (scale on the right, 5 or 10 for each level). The GPS values are in two pairs of columns.
  On a low screen the GPS graph gets lower, to `GPS_GRAPH_MIN` (100), so that the window stays below the top bar
  without a scroll bar.
- The Setup content column has a fixed width. Content that is wider scrolls; the panel does not move.
- The minimum window is 1024 × 640.

## Motion

- `animation_time` = 0.08 s for hover and press colour changes.
- egui cannot do spring, scale or position transitions on standard widgets. This is a known limit
  (refer to Discrepancies).
- No pulse and no idle animation. A spinner shows only while an operation runs.
- The attitude instrument and the compass move between the ATTITUDE messages: they continue with the last
  rates for a maximum of 0.5 s and follow the vehicle with a 0.1 s lag. "Smooth movement" in their right-click
  menu turns this off.

## Voice and copy

- Sentence case. Plain verbs on buttons: "Upload", "Flash", "Calibrate".
- An action keeps its name: the button "Upload" gives the message "Mission uploaded".
- Error text tells what went wrong and what to do.
- No meta strings with middle dots. Use separate readouts.
- Units: metres, m/s, volts, degrees. A space between the number and the unit.

## Prohibited patterns

`lazy-cool`, `glow-shadow`, `tracked-caps-label` (except annunciators), `template-punctuation`,
`helper-text-by-default`, `label-paraphrase`, `emoji-icon`.

## Discrepancies and exceptions

| Rule | Scope | Reason | Source |
| --- | --- | --- | --- |
| Press feedback is a colour change only | All egui widgets | egui does not support scale or spring on standard widgets | Platform limit |
| Capitals on annunciators | Top bar state chip | Cockpit annunciator convention | Direction |
| Panel fill at 92 % opacity | Floating panels | Map context stays visible at the edges. Text contrast is measured on the opaque value. | Direction |
| Opaque fill | "Connections" window | The window opens above the Setup and Parameters panels. Their text must not show through. | Legibility |
