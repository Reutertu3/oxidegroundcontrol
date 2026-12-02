# DESIGN.md — OxideGroundControl

This file is the source of the interface values. Read all of it before you change the UI. Use the values by their
token name in `src/ui/theme.rs`. When a value is missing, add it here and in `theme.rs` in the same change.

The text follows ASD-STE100 (Simplified Technical English).

Updated: 2026-12-03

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
| egui (Linux, Windows) | `src/ui/theme.rs` | `COMMAND`, `SPACE_4`, `RADIUS_PANEL`, `TYPE_BODY` |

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

| Role | Token | Value | Usage |
| --- | --- | --- | --- |
| surface | `SURFACE` | #2A2A23 (charcoal) at 92 % | Panels, top bar, windows |
| raised | `RAISED` | #36352D | Controls at rest |
| hover | `HOVER` | #424137 | Controls under the pointer |
| pressed | `PRESSED` | #4E4C41 | Controls while pressed |
| hairline | `HAIRLINE` | #3D3C33 | Panel frames and separators (decorative) |
| control stroke | `CONTROL_STROKE` | #8C8778 | Outline that identifies a control |
| text | `TEXT` | #F7EDDC (cream) | Main text and current values |
| muted | `MUTED` | #B8AE9C | Captions, secondary text |
| command | `COMMAND` | #F29C72 (rust, light tint) | Route, selection outline, pilot-commanded values |
| command fill | `COMMAND_FILL` | #B34C2A (rust) | Selected view, selected item, primary button |
| engaged | `ENGAGED` | #ABBD86 (olive, light tint) | Normal or engaged state |
| caution | `CAUTION` | #F0B24A (amber) | Caution, confirm step of a vehicle command |
| warning | `WARNING` | #FF7370 | Warning, failure. Not from the palette: red must stay different from rust. |

Measured contrast pairs (on the opaque surface value):

| Pair | Ratio | Requirement |
| --- | --- | --- |
| text / surface | 12.5 | 4.5 |
| muted / surface | 6.6 | 4.5 |
| muted / raised | 5.6 | 4.5 |
| text / command fill | 4.54 | 4.5 |
| command / surface | 6.7 | 4.5 |
| engaged / surface | 7.1 | 4.5 |
| warning / surface | 5.5 | 4.5 |
| black / caution | 11.2 | 4.5 |
| control stroke / surface | 4.0 | 3 (non-text) |
| chip text / chip fill (lowest: warning) | 4.7 | 4.5 |

The palette olive (#6B7A4F) and rust (#B34C2A) are too dark for text or thin lines on charcoal. Thus, text and lines
use the light tints. Rust is used as a fill only.

A state never uses colour alone. Annunciators have words. Messages at warning level or higher start with ⚠.

## Spacing

Scale: 4, 8, 12, 16, 24. Tokens: `SPACE_1` = 4, `SPACE_2` = 8, `SPACE_3` = 12, `SPACE_4` = 16, `SPACE_6` = 24.

- In a control (icon to label), caption to value: 4.
- Between items of a group (buttons, rows): 8.
- Between groups in a panel: 16.
- Panel padding: 16. It is never smaller than the gaps in the panel.
- Screen edge and space between floating panels: 12 (`EDGE`).
- The top bar is 48 high (`BAR_HEIGHT`) and goes across the full width. Panels start at `CONTENT_TOP` = 60.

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

No pill shapes. Inner radius is never larger than the outer radius.

## Borders and depth

- Panels: 1 pt `HAIRLINE` frame and one shadow (offset 0, 6; blur 20; black at 40 %).
- Controls: 1 pt `CONTROL_STROKE` frame. There is no shadow on a control.
- No glow and no highlight lines.

## Components

| Component | Height | Padding | Notes |
| --- | --- | --- | --- |
| Button | 28 | 12 × 4 | `RAISED` fill. Primary: `COMMAND_FILL`. |
| Vehicle command button | 32 | 12 × 4 | Full panel width. Second click inside 4 s confirms (`CAUTION` fill). |
| Field, combo box | 28 | 8 × 4 | |
| Chip / annunciator (`CHIP_HEIGHT`) | 22 | 8 × 0, text centred | Colour at 10 % fill, 1 pt frame in the same colour |
| Progress bar | 8 | — | `RADIUS_CONTROL` |

## Layout

- The map fills the window. The top bar is docked at the top edge.
- Fly: instruments on the left, vehicle commands on the right, messages at the bottom left, video at the bottom
  right.
- Plan: mission panel on the right (380 wide).
- Setup and Parameters: one centred panel, maximum 900 wide. The map behind it is dimmed.
- The minimum window is 1024 × 640.

## Motion

- `animation_time` = 0.08 s for hover and press colour changes.
- egui cannot do spring, scale or position transitions on standard widgets. This is a known limit
  (refer to Discrepancies).
- No pulse and no idle animation. A spinner shows only while an operation runs.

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
