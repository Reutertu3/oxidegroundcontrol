//! Setup, OSD: the screen layout of the ArduPilot OSD, as in Mission Planner. The items come from the parameters
//! of the vehicle (OSDn_<ITEM>_EN, _X, _Y), so that items of a new firmware also show. The preview draws each item
//! with sample text on the character grid of the screen: analogue (MAX7456, PAL or NTSC) or digital (MSP
//! DisplayPort, SD or HD). Changes are staged as all Setup changes and go to the vehicle with "Write".

use eframe::egui::{self, Align2, Color32, FontId, Pos2, Rect, RichText, Sense, Stroke, Vec2};

use super::setup::Options;
use super::{App, theme};
use crate::manager::{VehicleCmd, VehicleCtx};
use crate::vehicle::Firmware;

/// The editor state that is not in the parameters.
#[derive(Default)]
pub(super) struct Editor {
    screen: u8,
    selected: Option<String>,
    /// Analogue only: show the NTSC grid. The OSD chip finds the standard from the camera.
    ntsc: bool,
    /// The item that moves, its cell at the drag start and the drag distance in points.
    drag: Option<(String, (i32, i32), Vec2)>,
}

/// The character grid of a screen.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Grid {
    pub cols: i32,
    pub rows: i32,
    /// Rows from the bottom that NTSC does not show.
    pub ntsc_cut: i32,
    pub hd: bool,
    /// The cells of the whole video frame: the grid is at its top left.
    pub frame: (i32, i32),
    /// OSD_OPTIONS bit 0: a decimal point goes into the cell of the digit before it.
    pub pack: bool,
}

impl Grid {
    /// OpenIPC (msposd) draws the HD 50 × 18 grid on 53 × 20 cells of the video, as measured on the test drone.
    pub(super) fn on_openipc(self) -> Self {
        if (self.cols, self.rows) == (50, 18) {
            Self {
                frame: (53, 20),
                ..self
            }
        } else {
            self
        }
    }
}

const MAX7456: f64 = 1.0;
const MSP_DISPLAYPORT: f64 = 5.0;

/// The grid from OSD_TYPE, OSD_TYPE2 and the text resolution of the screen.
pub(super) fn grid(osd_type: f64, osd_type2: f64, txt_res: f64, ntsc: bool) -> Grid {
    let sd = Grid {
        cols: 30,
        rows: 16,
        ntsc_cut: 0,
        hd: false,
        frame: (30, 16),
        pack: false,
    };
    if osd_type == MSP_DISPLAYPORT || osd_type2 == MSP_DISPLAYPORT {
        // OSDn_TXT_RES, ArduPilot 4.4 and later.
        return match txt_res as i32 {
            1 => Grid {
                cols: 50,
                rows: 18,
                hd: true,
                frame: (50, 18),
                ..sd
            },
            2 => Grid {
                cols: 60,
                rows: 22,
                hd: true,
                frame: (60, 22),
                ..sd
            },
            _ => sd,
        };
    }
    if osd_type == MAX7456 && ntsc {
        return Grid { ntsc_cut: 3, ..sd };
    }
    sd
}

const TXT_RES: Options = &[(0.0, "SD 30 × 16"), (1.0, "HD 50 × 18"), (2.0, "HD 60 × 22")];
const OSD_TYPES: Options = &[
    (0.0, "None"),
    (1.0, "Analogue (MAX7456)"),
    (2.0, "SITL"),
    (3.0, "MSP (DJI goggles, legacy)"),
    (4.0, "Telemetry only (CRSF menus)"),
    (5.0, "Digital (MSP DisplayPort)"),
];
const SWITCH_METHODS: Options = &[
    (0.0, "Next screen at each switch change"),
    (1.0, "Screen of the PWM range"),
    (2.0, "Next screen at each switch high"),
];

/// How the OSD draws an item: the offset of its first cell from (X, Y) and its sample lines, with the cell widths of
/// AP_OSD_Screen.cpp (ArduPilot 4.7). ArduPilot draws the horizon, the crosshair and the compass ribbon around
/// (X, Y); the other items start at (X, Y). "{km/h}" is one cell: a symbol of the OSD font.
// ponytail: fixed samples per item; a new item shows its name until it gets a sample here.
pub(super) fn shape(item: &str) -> ((i32, i32), Vec<&'static str>) {
    let one = |s: &'static str| ((0, 0), vec![s]);
    match item {
        "ALTITUDE" => one(" 123{m}"),
        "BAT_VOLT" | "BAT2_VLT" => one("▮12.6V"),
        "AVGCELLV" | "RESTVOLT" | "ACRVOLT" => one("▮4.12V"),
        "RSSI" => one("◴99"),
        "RSSIDBM" => one("◴ -95{dBm}"),
        "LINK_Q" => one("{LQ}99"),
        "CURRENT" | "CURRENT2" | "ESCAMPS" => one("12.3A"),
        "BATUSED" | "BAT2USED" => one("1234{mAh}"),
        "SATS" => one("◖◗14"),
        "FLTMODE" => one("LOIT◇"),
        "MESSAGE" => one("PreArm: Throttle too high"),
        "GSPEED" => one("≫↗ 54{km/h}"),
        "ASPEED" | "ASPD1" | "ASPD2" => one("A  54{km/h}"),
        "VSPEED" => one("↑1.2{m/s}"),
        "HORIZON" => ((-4, 0), vec!["────◦────"]),
        "CRSSHAIR" => ((-1, 0), vec!["─+─"]),
        "COMPASS" => ((-4, 0), vec!["·N·|·|·E·"]),
        "HEADING" => one("123°"),
        "HOME" => one("⌂↑ 123{m}"),
        "HOMEDIST" => one("⌂ 123{m}"),
        "HOMEDIR" => one("↑"),
        "THROTTLE" => one(" 45%"),
        "WIND" => one("≋↙ 3.1{m/s}"),
        "ESCTEMP" | "TEMP" | "BTEMP" | "ATEMP" => one(" 25{°C}"),
        "ESCRPM" => one("12.3k{rpm}"),
        "RPM" => one("1234{rpm}"),
        "GPSLAT" => one("◎  51.4933536"),
        "GPSLONG" => one("◎   7.4245319"),
        "ROLL" => one("↻ 12°"),
        "PITCH" => one("↕  5°"),
        "HDOP" => one("HD0.80"),
        "WAYPOINT" => one("W 3↑ 123{m}"),
        "XTRACK" => one("⊣  12{m}"),
        "DIST" => one("∑ 345{m}"),
        "FLTIME" => one("⏱  1:23"),
        "CLIMBEFF" => one("↗E12.3{m/Ah}"),
        "EFF" => one("E123{mAh}"),
        "CLK" => one("◷12:34"),
        "POWER" => one(" 123W"),
        "CELLVOLT" => one("4.12V"),
        "BATTBAR" => one("▮▮▮▮▮▯"),
        "ARMING" => one("{ARM}"),
        "PLUSCODE" => one("9F37FC2P+CR"),
        "CALLSIGN" => one("DL1ABC"),
        "VTX_PWR" => one(" 800{mW}"),
        "RC_PWR" => one("250{mW}"),
        "RC_SNR" => one("{SNR} 12{dB}"),
        "RC_ANT" => one("{ANT}1"),
        "RC_LQ" => one("{LQ} 2:99"),
        "TER_HGT" => one(" 123{m}⊥"),
        "FENCE" => one("▱"),
        "RNGF" => one("↧ 1.2{m}"),
        "SIDEBARS" => {
            const SIDE: &str = "    │           │";
            (
                (0, 0),
                vec![SIDE, SIDE, SIDE, " 54{km/h}◂           ▸123{m}", SIDE, SIDE, SIDE],
            )
        }
        "STATS" => (
            (0, 0),
            vec!["  MAX", "≫  54{km/h}", " 45.6A", "  123{m}", "⌂ 456{m}", "∑1234{m}"],
        ),
        _ => ((0, 0), Vec::new()),
    }
}

/// The cells of a sample line: one character, or one "{symbol}". A space is an empty cell. With `pack`, a decimal
/// point goes into the cell of the digit before it.
fn cells(line: &str, pack: bool) -> Vec<String> {
    let mut out: Vec<String> = Vec::new();
    let mut chars = line.chars();
    while let Some(c) = chars.next() {
        if pack
            && c == '.'
            && let Some(last) = out.last_mut()
            && last.len() == 1
            && last.bytes().all(|b| b.is_ascii_digit())
        {
            last.push('.');
            continue;
        }
        out.push(match c {
            '{' => chars.by_ref().take_while(|c| *c != '}').collect(),
            c => c.to_string(),
        });
    }
    out
}

/// Items that only the MSP OSD (OSD_TYPE 3, DJI goggles) draws, from their ArduPilot documentation.
const MSP_ONLY: [&str; 7] = [
    "CRSSHAIR", "HOMEDIST", "HOMEDIR", "POWER", "CELLVOLT", "BATTBAR", "ARMING",
];
const MSP: f64 = 3.0;

fn msp_only(item: &str) -> bool {
    MSP_ONLY.contains(&item)
}

/// The cells of an item at (x, y): the first column and row, the width and the height.
fn extent(item: &str, x: i32, y: i32, pack: bool) -> (i32, i32, i32, i32) {
    let ((dx, dy), lines) = shape(item);
    let width = lines.iter().map(|l| cells(l, pack).len()).max().unwrap_or(item.len()) as i32;
    (x + dx, y + dy, width.max(1), (lines.len() as i32).max(1))
}

/// (X, Y) on `grid` for an item: (X, Y) and the first cell of the item are on the grid. ArduPilot does not cut
/// an item at the edge: the video system shows or cuts the cells past it (OpenIPC shows 53 columns).
pub(super) fn clamp(item: &str, x: i32, y: i32, grid: Grid) -> (i32, i32) {
    let (x0, y0, ..) = extent(item, x, y, grid.pack);
    let fit = |pos: i32, first: i32, cells: i32| pos.min(cells - 1).max(pos - first).max(0);
    (fit(x, x0, grid.cols), fit(y, y0, grid.rows))
}

/// (X, Y) on the grid so that all cells of the item are in the video frame, as far as the item fits.
fn fit_inside(item: &str, x: i32, y: i32, grid: Grid) -> (i32, i32) {
    let (x0, y0, w, h) = extent(item, x, y, grid.pack);
    let fit = |pos: i32, off: i32, size: i32, frame: i32, cells: i32| {
        pos.min(frame - size - off).min(cells - 1).max(-off).max(0)
    };
    (
        fit(x, x0 - x, w, grid.frame.0, grid.cols),
        fit(y, y0 - y, h, grid.frame.1 - grid.ntsc_cut, grid.rows),
    )
}

/// True when cells of the item are past the right or the bottom edge of the video frame.
fn past_edge(item: &str, x: i32, y: i32, grid: Grid) -> bool {
    let (x0, y0, w, h) = extent(item, x, y, grid.pack);
    x0 + w > grid.frame.0 || y0 + h > grid.frame.1 - grid.ntsc_cut
}

/// The items of screen `n`: the names that have _EN, _X and _Y parameters.
pub(super) fn items(params: &std::collections::BTreeMap<String, crate::params::Param>, n: u8) -> Vec<String> {
    let prefix = format!("OSD{n}_");
    params
        .range(prefix.clone()..)
        .take_while(|(k, _)| k.starts_with(&prefix))
        .filter_map(|(k, _)| k.strip_prefix(&prefix)?.strip_suffix("_EN").map(str::to_string))
        .filter(|item| {
            ["X", "Y"]
                .iter()
                .all(|a| params.contains_key(&format!("{prefix}{item}_{a}")))
        })
        .collect()
}

/// A short name from the documentation: "Enables display of altitude AGL" gives "Altitude AGL". The first clause
/// of a long description, cut at a word when it is still long.
fn label(item: &str, description: Option<&str>) -> String {
    const MAX: usize = 44;
    let Some(d) = description.filter(|d| !d.trim().is_empty()) else {
        return item.replace('_', " ");
    };
    let mut t = ["Enables display of ", "Displays the ", "Displays ", "Enables "]
        .iter()
        .find_map(|p| d.strip_prefix(p))
        .unwrap_or(d)
        .trim();
    for end in [". ", ", ", " (", " being "] {
        t = t.split(end).next().unwrap_or(t);
    }
    let t = t.trim_end_matches('.');
    let mut out = String::new();
    for word in t.split(' ') {
        if !out.is_empty() && out.chars().count() + 1 + word.chars().count() > MAX {
            out.push('…');
            break;
        }
        if !out.is_empty() {
            out.push(' ');
        }
        out.push_str(word);
    }
    let mut c = out.chars();
    c.next()
        .map_or_else(String::new, |f| f.to_uppercase().chain(c).collect())
}

impl App {
    pub(super) fn osd_tab(&mut self, ui: &mut egui::Ui, s: &VehicleCtx) {
        if s.vehicle.firmware != Firmware::ArduPilot || !s.params.params.contains_key("OSD_TYPE") {
            ui.label(theme::caption(
                "The vehicle has no OSD parameters. The OSD editor is for ArduPilot with OSD support.",
            ));
            return;
        }
        let value = |app: &App, name: &str| {
            app.param_changes
                .get(name)
                .copied()
                .or_else(|| s.params.params.get(name).map(|p| p.value))
        };
        let screens: Vec<u8> = (1..=4)
            .filter(|n| s.params.params.contains_key(&format!("OSD{n}_ENABLE")))
            .collect();
        let Some(&first) = screens.first() else {
            self.osd_common(ui, s);
            return;
        };
        if !screens.contains(&self.osd.screen) {
            self.osd.screen = first;
        }
        ui.horizontal(|ui| {
            for n in &screens {
                let on = value(self, &format!("OSD{n}_ENABLE")).is_some_and(|v| v != 0.0);
                let text = if on {
                    format!("Screen {n}")
                } else {
                    format!("Screen {n} (off)")
                };
                if ui.selectable_label(self.osd.screen == *n, text).clicked() {
                    self.osd.screen = *n;
                    self.osd.selected = None;
                }
            }
        });
        let n = self.osd.screen;
        let p = |what: &str| format!("OSD{n}_{what}");
        let osd_type = value(self, "OSD_TYPE").unwrap_or(0.0);
        let osd_type2 = value(self, "OSD_TYPE2").unwrap_or(0.0);
        let msp = osd_type == MSP || osd_type2 == MSP;
        let names = items(&s.params.params, n);
        if names.is_empty() {
            ui.add_space(theme::SPACE_2);
            ui.label(theme::caption(
                "ArduPilot shows the items of a screen only when the screen is on. Set \"Show this screen\" to Yes, \
                 write it, then refresh the parameters.",
            ));
            if ui.button("Refresh parameters").clicked() {
                self.cmd(VehicleCmd::RequestParams);
            }
            self.osd_settings(ui, s, n);
            return;
        }
        let mut grid = grid(
            osd_type,
            osd_type2,
            value(self, &p("TXT_RES")).unwrap_or(0.0),
            self.osd.ntsc,
        );
        grid.pack = value(self, "OSD_OPTIONS").is_some_and(|o| o as i32 & 1 != 0);
        if self.video_config.link == crate::video::Link::OpenIpc {
            grid = grid.on_openipc();
        }
        let docs = self.param_docs(ui.ctx(), s).0;
        let description = |item: &str| {
            docs.as_ref()
                .and_then(|d| d.get(&format!("OSD{n}_{item}_EN")))
                .map(|m| m.description.clone())
        };
        let read = |app: &App, item: &str| {
            let get = |a: &str| value(app, &format!("OSD{n}_{item}_{a}")).unwrap_or(0.0);
            (get("EN") != 0.0, get("X") as i32, get("Y") as i32)
        };

        theme::section(ui, "Layout");
        ui.label(theme::caption(
            "Drag an item to move it. Arrow keys move the selected item by one cell. The samples show the size of \
             each item; the font of the video system draws the real symbols.",
        ));
        ui.add_space(theme::SPACE_2);
        let shown: Vec<(String, i32, i32)> = names
            .iter()
            .filter_map(|item| {
                let (on, x, y) = read(self, item);
                on.then(|| (item.clone(), x, y))
            })
            .collect();
        self.osd_preview(ui, s, n, grid, msp, &shown);
        let past: Vec<&(String, i32, i32)> = shown.iter().filter(|(i, x, y)| past_edge(i, *x, *y, grid)).collect();
        if !past.is_empty() {
            ui.horizontal_wrapped(|ui| {
                ui.label(
                    theme::caption(format!(
                        "{} items reach past the edge of the video ({} × {} characters). The video system can cut them.",
                        past.len(),
                        grid.frame.0,
                        grid.frame.1 - grid.ntsc_cut
                    ))
                    .color(theme::caution()),
                );
                if ui.button("Move items onto the screen").clicked() {
                    for (item, x, y) in past {
                        let (fx, fy) = fit_inside(item, *x, *y, grid);
                        self.osd_move(s, n, item, fx, fy);
                    }
                }
            });
        }

        theme::section(ui, "Items");
        egui::Grid::new("osd_items")
            .num_columns(4)
            .spacing([theme::SPACE_4, theme::SPACE_1])
            .striped(true)
            .show(ui, |ui| {
                for head in ["Show", "Item", "X", "Y"] {
                    ui.label(theme::caption(head));
                }
                ui.end_row();
                for item in &names {
                    let (on, x, y) = read(self, item);
                    let current = |a: &str| {
                        s.params
                            .params
                            .get(&format!("OSD{n}_{item}_{a}"))
                            .map_or(0.0, |p| p.value)
                    };
                    let mut show = on;
                    if ui.checkbox(&mut show, "").changed() {
                        self.stage(&format!("OSD{n}_{item}_EN"), f64::from(u8::from(show)), current("EN"));
                        if show {
                            // A new item starts on the screen.
                            let (cx, cy) = clamp(item, x, y, grid);
                            self.osd_move(s, n, item, cx, cy);
                        }
                    }
                    let selected = self.osd.selected.as_deref() == Some(item.as_str());
                    let text = label(item, description(item).as_deref());
                    let mut name = RichText::new(text);
                    if !on {
                        name = name.color(theme::muted());
                    }
                    let name_cell = ui.horizontal(|ui| {
                        let r = ui
                            .selectable_label(selected, name)
                            .on_hover_text(format!("OSD{n}_{item}_*"));
                        if msp_only(item) && !msp {
                            ui.label(theme::caption("Only with OSD type MSP"));
                        } else if on && past_edge(item, x, y, grid) {
                            ui.label(theme::caption("Past the edge").color(theme::caution()));
                        }
                        r.clicked()
                    });
                    if name_cell.inner {
                        self.osd.selected = Some(item.clone());
                    }
                    let (mut nx, mut ny) = (x, y);
                    // Only an edit is clamped: a value from the vehicle stays, also while the grid is not known yet.
                    let field = |v, max| egui::DragValue::new(v).range(0..=max).clamp_existing_to_range(false);
                    let rx = ui.add(field(&mut nx, grid.cols - 1));
                    let ry = ui.add(field(&mut ny, grid.rows - 1));
                    if rx.changed() || ry.changed() {
                        self.osd_move(s, n, item, nx, ny);
                    }
                    ui.end_row();
                }
            });
        self.osd_settings(ui, s, n);
    }

    /// The settings of screen `n` and of the OSD.
    fn osd_settings(&mut self, ui: &mut egui::Ui, s: &VehicleCtx, n: u8) {
        let value = |app: &App, name: &str| {
            app.param_changes
                .get(name)
                .copied()
                .or_else(|| s.params.params.get(name).map(|p| p.value))
        };
        let p = |what: &str| format!("OSD{n}_{what}");
        let osd_type = value(self, "OSD_TYPE").unwrap_or(0.0);
        let digital = osd_type == MSP_DISPLAYPORT || value(self, "OSD_TYPE2") == Some(MSP_DISPLAYPORT);
        theme::section(ui, "Screen settings");
        egui::Grid::new("osd_screen")
            .num_columns(2)
            .spacing(super::setup::GRID)
            .show(ui, |ui| {
                self.param_row(
                    ui,
                    s,
                    &p("ENABLE"),
                    "Show this screen",
                    "",
                    Some(&[(0.0, "No"), (1.0, "Yes")]),
                );
                if digital {
                    self.param_row(ui, s, &p("TXT_RES"), "Resolution", "", Some(TXT_RES));
                    self.param_row(ui, s, &p("FONT"), "Font", "", None);
                } else if osd_type == MAX7456 {
                    ui.label("Video standard");
                    ui.horizontal(|ui| {
                        ui.selectable_value(&mut self.osd.ntsc, false, "PAL 30 × 16");
                        ui.selectable_value(&mut self.osd.ntsc, true, "NTSC 30 × 13");
                    });
                    ui.end_row();
                }
                self.param_row(ui, s, &p("CHAN_MIN"), "Switch PWM from", "µs", None);
                self.param_row(ui, s, &p("CHAN_MAX"), "Switch PWM to", "µs", None);
            });

        theme::section(ui, "OSD settings");
        self.osd_common(ui, s);
    }

    /// The settings of the OSD for all screens.
    fn osd_common(&mut self, ui: &mut egui::Ui, s: &VehicleCtx) {
        egui::Grid::new("osd_common")
            .num_columns(2)
            .spacing(super::setup::GRID)
            .show(ui, |ui| {
                self.param_row(ui, s, "OSD_TYPE", "OSD", "", Some(OSD_TYPES));
                self.param_row(ui, s, "OSD_TYPE2", "Second OSD", "", Some(OSD_TYPES));
                self.param_row(ui, s, "OSD_CHAN", "Screen switch channel", "", None);
                self.param_row(ui, s, "OSD_SW_METHOD", "Screen switch", "", Some(SWITCH_METHODS));
            });
        ui.label(theme::caption(
            "A new OSD type takes effect after a reboot of the vehicle.",
        ));
    }

    /// Stages a new position of an item.
    fn osd_move(&mut self, s: &VehicleCtx, n: u8, item: &str, x: i32, y: i32) {
        for (axis, v) in [("X", x), ("Y", y)] {
            let name = format!("OSD{n}_{item}_{axis}");
            if let Some(p) = s.params.params.get(&name) {
                self.stage(&name, f64::from(v), p.value);
            }
        }
    }

    /// The video frame with the grid and the shown items. Items move by drag or by the arrow keys.
    fn osd_preview(
        &mut self,
        ui: &mut egui::Ui,
        s: &VehicleCtx,
        n: u8,
        grid: Grid,
        msp: bool,
        shown: &[(String, i32, i32)],
    ) {
        // A margin of cells past the right and the bottom edge shows the items that reach past the grid.
        let margin = Vec2::new(4.0, 1.0);
        let width = ui.available_width().min(theme::OSD_PREVIEW);
        let aspect = if grid.hd { 9.0 / 16.0 } else { 3.0 / 4.0 };
        let (cols, rows) = (grid.frame.0 as f32, grid.frame.1 as f32);
        let cell_x = width / (cols + margin.x);
        let cell = Vec2::new(cell_x, cell_x * cols * aspect / rows);
        let (area, _) = ui.allocate_exact_size(cell * (Vec2::new(cols, rows) + margin), Sense::hover());
        let frame = Rect::from_min_size(area.min, cell * Vec2::new(cols, rows));
        let painter = ui.painter_at(area);
        painter.rect_filled(frame, theme::RADIUS_CONTROL, theme::OSD_VIDEO);
        for c in 1..grid.frame.0 {
            painter.vline(
                frame.left() + c as f32 * cell.x,
                frame.y_range(),
                Stroke::new(1.0, theme::OSD_GRID),
            );
        }
        for r in 1..grid.frame.1 {
            painter.hline(
                frame.x_range(),
                frame.top() + r as f32 * cell.y,
                Stroke::new(1.0, theme::OSD_GRID),
            );
        }
        if grid.frame != (grid.cols, grid.rows) {
            // The cells of the frame that X and Y of ArduPilot do not reach.
            let reach = Rect::from_min_size(frame.min, cell * Vec2::new(grid.cols as f32, grid.rows as f32));
            painter.rect_stroke(reach, 0.0, Stroke::new(1.0, theme::OSD_REACH), egui::StrokeKind::Middle);
        }
        if grid.ntsc_cut > 0 {
            let top = frame.top() + (grid.rows - grid.ntsc_cut) as f32 * cell.y;
            let cut = Rect::from_min_max(Pos2::new(frame.left(), top), frame.max);
            painter.rect_filled(cut, 0.0, Color32::from_black_alpha(160));
            painter.text(
                cut.center(),
                Align2::CENTER_CENTER,
                "NTSC does not show these rows",
                FontId::proportional(theme::TYPE_CAPTION),
                Color32::from_gray(200),
            );
        }
        let font = FontId::monospace((cell.y * 0.8).min(cell.x * 1.4));
        let at = |c: i32, r: i32| frame.min + Vec2::new(c as f32 * cell.x, r as f32 * cell.y);

        for (item, x, y) in shown {
            let (x0, y0, w, h) = extent(item, *x, *y, grid.pack);
            let rect = Rect::from_min_size(at(x0, y0), Vec2::new(w as f32 * cell.x, h as f32 * cell.y));
            let id = ui.scope_id().with(("osd_item", n, item.as_str()));
            let r = ui.interact(rect.intersect(area), id, Sense::click_and_drag());
            if r.clicked() || r.drag_started() {
                self.osd.selected = Some(item.clone());
            }
            if r.drag_started() {
                self.osd.drag = Some((item.clone(), (*x, *y), Vec2::ZERO));
            }
            let to = match &mut self.osd.drag {
                Some((name, (sx, sy), moved)) if r.dragged() && name == item => {
                    *moved += r.drag_delta();
                    Some((
                        *sx + (moved.x / cell.x).round() as i32,
                        *sy + (moved.y / cell.y).round() as i32,
                    ))
                }
                _ => None,
            };
            if let Some((tx, ty)) = to {
                let (cx, cy) = clamp(item, tx, ty, grid);
                self.osd_move(s, n, item, cx, cy);
            }
            if r.drag_stopped() {
                self.osd.drag = None;
            }
            let selected = self.osd.selected.as_deref() == Some(item.as_str());
            if selected || r.hovered() {
                let color = if selected {
                    theme::command()
                } else {
                    Color32::from_white_alpha(90)
                };
                painter.rect_stroke(
                    rect,
                    theme::RADIUS_CONTROL,
                    Stroke::new(1.5, color),
                    egui::StrokeKind::Outside,
                );
            }
            r.on_hover_text(label(item, None));
            let (_, lines) = shape(item);
            let fallback = [item.as_str()];
            let lines: Vec<&str> = if lines.is_empty() { fallback.to_vec() } else { lines };
            // An item that this OSD type does not draw shows dimmed.
            let alpha = if msp_only(item) && !msp { 90 } else { 255 };
            for (row, line) in lines.iter().enumerate() {
                for (col, text) in cells(line, grid.pack).into_iter().enumerate().filter(|(_, t)| t != " ") {
                    let (c, r) = (x0 + col as i32, y0 + row as i32);
                    let centre = at(c, r) + cell / 2.0;
                    if c >= grid.frame.0 || r >= grid.frame.1 - grid.ntsc_cut {
                        let outside = Rect::from_center_size(centre, cell);
                        painter.rect_filled(outside, 0.0, theme::warning().gamma_multiply(0.35));
                    }
                    let draw = |at: Pos2, text: &str, font: FontId| {
                        for o in [
                            Vec2::new(1.0, 0.0),
                            Vec2::new(-1.0, 0.0),
                            Vec2::new(0.0, 1.0),
                            Vec2::new(0.0, -1.0),
                        ] {
                            let edge = Color32::from_black_alpha(alpha);
                            painter.text(at + o, Align2::CENTER_CENTER, text, font.clone(), edge);
                        }
                        painter.text(at, Align2::CENTER_CENTER, text, font, Color32::from_white_alpha(alpha));
                    };
                    if let Some(digit) = text.strip_suffix('.').filter(|d| d.len() == 1) {
                        // A packed decimal: the digit and a point at the right of its cell.
                        draw(centre - Vec2::new(cell.x * 0.12, 0.0), digit, font.clone());
                        draw(centre + Vec2::new(cell.x * 0.36, 0.0), ".", font.clone());
                        continue;
                    }
                    // A symbol of several letters fits in its one cell.
                    let n = text.chars().count() as f32;
                    let font = if n > 1.0 {
                        FontId::monospace((cell.x * 1.5 / n).min(font.size))
                    } else {
                        font.clone()
                    };
                    draw(centre, &text, font);
                }
            }
        }

        // Arrow keys move the selected item while no text field has the focus.
        let selected = self
            .osd
            .selected
            .clone()
            .and_then(|sel| shown.iter().find(|(i, ..)| *i == sel).cloned());
        if let Some((item, x, y)) = selected
            && ui.memory(|m| m.focused().is_none())
        {
            let step = ui.input(|i| {
                let k = |key| i.key_pressed(key) as i32;
                (
                    k(egui::Key::ArrowRight) - k(egui::Key::ArrowLeft),
                    k(egui::Key::ArrowDown) - k(egui::Key::ArrowUp),
                )
            });
            if step != (0, 0) {
                let (cx, cy) = clamp(&item, x + step.0, y + step.1, grid);
                self.osd_move(s, n, &item, cx, cy);
            }
        }
        ui.horizontal(|ui| {
            let text = if grid.frame == (grid.cols, grid.rows) {
                format!("{} × {} characters", grid.cols, grid.rows - grid.ntsc_cut)
            } else {
                format!(
                    "{} × {} characters at the top left of the {} × {} of OpenIPC",
                    grid.cols, grid.rows, grid.frame.0, grid.frame.1
                )
            };
            ui.label(theme::caption(text));
            if let Some(item) = &self.osd.selected
                && let Some((_, x, y)) = shown.iter().find(|(i, ..)| i == item)
            {
                ui.label(theme::data(format!("{}  X {x}  Y {y}", label(item, None))));
            }
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_grid_follows_the_osd_type_and_the_resolution() {
        assert_eq!(
            (grid(5.0, 0.0, 1.0, false).cols, grid(5.0, 0.0, 1.0, false).rows),
            (50, 18)
        );
        assert_eq!(
            (grid(5.0, 0.0, 2.0, false).cols, grid(5.0, 0.0, 2.0, false).rows),
            (60, 22)
        );
        assert!(!grid(5.0, 0.0, 0.0, false).hd, "DisplayPort SD");
        assert_eq!(grid(0.0, 5.0, 1.0, false).cols, 50, "DisplayPort as the second OSD");
        assert_eq!(grid(1.0, 0.0, 1.0, false).cols, 30, "analogue: TXT_RES has no effect");
        assert_eq!(grid(1.0, 0.0, 0.0, true).ntsc_cut, 3);
        assert_eq!(grid(5.0, 0.0, 1.0, true).ntsc_cut, 0, "NTSC is analogue only");
    }

    #[test]
    fn items_stay_on_the_screen() {
        let hd = grid(5.0, 0.0, 1.0, false);
        // The horizon is drawn from X - 4: X 0 would put its first cell off the grid.
        assert_eq!(clamp("HORIZON", 0, 9, hd), (4, 9));
        assert_eq!(clamp("ALTITUDE", 49, 30, hd), (49, 17));
        assert!(past_edge("ALTITUDE", 49, 17, hd) && !past_edge("ALTITUDE", 45, 17, hd));
        let sd = grid(1.0, 0.0, 0.0, false);
        assert!(past_edge("SIDEBARS", 20, 5, sd), "21 wide");
        // "Move items onto the screen", for example after HD 50 x 18 became SD 30 x 16.
        let sd16 = grid(5.0, 0.0, 0.0, false);
        assert_eq!(fit_inside("ALTITUDE", 46, 8, sd16), (25, 8));
        assert_eq!(
            fit_inside("HORIZON", 27, 17, sd16),
            (25, 15),
            "centred: 4 cells each side"
        );
        assert_eq!(fit_inside("SIDEBARS", 20, 14, sd), (9, 9), "21 wide and 7 high");
        let ntsc = grid(1.0, 0.0, 0.0, true);
        assert_eq!(fit_inside("ALTITUDE", 0, 15, ntsc), (0, 12));
        assert!(past_edge("ALTITUDE", 0, 13, ntsc) && !past_edge("ALTITUDE", 0, 12, ntsc));
    }

    #[test]
    fn items_come_from_the_parameters_of_the_screen() {
        use crate::params::Param;
        use mavlink::dialects::ardupilotmega::MavParamType;
        let p = |v| Param {
            value: v,
            ptype: MavParamType::MAV_PARAM_TYPE_INT8,
        };
        let params: std::collections::BTreeMap<String, Param> = [
            "OSD1_ENABLE",
            "OSD1_ALTITUDE_EN",
            "OSD1_ALTITUDE_X",
            "OSD1_ALTITUDE_Y",
            "OSD1_BAT_VOLT_EN",
            "OSD1_BAT_VOLT_X",
            "OSD1_BAT_VOLT_Y",
            "OSD1_TXT_RES",
            "OSD1_CHAN_MIN",
            "OSD2_ALTITUDE_EN",
            "OSD2_ALTITUDE_X",
            "OSD2_ALTITUDE_Y",
            "OSD1_NEWITEM_EN",
        ]
        .into_iter()
        .map(|k| (k.to_string(), p(0.0)))
        .collect();
        assert_eq!(items(&params, 1), ["ALTITUDE", "BAT_VOLT"], "no X and Y: not an item");
        assert_eq!(items(&params, 2), ["ALTITUDE"]);
        assert!(items(&params, 3).is_empty());
    }

    #[test]
    fn a_symbol_is_one_cell() {
        assert_eq!(cells(" 54{km/h}◂", false), [" ", "5", "4", "km/h", "◂"]);
        assert_eq!(cells("▮4.12V", true), ["▮", "4.", "1", "2", "V"], "OSD_OPTIONS bit 0");
        assert_eq!(cells("v.1", true), ["v", ".", "1"], "only a digit takes the point");
        assert_eq!(extent("GSPEED", 0, 0, false).2, 6, "symbol, arrow and \"%3d%c\"");
        assert_eq!(extent("GPSLAT", 0, 0, false).2, 13, "\"%c%4ld.%07ld\"");
        assert_eq!(
            extent("SIDEBARS", 0, 0, false),
            (0, 0, 21, 7),
            "the altitude bar starts at x + 16"
        );
    }

    /// The OSD of the test drone (ArduPilot 4.7, MSP DisplayPort, HD 50 x 18, OpenIPC): the editor keeps its
    /// layout. On 2026-12-08 its video showed the grid on 53 x 20 cells, with packed decimals (OSD_OPTIONS 1): the
    /// items on the right end in column 50 (CURRENT 47 to 50, AVGCELLV 45 to 49), two cells from the edge.
    #[test]
    fn the_layout_of_a_real_hd_osd_fits_its_grid() {
        use crate::params::Param;
        use mavlink::dialects::ardupilotmega::MavParamType;
        let params: std::collections::BTreeMap<String, Param> = include_str!("../testdata/osd_hd_params.csv")
            .lines()
            .filter_map(|l| {
                let (k, v) = l.split_once(',')?;
                let value = v.parse().ok()?;
                Some((
                    k.to_string(),
                    Param {
                        value,
                        ptype: MavParamType::MAV_PARAM_TYPE_INT16,
                    },
                ))
            })
            .collect();
        let v = |k: &str| params.get(k).map_or(0.0, |p| p.value);
        let plain = Grid {
            pack: v("OSD_OPTIONS") as i32 & 1 != 0,
            ..grid(v("OSD_TYPE"), v("OSD_TYPE2"), v("OSD1_TXT_RES"), false)
        };
        assert_eq!((plain.cols, plain.rows, plain.pack), (50, 18, true));
        assert_eq!(extent("CURRENT", 47, 2, plain.pack), (47, 2, 4, 1));
        assert_eq!(extent("AVGCELLV", 45, 1, plain.pack), (45, 1, 5, 1));
        let grid = plain.on_openipc();
        assert_eq!(grid.frame, (53, 20));
        assert_eq!(
            fit_inside("ALTITUDE", 49, 19, grid),
            (48, 17),
            "5 cells in 53 columns; Y stays on the grid"
        );
        let names = items(&params, 1);
        assert!(names.len() >= 60, "{} items", names.len());
        let past: Vec<_> = names
            .iter()
            .filter(|i| v(&format!("OSD1_{i}_EN")) != 0.0)
            .filter(|i| {
                past_edge(
                    i,
                    v(&format!("OSD1_{i}_X")) as i32,
                    v(&format!("OSD1_{i}_Y")) as i32,
                    grid,
                )
            })
            .collect();
        assert!(past.is_empty(), "{past:?}");
        let on = |i: &&String| v(&format!("OSD1_{i}_EN")) != 0.0;
        let at = |i: &str| (v(&format!("OSD1_{i}_X")) as i32, v(&format!("OSD1_{i}_Y")) as i32);
        let past_50: Vec<_> = names
            .iter()
            .filter(on)
            .filter(|i| {
                let (x, y) = at(i);
                past_edge(i, x, y, plain)
            })
            .collect();
        assert_eq!(
            past_50,
            ["ALTITUDE", "CURRENT", "GSPEED", "VSPEED"],
            "a frame of 50 columns"
        );
        for item in names
            .iter()
            .filter(|i| v(&format!("OSD1_{i}_EN")) != 0.0 && !msp_only(i))
        {
            let (x, y) = (v(&format!("OSD1_{item}_X")) as i32, v(&format!("OSD1_{item}_Y")) as i32);
            assert_eq!(clamp(item, x, y, grid), (x, y), "{item} at {x}, {y}");
        }
    }

    #[test]
    fn labels_come_from_the_documentation() {
        assert_eq!(
            label("ALTITUDE", Some("Enables display of altitude AGL")),
            "Altitude AGL"
        );
        assert_eq!(
            label("BAT_VOLT", Some("Displays main battery voltage")),
            "Main battery voltage"
        );
        assert_eq!(label("BAT_VOLT", None), "BAT VOLT");
        let long = "Displays average cell voltage. WARNING: this can be inaccurate if the cell count is not detected";
        assert_eq!(label("AVGCELLV", Some(long)), "Average cell voltage");
        assert_eq!(
            label(
                "THROTTLE",
                Some("Displays actual throttle percentage being sent to motor(s)")
            ),
            "Actual throttle percentage"
        );
        let cut = label(
            "X",
            Some("Displays current of the ESC with the highest rpm of all active ESCs, or of one"),
        );
        assert!(cut.ends_with('…') && cut.chars().count() <= 45, "{cut}");
        // An unknown item shows its name in the preview and has a size.
        assert_eq!(extent("NEWITEM", 3, 4, false), (3, 4, 7, 1));
    }
}
