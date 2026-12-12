use eframe::egui::{self, Align2, RichText};
use mavlink::dialects::ardupilotmega::MavCmd;

use super::map::Layer;
use super::{Action, App, theme, units};
use crate::formation::{self, Shape};
use crate::manager::{Command, Shared, VehicleCmd, VehicleCtx};
use crate::mission::{self, FenceShape, Kind, PlanItem};
use crate::plan_file;
use crate::vehicle::Firmware;

const KINDS: &[(&str, MavCmd)] = &[
    ("Waypoint", MavCmd::MAV_CMD_NAV_WAYPOINT),
    ("Spline", MavCmd::MAV_CMD_NAV_SPLINE_WAYPOINT),
    ("Takeoff", MavCmd::MAV_CMD_NAV_TAKEOFF),
    ("Loiter", MavCmd::MAV_CMD_NAV_LOITER_UNLIM),
    ("Land", MavCmd::MAV_CMD_NAV_LAND),
    ("Return", MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH),
];

fn kind_name(cmd: MavCmd) -> String {
    KINDS
        .iter()
        .find(|(_, c)| *c == cmd)
        .map(|(n, _)| n.to_string())
        .unwrap_or_else(|| format!("{cmd:?}").replace("MAV_CMD_", ""))
}

const PANEL_WIDTH: f32 = 380.0;
/// Half the side of a new fence polygon, in degrees of latitude (about 110 m).
const NEW_POLYGON_HALF: f64 = 0.001;
const NEW_CIRCLE_RADIUS: f32 = 100.0;

enum FenceEdit {
    Polygon(bool),
    Circle(bool),
    AddVertex(std::ops::Range<usize>),
    RemoveVertex(std::ops::Range<usize>),
    Remove(std::ops::Range<usize>),
}

enum Edit {
    Remove(usize),
    Up(usize),
    Down(usize),
    InsertAfter(usize),
}

/// Speed corrections of a formation in flight, sent this often.
const SYNC_INTERVAL: std::time::Duration = std::time::Duration::from_millis(500);

/// A formation in flight: the ground station keeps the followers on the leader's timetable.
pub(super) struct FormationFlight {
    formation: formation::Formation,
    pub(super) ids: [u8; 3],
    max_speed: f32,
    last: std::time::Instant,
    /// Seconds each follower is behind the leader (negative: ahead), from the last correction.
    behind: [Option<f32>; 2],
    /// The leader was armed. When it disarms after that, the formation has landed.
    flown: bool,
}

impl FormationFlight {
    pub(super) fn new(formation: formation::Formation, ids: [u8; 3], max_speed: f32) -> Self {
        Self {
            formation,
            ids,
            max_speed,
            last: std::time::Instant::now(),
            behind: [None; 2],
            flown: false,
        }
    }
}

impl App {
    /// Each `SYNC_INTERVAL`: where each vehicle is on its timetable, and a new speed for each follower.
    pub(super) fn formation_sync(&mut self, sh: &Shared) {
        let Some(ff) = &mut self.formation_flight else { return };
        if ff.last.elapsed() < SYNC_INTERVAL {
            return;
        }
        ff.last = std::time::Instant::now();
        let leader_armed = sh.vehicles.get(&ff.ids[0]).is_some_and(|c| c.vehicle.armed);
        ff.flown |= leader_armed;
        if ff.flown && !leader_armed {
            self.formation_flight = None;
            self.notify("The formation leader has landed. The speed control has stopped.");
            return;
        }
        // The mission item each vehicle flies to, without ArduPilot's home slot, and its position.
        let state: Vec<Option<(usize, (f64, f64))>> = ff
            .ids
            .iter()
            .map(|id| {
                let v = &sh.vehicles.get(id)?.vehicle;
                // A vehicle that the pilot took out of its mission (RTL, Land, Hold) gets no speed changes.
                if !(v.armed && v.in_mission()) {
                    return None;
                }
                let home = usize::from(v.firmware == Firmware::ArduPilot);
                Some(((v.mission_current? as usize).checked_sub(home)?, v.position?))
            })
            .collect();
        let at = |k: usize| {
            let (current, pos) = state[k]?;
            Some((current, formation::progress(&ff.formation, k, current, pos)?))
        };
        let landing = state[0].is_some_and(|(current, _)| current + 1 >= ff.formation.missions[0].len());
        if landing {
            self.formation_flight = None;
            self.notify("Formation route complete. The speed control has stopped.");
            return;
        }
        let Some((_, leader)) = at(0) else {
            ff.behind = [None; 2];
            return;
        };
        for k in 1..3 {
            let Some((current, t)) = at(k) else {
                ff.behind[k - 1] = None;
                continue;
            };
            let behind = leader - t;
            ff.behind[k - 1] = Some(behind);
            if let Some(v) = formation::sync_speed(&ff.formation, k, current, behind, ff.max_speed) {
                let cmd = VehicleCmd::Command(MavCmd::MAV_CMD_DO_CHANGE_SPEED, [1.0, v, -1.0, 0.0, 0.0, 0.0, 0.0]);
                self.manager.send(Command::Vehicle(ff.ids[k], cmd));
            }
        }
    }

    /// Top-bar annunciator while the speed control of a formation runs.
    pub(super) fn formation_chip(&mut self, ui: &mut egui::Ui) {
        let Some(ff) = &self.formation_flight else { return };
        let worst = ff
            .behind
            .iter()
            .flatten()
            .map(|b| b.abs())
            .fold(None, |m: Option<f32>, b| Some(m.map_or(b, |m| m.max(b))));
        let (text, color) = match worst {
            None => ("FORMATION".to_string(), theme::muted()),
            Some(w) => (
                format!("FORMATION ±{w:.1} s"),
                if w < 1.0 { theme::engaged() } else { theme::caution() },
            ),
        };
        theme::chip(ui, &text, color);
        if ui
            .small_button("Stop")
            .on_hover_text("Stop the speed control. The vehicles fly on with their missions.")
            .clicked()
        {
            self.formation_flight = None;
        }
    }

    pub(super) fn add_plan_item(&mut self, lat: f64, lon: f64, s: &VehicleCtx) {
        match self.plan_layer {
            Layer::Mission | Layer::Formation => {}
            Layer::Fence | Layer::Survey => return,
            Layer::Rally => return self.rally.push(mission::rally_point(lat, lon, self.plan_alt)),
        }
        // A formation route has no takeoff item: each vehicle gets its own.
        let first_is_takeoff = self.plan.is_empty()
            && self.plan_layer != Layer::Formation
            && (s.vehicle.is_copter() || s.vehicle.target.is_none());
        let cmd = if first_is_takeoff {
            MavCmd::MAV_CMD_NAV_TAKEOFF
        } else {
            MavCmd::MAV_CMD_NAV_WAYPOINT
        };
        self.plan.push(PlanItem::new(cmd, lat, lon, self.plan_alt));
    }

    fn apply_edit(&mut self, edit: Edit) {
        match edit {
            Edit::Remove(i) => {
                self.plan.remove(i);
            }
            Edit::Up(i) if i > 0 => self.plan.swap(i, i - 1),
            Edit::Down(i) if i + 1 < self.plan.len() => self.plan.swap(i, i + 1),
            Edit::InsertAfter(i) => {
                let a = &self.plan[i];
                let mut item = PlanItem::new(MavCmd::MAV_CMD_NAV_WAYPOINT, a.lat, a.lon, a.alt);
                // Halfway to the next positioned item, so it lands on the existing path.
                if let Some(b) = self.plan[i + 1..].iter().find(|it| it.has_position()) {
                    item.lat = (a.lat + b.lat) / 2.0;
                    item.lon = (a.lon + b.lon) / 2.0;
                } else {
                    item.lat += 0.0002;
                }
                self.plan.insert(i + 1, item);
            }
            _ => {}
        }
    }

    fn open_plan(&mut self) {
        let Some(path) = rfd::FileDialog::new()
            .add_filter("Mission", &["plan", "waypoints", "txt"])
            .set_title("Open mission")
            .pick_file()
        else {
            return;
        };
        match plan_file::load(&path) {
            Ok(loaded) => {
                self.plan = loaded.items;
                self.fence = loaded.fence;
                self.rally = loaded.rally;
                let skipped = if loaded.skipped > 0 {
                    format!(", {} unsupported items skipped (surveys, corridors)", loaded.skipped)
                } else {
                    String::new()
                };
                let extra = match (self.fence.len(), self.rally.len()) {
                    (0, 0) => String::new(),
                    (f, r) => format!(", {f} fence items, {r} rally points"),
                };
                self.notify(format!("Loaded {} items{extra}{skipped}", self.plan.len()));
            }
            Err(e) => self.notify(format!("Could not open mission: {e}")),
        }
    }

    fn save_plan(&mut self, s: &VehicleCtx) {
        let Some(path) = rfd::FileDialog::new()
            .add_filter("QGroundControl plan", &["plan"])
            .add_filter("Mission Planner waypoints", &["waypoints"])
            .set_file_name("mission.plan")
            .set_title("Save mission")
            .save_file()
        else {
            return;
        };
        let v = &s.vehicle;
        let home = v.home.map(|(lat, lon)| (lat, lon, v.alt_amsl_m - v.alt_rel_m));
        let autopilot = match v.firmware {
            crate::vehicle::Firmware::Px4 => 12,
            crate::vehicle::Firmware::ArduPilot => 3,
            crate::vehicle::Firmware::Generic | crate::vehicle::Firmware::Betaflight => 0,
        };
        match plan_file::save(
            &path,
            &self.plan,
            &self.fence,
            &self.rally,
            home,
            autopilot,
            v.mav_type as u8,
        ) {
            Ok(()) => self.notify(format!("Saved {}", path.display())),
            Err(e) => self.notify(format!("Could not save mission: {e}")),
        }
    }

    pub(super) fn plan_panel(&mut self, ctx: &egui::Context, sh: &Shared, s: &VehicleCtx) {
        let max_height = ctx.content_rect().height() - 120.0;
        let (mut open, mut save) = (false, false);
        theme::card(
            ctx,
            "plan",
            Align2::LEFT_TOP,
            [theme::EDGE, theme::content_top(ctx)],
            |ui| {
                ui.set_width(PANEL_WIDTH);
                ui.horizontal(|ui| {
                    theme::title(ui, "Plan");
                    if let Some(busy) = s.mission_busy {
                        ui.spinner();
                        ui.label(theme::caption(busy));
                    }
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        save = ui
                            .add_enabled(
                                !(self.plan.is_empty() && self.fence.is_empty() && self.rally.is_empty()),
                                egui::Button::new("Save…"),
                            )
                            .clicked();
                        open = ui.button("Open…").clicked();
                    });
                });
                ui.horizontal(|ui| {
                    for (layer, name) in [
                        (Layer::Mission, "Mission"),
                        (Layer::Fence, "Geofence"),
                        (Layer::Rally, "Rally points"),
                        (Layer::Survey, "Survey"),
                        (Layer::Formation, "Formation"),
                    ] {
                        ui.selectable_value(&mut self.plan_layer, layer, name);
                    }
                });
                ui.separator();
                let list_height = max_height - 340.0;
                let (kind, items, on_vehicle, what) = match self.plan_layer {
                    Layer::Mission => {
                        self.mission_list(ui, list_height);
                        self.spline_toggle(ui, s);
                        (
                            Kind::MAV_MISSION_TYPE_MISSION,
                            &mut self.plan,
                            &s.vehicle_mission,
                            "mission",
                        )
                    }
                    Layer::Fence => {
                        self.fence_list(ui, list_height);
                        if s.vehicle.connected() {
                            egui::CollapsingHeader::new("Fence settings on the vehicle")
                                .show(ui, |ui| self.param_table(ui, s, "fence_params", super::setup::FENCE));
                        }
                        (Kind::MAV_MISSION_TYPE_FENCE, &mut self.fence, &s.vehicle_fence, "fence")
                    }
                    Layer::Formation => {
                        self.formation_panel(ui, sh);
                        return;
                    }
                    Layer::Survey => {
                        self.survey_panel(ui);
                        (
                            Kind::MAV_MISSION_TYPE_MISSION,
                            &mut self.plan,
                            &s.vehicle_mission,
                            "mission",
                        )
                    }
                    Layer::Rally => {
                        rally_list(ui, &mut self.rally, list_height);
                        (
                            Kind::MAV_MISSION_TYPE_RALLY,
                            &mut self.rally,
                            &s.vehicle_rally,
                            "rally points",
                        )
                    }
                };
                ui.separator();

                let idle = s.mission_busy.is_none() && s.vehicle.connected();
                let mut send = None;
                ui.columns(2, |cols| {
                    if cols[0].add_enabled(idle, theme::primary("Upload")).clicked() {
                        let upload = if kind == Kind::MAV_MISSION_TYPE_MISSION && !s.vehicle.native_splines() {
                            mission::expand_splines(items, mission::SPLINE_STEP_M)
                        } else {
                            items.clone()
                        };
                        send = Some(VehicleCmd::Upload(kind, upload));
                    }
                    if cols[1].add_enabled(idle, egui::Button::new("Download")).clicked() {
                        send = Some(VehicleCmd::Download(kind));
                    }
                    if cols[0].add_enabled(idle, egui::Button::new("Clear vehicle")).clicked() {
                        send = Some(VehicleCmd::Clear(kind));
                    }
                    if cols[1]
                        .add_enabled(!items.is_empty(), egui::Button::new("Discard plan"))
                        .clicked()
                    {
                        items.clear();
                    }
                });
                let unsynced = items != on_vehicle;
                if unsynced {
                    ui.label(
                        RichText::new(format!(
                            "⚠ The {what} is different from the {what} on the vehicle. Upload it to use it."
                        ))
                        .color(theme::caution())
                        .size(theme::TYPE_CAPTION),
                    );
                }
                if let Some(cmd) = send {
                    self.cmd(cmd);
                }
                if matches!(self.plan_layer, Layer::Mission | Layer::Survey) {
                    self.action_button(
                        ui,
                        Action::StartMission,
                        idle && !unsynced && !s.vehicle_mission.is_empty(),
                    );
                }
            },
        );
        if open {
            self.open_plan();
        }
        if save {
            self.save_plan(s);
        }
    }

    fn formation_panel(&mut self, ui: &mut egui::Ui, sh: &Shared) {
        ui.horizontal(|ui| {
            theme::chip(ui, "EXPERIMENTAL", theme::caution());
            ui.label(theme::caption("Not tested on real vehicles yet. Fly it in SITL first."));
        });
        ui.label(theme::caption(
            "Three vehicles fly the route of the mission together. In a curve, the outer vehicle flies faster \
             and the inner vehicle slower, so that the formation keeps its shape.",
        ));
        ui.add_space(theme::SPACE_2);
        let f = &mut self.formation;
        let roles = f.shape.roles();
        let slots = &mut self.formation_vehicles;
        egui::Grid::new("formation")
            .num_columns(2)
            .spacing([theme::SPACE_4, theme::SPACE_2])
            .show(ui, |ui| {
                ui.label("Shape");
                ui.horizontal(|ui| {
                    for shape in Shape::ALL {
                        ui.selectable_value(&mut f.shape, shape, shape.name());
                    }
                });
                ui.end_row();
                ui.label("Path");
                ui.checkbox(&mut f.smooth, "Smooth curve through the waypoints");
                ui.end_row();
                ui.label("Curve factor").on_hover_text(
                    "How round the curves are. 0 gives sharp corners, 1 wide curves. Wide curves let the formation \
                     keep its shape.",
                );
                ui.add_enabled(f.smooth, egui::Slider::new(&mut f.curve, 0.0..=1.0).step_by(0.05));
                ui.end_row();
                ui.label("Spacing");
                ui.add(units::distance_field(&mut f.spacing_m).range(2.0..=200.0));
                ui.end_row();
                ui.label("Speed");
                ui.add(
                    egui::DragValue::new(&mut f.speed)
                        .range(0.5..=30.0)
                        .speed(0.1)
                        .suffix(" m/s"),
                );
                ui.end_row();
                ui.label("Maximum speed").on_hover_text(
                    "No vehicle flies faster. In a tight curve, the formation slows down so that the outer vehicle \
                     keeps this limit.",
                );
                f.max_speed = f.max_speed.max(f.speed);
                ui.add(
                    egui::DragValue::new(&mut f.max_speed)
                        .range(f.speed..=30.0)
                        .speed(0.1)
                        .suffix(" m/s"),
                );
                ui.end_row();
                let names = [
                    "Leader".to_string(),
                    format!("Follower 1 ({})", roles[0]),
                    format!("Follower 2 ({})", roles[1]),
                ];
                for (k, height) in f.heights.iter_mut().enumerate() {
                    ui.label(format!("Height of follower {}", k + 1)).on_hover_text(
                        "Above (+) or below (−) the leader. A height step adds safety between the vehicles.",
                    );
                    ui.add(units::distance_field(height).range(-100.0..=100.0));
                    ui.end_row();
                }
                for (k, name) in names.iter().enumerate() {
                    ui.label(name);
                    let slot = &mut slots[k];
                    let shown = slot.map_or("Select".to_string(), |id| format!("Vehicle {id}"));
                    egui::ComboBox::from_id_salt(("formation_vehicle", k))
                        .selected_text(shown)
                        .show_ui(ui, |ui| {
                            for (id, v) in &sh.vehicles {
                                if v.vehicle.connected() {
                                    ui.selectable_value(slot, Some(*id), format!("Vehicle {id}"));
                                }
                            }
                        });
                    ui.end_row();
                }
            });
        ui.separator();

        let f = match &self.formation_plan {
            None => return,
            Some(Err(why)) => {
                ui.label(
                    RichText::new(format!("⚠ {why}"))
                        .color(theme::caution())
                        .size(theme::TYPE_CAPTION),
                );
                return;
            }
            Some(Ok(f)) => f,
        };
        if f.missions[0].is_empty() {
            ui.label(theme::caption(
                "Click the map to put down the next waypoint of the route.",
            ));
            return;
        }
        let ids = self.formation_vehicles;
        let mut on_vehicles = 0;
        egui::Grid::new("formation_result")
            .num_columns(3)
            .spacing([theme::SPACE_4, theme::SPACE_1])
            .show(ui, |ui| {
                for k in 0..3 {
                    ui.label(if k == 0 { "Leader".to_string() } else { format!("F{k}") });
                    let (lo, hi) = f.speeds[k];
                    ui.label(theme::data(format!(
                        "{} to {}, {} items",
                        units::speed(lo, false),
                        units::speed(hi, false),
                        f.missions[k].len()
                    )));
                    let state = match ids[k].and_then(|id| sh.vehicles.get(&id)) {
                        None => "",
                        Some(c) if c.mission_busy.is_some() => "sending",
                        Some(c) if c.vehicle_mission == f.missions[k] => {
                            on_vehicles += 1;
                            "✓ on the vehicle"
                        }
                        Some(_) => "not uploaded",
                    };
                    ui.label(theme::caption(state));
                    ui.end_row();
                }
            });
        ui.label(theme::caption(format!(
            "The route takes {:.0} s. The vehicles take off where they are, wait at their start points, fly the \
             route and land at its end.",
            f.duration_s
        )));
        ui.add_space(theme::SPACE_2);

        let distinct = ids.iter().flatten().collect::<std::collections::BTreeSet<_>>().len() == 3;
        let idle = ids.iter().flatten().all(|id| {
            sh.vehicles
                .get(id)
                .is_some_and(|c| c.vehicle.connected() && c.mission_busy.is_none())
        });
        if !distinct {
            ui.label(theme::caption("Select three different vehicles."));
        }
        let size = egui::vec2(ui.available_width(), theme::COMMAND_HEIGHT);
        if ui
            .add_enabled(
                distinct && idle,
                theme::primary("Upload to the 3 vehicles").min_size(size),
            )
            .clicked()
        {
            for (id, m) in ids.iter().zip(&f.missions) {
                if let Some(id) = id {
                    let upload = VehicleCmd::Upload(Kind::MAV_MISSION_TYPE_MISSION, m.clone());
                    self.manager.send(Command::Vehicle(*id, upload));
                }
            }
            self.formation_uploaded = Some((self.plan.clone(), self.formation, f.clone()));
        }
        if let Some(ff) = &self.formation_flight {
            let text = |b: Option<f32>| match b {
                None => "not on the route".to_string(),
                Some(b) if b >= 0.0 => format!("{b:.1} s behind"),
                Some(b) => format!("{:.1} s ahead", -b),
            };
            ui.label(theme::caption(format!(
                "Speed control: F1 {}, F2 {}.",
                text(ff.behind[0]),
                text(ff.behind[1])
            )));
        }
        let ready = distinct && idle && on_vehicles == 3;
        self.action_button(ui, Action::ArmFormation, ready);
        self.action_button(ui, Action::StartFormation, ready);
    }

    fn spline_toggle(&mut self, ui: &mut egui::Ui, s: &VehicleCtx) {
        let spline = |it: &PlanItem| it.command == MavCmd::MAV_CMD_NAV_SPLINE_WAYPOINT;
        let mut on = self.plan.iter().any(spline);
        let any = self
            .plan
            .iter()
            .any(|it| spline(it) || it.command == MavCmd::MAV_CMD_NAV_WAYPOINT);
        let toggle = ui
            .add_enabled(any, egui::Checkbox::new(&mut on, "Smooth path"))
            .on_hover_text("Fly curves through the waypoints, not straight lines with corners");
        if toggle.changed() {
            mission::set_splines(&mut self.plan, on);
        }
        if !on {
            return;
        }
        let note = if s.vehicle.native_splines() {
            "The vehicle flies the waypoints as splines.".to_string()
        } else {
            let n = mission::expand_splines(&self.plan, mission::SPLINE_STEP_M).len();
            let who = if s.vehicle.firmware == Firmware::ArduPilot {
                "This vehicle"
            } else {
                "PX4"
            };
            format!(
                "{who} has no spline waypoints. Upload sends the curve as {n} items, one waypoint each {:.0} m.",
                mission::SPLINE_STEP_M
            )
        };
        ui.label(theme::caption(note));
    }

    fn survey_panel(&mut self, ui: &mut egui::Ui) {
        if self.survey_area.is_empty() {
            ui.label(theme::caption(
                "Add an area and drag its corners on the map. Then add the survey lines to the mission.",
            ));
            if ui.button("Add area").clicked() {
                let centre = self.map.centre().unwrap_or_default();
                mission::add_fence_polygon(&mut self.survey_area, true, centre, NEW_POLYGON_HALF);
            }
            return;
        }
        let all = 0..self.survey_area.len();
        egui::Grid::new("survey")
            .num_columns(2)
            .spacing([theme::SPACE_4, theme::SPACE_2])
            .show(ui, |ui| {
                ui.label("Area");
                ui.horizontal(|ui| {
                    ui.label(theme::data(format!("{} points", all.len())).color(theme::muted()));
                    ui.spacing_mut().item_spacing.x = theme::SPACE_1;
                    if ui.button("+").on_hover_text("Add a point").clicked() {
                        mission::add_fence_vertex(&mut self.survey_area, all.clone());
                    } else if ui.button("−").on_hover_text("Remove the last point").clicked() {
                        mission::remove_fence_vertex(&mut self.survey_area, all.clone(), all.end - 1);
                    } else if ui.button("✕").on_hover_text("Remove the area").clicked() {
                        self.survey_area.clear();
                    }
                });
                ui.end_row();
                ui.label("Line spacing");
                ui.add(units::distance_field(&mut self.survey.spacing_m).range(1.0..=1000.0));
                ui.end_row();
                ui.label("Line direction");
                ui.add(
                    egui::DragValue::new(&mut self.survey.angle_deg)
                        .range(0.0..=179.0)
                        .suffix("°"),
                );
                ui.end_row();
                ui.label("Altitude");
                ui.add(units::distance_field(&mut self.plan_alt).range(1.0..=1000.0));
                ui.end_row();
                ui.label("Photo every");
                ui.add(units::distance_field(&mut self.survey.trigger_m).range(0.0..=1000.0))
                    .on_hover_text("0: the camera is not triggered");
                ui.end_row();
            });
        let area: Vec<(f64, f64)> = self.survey_area.iter().map(|it| (it.lat, it.lon)).collect();
        let lines = mission::survey(&area, self.survey, self.plan_alt);
        let waypoints = lines.iter().filter(|it| it.has_position()).count();
        ui.label(theme::caption(format!("{} lines", waypoints / 2)));
        if ui
            .add_enabled(waypoints > 0, theme::primary("Add to mission"))
            .clicked()
        {
            self.plan.extend(lines);
            self.plan_layer = Layer::Mission;
        }
    }

    fn mission_list(&mut self, ui: &mut egui::Ui, height: f32) {
        let mut edit = None;
        ui.label(theme::caption(
            "Click the map to add an item. Drag a marker to move it.",
        ));
        ui.horizontal(|ui| {
            ui.label("Altitude of new items");
            ui.add(units::distance_field(&mut self.plan_alt).range(1.0..=1000.0));
        });
        ui.add_space(theme::SPACE_2);
        egui::ScrollArea::vertical().max_height(height).show(ui, |ui| {
            if self.plan.is_empty() {
                ui.label(theme::caption("The plan is empty."));
            }
            let last = self.plan.len().saturating_sub(1);
            egui::Grid::new("plan_items")
                .num_columns(4)
                .spacing([theme::SPACE_2, theme::SPACE_2])
                .show(ui, |ui| {
                    for (i, item) in self.plan.iter_mut().enumerate() {
                        ui.label(theme::data(format!("{:>2}", i + 1)).color(theme::command()));
                        egui::ComboBox::from_id_salt(("kind", i))
                            .selected_text(kind_name(item.command))
                            .width(112.0)
                            .show_ui(ui, |ui| {
                                for (name, cmd) in KINDS {
                                    ui.selectable_value(&mut item.command, *cmd, *name);
                                }
                            });
                        ui.add(altitude(&mut item.alt));
                        ui.horizontal(|ui| {
                            ui.spacing_mut().item_spacing.x = theme::SPACE_1;
                            if ui
                                .add_enabled(i > 0, egui::Button::new("▲"))
                                .on_hover_text("Move up")
                                .clicked()
                            {
                                edit = Some(Edit::Up(i));
                            }
                            let down = egui::Button::new("▼");
                            if ui.add_enabled(i < last, down).on_hover_text("Move down").clicked() {
                                edit = Some(Edit::Down(i));
                            }
                            if ui
                                .button("+")
                                .on_hover_text("Insert a waypoint after this item")
                                .clicked()
                            {
                                edit = Some(Edit::InsertAfter(i));
                            }
                            if ui.button("✕").on_hover_text("Remove").clicked() {
                                edit = Some(Edit::Remove(i));
                            }
                        });
                        ui.end_row();
                    }
                });
        });
        if let Some(e) = edit {
            self.apply_edit(e);
        }
    }

    fn fence_list(&mut self, ui: &mut egui::Ui, height: f32) {
        let mut edit = None;
        ui.label(theme::caption(
            "The vehicle must stay inside the inclusion shapes and outside the exclusion shapes.",
        ));
        ui.columns(2, |c| {
            for (col, inclusion, name) in [(0, true, "inclusion"), (1, false, "exclusion")] {
                let ui = &mut c[col];
                let width = ui.available_width();
                if ui
                    .add_sized(
                        [width, theme::CONTROL_HEIGHT],
                        egui::Button::new(format!("Add {name} polygon")),
                    )
                    .clicked()
                {
                    edit = Some(FenceEdit::Polygon(inclusion));
                }
                if ui
                    .add_sized(
                        [width, theme::CONTROL_HEIGHT],
                        egui::Button::new(format!("Add {name} circle")),
                    )
                    .clicked()
                {
                    edit = Some(FenceEdit::Circle(inclusion));
                }
            }
        });
        ui.add_space(theme::SPACE_2);
        egui::ScrollArea::vertical().max_height(height).show(ui, |ui| {
            let shapes = mission::fence_shapes(&self.fence);
            if shapes.is_empty() {
                ui.label(theme::caption(
                    "No fence. Add a shape, then drag its points on the map.",
                ));
            }
            egui::Grid::new("fence_items")
                .num_columns(3)
                .spacing([theme::SPACE_2, theme::SPACE_2])
                .show(ui, |ui| {
                    for shape in shapes {
                        let side = |inclusion| if inclusion { "Inclusion" } else { "Exclusion" };
                        match shape {
                            FenceShape::Polygon { inclusion, items } => {
                                ui.label(format!("{} polygon", side(inclusion)));
                                ui.label(theme::data(format!("{} points", items.len())).color(theme::muted()));
                                ui.horizontal(|ui| {
                                    ui.spacing_mut().item_spacing.x = theme::SPACE_1;
                                    if ui.button("+").on_hover_text("Add a point").clicked() {
                                        edit = Some(FenceEdit::AddVertex(items.clone()));
                                    }
                                    if ui.button("−").on_hover_text("Remove the last point").clicked() {
                                        edit = Some(FenceEdit::RemoveVertex(items.clone()));
                                    }
                                    if ui.button("✕").on_hover_text("Remove").clicked() {
                                        edit = Some(FenceEdit::Remove(items));
                                    }
                                });
                            }
                            FenceShape::Circle { inclusion, item } => {
                                ui.label(format!("{} circle", side(inclusion)));
                                ui.add(units::distance_field(&mut self.fence[item].params[0]).range(10.0..=100_000.0));
                                if ui.button("✕").on_hover_text("Remove").clicked() {
                                    edit = Some(FenceEdit::Remove(item..item + 1));
                                }
                            }
                            FenceShape::ReturnPoint(item) => {
                                ui.label("Return point");
                                ui.label("");
                                if ui.button("✕").on_hover_text("Remove").clicked() {
                                    edit = Some(FenceEdit::Remove(item..item + 1));
                                }
                            }
                        }
                        ui.end_row();
                    }
                });
        });
        let centre = self.map.centre().unwrap_or_default();
        match edit {
            Some(FenceEdit::Polygon(inclusion)) => {
                mission::add_fence_polygon(&mut self.fence, inclusion, centre, NEW_POLYGON_HALF)
            }
            Some(FenceEdit::Circle(inclusion)) => {
                mission::add_fence_circle(&mut self.fence, inclusion, centre, NEW_CIRCLE_RADIUS)
            }
            Some(FenceEdit::AddVertex(polygon)) => mission::add_fence_vertex(&mut self.fence, polygon),
            Some(FenceEdit::RemoveVertex(polygon)) => {
                let last = polygon.end - 1;
                mission::remove_fence_vertex(&mut self.fence, polygon, last)
            }
            Some(FenceEdit::Remove(range)) => {
                self.fence.drain(range);
            }
            None => {}
        }
    }
}

fn rally_list(ui: &mut egui::Ui, rally: &mut Vec<PlanItem>, height: f32) {
    ui.label(theme::caption(
        "Click the map to add a rally point. The vehicle returns to the nearest rally point.",
    ));
    ui.add_space(theme::SPACE_2);
    let mut remove = None;
    egui::ScrollArea::vertical().max_height(height).show(ui, |ui| {
        if rally.is_empty() {
            ui.label(theme::caption("No rally points."));
        }
        egui::Grid::new("rally_items")
            .num_columns(3)
            .spacing([theme::SPACE_2, theme::SPACE_2])
            .show(ui, |ui| {
                for (i, item) in rally.iter_mut().enumerate() {
                    ui.label(theme::data(format!("R{}", i + 1)).color(theme::caution()));
                    ui.add(altitude(&mut item.alt));
                    if ui.button("✕").on_hover_text("Remove").clicked() {
                        remove = Some(i);
                    }
                    ui.end_row();
                }
            });
    });
    if let Some(i) = remove {
        rally.remove(i);
    }
}

fn altitude(value: &mut f32) -> egui::DragValue<'_> {
    units::distance_field(value).range(0.0..=1000.0)
}
