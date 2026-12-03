use eframe::egui::{self, Align2, RichText};
use mavlink::dialects::ardupilotmega::MavCmd;

use super::{Action, App, theme};
use crate::manager::{VehicleCmd, VehicleCtx};
use crate::mission::PlanItem;
use crate::plan_file;

const KINDS: &[(&str, MavCmd)] = &[
    ("Waypoint", MavCmd::MAV_CMD_NAV_WAYPOINT),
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

enum Edit {
    Remove(usize),
    Up(usize),
    Down(usize),
    InsertAfter(usize),
}

impl App {
    pub(super) fn add_plan_item(&mut self, lat: f64, lon: f64, s: &VehicleCtx) {
        let first_is_takeoff = self.plan.is_empty() && (s.vehicle.is_copter() || s.vehicle.target.is_none());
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
                let skipped = if loaded.skipped > 0 {
                    format!(", {} unsupported items skipped (surveys, corridors)", loaded.skipped)
                } else {
                    String::new()
                };
                self.notify(format!("Loaded {} items{skipped}", self.plan.len()));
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
            crate::vehicle::Firmware::Generic => 0,
        };
        match plan_file::save(&path, &self.plan, home, autopilot, v.mav_type as u8) {
            Ok(()) => self.notify(format!("Saved {}", path.display())),
            Err(e) => self.notify(format!("Could not save mission: {e}")),
        }
    }

    pub(super) fn plan_panel(&mut self, ctx: &egui::Context, s: &VehicleCtx) {
        let max_height = ctx.content_rect().height() - 120.0;
        let mut edit = None;
        let (mut open, mut save) = (false, false);
        theme::card(
            ctx,
            "plan",
            Align2::RIGHT_TOP,
            [-theme::EDGE, theme::CONTENT_TOP],
            |ui| {
                ui.set_width(PANEL_WIDTH);
                ui.horizontal(|ui| {
                    theme::title(ui, "Mission");
                    if let Some(busy) = s.mission_busy {
                        ui.spinner();
                        ui.label(theme::caption(busy));
                    }
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        save = ui
                            .add_enabled(!self.plan.is_empty(), egui::Button::new("Save…"))
                            .clicked();
                        open = ui.button("Open…").clicked();
                    });
                });
                ui.label(theme::caption(
                    "Click the map to add an item. Drag a marker to move it.",
                ));
                ui.horizontal(|ui| {
                    ui.label("Altitude of new items");
                    ui.add(
                        egui::DragValue::new(&mut self.plan_alt)
                            .range(1.0..=1000.0)
                            .speed(0.5)
                            .suffix(" m"),
                    );
                });
                ui.separator();

                egui::ScrollArea::vertical()
                    .max_height(max_height - 300.0)
                    .show(ui, |ui| {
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
                                    ui.add(
                                        egui::DragValue::new(&mut item.alt)
                                            .range(0.0..=1000.0)
                                            .speed(0.5)
                                            .suffix(" m"),
                                    );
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
                ui.separator();

                let idle = s.mission_busy.is_none() && s.vehicle.connected();
                ui.columns(2, |cols| {
                    if cols[0].add_enabled(idle, theme::primary("Upload")).clicked() {
                        self.cmd(VehicleCmd::UploadMission(self.plan.clone()));
                    }
                    if cols[1].add_enabled(idle, egui::Button::new("Download")).clicked() {
                        self.cmd(VehicleCmd::DownloadMission);
                    }
                    if cols[0].add_enabled(idle, egui::Button::new("Clear vehicle")).clicked() {
                        self.cmd(VehicleCmd::ClearMission);
                    }
                    if cols[1]
                        .add_enabled(!self.plan.is_empty(), egui::Button::new("Discard plan"))
                        .clicked()
                    {
                        self.plan.clear();
                    }
                });
                let unsynced = self.plan != s.vehicle_mission;
                if unsynced {
                    ui.label(
                        RichText::new("⚠ The plan is different from the mission on the vehicle. Upload it to fly it.")
                            .color(theme::caution())
                            .size(theme::TYPE_CAPTION),
                    );
                }
                self.action_button(
                    ui,
                    Action::StartMission,
                    idle && !unsynced && !s.vehicle_mission.is_empty(),
                );
            },
        );
        if let Some(e) = edit {
            self.apply_edit(e);
        }
        if open {
            self.open_plan();
        }
        if save {
            self.save_plan(s);
        }
    }
}
