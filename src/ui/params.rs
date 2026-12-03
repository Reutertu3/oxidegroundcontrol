use eframe::egui::{self, Align2, Key, RichText};

use super::App;
use super::theme;
use crate::manager::{VehicleCmd, VehicleCtx};
use std::collections::BTreeMap;

use crate::params::{group, is_integer};

const ROW_HEIGHT: f32 = theme::CONTROL_HEIGHT + theme::SPACE_2;
const NAME_WIDTH: f32 = 260.0;
const NAV_WIDTH: f32 = 200.0;
const PANEL_WIDTH: f32 = 900.0;
const VALUE_WIDTH: f32 = 160.0;

fn format_value(value: f64, integer: bool) -> String {
    if integer {
        format!("{value:.0}")
    } else {
        format!("{}", value as f32)
    }
}

impl App {
    pub(super) fn params_panel(&mut self, ctx: &egui::Context, s: &VehicleCtx) {
        let screen = ctx.content_rect();
        let size = egui::vec2(
            (screen.width() - 2.0 * (theme::EDGE + theme::SPACE_4)).min(PANEL_WIDTH),
            screen.height() - theme::content_top(ctx) - theme::EDGE - 2.0 * theme::SPACE_4,
        );
        let store = &s.params;

        theme::card(
            ctx,
            "params",
            Align2::CENTER_TOP,
            [0.0, theme::content_top(ctx)],
            |ui| {
                ui.set_width(size.x);
                ui.set_height(size.y);
                ui.horizontal(|ui| {
                    theme::title(ui, "Parameters");
                    let (got, total) = store.progress();
                    ui.label(theme::data(format!("{got} of {total}")).color(theme::muted()));
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if ui
                            .add_enabled(s.vehicle.connected(), egui::Button::new("Refresh"))
                            .clicked()
                        {
                            self.cmd(VehicleCmd::RequestParams);
                        }
                        ui.add(
                            egui::TextEdit::singleline(&mut self.param_filter)
                                .hint_text("Find a parameter")
                                .desired_width(220.0),
                        );
                    });
                });
                if store.loading() {
                    let (got, total) = store.progress();
                    ui.add(theme::bar(got as f32 / total.max(1) as f32).desired_height(theme::SPACE_2));
                }
                ui.separator();

                let mut groups: BTreeMap<&'static str, Vec<&String>> = BTreeMap::new();
                for name in store.params.keys() {
                    groups.entry(group(name)).or_default().push(name);
                }
                // "Other" goes last, after the named functions.
                let order = groups
                    .keys()
                    .copied()
                    .filter(|g| *g != "Other")
                    .chain(groups.contains_key("Other").then_some("Other"));
                let order: Vec<&'static str> = order.collect();
                if let (Some(g), Some(first)) = (self.param_group, order.first())
                    && !groups.contains_key(g)
                {
                    self.param_group = Some(first);
                }
                let filter = self.param_filter.to_uppercase();
                // A search looks in all parameters, as in QGroundControl and Mission Planner.
                let names: Vec<&String> = match self.param_group {
                    Some(g) if filter.is_empty() => groups.get(g).cloned().unwrap_or_default(),
                    _ => store.params.keys().filter(|n| n.contains(&filter)).collect(),
                };
                let mut commit = None;
                ui.horizontal_top(|ui| {
                    ui.vertical(|ui| {
                        ui.set_width(NAV_WIDTH);
                        egui::ScrollArea::vertical()
                            .id_salt("param_groups")
                            .auto_shrink(false)
                            .show(ui, |ui| {
                                let button = |selected: bool, label: &str, count: usize| {
                                    egui::Button::selectable(selected, label)
                                        .right_text(theme::data(count.to_string()).color(theme::muted()))
                                        .min_size(egui::vec2(NAV_WIDTH - theme::SPACE_4, theme::COMMAND_HEIGHT))
                                };
                                let all = self.param_group.is_none();
                                if ui.add(button(all, "All parameters", store.params.len())).clicked() {
                                    self.param_group = None;
                                }
                                ui.add_space(theme::SPACE_2);
                                for g in &order {
                                    if ui
                                        .add(button(self.param_group == Some(*g), g, groups[g].len()))
                                        .clicked()
                                    {
                                        self.param_group = Some(*g);
                                        self.param_filter.clear();
                                    }
                                }
                            });
                    });
                    ui.separator();
                    ui.vertical(|ui| {
                        egui::ScrollArea::vertical().auto_shrink(false).show_rows(
                            ui,
                            ROW_HEIGHT,
                            names.len(),
                            |ui, range| {
                                for name in &names[range] {
                                    let param = &store.params[*name];
                                    let integer = is_integer(param.ptype);
                                    ui.horizontal(|ui| {
                                        ui.set_height(theme::CONTROL_HEIGHT);
                                        let left = egui::Layout::left_to_right(egui::Align::Center);
                                        ui.allocate_ui_with_layout(
                                            egui::vec2(NAME_WIDTH, theme::CONTROL_HEIGHT),
                                            left,
                                            |ui| {
                                                ui.set_min_width(NAME_WIDTH);
                                                ui.add(egui::Label::new(RichText::new(*name).monospace()).truncate());
                                            },
                                        );

                                        match &mut self.param_edit {
                                            Some((editing, text)) if editing == *name => {
                                                let edit =
                                                    ui.add(egui::TextEdit::singleline(text).desired_width(VALUE_WIDTH));
                                                edit.request_focus();
                                                if ui.input(|i| i.key_pressed(Key::Escape)) {
                                                    self.param_edit = None;
                                                } else if edit.lost_focus() && ui.input(|i| i.key_pressed(Key::Enter)) {
                                                    commit = Some(((*name).clone(), text.trim().to_string()));
                                                }
                                            }
                                            _ => {
                                                let shown = format_value(param.value, integer);
                                                let button = ui.add_sized(
                                                    [VALUE_WIDTH, theme::CONTROL_HEIGHT],
                                                    egui::Button::new(theme::data(&shown)),
                                                );
                                                if button.on_hover_text("Click to edit").clicked() {
                                                    self.param_edit = Some(((*name).clone(), shown));
                                                }
                                            }
                                        }
                                        if store.is_pending(name) {
                                            ui.spinner();
                                        }
                                        let ptype = format!("{:?}", param.ptype)
                                            .replace("MAV_PARAM_TYPE_", "")
                                            .to_lowercase();
                                        ui.label(theme::caption(ptype));
                                    });
                                }
                            },
                        );
                    });
                });

                if let Some((name, text)) = commit {
                    match text.parse::<f64>() {
                        Ok(value) => {
                            self.cmd(VehicleCmd::SetParam(name, value));
                            self.param_edit = None;
                        }
                        Err(_) => {
                            ui.label(RichText::new(format!("'{text}' is not a number")).color(theme::warning()));
                        }
                    }
                }
            },
        );
    }
}
