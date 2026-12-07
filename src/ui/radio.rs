//! Connections, Telemetry radios: the settings of the DroneBridge units on all links.

use std::collections::BTreeMap;

use eframe::egui::{self, RichText};

use super::{App, theme};
use crate::manager::{Command, Shared};
use crate::radio::{self, Kind, Radio, Setting};

/// Changed values that are not written yet, by system ID and parameter name.
pub type RadioEdits = BTreeMap<(u8, &'static str), f64>;

impl App {
    pub(super) fn radios_section(&mut self, ui: &mut egui::Ui, sh: &Shared) {
        ui.label(theme::caption(
            "Settings of DroneBridge for ESP32 units, through MAVLink. The Wi-Fi name, password, IP addresses and \
             ESP-NOW key are only in the DroneBridge web interface.",
        ));
        // The ground unit first: a change there does not cut the way to the air unit.
        let mut units: Vec<(u8, &Radio)> = sh.radios.iter().map(|(id, r)| (*id, r)).collect();
        units.sort_by_key(|(id, r)| (r.mode() != Some(radio::MODE_ESPNOW_GND), *id));
        let Some(first) = units.first().map(|(id, _)| *id) else {
            ui.add_space(theme::SPACE_2);
            ui.label(theme::caption(
                "No telemetry radio. A DroneBridge unit shows here when its serial protocol is MAVLink.",
            ));
            return;
        };
        let shown = self
            .radio_shown
            .filter(|id| sh.radios.contains_key(id))
            .unwrap_or(first);
        let name = |id: u8, r: &Radio| format!("{} (system {id})", radio::role(r.mode()));
        ui.add_space(theme::SPACE_2);
        ui.horizontal(|ui| {
            ui.label("Unit");
            egui::ComboBox::from_id_salt("radio_unit")
                .selected_text(name(shown, &sh.radios[&shown]))
                .width(240.0)
                .show_ui(ui, |ui| {
                    for (id, r) in &units {
                        let mut label = name(*id, r);
                        if self.radio_edits.keys().any(|(sys, _)| sys == id) {
                            label += ", changed";
                        }
                        if ui.selectable_label(*id == shown, label).clicked() {
                            self.radio_shown = Some(*id);
                        }
                    }
                });
        });
        ui.add_space(theme::SPACE_2);
        self.radio_unit(ui, shown, &sh.radios[&shown]);
    }

    fn radio_unit(&mut self, ui: &mut egui::Ui, system: u8, r: &Radio) {
        let (got, total) = r.params.progress();
        if r.params.loading() {
            ui.horizontal(|ui| {
                ui.spinner();
                ui.label(theme::caption(format!("Reading the settings: {got} of {total}")));
            });
            return;
        }
        if !r.is_dronebridge() {
            ui.label(theme::caption(
                "This radio does not answer with DroneBridge settings. Other telemetry radios are not supported.",
            ));
            if ui.button("Read again").clicked() {
                self.manager.send(Command::RadioRead(system));
            }
            return;
        }

        let changes: Vec<(&'static str, f64)> = self
            .radio_edits
            .iter()
            .filter(|((sys, _), _)| *sys == system)
            .map(|((_, name), v)| (*name, *v))
            .collect();
        let risky: Vec<&str> = changes
            .iter()
            .filter_map(|(name, _)| radio::setting(name).filter(|s| s.cuts_link).map(|s| s.label))
            .collect();
        ui.horizontal(|ui| {
            if ui.button("Read again").clicked() {
                self.radio_edits.retain(|(sys, _), _| *sys != system);
                self.radio_confirm = None;
                self.manager.send(Command::RadioRead(system));
            }
            let write = egui::Button::new(match changes.len() {
                0 => "Write".to_string(),
                n => format!("Write {n} changes"),
            });
            if ui.add_enabled(!changes.is_empty(), write).clicked() {
                if risky.is_empty() || self.radio_confirm == Some(system) {
                    for (name, v) in &changes {
                        self.manager.send(Command::RadioSet(system, name.to_string(), *v));
                    }
                    self.radio_edits.retain(|(sys, _), _| *sys != system);
                    self.radio_confirm = None;
                } else {
                    self.radio_confirm = Some(system);
                }
            }
            if ui
                .add_enabled(!changes.is_empty(), egui::Button::new("Discard changes"))
                .clicked()
            {
                self.radio_edits.retain(|(sys, _), _| *sys != system);
                self.radio_confirm = None;
            }
        });
        if self.radio_confirm == Some(system) && !risky.is_empty() {
            ui.label(
                RichText::new(format!(
                    "⚠ A wrong value of {} stops the link to this unit, and you need USB or the web interface to \
                     correct it. Push Write again to write.",
                    risky.join(", ")
                ))
                .color(theme::caution()),
            );
        }
        ui.label(theme::caption(
            "DroneBridge saves a written value at once and uses most settings after a restart. Write both units, \
             then power them off and on.",
        ));

        for (title, settings) in radio::GROUPS {
            let shown: Vec<&Setting> = settings
                .iter()
                .filter(|s| r.params.params.contains_key(s.name))
                .collect();
            if shown.is_empty() {
                continue;
            }
            theme::section(ui, title);
            egui::Grid::new(("radio", system, *title))
                .num_columns(3)
                .spacing(super::setup::GRID)
                .show(ui, |ui| {
                    for s in shown {
                        let value = r.params.params[s.name].value;
                        let key = (system, s.name);
                        let staged = self.radio_edits.get(&key).copied();
                        let mut v = staged.unwrap_or(value);
                        let label = RichText::new(s.label);
                        ui.horizontal(|ui| {
                            ui.spacing_mut().item_spacing.x = theme::SPACE_1;
                            let label = if staged.is_some() {
                                label.color(theme::command())
                            } else {
                                label
                            };
                            ui.add(egui::Label::new(label).selectable(false)).on_hover_text(s.help);
                            ui.add(egui::Label::new(theme::caption("(?)")).selectable(false))
                                .on_hover_cursor(egui::CursorIcon::Help)
                                .on_hover_text(s.help);
                        });
                        if control(ui, system, s, &mut v) {
                            if v == value {
                                self.radio_edits.remove(&key);
                            } else {
                                self.radio_edits.insert(key, v);
                            }
                        }
                        super::params::write_status(ui, r.params.write_state(s.name));
                        ui.end_row();
                    }
                });
        }
    }
}

/// The editor of one setting. Returns true when the user changed the value.
fn control(ui: &mut egui::Ui, system: u8, s: &Setting, v: &mut f64) -> bool {
    let before = *v;
    let r = match s.kind {
        Kind::Switch => {
            let mut on = *v != 0.0;
            let r = ui.checkbox(&mut on, "");
            *v = if on { 1.0 } else { 0.0 };
            r
        }
        Kind::Choice(options) => {
            egui::ComboBox::from_id_salt(("radio", system, s.name))
                .selected_text(s.text(*v))
                .width(240.0)
                .show_ui(ui, |ui| {
                    for (raw, o) in options {
                        ui.selectable_value(v, *raw, *o);
                    }
                })
                .response
        }
        Kind::Number { min, max, unit } => ui.add(
            egui::DragValue::new(v)
                .range(min..=max)
                .speed(((max - min) / 500.0).max(0.1))
                .fixed_decimals(0)
                .suffix(if unit.is_empty() {
                    String::new()
                } else {
                    format!(" {unit}")
                }),
        ),
    };
    r.on_hover_text(s.help);
    *v != before && s.valid(*v)
}
