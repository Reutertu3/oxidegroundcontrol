use std::collections::BTreeMap;
use std::sync::Arc;

use eframe::egui::{self, Align2, Key, RichText};
use mavlink::dialects::ardupilotmega::MavParamType;

use super::App;
use super::hardware::utc_date;
use super::theme;
use crate::manager::{VehicleCmd, VehicleCtx};
use crate::param_meta::{self, Meta, MetaMap, Px4Docs, State};
use crate::params::{
    Param, WriteState, check_value, format_value, group, is_integer, parse_value, read_file, write_file,
};
use crate::vehicle::Firmware;

const ROW_HEIGHT: f32 = theme::CONTROL_HEIGHT + theme::TYPE_CAPTION + theme::SPACE_1 + theme::SPACE_2;
const PANEL_WIDTH: f32 = 1040.0;
const GROUP_WIDTH: f32 = 158.0;
const NAME_WIDTH: f32 = 190.0;
const VALUE_WIDTH: f32 = 180.0;
const UNITS_WIDTH: f32 = 64.0;
/// Fits "Confirm Reboot vehicle".
pub(super) const REBOOT_WIDTH: f32 = 200.0;

/// Two values are the same if they differ only by float rounding.
pub(super) fn same(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1e-6 * a.abs().max(1.0)
}

impl App {
    /// Changes that are not written belong to one vehicle. They go when another vehicle becomes active.
    pub(super) fn follow_param_owner(&mut self, s: &VehicleCtx) {
        let owner = self.active.map(|id| (id, s.generation));
        if self.param_changes_of != owner {
            self.param_changes.clear();
            self.param_changes_of = owner;
            self.param_edit = None;
            self.param_batch.clear();
        }
    }

    /// Stages `value` as a change, or removes the change when `value` is the value of the vehicle.
    pub(super) fn stage(&mut self, name: &str, value: f64, current: f64) {
        if same(value, current) {
            self.param_changes.remove(name);
        } else {
            self.param_changes.insert(name.to_string(), value);
        }
    }

    /// "Write" and "Discard" for the staged changes. After a write: its outcome, and "Reboot vehicle" when a
    /// written parameter needs it.
    pub(super) fn write_bar(&mut self, ui: &mut egui::Ui, s: &VehicleCtx, docs: Option<&MetaMap>) {
        let reboot_required = |name: &String| docs.and_then(|d| d.get(name)).is_some_and(|m| m.reboot_required);
        let n = self.param_changes.len();
        if n > 0 {
            let label = format!("Write {n} {}", if n == 1 { "change" } else { "changes" });
            let write = ui
                .add_enabled(s.vehicle.connected(), theme::primary(&label))
                .on_disabled_hover_text("Connect the vehicle first");
            if write.clicked() {
                self.param_batch = self.param_changes.keys().cloned().collect();
                for (name, value) in std::mem::take(&mut self.param_changes) {
                    self.cmd(VehicleCmd::SetParam(name, value));
                }
            }
            if ui.button("Discard").clicked() {
                self.param_changes.clear();
                self.param_edit = None;
            }
            if self.param_changes.keys().any(reboot_required) {
                ui.label(theme::caption("Reboot the vehicle after writing").color(theme::caution()));
            }
            return;
        }
        let states: Vec<_> = self.param_batch.iter().map(|n| (n, s.params.write_state(n))).collect();
        // A full read of the parameters forgets the outcome.
        if states.iter().all(|(_, st)| st.is_none()) {
            self.param_batch.clear();
            return;
        }
        let total = states.len();
        let pending = states.iter().filter(|(_, st)| *st == Some(WriteState::Pending)).count();
        if pending > 0 {
            ui.spinner();
            ui.label(format!("Writing {} of {total}", total - pending + 1));
            ui.ctx().request_repaint_after(std::time::Duration::from_millis(100));
            return;
        }
        let failed: Vec<&str> = states
            .iter()
            .filter(|(_, st)| !matches!(st, Some(WriteState::Written)))
            .map(|(n, _)| n.as_str())
            .collect();
        if failed.is_empty() {
            let text = match states.as_slice() {
                [(name, _)] => format!("{name} written"),
                _ => format!("{total} parameters written"),
            };
            ui.label(RichText::new(text).color(theme::engaged()));
        } else {
            let text = format!("⚠ Not written: {}", failed.join(", "));
            ui.label(RichText::new(text).color(theme::warning()));
        }
        let written_reboot = states
            .iter()
            .any(|(n, st)| *st == Some(WriteState::Written) && reboot_required(n));
        if written_reboot {
            let enabled = s.vehicle.connected() && !s.vehicle.armed;
            let sent = ui
                .allocate_ui(
                    egui::vec2(ui.available_width().min(REBOOT_WIDTH), theme::COMMAND_HEIGHT),
                    |ui| self.action_button(ui, super::Action::Reboot, enabled),
                )
                .inner;
            if sent {
                self.param_batch.clear();
            }
        }
    }

    pub(super) fn params_panel(&mut self, ctx: &egui::Context, s: &VehicleCtx) {
        let (docs, docs_note) = self.param_docs(ctx, s);
        let screen = ctx.content_rect();
        let size = egui::vec2(
            (screen.width() - 2.0 * (theme::EDGE + theme::SPACE_4)).min(PANEL_WIDTH),
            screen.height() - theme::content_top(ctx) - theme::EDGE - 2.0 * theme::SPACE_4,
        );
        let store = &s.params;
        let connected = s.vehicle.connected();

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
                    ui.label(theme::caption(docs_note));
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        let any = !store.params.is_empty();
                        if ui
                            .add_enabled(connected, egui::Button::new("Refresh"))
                            .on_hover_text("Read all parameters from the vehicle again")
                            .clicked()
                        {
                            self.cmd(VehicleCmd::RequestParams);
                        }
                        if ui.add_enabled(any, egui::Button::new("Save to file…")).clicked() {
                            self.save_params(s);
                        }
                        if ui
                            .add_enabled(any, egui::Button::new("Load from file…"))
                            .on_hover_text("The values of the file become changes. Write them to send them.")
                            .clicked()
                        {
                            self.load_params(&store.params);
                        }
                    });
                });
                ui.horizontal(|ui| {
                    ui.add(
                        egui::TextEdit::singleline(&mut self.param_filter)
                            .hint_text("Find a parameter or a description")
                            .desired_width(GROUP_WIDTH * 2.0 + theme::SPACE_2),
                    );
                    ui.add_space(theme::SPACE_4);
                    self.write_bar(ui, s, docs.as_deref());
                });
                if store.loading() {
                    let (got, total) = store.progress();
                    ui.add(theme::bar(got as f32 / total.max(1) as f32).desired_height(theme::SPACE_2));
                }
                ui.separator();
                self.list_params(ui, s, docs.as_deref());
            },
        );
    }

    /// The documentation of the vehicle's parameters, and a note on its state.
    pub(super) fn param_docs(&mut self, ctx: &egui::Context, s: &VehicleCtx) -> (Option<Arc<MetaMap>>, String) {
        let v = &s.vehicle;
        if v.firmware == Firmware::Px4 {
            return match &s.px4_docs {
                Px4Docs::Idle => (None, String::new()),
                Px4Docs::Asked(_) | Px4Docs::Reading(..) => (None, "Loading the descriptions from the vehicle…".into()),
                Px4Docs::Ready(docs) => (Some(docs.clone()), "Descriptions from the vehicle".into()),
                Px4Docs::Failed(e) => (None, format!("No descriptions: {e}")),
            };
        }
        // Without a version the newest documentation is used, but only when the parameters are there: the version
        // can still come.
        if v.firmware != Firmware::ArduPilot
            || v.version.is_none() && (s.params.loading() || s.params.params.is_empty())
        {
            return (None, String::new());
        }
        let state = self
            .param_docs
            .entry(format!("{:?} {:?}", v.mav_type, v.version))
            .or_insert_with(|| param_meta::load(v.mav_type, v.version, ctx))
            .clone();
        let Ok(state) = state.lock() else {
            return (None, String::new());
        };
        match &*state {
            State::Loading => (None, "Loading the descriptions…".into()),
            State::Ready(docs, release) => (Some(docs.clone()), format!("Descriptions of {release}")),
            State::Failed(e) => (None, format!("No descriptions: {e}")),
        }
    }

    fn list_params(&mut self, ui: &mut egui::Ui, s: &VehicleCtx, docs: Option<&MetaMap>) {
        let params = &s.params.params;
        // The groups of the documentation (PX4), else the groups of the app.
        let mut groups: BTreeMap<&str, Vec<&String>> = BTreeMap::new();
        for name in params.keys() {
            let g = docs
                .and_then(|d| d.get(name))
                .map(|m| m.group.as_str())
                .filter(|g| !g.is_empty())
                .unwrap_or_else(|| group(name));
            groups.entry(g).or_default().push(name);
        }
        // "Other" goes last, after the named functions.
        let order: Vec<&str> = groups
            .keys()
            .copied()
            .filter(|g| *g != "Other")
            .chain(groups.contains_key("Other").then_some("Other"))
            .collect();
        if let (Some(g), Some(first)) = (&self.param_group, order.first())
            && !groups.contains_key(g.as_str())
        {
            self.param_group = Some(first.to_string());
        }
        let filter = self.param_filter.to_lowercase();
        // A search looks in all parameters, and in the names and descriptions of the documentation.
        let names: Vec<&String> = match &self.param_group {
            Some(g) if filter.is_empty() => groups.get(g.as_str()).cloned().unwrap_or_default(),
            _ => params
                .keys()
                .filter(|name| {
                    name.to_lowercase().contains(&filter)
                        || docs.and_then(|d| d.get(*name)).is_some_and(|m| {
                            m.display_name.to_lowercase().contains(&filter)
                                || m.description.to_lowercase().contains(&filter)
                        })
                })
                .collect(),
        };

        ui.horizontal_top(|ui| {
            let nav = GROUP_WIDTH * 2.0 + theme::SPACE_2;
            ui.vertical(|ui| {
                ui.set_width(nav);
                egui::ScrollArea::vertical()
                    .id_salt("param_groups")
                    .auto_shrink(false)
                    .show(ui, |ui| {
                        let button = |selected: bool, label: &str, count: usize, width: f32| {
                            egui::Button::selectable(selected, label)
                                .right_text(theme::data(count.to_string()).color(theme::muted()))
                                .min_size(egui::vec2(width, theme::COMMAND_HEIGHT))
                        };
                        if ui
                            .add(button(self.param_group.is_none(), "All parameters", params.len(), nav))
                            .clicked()
                        {
                            self.param_group = None;
                        }
                        ui.add_space(theme::SPACE_2);
                        egui::Grid::new("param_group_grid")
                            .num_columns(2)
                            .spacing([theme::SPACE_2, theme::SPACE_1])
                            .show(ui, |ui| {
                                for (i, g) in order.iter().enumerate() {
                                    let selected = self.param_group.as_deref() == Some(*g);
                                    if ui.add(button(selected, g, groups[g].len(), GROUP_WIDTH)).clicked() {
                                        self.param_group = Some(g.to_string());
                                        self.param_filter.clear();
                                    }
                                    if i % 2 == 1 {
                                        ui.end_row();
                                    }
                                }
                            });
                    });
            });
            ui.separator();
            ui.vertical(|ui| {
                egui::ScrollArea::vertical()
                    .auto_shrink(false)
                    .show_rows(ui, ROW_HEIGHT, names.len(), |ui, range| {
                        for name in &names[range] {
                            let meta = docs.and_then(|d| d.get(*name));
                            self.list_row(ui, name, &params[*name], meta, s.params.write_state(name));
                        }
                    });
            });
        });
    }

    fn list_row(
        &mut self,
        ui: &mut egui::Ui,
        name: &str,
        param: &Param,
        meta: Option<&Meta>,
        state: Option<WriteState>,
    ) {
        let integer = is_integer(param.ptype);
        let shown = self.param_changes.get(name).copied().unwrap_or(param.value);
        let changed = self.param_changes.contains_key(name);
        let tip = meta.map(|m| tooltip(m, integer));
        let mut new = None;
        ui.vertical(|ui| {
            ui.set_height(ROW_HEIGHT - theme::SPACE_2);
            ui.horizontal(|ui| {
                ui.set_height(theme::CONTROL_HEIGHT);
                let left = egui::Layout::left_to_right(egui::Align::Center);
                ui.allocate_ui_with_layout(egui::vec2(NAME_WIDTH, theme::CONTROL_HEIGHT), left, |ui| {
                    ui.set_min_width(NAME_WIDTH);
                    let color = if changed { theme::caution() } else { theme::text() };
                    let label = ui.add(egui::Label::new(RichText::new(name).monospace().color(color)).truncate());
                    if let Some(tip) = &tip {
                        label.on_hover_text(tip);
                    }
                });
                ui.allocate_ui_with_layout(egui::vec2(VALUE_WIDTH, theme::CONTROL_HEIGHT), left, |ui| {
                    ui.set_width(VALUE_WIDTH);
                    ui.add_enabled_ui(!meta.is_some_and(|m| m.read_only), |ui| {
                        new = self.value_control(ui, name, shown, param.ptype, meta);
                    });
                });
                ui.allocate_ui_with_layout(egui::vec2(UNITS_WIDTH, theme::CONTROL_HEIGHT), left, |ui| {
                    ui.set_min_width(UNITS_WIDTH);
                    if let Some(m) = meta {
                        ui.label(theme::caption(&m.units));
                    }
                });
                if changed
                    && ui
                        .small_button("Undo")
                        .on_hover_text(format!("Keep {}", format_value(param.value, integer)))
                        .clicked()
                {
                    self.param_changes.remove(name);
                }
                if meta.is_some_and(|m| m.reboot_required) {
                    ui.label(theme::caption("Reboot").color(theme::muted()))
                        .on_hover_text("The vehicle uses a new value after a reboot");
                }
                if !changed {
                    write_status(ui, state);
                }
            });
            let typing_error = match &self.param_edit {
                Some((editing, text, _)) if editing == name => parse_value(text, param.ptype).err(),
                _ => None,
            };
            if let Some(why) = typing_error {
                ui.label(theme::caption(format!("⚠ {why}")).color(theme::warning()));
            } else if let Some(m) = meta {
                let text = match (m.display_name.is_empty(), m.description.is_empty()) {
                    (false, false) => format!("{}. {}", m.display_name.trim_end_matches('.'), m.description),
                    (false, true) => m.display_name.clone(),
                    _ => m.description.clone(),
                };
                let line = ui.add(egui::Label::new(theme::caption(text).color(theme::muted())).truncate());
                if let Some(tip) = &tip {
                    line.on_hover_text(tip);
                }
            }
        });
        if let Some(value) = new {
            self.stage(name, value, param.value);
        }
    }

    /// The value control: a list for named values, check boxes for a bitmask, otherwise a number. Returns the
    /// value that the operator selected.
    pub(super) fn value_control(
        &mut self,
        ui: &mut egui::Ui,
        name: &str,
        shown: f64,
        ptype: MavParamType,
        meta: Option<&Meta>,
    ) -> Option<f64> {
        let integer = is_integer(ptype);
        let mut new = None;
        match meta {
            Some(m) if !m.values.is_empty() => {
                let label = m
                    .values
                    .iter()
                    .find(|(code, _)| same(*code, shown))
                    .map_or_else(|| format_value(shown, integer), |(_, l)| l.clone());
                egui::ComboBox::from_id_salt(("param", name))
                    .width(VALUE_WIDTH)
                    .selected_text(label)
                    .truncate()
                    .show_ui(ui, |ui| {
                        for (code, label) in &m.values {
                            let text = format!("{label} ({})", format_value(*code, integer));
                            if ui.selectable_label(same(*code, shown), text).clicked() {
                                new = Some(*code);
                            }
                        }
                    });
            }
            Some(m) if !m.bits.is_empty() => {
                let mut bits = shown.max(0.0) as u64;
                let set = m.bits.iter().filter(|(b, _)| *b < 64 && bits & (1 << b) != 0).count();
                egui::ComboBox::from_id_salt(("param", name))
                    .width(VALUE_WIDTH)
                    .selected_text(format!("{} ({set} of {})", format_value(shown, true), m.bits.len()))
                    .close_behavior(egui::PopupCloseBehavior::CloseOnClickOutside)
                    .show_ui(ui, |ui| {
                        for (bit, label) in m.bits.iter().filter(|(b, _)| *b < 64) {
                            let mut on = bits & (1 << bit) != 0;
                            if ui.checkbox(&mut on, label).changed() {
                                bits ^= 1 << bit;
                                new = Some(bits as f64);
                            }
                        }
                    });
            }
            _ => match &mut self.param_edit {
                Some((editing, text, before)) if editing == name => {
                    self.param_edit_drawn = true;
                    // A value that fits the type is a change at once; Enter or a click outside ends the edit.
                    let color = if parse_value(text, ptype).is_ok() {
                        theme::text()
                    } else {
                        theme::warning()
                    };
                    let edit = egui::TextEdit::singleline(text)
                        .id(egui::Id::unique(("param_edit", name)))
                        .text_color(color)
                        .desired_width(VALUE_WIDTH);
                    let edit = ui.add(edit);
                    if edit.changed() {
                        new = parse_value(text, ptype).ok();
                        if new.is_none() {
                            match *before {
                                Some(v) => self.param_changes.insert(name.to_string(), v),
                                None => self.param_changes.remove(name),
                            };
                        }
                    }
                    if ui.input(|i| i.key_pressed(Key::Escape)) {
                        match *before {
                            Some(v) => self.param_changes.insert(name.to_string(), v),
                            None => self.param_changes.remove(name),
                        };
                        new = None;
                        self.param_edit = None;
                    } else if edit.lost_focus() {
                        if let Err(why) = parse_value(text, ptype) {
                            self.notify(format!("{why}. {name} keeps its value."));
                        }
                        self.param_edit = None;
                    }
                }
                _ => {
                    let text = format_value(shown, integer);
                    let outside = meta
                        .and_then(|m| m.range)
                        .is_some_and(|(lo, hi)| shown < lo || shown > hi);
                    let rich = if outside {
                        theme::data(&text).color(theme::warning())
                    } else {
                        theme::data(&text)
                    };
                    let mut button = ui.add_sized([VALUE_WIDTH, theme::CONTROL_HEIGHT], egui::Button::new(rich));
                    if outside {
                        button = button.on_hover_text("Outside the documented range");
                    }
                    if button.on_hover_text("Click to edit").clicked() {
                        let before = self.param_changes.get(name).copied();
                        self.param_edit = Some((name.to_string(), text, before));
                        self.param_edit_drawn = true;
                        ui.memory_mut(|m| m.request_focus(egui::Id::unique(("param_edit", name))));
                    }
                }
            },
        }
        new
    }

    fn save_params(&mut self, s: &VehicleCtx) {
        let qgc = s.vehicle.firmware == Firmware::Px4;
        let ext = if qgc { "params" } else { "param" };
        let secs = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map_or(0, |d| d.as_secs() as u32);
        let saved = utc_date(secs);
        // No colon: Windows does not accept it in a file name.
        let stamp = saved.replace(' ', "_").replace(':', "");
        let Some(path) = rfd::FileDialog::new()
            .add_filter("Parameter file", &[ext])
            .set_file_name(format!("vehicle-{}_{stamp}.{ext}", self.active.unwrap_or(1)))
            .set_title("Save parameters")
            .save_file()
        else {
            return;
        };
        let text = write_file(
            &s.params.params,
            qgc,
            s.vehicle.target.unwrap_or_default(),
            &format!("{saved} UTC"),
        );
        match std::fs::write(&path, text) {
            Ok(()) => self.notify(format!("Saved {} parameters", s.params.params.len())),
            Err(e) => self.notify(format!("Could not save the parameters: {e}")),
        }
    }

    fn load_params(&mut self, params: &BTreeMap<String, Param>) {
        let Some(path) = rfd::FileDialog::new()
            .add_filter("Parameter file", &["param", "parm", "params", "txt"])
            .set_title("Load parameters")
            .pick_file()
        else {
            return;
        };
        let text = match std::fs::read_to_string(&path) {
            Ok(text) => text,
            Err(e) => return self.notify(format!("Could not open the file: {e}")),
        };
        let (mut changes, mut unknown, mut invalid) = (0, 0, Vec::new());
        for (name, value) in read_file(&text) {
            match params.get(&name) {
                None => unknown += 1,
                Some(p) if check_value(value, p.ptype).is_err() => invalid.push(name),
                Some(p) if same(value, p.value) => {
                    self.param_changes.remove(&name);
                }
                Some(_) => {
                    self.param_changes.insert(name, value);
                    changes += 1;
                }
            }
        }
        let unknown = match unknown {
            0 => String::new(),
            n => format!(" {n} parameters of the file are not on the vehicle."),
        };
        let invalid = match invalid.as_slice() {
            [] => String::new(),
            names => format!(" These values do not fit their type: {}.", names.join(", ")),
        };
        self.notify(format!(
            "{changes} changes from the file. Write them to send them to the vehicle.{unknown}{invalid}"
        ));
    }
}

/// The outcome of the last write of a parameter, beside its value.
pub(super) fn write_status(ui: &mut egui::Ui, state: Option<WriteState>) {
    let warning = |text: String| RichText::new(text).size(theme::TYPE_CAPTION).color(theme::warning());
    match state {
        None => {}
        Some(WriteState::Pending) => {
            ui.spinner();
        }
        Some(WriteState::Written) => {
            ui.label(theme::caption("Written").color(theme::engaged()));
        }
        Some(WriteState::Rejected(v)) => {
            ui.label(warning(format!("⚠ Rejected, value is {}", format_value(v, false))))
                .on_hover_text("The vehicle did not accept the value. Check the range of the parameter.");
        }
        Some(WriteState::NoResponse) => {
            ui.label(warning("⚠ No response".into()))
                .on_hover_text("The vehicle did not confirm the write. Refresh to read the value again.");
        }
    }
}

/// The full documentation of a parameter, for the hover text.
fn tooltip(m: &Meta, integer: bool) -> String {
    let mut out = m.display_name.clone();
    if !m.description.is_empty() {
        out += &format!("\n\n{}", m.description);
    }
    if let Some((lo, hi)) = m.range {
        let step = m.increment.map(|i| format!(", step {i}")).unwrap_or_default();
        out += &format!(
            "\n\nRange {} to {} {}{step}",
            format_value(lo, integer),
            format_value(hi, integer),
            m.units
        );
    }
    if m.reboot_required {
        out += "\n\nThe vehicle uses a new value after a reboot.";
    }
    if m.read_only {
        out += "\n\nRead-only.";
    }
    out
}
