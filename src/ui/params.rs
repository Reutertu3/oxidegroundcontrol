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
const GROUP_WIDTH: f32 = 158.0;
const NAME_WIDTH: f32 = 190.0;
const VALUE_WIDTH: f32 = 180.0;
const UNITS_WIDTH: f32 = 64.0;
/// Fits "Reboot vehicle".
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
            self.param_compare = None;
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
            if s.vehicle.firmware == Firmware::Betaflight {
                ui.label(theme::caption("The board saves and restarts"));
            } else if self.param_changes.keys().any(reboot_required) {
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
        self.param_compare_modal(ctx);
        self.bf_restore_modal(ctx);
        let (docs, docs_note) = self.param_docs(ctx, s);
        let screen = ctx.content_rect();
        let size = egui::vec2(
            (screen.width() - 2.0 * (theme::EDGE + theme::SPACE_4)).min(theme::PANEL_WIDTH),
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
                    let betaflight = s.vehicle.firmware == Firmware::Betaflight;
                    theme::title(ui, if betaflight { "Settings" } else { "Parameters" });
                    let (got, total) = store.progress();
                    ui.label(theme::data(format!("{got} of {total}")).color(theme::muted()));
                    ui.label(theme::caption(docs_note));
                    if betaflight && store.params.is_empty() && !self.betaflight_read_once(s) {
                        ui.label(theme::caption("Refresh reads the settings from the CLI."));
                    }
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        let any = !store.params.is_empty();
                        let hover = match s.vehicle.firmware {
                            Firmware::Betaflight if s.vehicle.version < Some((4, 5, 4)) => {
                                "Read all settings from the CLI. Betaflight before 4.5.4 restarts after it."
                            }
                            Firmware::Betaflight => "Read all settings from the CLI",
                            _ => "Read all parameters from the vehicle again",
                        };
                        if ui
                            .add_enabled(connected, egui::Button::new("Refresh"))
                            .on_hover_text(hover)
                            .clicked()
                        {
                            self.cmd(VehicleCmd::RequestParams);
                        }
                        if ui.add_enabled(any, egui::Button::new("Save to file…")).clicked() {
                            self.save_params(s, docs.as_deref());
                        }
                        if ui
                            .add_enabled(any, egui::Button::new("Load from file…"))
                            .on_hover_text("The values of the file become changes. Write them to send them.")
                            .clicked()
                        {
                            let betaflight = docs.as_deref().filter(|_| s.vehicle.firmware == Firmware::Betaflight);
                            self.load_params(&store.params, betaflight);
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
        if matches!(v.firmware, Firmware::Px4 | Firmware::Betaflight) {
            return match &s.px4_docs {
                Px4Docs::Idle => (None, String::new()),
                Px4Docs::Asked(_) | Px4Docs::Reading(..) => (None, "Loading the descriptions from the vehicle…".into()),
                Px4Docs::Downloading(..) => (None, "Downloading the descriptions…".into()),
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

    fn save_params(&mut self, s: &VehicleCtx, docs: Option<&MetaMap>) {
        let qgc = s.vehicle.firmware == Firmware::Px4;
        let betaflight = s.vehicle.firmware == Firmware::Betaflight;
        let ext = match (qgc, betaflight) {
            (_, true) => "txt",
            (true, _) => "params",
            _ => "param",
        };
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
        let saved = format!("{saved} UTC");
        let text = match docs {
            Some(docs) if betaflight => crate::betaflight::write_set_lines(&s.params.params, docs, &saved),
            _ => write_file(&s.params.params, qgc, s.vehicle.target.unwrap_or_default(), &saved),
        };
        match std::fs::write(&path, text) {
            Ok(()) => self.notify(format!("Saved {} parameters", s.params.params.len())),
            Err(e) => self.notify(format!("Could not save the parameters: {e}")),
        }
    }

    /// Reads a parameter file and shows its differences from the vehicle. The selected ones become changes.
    fn load_params(&mut self, params: &BTreeMap<String, Param>, betaflight: Option<&MetaMap>) {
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
        let name = path
            .file_name()
            .map_or(String::new(), |n| n.to_string_lossy().into_owned());
        let values = match betaflight {
            Some(docs) => crate::betaflight::read_set_lines(&text, docs),
            None => read_file(&text),
        };
        if betaflight.is_some() {
            let other = crate::betaflight::other_lines(&text);
            self.bf_restore = (!other.is_empty()).then(|| (name.clone(), other));
        }
        let c = compare(name, params, values);
        if c.rows.is_empty() {
            let notes = c.notes().join(" ");
            self.stage_comparison(c);
            self.notify(format!("The file has the values of the vehicle. {notes}"));
        } else {
            self.param_compare = Some(c);
        }
    }

    /// The lines of a Betaflight backup that are not settings: shown after the comparison, written on request.
    fn bf_restore_modal(&mut self, ctx: &egui::Context) {
        if self.param_compare.is_some() {
            return;
        }
        let Some((file, lines)) = &self.bf_restore else { return };
        let (mut write, mut close) = (false, false);
        let modal = egui::Modal::new(egui::Id::unique("bf_restore")).show(ctx, |ui| {
            ui.set_width(COMPARE_WIDTH);
            theme::title(ui, &format!("More in {file}"));
            ui.add_space(theme::SPACE_2);
            let mut kinds: Vec<&str> = lines.iter().filter_map(|l| l.split_whitespace().next()).collect();
            kinds.dedup();
            ui.label(format!(
                "The file also has {} lines that are not settings: {}. Write them to the board and save? The board \
                 restarts. Write the settings first if you changed them.",
                lines.len(),
                kinds.join(", ")
            ));
            ui.add_space(theme::SPACE_2);
            egui::ScrollArea::vertical().max_height(240.0).show(ui, |ui| {
                for l in lines {
                    ui.label(theme::data(l));
                }
            });
            ui.add_space(theme::SPACE_2);
            ui.horizontal(|ui| {
                write = ui.add(theme::primary("Write and save")).clicked();
                close = ui.button("Skip").clicked();
            });
        });
        if write && let Some(system) = self.active {
            self.manager
                .send(crate::manager::Command::BetaflightCli(system, lines.clone()));
        }
        if write || close || modal.should_close() {
            self.bf_restore = None;
        }
    }

    /// Stages the selected differences. Staged changes of parameters that have the value of the file go.
    fn stage_comparison(&mut self, c: Comparison) {
        for name in &c.same {
            self.param_changes.remove(name);
        }
        for d in c.rows.iter().filter(|d| d.selected) {
            self.param_changes.insert(d.name.clone(), d.file);
        }
    }

    /// The differences of a parameter file from the vehicle, before they become changes.
    pub(super) fn param_compare_modal(&mut self, ctx: &egui::Context) {
        let Some(c) = &mut self.param_compare else { return };
        let (mut stage, mut close) = (false, false);
        let modal = egui::Modal::new(egui::Id::unique("param_compare")).show(ctx, |ui| {
            ui.set_width(COMPARE_WIDTH);
            theme::title(ui, &format!("Compare {}", c.file));
            ui.add_space(theme::SPACE_2);
            ui.label(format!(
                "{} values of the file are different from the vehicle, {} are the same.",
                c.rows.len(),
                c.same.len()
            ));
            for note in c.notes() {
                ui.label(theme::caption(note).color(theme::caution()));
            }
            ui.add_space(theme::SPACE_2);
            ui.horizontal(|ui| {
                if ui.button("Select all").clicked() {
                    c.rows.iter_mut().for_each(|d| d.selected = true);
                }
                if ui.button("Select none").clicked() {
                    c.rows.iter_mut().for_each(|d| d.selected = false);
                }
            });
            ui.add_space(theme::SPACE_1);
            egui::ScrollArea::vertical()
                .max_height(ctx.content_rect().height() * 0.55)
                .auto_shrink([false, true])
                .show(ui, |ui| {
                    egui::Grid::new("param_compare_rows")
                        .num_columns(4)
                        .striped(true)
                        .spacing([theme::SPACE_4, theme::SPACE_1])
                        .show(ui, |ui| {
                            ui.label("");
                            ui.label(theme::caption("Parameter"));
                            ui.label(theme::caption("Vehicle"));
                            ui.label(theme::caption("File"));
                            ui.end_row();
                            for d in &mut c.rows {
                                ui.checkbox(&mut d.selected, "");
                                ui.label(theme::data(&d.name));
                                ui.label(theme::data(format_value(d.vehicle, d.integer)).color(theme::muted()));
                                ui.label(theme::data(format_value(d.file, d.integer)));
                                ui.end_row();
                            }
                        });
                });
            ui.add_space(theme::SPACE_4);
            let n = c.rows.iter().filter(|d| d.selected).count();
            ui.horizontal(|ui| {
                let label = format!("Stage {n} {}", if n == 1 { "change" } else { "changes" });
                stage = ui
                    .add_enabled(n > 0, theme::primary(&label))
                    .on_hover_text("The values become changes. Write them to send them to the vehicle.")
                    .clicked();
                close = ui.button("Cancel").clicked();
            });
        });
        if stage && let Some(c) = self.param_compare.take() {
            let n = c.rows.iter().filter(|d| d.selected).count();
            self.stage_comparison(c);
            self.notify(format!(
                "{n} changes from the file. Write them to send them to the vehicle."
            ));
        } else if close || modal.should_close() {
            self.param_compare = None;
        }
    }
}

/// Fits the name, the two values and the notes of the comparison.
const COMPARE_WIDTH: f32 = 640.0;

/// A parameter file beside the parameters of the vehicle.
pub(super) struct Comparison {
    file: String,
    /// The values that are different, all selected at first.
    rows: Vec<Difference>,
    same: Vec<String>,
    /// Parameters of the file that the vehicle does not have.
    unknown: Vec<String>,
    /// Values that do not fit the type of the parameter.
    invalid: Vec<String>,
}

struct Difference {
    name: String,
    vehicle: f64,
    file: f64,
    integer: bool,
    selected: bool,
}

impl Comparison {
    fn notes(&self) -> Vec<String> {
        let mut notes = Vec::new();
        if !self.unknown.is_empty() {
            notes.push(format!(
                "{} parameters of the file are not on the vehicle: {}.",
                self.unknown.len(),
                short_list(&self.unknown)
            ));
        }
        if !self.invalid.is_empty() {
            notes.push(format!(
                "These values do not fit their type: {}.",
                short_list(&self.invalid)
            ));
        }
        notes
    }
}

/// The first names of a list, and how many more.
fn short_list(names: &[String]) -> String {
    const SHOWN: usize = 8;
    let mut text = names.iter().take(SHOWN).cloned().collect::<Vec<_>>().join(", ");
    if names.len() > SHOWN {
        text += &format!(" and {} more", names.len() - SHOWN);
    }
    text
}

/// Compares the values of a file with the vehicle. For a name that the file has more than once, the last value counts.
fn compare(file: String, params: &BTreeMap<String, Param>, values: Vec<(String, f64)>) -> Comparison {
    let values: BTreeMap<String, f64> = values.into_iter().collect();
    let mut c = Comparison {
        file,
        rows: Vec::new(),
        same: Vec::new(),
        unknown: Vec::new(),
        invalid: Vec::new(),
    };
    for (name, value) in values {
        match params.get(&name) {
            None => c.unknown.push(name),
            Some(p) if check_value(value, p.ptype).is_err() => c.invalid.push(name),
            Some(p) if same(value, p.value) => c.same.push(name),
            Some(p) => c.rows.push(Difference {
                name,
                vehicle: p.value,
                file: value,
                integer: is_integer(p.ptype),
                selected: true,
            }),
        }
    }
    c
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_file_compares_with_the_vehicle() {
        let param = |value, ptype| Param { value, ptype };
        let params: BTreeMap<String, Param> = [
            ("ATC_RAT_RLL_P", param(0.135, MavParamType::MAV_PARAM_TYPE_REAL32)),
            ("FRAME_CLASS", param(1.0, MavParamType::MAV_PARAM_TYPE_INT8)),
            ("SERIAL1_BAUD", param(57.0, MavParamType::MAV_PARAM_TYPE_INT32)),
        ]
        .into_iter()
        .map(|(n, p)| (n.to_string(), p))
        .collect();
        let file = read_file(
            "ATC_RAT_RLL_P,0.15\nFRAME_CLASS,1\nFRAME_CLASS,2\nSERIAL1_BAUD,57.000001\nGONE_PARAM,3\nSERIAL1_BAUD,57\n\
             FRAME_TYPE,1\n",
        );
        let c = compare("copter.param".into(), &params, file);
        let names: Vec<&str> = c.rows.iter().map(|d| d.name.as_str()).collect();
        assert_eq!(
            names,
            ["ATC_RAT_RLL_P", "FRAME_CLASS"],
            "the last value of a name counts"
        );
        assert!(c.rows.iter().all(|d| d.selected));
        assert_eq!((c.rows[1].vehicle, c.rows[1].file, c.rows[1].integer), (1.0, 2.0, true));
        assert_eq!(c.same, ["SERIAL1_BAUD"]);
        assert_eq!(c.unknown, ["FRAME_TYPE", "GONE_PARAM"]);
        assert_eq!(c.notes().len(), 1);

        let c = compare("x".into(), &params, read_file("FRAME_CLASS,1.5\n"));
        assert_eq!(c.invalid, ["FRAME_CLASS"], "not an integer");

        let many: Vec<String> = (0..10).map(|i| format!("P{i}")).collect();
        assert_eq!(short_list(&many), "P0, P1, P2, P3, P4, P5, P6, P7 and 2 more");
    }
}
