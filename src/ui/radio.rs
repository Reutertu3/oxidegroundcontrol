//! Connections, Telemetry radios: the settings of the DroneBridge units on all links.

use std::collections::BTreeMap;
use std::time::{Duration, Instant};

use eframe::egui::{self, Align2, Color32, RichText};

use super::{App, theme};
use crate::comms::{HISTORY, LinkInfo};
use crate::manager::{Command, Shared};
use crate::radio::{self, Band, Kind, Quality, Radio, Scale, Setting};

/// The loss readouts use the last this many seconds.
pub const LOSS_WINDOW: usize = 10;
/// A graph line has a gap where two samples are further apart than this.
const GAP: Duration = Duration::from_secs(3);

/// Changed values that are not written yet, by system ID and parameter name.
pub type RadioEdits = BTreeMap<(u8, &'static str), f64>;

impl App {
    pub(super) fn radios_section(&mut self, ui: &mut egui::Ui, sh: &Shared) {
        // The ground unit first: a change there does not cut the way to the air unit.
        let mut units: Vec<(u8, &Radio)> = sh.radios.iter().map(|(id, r)| (*id, r)).collect();
        units.sort_by_key(|(id, r)| (r.mode() != Some(radio::MODE_ESPNOW_GND), *id));
        let Some(first) = units.first().map(|(id, _)| *id) else {
            ui.label(theme::caption(
                "No telemetry radio. A DroneBridge unit shows here when its serial protocol is MAVLink, a SiK radio \
                 or an ExpressLRS receiver when its RADIO_STATUS reaches Oxide.",
            ));
            return;
        };
        let shown = self
            .radio_shown
            .filter(|id| sh.radios.contains_key(id))
            .unwrap_or(first);
        let name = |id: u8, r: &Radio| format!("{} (system {id})", r.name());
        ui.add_space(theme::SPACE_2);
        ui.horizontal(|ui| {
            ui.label("Unit");
            egui::ComboBox::from_id_salt("radio_unit")
                .selected_text(name(shown, &sh.radios[&shown]))
                .width(340.0)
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
            ui.add_space(theme::SPACE_4);
            ui.selectable_value(&mut self.radio_settings, false, "Signal");
            ui.selectable_value(&mut self.radio_settings, true, "Settings");
        });
        ui.add_space(theme::SPACE_2);
        let r = &sh.radios[&shown];
        if !self.radio_settings {
            signal(ui, r, link_of(sh, r), theme::RADIO_GRAPH_HEIGHT);
            return;
        }
        ui.label(theme::caption(
            "Settings of DroneBridge for ESP32 units, through MAVLink. The Wi-Fi name, password, IP addresses and \
             ESP-NOW key are only in the DroneBridge web interface.",
        ));
        ui.add_space(theme::SPACE_2);
        self.radio_unit(ui, shown, r);
    }

    /// Readouts in the top bar for the telemetry radio, when there is one.
    pub(super) fn bar_radio(&mut self, ui: &mut egui::Ui, sh: &Shared) {
        let Some((_, r)) = primary(sh) else {
            return;
        };
        let now = Instant::now();
        let (signal, color) = match r.current(now) {
            Some(st) => {
                let (scale, signal) = (r.scale(), r.scale().signal(st.rssi));
                (
                    format!("{signal:.0} {}", scale.signal_unit()),
                    window_color(scale.signal_band().quality(signal)),
                )
            }
            None => ("—".to_string(), theme::muted()),
        };
        let loss = link_of(sh, r).and_then(|l| l.recent_loss_pct(LOSS_WINDOW));
        ui.separator();
        ui.spacing_mut().item_spacing.x = theme::SPACE_4;
        let clicked = theme::clickable_readouts(ui, self.show_radio, "Show the telemetry radio", |ui| {
            theme::readout(ui, "Telemetry", theme::data(signal).color(color));
            theme::readout(
                ui,
                "Link loss",
                match loss {
                    Some(pct) => theme::data(format!("{pct:.1} %")).color(quality_color(Quality::of_loss(pct))),
                    None => theme::data("—").color(theme::muted()),
                },
            );
        });
        if clicked {
            self.show_radio = !self.show_radio;
        }
        ui.spacing_mut().item_spacing.x = theme::SPACE_2;
    }

    /// The signal of the telemetry radio in a window, from a click on its readouts in the top bar.
    pub(super) fn radio_window(&mut self, ctx: &egui::Context, sh: &Shared) {
        let mut open = self.show_radio;
        egui::Window::new("Telemetry radio")
            .open(&mut open)
            // Above the Messages and Video panels of the Fly view.
            .order(egui::Order::Foreground)
            .anchor(Align2::CENTER_TOP, [0.0, theme::content_top(ctx) + theme::SPACE_6])
            .resizable(false)
            .collapsible(false)
            .frame(theme::panel().fill(theme::surface().to_opaque()))
            .show(ctx, |ui| {
                ui.set_width(theme::RADIO_WIDTH);
                let Some((id, r)) = primary(sh) else {
                    ui.label(theme::caption("No telemetry radio."));
                    return;
                };
                ui.horizontal(|ui| {
                    let title = ui.label(RichText::new(format!("{} (system {id})", r.name())).strong());
                    if let Some(v) = r.version {
                        title.on_hover_text(format!("Build {}", v.build));
                    }
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if ui.button("Settings").clicked() {
                            self.radio_shown = Some(id);
                            self.radio_settings = true;
                            self.links_tab = super::links::LinksTab::Radios;
                            self.show_links = true;
                        }
                    });
                });
                ui.add_space(theme::SPACE_2);
                signal(ui, r, link_of(sh, r), theme::RADIO_GRAPH_HEIGHT);
            });
        self.show_radio = open;
        ctx.request_repaint_after(Duration::from_secs(1));
    }

    fn radio_unit(&mut self, ui: &mut egui::Ui, system: u8, r: &Radio) {
        if !r.heartbeat {
            ui.label(theme::caption(
                "A SiK radio or an ExpressLRS receiver has no settings through MAVLink.",
            ));
            return;
        }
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

/// The radio for the top bar: the unit that reports its signal, else the first unit.
fn primary(sh: &Shared) -> Option<(u8, &Radio)> {
    let now = Instant::now();
    sh.radios
        .iter()
        .find(|(_, r)| r.current(now).is_some())
        .or_else(|| sh.radios.iter().next())
        .map(|(id, r)| (*id, r))
}

fn link_of<'a>(sh: &'a Shared, r: &Radio) -> Option<&'a LinkInfo> {
    sh.links.iter().find(|l| l.id == r.link).map(|l| &l.info)
}

/// The colour of a value in the top bar: a good value has the normal text colour, as the GPS and battery readouts.
pub(super) fn quality_color(q: Quality) -> Color32 {
    match q {
        Quality::Good => theme::text(),
        q => window_color(q),
    }
}

/// The colour of a qualified value in the Telemetry radio window, the same as its band in the ribbon.
pub(super) fn window_color(q: Quality) -> Color32 {
    match q {
        Quality::Good => theme::engaged(),
        Quality::Weak => theme::caution(),
        Quality::Bad => theme::warning(),
    }
}

/// The signal of a unit and the traffic of its link: readouts, then graphs over the last 5 minutes.
fn signal(ui: &mut egui::Ui, r: &Radio, link: Option<&LinkInfo>, graph_height: f32) {
    let now = Instant::now();
    let scale = r.scale();
    let st = r.current(now);
    let value = |v: Option<f32>, unit: &str| v.map_or("—".into(), |v| format!("{v:.0} {unit}"));
    // A value with its band: coloured as its band, with a ribbon.
    let qualified = |v: Option<f32>, unit: &str, band: Option<Band>| {
        let text = theme::data(value(v, unit));
        let text = match (v, band) {
            (Some(v), Some(b)) => text.color(window_color(b.quality(v))),
            (None, _) => text.color(theme::muted()),
            _ => text,
        };
        (text, band.map(|b| (b, v)))
    };
    let (signal_name, remote_name) = scale.names();
    let rate = link.and_then(LinkInfo::rate);
    let per_s = |v: Option<f32>, unit: &str| v.map_or("—".into(), |v| format!("{v:.0} {unit}"));
    let bytes = |v: Option<f32>| v.map_or("—".into(), |v| format!("{}/s", super::links::human_bytes(v as u64)));
    let recent = link.and_then(|l| l.recent_loss_pct(LOSS_WINDOW));

    let signal_help = match scale {
        Scale::Elrs => "The uplink link quality at the ExpressLRS receiver: the share of the packets that arrive.",
        _ => "The signal strength that this unit receives.",
    };
    let row = |name, (text, ribbon), help| (name, text, help, ribbon);
    let plain = |name, text, help| (name, text, help, None);
    let left: [(&str, RichText, &str, Ribbon); 6] = [
        row(
            signal_name,
            qualified(
                st.map(|s| scale.signal(s.rssi)),
                scale.signal_unit(),
                Some(scale.signal_band()),
            ),
            signal_help,
        ),
        row(
            remote_name,
            qualified(
                st.map(|s| scale.remote(s.remrssi)),
                scale.remote_unit(),
                Some(scale.remote_band()),
            ),
            "The signal strength that the other unit receives.",
        ),
        plain(
            "Noise",
            theme::data(value(st.and_then(|s| scale.noise(s.noise)), "dBm")),
            "The background noise at this unit.",
        ),
        plain(
            "Remote noise",
            theme::data(value(st.and_then(|s| scale.noise(s.remnoise)), "dBm")),
            "The background noise at the other unit.",
        ),
        row(
            "SNR",
            qualified(st.and_then(|s| scale.snr(s)), "dB", scale.snr_band()),
            "Signal minus noise at this unit. Below 20 dB the link is weak, below 10 dB packets get lost.",
        ),
        row(
            "Remote SNR",
            qualified(st.and_then(|s| scale.remote_snr(s)), "dB", scale.snr_band()),
            "Signal minus noise at the other unit.",
        ),
    ];
    let right: [(&str, RichText, &str); 6] = [
        (
            "Packets",
            theme::data(per_s(rate.map(|r| r.msgs), "/s")),
            "MAVLink messages that come in on the link each second.",
        ),
        (
            "Loss, last 10 s",
            match recent {
                Some(pct) => theme::data(format!("{pct:.1} %")).color(window_color(Quality::of_loss(pct))),
                None => theme::data("—").color(theme::muted()),
            },
            "Messages lost on the link, from gaps in the MAVLink sequence numbers.",
        ),
        (
            "Loss since connected",
            theme::data(link.map_or("—".into(), |l| format!("{:.1} %", l.loss_pct()))),
            "Messages lost since the link opened.",
        ),
        (
            "Receive errors",
            theme::data(per_s(r.history.back().filter(|_| st.is_some()).map(|s| s.errors), "/s")),
            "Packets that the radio received with errors, from RADIO_STATUS.",
        ),
        (
            "Received",
            theme::data(bytes(rate.map(|r| r.rx_bytes))),
            "Bytes from the link each second.",
        ),
        (
            "Sent",
            theme::data(bytes(rate.map(|r| r.tx_bytes))),
            "Bytes to the link each second.",
        ),
    ];
    egui::Grid::new("radio_signal")
        .num_columns(5)
        .spacing([theme::SPACE_4, theme::SPACE_1])
        .min_col_width(100.0)
        .show(ui, |ui| {
            let cell = |ui: &mut egui::Ui, caption: &str, value: RichText, help: &str| {
                ui.add(egui::Label::new(theme::caption(caption)).selectable(false))
                    .on_hover_text(help);
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| ui.label(value));
            };
            for ((caption, value, help, band), (r_caption, r_value, r_help)) in left.into_iter().zip(right) {
                cell(ui, caption, value, help);
                match band {
                    Some((band, v)) => ribbon(ui, band, v),
                    None => {
                        ui.label("");
                    }
                }
                cell(ui, r_caption, r_value, r_help);
                ui.end_row();
            }
        });
    if r.status.is_none() {
        ui.add_space(theme::SPACE_1);
        ui.label(theme::caption(
            "This unit sends no RADIO_STATUS, so there are no signal values. A DroneBridge air unit, a SiK radio and \
             an ExpressLRS receiver send them.",
        ));
    }

    ui.add_space(theme::SPACE_4);
    let history = |f: &dyn Fn(&radio::Sample) -> Option<f32>| -> Vec<(Instant, f32)> {
        r.history.iter().filter_map(|s| f(s).map(|v| (s.at, v))).collect()
    };
    let strip = graph_height / 3.0;
    let mut lines = vec![Line::new(
        signal_name,
        theme::text(),
        history(&|s| Some(scale.signal(s.rssi))),
    )];
    // One scale for each graph: the remote value only when it has the unit of the signal.
    if scale.remote_unit() == scale.signal_unit() {
        lines.push(Line::new(
            remote_name,
            theme::command(),
            history(&|s| Some(scale.remote(s.remrssi))),
        ));
        lines.push(Line::new("Noise", theme::muted(), history(&|s| scale.noise(s.noise))));
    }
    if r.status.is_some() {
        graph(
            ui,
            now,
            strip,
            scale.signal_unit(),
            &lines,
            scale.signal_unit() == "%",
            "",
        );
    }
    let traffic = |f: fn(&crate::comms::LinkSample) -> f32| -> Vec<(Instant, f32)> {
        link.map_or(Vec::new(), |l| l.history.iter().map(|s| (s.at, f(s))).collect())
    };
    graph(
        ui,
        now,
        strip,
        "/s",
        &[Line::new("Packets", theme::text(), traffic(|s| s.msgs))],
        true,
        "No link data yet.",
    );
    graph(
        ui,
        now,
        strip,
        "%",
        &[Line::new("Loss", theme::caution(), traffic(|s| s.loss_pct()))],
        true,
        "No link data yet.",
    );
    ui.label(theme::caption(format!(
        "Last {} min, one sample each second.",
        HISTORY / 60
    )));
}

pub(super) struct Line<'a> {
    name: &'a str,
    color: Color32,
    points: Vec<(Instant, f32)>,
}

impl<'a> Line<'a> {
    pub(super) fn new(name: &'a str, color: Color32, points: Vec<(Instant, f32)>) -> Self {
        Line { name, color, points }
    }
}

/// A strip graph of the last `HISTORY` seconds with its own vertical scale and a legend on the left.
pub(super) fn graph(
    ui: &mut egui::Ui,
    now: Instant,
    height: f32,
    unit: &str,
    lines: &[Line],
    from_zero: bool,
    empty: &str,
) {
    let size = egui::vec2(ui.available_width(), height);
    let (rect, _) = ui.allocate_exact_size(size, egui::Sense::hover());
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, theme::RADIUS_CONTROL, ui.visuals().extreme_bg_color);
    let font = egui::FontId::proportional(theme::TYPE_CAPTION);
    let values = || lines.iter().flat_map(|l| l.points.iter().map(|(_, v)| *v));
    let (Some(lo), Some(hi)) = (values().reduce(f32::min), values().reduce(f32::max)) else {
        painter.text(rect.center(), Align2::CENTER_CENTER, empty, font, theme::muted());
        return;
    };
    let (lo, hi) = nice_range(if from_zero { 0.0 } else { lo }, hi);
    let legend = 130.0;
    let plot = egui::Rect::from_min_max(
        rect.min + egui::vec2(legend, theme::SPACE_2),
        rect.max - egui::vec2(theme::SPACE_6 * 2.0, theme::SPACE_2),
    );
    let span = HISTORY as f32;
    let x = |at: Instant| plot.right() - now.saturating_duration_since(at).as_secs_f32() / span * plot.width();
    let y = |v: f32| plot.bottom() - ((v - lo) / (hi - lo)).clamp(0.0, 1.0) * plot.height();
    for (v, align) in [(hi, Align2::RIGHT_TOP), (lo, Align2::RIGHT_BOTTOM)] {
        painter.hline(plot.x_range(), y(v), egui::Stroke::new(1.0, theme::hairline()));
        painter.text(
            egui::pos2(rect.right() - theme::SPACE_1, y(v)),
            align,
            format!("{v:.0}"),
            font.clone(),
            theme::muted(),
        );
    }
    painter.text(
        egui::pos2(rect.right() - theme::SPACE_1, plot.center().y),
        Align2::RIGHT_CENTER,
        unit,
        font.clone(),
        theme::muted(),
    );
    for (i, l) in lines.iter().enumerate() {
        painter.text(
            egui::pos2(
                rect.left() + theme::SPACE_2,
                rect.top() + theme::SPACE_1 + i as f32 * theme::TYPE_CAPTION * 1.3,
            ),
            Align2::LEFT_TOP,
            format!("━ {}", l.name),
            font.clone(),
            l.color,
        );
        let mut run: Vec<egui::Pos2> = Vec::new();
        let mut last: Option<Instant> = None;
        for (at, v) in &l.points {
            if last.is_some_and(|t| *at - t > GAP) {
                painter.add(egui::Shape::line(
                    std::mem::take(&mut run),
                    egui::Stroke::new(1.5, l.color),
                ));
            }
            run.push(egui::pos2(x(*at), y(*v)));
            last = Some(*at);
        }
        painter.add(egui::Shape::line(run, egui::Stroke::new(1.5, l.color)));
    }
    ui.add_space(theme::SPACE_1);
}

/// A range with round ends that holds `lo..=hi`, at least 10 wide.
fn nice_range(lo: f32, hi: f32) -> (f32, f32) {
    let step = if hi - lo > 100.0 { 50.0 } else { 10.0 };
    let lo = (lo / step).floor() * step;
    let hi = ((hi / step).ceil() * step).max(lo + step);
    (lo, hi)
}

/// The bad, weak and good bands of a value as a thin bar, with a marker at the value. The tooltip gives the limits.
/// A band and the value to mark on it, if a row has a ribbon.
type Ribbon = Option<(Band, Option<f32>)>;

pub(super) fn ribbon(ui: &mut egui::Ui, band: Band, value: Option<f32>) {
    let size = egui::vec2(theme::RADIO_RIBBON.x, theme::CHIP_HEIGHT);
    let (rect, response) = ui.allocate_exact_size(size, egui::Sense::hover());
    let bar = egui::Rect::from_center_size(rect.center(), theme::RADIO_RIBBON);
    let x = |v: f32| bar.left() + ((v - band.min) / (band.max - band.min)).clamp(0.0, 1.0) * bar.width();
    // Without a value the bands are dim: there is nothing to qualify.
    let alpha = if value.is_some() { 1.0 } else { 0.35 };
    let painter = ui.painter();
    for (from, to, color) in [
        (band.min, band.weak, theme::warning()),
        (band.weak, band.good, theme::caution()),
        (band.good, band.max, theme::engaged()),
    ] {
        let segment = egui::Rect::from_x_y_ranges(x(from)..=x(to), bar.y_range());
        painter.rect_filled(segment, 0.0, color.gamma_multiply(alpha));
    }
    if let Some(v) = value {
        let marker = egui::Rect::from_center_size(egui::pos2(x(v), bar.center().y), egui::vec2(2.0, 12.0));
        painter.rect_filled(marker.expand(1.0), 0.0, theme::surface().to_opaque());
        painter.rect_filled(marker, 0.0, theme::text());
    }
    response.on_hover_text(band.text());
}
