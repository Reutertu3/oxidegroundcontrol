use std::time::Duration;

use eframe::egui::{self, RichText};

use super::{App, theme};
use crate::comms;
use crate::manager::Command;
use crate::ntrip::{Ntrip, State};
use crate::rtk_base::Base;

const BAUDS: [u32; 5] = [9600, 38_400, 115_200, 230_400, 460_800];

/// Corrections older than this are stale for an RTK fix.
const STALE: Duration = Duration::from_secs(5);

impl App {
    pub(super) fn start_ntrip(&mut self, ctx: &egui::Context) {
        let sender = self.manager.sender();
        self.ntrip = Some(Ntrip::start(
            self.ntrip_config.clone(),
            move |frame| sender.send(Command::Rtcm(frame)),
            ctx.clone(),
        ));
    }

    pub(super) fn start_base(&mut self, ctx: &egui::Context) {
        let sender = self.manager.sender();
        self.base = Some(Base::start(
            self.base_config.clone(),
            move |frame| sender.send(Command::Rtcm(frame)),
            ctx.clone(),
        ));
    }

    /// Top-bar annunciator while the NTRIP client or the base station runs.
    pub(super) fn rtk_chip(&self, ui: &mut egui::Ui) {
        if self.ntrip.is_none() && self.base.is_none() {
            return;
        }
        let (mut fresh, mut failed, mut surveying) = (false, self.base.is_none(), false);
        if let Some(n) = &self.ntrip {
            let s = n.status.lock().unwrap();
            fresh |= s.last_rx.is_some_and(|t| t.elapsed() < STALE);
            failed &= matches!(s.state, State::Stopped(_));
        }
        if let Some(b) = &self.base {
            let s = b.status.lock().unwrap();
            fresh |= s.rtcm.last_rx.is_some_and(|t| t.elapsed() < STALE);
            surveying |= s.survey.is_some_and(|v| !v.valid);
        }
        let (text, color) = if fresh {
            ("RTCM", theme::engaged())
        } else if surveying {
            ("SURVEY-IN", theme::caution())
        } else if failed {
            ("RTCM FAILED", theme::warning())
        } else {
            ("RTCM LOST", theme::caution())
        };
        theme::chip(ui, text, color);
        ui.ctx().request_repaint_after(Duration::from_secs(1));
    }

    pub(super) fn base_section(&mut self, ui: &mut egui::Ui) {
        ui.add_space(theme::SPACE_4);
        theme::title(ui, "RTK base station");
        ui.label(theme::caption(
            "A u-blox receiver (M8P, F9P) on a serial port. Its RTCM3 goes to every connected vehicle.",
        ));
        ui.add_space(theme::SPACE_1);

        let running = self.base.is_some();
        let c = &mut self.base_config;
        ui.add_enabled_ui(!running, |ui| {
            egui::Grid::new("rtk_base")
                .num_columns(2)
                .spacing([theme::SPACE_3, theme::SPACE_2])
                .show(ui, |ui| {
                    ui.label("Port");
                    ui.horizontal(|ui| {
                        let shown = if c.port.is_empty() { "Select" } else { c.port.as_str() };
                        egui::ComboBox::from_id_salt("rtk_base_port")
                            .selected_text(shown)
                            .width(220.0)
                            .show_ui(ui, |ui| {
                                for p in comms::scan_ports() {
                                    let label = format!("{} {}", p.name, p.label);
                                    ui.selectable_value(&mut c.port, p.name, label);
                                }
                            });
                        egui::ComboBox::from_id_salt("rtk_base_baud")
                            .selected_text(format!("{} baud", c.baud))
                            .show_ui(ui, |ui| {
                                for b in BAUDS {
                                    ui.selectable_value(&mut c.baud, b, format!("{b} baud"));
                                }
                            });
                    });
                    ui.end_row();

                    ui.label("Position");
                    ui.horizontal(|ui| {
                        ui.selectable_value(&mut c.survey, true, "Survey-in");
                        ui.selectable_value(&mut c.survey, false, "Fixed position");
                    });
                    ui.end_row();

                    if c.survey {
                        ui.label("Minimum duration");
                        ui.add(
                            egui::DragValue::new(&mut c.survey_seconds)
                                .range(10..=86_400)
                                .suffix(" s"),
                        );
                        ui.end_row();
                        ui.label("Accuracy");
                        ui.add(
                            egui::DragValue::new(&mut c.survey_accuracy_m)
                                .range(0.01..=100.0)
                                .speed(0.01)
                                .suffix(" m"),
                        );
                        ui.end_row();
                    } else {
                        ui.label("Latitude");
                        ui.add(
                            egui::DragValue::new(&mut c.lat)
                                .range(-90.0..=90.0)
                                .speed(1e-7)
                                .max_decimals(9),
                        );
                        ui.end_row();
                        ui.label("Longitude");
                        ui.add(
                            egui::DragValue::new(&mut c.lon)
                                .range(-180.0..=180.0)
                                .speed(1e-7)
                                .max_decimals(9),
                        );
                        ui.end_row();
                        ui.label("Height above ellipsoid");
                        ui.add(
                            egui::DragValue::new(&mut c.height_m)
                                .speed(0.01)
                                .max_decimals(4)
                                .suffix(" m"),
                        );
                        ui.end_row();
                        ui.label("Accuracy");
                        ui.add(
                            egui::DragValue::new(&mut c.fixed_accuracy_m)
                                .range(0.001..=100.0)
                                .speed(0.01)
                                .suffix(" m"),
                        );
                        ui.end_row();
                    }
                });
        });

        let ready = !self.base_config.port.is_empty();
        ui.horizontal(|ui| {
            if running {
                if ui.button("Stop").clicked() {
                    self.base = None;
                }
            } else if ui.add_enabled(ready, theme::primary("Start")).clicked() {
                self.start_base(ui.ctx());
            }
            if !running && !ready {
                ui.label(theme::caption("Select the port of the receiver"));
            }
            let Some(b) = &self.base else { return };
            let s = b.status.lock().unwrap();
            let fresh = s.rtcm.last_rx.is_some_and(|t| t.elapsed() < STALE);
            let (state, color) = match (&s.rtcm.state, s.survey) {
                (State::Connecting, _) => ("Connecting".to_string(), theme::muted()),
                (State::Retrying(_) | State::Stopped(_), _) => ("Retrying".into(), theme::warning()),
                _ if fresh => ("Sending RTCM".into(), theme::engaged()),
                (_, Some(v)) if !v.valid => (
                    format!("Survey-in {} s, {:.2} m", v.seconds, v.accuracy_m),
                    theme::caution(),
                ),
                _ => ("Receiver connected, no RTCM".into(), theme::caution()),
            };
            theme::chip(ui, &state, color);
            let total: u32 = s.rtcm.messages.values().sum();
            ui.label(
                theme::data(format!("{} kB  {total} messages", s.rtcm.bytes / 1024))
                    .size(theme::TYPE_CAPTION)
                    .color(theme::muted()),
            );
        });

        let Some(b) = &self.base else { return };
        let s = b.status.lock().unwrap();
        if let State::Retrying(why) = &s.rtcm.state {
            ui.label(
                RichText::new(format!("⚠ {why}"))
                    .size(theme::TYPE_CAPTION)
                    .color(theme::warning()),
            );
        }
        if !s.rtcm.messages.is_empty() {
            let types: Vec<String> = s.rtcm.messages.iter().map(|(t, n)| format!("{t} ×{n}")).collect();
            ui.label(
                theme::data(types.join("   "))
                    .size(theme::TYPE_CAPTION)
                    .color(theme::muted()),
            );
        }
        let survey = s.survey.filter(|v| v.valid);
        drop(s);
        if let Some(v) = survey {
            let (lat, lon, h) = v.mean;
            let keep = ui
                .button("Keep as fixed position")
                .on_hover_text(format!("{lat:.9}, {lon:.9}, {h:.3} m. Used at the next start."));
            if keep.clicked() {
                let c = &mut self.base_config;
                (c.survey, c.lat, c.lon, c.height_m, c.fixed_accuracy_m) = (false, lat, lon, h, v.accuracy_m);
            }
        }
        ui.ctx().request_repaint_after(Duration::from_secs(1));
    }

    pub(super) fn ntrip_section(&mut self, ui: &mut egui::Ui) {
        ui.add_space(theme::SPACE_2);
        theme::title(ui, "RTK corrections (NTRIP)");
        ui.label(theme::caption(
            "RTCM3 from an NTRIP caster goes to the GPS of every connected vehicle.",
        ));
        ui.add_space(theme::SPACE_1);

        let running = self.ntrip.is_some();
        let c = &mut self.ntrip_config;
        ui.add_enabled_ui(!running, |ui| {
            egui::Grid::new("ntrip")
                .num_columns(4)
                .spacing([theme::SPACE_3, theme::SPACE_2])
                .show(ui, |ui| {
                    ui.label("Caster");
                    ui.add(
                        egui::TextEdit::singleline(&mut c.host)
                            .hint_text("host name")
                            .desired_width(220.0),
                    );
                    ui.label("Port");
                    ui.add(egui::DragValue::new(&mut c.port).range(1..=65535));
                    ui.end_row();

                    ui.label("Mountpoint");
                    ui.add(egui::TextEdit::singleline(&mut c.mountpoint).desired_width(220.0));
                    ui.end_row();

                    ui.label("User name");
                    ui.add(egui::TextEdit::singleline(&mut c.user).desired_width(220.0));
                    ui.label("Password");
                    ui.add(
                        egui::TextEdit::singleline(&mut c.password)
                            .password(true)
                            .desired_width(160.0),
                    );
                    ui.end_row();

                    ui.label("Message types");
                    ui.add(
                        egui::TextEdit::singleline(&mut c.whitelist)
                            .hint_text("all, or for example 1005, 1077, 1087")
                            .desired_width(220.0),
                    );
                    ui.end_row();

                    ui.label("");
                    ui.checkbox(&mut c.send_gga, "Send the vehicle position (GGA)")
                        .on_hover_text("Casters with virtual reference stations need the position of the vehicle");
                    ui.end_row();

                    ui.label("");
                    ui.checkbox(&mut c.tls, "Use TLS")
                        .on_hover_text("For casters that need an encrypted connection");
                    ui.end_row();
                });
        });

        let ready = !self.ntrip_config.host.trim().is_empty() && !self.ntrip_config.mountpoint.trim().is_empty();
        ui.horizontal(|ui| {
            if running {
                if ui.button("Disconnect").clicked() {
                    self.ntrip = None;
                }
            } else if ui.add_enabled(ready, theme::primary("Connect")).clicked() {
                self.start_ntrip(ui.ctx());
            }
            if !running && !ready {
                ui.label(theme::caption("Type the caster and the mountpoint"));
            }
            if let Some(n) = &self.ntrip {
                let s = n.status.lock().unwrap();
                let fresh = s.last_rx.is_some_and(|t| t.elapsed() < STALE);
                let (state, color) = match &s.state {
                    State::Connecting => ("Connecting", theme::muted()),
                    State::Connected if fresh => ("Receiving", theme::engaged()),
                    State::Connected => ("Connected, no data", theme::caution()),
                    State::Retrying(_) => ("Retrying", theme::warning()),
                    State::Stopped(_) => ("Stopped", theme::warning()),
                };
                theme::chip(ui, state, color);
                let total: u32 = s.messages.values().sum();
                ui.label(
                    theme::data(format!("{} kB  {total} messages", s.bytes / 1024))
                        .size(theme::TYPE_CAPTION)
                        .color(theme::muted()),
                );
            }
        });

        let Some(n) = &self.ntrip else { return };
        let s = n.status.lock().unwrap();
        if let State::Retrying(why) | State::Stopped(why) = &s.state {
            ui.label(
                RichText::new(format!("⚠ {why}"))
                    .size(theme::TYPE_CAPTION)
                    .color(theme::warning()),
            );
        }
        if !s.messages.is_empty() {
            let types: Vec<String> = s.messages.iter().map(|(t, n)| format!("{t} ×{n}")).collect();
            ui.label(
                theme::data(types.join("   "))
                    .size(theme::TYPE_CAPTION)
                    .color(theme::muted()),
            );
        }
        if s.dropped > 0 {
            ui.label(theme::caption(format!(
                "{} messages over 720 bytes were not sent. GPS_RTCM_DATA cannot carry them.",
                s.dropped
            )));
        }
    }
}
