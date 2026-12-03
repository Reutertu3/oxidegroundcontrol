use std::time::Duration;

use eframe::egui::{self, RichText};

use super::{App, theme};
use crate::manager::Command;
use crate::ntrip::{Ntrip, State};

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

    /// Top-bar annunciator while the NTRIP client runs.
    pub(super) fn rtk_chip(&self, ui: &mut egui::Ui) {
        let Some(n) = &self.ntrip else { return };
        let s = n.status.lock().unwrap();
        let fresh = s.last_rx.is_some_and(|t| t.elapsed() < STALE);
        let (text, color) = match &s.state {
            State::Connected if fresh => ("RTCM", theme::engaged()),
            State::Stopped(_) => ("RTCM FAILED", theme::warning()),
            _ => ("RTCM LOST", theme::caution()),
        };
        theme::chip(ui, text, color);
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
