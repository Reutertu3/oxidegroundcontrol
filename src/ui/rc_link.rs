//! The RC link: its readout in the top bar and its window, from RC_CHANNELS and SYS_STATUS.

use std::time::{Duration, Instant};

use eframe::egui::{self, Align2, RichText};

use super::radio::{Line, graph, ribbon, window_color};
use super::{App, theme};
use crate::manager::VehicleCtx;
use crate::params::ParamStore;
use crate::radio::{Band, Scale};

/// RC_OPTIONS bit USE_CRSF_LQ_AS_RSSI: CRSF link quality in place of RSSI.
const CRSF_LQ: i64 = 1 << 11;
/// RSSI_TYPE: the RSSI comes from the receiver protocol.
const RSSI_RECEIVER: i64 = 3;

/// What RC_CHANNELS.rssi measures, from RSSI_TYPE and RC_OPTIONS: its name and its band.
fn measure(params: &ParamStore) -> (&'static str, Band) {
    let p = |n: &str| params.params.get(n).map(|p| p.value as i64);
    if p("RSSI_TYPE") == Some(RSSI_RECEIVER) && p("RC_OPTIONS").is_some_and(|o| o & CRSF_LQ != 0) {
        ("Link quality", Scale::Elrs.signal_band())
    } else {
        ("RSSI", Scale::Percent.signal_band())
    }
}

/// The source of the RSSI in words, from RSSI_TYPE.
fn source(params: &ParamStore) -> &'static str {
    match params.params.get("RSSI_TYPE").map(|p| p.value as i64) {
        None => "—",
        Some(0) => "None (RSSI_TYPE 0)",
        Some(1) => "Analog pin (RSSI_TYPE 1)",
        Some(2) => "RC channel (RSSI_TYPE 2)",
        Some(3) => "Receiver protocol (RSSI_TYPE 3)",
        Some(4) => "PWM pin (RSSI_TYPE 4)",
        Some(5) => "Telemetry radio (RSSI_TYPE 5)",
        Some(_) => "Unknown RSSI_TYPE",
    }
}

/// The top-bar value: the failsafe first, then the signal in the colour of its band.
fn readout(receiver: Option<bool>, signal: Option<f32>, band: Band) -> RichText {
    match (receiver, signal) {
        (Some(false), _) => theme::data("Failsafe").color(theme::warning()),
        (_, Some(v)) => theme::data(format!("{v:.0} %")).color(window_color(band.quality(v))),
        (Some(true), None) => theme::data("OK"),
        (None, None) => theme::data("—").color(theme::muted()),
    }
}

impl App {
    pub(super) fn bar_rc(&mut self, ui: &mut egui::Ui, vc: &VehicleCtx) {
        let v = &vc.vehicle;
        let now = Instant::now();
        let receiver = v.rc_receiver();
        let signal = v.rc_signal(now);
        if v.target.is_none() || (receiver.is_none() && signal.is_none()) {
            return;
        }
        let (_, band) = measure(&vc.params);
        ui.separator();
        ui.spacing_mut().item_spacing.x = theme::SPACE_4;
        let clicked = theme::clickable_readouts(ui, self.show_rc, "Show the RC link", |ui| {
            theme::readout(ui, "RC link", readout(receiver, signal, band));
        });
        if clicked {
            self.show_rc = !self.show_rc;
        }
        ui.spacing_mut().item_spacing.x = theme::SPACE_2;
    }

    /// The RC link in a window, from a click on its readout in the top bar.
    pub(super) fn rc_window(&mut self, ctx: &egui::Context, vc: &VehicleCtx) {
        let mut open = self.show_rc;
        egui::Window::new("RC link")
            .open(&mut open)
            // Above the Messages and Video panels of the Fly view.
            .order(egui::Order::Foreground)
            .anchor(Align2::CENTER_TOP, [0.0, theme::content_top(ctx) + theme::SPACE_6])
            .resizable(false)
            .collapsible(false)
            .frame(theme::panel().fill(theme::surface().to_opaque()))
            .show(ctx, |ui| {
                ui.set_width(theme::RADIO_WIDTH);
                rc_link(ui, vc);
            });
        self.show_rc = open;
        ctx.request_repaint_after(Duration::from_secs(1));
    }
}

fn rc_link(ui: &mut egui::Ui, vc: &VehicleCtx) {
    let v = &vc.vehicle;
    let now = Instant::now();
    let (name, band) = measure(&vc.params);
    let signal = v.rc_signal(now);
    let receiver = match v.rc_receiver() {
        Some(true) => theme::data("Healthy").color(window_color(crate::radio::Quality::Good)),
        Some(false) => theme::data("Failsafe").color(theme::warning()),
        None => theme::data("No RC input yet").color(theme::muted()),
    };
    egui::Grid::new("rc_link")
        .num_columns(3)
        .spacing([theme::SPACE_4, theme::SPACE_1])
        .min_col_width(100.0)
        .show(ui, |ui| {
            let cell = |ui: &mut egui::Ui, caption: &str, value: RichText, help: &str| {
                ui.add(egui::Label::new(theme::caption(caption)).selectable(false))
                    .on_hover_text(help);
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| ui.label(value));
            };
            cell(
                ui,
                "Receiver",
                receiver,
                "The RC receiver state from SYS_STATUS. Failsafe: the autopilot gets no valid RC input.",
            );
            ui.end_row();
            let value = match signal {
                Some(s) => theme::data(format!("{s:.0} %")).color(window_color(band.quality(s))),
                None => theme::data("—").color(theme::muted()),
            };
            cell(ui, name, value, "RC_CHANNELS.rssi, scaled to percent.");
            ribbon(ui, band, signal);
            ui.end_row();
            cell(
                ui,
                "Channels",
                theme::data(if v.rc.is_empty() {
                    "—".into()
                } else {
                    v.rc.len().to_string()
                }),
                "The number of RC channels that the autopilot receives.",
            );
            ui.end_row();
            let rate = v.rc_rate.as_ref();
            cell(
                ui,
                "Packet rate",
                theme::data(rate.map_or("—".into(), |r| format!("{} {} Hz", r.protocol, r.link_hz))),
                "The RC packet rate of the CRSF link (ExpressLRS, Crossfire). ArduPilot reports it after a change of \
                 the RF mode, if bit 9 (SUPPRESS_CRSF_MESSAGE) of RC_OPTIONS is off.",
            );
            ui.end_row();
            cell(
                ui,
                "Telemetry rate",
                theme::data(rate.map_or("—".into(), |r| format!("{} Hz", r.telemetry_hz))),
                "The telemetry packets from the receiver to the transmitter each second.",
            );
            ui.end_row();
            cell(
                ui,
                "Source",
                theme::data(source(&vc.params)),
                "Where the autopilot gets the RSSI from.",
            );
            ui.end_row();
        });
    if v.rc_rssi.is_none() {
        ui.add_space(theme::SPACE_1);
        ui.label(theme::caption(
            "The autopilot sends no RSSI. For CRSF and ExpressLRS, set RSSI_TYPE to 3. Set bit 11 of RC_OPTIONS to \
             get the link quality in place of the RSSI.",
        ));
    }
    ui.add_space(theme::SPACE_4);
    let points = v.rc_log.iter().copied().collect();
    graph(
        ui,
        now,
        theme::RADIO_GRAPH_HEIGHT / 3.0,
        "%",
        &[Line::new(name, theme::text(), points)],
        true,
        "No RC signal values yet.",
    );
    ui.add_space(theme::SPACE_1);
    ui.label(theme::caption("Last 5 min, one sample each second."));
}
