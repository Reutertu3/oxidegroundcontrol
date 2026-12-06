use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use eframe::egui::{self, Align2, RichText};

use super::{App, map, theme};
use crate::comms;
use crate::manager::Command;
use crate::ntrip::{self, Ntrip, State};
use crate::rtk_base::Base;
use crate::vehicle::{GpsSample, Satellite, Vehicle};
use mavlink::dialects::ardupilotmega::GpsFixType;

/// The source table of a caster: `None` while the request runs.
pub(super) type MountList = Arc<Mutex<Option<Result<Vec<ntrip::Mount>, String>>>>;

const BAUDS: [u32; 5] = [9600, 38_400, 115_200, 230_400, 460_800];

/// Corrections older than this are stale for an RTK fix.
const STALE: Duration = Duration::from_secs(5);

/// With correction data for this time and no RTK fix, something keeps the receiver from RTK.
const RTK_WAIT: Duration = Duration::from_secs(180);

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

    /// The first correction data of NTRIP or the base station, while fresh data arrives.
    fn rtcm_since(&self) -> Option<Instant> {
        let ntrip = self.ntrip.as_ref().map(|n| n.status.lock().unwrap());
        let base = self.base.as_ref().map(|b| b.status.lock().unwrap());
        [ntrip.as_deref(), base.as_ref().map(|b| &b.rtcm)]
            .into_iter()
            .flatten()
            .filter(|s| s.last_rx.is_some_and(|t| t.elapsed() < STALE))
            .filter_map(|s| s.first_rx)
            .min()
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
                theme::data(format!(
                    "{}/s  {}  {total} messages",
                    super::links::human_bytes(s.rtcm.rate(Instant::now()) as u64),
                    super::links::human_bytes(s.rtcm.bytes)
                ))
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
        message_counts(ui, &s.rtcm.messages);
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

    /// The positions of the running NTRIP client for the map.
    pub(super) fn rtk_points(&self) -> Vec<map::MapPoint> {
        let Some(n) = &self.ntrip else { return Vec::new() };
        let s = n.status.lock().unwrap();
        let mut points = Vec::new();
        let mount = self.mounts.as_ref().and_then(|m| {
            let list = m.lock().unwrap();
            let name = self.ntrip_config.mountpoint.trim();
            list.as_ref()?.as_ref().ok()?.iter().find(|m| m.name == name)?.at
        });
        if let Some(at) = mount {
            points.push(map::MapPoint {
                at,
                symbol: "C",
                name: format!("Mountpoint {} (source table)", self.ntrip_config.mountpoint.trim()),
            });
        }
        if let Some(at) = s.physical {
            points.push(map::MapPoint {
                at,
                symbol: "P",
                name: "Physical reference station".into(),
            });
        }
        if let Some(at) = s.station {
            let name = match s.physical {
                Some(_) => "Virtual reference station",
                None => "Reference station",
            };
            points.push(map::MapPoint {
                at,
                symbol: "R",
                name: name.into(),
            });
        }
        if let Some(at) = n.position().filter(|_| self.ntrip_config.send_gga) {
            points.push(map::MapPoint {
                at,
                symbol: "G",
                name: "GGA position".into(),
            });
        }
        // A virtual reference station is at the GGA position: one symbol with both names, not two on top.
        let mut merged: Vec<map::MapPoint> = Vec::new();
        for p in points {
            match merged.iter_mut().find(|m| crate::rtcm::distance_m(m.at, p.at) < 50.0) {
                Some(m) => m.name = format!("{} + {}", m.name, p.name),
                None => merged.push(p),
            }
        }
        merged
    }

    /// Saved casters: a selection fills in the form, and Save keeps the form under a name.
    fn ntrip_profiles_row(&mut self, ui: &mut egui::Ui) {
        let current = self.ntrip_profiles.iter().position(|p| p.config == self.ntrip_config);
        ui.horizontal(|ui| {
            ui.label("Saved casters");
            let shown = match current {
                Some(i) => self.ntrip_profiles[i].name.as_str(),
                None if self.ntrip_profiles.is_empty() => "None saved",
                None => "Not saved",
            };
            egui::ComboBox::from_id_salt("ntrip_profiles")
                .selected_text(shown)
                .width(180.0)
                .show_ui(ui, |ui| {
                    for p in &self.ntrip_profiles {
                        if ui.selectable_label(p.config == self.ntrip_config, &p.name).clicked() {
                            self.ntrip_config = p.config.clone();
                            self.ntrip_profile_name = p.name.clone();
                            self.mounts = None;
                        }
                    }
                });
            ui.add(
                egui::TextEdit::singleline(&mut self.ntrip_profile_name)
                    .hint_text("name")
                    .desired_width(140.0),
            );
            let name = self.ntrip_profile_name.trim();
            let exists = self.ntrip_profiles.iter().any(|p| p.name == name);
            let save = ui
                .add_enabled(
                    !name.is_empty() && !self.ntrip_config.host.trim().is_empty(),
                    egui::Button::new(if exists { "Replace" } else { "Save" }),
                )
                .on_hover_text("Saves the caster, the mountpoint and the user name and password under this name");
            if save.clicked() {
                ntrip::save_profile(&mut self.ntrip_profiles, name, &self.ntrip_config);
            }
            if ui.add_enabled(exists, egui::Button::new("Delete")).clicked() {
                let name = name.to_string();
                self.ntrip_profiles.retain(|p| p.name != name);
            }
        });
    }

    pub(super) fn ntrip_section(&mut self, ui: &mut egui::Ui, v: &Vehicle) {
        ui.label(theme::caption(
            "RTCM3 from an NTRIP caster goes to the GPS of every connected vehicle.",
        ));
        ui.add_space(theme::SPACE_1);

        let running = self.ntrip.is_some();
        ui.add_enabled_ui(!running, |ui| self.ntrip_profiles_row(ui));
        ui.add_space(theme::SPACE_2);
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
                    let can_list =
                        !c.host.trim().is_empty() && self.mounts.as_ref().is_none_or(|m| m.lock().unwrap().is_some());
                    if ui
                        .add_enabled(can_list, egui::Button::new("List mountpoints"))
                        .on_hover_text("Ask the caster which mountpoints it has")
                        .clicked()
                    {
                        let result = Arc::new(Mutex::new(None));
                        let (r, config, ctx) = (result.clone(), c.clone(), ui.ctx().clone());
                        std::thread::spawn(move || {
                            *r.lock().unwrap() = Some(ntrip::fetch_mounts(&config));
                            ctx.request_repaint_after(crate::FRAME);
                        });
                        self.mounts = Some(result);
                    }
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
                    ui.menu_button("Choose…", |ui| rtcm_type_menu(ui, c, &self.ntrip_seen))
                        .response
                        .on_hover_text("Select the RTCM message types that go to the GPS of the vehicle");
                    ui.end_row();

                    ui.label("");
                    ui.checkbox(&mut c.send_gga, "Send the vehicle position (GGA)")
                        .on_hover_text("Casters with virtual reference stations need the position of the vehicle");
                    ui.end_row();

                    ui.label("");
                    ui.checkbox(&mut c.tls, "Use TLS")
                        .on_hover_text("For casters that need an encrypted connection");
                    ui.end_row();

                    ui.label("Fallback position");
                    ui.horizontal(|ui| {
                        let mut on = c.fallback.is_some();
                        if ui
                            .checkbox(&mut on, "")
                            .on_hover_text(
                                "Sent as GGA while no vehicle has a GPS position, for example indoors. The corrections \
                                 are good for some kilometres around it.",
                            )
                            .changed()
                        {
                            // 0,0 would be a position outside of every caster.
                            c.fallback = on.then(|| self.map.centre()).flatten();
                        }
                        if let Some((lat, lon)) = &mut c.fallback {
                            ui.add(
                                egui::DragValue::new(lat)
                                    .range(-90.0..=90.0)
                                    .speed(0.001)
                                    .fixed_decimals(5),
                            );
                            ui.add(
                                egui::DragValue::new(lon)
                                    .range(-180.0..=180.0)
                                    .speed(0.001)
                                    .fixed_decimals(5),
                            );
                            if let Some(centre) = self.map.centre()
                                && ui.button("Map centre").clicked()
                            {
                                c.fallback = Some(centre);
                            }
                        }
                    });
                    ui.end_row();
                });
        });

        if let Some(m) = self.mounts.clone() {
            ui.add_space(theme::SPACE_2);
            match &*m.lock().unwrap() {
                None => {
                    ui.horizontal(|ui| {
                        ui.spinner();
                        ui.label(theme::caption("Asking the caster for its mountpoints"));
                    });
                }
                Some(Err(why)) => {
                    ui.label(
                        RichText::new(format!("⚠ {why}"))
                            .size(theme::TYPE_CAPTION)
                            .color(theme::warning()),
                    );
                }
                Some(Ok(list)) if list.is_empty() => {
                    ui.label(theme::caption("The caster lists no mountpoints."));
                }
                Some(Ok(list)) => {
                    ui.label(theme::caption("Select a mountpoint:"));
                    egui::Grid::new("mounts")
                        .num_columns(2)
                        .spacing([theme::SPACE_3, theme::SPACE_1])
                        .show(ui, |ui| {
                            for mount in list {
                                let selected = self.ntrip_config.mountpoint.trim() == mount.name;
                                let pick = ui.add_enabled(
                                    !running,
                                    egui::Button::selectable(selected, theme::data(&mount.name)),
                                );
                                if pick.clicked() {
                                    self.ntrip_config.mountpoint = mount.name.clone();
                                    self.ntrip_config.send_gga |= mount.nmea;
                                }
                                ui.label(theme::caption(mount.description()));
                                ui.end_row();
                            }
                        });
                }
            }
            ui.add_space(theme::SPACE_2);
        }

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
                    theme::data(format!(
                        "{}/s  {}  {total} messages",
                        super::links::human_bytes(s.rate(Instant::now()) as u64),
                        super::links::human_bytes(s.bytes)
                    ))
                    .size(theme::TYPE_CAPTION)
                    .color(theme::muted()),
                );
            }
        });

        if let Some(note) = self.rtcm_since().and_then(|since| rtcm_note(v, since, Instant::now())) {
            ui.label(RichText::new(note).size(theme::TYPE_CAPTION).color(theme::caution()));
        }
        let Some(n) = &self.ntrip else { return };
        let s = n.status.lock().unwrap();
        self.ntrip_seen.extend(s.messages.keys());
        let fresh = s.last_rx.is_some_and(|t| t.elapsed() < STALE);
        if !fresh && matches!(s.state, State::Connected | State::Retrying(_)) {
            let hint = match (self.ntrip_config.send_gga, n.position().is_some()) {
                (true, false) => Some(
                    "Waiting for a position. Mountpoints of virtual reference stations send corrections only for a \
                     position (GGA): connect a vehicle with a GPS fix, or set a fallback position.",
                ),
                (false, _) => Some(
                    "No data. Mountpoints of virtual reference stations need the position: turn on \"Send the \
                     vehicle position (GGA)\".",
                ),
                (true, true) => None,
            };
            if let Some(hint) = hint {
                ui.label(RichText::new(hint).size(theme::TYPE_CAPTION).color(theme::caution()));
            }
        }
        if let State::Retrying(why) | State::Stopped(why) = &s.state {
            ui.label(
                RichText::new(format!("⚠ {why}"))
                    .size(theme::TYPE_CAPTION)
                    .color(theme::warning()),
            );
        }
        message_counts(ui, &s.messages);
        if s.dropped > 0 {
            ui.label(theme::caption(format!(
                "{} messages over 720 bytes were not sent. GPS_RTCM_DATA cannot carry them.",
                s.dropped
            )));
        }
        let gga = n.position();
        let away = |at: (f64, f64)| match gga {
            Some(g) => format!(
                ", {} from the GGA position",
                super::units::long_distance(crate::rtcm::distance_m(g, at) as f32)
            ),
            None => String::new(),
        };
        let mut stations = Vec::new();
        if let Some(at) = s.station {
            let kind = if s.physical.is_some() {
                "Virtual reference station"
            } else {
                "Reference station"
            };
            stations.push(format!("{kind} {:.5}, {:.5}{}", at.0, at.1, away(at)));
        }
        if let Some(at) = s.physical {
            stations.push(format!("Physical station {:.5}, {:.5}{}", at.0, at.1, away(at)));
        }
        for line in stations {
            ui.label(theme::data(line).size(theme::TYPE_CAPTION));
        }
        let sky = s.satellites();
        drop(s);
        if !sky.is_empty() {
            ui.add_space(theme::SPACE_4);
            theme::section(ui, &format!("Satellites of the reference station: {}", sky.len()));
            sky_bars(
                ui,
                &sky,
                "From the observations of the caster. For a virtual reference station, the caster computes them from its \
                 network.",
            );
        }
    }

    /// The GPS of the vehicle in a window, from a click on the GPS readout of the top bar.
    pub(super) fn gps_window(&mut self, ctx: &egui::Context, v: &Vehicle) {
        let mut open = self.show_gps;
        egui::Window::new("Vehicle GPS")
            .open(&mut open)
            // Above the Messages and Video panels of the Fly view.
            .order(egui::Order::Foreground)
            .anchor(Align2::CENTER_TOP, [0.0, theme::content_top(ctx) + theme::SPACE_6])
            .resizable(false)
            .collapsible(false)
            .frame(theme::panel().fill(theme::surface().to_opaque()))
            .show(ctx, |ui| {
                ui.set_width(theme::GPS_WIDTH);
                vehicle_gps(ui, v, self.rtcm_since(), true);
            });
        self.show_gps = open;
        ctx.request_repaint_after(Duration::from_secs(1));
    }

    pub(super) fn gps_section(&mut self, ui: &mut egui::Ui, v: &Vehicle) {
        theme::title(ui, "Vehicle GPS");
        vehicle_gps(ui, v, self.rtcm_since(), false);

        ui.add_space(theme::SPACE_6);
        theme::title(ui, "RTK base station receiver");
        let Some(b) = &self.base else {
            ui.label(theme::caption("Start the base station to see its satellites."));
            return;
        };
        let sky = b.status.lock().unwrap().sky.clone();
        if sky.is_empty() {
            ui.label(theme::caption("No satellite data from the receiver yet (UBX-NAV-SAT)."));
        } else {
            let used = sky.iter().filter(|s| s.used).count();
            ui.label(theme::data(format!("{} satellites, {used} used", sky.len())));
            ui.add_space(theme::SPACE_2);
            sky_bars(ui, &sky, USED_NOTE);
        }
        ui.ctx().request_repaint_after(Duration::from_secs(1));
    }
}

/// All GPS values of GPS_RAW_INT, the receivers and a graph of the fix. ArduPilot and PX4 send no signal levels of
/// the satellites. `rtcm`: the start of the correction data that arrives. `fit`: the graph gets lower on a low screen,
/// so that the window stays below the top bar.
fn vehicle_gps(ui: &mut egui::Ui, v: &Vehicle, rtcm: Option<Instant>, fit: bool) {
    if !v.connected() {
        ui.label(theme::caption("Connect a vehicle to see its GPS."));
        return;
    }
    for (n, g) in &v.gnss {
        let caption = if v.gnss.len() > 1 {
            format!("Receiver {n}")
        } else {
            "Receiver".into()
        };
        let hardware = g
            .hardware
            .as_ref()
            .map(|hw| g.generation().map_or(hw.clone(), |family| format!("{family} ({hw})")));
        let text = [g.driver.clone(), g.module.clone(), hardware, g.firmware.clone()]
            .into_iter()
            .flatten()
            .collect::<Vec<_>>()
            .join("  ·  ");
        ui.horizontal_wrapped(|ui| {
            ui.label(theme::caption(caption));
            ui.label(theme::data(text));
        });
    }
    if !v.gnss.is_empty() {
        ui.add_space(theme::SPACE_2);
    }
    // SBAS corrections give a DGPS fix too, and MAVLink does not tell the source.
    const DGPS: &str = "DGPS (SBAS or RTCM)";
    let fix = match v.gps_fix {
        GpsFixType::GPS_FIX_TYPE_DGPS => DGPS.to_string(),
        _ => v.gps_name().to_string(),
    };
    let values = [
        ("Fix", Some(fix)),
        ("Satellites", Some(v.satellites.to_string())),
        ("HDOP", v.hdop.map(|d| format!("{d:.2}"))),
        ("VDOP", v.vdop.map(|d| format!("{d:.2}"))),
        ("Horizontal accuracy", v.gps_accuracy.map(|(h, _)| format!("±{h:.2} m"))),
        ("Vertical accuracy", v.gps_accuracy.map(|(_, z)| format!("±{z:.2} m"))),
        ("Speed accuracy", v.gps_speed_accuracy.map(|a| format!("±{a:.2} m/s"))),
        ("Heading accuracy", v.gps_heading_accuracy.map(|a| format!("±{a:.1}°"))),
        ("GPS heading", v.gps_yaw.map(|y| format!("{y:.1}°"))),
    ];
    // Two pairs of columns: the window must also fit with the graph on a low screen. The first value column has the
    // width of the longest fix, so that the second pair does not move when the fix changes.
    let value_width = egui::WidgetText::from(theme::data(DGPS))
        .into_galley(
            ui,
            Some(egui::TextWrapMode::Extend),
            f32::INFINITY,
            egui::TextStyle::Body,
        )
        .size()
        .x;
    egui::Grid::new("vehicle_gps")
        .num_columns(4)
        .spacing([theme::SPACE_4, theme::SPACE_2])
        .show(ui, |ui| {
            for row in values.chunks(2) {
                for (column, (label, value)) in row.iter().enumerate() {
                    ui.label(theme::caption(*label));
                    ui.scope(|ui| {
                        if column == 0 {
                            ui.set_min_width(value_width);
                        }
                        match value {
                            Some(value) => ui.label(theme::data(value)),
                            None => ui.label(theme::caption("Not sent")),
                        }
                    });
                }
                ui.end_row();
            }
        });
    if let Some(note) = rtcm.and_then(|since| rtcm_note(v, since, Instant::now())) {
        ui.add_space(theme::SPACE_2);
        ui.label(RichText::new(note).size(theme::TYPE_CAPTION).color(theme::caution()));
    }
    if v.gnss.is_empty() && v.firmware == crate::vehicle::Firmware::ArduPilot {
        ui.add_space(theme::SPACE_2);
        ui.label(theme::caption(
            "ArduPilot names the GPS receiver only when it finds it at boot. Restart the vehicle while Oxide is \
             connected to see the receiver, its hardware and its firmware.",
        ));
    }
    ui.add_space(theme::SPACE_2);
    // Below the graph: its legend and the bottom of the window.
    let height = if fit {
        let below = ui.spacing().interact_size.y + theme::SPACE_6 * 2.0;
        (ui.ctx().content_rect().bottom() - ui.cursor().top() - below)
            .clamp(theme::GPS_GRAPH_MIN, theme::GPS_GRAPH_HEIGHT)
    } else {
        theme::GPS_GRAPH_HEIGHT
    };
    gps_graph(ui, &v.gps_log, height);
}

/// Why the vehicle has no RTK fix although correction data arrives since `since`. None: no reason to tell.
fn rtcm_note(v: &Vehicle, since: Instant, now: Instant) -> Option<String> {
    if v.rtk_receiver() == Some(false) {
        let name = v.gnss.values().find_map(|g| g.name());
        return Some(format!(
            "The receiver{} cannot use RTCM corrections for RTK. A DGPS fix comes from SBAS satellites.",
            name.map_or(String::new(), |n| format!(" ({n})"))
        ));
    }
    let rtk = |fix| {
        matches!(
            fix,
            GpsFixType::GPS_FIX_TYPE_RTK_FLOAT | GpsFixType::GPS_FIX_TYPE_RTK_FIXED
        )
    };
    // The wait starts when there are corrections and GPS data.
    let since = v.gps_log.front().map_or(now, |s| s.at.max(since));
    if rtk(v.gps_fix) || v.gps_log.iter().any(|s| s.at >= since && rtk(s.fix)) || now.duration_since(since) < RTK_WAIT {
        return None;
    }
    Some(format!(
        "No RTK fix after {} min of correction data. Possible causes: a receiver without RTK, RTCM types that the \
         receiver does not use, a reference station too far away, or GPS_INJECT_TO.",
        now.duration_since(since).as_secs() / 60
    ))
}

/// The fix types on the graph, from the bottom. Static and PPP show as DGPS.
const FIX_LEVELS: [&str; 6] = ["No fix", "2D", "3D", "DGPS", "RTK float", "RTK fixed"];

fn fix_level(fix: GpsFixType) -> usize {
    use GpsFixType::*;
    match fix {
        GPS_FIX_TYPE_NO_GPS | GPS_FIX_TYPE_NO_FIX => 0,
        GPS_FIX_TYPE_2D_FIX => 1,
        GPS_FIX_TYPE_3D_FIX => 2,
        GPS_FIX_TYPE_DGPS | GPS_FIX_TYPE_STATIC | GPS_FIX_TYPE_PPP => 3,
        GPS_FIX_TYPE_RTK_FLOAT => 4,
        GPS_FIX_TYPE_RTK_FIXED => 5,
    }
}

/// The fix type (steps) and the satellite count since the first sample, up to 2 h.
fn gps_graph(ui: &mut egui::Ui, log: &std::collections::VecDeque<GpsSample>, height: f32) {
    let size = egui::vec2(ui.available_width(), height);
    let (rect, _) = ui.allocate_exact_size(size, egui::Sense::hover());
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, theme::RADIUS_CONTROL, ui.visuals().extreme_bg_color);
    let font = egui::FontId::monospace(theme::TYPE_CAPTION);
    let (Some(first), Some(last)) = (log.front(), log.back()) else {
        painter.text(
            rect.center(),
            Align2::CENTER_CENTER,
            "No GPS data yet.",
            egui::FontId::proportional(theme::TYPE_CAPTION),
            theme::muted(),
        );
        return;
    };
    let width = |text: &str| {
        painter
            .layout_no_wrap(text.into(), font.clone(), theme::muted())
            .size()
            .x
    };
    let plot = egui::Rect::from_min_max(
        rect.min + egui::vec2(width("RTK fixed") + theme::SPACE_2, theme::SPACE_4),
        rect.max - egui::vec2(width("50") + theme::SPACE_2, theme::SPACE_6),
    );
    let span = last.at.duration_since(first.at).as_secs_f32().max(60.0);
    let x = |at: Instant| plot.right() - last.at.duration_since(at).as_secs_f32() / span * plot.width();
    let top = (FIX_LEVELS.len() - 1) as f32;
    let y_fix = |level: usize| plot.bottom() - level as f32 / top * plot.height();
    // The satellites have their own scale on the right: 5 (or 10 over 25 satellites) for each level.
    let peak = log.iter().map(|s| s.satellites).max().unwrap_or(0);
    let step: u8 = if usize::from(peak) > 5 * (FIX_LEVELS.len() - 1) {
        10
    } else {
        5
    };
    let full = f32::from(step) * top;
    for (level, name) in FIX_LEVELS.iter().enumerate() {
        let y = y_fix(level);
        painter.hline(plot.x_range(), y, egui::Stroke::new(1.0, theme::hairline()));
        painter.text(
            egui::pos2(rect.left() + theme::SPACE_1, y),
            Align2::LEFT_CENTER,
            *name,
            font.clone(),
            theme::muted(),
        );
        painter.text(
            egui::pos2(rect.right() - theme::SPACE_1, y),
            Align2::RIGHT_CENTER,
            (level * usize::from(step)).to_string(),
            font.clone(),
            theme::command(),
        );
    }
    let y_sats = |n: u8| plot.bottom() - (f32::from(n) / full).min(1.0) * plot.height();
    let sats: Vec<egui::Pos2> = log.iter().map(|s| egui::pos2(x(s.at), y_sats(s.satellites))).collect();
    painter.add(egui::Shape::line(sats, egui::Stroke::new(1.5, theme::command())));
    let mut steps: Vec<egui::Pos2> = Vec::with_capacity(log.len() * 2);
    for s in log {
        let (px, py) = (x(s.at), y_fix(fix_level(s.fix)));
        if let Some(prev) = steps.last().copied() {
            steps.push(egui::pos2(px, prev.y));
        }
        steps.push(egui::pos2(px, py));
    }
    painter.add(egui::Shape::line(steps, egui::Stroke::new(2.0, theme::text())));

    painter.text(
        rect.center_bottom() - egui::vec2(0.0, theme::SPACE_1),
        Align2::CENTER_BOTTOM,
        format!("last {:.0} min", span / 60.0),
        font,
        theme::muted(),
    );
    ui.horizontal(|ui| {
        ui.label(egui::RichText::new("━ Fix").color(theme::text()));
        ui.label(egui::RichText::new("━ Satellites").color(theme::command()));
    });
}

/// Signal levels above this are good for RTK, below the lower one they are weak.
const SNR_GOOD: u8 = 35;
const SNR_WEAK: u8 = 25;
const SNR_SCALE: f32 = 55.0;
const BAR_WIDTH: f32 = 22.0;
const BARS_HEIGHT: f32 = 140.0;

const USED_NOTE: &str = "Filled bars: used for the position. Outlined bars: in view, not used.";

/// One bar per satellite, like Mission Planner. Filled: used for the position. Outline: in view only. `note` tells
/// what the bars show.
fn sky_bars(ui: &mut egui::Ui, sky: &[Satellite], note: &str) {
    let mut sky = sky.to_vec();
    sky.sort_by_key(|s| (s.system, s.id));
    let label_h = 2.0 * theme::TYPE_CAPTION + theme::SPACE_1;
    let per_row = ((ui.available_width() / (BAR_WIDTH + theme::SPACE_1)) as usize).max(1);
    for row in sky.chunks(per_row) {
        let width = row.len() as f32 * (BAR_WIDTH + theme::SPACE_1);
        let (rect, _) = ui.allocate_exact_size(egui::vec2(width, BARS_HEIGHT + label_h), egui::Sense::hover());
        let painter = ui.painter_at(rect);
        let base = rect.top() + BARS_HEIGHT;
        let font = egui::FontId::monospace(theme::TYPE_CAPTION);
        for (i, s) in row.iter().enumerate() {
            let x = rect.left() + i as f32 * (BAR_WIDTH + theme::SPACE_1);
            let color = match s.snr {
                n if n >= SNR_GOOD => theme::engaged(),
                n if n >= SNR_WEAK => theme::caution(),
                _ => theme::warning(),
            };
            let h = (s.snr as f32 / SNR_SCALE).min(1.0) * (BARS_HEIGHT - theme::TYPE_CAPTION - theme::SPACE_1);
            let bar = egui::Rect::from_min_max(egui::pos2(x, base - h), egui::pos2(x + BAR_WIDTH, base));
            if s.used {
                painter.rect_filled(bar, theme::RADIUS_CONTROL, color);
            } else {
                painter.rect_stroke(
                    bar,
                    theme::RADIUS_CONTROL,
                    egui::Stroke::new(1.5, color),
                    egui::StrokeKind::Inside,
                );
            }
            let centre = x + BAR_WIDTH / 2.0;
            painter.text(
                egui::pos2(centre, bar.top() - 2.0),
                Align2::CENTER_BOTTOM,
                s.snr.to_string(),
                font.clone(),
                theme::text(),
            );
            painter.text(
                egui::pos2(centre, base + theme::SPACE_1),
                Align2::CENTER_TOP,
                s.system,
                font.clone(),
                theme::muted(),
            );
            painter.text(
                egui::pos2(centre, base + theme::SPACE_1 + theme::TYPE_CAPTION),
                Align2::CENTER_TOP,
                s.id.to_string(),
                font.clone(),
                theme::muted(),
            );
        }
        painter.hline(rect.x_range(), base, egui::Stroke::new(1.0, theme::hairline()));
    }
    ui.label(theme::caption(format!(
        "Signal in dB-Hz. {note} Good for RTK: {SNR_GOOD} and more."
    )));
}

/// The count of each RTCM type. A hover tells what the type carries.
fn message_counts(ui: &mut egui::Ui, messages: &std::collections::BTreeMap<u16, u32>) {
    ui.horizontal_wrapped(|ui| {
        ui.spacing_mut().item_spacing.x = theme::SPACE_3;
        for (kind, n) in messages {
            let (text, used) = ntrip::describe(*kind);
            let used = if used {
                "The GPS uses it for RTK."
            } else {
                "The GPS does not use it for RTK."
            };
            ui.label(
                theme::data(format!("{kind} ×{n}"))
                    .size(theme::TYPE_CAPTION)
                    .color(theme::muted()),
            )
            .on_hover_text(format!("{text}. {used}"));
        }
    });
}

/// A checkbox for each RTCM type, with what it carries. No type selected forwards all types.
fn rtcm_type_menu(ui: &mut egui::Ui, config: &mut ntrip::Config, seen: &std::collections::BTreeSet<u16>) {
    let mut selected: std::collections::BTreeSet<u16> = config.allowed().into_iter().collect();
    let before = selected.clone();
    let mut list: std::collections::BTreeSet<u16> = ntrip::COMMON_TYPES.into_iter().collect();
    list.extend(seen);
    list.extend(&selected);
    ui.set_min_width(460.0);
    ui.label(theme::caption(
        "The selected types go to the GPS of the vehicle. With no type selected, all types go. Grey: the GPS does \
         not use the type for RTK.",
    ));
    ui.horizontal(|ui| {
        if ui.button("All").clicked() {
            selected.clear();
        }
        if ui
            .button("Recommended")
            .on_hover_text("Only the types that the GPS uses for RTK. Less data on the telemetry link.")
            .clicked()
        {
            selected = list.iter().copied().filter(|t| ntrip::describe(*t).1).collect();
        }
    });
    ui.separator();
    egui::ScrollArea::vertical().max_height(360.0).show(ui, |ui| {
        for kind in &list {
            let (text, used) = ntrip::describe(*kind);
            let received = if seen.contains(kind) { "  · received" } else { "" };
            let label = RichText::new(format!("{kind}  {text}{received}"));
            let mut on = selected.contains(kind);
            let label = if used { label } else { label.color(theme::muted()) };
            if ui.checkbox(&mut on, label).changed() {
                match on {
                    true => selected.insert(*kind),
                    false => selected.remove(kind),
                };
            }
        }
    });
    if selected != before {
        config.set_allowed(&selected);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::vehicle::Gnss;
    use GpsFixType::*;

    fn vehicle(fixes: &[GpsFixType], t0: Instant) -> Vehicle {
        let mut v = Vehicle::default();
        for (i, fix) in fixes.iter().enumerate() {
            v.gps_log.push_back(GpsSample {
                at: t0 + Duration::from_secs(60 * i as u64),
                fix: *fix,
                satellites: 14,
            });
            v.gps_fix = *fix;
        }
        v
    }

    #[test]
    fn a_note_when_the_corrections_give_no_rtk_fix() {
        let t0 = Instant::now();
        let at = |min: u64| t0 + Duration::from_secs(60 * min);
        let dgps = [GPS_FIX_TYPE_DGPS; 5];
        let v = vehicle(&dgps, t0);
        assert_eq!(rtcm_note(&v, t0, at(2)), None, "too early");
        let note = rtcm_note(&v, t0, at(4)).unwrap_or_default();
        assert!(note.starts_with("No RTK fix after 4 min"), "{note}");
        assert_eq!(
            rtcm_note(&v, at(2), at(4)),
            None,
            "the wait starts with the corrections"
        );

        let fixed = vehicle(
            &[
                GPS_FIX_TYPE_DGPS,
                GPS_FIX_TYPE_RTK_FLOAT,
                GPS_FIX_TYPE_DGPS,
                GPS_FIX_TYPE_DGPS,
            ],
            t0,
        );
        assert_eq!(
            rtcm_note(&fixed, t0, at(4)),
            None,
            "RTK float after the start of the corrections"
        );

        let mut m10 = vehicle(&dgps, t0);
        m10.gnss.insert(
            1,
            Gnss {
                hardware: Some("000A0000".into()),
                ..Default::default()
            },
        );
        let note = rtcm_note(&m10, t0, t0).unwrap_or_default();
        assert!(note.starts_with("The receiver (u-blox M10) cannot use RTCM"), "{note}");
    }

    #[test]
    fn fix_levels_go_up_with_the_quality() {
        let levels: Vec<usize> = [
            GPS_FIX_TYPE_NO_FIX,
            GPS_FIX_TYPE_2D_FIX,
            GPS_FIX_TYPE_3D_FIX,
            GPS_FIX_TYPE_DGPS,
            GPS_FIX_TYPE_RTK_FLOAT,
            GPS_FIX_TYPE_RTK_FIXED,
        ]
        .map(fix_level)
        .into();
        assert_eq!(levels, (0..FIX_LEVELS.len()).collect::<Vec<_>>());
    }
}
