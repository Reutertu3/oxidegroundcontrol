use eframe::egui::{self, Align2};

use super::units::{self, Distance, Speed};
use super::{App, theme};
use crate::manager::{Command, Shared, VehicleCtx};
use crate::tiles::Source;
use crate::video::{self, Video};

const NAV_WIDTH: f32 = 160.0;
const LABEL_WIDTH: f32 = 200.0;
const FIELD_WIDTH: f32 = 480.0;

#[derive(Clone, Copy, PartialEq, Eq, Default)]
pub enum Tab {
    #[default]
    General,
    Map,
    Video,
    Connections,
    FlyPlan,
    Ntrip,
    Base,
    Gps,
}

const TABS: [(Tab, &str); 8] = [
    (Tab::General, "General"),
    (Tab::Map, "Map"),
    (Tab::Video, "Video"),
    (Tab::Connections, "Connections"),
    (Tab::FlyPlan, "Fly and Plan"),
    (Tab::Ntrip, "NTRIP"),
    (Tab::Base, "RTK base station"),
    (Tab::Gps, "GPS"),
];

impl App {
    pub(super) fn settings_panel(&mut self, ctx: &egui::Context, s: &Shared, vc: &VehicleCtx) {
        let screen = ctx.content_rect();
        let size = egui::vec2(
            (screen.width() - 2.0 * (theme::EDGE + theme::SPACE_4)).min(theme::PANEL_WIDTH),
            screen.height() - theme::content_top(ctx) - theme::EDGE - 2.0 * theme::SPACE_4,
        );
        theme::card(
            ctx,
            "settings",
            Align2::CENTER_TOP,
            [0.0, theme::content_top(ctx)],
            |ui| {
                ui.set_width(size.x);
                ui.set_height(size.y);
                ui.horizontal_top(|ui| {
                    ui.vertical(|ui| {
                        ui.set_width(NAV_WIDTH);
                        theme::title(ui, "Application settings");
                        ui.add_space(theme::SPACE_2);
                        for (tab, label) in TABS {
                            let button = egui::Button::selectable(self.settings_tab == tab, label)
                                .min_size(egui::vec2(NAV_WIDTH, theme::COMMAND_HEIGHT));
                            if ui.add(button).clicked() {
                                self.settings_tab = tab;
                            }
                        }
                    });
                    ui.separator();
                    ui.vertical(|ui| {
                        // Both directions: a wide tab scrolls and does not make the panel wider.
                        egui::ScrollArea::both()
                            .auto_shrink(false)
                            .show(ui, |ui| self.settings_tab(ctx, ui, s, vc));
                    });
                });
            },
        );
    }

    fn settings_tab(&mut self, ctx: &egui::Context, ui: &mut egui::Ui, s: &Shared, vc: &VehicleCtx) {
        match self.settings_tab {
            Tab::General => section(ui, "General", |ui| {
                ui.label("Theme");
                ui.horizontal(|ui| {
                    for (look, name) in [
                        (theme::Look::Dark, "Dark"),
                        (theme::Look::Bright, "Bright"),
                        (theme::Look::Glass, "Glass"),
                    ] {
                        if ui.selectable_label(self.look == look, name).clicked() && self.look != look {
                            self.look = look;
                            theme::set_look(ctx, look);
                        }
                    }
                });
                ui.end_row();
                ui.label("Distance and altitude");
                let mut changed = combo(ui, "distance", &mut self.distance, &Distance::ALL, |d| d.name());
                ui.end_row();
                ui.label("Speed");
                changed |= combo(ui, "speed", &mut self.speed, &Speed::ALL, |s| s.name());
                ui.end_row();
                if changed {
                    units::set(self.distance, self.speed);
                }
                ui.label("Spoken announcements");
                ui.vertical(|ui| {
                    ui.horizontal(|ui| {
                        ui.checkbox(
                            &mut self.speech_on,
                            "Speak arming, modes, link loss, battery and warnings",
                        );
                        if ui
                            .add_enabled(self.speech.tool.is_some(), egui::Button::new("Test"))
                            .clicked()
                        {
                            self.speech.say("Spoken announcements are on");
                        }
                    });
                    ui.label(theme::caption(match self.speech.tool {
                        Some(tool) => format!("Speech tool: {tool}"),
                        None => "No speech tool found. The announcements are silent. On Linux, install \
                                 speech-dispatcher or eSpeak NG and start the app again."
                            .to_string(),
                    }));
                });
                ui.end_row();
                ui.label("Diagnostic log");
                ui.horizontal(|ui| {
                    if ui.button("Show…").clicked() {
                        self.log_view.open = true;
                    }
                    let mut on = crate::diag::recording().is_some();
                    if ui
                        .checkbox(&mut on, "Record to a file")
                        .on_hover_text(
                            "Writes the log to the logs folder in the data folder of Oxide, also after a crash.",
                        )
                        .changed()
                    {
                        self.log_view.outcome = Some(crate::diag::set_recording(on).map(|p| match p {
                            Some(p) => format!("Recording to {}", p.display()),
                            None => "Recording stopped".into(),
                        }));
                    }
                    if ui.button("Save bug report…").clicked() {
                        self.save_bug_report(s);
                    }
                });
                ui.end_row();
                ui.label("Flight review");
                ui.horizontal(|ui| {
                    if ui
                        .add_enabled(self.review.is_none(), egui::Button::new("Open a log…"))
                        .on_hover_text(
                            "Makes a report of an ArduPilot (.bin), PX4 (.ulg) or Betaflight (.bbl) log and opens it in the web \
                             browser: charts, filter review and MagFit. You can also drop a log on the window.",
                        )
                        .clicked()
                    {
                        self.review_dialog(ui.ctx());
                    }
                    if self.review.is_some() {
                        ui.spinner();
                    }
                });
                ui.end_row();
                if let Some(outcome) = &self.log_view.outcome {
                    ui.label("");
                    match outcome {
                        Ok(t) => ui.label(theme::caption(t)),
                        Err(e) => ui.label(egui::RichText::new(e).color(theme::warning())),
                    };
                    ui.end_row();
                }
            }),

            Tab::Map => section(ui, "Map", |ui| {
                ui.label("Imagery");
                ui.horizontal(|ui| {
                    ui.selectable_value(&mut self.map.source, Source::Satellite, "Satellite");
                    ui.selectable_value(&mut self.map.source, Source::Street, "Street map");
                });
                ui.end_row();
                ui.label("Offline maps");
                if ui.button("Download or delete…").clicked() {
                    self.show_offline = true;
                }
                ui.end_row();
            }),

            Tab::Video => section(ui, "Video", |ui| {
                let c = &mut self.video_config;
                ui.label("Video link");
                combo(ui, "video_link", &mut c.link, video::LINKS, video::Link::name);
                ui.end_row();
                match c.link {
                    video::Link::Rtp => {
                        ui.label("UDP port");
                        ui.add(egui::DragValue::new(&mut c.port).range(1..=65535));
                        ui.end_row();
                    }
                    video::Link::OpenIpc => openipc_rows(ui, c, self.video.telemetry()),
                    video::Link::Pipeline => {
                        ui.label("Source");
                        ui.add(
                            egui::TextEdit::singleline(&mut c.pipeline)
                                .font(egui::TextStyle::Monospace)
                                .desired_width(FIELD_WIDTH),
                        )
                        .on_hover_text(video::PIPELINE_HELP);
                        ui.end_row();
                    }
                }
                ui.label("Information");
                ui.checkbox(
                    &mut self.video_info,
                    "Codec, frame rate, bit rate and signal below the video",
                );
                ui.end_row();
                ui.label("");
                ui.horizontal(|ui| {
                    let changed = self.video_config != *self.video.config();
                    if ui
                        .add_enabled(changed, egui::Button::new("Apply"))
                        .on_disabled_hover_text("The video uses these settings.")
                        .clicked()
                    {
                        self.video = Video::start_quietly(&self.video_config, ctx.clone());
                    }
                    super::fly::start_stop_button(ui, &mut self.video);
                });
                ui.end_row();
                if let Some(e) = &self.video.error {
                    ui.label("");
                    ui.add(egui::Label::new(egui::RichText::new(e).color(theme::warning())).wrap());
                    ui.end_row();
                }
            }),

            Tab::Connections => section(ui, "Connections", |ui| {
                let (mut usb, mut udp) = (s.autoconnect_usb, s.udp_listen);
                ui.label("Autoconnect");
                ui.vertical(|ui| {
                    let a = ui.checkbox(&mut usb, "USB flight controllers and radios");
                    let b = ui.checkbox(&mut udp, "UDP port 14550");
                    if a.changed() || b.changed() {
                        self.manager.send(Command::SetAutoconnect { usb, udp });
                    }
                });
                ui.end_row();
                ui.label("Links");
                if ui.button("Connections…").clicked() {
                    self.show_links = true;
                }
                ui.end_row();
            }),

            Tab::FlyPlan => section(ui, "Fly and Plan", |ui| {
                ui.label("Takeoff altitude");
                ui.add(altitude(&mut self.takeoff_alt, 500.0));
                ui.end_row();
                ui.label("Altitude of new mission items");
                ui.add(altitude(&mut self.plan_alt, 1000.0));
                ui.end_row();
            }),

            Tab::Ntrip => self.ntrip_section(ui, &vc.vehicle),
            Tab::Base => self.base_section(ui),
            Tab::Gps => self.gps_section(ui, &vc.vehicle),
        }
    }
}

fn section(ui: &mut egui::Ui, title: &str, add: impl FnOnce(&mut egui::Ui)) {
    ui.add_space(theme::SPACE_2);
    ui.label(egui::RichText::new(title).heading());
    ui.add_space(theme::SPACE_1);
    egui::Grid::new(title)
        .num_columns(2)
        .min_col_width(LABEL_WIDTH)
        .spacing([theme::SPACE_4, theme::SPACE_2])
        .show(ui, add);
    ui.add_space(theme::SPACE_4);
}

fn openipc_rows(ui: &mut egui::Ui, c: &mut video::Config, telemetry: Option<(u64, u64)>) {
    ui.label("Wi-Fi adapter");
    let selected = if c.interface.is_empty() {
        "Select"
    } else {
        c.interface.as_str()
    };
    egui::ComboBox::from_id_salt("openipc_adapter")
        .selected_text(selected.to_owned())
        .width(240.0)
        .show_ui(ui, |ui| {
            for (id, label) in crate::wfb::adapters() {
                ui.selectable_value(&mut c.interface, id, label);
            }
        });
    ui.end_row();
    #[cfg(target_os = "linux")]
    usb_rule_row(ui, c);
    ui.label("Channel");
    ui.add(egui::DragValue::new(&mut c.channel).range(1..=196));
    ui.end_row();
    ui.label("Bandwidth");
    ui.horizontal(|ui| {
        ui.selectable_value(&mut c.wide, false, "20 MHz");
        ui.selectable_value(&mut c.wide, true, "40 MHz");
    });
    ui.end_row();
    ui.label("Key file");
    ui.horizontal(|ui| {
        ui.add(
            egui::TextEdit::singleline(&mut c.key)
                .font(egui::TextStyle::Monospace)
                .hint_text("OpenIPC default key")
                .desired_width(FIELD_WIDTH - 100.0),
        );
        if ui.button("Browse…").clicked()
            && let Some(path) = rfd::FileDialog::new().add_filter("Key", &["key"]).pick_file()
        {
            c.key = path.display().to_string();
        }
    });
    ui.end_row();
    ui.label("Telemetry UDP port");
    ui.horizontal(|ui| {
        ui.add(egui::DragValue::new(&mut c.telemetry_port).range(0..=65535))
            .on_hover_text(
                "The MAVLink of the camera goes to this port, receive only. 14550 is the UDP port of Connections. \
             0: off.",
            );
        match telemetry {
            Some((0, _)) => {
                ui.label(theme::caption("No telemetry from the camera"))
                    .on_hover_text(TELEMETRY_HELP);
            }
            Some((_, 0)) => {
                ui.label(theme::caption("Telemetry from the camera is not MAVLink"))
                    .on_hover_text(TELEMETRY_HELP);
            }
            Some((_, packets)) => {
                ui.label(theme::caption(format!("{packets} packets")));
            }
            None => {}
        }
    });
    ui.end_row();
}

const TELEMETRY_HELP: &str = "The camera sends MAVLink only when its /etc/wfb.yaml has router: mavfwd and serial: \
    the UART to the flight controller (for example ttyS2). Without router, OpenIPC uses msposd, which sends MSP for \
    the OSD. On the flight controller, set that serial port to MAVLink 2 at the baud rate of the camera (ArduPilot: \
    SERIALn_PROTOCOL 2, SERIALn_BAUD 115).";

/// The result of the last "Allow USB access": `None` while the password dialog is open.
#[cfg(target_os = "linux")]
static USB_RULE: std::sync::Mutex<Option<Option<Result<(), String>>>> = std::sync::Mutex::new(None);

/// The built-in driver needs a udev rule once; one administrator prompt installs it.
#[cfg(target_os = "linux")]
fn usb_rule_row(ui: &mut egui::Ui, c: &video::Config) {
    if !c.interface.starts_with(crate::rtl8812au::PREFIX) {
        return;
    }
    let mut state = USB_RULE.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
    let text = match &*state {
        Some(None) => Some("Waiting for the administrator password…".to_owned()),
        Some(Some(Err(e))) => Some(e.clone()),
        Some(Some(Ok(()))) => Some("USB access allowed. Push Apply.".to_owned()),
        None if crate::wfb::usb_rule_installed() => return,
        None => None,
    };
    ui.label("USB access");
    ui.vertical(|ui| {
        if !matches!(*state, Some(None) | Some(Some(Ok(()))))
            && ui
                .button("Allow USB access…")
                .on_hover_text(
                    "The built-in driver needs a udev rule once. One administrator password prompt installs it.",
                )
                .clicked()
        {
            *state = Some(None);
            let ctx = ui.ctx().clone();
            std::thread::spawn(move || {
                let result = crate::wfb::request_usb_rule();
                *USB_RULE.lock().unwrap_or_else(std::sync::PoisonError::into_inner) = Some(Some(result));
                ctx.request_repaint();
            });
        }
        if let Some(text) = text {
            ui.label(theme::caption(text));
        }
    });
    ui.end_row();
}

fn combo<T: Copy + PartialEq>(
    ui: &mut egui::Ui,
    id: &str,
    value: &mut T,
    all: &[T],
    name: impl Fn(T) -> &'static str,
) -> bool {
    let before = *value;
    egui::ComboBox::from_id_salt(id)
        .selected_text(name(*value))
        .width(160.0)
        .show_ui(ui, |ui| {
            for v in all {
                ui.selectable_value(value, *v, name(*v));
            }
        });
    *value != before
}

/// Altitudes are stored and sent in metres.
fn altitude(value: &mut f32, max: f32) -> egui::DragValue<'_> {
    units::distance_field(value).range(1.0..=max)
}
