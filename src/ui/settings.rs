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
                    for (light, name) in [(false, "Dark"), (true, "Bright")] {
                        if ui.selectable_label(self.light == light, name).clicked() && self.light != light {
                            self.light = light;
                            theme::set_light(ctx, light);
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
                ui.label("Source");
                ui.add(
                    egui::TextEdit::singleline(&mut self.video_source)
                        .font(egui::TextStyle::Monospace)
                        .desired_width(FIELD_WIDTH),
                );
                ui.end_row();
                ui.label("");
                ui.horizontal(|ui| {
                    if ui.button("Apply").clicked() {
                        self.video = Video::start(&self.video_source, ctx.clone());
                    }
                    if ui.button("Default").clicked() {
                        self.video_source = video::DEFAULT_SOURCE.into();
                    }
                });
                ui.end_row();
                ui.label("");
                ui.label(theme::caption(video::SOURCE_HELP));
                ui.end_row();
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
