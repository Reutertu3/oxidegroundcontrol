use std::time::Duration;

use eframe::egui::{self, Align2, RichText};

use super::{App, theme};
use crate::comms::{LinkKind, LinkState, SERIAL_BAUDS};
use crate::manager::{Command, Shared};

const WINDOW_WIDTH: f32 = 720.0;
const NAME_WIDTH: f32 = 260.0;
const RECEIVING_WINDOW: Duration = Duration::from_secs(2);

#[derive(Clone, Copy, PartialEq, Eq, Default)]
enum Kind {
    #[default]
    Serial,
    UdpListen,
    UdpTo,
    Tcp,
}

pub struct NewLink {
    kind: Kind,
    port: String,
    baud: u32,
    udp_port: String,
    address: String,
}

impl Default for NewLink {
    fn default() -> Self {
        Self {
            kind: Kind::Serial,
            port: String::new(),
            baud: 57600,
            udp_port: "14551".into(),
            address: "127.0.0.1:5760".into(),
        }
    }
}

impl NewLink {
    fn build(&self) -> Result<LinkKind, String> {
        match self.kind {
            Kind::Serial if self.port.is_empty() => Err("Choose a serial port".into()),
            Kind::Serial => Ok(LinkKind::Serial {
                port: self.port.clone(),
                baud: self.baud,
            }),
            Kind::UdpListen => self
                .udp_port
                .trim()
                .parse()
                .map(|port| LinkKind::UdpListen { port })
                .map_err(|_| "Invalid UDP port".into()),
            Kind::UdpTo | Kind::Tcp if !self.address.contains(':') => Err("Address needs host:port".into()),
            Kind::UdpTo => Ok(LinkKind::UdpTo {
                address: self.address.trim().into(),
            }),
            Kind::Tcp => Ok(LinkKind::Tcp {
                address: self.address.trim().into(),
            }),
        }
    }
}

fn human_bytes(n: u64) -> String {
    match n {
        n if n >= 1 << 20 => format!("{:.1} MB", n as f64 / (1 << 20) as f64),
        n if n >= 1 << 10 => format!("{:.1} kB", n as f64 / 1024.0),
        n => format!("{n} B"),
    }
}

impl App {
    pub(super) fn link_button(&mut self, ui: &mut egui::Ui, s: &Shared) {
        let receiving = s
            .links
            .iter()
            .filter(|l| l.info.last_rx.is_some_and(|t| t.elapsed() < RECEIVING_WINDOW))
            .count();
        let failed = s.links.iter().any(|l| matches!(l.info.state, LinkState::Failed(_)));
        let (text, color) = match (receiving, failed) {
            (0, true) => ("Link error".to_string(), theme::warning()),
            (0, false) => ("No data".to_string(), theme::muted()),
            (n, _) => (format!("{n} link{}", if n == 1 { "" } else { "s" }), theme::engaged()),
        };
        let warn = !s.warnings.is_empty();
        let label = RichText::new(format!("{}{text}", if warn { "⚠ " } else { "" })).color(color);
        if ui.button(label).on_hover_text("Connections").clicked() {
            self.show_links = !self.show_links;
        }
    }

    pub(super) fn links_window(&mut self, ctx: &egui::Context, s: &Shared) {
        let mut open = self.show_links;
        egui::Window::new("Connections")
            .open(&mut open)
            .anchor(Align2::CENTER_CENTER, [0.0, 0.0])
            .resizable(false)
            .collapsible(false)
            .frame(theme::panel())
            .show(ctx, |ui| {
                ui.set_width(WINDOW_WIDTH);
                for w in &s.warnings {
                    ui.label(RichText::new(format!("⚠ {w}")).color(theme::caution()));
                }

                let (mut usb, mut udp) = (s.autoconnect_usb, s.udp_listen);
                ui.horizontal(|ui| {
                    let a = ui.checkbox(&mut usb, "Autoconnect USB flight controllers and radios");
                    let b = ui.checkbox(&mut udp, "Listen on UDP 14550");
                    if a.changed() || b.changed() {
                        self.manager.send(Command::SetAutoconnect { usb, udp });
                    }
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if ui.button("MAVLink inspector").clicked() {
                            self.show_inspector = true;
                        }
                    });
                });
                ui.separator();

                if s.links.is_empty() {
                    ui.label(theme::caption("No links. Add one below."));
                }
                for l in &s.links {
                    let live = l.info.last_rx.is_some_and(|t| t.elapsed() < RECEIVING_WINDOW);
                    let (state, color) = match &l.info.state {
                        LinkState::Open if live => ("Receiving", theme::engaged()),
                        LinkState::Open => ("Open, no data", theme::caution()),
                        LinkState::Connecting => ("Connecting", theme::muted()),
                        LinkState::Failed(_) => ("Retrying", theme::warning()),
                    };
                    ui.horizontal(|ui| {
                        let name = l.kind.describe();
                        let shown = if name.chars().count() > 34 {
                            format!(
                                "…{}",
                                name.chars()
                                    .rev()
                                    .take(33)
                                    .collect::<Vec<_>>()
                                    .into_iter()
                                    .rev()
                                    .collect::<String>()
                            )
                        } else {
                            name.clone()
                        };
                        let left = egui::Layout::left_to_right(egui::Align::Center);
                        ui.allocate_ui_with_layout(egui::vec2(NAME_WIDTH, theme::CONTROL_HEIGHT), left, |ui| {
                            ui.set_min_width(NAME_WIDTH);
                            ui.label(RichText::new(shown).monospace()).on_hover_text(name);
                            if l.auto {
                                ui.label(theme::caption("auto"));
                            }
                        });
                        theme::chip(ui, state, color);
                        ui.label(
                            theme::data(format!(
                                "↓ {:>8}  ↑ {:>8}  loss {:>4.1} %",
                                human_bytes(l.info.rx_bytes),
                                human_bytes(l.info.tx_bytes),
                                l.info.loss_pct()
                            ))
                            .size(theme::TYPE_CAPTION)
                            .color(theme::muted()),
                        );
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            let (close, hint) = if l.auto {
                                ("Ignore", "Leave this device alone until it is unplugged")
                            } else {
                                ("Disconnect", "Close and forget")
                            };
                            if ui.button(close).on_hover_text(hint).clicked() {
                                self.manager.send(Command::RemoveLink(l.id));
                            }
                        });
                    });
                    if let LinkState::Failed(why) = &l.info.state {
                        ui.label(
                            RichText::new(format!("⚠ {why}"))
                                .size(theme::TYPE_CAPTION)
                                .color(theme::warning()),
                        );
                    }
                }
                ui.separator();

                ui.add_space(theme::SPACE_2);
                theme::title(ui, "Add a link");
                let n = &mut self.new_link;
                ui.horizontal(|ui| {
                    ui.selectable_value(&mut n.kind, Kind::Serial, "Serial / USB");
                    ui.selectable_value(&mut n.kind, Kind::UdpListen, "UDP listen");
                    ui.selectable_value(&mut n.kind, Kind::UdpTo, "UDP to");
                    ui.selectable_value(&mut n.kind, Kind::Tcp, "TCP");
                });
                ui.horizontal(|ui| match n.kind {
                    Kind::Serial => {
                        let shown = s.ports.iter().find(|p| p.name == n.port).map_or_else(
                            || {
                                if n.port.is_empty() {
                                    "Choose port".to_string()
                                } else {
                                    n.port.clone()
                                }
                            },
                            |p| format!("{} {}", p.name, p.label),
                        );
                        egui::ComboBox::from_id_salt("port")
                            .selected_text(shown)
                            .width(300.0)
                            .show_ui(ui, |ui| {
                                if s.ports.is_empty() {
                                    ui.label("No serial ports found");
                                }
                                for p in &s.ports {
                                    ui.selectable_value(
                                        &mut n.port,
                                        p.name.clone(),
                                        format!("{}  {}", p.name, p.label),
                                    );
                                }
                            });
                        egui::ComboBox::from_id_salt("baud")
                            .selected_text(n.baud.to_string())
                            .width(90.0)
                            .show_ui(ui, |ui| {
                                for b in SERIAL_BAUDS {
                                    ui.selectable_value(&mut n.baud, *b, b.to_string());
                                }
                            });
                    }
                    Kind::UdpListen => {
                        ui.label("Port");
                        ui.add(egui::TextEdit::singleline(&mut n.udp_port).desired_width(80.0));
                    }
                    Kind::UdpTo | Kind::Tcp => {
                        ui.label("Host:port");
                        ui.add(egui::TextEdit::singleline(&mut n.address).desired_width(220.0));
                    }
                });
                let built = n.build();
                ui.horizontal(|ui| {
                    if ui.add_enabled(built.is_ok(), theme::primary("Connect")).clicked()
                        && let Ok(kind) = built.clone()
                    {
                        self.manager.send(Command::AddLink(kind));
                    }
                    if let Err(why) = built {
                        ui.label(theme::caption(why));
                    }
                });
                ui.separator();
                self.ntrip_section(ui);
                self.base_section(ui);
            });
        self.show_links = open;
    }
}
