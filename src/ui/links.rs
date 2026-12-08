use std::time::Duration;

use eframe::egui::{self, Align2, RichText};

use super::{App, theme};
use crate::comms::{LinkKind, LinkState, SERIAL_BAUDS};
use crate::manager::{Command, Shared};

const NAME_WIDTH: f32 = 260.0;
const RECEIVING_WINDOW: Duration = Duration::from_secs(2);

/// The tabs of the link window.
#[derive(Clone, Copy, PartialEq, Eq, Default)]
pub enum LinksTab {
    #[default]
    Links,
    Ntrip,
    Base,
    Radios,
}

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

pub(super) fn human_bytes(n: u64) -> String {
    match n {
        n if n >= 1 << 20 => format!("{:.1} MB", n as f64 / (1 << 20) as f64),
        n if n >= 1 << 10 => format!("{:.1} kB", n as f64 / 1024.0),
        n => format!("{n} B"),
    }
}

impl App {
    pub(super) fn link_button(&mut self, ui: &mut egui::Ui, s: &Shared) {
        let vehicles = s.vehicles.values().filter(|c| c.vehicle.connected()).count();
        let failed = s.links.iter().any(|l| matches!(l.info.state, LinkState::Failed(_)));
        let color = match (vehicles, failed) {
            (0, true) => theme::warning(),
            (0, false) => theme::muted(),
            _ => theme::engaged(),
        };
        let text = format!("Connections ({vehicles})");
        let warn = !s.warnings.is_empty();
        let label = RichText::new(format!("{}{text}", if warn { "⚠ " } else { "" })).color(color);
        if ui
            .button(label)
            .on_hover_text("Links, telemetry radios and RTK corrections")
            .clicked()
        {
            self.show_links = !self.show_links;
        }
    }

    pub(super) fn links_window(&mut self, ctx: &egui::Context, s: &Shared, v: &crate::vehicle::Vehicle) {
        let mut open = self.show_links;
        egui::Window::new("Connections")
            .open(&mut open)
            // Above the Messages and Video panels of the Fly view.
            .order(egui::Order::Foreground)
            // Top-anchored: the tabs stay in place when a tab has another height.
            .anchor(Align2::CENTER_TOP, [0.0, theme::content_top(ctx) + theme::SPACE_6])
            .resizable(false)
            .collapsible(false)
            // Opaque: the window is above the setup and parameter panels, and their text must not show through.
            .frame(theme::panel().fill(theme::surface().to_opaque()))
            .show(ctx, |ui| {
                ui.set_width(theme::LINKS_WIDTH);
                ui.horizontal(|ui| {
                    let tabs = [
                        (LinksTab::Links, "Vehicle links".to_string()),
                        (
                            LinksTab::Ntrip,
                            format!("NTRIP corrections{}", on(self.ntrip.is_some())),
                        ),
                        (LinksTab::Base, format!("RTK base station{}", on(self.base.is_some()))),
                        (LinksTab::Radios, format!("Telemetry radios ({})", s.radios.len())),
                    ];
                    for (tab, label) in tabs {
                        let button = egui::Button::selectable(self.links_tab == tab, label)
                            .min_size(egui::vec2(0.0, theme::COMMAND_HEIGHT));
                        if ui.add(button).clicked() {
                            self.links_tab = tab;
                        }
                    }
                });
                ui.separator();
                // The window stays on the screen; a long tab scrolls.
                let room = (ui.ctx().content_rect().bottom() - ui.cursor().top() - theme::SPACE_6 * 2.0).max(120.0);
                egui::ScrollArea::vertical()
                    .max_height(room)
                    .auto_shrink([false, true])
                    .show(ui, |ui| match self.links_tab {
                        LinksTab::Links => self.links_tab_content(ui, s),
                        LinksTab::Ntrip => self.ntrip_section(ui, v),
                        LinksTab::Base => self.base_section(ui),
                        LinksTab::Radios => self.radios_section(ui, s),
                    });
            });
        self.show_links = open;
    }

    fn links_tab_content(&mut self, ui: &mut egui::Ui, s: &Shared) {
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
        if !s.links.is_empty() {
            self.links_table(ui, s);
        }
        ui.separator();

        ui.add_space(theme::SPACE_2);
        ui.label(RichText::new("Add a link").strong());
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
                            ui.selectable_value(&mut n.port, p.name.clone(), format!("{}  {}", p.name, p.label));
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
    }
}

impl App {
    /// One row for each link: its state, its traffic each second and the loss in the last seconds.
    fn links_table(&mut self, ui: &mut egui::Ui, s: &Shared) {
        let right = |ui: &mut egui::Ui, text: RichText| {
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| ui.label(text))
                .inner
        };
        let mut failures = Vec::new();
        egui::Grid::new("links_table")
            .num_columns(7)
            .spacing([theme::SPACE_4, theme::SPACE_2])
            .min_row_height(theme::CONTROL_HEIGHT)
            .show(ui, |ui| {
                ui.label(theme::caption("Link"));
                ui.label(theme::caption("State"));
                for (head, help) in [
                    ("Packets", "MAVLink messages that come in each second."),
                    (
                        "Loss",
                        "Messages lost in the last 10 s, from gaps in the MAVLink sequence numbers. Hover a value for \
                         the loss since the link opened.",
                    ),
                    ("Received", "Bytes from the link each second."),
                    ("Sent", "Bytes to the link each second."),
                ] {
                    right(ui, theme::caption(head)).on_hover_text(help);
                }
                ui.end_row();
                for l in &s.links {
                    // A Betaflight board sends MSP, not MAVLink: its bytes count too.
                    let live = l.info.last_rx.is_some_and(|t| t.elapsed() < RECEIVING_WINDOW)
                        || l.info.rate().is_some_and(|r| r.rx_bytes > 0.0);
                    let (state, color) = match &l.info.state {
                        LinkState::Open if live => ("Receiving", theme::engaged()),
                        LinkState::Open => ("Open, no data", theme::caution()),
                        LinkState::Connecting => ("Connecting", theme::muted()),
                        LinkState::Failed(why) => {
                            failures.push(format!("{}: {why}", l.kind.describe()));
                            ("Retrying", theme::warning())
                        }
                    };
                    let name = l.kind.describe();
                    ui.allocate_ui_with_layout(
                        egui::vec2(NAME_WIDTH, theme::CONTROL_HEIGHT),
                        egui::Layout::left_to_right(egui::Align::Center),
                        |ui| {
                            ui.set_min_width(NAME_WIDTH);
                            ui.add(egui::Label::new(RichText::new(&name).monospace()).truncate())
                                .on_hover_text(&name);
                            if l.auto {
                                ui.label(theme::caption("auto"));
                            }
                        },
                    );
                    theme::chip(ui, state, color);
                    let rate = l.info.rate();
                    right(
                        ui,
                        theme::data(rate.map_or("—".into(), |r| format!("{:.0} /s", r.msgs))),
                    );
                    let loss = l.info.recent_loss_pct(super::radio::LOSS_WINDOW);
                    right(
                        ui,
                        match loss {
                            Some(pct) if pct > 10.0 => theme::data(format!("{pct:.1} %")).color(theme::warning()),
                            Some(pct) if pct > 2.0 => theme::data(format!("{pct:.1} %")).color(theme::caution()),
                            Some(pct) => theme::data(format!("{pct:.1} %")),
                            None => theme::data("—").color(theme::muted()),
                        },
                    )
                    .on_hover_text(format!("Since the link opened: {:.1} %", l.info.loss_pct()));
                    let bytes = |v: Option<f32>| v.map_or("—".into(), |v| format!("{}/s", human_bytes(v as u64)));
                    right(ui, theme::data(bytes(rate.map(|r| r.rx_bytes))))
                        .on_hover_text(format!("Total {}", human_bytes(l.info.rx_bytes)));
                    right(ui, theme::data(bytes(rate.map(|r| r.tx_bytes))))
                        .on_hover_text(format!("Total {}", human_bytes(l.info.tx_bytes)));
                    let (close, hint) = if l.auto {
                        ("Ignore", "Leave this device alone until it is unplugged")
                    } else {
                        ("Disconnect", "Close and forget")
                    };
                    if ui.button(close).on_hover_text(hint).clicked() {
                        self.manager.send(Command::RemoveLink(l.id));
                    }
                    ui.end_row();
                }
            });
        for why in failures {
            ui.label(
                RichText::new(format!("⚠ {why}"))
                    .size(theme::TYPE_CAPTION)
                    .color(theme::warning()),
            );
        }
    }
}

/// The mark of a running service on its tab.
fn on(running: bool) -> &'static str {
    if running { " (on)" } else { "" }
}
