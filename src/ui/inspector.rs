use std::time::Duration;

use eframe::egui::{self, Align2, RichText};

use super::{App, theme};
use crate::manager::Shared;

/// A message kind counts as stopped when nothing arrived for this long.
const STALE: Duration = Duration::from_secs(3);
const LIST_WIDTH: f32 = 340.0;

impl App {
    pub(super) fn inspector_window(&mut self, ctx: &egui::Context, s: &Shared) {
        let mut open = self.show_inspector;
        egui::Window::new("MAVLink inspector")
            .open(&mut open)
            // Above the Messages and Video panels of the Fly view, below the top bar.
            .order(egui::Order::Foreground)
            .anchor(Align2::CENTER_TOP, [0.0, theme::content_top(ctx) + theme::SPACE_6])
            .collapsible(false)
            .resizable(false)
            .frame(theme::panel().fill(theme::surface().to_opaque()))
            .show(ctx, |ui| {
                ui.set_width(820.0);
                // Lower on a low screen: the lists scroll.
                let room = ctx.content_rect().bottom() - ui.cursor().top() - theme::SPACE_6 * 2.0;
                ui.set_height(room.clamp(200.0, 480.0));
                ui.horizontal_top(|ui| {
                    ui.vertical(|ui| {
                        ui.set_width(LIST_WIDTH);
                        egui::ScrollArea::vertical().id_salt("kinds").show(ui, |ui| {
                            egui::Grid::new("kinds")
                                .num_columns(3)
                                .spacing([theme::SPACE_3, theme::SPACE_1])
                                .show(ui, |ui| {
                                    for h in ["Source", "Message", "Rate"] {
                                        ui.label(theme::caption(h));
                                    }
                                    ui.end_row();
                                    for (key, m) in &s.inspector {
                                        let (system, component, name) = *key;
                                        let hz = if m.last_at.elapsed() > STALE { 0.0 } else { m.hz };
                                        ui.label(theme::data(format!("{system}:{component}")));
                                        let selected = self.inspect_sel == Some(*key);
                                        if ui.selectable_label(selected, RichText::new(name).monospace()).clicked() {
                                            self.inspect_sel = Some(*key);
                                        }
                                        ui.label(theme::data(format!("{hz:.1} Hz")));
                                        ui.end_row();
                                    }
                                });
                        });
                    });
                    ui.separator();
                    ui.vertical(|ui| {
                        let Some(m) = self.inspect_sel.and_then(|k| s.inspector.get(&k)) else {
                            ui.label(theme::caption("Select a message to see its fields."));
                            return;
                        };
                        ui.label(theme::caption(format!("{} received", m.count)));
                        egui::ScrollArea::both()
                            .id_salt("fields")
                            .auto_shrink(false)
                            .show(ui, |ui| {
                                ui.label(
                                    RichText::new(format!("{:#?}", m.msg))
                                        .monospace()
                                        .size(theme::TYPE_CAPTION),
                                );
                            });
                    });
                });
            });
        self.show_inspector = open;
        ctx.request_repaint_after(Duration::from_millis(250));
    }
}
