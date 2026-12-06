use std::sync::atomic::Ordering;

use eframe::egui::{self, Align2, RichText};

use super::{App, theme};
use crate::tiles::{self, MAX_DOWNLOAD_TILES};

const WINDOW_WIDTH: f32 = 440.0;

impl App {
    pub(super) fn offline_window(&mut self, ctx: &egui::Context) {
        let mut open = self.show_offline;
        let source = self.map.source;
        egui::Window::new("Offline maps")
            .open(&mut open)
            // Above the Messages and Video panels of the Fly view.
            .order(egui::Order::Foreground)
            .anchor(Align2::CENTER_CENTER, [0.0, 0.0])
            .resizable(false)
            .collapsible(false)
            .frame(theme::panel())
            .show(ctx, |ui| {
                ui.set_width(WINDOW_WIDTH);
                if !source.allows_offline() {
                    ui.label(
                        RichText::new("OpenStreetMap's tile policy does not allow bulk downloads. Switch to satellite imagery to store an area offline.")
                            .color(theme::caution()),
                    );
                    return;
                }
                ui.label("Keep the map area on the screen for flights without internet.");
                let min_zoom = self.map.zoom().floor().clamp(1.0, 19.0) as u8;
                ui.horizontal(|ui| {
                    ui.label(format!("Zoom {min_zoom} to"));
                    ui.add(egui::DragValue::new(&mut self.offline_max_zoom).range(min_zoom..=19));
                });
                let zooms = min_zoom..=self.offline_max_zoom.max(min_zoom);
                let visible = self.map.visible;
                let count = visible.map_or(0, |(sw, ne)| tiles::count_tiles(sw, ne, zooms.clone()));
                let too_many = count > MAX_DOWNLOAD_TILES as u64;
                let color = if too_many { theme::warning() } else { theme::muted() };
                ui.label(theme::data(format!("{count} tiles, about {} MB", count * 20 / 1024)).color(color));
                if too_many {
                    ui.label(RichText::new(format!("⚠ The limit is {MAX_DOWNLOAD_TILES} tiles. Zoom in or lower the maximum zoom.")).size(theme::TYPE_CAPTION).color(theme::warning()));
                }

                match &self.download {
                    Some((_, job)) if !job.finished.load(Ordering::Relaxed) => {
                        let done = job.done.load(Ordering::Relaxed);
                        ui.add(theme::bar(done as f32 / job.total.max(1) as f32).text(format!("{done} / {}", job.total)));
                        if ui.button("Cancel").clicked() {
                            job.cancel.store(true, Ordering::Relaxed);
                        }
                    }
                    finished => {
                        if let Some((_, job)) = finished {
                            let failed = job.failed.load(Ordering::Relaxed);
                            let text = format!("Last download: {} tiles, {failed} failed", job.done.load(Ordering::Relaxed));
                            ui.label(RichText::new(text).size(theme::TYPE_CAPTION).color(if failed > 0 { theme::caution() } else { theme::engaged() }));
                        }
                        if ui.add_enabled(count > 0 && !too_many, theme::primary("Download")).clicked()
                            && let Some((sw, ne)) = visible
                        {
                            let list = tiles::tiles_in(sw, ne, zooms);
                            self.download = Some((source, tiles::start_download(source, list, ctx.clone())));
                        }
                    }
                }
                ui.separator();
                ui.horizontal(|ui| {
                    let bytes = match self.offline_bytes {
                        Some((s, b)) if s == source => b,
                        _ => {
                            let b = tiles::offline_size(source);
                            self.offline_bytes = Some((source, b));
                            b
                        }
                    };
                    let mb = bytes as f64 / (1 << 20) as f64;
                    ui.label(theme::data(format!("Stored {mb:.1} MB")).color(theme::muted()));
                    if ui.button("Delete stored tiles").clicked() {
                        tiles::clear_offline(source);
                        self.offline_bytes = None;
                        self.map.refresh_offline();
                    }
                });
            });
        if let Some((_, job)) = &self.download
            && job.finished.load(Ordering::Relaxed)
            && !job.refreshed.swap(true, Ordering::Relaxed)
        {
            self.offline_bytes = None;
            self.map.refresh_offline();
        }
        self.show_offline = open;
    }
}
