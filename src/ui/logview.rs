//! The diagnostic log window and the bug report (`crate::diag`).

use std::time::{Duration, Instant};

use eframe::egui::{self, Align2, RichText};
use log::Level;

use super::{App, theme};
use crate::diag;
use crate::manager::Shared;

/// The copy of the log in the window, made again when new entries came, at most this often.
const REFRESH: Duration = Duration::from_millis(250);

#[derive(Default)]
pub struct LogView {
    pub open: bool,
    entries: Vec<diag::Entry>,
    total: u64,
    refreshed: Option<Instant>,
    level: Option<Level>,
    filter: String,
    pub outcome: Option<Result<String, String>>,
}

impl LogView {
    fn refresh(&mut self) {
        if self.refreshed.is_some_and(|t| t.elapsed() < REFRESH) || diag::total() == self.total {
            return;
        }
        (self.entries, self.total) = diag::entries();
        self.refreshed = Some(Instant::now());
    }

    fn shows(&self, e: &diag::Entry) -> bool {
        self.level.is_none_or(|l| e.level <= l)
            && (self.filter.is_empty() || {
                let f = self.filter.to_lowercase();
                e.text.to_lowercase().contains(&f) || e.target.contains(&f)
            })
    }
}

/// One entry in one line: time and module in `muted`, the level in its colour, then the text.
fn entry_job(e: &diag::Entry, font: &egui::FontId) -> egui::text::LayoutJob {
    let mut job = egui::text::LayoutJob::default();
    let mut add = |text: &str, color: egui::Color32| {
        job.append(text, 0.0, egui::TextFormat::simple(font.clone(), color));
    };
    let target = e.target.strip_prefix("oxide_gcs::").unwrap_or(&e.target);
    add(&format!("{} ", e.at.format("%H:%M:%S%.3f")), theme::muted());
    add(&format!("{:5} ", e.level), level_color(e.level));
    add(&format!("{target} "), theme::muted());
    add(&e.text, theme::text());
    job
}

fn level_color(level: Level) -> egui::Color32 {
    match level {
        Level::Error => theme::warning(),
        Level::Warn => theme::caution(),
        _ => theme::muted(),
    }
}

impl App {
    pub(super) fn log_window(&mut self, ctx: &egui::Context, s: &Shared) {
        let mut open = self.log_view.open;
        self.log_view.refresh();
        let mut save_report = false;
        egui::Window::new("Diagnostic log")
            .open(&mut open)
            .order(egui::Order::Foreground)
            .anchor(Align2::CENTER_TOP, [0.0, theme::content_top(ctx) + theme::SPACE_6])
            .collapsible(false)
            .resizable(false)
            .frame(theme::panel().fill(theme::surface().to_opaque()))
            .show(ctx, |ui| {
                ui.set_width(900.0);
                let v = &mut self.log_view;
                ui.horizontal(|ui| {
                    egui::ComboBox::from_id_salt("log_level")
                        .selected_text(match v.level {
                            None => "All levels",
                            Some(Level::Error) => "Errors",
                            Some(Level::Warn) => "Warnings and errors",
                            Some(_) => "Information and above",
                        })
                        .width(180.0)
                        .show_ui(ui, |ui| {
                            ui.selectable_value(&mut v.level, None, "All levels");
                            ui.selectable_value(&mut v.level, Some(Level::Info), "Information and above");
                            ui.selectable_value(&mut v.level, Some(Level::Warn), "Warnings and errors");
                            ui.selectable_value(&mut v.level, Some(Level::Error), "Errors");
                        });
                    ui.add(
                        egui::TextEdit::singleline(&mut v.filter)
                            .hint_text("Filter")
                            .desired_width(220.0),
                    );
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if ui.button("Save bug report…").clicked() {
                            save_report = true;
                        }
                        if ui.button("Copy").on_hover_text("Copy the shown entries").clicked() {
                            let text: Vec<String> =
                                v.entries.iter().filter(|e| v.shows(e)).map(diag::Entry::line).collect();
                            ui.ctx().copy_text(text.join("\n"));
                        }
                        if ui.button("Clear").clicked() {
                            diag::clear();
                            v.entries.clear();
                        }
                    });
                });
                if let Some(path) = diag::recording() {
                    ui.label(theme::caption(format!("Recording to {}", path.display())));
                }
                if let Some(outcome) = &v.outcome {
                    match outcome {
                        Ok(t) => ui.label(theme::caption(t)),
                        Err(e) => ui.label(RichText::new(e).color(theme::warning())),
                    };
                }
                ui.separator();
                let shown: Vec<&diag::Entry> = v.entries.iter().filter(|e| v.shows(e)).collect();
                let font = egui::TextStyle::Monospace.resolve(ui.style());
                let row = ui.fonts_mut(|f| f.row_height(&font));
                let room = ctx.content_rect().bottom() - ui.cursor().top() - theme::SPACE_6 * 2.0;
                egui::ScrollArea::vertical()
                    .max_height(room.clamp(200.0, 560.0))
                    .auto_shrink(false)
                    .stick_to_bottom(true)
                    .show_rows(ui, row, shown.len(), |ui, rows| {
                        ui.spacing_mut().item_spacing.y = 0.0;
                        for e in &shown[rows] {
                            ui.add(egui::Label::new(entry_job(e, &font)).truncate())
                                .on_hover_text(&e.text);
                        }
                    });
                if shown.is_empty() {
                    ui.label(theme::caption("No entries."));
                }
            });
        self.log_view.open = open;
        if save_report {
            self.save_bug_report(s);
        }
        ctx.request_repaint_after(REFRESH);
    }

    pub(super) fn save_bug_report(&mut self, s: &Shared) {
        let name = format!("oxide-gcs-report-{}.txt", chrono::Local::now().format("%Y%m%d-%H%M%S"));
        let Some(path) = rfd::FileDialog::new()
            .set_file_name(&name)
            .add_filter("Text", &["txt"])
            .save_file()
        else {
            return;
        };
        let outcome = diag::write_report(&path, &self.report_text(s));
        self.log_view.outcome = Some(outcome.map(|()| {
            format!(
                "Saved {}. Attach it to the issue. It has no passwords; read it before you send it.",
                path.display()
            )
        }));
    }

    /// The state for a bug report: the vehicles, the links, the video. No passwords and no NTRIP user name.
    fn report_text(&self, s: &Shared) -> String {
        let mut t = String::from("Vehicles:\n");
        for (id, v) in &s.vehicles {
            let v = &v.vehicle;
            let version = v
                .version
                .map(|(a, b, c)| format!("{a}.{b}.{c}"))
                .unwrap_or_else(|| "unknown".into());
            t += &format!(
                "  {id}: {:?} {:?}, firmware {version}, connected {}, armed {}, mode {}\n",
                v.firmware,
                v.mav_type,
                v.connected(),
                v.armed,
                v.mode_name()
            );
        }
        t += "Links:\n";
        for l in &s.links {
            t += &format!(
                "  {} ({}): {:?}, {} messages, {} lost\n",
                l.kind.describe(),
                if l.auto { "automatic" } else { "manual" },
                l.info.state,
                l.info.rx_msgs,
                l.info.lost_msgs
            );
        }
        let c = &self.video_config;
        t += &format!(
            "Video: {}, port {}, adapter {}, channel {}, {} MHz, key {}, telemetry port {}\n",
            c.link.name(),
            c.port,
            if c.interface.is_empty() { "none" } else { &c.interface },
            c.channel,
            if c.wide { 40 } else { 20 },
            if c.key.trim().is_empty() { "default" } else { "own file" },
            c.telemetry_port
        );
        t += &self.video.debug();
        t.push('\n');
        t += &format!("GStreamer: {}\n", crate::video::gstreamer_text());
        t
    }
}
