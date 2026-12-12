//! Setup, Logs of a Betaflight board: the Blackbox settings, the flash (download and erase) and the SD card (as a
//! USB drive).

use eframe::egui::{self, RichText};

use super::{App, theme};
use crate::manager::{BlackboxCmd, Command, VehicleCtx};

const BLACKBOX: &[(&str, &str)] = &[
    ("blackbox_device", "Log device"),
    ("blackbox_sample_rate", "Sample rate"),
    ("blackbox_mode", "Logging"),
    ("debug_mode", "Debug values"),
];

const SD_STATES: [&str; 5] = [
    "No card",
    "Card error",
    "Starting the card",
    "Reading the file system",
    "Ready",
];

fn megabytes(bytes: f64) -> String {
    format!("{:.1} MB", bytes / 1_048_576.0)
}

impl App {
    pub(super) fn betaflight_blackbox(&mut self, ui: &mut egui::Ui, s: &VehicleCtx) {
        let Some(system) = self.active else { return };
        let send = |app: &App, action| app.manager.send(Command::BetaflightBlackbox(system, action));
        // The first visit to the tab reads the storage state.
        let asked = egui::Id::unique(("bf_blackbox_asked", system));
        if s.blackbox_storage.is_none() && !ui.ctx().data(|d| d.get_temp::<bool>(asked).unwrap_or(false)) {
            ui.ctx().data_mut(|d| d.insert_temp(asked, true));
            send(self, BlackboxCmd::Summary);
        }
        let busy = s.blackbox_progress.is_some() || !s.vehicle.connected();

        ui.horizontal(|ui| {
            ui.label(RichText::new("Log storage").strong());
            if ui.add_enabled(!busy, egui::Button::new("Refresh")).clicked() {
                send(self, BlackboxCmd::Summary);
            }
        });
        ui.add_space(theme::SPACE_1);
        match &s.blackbox_storage {
            None => {
                ui.label(theme::caption("Reading the state of the flash and the SD card…"));
            }
            Some(storage) => {
                if let Some((ready, size, used)) = storage.flash {
                    let state = if ready { "" } else { ", busy" };
                    ui.label(format!(
                        "Flash: {} of {} used{state}",
                        megabytes(used.into()),
                        megabytes(size.into())
                    ));
                    if let Some((done, total)) = s.blackbox_progress {
                        ui.add(egui::ProgressBar::new(done as f32 / total.max(1) as f32).text(format!(
                            "{} of {}",
                            megabytes(done.into()),
                            megabytes(total.into())
                        )));
                    }
                    let confirm = egui::Id::unique(("bf_blackbox_erase", system));
                    let confirming = ui.ctx().data(|d| d.get_temp::<bool>(confirm).unwrap_or(false));
                    ui.horizontal(|ui| {
                        let can = !busy && ready && used > 0;
                        if ui.add_enabled(can, egui::Button::new("Download")).clicked() {
                            send(self, BlackboxCmd::Download);
                        }
                        if !confirming {
                            if ui.add_enabled(can, egui::Button::new("Erase…")).clicked() {
                                ui.ctx().data_mut(|d| d.insert_temp(confirm, true));
                            }
                        } else {
                            ui.label(RichText::new("Erase all logs in the flash?").color(theme::caution()));
                            if ui.button("Erase").clicked() {
                                send(self, BlackboxCmd::Erase);
                                ui.ctx().data_mut(|d| d.insert_temp(confirm, false));
                            }
                            if ui.button("Cancel").clicked() {
                                ui.ctx().data_mut(|d| d.insert_temp(confirm, false));
                            }
                        }
                    });
                    ui.label(theme::caption(
                        "A download goes into the folder blackbox of the Oxide data folder.",
                    ));
                }
                if let Some((state, free, total)) = storage.sd {
                    let text = SD_STATES.get(usize::from(state)).copied().unwrap_or("Unknown state");
                    if state == 4 {
                        let kb = |k: u32| megabytes(f64::from(k) * 1024.0);
                        ui.label(format!(
                            "SD card: {} of {} used",
                            kb(total.saturating_sub(free)),
                            kb(total)
                        ));
                    } else {
                        ui.label(format!("SD card: {text}"));
                    }
                    if ui
                        .add_enabled(!busy && state == 4, egui::Button::new("Open as USB drive"))
                        .clicked()
                    {
                        send(self, BlackboxCmd::MassStorage);
                    }
                    ui.label(theme::caption(
                        "The board restarts as a USB drive with the log files. Copy them, then eject the drive and \
                         disconnect the board.",
                    ));
                }
                if storage.flash.is_none() && storage.sd.is_none() {
                    ui.label(theme::caption("The board has no flash and no SD card for logs."));
                }
            }
        }

        ui.add_space(theme::SPACE_3);
        ui.label(RichText::new("Blackbox settings").strong());
        ui.add_space(theme::SPACE_1);
        if !self.betaflight_settings_read(ui, s) {
            return;
        }
        egui::Grid::new("bf_blackbox")
            .num_columns(2)
            .spacing(super::setup::GRID)
            .show(ui, |ui| {
                for (name, label) in BLACKBOX {
                    self.param_row(ui, s, name, label, "", None);
                }
            });
    }
}
